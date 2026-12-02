#pragma once
/**
 * Software-in-the-loop quadcopter model + simulated sensors with fault injection.
 *
 * Header-only and test-only: it is NOT part of the flight firmware. It closes the
 * loop around the real flight code: the autopilot writes PWM through the HAL, the
 * model turns PWM into motor thrust, integrates 6-DOF rigid body dynamics, and the
 * simulated sensors report what real chips would (specific force, body rates,
 * barometric altitude, body-frame magnetic field), with noise.
 *
 * Frames: NED earth, FRD body (same convention as drivers/sensor_interface.hpp).
 * Default motor order and spin directions match the Quad-X mixer:
 *   0 FR (CCW), 1 RL (CCW), 2 FL (CW), 3 RR (CW)
 * Any other multirotor layout (hexa, octa, ...) can be taken from the mixer's
 * own allocation rows with set_layout(), so the simulated frame always matches
 * the firmware's geometry.
 *
 * Airframe (a typical 450-class quad): 1.2 kg, 4 x 6 N max thrust (hover ~49%),
 * 0.127 m arm, motor time constant 30 ms.
 *
 * Fault injection: motor_health[i] scales motor i's thrust (0 = dead motor or
 * ESC, 0.5 = damaged prop), and every motor reports its RPM like an ESC with
 * telemetry would (rpm()).
 */
#include "drivers/sensor_interface.hpp"
#include "sim/sim_body.hpp"
#include "sim/terrain.hpp"
#include "hal/hal.hpp"
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <array>
#include <deque>
#include <algorithm>
#include "control/actuator_matrix_mixer.hpp"

namespace autopilot {
namespace sim {

class QuadModel : public SimBody {
public:
    // Airframe
    double mass = 1.2;
    V3 inertia{0.012, 0.012, 0.020};
    double inertia_scale = 1.0;   // payload / airframe change: multiplies the inertia
    double arm = 0.127;           // m, centre to motor
    double max_thrust = 6.0;      // N per motor
    double kq = 0.016;            // yaw torque / thrust (m)
    double motor_tau = 0.03;      // s
    double drag = 0.25;           // N per m/s of airspeed (linear: rotor / momentum drag)
    double drag_cda = 0.0;        // m^2, bluff-body drag area (quadratic); 0 = off
    double rho = 1.225;           // kg/m^3
    V3 wind;                      // NED, m/s (air moves at this velocity)
    double yaw_drag = 4e-4;       // N m per (rad/s)^2: frame + prop drag against a fast spin
    double max_rpm = 12000.0;     // RPM at full thrust (telemetry only)
    // Command-to-motor latency (s): gyro filtering, loop and ESC protocol delay on a
    // real flight controller (typically 5-20 ms). 0 = none (the default model).
    // Gains that are too high only show up as oscillation with some latency.
    double latency = 0.0;

    // Geometry: motor positions (FRD, m) and yaw reaction sign (+1 CCW prop).
    static constexpr int MAX_MOTORS = 16;
    int n_motors = 4;
    double mx[MAX_MOTORS]{}, my[MAX_MOTORS]{}, ys[MAX_MOTORS]{};
    double motor_health[MAX_MOTORS];   // thrust scale, 1 = healthy, 0 = dead

    double thrust[MAX_MOTORS]{};
    bool on_ground = true;
    std::deque<std::pair<double, std::array<double, MAX_MOTORS>>> _lat_q;   // latency buffer
    double _clock = 0.0;
    double max_touchdown_speed = 0.0;
    const Terrain* terrain{nullptr};      // obstacles to land on (sim/terrain.hpp); null = flat ground
    static constexpr double LEG_RADIUS = 0.25;   // landing gear footprint, m
    int collisions{0};                    // times it hit an obstacle's side instead of landing on top

    QuadModel() {
        for (double& h : motor_health) h = 1.0;
        const double a = arm * 0.70710678;
        static const double px[4] = {+1, -1, +1, -1}, py[4] = {+1, -1, -1, +1}, ysq[4] = {+1, +1, -1, -1};
        for (int i = 0; i < 4; ++i) { mx[i] = px[i] * a; my[i] = py[i] * a; ys[i] = ysq[i]; }
    }

    /**
     * Take the motor layout from the mixer's allocation rows: a motor's roll
     * coefficient is -y, its pitch coefficient +x (FRD), and the sign of its yaw
     * coefficient is its prop's reaction torque. Each motor sits arm_m from the centre.
     */
    void set_layout(const control::ActuatorMatrixMixer& mixer, double arm_m) {
        arm = arm_m;
        n_motors = std::min<int>(mixer.get_num_channels(), MAX_MOTORS);
        for (int i = 0; i < n_motors; ++i) {
            const auto& a = mixer.get_actuator_config(static_cast<uint8_t>(i));
            const double x = a.pitch, y = -a.roll, n = std::sqrt(x * x + y * y);
            mx[i] = n > 1e-6 ? arm_m * x / n : 0.0;
            my[i] = n > 1e-6 ? arm_m * y / n : 0.0;
            ys[i] = a.yaw >= 0.0f ? 1.0 : -1.0;
        }
    }

    /**
     * Match the airframe to the firmware's multirotor mixer. Quad-X keeps the
     * default 450-class quad; other rotor counts get a bigger frame with the same
     * motors (0.20 m arms, mass growing with the rotor count so hover stays ~49%).
     */
    void configure_frame(const control::ActuatorMatrixMixer& mixer) {
        if (mixer.get_num_channels() == 4) return;
        const double k = mixer.get_num_channels() / 4.0;
        set_layout(mixer, 0.20);
        mass = 1.2 * k;
        inertia = V3(0.019 * k, 0.019 * k, 0.032 * k);
    }

    /**
     * What an ESC with telemetry would report for motor i (RPM). A motor with
     * health 0 is a dead motor/ESC: it reports 0 at once (a burnt motor or a
     * desynced ESC stops commutating). Partial health = damaged prop: the motor
     * still turns at its commanded speed, only the thrust is missing.
     */
    double rpm(int i) const {
        if (motor_health[i] <= 0.0) return 0.0;
        return max_rpm * std::sqrt(std::fmax(0.0, thrust[i] / std::fmax(1e-6, motor_health[i])) / max_thrust);
    }

    const char* name() const override { return "quad"; }
    double load() const override {
        double m = 0;
        for (int i = 0; i < n_motors; ++i) m += thrust[i] / (n_motors * max_thrust);
        return m;
    }
    void place(double north, double east, double yaw) override {
        SimBody::place(north, east, yaw);
        for (double& t : thrust) t = 0.0;
        on_ground = true;
    }
    /** Multirotor ESCs on channels 0..n_motors-1 (unidirectional, 1000 us = stopped). */
    void step_pwm(const uint16_t* pwm_us, int n, double dt) override {
        double cmd[MAX_MOTORS]{};
        for (int i = 0; i < n_motors; ++i) cmd[i] = unidir(pwm_us, n, i);
        step(cmd, dt);
    }

    /** Advance by dt with motor commands in [0,1] (n_motors of them). */
    void step(const double* cmd_in, double dt) {
        const double* cmd = cmd_in;
        std::array<double, MAX_MOTORS> delayed{};
        if (latency > 0.0) {
            std::array<double, MAX_MOTORS> c{};
            for (int i = 0; i < n_motors; ++i) c[i] = cmd_in[i];
            _lat_q.emplace_back(_clock, c);
            while (_lat_q.size() > 1 && _lat_q[1].first <= _clock - latency + 1e-9) _lat_q.pop_front();
            if (_lat_q.front().first <= _clock - latency + 1e-9) delayed = _lat_q.front().second;
            cmd = delayed.data();
        } else if (!_lat_q.empty()) {
            _lat_q.clear();
        }
        _clock += dt;
        V3 torque;
        double total = 0;
        for (int i = 0; i < n_motors; ++i) {
            const double c = std::fmax(0.0, std::fmin(1.0, cmd[i])) * std::fmax(0.0, motor_health[i]);
            thrust[i] = lag(thrust[i], c * max_thrust, motor_tau, dt);
            total += thrust[i];
            const V3 r(mx[i], my[i], 0.0);
            torque = torque + r.cross(V3(0, 0, -thrust[i]));
            torque.z += ys[i] * kq * thrust[i];
        }
        torque = torque - omega * 0.002; // small rotational damping
        torque.z -= yaw_drag * omega.z * std::fabs(omega.z);

        // Translational dynamics (NED)
        const V3 air = vel - wind;   // air-relative velocity
        const double airspeed = std::sqrt(air.dot(air));
        V3 force = body_to_ned(V3(0, 0, -total)) + V3(0, 0, mass * g) - air * drag -
                   air * (0.5 * rho * drag_cda * airspeed);
        accel_ned = force * (1.0 / mass);

        // Ground contact: altitude 0, or the top of an obstacle under the landing gear
        if (on_ground) {
            if (accel_ned.z < 0) {           // net upward force: lift off
                on_ground = false;
            } else {
                accel_ned = V3();
                vel = V3();
                omega = V3();
                return;
            }
        }
        vel = vel + accel_ned * dt;
        const double z_before = pos.z;
        pos = pos + vel * dt;
        const double ground_z = terrain ? -terrain->height(pos.x, pos.y, LEG_RADIUS) : 0.0;
        if (pos.z >= ground_z) {             // touchdown
            max_touchdown_speed = std::fmax(max_touchdown_speed, vel.z);
            if (z_before > ground_z + 0.3) ++collisions;   // ran into its side, well below the top
            pos.z = ground_z;
            vel = V3();
            accel_ned = V3();
            omega = V3();
            // settle level on the landing gear
            set_yaw(yaw());
            on_ground = true;
            return;
        }

        // Rotational dynamics: I w' = tau - w x (I w)
        const V3 I = inertia * inertia_scale;
        const V3 Iw(I.x * omega.x, I.y * omega.y, I.z * omega.z);
        const V3 rhs = torque - omega.cross(Iw);
        omega = omega + V3(rhs.x / I.x, rhs.y / I.y, rhs.z / I.z) * dt;

        integrate_attitude(dt);
    }
};

// ---------------- simulated sensors with fault injection ----------------

enum class Fault { NONE, STUCK, DROPOUT, GYRO_OFFSET, NOT_A_NUMBER };

struct SimContext {
    SimBody* model{nullptr};
    hal::Time* time{nullptr};
    std::mt19937 rng{42};
    double noise(double sd) { return std::normal_distribution<double>(0.0, sd)(rng); }
};

class SimIMU : public drivers::IMUSensor {
public:
    SimIMU(SimContext* ctx, const char* name) : _ctx(ctx), _name(name) { _health = drivers::SensorHealth::HEALTHY; }
    drivers::SensorType type() const override { return drivers::SensorType::IMU; }
    const char* name() const override { return _name; }
    bool init() override { return true; }
    void set_fault(Fault f) { _fault = f; }
    Fault fault() const { return _fault; }
    // Residual bias left after the boot calibration (e.g. temperature drift in flight).
    math::Vector3f gyro_bias{0, 0, 0};
    // Accelerometer noise, m/s^2 rms per sample (0.05 = clean bench; motor vibration on
    // a real frame after the chip's DLPF is more like 0.5-2).
    double accel_noise = 0.05;
    /**
     * Motor / prop vibration on the gyro, rad/s per axis at hover RPM (0 = off).
     * Each motor shakes the frame at its rotation rate (prop imbalance), with
     * amplitude growing with RPM^2; vibration_h2 adds the 2nd harmonic (blade
     * pass of a 2-blade prop) relative to that. The gyro is sampled at the loop
     * rate, so vibration above half that rate shows up at its alias frequency,
     * exactly as it would on a real IMU read at that rate. Multirotor only.
     */
    double vibration = 0.0;
    double vibration_h2 = 0.0;
    double vibration_ref_rpm = 8400.0;   // hover RPM of the default quad

    bool update() override {
        if (_fault == Fault::DROPOUT) return false;      // bus silent: no new samples
        if (_fault != Fault::STUCK) {
            const SimBody& m = *_ctx->model;
            const V3 f = m.specific_force();
            _accel = math::Vector3f(float(f.x + _ctx->noise(accel_noise)), float(f.y + _ctx->noise(accel_noise)),
                                    float(f.z + _ctx->noise(accel_noise)));
            _gyro = math::Vector3f(float(m.omega.x + _ctx->noise(0.004)), float(m.omega.y + _ctx->noise(0.004)),
                                   float(m.omega.z + _ctx->noise(0.004)));
            _gyro += gyro_bias;
            add_vibration();
            if (_fault == Fault::GYRO_OFFSET) _gyro.x += 0.8f;
            if (_fault == Fault::NOT_A_NUMBER) _gyro.y = std::numeric_limits<float>::quiet_NaN();
        }
        record_success(_ctx->time->millis());   // a stuck chip still "answers" on the bus
        return true;
    }
    const math::Vector3f& get_accel() const override { return _accel; }
    const math::Vector3f& get_gyro() const override { return _gyro; }
    float get_temperature() const override { return 30.0f; }
    void calibrate_gyro_bias(uint16_t) override {}
    const math::Vector3f& get_gyro_bias() const override { return _bias; }

private:
    SimContext* _ctx;
    const char* _name;
    Fault _fault{Fault::NONE};
    math::Vector3f _accel{0, 0, -9.80665f}, _gyro{0, 0, 0}, _bias{0, 0, 0};
    double _vib_phase[QuadModel::MAX_MOTORS]{};
    uint64_t _vib_last_us{0};

    void add_vibration() {
        const uint64_t now = _ctx->time->micros();
        const double dt = _vib_last_us ? (now - _vib_last_us) * 1e-6 : 0.0;
        _vib_last_us = now;
        const auto* q = dynamic_cast<const QuadModel*>(_ctx->model);
        if (!q || vibration <= 0.0) return;
        constexpr double TWO_PI = 6.283185307179586;
        for (int i = 0; i < q->n_motors; ++i) {
            const double rpm = q->rpm(i);
            _vib_phase[i] = std::fmod(_vib_phase[i] + TWO_PI * rpm / 60.0 * dt, TWO_PI);
            const double k = rpm / vibration_ref_rpm;
            const double a = vibration * k * k;
            const double p = _vib_phase[i] + 1.7 * i;   // motors are not in phase
            const double h = std::sin(p) + vibration_h2 * std::sin(2.0 * p + 0.5);
            const double hc = std::cos(p) + vibration_h2 * std::cos(2.0 * p + 0.5);
            _gyro.x += float(a * h);
            _gyro.y += float(a * hc);
            _gyro.z += float(0.3 * a * h);
        }
    }
};

class SimBaro : public drivers::BarometerSensor {
public:
    explicit SimBaro(SimContext* ctx) : _ctx(ctx) { _health = drivers::SensorHealth::HEALTHY; }
    drivers::SensorType type() const override { return drivers::SensorType::BAROMETER; }
    const char* name() const override { return "SIM_BARO"; }
    bool init() override { return true; }
    void set_fault(Fault f) { _fault = f; }
    Fault fault() const { return _fault; }
    double offset_m = 0.0;   // altitude error (weather drift, prop wash on the port)
    double noise_m = 0.08;   // rms per sample
    bool update() override {
        if (_fault == Fault::DROPOUT) return false;
        // 50 Hz like a real baro: only produce a new sample every 20 ms
        const uint32_t now = _ctx->time->millis();
        if (_sample_count > 0 && now - _last_ms < 20) return true;
        _last_ms = now;
        if (_fault == Fault::STUCK) { record_success(now); return true; }   // frozen reading
        _alt = float(_ctx->model->altitude() + offset_m + _ctx->noise(noise_m));
        _pressure = float(101325.0 * std::pow(1.0 - _alt / 44330.0, 1.0 / 0.190295));
        record_success(now);
        return true;
    }
    float get_pressure_pa() const override { return _pressure; }
    float get_altitude_m() const override { return _alt; }
    float get_temperature_c() const override { return 20.0f; }
    void set_ground_reference(float) override {}

private:
    SimContext* _ctx;
    Fault _fault{Fault::NONE};
    uint32_t _last_ms{0};
    float _alt{0.0f}, _pressure{101325.0f};
};

class SimCompass : public drivers::CompassSensor {
public:
    explicit SimCompass(SimContext* ctx, const char* name = "SIM_MAG") : _ctx(ctx), _name(name) {
        _health = drivers::SensorHealth::HEALTHY;
    }
    drivers::SensorType type() const override { return drivers::SensorType::MAGNETOMETER; }
    const char* name() const override { return _name; }
    bool init() override { return true; }
    void set_fault(Fault f) { _fault = f; }
    Fault fault() const { return _fault; }
    // Earth field, NED, gauss (northern hemisphere, ~63 deg dip).
    static constexpr double EARTH_N = 0.2, EARTH_E = 0.0, EARTH_D = 0.4;
    // Body-frame field added to the reading (gauss): wiring, motor current, a magnetised
    // part. It turns with the vehicle, so to the firmware it is a hard-iron offset.
    V3 interference;
    // NED field added to the reading (gauss): steel structure / power line below the
    // vehicle. Fixed to the ground: it does not turn with the vehicle. Set via the
    // SimContext-wide value so every compass sees it.
    const V3* anomaly{nullptr};
    bool update() override {
        if (_fault == Fault::DROPOUT) return false;
        const uint32_t now = _ctx->time->millis();
        if (_sample_count > 0 && now - _last_ms < 10) return true;
        _last_ms = now;
        if (_fault == Fault::STUCK) { record_success(now); return true; }
        V3 earth(EARTH_N, EARTH_E, EARTH_D);
        if (anomaly) earth = earth + *anomaly;
        const V3 b = _ctx->model->ned_to_body(earth) + interference;
        // Through the driver's calibration, like a real compass driver.
        _field = apply_calibration(math::Vector3f(float(b.x + _ctx->noise(0.003)), float(b.y + _ctx->noise(0.003)),
                                                  float(b.z + _ctx->noise(0.003))));
        _heading = heading_from_field(_field);
        record_success(now);
        return true;
    }
    const math::Vector3f& get_field_gauss() const override { return _field; }
    float get_heading_rad() const override { return _heading; }
    /** Calibration error left over (gauss, body): what the offset should still absorb. */
    math::Vector3f calibration_error() const {
        const auto& o = get_cal_offset();
        return math::Vector3f(float(interference.x) - o.x, float(interference.y) - o.y, float(interference.z) - o.z);
    }

private:
    SimContext* _ctx;
    const char* _name;
    Fault _fault{Fault::NONE};
    uint32_t _last_ms{0};
    math::Vector3f _field{0.2f, 0.0f, 0.4f};
    float _heading{0.0f};
};

/**
 * GPS receiver with NED velocity (like a u-blox over DroneCAN Fix2): 10 Hz, with
 * a fixed output latency (real receivers report ~50-200 ms late) and noise.
 */
class SimGPS : public drivers::GPSSensor {
public:
    static constexpr double HOME_LAT = 26.5123, HOME_LON = 80.2329; // arbitrary
    uint32_t period_ms = 100;
    uint32_t latency_ms = 100;
    double vel_noise = 0.05, pos_noise = 0.3;
    // GPS height is worse than horizontal: white noise plus a slow wander (Gauss-Markov,
    // alt_drift m rms with a 30 s correlation time), like a real receiver.
    double alt_noise = 0.4, alt_drift = 0.8;

    // Position error added to every fix (NED, m): multipath, or a spoofer walking the fix away.
    V3 pos_offset;
    // Velocity error added to every fix (NED, m/s), e.g. a spoofer dragging the solution.
    V3 vel_offset;
    // Slow "drag-off" spoofer: the fake velocity grows at drag_accel (m/s^2) up to
    // drag_max_speed, and the fake position follows it, so the spoofed track stays
    // self-consistent (no jump for a simple consistency gate to see).
    V3 drag_accel;
    double drag_max_speed = 5.0;

    // Reception quality: satellites and HDOP as the receiver reports them. Position
    // and velocity noise grow with HDOP; below MIN_FIX_SATS there is no fix at all.
    // degrade() ramps them linearly (flying into a valley / urban canyon, or a jammer
    // coming closer), the way a real fix fades rather than switching off.
    static constexpr int MIN_FIX_SATS = 5;
    static constexpr double NOMINAL_HDOP = 0.8;
    int sats = 14;
    double hdop = NOMINAL_HDOP;
    void degrade(double seconds, int to_sats, double to_hdop) {
        _deg = true;
        _deg_start_ms = _ctx->time->millis();
        _deg_s = seconds > 0.0 ? seconds : 0.001;
        _deg_from_sats = sats;
        _deg_from_hdop = hdop;
        _deg_to_sats = to_sats;
        _deg_to_hdop = to_hdop;
    }
    void restore() {
        _deg = false;
        sats = 14;
        hdop = NOMINAL_HDOP;
    }
    bool degrading() const { return _deg || sats != 14 || hdop != NOMINAL_HDOP; }

    explicit SimGPS(SimContext* ctx) : _ctx(ctx) { _health = drivers::SensorHealth::HEALTHY; }
    const char* name() const override { return "SIM_GPS"; }
    bool init() override { return true; }
    void set_fault(Fault f) { _fault = f; }
    Fault fault() const { return _fault; }

    bool update() override {
        if (_fault == Fault::DROPOUT) return false;
        const uint32_t now = _ctx->time->millis();
        // Truth history, sampled every call, to emulate output latency.
        _hist[_head] = {now, _ctx->model->pos, _ctx->model->vel};
        _head = (_head + 1) % HIST;
        if (_sample_count > 0 && now - _last_ms < period_ms) return true;
        if (drag_accel.norm() > 0 && _last_ms != 0) {
            const double dts = (now - _last_ms) * 1e-3;
            V3 v = vel_offset + drag_accel * dts;
            const double sp = v.norm();
            if (sp > drag_max_speed) v = v * (drag_max_speed / sp);
            pos_offset = pos_offset + (vel_offset + v) * (0.5 * dts);
            vel_offset = v;
        }
        _last_ms = now;
        // Newest truth sample that is at least latency_ms old.
        const Snap* s = nullptr;
        for (const Snap& h : _hist) {
            if (h.t_ms != 0 && now - h.t_ms >= latency_ms && (!s || h.t_ms > s->t_ms)) s = &h;
        }
        if (!s) return true;
        if (_fault == Fault::STUCK) { _data.timestamp_ms = now; record_success(now); return true; }
        if (!_ctx->model->gps_available()) {     // e.g. submerged: receiver reports no fix
            _data.has_fix = false;
            _data.fix_type = 0;
            _data.satellites = 0;
            _data.has_velocity_ned = false;
            _data.timestamp_ms = now;
            record_success(now);
            return true;
        }
        const double R = 6378137.0, d2r = 3.14159265358979323846 / 180.0;
        if (_deg) {
            const double f = std::fmin(1.0, (now - _deg_start_ms) * 1e-3 / _deg_s);
            sats = static_cast<int>(std::lround(_deg_from_sats + (_deg_to_sats - _deg_from_sats) * f));
            hdop = _deg_from_hdop + (_deg_to_hdop - _deg_from_hdop) * f;
        }
        _data.satellites = static_cast<uint8_t>(std::max(0, sats));
        _data.hdop = static_cast<float>(hdop);
        if (sats < MIN_FIX_SATS) {             // too few satellites: the receiver gives up
            _data.has_fix = false;
            _data.fix_type = 1;
            _data.has_velocity_ned = false;
            _data.timestamp_ms = now;
            record_success(now);
            return true;
        }
        const double q = std::fmax(1.0, hdop / NOMINAL_HDOP);   // noise grows with HDOP
        const double pos_noise = this->pos_noise * q, vel_noise = this->vel_noise * q;
        _data.has_fix = true;
        _data.fix_type = 3;
        const V3 p = s->pos + pos_offset, v = s->vel + vel_offset;
        _data.latitude_deg = HOME_LAT + (p.x + _ctx->noise(pos_noise)) / R / d2r;
        _data.longitude_deg = HOME_LON + (p.y + _ctx->noise(pos_noise)) / (R * std::cos(HOME_LAT * d2r)) / d2r;
        {
            const double tau = 30.0, dts = period_ms * 1e-3;
            _alt_wander += -_alt_wander * dts / tau + _ctx->noise(alt_drift * std::sqrt(2.0 * dts / tau));
        }
        _data.altitude_msl_m = float(120.0 - p.z + _alt_wander + _ctx->noise(alt_noise));
        _data.velocity_ned = math::Vector3f(float(v.x + _ctx->noise(vel_noise)),
                                            float(v.y + _ctx->noise(vel_noise)),
                                            float(v.z + _ctx->noise(vel_noise)));
        _data.has_velocity_ned = true;
        _data.speed_m_s = std::sqrt(_data.velocity_ned.x * _data.velocity_ned.x +
                                    _data.velocity_ned.y * _data.velocity_ned.y);
        _data.timestamp_ms = now;
        record_success(now);
        return true;
    }
    const drivers::GPSData& get_data() const override { return _data; }
    bool has_3d_fix() const override { return _data.fix_type >= 3; }

private:
    double _alt_wander{0.0};
    bool _deg{false};
    uint32_t _deg_start_ms{0};
    double _deg_s{1.0}, _deg_from_sats{14}, _deg_to_sats{14}, _deg_from_hdop{NOMINAL_HDOP}, _deg_to_hdop{NOMINAL_HDOP};
    struct Snap { uint32_t t_ms{0}; V3 pos, vel; };
    static constexpr int HIST = 128;
    SimContext* _ctx;
    Fault _fault{Fault::NONE};
    Snap _hist[HIST]{};
    int _head{0};
    uint32_t _last_ms{0};
    drivers::GPSData _data;
};

} // namespace sim
} // namespace autopilot
