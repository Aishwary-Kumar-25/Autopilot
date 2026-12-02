#include "ahrs_interface.hpp"
#include <algorithm>
#include <cmath>

namespace autopilot {
namespace fusion {

static constexpr float G = 9.80665f;
static constexpr float PI_F = 3.14159265f;

static float wrap_pi(float a) {
    while (a > PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

// ---------------- backup complementary filter ----------------

void ComplementaryAttitude::tilt_from_accel(const math::Vector3f& a, float& r, float& p) {
    // specific force at rest is -g along body "down", so gravity direction = -a
    r = std::atan2(-a.y, -a.z);
    p = std::atan2(a.x, std::sqrt(a.y * a.y + a.z * a.z));
}

void ComplementaryAttitude::update(const math::Vector3f& g, const math::Vector3f& a, const math::Vector3f* mag, float dt) {
    // Euler-rate kinematics
    const float sr = std::sin(roll), cr = std::cos(roll);
    float cp = std::cos(pitch);
    if (std::fabs(cp) < 0.05f) cp = cp < 0 ? -0.05f : 0.05f;
    const float tp = std::sin(pitch) / cp;
    roll += (g.x + sr * tp * g.y + cr * tp * g.z) * dt;
    pitch += (cr * g.y - sr * g.z) * dt;
    yaw += (sr / cp * g.y + cr / cp * g.z) * dt;

    const float alpha = tau_s > 0.0f ? tau_s / (tau_s + dt) : 0.0f;
    const float an = a.length();
    if (an > 0.5f * G && an < 1.5f * G) {
        float ra, pa;
        tilt_from_accel(a, ra, pa);
        roll += (1.0f - alpha) * wrap_pi(ra - roll);
        pitch += (1.0f - alpha) * (pa - pitch);
    }
    if (mag && mag->length() > 0.05f) {
        // tilt-compensated heading
        const float sr2 = std::sin(roll), cr2 = std::cos(roll), sp2 = std::sin(pitch), cp2 = std::cos(pitch);
        const float mx = mag->x * cp2 + mag->y * sr2 * sp2 + mag->z * cr2 * sp2;
        const float my = mag->y * cr2 - mag->z * sr2;
        const float yaw_m = std::atan2(-my, mx);
        yaw += (1.0f - alpha) * wrap_pi(yaw_m - yaw);
    }
    roll = wrap_pi(roll);
    yaw = wrap_pi(yaw);
}

// ---------------- SensorFusion ----------------

// Gyro-only quaternion propagation, the same Euler step Madgwick uses, so the
// difference between it and the filter output is exactly the applied correction.
static math::Quaternion propagate_gyro(const math::Quaternion& q, const math::Vector3f& w, float dt) {
    math::Quaternion r(q.q0 + 0.5f * dt * (-q.q1 * w.x - q.q2 * w.y - q.q3 * w.z),
                       q.q1 + 0.5f * dt * (q.q0 * w.x + q.q2 * w.z - q.q3 * w.y),
                       q.q2 + 0.5f * dt * (q.q0 * w.y - q.q1 * w.z + q.q3 * w.x),
                       q.q3 + 0.5f * dt * (q.q0 * w.z + q.q1 * w.y - q.q2 * w.x));
    r.normalize();
    return r;
}

static bool finite3(const math::Vector3f& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

SensorFusion::SensorFusion(drivers::SensorManager* sensor_manager)
    : _sensors(sensor_manager) {}

void SensorFusion::set_drag_model(float mcoef, float bcoef) {
    if (std::isfinite(mcoef) && mcoef > 0.01f) _drag_mcoef = mcoef;
    if (std::isfinite(bcoef) && bcoef >= 0.0f) _drag_bcoef = bcoef;
}

void SensorFusion::reset() {
    _attitude_filter.reset();
    _compass.reset();
    _backup.reset();
    _backup_imu = nullptr;
    _return_time = 0.0f;
    _ref_err[0] = _ref_err[1] = 0.0f;
    _ref_vec[0] = _ref_vec[1] = math::Vector3f(0, 0, 0);
    _rate_vec[0] = _rate_vec[1] = math::Vector3f(0, 0, 0);
    _rate_err[0] = _rate_err[1] = 0.0f;
    _rate_age_s = 1e9f;
    _rate_win_active = false;
    _rate_compass = nullptr;
    _rate_bad_time = 0.0f;
    _ref_age_s = 1e9f;
    _kin_gps_ms = 0;
    _kin_have_prev = false;
    _kin_valid = false;
    _kin_accel = math::Vector3f(0, 0, 0);
    _alt_estimator.reset(0.0f);
    _state = VehicleState{};
    _aligned = false;
    _disagree_time = 0.0f;
    _source = 0;
    _have_home = false;
    _baro_ref_set = false;
    _baro_ref_src = nullptr;
    _last_gps_ms = 0;
    _last_gps_ok_ms = 0;
    _gps_reject_since_ms = 0;
    _gps_alt_ref_set = false;
    _gps_alt_offset = 0.0f;
    _last_gps_alt_ms = 0;
    _alt_wz = ALT_WZ_BARO;
    _alt_estimator.set_natural_frequency(ALT_WZ_BARO);
    _gps_lin_accel = math::Vector3f(0, 0, 0);
    for (int i = 0; i < SF_BUCKETS; ++i) {
        _sf_sum[i] = math::Vector3f(0, 0, 0);
        _sf_slot[i] = 0;
    }
    _gps_count = _gps_head = 0;
    _have_gps_corr = false;
    _gps_aiding = false;
    _tilt_aiding = TiltAiding::ACCEL;
    _gyro_bias = math::Vector3f(0, 0, 0);
    _q_pred_valid = false;
    _bias_imu = nullptr;
    _drag_active = false;
    _drag_vel = _drag_innov = _drag_vm_lp = _drag_lin_body = math::Vector3f(0, 0, 0);
    _gps_lin_valid = false;
    _drag_disagree = math::Vector3f(0, 0, 0);
    _drag_trust_s = _spoof_time_s = _gust_hold_s = 0.0f;
    _drag_innov_slow = math::Vector3f(0, 0, 0);
    _gps_tilt_suspect = false;
}

math::Vector3f SensorFusion::body_to_ned(const math::Vector3f& v_body) const {
    return _state.attitude_q.rotate_vector(v_body);
}

math::Vector3f SensorFusion::ned_to_body(const math::Vector3f& v_ned) const {
    return _state.attitude_q.conjugate().rotate_vector(v_ned);
}

void SensorFusion::update_attitude(float dt) {
    if (!_sensors) return;

    auto* imu = _sensors->get_active_imu();
    if (!imu || !_sensors->has_working_imu()) {
        _state.attitude_valid = false;
        return;
    }

    // The learned bias belongs to one IMU: start again after a failover.
    if (imu != _bias_imu) {
        _bias_imu = imu;
        _gyro_bias = math::Vector3f(0, 0, 0);
        _q_pred_valid = false;
    }

    const math::Vector3f& gyro_raw = imu->get_gyro();
    const math::Vector3f gyro = gyro_raw - _gyro_bias;
    const auto& accel = imu->get_accel();
    _now_ms = imu->last_update_ms();
    _state.angular_velocity = gyro;
    _state.gyro_bias = _gyro_bias;
    _state.linear_accel_body = accel;

    // Compass cross-checks first, on last tick's attitude: a sample that disagrees with
    // the other compass, the Earth field or the gyro-held heading is not fused this tick.
    _compass.update(_sensors, _state.attitude_q, gyro, _sensors->armed(),
                    _compass_learn_ok && _aligned && _time_since_align > ALIGN_SETTLE_S && _state.attitude_valid, dt);
    auto* compass = _sensors->get_active_compass();
    const bool use_mag = compass && _sensors->has_healthy_compass() && _compass.sample_ok(compass);
    const math::Vector3f mag = use_mag ? compass->get_field_gauss() : math::Vector3f(0, 0, 0);
    _mag_in_use = use_mag;

    if (!_aligned) {
        if (accel.length() < 0.5f * G) return;
        ComplementaryAttitude init;
        init.tau_s = 0.0f;
        init.update(math::Vector3f(0, 0, 0), accel, use_mag ? &mag : nullptr, 0.0f);
        _attitude_filter.set_quaternion(math::Quaternion::from_euler(init.roll, init.pitch, init.yaw));
        _backup.init(math::Quaternion::from_euler(init.roll, init.pitch, init.yaw), true);
        _aligned = true;
        _time_since_align = 0.0f;
        _attitude_filter.set_beta(BETA_ALIGN);
    }
    _time_since_align += dt;
    const bool settled = _time_since_align > ALIGN_SETTLE_S;
    if (settled) _attitude_filter.set_beta(BETA_FLIGHT);

    // Learn the gyro bias from whatever corrected the primary since the last tick
    // (accel, mag, drag or GPS), before this tick's propagation.
    const bool drag_quiet = _tilt_aiding != TiltAiding::DRAG ||
                            (_drag_time_s > DRAG_SETTLE_S && _drag_innov.length() < BIAS_LEARN_MAX_DRAG_INNOV);
    if (_bias_learning && _q_pred_valid && settled && drag_quiet && gyro.length() < BIAS_LEARN_MAX_RATE) {
        learn_gyro_bias();
    }

    // GPS-aided while time-aligned GPS tilt corrections keep arriving. In the air the
    // drag model takes over sooner than a gyro-only coast would.
    const bool mc_in_air = _mc_in_air && _drag_enabled;
    const uint32_t gps_timeout = mc_in_air ? GPS_AIDING_TIMEOUT_DRAG_MS : GPS_AIDING_TIMEOUT_MS;
    _gps_aiding = _have_gps_corr && settled && _now_ms - _last_gps_corr_ms < gps_timeout;
    // Drag aiding starts at lift-off (not after ALIGN_SETTLE_S): Madgwick would read the
    // drag of a wind-blown take-off as tilt.
    const bool drag_tilt = mc_in_air && !_gps_aiding;
    if (!mc_in_air) _drag_active = false;

    // Manoeuvre acceleration (GPS-derived, else from the drag model), removed from the
    // accelerometer for the backup filter and the selector's tilt reference.
    math::Vector3f lin_body(0, 0, 0);
    if (_gps_lin_valid) {
        lin_body = _attitude_filter.get_quaternion().conjugate().rotate_vector(_gps_lin_accel);
    } else if (_drag_active) {
        lin_body = _drag_lin_body;
    }
    const math::Vector3f accel_ref = accel - lin_body;

    const math::Quaternion q_start = _attitude_filter.get_quaternion();
    if (_gps_aiding || drag_tilt) {
        // Gyro only here; tilt comes from GPS or the drag observer, heading from the mag.
        _attitude_filter.update_imu(gyro, math::Vector3f(0, 0, 0), dt);
        if (use_mag) mag_heading_correction(mag, dt);
    } else {
        // Madgwick expects the measured direction of gravity ("down" in body) = -specific force.
        const math::Vector3f down = -accel_ref;
        if (use_mag) {
            _attitude_filter.update_9dof(gyro, down, mag, dt);
        } else {
            _attitude_filter.update_imu(gyro, down, dt);
        }
    }
    // The observer runs whenever a multirotor flies (so it is converged the moment GPS
    // drops out) but only steers the attitude without GPS.
    if (mc_in_air) drag_observer(gyro, accel, drag_tilt, dt);

    // Slow GPS spoofing: a spoofer that drags the solution gently stays inside the
    // per-fix consistency gates, but its fake acceleration tilts the GPS-aided attitude.
    // The rotor-drag model doesn't use GPS: if it sees a tilt error the GPS doesn't
    // fix, stop trusting the GPS.
    // Near the ground (landing, ground effect, touchdown) the drag model doesn't hold.
    const bool clear_of_ground = _state.altitude_valid && _state.altitude_m > SPOOF_MIN_ALT_M;
    const math::Vector3f up = _attitude_filter.get_quaternion().conjugate().rotate_vector(math::Vector3f(0, 0, 1));
    const bool gentle = up.z > std::cos(SPOOF_MAX_TILT_DEG * PI_F / 180.0f);
    _drag_trust_s = (mc_in_air && _drag_active && clear_of_ground && gentle && gyro.length() < DRAG_TRUST_RATE)
                        ? _drag_trust_s + dt : 0.0f;
    const bool drag_trusted = _drag_trust_s > DRAG_TRUST_S;
    const float airspeed = std::sqrt(_drag_vm_lp.x * _drag_vm_lp.x + _drag_vm_lp.y * _drag_vm_lp.y);
    const float spoof_limit = SPOOF_TILT_DEG + SPOOF_TILT_PER_MS * airspeed;
    if (_gps_aiding && drag_trusted && _state.drag_tilt_disagree_deg > spoof_limit) {
        _spoof_time_s += dt;
    } else {
        _spoof_time_s = 0.0f;
    }
    if (!_gps_tilt_suspect && _spoof_time_s > SPOOF_TIME_S) {
        _gps_tilt_suspect = true;
        _have_gps_corr = false;          // stop GPS tilt aiding now; drag aiding takes over
        _gps_aiding = false;
        if (!_state.gps_rejected) {
            _state.gps_rejected = true;
            ++_state.gps_glitches;
        }
        _gps_reject_since_ms = _now_ms;
        _gps_count = _gps_head = 0;
        _gps_lin_valid = false;
        _gps_lin_accel = math::Vector3f(0, 0, 0);
    }
    if (!mc_in_air) _gps_tilt_suspect = false; // landed (or disarmed): GPS is checked from scratch again
    _state.gps_spoof_suspected = _gps_tilt_suspect;
    _tilt_aiding = _gps_aiding ? TiltAiding::GPS : (drag_tilt ? TiltAiding::DRAG : TiltAiding::ACCEL);
    _q_pred = propagate_gyro(q_start, gyro, dt);
    _q_pred_valid = true;

    // ---- backup estimator: its own IMU (the second one if there is one), its own bias ----
    update_gps_kinematics();
    drivers::IMUSensor* bimu = pick_backup_imu(imu);
    if (bimu != _backup_imu) {
        // The bias states belong to one chip: keep the attitude, learn the bias again.
        if (_backup.healthy()) _backup.init(_backup.attitude(), true);
        _backup_imu = bimu;
    }
    if (!_backup.healthy()) _backup.init(_attitude_filter.get_quaternion(), true);
    const bool kin_ok = _kin_valid && _now_ms - _kin_accel_ms < KIN_ACCEL_MAX_AGE_MS;
    _backup.update(bimu->get_gyro(), bimu->get_accel(), use_mag ? &mag : nullptr, kin_ok ? &_kin_accel : nullptr,
                   _mc_in_air, dt);

    // Integrate the earth-frame specific force for the GPS tilt comparison.
    {
        const math::Vector3f f_ned = _attitude_filter.get_quaternion().rotate_vector(accel);
        const uint32_t slot = _now_ms / SF_BUCKET_MS + 1;
        const int i = static_cast<int>(slot % SF_BUCKETS);
        if (_sf_slot[i] != slot) {
            _sf_slot[i] = slot;
            _sf_sum[i] = math::Vector3f(0, 0, 0);
        }
        if (std::isfinite(f_ned.x) && std::isfinite(f_ned.y) && std::isfinite(f_ned.z)) _sf_sum[i] += f_ned * dt;
    }

    // ---- selector ----
    math::Quaternion q_primary = _attitude_filter.get_quaternion();
    const bool primary_ok = std::isfinite(q_primary.q0) && std::isfinite(q_primary.q1) &&
                            std::isfinite(q_primary.q2) && std::isfinite(q_primary.q3);
    if (!primary_ok) {
        // A NaN primary is restarted from the backup (a reset, not a drift correction).
        _attitude_filter.set_quaternion(_backup.attitude());
        _q_pred_valid = false;
        _drag_active = false;
        if (!finite3(_gyro_bias)) _gyro_bias = math::Vector3f(0, 0, 0);
    }
    // The rate referee takes the compass even when the compass monitor has set it aside:
    // the monitor's dip and heading checks use the flown attitude, so a gyro fault on the
    // primary makes good compasses look wrong within half a second, which would take away
    // the very referee that catches the fault. The referee only uses changes of the field
    // over a short window, compared alike for both estimators, so a disturbance raises
    // both scores and blocks a switch rather than causing one.
    const bool rate_mag = compass && _sensors->verdict(compass) != drivers::SensorHealth::FAILED;
    update_rate_referee(gyro, _backup_imu->get_gyro() - _backup.gyro_bias(), rate_mag ? compass : nullptr, dt);
    select_estimator(q_primary, primary_ok, accel, dt);

    if (_source) {
        // The backup flies: its attitude, and its IMU's rate (minus its bias) for the rate loop.
        _state.attitude_q = _backup.attitude();
        _state.angular_velocity = _backup_imu->get_gyro() - _backup.gyro_bias();
        _state.linear_accel_body = _backup_imu->get_accel();
    } else {
        _state.attitude_q = q_primary;
    }
    _state.attitude_q.to_euler(_state.euler_rad.x, _state.euler_rad.y, _state.euler_rad.z);
    _state.attitude_source = _source;
    _state.tilt_aiding = static_cast<uint8_t>(_tilt_aiding);
    _state.heading_rad = _state.euler_rad.z < 0.0f ? _state.euler_rad.z + 2.0f * PI_F : _state.euler_rad.z;

    // Earth-frame (NED) acceleration: rotate specific force and add gravity back.
    math::Vector3f earth_accel = body_to_ned(_state.linear_accel_body);
    earth_accel.z += G;
    _state.linear_accel_ned = earth_accel;

    _state.attitude_valid = std::isfinite(_state.euler_rad.x) && std::isfinite(_state.euler_rad.y);
    _state.mag_in_use = use_mag;
    _state.mag_inconsistent = static_cast<uint8_t>(_compass.inconsistent_mask());
    _state.mag_relearns = _compass.total_relearns();
}

drivers::IMUSensor* SensorFusion::pick_backup_imu(drivers::IMUSensor* primary) const {
    // Another IMU if there is one (healthy first, else one that is only DEGRADED for
    // disagreeing with the primary's): a gyro that drifts on one chip then only ever
    // reaches one of the two estimators. Stay on the current one while it still works.
    if (_backup_imu && _backup_imu != primary && _sensors->is_usable(_backup_imu)) return _backup_imu;
    drivers::IMUSensor* degraded = nullptr;
    for (const auto& s : _sensors->get_all_sensors()) {
        if (!s || s->type() != drivers::SensorType::IMU || s.get() == primary) continue;
        if (_sensors->is_usable(s.get())) return static_cast<drivers::IMUSensor*>(s.get());
        if (!degraded && _sensors->is_working(s.get())) degraded = static_cast<drivers::IMUSensor*>(s.get());
    }
    return degraded ? degraded : primary;
}

void SensorFusion::update_gps_kinematics() {
    // Vehicle acceleration from consecutive GPS velocities, while the GPS sensor is
    // healthy and not caught spoofing. Deliberately NOT gated on the primary's per-fix
    // consistency check: that check compares GPS with the primary's own dead reckoning,
    // so a diverging primary rejects good GPS and would starve the backup and the referee.
    // Single bad fixes are bounded here and de-weighted by the backup's innovation gate.
    auto* gps = _sensors->get_active_gps();
    if (!gps || !_sensors->has_healthy_gps() || _gps_tilt_suspect) {
        _kin_have_prev = false;
        _kin_valid = false;
        return;
    }
    const auto& d = gps->get_data();
    // A poor fix (see KIN_MAX_HDOP): pretend there is no GPS. Receivers that don't report
    // HDOP or satellites (DroneCAN Fix2 here) leave 99.99 / 0: not reported, not poor.
    const bool hdop_poor = d.hdop > KIN_MAX_HDOP && d.hdop < 50.0f;
    const bool sats_poor = d.satellites > 0 && d.satellites < KIN_MIN_SATS;
    if (d.fix_type < 3 || hdop_poor || sats_poor) {
        _kin_have_prev = false;
        _kin_valid = false;
        return;
    }
    if (d.timestamp_ms == _kin_gps_ms) return;
    const uint32_t prev_ms = _kin_gps_ms;
    _kin_gps_ms = d.timestamp_ms;
    if (_kin_have_prev) {
        const float gdt = static_cast<float>(d.timestamp_ms - prev_ms) * 1e-3f;
        if (gdt > 0.02f && gdt < 1.1f) {
            math::Vector3f a = (d.velocity_ned - _kin_prev_vel) / gdt;
            if (!d.has_velocity_ned) a.z = 0.0f;
            if (finite3(a) && a.length() < KIN_ACCEL_MAX) {
                _kin_accel = a;
                _kin_accel_ms = _now_ms;
                _kin_valid = true;
            }
        }
    }
    _kin_prev_vel = d.velocity_ned;
    _kin_have_prev = true;
}

void SensorFusion::update_rate_referee(const math::Vector3f& w_primary, const math::Vector3f& w_backup,
                                       const drivers::CompassSensor* compass, float dt) {
    // The magnetometer is a third, independent view of the rotation: a field fixed in
    // the earth turns in the body frame as dm/dt = -w x m. Each estimator's rate (its
    // IMU's gyro minus its own bias estimate) predicts the field over a short window;
    // the one whose prediction misses is using a wrong gyro. A constant or slowly
    // changing magnetic disturbance cancels (only the change over the window counts),
    // and both are compared with the same samples, so a jump hits both alike.
    _rate_age_s += dt;
    if (!compass || !finite3(w_primary) || !finite3(w_backup)) {
        _rate_win_active = false;
        return;
    }
    const math::Vector3f* w[2] = {&w_primary, &w_backup};
    if (_rate_win_active) {
        for (int i = 0; i < 2; ++i) _rate_pred[i] -= w[i]->cross(_rate_pred[i]) * dt;
        _rate_win_s += dt;
    }
    // A compass failover or an in-flight offset relearn steps the measured field: a window
    // spanning it would blame the step on both estimators' rates. Start a new window.
    if (compass != _rate_compass || compass->get_cal_offset().x != _rate_cal.x ||
        compass->get_cal_offset().y != _rate_cal.y || compass->get_cal_offset().z != _rate_cal.z) {
        _rate_compass = compass;
        _rate_cal = compass->get_cal_offset();
        _rate_win_active = false;
    }
    const uint32_t n = compass->sample_count();
    if (n == _rate_mag_count) return;
    _rate_mag_count = n;
    const math::Vector3f m = compass->get_field_gauss();
    const float mn = m.length();
    if (!finite3(m) || mn < 0.05f) {
        _rate_win_active = false;
        return;
    }
    if (_rate_win_active && _rate_win_s >= RATE_WINDOW_S) {
        const float k = std::min(1.0f, _rate_win_s / RATE_TAU_S);
        for (int i = 0; i < 2; ++i) {
            // rate error perpendicular to the field (rad/s), averaged as a vector so
            // magnetometer noise averages out instead of adding a floor
            const math::Vector3f r = (m - _rate_pred[i]) / (mn * _rate_win_s);
            if (finite3(r)) _rate_vec[i] += (r - _rate_vec[i]) * k;
            _rate_err[i] = _rate_vec[i].length();
        }
        _rate_age_s = 0.0f;
        _rate_win_active = false;
    }
    if (!_rate_win_active) {
        _rate_pred[0] = _rate_pred[1] = m;
        _rate_win_s = 0.0f;
        _rate_win_active = true;
    }
}

// Tilt-only angle between two attitudes (angle between their "earth down" in body).
static float tilt_between(const math::Quaternion& a, const math::Quaternion& b) {
    const math::Vector3f da = a.conjugate().rotate_vector(math::Vector3f(0, 0, 1));
    const math::Vector3f db = b.conjugate().rotate_vector(math::Vector3f(0, 0, 1));
    const float c = da.x * db.x + da.y * db.y + da.z * db.z;
    return std::acos(std::max(-1.0f, std::min(1.0f, c)));
}

void SensorFusion::select_estimator(const math::Quaternion& q_primary, bool primary_ok, const math::Vector3f& accel,
                                    float dt) {
    const bool backup_ok = _backup.healthy();
    const math::Quaternion& q_backup = _backup.attitude();
    // IMU dispute: the primary's IMU disagrees with the backup's (both DEGRADED by the
    // sensor manager's gyro consistency check, which can't tell which one is wrong with
    // two IMUs). One of the two estimators is about to go wrong fast: decide quickly.
    auto* imu = _sensors->get_active_imu();
    const bool imu_dispute = imu && _backup_imu && _backup_imu != imu && !_sensors->is_usable(imu);
    const float disagree = (primary_ok && backup_ok) ? tilt_between(q_primary, q_backup) : 0.0f;
    _state.att_disagree_deg = disagree * 180.0f / PI_F;

    // Referee: the measured specific-force direction (active IMU) vs. the direction each
    // estimate predicts, R^T (a - g), with a from GPS when it is believed, else 0.
    const bool kin_ok = _kin_valid && _now_ms - _kin_accel_ms < KIN_ACCEL_MAX_AGE_MS;
    const math::Vector3f a = kin_ok ? _kin_accel : math::Vector3f(0, 0, 0);
    const math::Vector3f sf(a.x, a.y, a.z - G);
    const float fn = accel.length();
    _ref_age_s += dt;
    // A flying multirotor's accelerometer reads thrust + drag: without GPS acceleration
    // there is no reference that belongs to neither estimator (the drag model is the
    // primary's), so the referee pauses and only a NaN primary is replaced.
    const bool ref_usable = kin_ok || !_mc_in_air;
    if (ref_usable && primary_ok && backup_ok && finite3(accel) && fn > 0.5f * G && fn < 1.5f * G &&
        (kin_ok || _state.angular_velocity.length() < REF_MAX_RATE)) {
        // While the IMUs are in dispute the referee must answer fast.
        const float tau = kin_ok ? (imu_dispute ? REF_TAU_DISPUTE_S : REF_TAU_GPS_S) : REF_TAU_NO_GPS_S;
        const float k = std::min(1.0f, dt / tau);
        const math::Quaternion* qs[2] = {&q_primary, &q_backup};
        const math::Vector3f m = accel / fn;
        for (int i = 0; i < 2; ++i) {
            // Low-pass the residual VECTOR (unit directions, body frame), then take its
            // length: GPS-differenced acceleration is noisy and an averaged angle would
            // keep a noise floor of several degrees.
            const math::Vector3f p = qs[i]->conjugate().rotate_vector(sf);
            const float pn = p.length();
            if (pn < 1e-3f) continue;
            _ref_vec[i] += (m - p / pn - _ref_vec[i]) * k;
            const float half = std::min(1.0f, 0.5f * _ref_vec[i].length());
            _ref_err[i] = 2.0f * std::asin(half);
        }
        _ref_age_s = 0.0f;
    }
    _state.att_ref_err_deg[0] = _ref_err[0] * 180.0f / PI_F;
    _state.att_ref_err_deg[1] = _ref_err[1] * 180.0f / PI_F;
    _state.rate_ref_err[0] = _rate_err[0];
    _state.rate_ref_err[1] = _rate_err[1];
    const bool ref_fresh = _ref_age_s < REF_STALE_S;

    uint8_t src = _source;
    if (!primary_ok) {
        src = backup_ok ? 1 : 0;
        _disagree_time = _return_time = 0.0f;
    } else if (!backup_ok) {
        src = 0;
        _disagree_time = _return_time = 0.0f;
    } else if (_source == 0) {
        // (a) the primary's rate is wrong (magnetometer referee): hand over before the
        //     attitude has even had time to diverge;
        const bool rate_fresh = _rate_age_s < RATE_STALE_S;
        const bool rate_worse = rate_fresh && _rate_err[0] > _rate_err[1] + RATE_MARGIN && _rate_err[1] < RATE_OK_MAX;
        _rate_bad_time = rate_worse ? _rate_bad_time + dt : 0.0f;
        // (b) the primary's attitude is wrong (specific-force referee).
        const float margin = (imu_dispute ? DISPUTE_MARGIN_DEG : SWITCH_MARGIN_DEG) * PI_F / 180.0f;
        const float limit = (imu_dispute ? DISPUTE_DEG : SWITCH_DEG) * PI_F / 180.0f;
        const bool primary_worse = ref_fresh && _ref_err[0] > _ref_err[1] + margin;
        _disagree_time = (disagree > limit && primary_worse) ? _disagree_time + dt : 0.0f;
        if (_disagree_time > (imu_dispute ? DISPUTE_TIME_S : SWITCH_TIME_S) || _rate_bad_time > (imu_dispute ? 0.0f : RATE_SWITCH_TIME_S)) {
            src = 1;
            _return_time = 0.0f;
        }
    } else {
        const bool agree = disagree < RETURN_DEG * PI_F / 180.0f && _ref_err[0] < _ref_err[1] + PI_F / 180.0f &&
                           _rate_err[0] < _rate_err[1] + RATE_RETURN_MARGIN;
        _return_time = agree ? _return_time + dt : 0.0f;
        if (_return_time > RETURN_TIME_S) {
            src = 0;
            _disagree_time = _rate_bad_time = 0.0f;
        }
    }
    if (src != _source) {
        _source = src;
        ++_switches;
    }
}

void SensorFusion::learn_gyro_bias() {
    // Correction since the last tick = filter output vs. gyro-only propagation.
    math::Quaternion dq = _attitude_filter.get_quaternion() * _q_pred.conjugate();
    if (dq.q0 < 0.0f) dq = math::Quaternion(-dq.q0, -dq.q1, -dq.q2, -dq.q3);
    const math::Vector3f phi_e(2.0f * dq.q1, 2.0f * dq.q2, 2.0f * dq.q3); // earth frame, rad
    const math::Vector3f phi_b = _q_pred.conjugate().rotate_vector(phi_e);
    if (!finite3(phi_b) || phi_b.length() > BIAS_LEARN_MAX_STEP) return;
    // A gyro reading b too high makes every correction ~ -b*dt in the body frame.
    _gyro_bias -= phi_b * BIAS_GAIN;
    _gyro_bias.x = std::clamp(_gyro_bias.x, -BIAS_MAX_RAD_S, BIAS_MAX_RAD_S);
    _gyro_bias.y = std::clamp(_gyro_bias.y, -BIAS_MAX_RAD_S, BIAS_MAX_RAD_S);
    _gyro_bias.z = std::clamp(_gyro_bias.z, -BIAS_MAX_RAD_S, BIAS_MAX_RAD_S);
}

float SensorFusion::drag_velocity_from_accel(float f) const {
    // Invert f = -(mcoef*v + k*|v|*v), k = rho / (2*bcoef), for one body axis.
    const float a = std::fabs(f);
    float v;
    if (_drag_bcoef > 0.0f) {
        const float k = 0.5f * 1.225f / _drag_bcoef;
        v = (-_drag_mcoef + std::sqrt(_drag_mcoef * _drag_mcoef + 4.0f * k * a)) / (2.0f * k);
    } else {
        v = a / _drag_mcoef;
    }
    return f > 0.0f ? -v : v;
}

void SensorFusion::drag_observer(const math::Vector3f& gyro, const math::Vector3f& accel, bool apply_tilt, float dt) {
    if (!finite3(accel) || dt <= 0.0f) return;
    math::Quaternion q = _attitude_filter.get_quaternion();
    // What the drag model reads off the accelerometer: body X/Y airspeed.
    const math::Vector3f vm(drag_velocity_from_accel(accel.x), drag_velocity_from_accel(accel.y), 0.0f);
    const float vz_meas = _state.altitude_valid ? -_state.vertical_velocity_m_s : 0.0f;

    if (!_drag_active) {
        // Start from the drag-measured velocity (just after take-off it's ~0 anyway).
        _drag_vel = q.rotate_vector(vm);
        _drag_vel.z = vz_meas;
        _drag_innov = math::Vector3f(0, 0, 0);
        _drag_innov_slow = math::Vector3f(0, 0, 0);
        _gust_hold_s = 0.0f;
        _drag_vm_lp = vm;
        _drag_lin_body = math::Vector3f(0, 0, 0);
        _drag_active = true;
        _drag_time_s = 0.0f;
        for (auto& t : _cal) t.active = false;
        _cal_clock = 0.0f;
        return;
    }

    // Attitude-independent body acceleration from the drag model (for the backup and
    // the selector): a_b = d(v_b)/dt + w x v_b, with body Z velocity taken as 0.
    {
        const float k = dt / (DRAG_INNOV_TAU_S + dt);
        const math::Vector3f prev = _drag_vm_lp;
        _drag_vm_lp += (vm - _drag_vm_lp) * k;
        const math::Vector3f dv = (_drag_vm_lp - prev) / dt;
        const math::Vector3f a(dv.x - gyro.z * _drag_vm_lp.y, dv.y + gyro.z * _drag_vm_lp.x, 0.0f);
        _drag_lin_body += (a - _drag_lin_body) * (dt / (0.2f + dt));
    }

    // Accelerometer noise (vibration) from sample-to-sample differences: the motion of
    // the vehicle barely changes between samples, noise does.
    if (_have_prev_accel) {
        const float dx = accel.x - _prev_accel.x, dy = accel.y - _prev_accel.y;
        const float var = 0.25f * (dx * dx + dy * dy); // var(diff) = 2 var; two axes
        _accel_noise_var += (var - _accel_noise_var) * std::min(1.0f, dt / 2.0f);
    }
    _prev_accel = accel;
    _have_prev_accel = true;
    const float noise = std::sqrt(_accel_noise_var);
    const float gs = noise > DRAG_NOISE_REF ? std::max(DRAG_MIN_GAIN_SCALE, std::sqrt(DRAG_NOISE_REF / noise)) : 1.0f;

    // Predict: integrate earth-frame specific force + gravity.
    const math::Vector3f F = q.rotate_vector(accel);
    _drag_vel += (F + math::Vector3f(0, 0, G)) * dt;

    // Innovation in the body frame (drag only constrains body X/Y), low-passed.
    const math::Vector3f vb = q.conjugate().rotate_vector(_drag_vel);
    const math::Vector3f inn(vm.x - vb.x, vm.y - vb.y, 0.0f);
    _drag_innov += (inn - _drag_innov) * (dt / (DRAG_INNOV_TAU_S + dt));
    const math::Vector3f e = q.rotate_vector(_drag_innov);

    // Tilt error the drag model sees in the current attitude: with a tilt error d the
    // integrated velocity drifts at g*d and the observer settles at an innovation of
    // g*d/DRAG_VEL_GAIN. Slowly low-passed (gusts and manoeuvres average out).
    _drag_innov_slow += (_drag_innov - _drag_innov_slow) * (dt / (GUST_SLOW_TAU_S + dt));
    if ((_drag_innov - _drag_innov_slow).length() > GUST_INNOV_JUMP) _gust_hold_s = GUST_HOLD_S;
    else if (_gust_hold_s > 0.0f) _gust_hold_s -= dt;
    if (_drag_time_s > DRAG_SETTLE_S && _gust_hold_s <= 0.0f) {
        const math::Vector3f d(e.x * DRAG_VEL_GAIN * gs / G, e.y * DRAG_VEL_GAIN * gs / G, 0.0f);
        _drag_disagree += (d - _drag_disagree) * (dt / (DRAG_DISAGREE_TAU_S + dt));
    } else {
        _drag_disagree = math::Vector3f(0, 0, 0);
    }
    _state.drag_tilt_disagree_deg = _drag_disagree.length() * 180.0f / PI_F;

    _drag_time_s += dt;
    if (_drag_cal_enabled && _drag_time_s > DRAG_SETTLE_S) drag_calibration(gyro, accel, dt);

    const bool settling = _drag_time_s < DRAG_SETTLE_S;
    _drag_vel += e * ((settling ? DRAG_SETTLE_VEL_GAIN : DRAG_VEL_GAIN * gs) * dt);
    _drag_vel.z += (vz_meas - _drag_vel.z) * (DRAG_VEL_GAIN * dt);
    if (!finite3(_drag_vel)) {
        _drag_active = false;
        return;
    }

    if (!apply_tilt || settling) return;
    const float fn2 = F.length_squared();
    if (fn2 < 0.09f * G * G || vb.length() > DRAG_MAX_AIRSPEED) return; // free fall / outside the model
    // A tilt error d makes the integrated velocity drift at d x F: rotate against it.
    math::Vector3f phi = F.cross(math::Vector3f(e.x, e.y, 0.0f)) * (DRAG_TILT_GAIN * gs * gs * dt / fn2);
    if (_mag_in_use) phi.z = 0.0f; // heading belongs to the magnetometer
    q = math::Quaternion(1.0f, 0.5f * phi.x, 0.5f * phi.y, 0.5f * phi.z) * q;
    q.normalize();
    if (std::isfinite(q.q0) && std::isfinite(q.q1) && std::isfinite(q.q2) && std::isfinite(q.q3)) {
        _attitude_filter.set_quaternion(q);
    }
}

void SensorFusion::drag_calibration(const math::Vector3f& gyro, const math::Vector3f& accel, float dt) {
    // Full NED airspeed from the drag model (body X/Y, low-passed) plus the baro's
    // vertical speed for the unknown body Z part; q is a given attitude.
    const float vz = _state.altitude_valid ? -_state.vertical_velocity_m_s : 0.0f;
    auto drag_vel_ned = [&](const math::Quaternion& q) {
        const math::Vector3f h = q.rotate_vector(math::Vector3f(_drag_vm_lp.x, _drag_vm_lp.y, 0.0f));
        const math::Vector3f z = q.rotate_vector(math::Vector3f(0, 0, 1));
        const float vbz = z.z > 0.5f ? (vz - h.z) / z.z : 0.0f;
        return h + z * vbz;
    };
    // Start a new window every WINDOW / TRACKS seconds, from the current primary attitude.
    _cal_clock += dt;
    const float stagger = DRAG_CAL_WINDOW_S / DRAG_CAL_TRACKS;
    if (_cal_clock >= stagger) {
        _cal_clock -= stagger;
        for (auto& t : _cal) {
            if (t.active) continue;
            t.active = true;
            t.t = 0.0f;
            t.q = _attitude_filter.get_quaternion();
            t.dv_int = math::Vector3f(0, 0, 0);
            t.vm0 = drag_vel_ned(t.q);
            t.a0 = t.q.rotate_vector(accel) + math::Vector3f(0, 0, G);
            break;
        }
    }
    for (auto& t : _cal) {
        if (!t.active) continue;
        if (gyro.length() > BIAS_LEARN_MAX_RATE) { t.active = false; continue; } // flips etc.: drop
        t.q = propagate_gyro(t.q, gyro, dt);
        t.dv_int += (t.q.rotate_vector(accel) + math::Vector3f(0, 0, G)) * dt;
        t.t += dt;
        if (t.t < DRAG_CAL_WINDOW_S) continue;
        t.active = false;
        // The low-passed drag airspeed lags by ~tau * acceleration: undo that, or
        // windows that end mid-manoeuvre would bias the coefficient.
        const math::Vector3f a1 = t.q.rotate_vector(accel) + math::Vector3f(0, 0, G);
        const math::Vector3f dvm = drag_vel_ned(t.q) - t.vm0 + (a1 - t.a0) * DRAG_INNOV_TAU_S;
        const math::Vector3f dvi(t.dv_int.x, t.dv_int.y, 0.0f);   // horizontal only
        const float n2 = dvi.length_squared();
        if (n2 < DRAG_CAL_MIN_DV * DRAG_CAL_MIN_DV || !finite3(dvm) || !finite3(dvi)) continue;
        // drag airspeed = true airspeed * (true mcoef / assumed mcoef)
        const float ratio = (dvm.x * dvi.x + dvm.y * dvi.y) / n2;
        if (!(ratio > 0.5f && ratio < 2.0f)) continue; // gust, take-off, ...: not drag
        const float c_old = _drag_mcoef;
        _drag_mcoef = std::clamp(c_old * std::pow(ratio, DRAG_CAL_GAIN), DRAG_MCOEF_MIN, DRAG_MCOEF_MAX);
        ++_drag_cal_windows;
        // The drag airspeed just changed scale by c_old/c_new. Shift the observer and
        // the other windows by the same amount, so the change is not an innovation
        // (which would kick the tilt).
        const float s = c_old / _drag_mcoef;
        const math::Vector3f dvb((s - 1.0f) * _drag_vm_lp.x, (s - 1.0f) * _drag_vm_lp.y, 0.0f);
        _drag_vel += _attitude_filter.get_quaternion().rotate_vector(dvb);
        _drag_vm_lp.x *= s;
        _drag_vm_lp.y *= s;
        for (auto& o : _cal) {
            if (o.active) o.vm0 = o.vm0 * s;
        }
    }
}

void SensorFusion::mag_heading_correction(const math::Vector3f& mag, float dt) {
    // Tilt-compensated magnetic heading, applied as a rotation about earth "down" only,
    // so magnetic disturbances can never tilt the attitude.
    math::Quaternion q = _attitude_filter.get_quaternion();
    float roll, pitch, yaw;
    q.to_euler(roll, pitch, yaw);
    const float sr = std::sin(roll), cr = std::cos(roll), sp = std::sin(pitch), cp = std::cos(pitch);
    const float mx = mag.x * cp + mag.y * sr * sp + mag.z * cr * sp;
    const float my = mag.y * cr - mag.z * sr;
    if (mx * mx + my * my < 1e-6f) return;
    const float err = wrap_pi(std::atan2(-my, mx) - yaw);
    const float half = 0.5f * std::min(1.0f, MAG_YAW_GAIN * dt) * err;
    const math::Quaternion dq(std::cos(half), 0.0f, 0.0f, std::sin(half));
    q = dq * q;
    q.normalize();
    _attitude_filter.set_quaternion(q);
}

void SensorFusion::gps_tilt_correction(const GpsVel& k) {
    // Store the sample, then look back for one ~GPS_WINDOW_MS older.
    const GpsVel* prev_sample = _gps_count ? &_gps_hist[(_gps_head + GPS_HIST - 1) % GPS_HIST] : nullptr;
    const uint32_t gps_dt_ms = prev_sample ? k.t_ms - prev_sample->t_ms : 0;
    _gps_hist[_gps_head] = k;
    _gps_head = (_gps_head + 1) % GPS_HIST;
    if (_gps_count < GPS_HIST) ++_gps_count;
    if (!prev_sample || gps_dt_ms == 0 || gps_dt_ms > GPS_MAX_WINDOW_MS) return;

    const GpsVel* j = nullptr;
    for (int n = 1; n < _gps_count; ++n) {
        const GpsVel& c = _gps_hist[(_gps_head + GPS_HIST - 1 - n) % GPS_HIST];
        const uint32_t age = k.t_ms - c.t_ms;
        if (age >= GPS_WINDOW_MS) {
            if (age <= GPS_MAX_WINDOW_MS) j = &c;
            break;
        }
    }
    if (!j || j->t_ms < _gps_delay_ms) return;

    // Earth-frame specific force integrated over the same (latency-shifted) window.
    const uint32_t s0 = (j->t_ms - _gps_delay_ms) / SF_BUCKET_MS + 1;
    const uint32_t s1 = (k.t_ms - _gps_delay_ms) / SF_BUCKET_MS + 1;
    if (s1 <= s0 || s1 - s0 >= static_cast<uint32_t>(SF_BUCKETS)) return;
    math::Vector3f f_ins(0, 0, 0);
    for (uint32_t slot = s0; slot < s1; ++slot) {
        const int i = static_cast<int>(slot % SF_BUCKETS);
        if (_sf_slot[i] != slot) return; // gap in IMU data: skip this comparison
        f_ins += _sf_sum[i];
    }

    // What GPS says the specific force integral was: dv - g*T (NED, gravity +z).
    const float T = static_cast<float>((s1 - s0) * SF_BUCKET_MS) * 1e-3f;
    math::Vector3f f_gps = k.v - j->v;
    f_gps.z = (k.has_vz && j->has_vz) ? f_gps.z - G * T : f_ins.z; // no vertical velocity: horizontal only

    // Innovation gate: the GPS velocity change must match what the IMU felt. A tilt
    // error of theta shows up as g*theta here, so this only refuses corrections larger
    // than ~24 deg, i.e. a GPS that jumped (glitch, spoofer), not a tilt to fix.
    {
        const math::Vector3f d = f_gps - f_ins;
        if (std::sqrt(d.x * d.x + d.y * d.y) > GPS_TILT_INNOV_GATE * T) return;
    }

    const float n_ins = f_ins.length(), n_gps = f_gps.length();
    if (n_ins < 0.5f * G * T || n_ins > 1.5f * G * T || n_gps < 0.5f * G * T || n_gps > 1.5f * G * T) return;

    // Rotate the estimate (in the earth frame) so f_ins turns toward f_gps.
    math::Vector3f e = (f_ins / n_ins).cross(f_gps / n_gps);
    if (_mag_in_use) e.z = 0.0f; // heading belongs to the magnetometer
    const math::Vector3f phi = e * std::min(1.0f, GPS_TILT_GAIN * gps_dt_ms * 1e-3f);
    math::Quaternion q = math::Quaternion(1.0f, 0.5f * phi.x, 0.5f * phi.y, 0.5f * phi.z) * _attitude_filter.get_quaternion();
    q.normalize();
    if (!(std::isfinite(q.q0) && std::isfinite(q.q1) && std::isfinite(q.q2) && std::isfinite(q.q3))) return;
    _attitude_filter.set_quaternion(q);

    // The stored integrals were computed with the old attitude: rotate them too, so the
    // next (overlapping) window doesn't count the same error again.
    for (int i = 0; i < SF_BUCKETS; ++i) _sf_sum[i] += phi.cross(_sf_sum[i]);

    _last_gps_corr_ms = _now_ms;
    _have_gps_corr = true;
}

bool SensorFusion::gps_usable() const {
    auto* gps = _sensors ? _sensors->get_active_gps() : nullptr;
    return gps && _sensors->has_healthy_gps() && gps->has_3d_fix();
}

void SensorFusion::update_altitude(float dt) {
    if (!_sensors || !_state.attitude_valid) return;

    // NED z is down, so upward acceleration is -z
    const float accel_z_up = -_state.linear_accel_ned.z;
    _alt_estimator.predict(accel_z_up, dt);

    // Latest GPS altitude, if the fix is usable and not rejected as inconsistent.
    bool gps_alt_new = false;
    float gps_alt_msl = 0.0f;
    if (gps_usable() && !_state.gps_rejected) {
        const auto& d = _sensors->get_active_gps()->get_data();
        gps_alt_msl = d.altitude_msl_m;
        gps_alt_new = d.timestamp_ms != _last_gps_alt_ms && std::isfinite(gps_alt_msl);
        if (gps_alt_new) _last_gps_alt_ms = d.timestamp_ms;
    }

    auto set_wz = [&](float wz) {
        if (_alt_wz != wz) {
            _alt_wz = wz;
            _alt_estimator.set_natural_frequency(wz);
        }
    };

    auto* baro = _sensors->get_active_baro();
    if (baro && _sensors->has_healthy_baro()) {
        float measured_alt = baro->get_altitude_m();
        if (!_baro_ref_set) {
            // altitude is reported relative to the take-off point
            _baro_ref_alt = measured_alt;
            _baro_ref_set = true;
            _baro_ref_src = baro;
            _alt_estimator.reset(0.0f);
        } else if (baro != _baro_ref_src || _state.alt_source != 0) {
            // Failover to another barometer (or back from GPS height): two height sources
            // can disagree by metres (own ground reference, offset, temperature).
            // Re-reference the new one to the current estimate so the altitude stays
            // continuous instead of stepping, which would make ALT_HOLD climb or dive.
            _baro_ref_alt = measured_alt - _alt_estimator.get_altitude();
            _baro_ref_src = baro;
        }
        set_wz(ALT_WZ_BARO);
        _alt_estimator.correct(measured_alt - _baro_ref_alt, dt);
        _state.altitude_valid = true;
        _state.alt_source = 0;
        // Learn where GPS altitude sits relative to our (baro) height, slowly.
        if (gps_alt_new) {
            const float off = gps_alt_msl - _alt_estimator.get_altitude();
            if (!_gps_alt_ref_set) {
                _gps_alt_offset = off;
                _gps_alt_ref_set = true;
            } else {
                _gps_alt_offset += (off - _gps_alt_offset) * std::min(1.0f, 0.1f / GPS_ALT_REF_TAU_S);
            }
        }
    } else if (_gps_alt_ref_set && gps_usable() && !_state.gps_rejected) {
        // Baro lost: GPS altitude is the height reference. GPS height is noisy and wanders
        // by metres over tens of seconds, but GPS (Doppler) vertical velocity is accurate
        // and does not wander. So when the receiver gives a sane vertical velocity, fuse
        // that firmly (velocity and accelerometer bias) and let GPS altitude only bound the
        // long-term drift, with a slow altitude-only pull. Feeding GPS altitude through
        // the full 3rd-order filter instead let its wander and noise into the vertical
        // speed and accel bias, and ALT_HOLD chased it: up to 2.5 m height errors.
        const auto& d = _sensors->get_active_gps()->get_data();
        const float gps_vz_up = -d.velocity_ned.z;
        const bool vz_ok = d.has_velocity_ned && std::isfinite(gps_vz_up) &&
                           std::fabs(gps_vz_up - _alt_estimator.get_vertical_velocity()) < GPS_VZ_GATE;
        if (vz_ok) {
            _alt_estimator.correct_velocity(gps_vz_up, dt, GPS_VZ_GAIN, GPS_VZ_BIAS_GAIN);
            _alt_estimator.correct_altitude_only(gps_alt_msl - _gps_alt_offset, dt, GPS_ALT_GAIN);
        } else {
            // No usable GPS vertical velocity: GPS altitude through a slow filter; the
            // accelerometer carries the short term.
            set_wz(ALT_WZ_GPS);
            _alt_estimator.correct(gps_alt_msl - _gps_alt_offset, dt);
        }
        _state.altitude_valid = true;
        _state.alt_source = 1;
    } else {
        _state.altitude_valid = false;
        _state.alt_source = 255;
    }

    _state.altitude_m = _alt_estimator.get_altitude();
    _state.vertical_velocity_m_s = _alt_estimator.get_vertical_velocity();
    _state.position_ned.z = -_state.altitude_m;
    _state.velocity_ned.z = -_state.vertical_velocity_m_s;
}

void SensorFusion::update_position(float dt) {
    if (!_sensors || !_state.attitude_valid) return;

    auto* gps = _sensors->get_active_gps();
    const bool gps_ok = gps_usable();

    // Dead-reckon with accel between accepted GPS samples, but only briefly: without
    // GPS the integrated accel bias makes velocity grow without bound.
    const bool dead_reckoning = _have_home && _now_ms - _last_gps_ok_ms < DEAD_RECKON_MS;
    if (dead_reckoning) {
        _state.velocity_ned.x += _state.linear_accel_ned.x * dt;
        _state.velocity_ned.y += _state.linear_accel_ned.y * dt;
        _state.position_ned.x += _state.velocity_ned.x * dt;
        _state.position_ned.y += _state.velocity_ned.y * dt;
    } else {
        _state.velocity_ned.x = _state.velocity_ned.y = 0.0f; // unknown
    }

    if (!gps_ok) {
        _state.position_valid = false;
        _state.gps_rejected = false;
        _gps_reject_since_ms = 0;
        _gps_lin_accel = math::Vector3f(0, 0, 0);
        _gps_lin_valid = false;
        return;
    }
    const auto& d = gps->get_data();
    const double R = 6378137.0, d2r = 3.14159265358979323846 / 180.0;
    if (!_have_home) {
        _home_lat = d.latitude_deg;
        _home_lon = d.longitude_deg;
        _have_home = true;
        _state.position_ned.x = _state.position_ned.y = 0.0f;
    }
    const float n = static_cast<float>((d.latitude_deg - _home_lat) * d2r * R);
    const float e = static_cast<float>((d.longitude_deg - _home_lon) * d2r * R * std::cos(_home_lat * d2r));

    if (d.timestamp_ms != _last_gps_ms) {
        _last_gps_ms = d.timestamp_ms;
        if (_gps_tilt_suspect) {
            // Slow spoofing suspected: the GPS is not used again in this flight (the
            // spoofer would just carry on). The GCS has been told; land.
            _state.gps_rejected = true;
            _state.position_valid = _now_ms - _last_gps_ok_ms < DEAD_RECKON_MS;
            return;
        }
        // Consistency with the IMU: while dead reckoning from the last accepted fix, a
        // GPS velocity or position jump the accelerometer didn't feel is a glitch or a
        // spoofer. The gate grows with acceleration (the fix is ~latency old).
        bool reject = false;
        if (dead_reckoning) {
            const float ah = std::sqrt(_state.linear_accel_ned.x * _state.linear_accel_ned.x +
                                       _state.linear_accel_ned.y * _state.linear_accel_ned.y);
            const float vgate = GPS_VEL_GATE + ah * (static_cast<float>(_gps_delay_ms) * 1e-3f + 0.05f);
            const float dvx = d.velocity_ned.x - _state.velocity_ned.x, dvy = d.velocity_ned.y - _state.velocity_ned.y;
            const float dpx = n - _state.position_ned.x, dpy = e - _state.position_ned.y;
            reject = (d.has_velocity_ned && dvx * dvx + dvy * dvy > vgate * vgate) ||
                     dpx * dpx + dpy * dpy > GPS_POS_GATE * GPS_POS_GATE ||
                     !std::isfinite(dvx + dvy + dpx + dpy);
        }
        // Exception: a vehicle that hits the ground (or a wall) stops dead, and the short,
        // clipped impact barely shows in the integrated accelerometer. A fix that says
        // "stopped" near the ground is believed.
        if (reject && !_state.gps_rejected) {
            const float gv2 = d.velocity_ned.x * d.velocity_ned.x + d.velocity_ned.y * d.velocity_ned.y;
            const bool near_ground = !_state.altitude_valid || _state.altitude_m < 2.0f;
            const float dpx = n - _state.position_ned.x, dpy = e - _state.position_ned.y;
            if (near_ground && gv2 < 0.5f * 0.5f && dpx * dpx + dpy * dpy < GPS_POS_GATE * GPS_POS_GATE) {
                reject = false;
                _state.velocity_ned.x = d.velocity_ned.x;
                _state.velocity_ned.y = d.velocity_ned.y;
                _prev_gps_vel = d.velocity_ned;
                _gps_count = _gps_head = 0;
            }
        }
        if (reject) {
            if (!_state.gps_rejected) {
                _state.gps_rejected = true;
                _gps_reject_since_ms = d.timestamp_ms;
                ++_state.gps_glitches;
            }
            // Tilt windows spanning the jump must never be used.
            _gps_count = _gps_head = 0;
            _gps_lin_valid = false;
            _gps_lin_accel = math::Vector3f(0, 0, 0);
            if (d.timestamp_ms - _gps_reject_since_ms < GPS_RESET_MS) {
                // Keep dead reckoning on the IMU (it gives up after DEAD_RECKON_MS).
                _state.position_valid = dead_reckoning;
                return;
            }
            // Inconsistent for GPS_RESET_MS: the GPS is self-consistent, we are not
            // (e.g. it really jumped after multipath). Re-reference to it.
            _state.position_ned.x = n;
            _state.position_ned.y = e;
            _state.velocity_ned.x = d.velocity_ned.x;
            _state.velocity_ned.y = d.velocity_ned.y;
            _prev_gps_vel = d.velocity_ned;
            _last_gps_ok_ms = d.timestamp_ms;
            _state.gps_rejected = false;
            _state.position_valid = true;
            return;
        }
        if (_state.gps_rejected || !dead_reckoning) {
            // First accepted fix after a rejection or a gap: take it as is.
            _state.gps_rejected = false;
            _state.position_ned.x = n;
            _state.position_ned.y = e;
            _state.velocity_ned.x = d.velocity_ned.x;
            _state.velocity_ned.y = d.velocity_ned.y;
            _prev_gps_vel = d.velocity_ned;
        }
        // GPS-derived linear acceleration (horizontal), used to clean the gravity reference
        if (_last_gps_ok_ms != 0) {
            const float gdt = static_cast<float>(d.timestamp_ms - _last_gps_ok_ms) * 1e-3f;
            if (gdt > 0.02f && gdt < 1.0f) {
                math::Vector3f a = (d.velocity_ned - _prev_gps_vel) / gdt;
                a.z = d.has_velocity_ned ? a.z : 0.0f;
                _gps_lin_accel = _gps_lin_accel + (a - _gps_lin_accel) * 0.5f;
                _gps_lin_valid = true;
            }
        }
        gps_tilt_correction(GpsVel{d.timestamp_ms, d.velocity_ned, d.has_velocity_ned});
        _prev_gps_vel = d.velocity_ned;
        _last_gps_ok_ms = d.timestamp_ms;
    }
    if (_state.gps_rejected) {
        _state.position_valid = _now_ms - _last_gps_ok_ms < DEAD_RECKON_MS;
        return;
    }

    const float kp = std::min(1.0f, 0.5f * dt), kv = std::min(1.0f, 1.0f * dt);
    _state.position_ned.x += kp * (n - _state.position_ned.x);
    _state.position_ned.y += kp * (e - _state.position_ned.y);
    _state.velocity_ned.x += kv * (d.velocity_ned.x - _state.velocity_ned.x);
    _state.velocity_ned.y += kv * (d.velocity_ned.y - _state.velocity_ned.y);
    _state.position_valid = true;
}

void SensorFusion::update(float dt) {
    update_attitude(dt);
    update_altitude(dt);
    update_position(dt);
}

} // namespace fusion
} // namespace autopilot
