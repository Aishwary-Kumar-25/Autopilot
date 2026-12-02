/**
 * Dissimilar backup attitude estimator (fusion/backup_ekf.hpp) and the selector in
 * SensorFusion that hands over to it.
 *
 *   1. BackupEkf on its own: converges from a wrong start, learns a gyro bias at
 *      rest (tilt axes from the accelerometer, yaw from the compass), keeps a
 *      magnetic disturbance out of roll/pitch, and uses GPS acceleration so a
 *      steady acceleration isn't read as tilt.
 *   2. SITL, GPS: a 14 deg/s gyro offset on the main IMU (below the IMU consistency
 *      limit) used to tilt the quad over. The backup on IMU1 must take over within
 *      3 s, the rate loop must use IMU1, and the quad keeps hovering.
 *   3. SITL, no GPS: the same, judged by the magnetometer rate check.
 *   4. SITL: a 46 deg/s offset (both IMUs DEGRADED, the sensor manager can't tell
 *      which is wrong) used to stop the motors. Now the flight goes on.
 *   5. SITL: no switch in a normal flight with manoeuvres and wind.
 */
#include "fusion/backup_ekf.hpp"
#include "tests/sitl_rig.hpp"
#include "tests/test_common.hpp"
#include <cmath>
#include <cstdio>

using namespace autopilot;
using namespace autopilot::sitl;

namespace {
constexpr float G = 9.80665f;
constexpr float D2R = 3.14159265f / 180.0f;

float tilt_deg(const math::Quaternion& q) {
    const math::Vector3f d = q.conjugate().rotate_vector(math::Vector3f(0, 0, 1));
    return std::acos(std::fmax(-1.0f, std::fmin(1.0f, d.z))) / D2R;
}

void backup_alone() {
    std::printf("== BackupEkf alone ==\n");
    const math::Vector3f level_f(0, 0, -G);
    const math::Vector3f mag(0.2f, 0.0f, 0.4f); // level, facing north

    {
        fusion::BackupEkf ekf;
        ekf.init(math::Quaternion::from_euler(20.0f * D2R, -10.0f * D2R, 0.0f), true);
        for (int i = 0; i < 1000; ++i) ekf.update(math::Vector3f(0, 0, 0), level_f, &mag, nullptr, false, 0.01f);
        std::printf("  wrong start (20, -10 deg): tilt after 10 s %.2f deg\n", tilt_deg(ekf.attitude()));
        CHECK(ekf.healthy());
        CHECK(tilt_deg(ekf.attitude()) < 1.0f);
    }
    {
        fusion::BackupEkf ekf;
        ekf.init(math::Quaternion(1, 0, 0, 0), true);
        const math::Vector3f bias(0.05f, -0.03f, 0.02f);
        for (int i = 0; i < 9000; ++i) ekf.update(bias, level_f, &mag, nullptr, false, 0.01f);
        const auto& b = ekf.gyro_bias();
        float r, p, y;
        ekf.attitude().to_euler(r, p, y);
        std::printf("  gyro bias at rest: est (%.4f %.4f %.4f) true (%.4f %.4f %.4f), tilt %.2f, yaw %.2f deg\n", b.x, b.y,
                    b.z, bias.x, bias.y, bias.z, tilt_deg(ekf.attitude()), y / D2R);
        CHECK_NEAR(b.x, bias.x, 0.005);
        CHECK_NEAR(b.y, bias.y, 0.005);
        CHECK_NEAR(b.z, bias.z, 0.005);
        CHECK(tilt_deg(ekf.attitude()) < 1.0f);
        CHECK(std::fabs(y) < 2.0f * D2R);
    }
    {
        fusion::BackupEkf ekf;
        ekf.init(math::Quaternion(1, 0, 0, 0), true);
        for (int i = 0; i < 500; ++i) ekf.update(math::Vector3f(0, 0, 0), level_f, &mag, nullptr, false, 0.01f);
        const math::Vector3f bad_mag = mag + math::Vector3f(0.3f, -0.3f, 0.0f); // steel roof
        float worst = 0.0f;
        for (int i = 0; i < 2000; ++i) {
            ekf.update(math::Vector3f(0, 0, 0), level_f, &bad_mag, nullptr, false, 0.01f);
            worst = std::fmax(worst, tilt_deg(ekf.attitude()));
        }
        float r, p, y;
        ekf.attitude().to_euler(r, p, y);
        std::printf("  compass disturbance: worst tilt %.3f deg, heading moved to %.1f deg\n", worst, y / D2R);
        CHECK(worst < 0.3f);
        CHECK(std::fabs(y) > 10.0f * D2R); // the heading does follow the (wrong) compass
    }
    {
        // Level, accelerating north at 3 m/s^2: the accelerometer reads (3, 0, -g).
        fusion::BackupEkf ekf;
        ekf.init(math::Quaternion(1, 0, 0, 0), true);
        const math::Vector3f f(3.0f, 0.0f, -G);
        const math::Vector3f a_ned(3.0f, 0.0f, 0.0f);
        for (int i = 0; i < 1000; ++i) ekf.update(math::Vector3f(0, 0, 0), f, &mag, &a_ned, false, 0.01f);
        std::printf("  3 m/s^2 acceleration with GPS acceleration: tilt %.2f deg (accel alone would say %.1f)\n",
                    tilt_deg(ekf.attitude()), std::atan2(3.0f, G) / D2R);
        CHECK(tilt_deg(ekf.attitude()) < 1.0f);
    }
    {
        fusion::BackupEkf ekf;
        ekf.init(math::Quaternion(1, 0, 0, 0), true);
        const float nan = std::nanf("");
        ekf.update(math::Vector3f(nan, 0, 0), level_f, &mag, nullptr, false, 0.01f);
        ekf.update(math::Vector3f(0, 0, 0), math::Vector3f(nan, 0, 0), &mag, nullptr, false, 0.01f);
        CHECK(ekf.healthy());
    }
}

void hover(Rig& r) {
    r.uav->set_mode(vehicles::UAVFlightMode::ALT_HOLD);
    r.run(1.0);
    std::string err;
    CHECK(r.vm->arm(err));
    r.rc[3] = 0.8f;
    r.run(2.5);
    r.rc[3] = 0.5f;
    r.run(6.0);
}

struct FaultResult {
    double switch_after_s{-1.0};
    double max_tilt_deg{0.0};
    double end_err_deg{0.0};
    double rate_err{0.0};  // |state rate - true rate| at the end (rad/s)
    bool flying{false};
};

FaultResult gyro_fault(bool gps, bool big_offset, const math::Vector3f& offset) {
    Rig r(true);
    r.quad.wind = sim::V3(2.0, 0.0, 0.0);
    hover(r);
    CHECK(r.vm->get_latest_state().attitude_source == 0);
    auto* fusion = r.vm->get_fusion();
    CHECK(fusion->backup_imu() == r.imu1.get());
    if (!gps) {
        r.gps->set_fault(sim::Fault::DROPOUT); // GPS lost before the fault
        r.run(3.0);
    }
    if (big_offset) {
        r.imu0->set_fault(sim::Fault::GYRO_OFFSET);
    } else {
        r.imu0->gyro_bias = offset;
    }
    FaultResult out;
    const double t0 = r.t;
    while (r.t < t0 + 15.0) {
        r.step();
        if (out.switch_after_s < 0 && r.vm->get_latest_state().attitude_source == 1) out.switch_after_s = r.t - t0;
        out.max_tilt_deg = std::fmax(out.max_tilt_deg,
                                     std::fmax(std::fabs(r.quad.roll()), std::fabs(r.quad.pitch())) * RAD2DEG);
    }
    const auto& st = r.vm->get_latest_state();
    out.end_err_deg = r.est_err_deg();
    const math::Vector3f w_true(float(r.quad.omega.x), float(r.quad.omega.y), float(r.quad.omega.z));
    out.rate_err = (st.angular_velocity - w_true).length();
    out.flying = r.vm->is_armed() && !r.quad.on_ground && r.quad.altitude() > 2.0;
    return out;
}

void report(const char* name, const FaultResult& f) {
    std::printf("  %-34s backup after %.2f s, max true tilt %4.1f deg, end err %.2f deg, rate err %.3f rad/s, flying %d\n",
                name, f.switch_after_s, f.max_tilt_deg, f.end_err_deg, f.rate_err, f.flying);
}
} // namespace

int main() {
    backup_alone();

    std::printf("== SITL: gyro fault on the main IMU ==\n");
    {
        const FaultResult f = gyro_fault(true, false, math::Vector3f(0.25f, 0.0f, 0.0f));
        report("0.25 rad/s, GPS", f);
        CHECK(f.switch_after_s > 0.0 && f.switch_after_s < 3.0);
        CHECK(f.max_tilt_deg < 25.0);
        CHECK(f.end_err_deg < 3.0);
        CHECK(f.rate_err < 0.1);  // the rate loop runs on IMU1 now
        CHECK(f.flying);
    }
    {
        const FaultResult f = gyro_fault(true, false, math::Vector3f(0.12f, -0.15f, 0.0f));
        report("0.19 rad/s on two axes, GPS", f);
        CHECK(f.switch_after_s > 0.0 && f.switch_after_s < 3.0);
        CHECK(f.max_tilt_deg < 25.0);
        CHECK(f.end_err_deg < 3.0);
        CHECK(f.flying);
    }
    {
        const FaultResult f = gyro_fault(false, false, math::Vector3f(0.25f, 0.0f, 0.0f));
        report("0.25 rad/s, no GPS (compass rate)", f);
        CHECK(f.switch_after_s > 0.0 && f.switch_after_s < 3.0);
        CHECK(f.max_tilt_deg < 25.0);
        CHECK(f.end_err_deg < 3.0);
        CHECK(f.flying);
    }
    {
        const FaultResult f = gyro_fault(true, true, math::Vector3f());
        report("0.8 rad/s (both IMUs DEGRADED)", f);
        CHECK(f.switch_after_s > 0.0 && f.switch_after_s < 1.0);
        CHECK(f.max_tilt_deg < 25.0);
        CHECK(f.end_err_deg < 3.0);
        CHECK(f.flying);
    }

    std::printf("== SITL: the primary comes back once its IMU is good again ==\n");
    {
        Rig r(true);
        hover(r);
        r.imu0->gyro_bias = math::Vector3f(0.25f, 0.0f, 0.0f);
        r.run(5.0);
        CHECK(r.vm->get_latest_state().attitude_source == 1);
        r.imu0->gyro_bias = math::Vector3f(0, 0, 0); // transient (e.g. a shock) is over
        double back_after = -1.0;
        const double t0 = r.t;
        while (r.t < t0 + 30.0) {
            r.step();
            if (back_after < 0 && r.vm->get_latest_state().attitude_source == 0) back_after = r.t - t0;
        }
        const auto* fusion = r.vm->get_fusion();
        std::printf("  primary back after %.1f s, %u switches in total, end err %.2f deg\n", back_after,
                    fusion->estimator_switches(), r.est_err_deg());
        CHECK(back_after > fusion::SensorFusion::RETURN_TIME_S && back_after < 25.0);
        CHECK(fusion->estimator_switches() == 2);
        CHECK(r.est_err_deg() < 2.0);
    }

    std::printf("== SITL: no false switch ==\n");
    {
        Rig r(true);
        r.quad.wind = sim::V3(4.0, -2.0, 0.0);
        hover(r);
        const float phases[][3] = {{0.6f, 0, 0}, {0, -0.6f, 0}, {0, 0.6f, 0.5f}, {-0.6f, 0.3f, 0}, {0, 0, 0}};
        double worst = 0.0;
        for (const auto& ph : phases) {
            r.rc[0] = ph[0];
            r.rc[1] = ph[1];
            r.rc[2] = ph[2];
            const double end = r.t + 4.0;
            while (r.t < end) {
                r.step();
                worst = std::fmax(worst, r.vm->get_latest_state().att_disagree_deg);
            }
        }
        const auto* fusion = r.vm->get_fusion();
        std::printf("  manoeuvres in 4.5 m/s wind: %u switches, worst primary/backup disagreement %.1f deg\n",
                    fusion->estimator_switches(), worst);
        CHECK(fusion->estimator_switches() == 0);
        CHECK(worst < fusion::SensorFusion::SWITCH_DEG);
    }
    return test::finish("test_backup_estimator");
}
