/**
 * Compass cross-checks, failover and in-flight offset learning (fusion/compass_monitor.hpp).
 *  1. Unit level: scripted compasses + attitude straight into CompassMonitor.
 *  2. Closed loop: the SITL quad with two compasses, interference on one in flight,
 *     the learned offset saved to COMPASS_OFS_* after landing, and the pre-arm check.
 */
#include "fusion/compass_monitor.hpp"
#include "comms/params.hpp"
#include "comms/vehicle_params.hpp"
#include "control/arming_handler.hpp"
#include "hal/posix/posix_hal.hpp"
#include "sitl_rig.hpp"
#include "test_common.hpp"
#include <cmath>
#include <memory>
#include <random>

using namespace autopilot;
using math::Quaternion;
using math::Vector3f;

namespace {
constexpr float PI_F = 3.14159265f;
const Vector3f EARTH(0.2f, 0.0f, 0.4f);   // NED gauss

/** A compass that reads R^T (earth + anomaly) + interference, through the driver calibration. */
class ScriptCompass : public drivers::CompassSensor {
public:
    ScriptCompass(hal::Time* t, const char* n, unsigned seed) : _t(t), _name(n), _rng(seed) {
        _health = drivers::SensorHealth::HEALTHY;
    }
    const char* name() const override { return _name; }
    bool init() override { return true; }
    bool update() override {
        std::normal_distribution<float> nd(0.0f, 0.003f);
        const Vector3f b = q.conjugate().rotate_vector(EARTH + anomaly) + interference;
        _field = apply_calibration(Vector3f(b.x + nd(_rng), b.y + nd(_rng), b.z + nd(_rng)));
        record_success(_t->millis());
        return true;
    }
    const Vector3f& get_field_gauss() const override { return _field; }
    float get_heading_rad() const override { return heading_from_field(_field); }
    Vector3f cal_error() const { return interference - get_cal_offset(); }

    Quaternion q{1, 0, 0, 0};   // true attitude
    Vector3f interference{0, 0, 0};
    Vector3f anomaly{0, 0, 0};

private:
    hal::Time* _t;
    const char* _name;
    std::mt19937 _rng;
    Vector3f _field{0, 0, 0};
};

struct Bench {
    hal::PosixHAL hal;
    drivers::SensorManager sm{&hal};
    fusion::CompassMonitor mon;
    std::shared_ptr<ScriptCompass> a, b;
    float yaw{0.0f}, yaw_rate{0.0f};
    bool armed{false};
    double t{0.0};

    explicit Bench(bool two) {
        hal.time().set_manual_time_mode(true);
        hal.time().advance_time_ms(1000);
        a = std::make_shared<ScriptCompass>(&hal.time(), "MAG_A", 1);
        sm.register_sensor(a);
        if (two) {
            b = std::make_shared<ScriptCompass>(&hal.time(), "MAG_B", 2);
            sm.register_sensor(b);
        }
    }
    // 100 Hz: move, read the compasses, check them. The "estimator" attitude is the truth
    // (the gyro holds it; what the monitor must not do is follow a bad compass).
    void run(double seconds) {
        const double end = t + seconds;
        while (t < end) {
            const float dt = 0.01f;
            yaw += yaw_rate * dt;
            const Quaternion q = Quaternion::from_euler(0.02f, -0.03f, yaw);
            a->q = q;
            if (b) b->q = q;
            sm.set_armed(armed);
            sm.update();
            mon.update(&sm, q, Vector3f(0, 0, yaw_rate), armed, armed, dt);
            hal.time().advance_time_ms(10);
            t += dt;
        }
    }
};

void unit_tests() {
    std::printf("== a sudden disturbance on one of two compasses ==\n");
    {
        Bench k(true);
        k.run(3.0);   // ground: Earth field reference
        CHECK(k.mon.reference_valid());
        CHECK_NEAR(k.mon.field_reference().length(), EARTH.length(), 0.01);
        k.armed = true;
        k.run(2.0);
        CHECK(k.mon.inconsistent_mask() == 0);
        CHECK(k.sm.get_active_compass() == k.a.get());
        k.a->interference = Vector3f(0.25f, 0.1f, 0.0f);
        k.run(0.02);
        CHECK(!k.mon.sample_ok(k.a.get()));      // not fused from the first sample
        CHECK(k.mon.sample_ok(k.b.get()));
        k.run(0.6);
        CHECK(k.mon.inconsistent_mask() == 1u);  // declared after FAIL_TIME_S
        k.run(0.05);
        CHECK(k.sm.get_active_compass() == k.b.get());   // failover
        // Pair measurement (other compass = reference): learned without turning.
        k.run(8.0);
        CHECK(k.mon.status(0).relearns >= 1);
        CHECK(k.a->cal_error().length() < 0.01f);
        k.run(4.0);
        CHECK(k.mon.inconsistent_mask() == 0);   // compass A trusted again
        CHECK(k.mon.status(1).relearns == 0);    // B left alone
        std::printf("  A calibration error left %.4f G, relearns %u\n", k.a->cal_error().length(), k.mon.status(0).relearns);
    }

    std::printf("== a single compass needs a turn to learn ==\n");
    {
        Bench k(false);
        k.run(3.0);
        k.armed = true;
        k.run(2.0);
        k.a->interference = Vector3f(-0.15f, 0.2f, 0.0f);
        k.run(8.0);   // hovering on one heading: body-fixed and ground-fixed look the same
        CHECK(k.mon.inconsistent_mask() == 1u);
        CHECK(k.mon.status(0).relearns == 0);
        k.yaw_rate = 1.0f;   // one turn
        k.run(2.0 * PI_F);
        k.yaw_rate = 0.0f;
        k.run(6.0);
        CHECK(k.mon.status(0).relearns >= 1);
        CHECK(k.a->cal_error().length() < 0.015f);
        CHECK(k.mon.inconsistent_mask() == 0);
        std::printf("  calibration error left %.4f G after one turn\n", k.a->cal_error().length());
    }

    std::printf("== a ground-fixed anomaly is not an offset ==\n");
    {
        Bench k(true);
        k.run(3.0);
        k.armed = true;
        k.run(2.0);
        k.a->anomaly = k.b->anomaly = Vector3f(-0.15f, 0.15f, 0.0f);
        k.run(2.0);
        CHECK(k.mon.inconsistent_mask() == 3u);  // both left out, heading coasts
        k.yaw_rate = 1.0f;
        k.run(2.0 * PI_F);
        k.yaw_rate = 0.0f;
        k.run(4.0);
        CHECK(k.mon.total_relearns() == 0);
        CHECK(k.a->get_cal_offset().length() < 1e-6f);
        k.a->anomaly = k.b->anomaly = Vector3f(0, 0, 0);
        k.run(4.0);
        CHECK(k.mon.inconsistent_mask() == 0);
    }

    std::printf("== on the ground: two compasses that disagree ==\n");
    {
        Bench k(true);
        k.run(3.0);
        k.b->interference = Vector3f(0.0f, 0.15f, 0.0f);   // e.g. new wiring near B
        k.run(1.0);
        CHECK(k.mon.inconsistent_mask() == 2u);  // B: off the reference; the primary keeps working
        CHECK(k.sm.verdict(k.b.get()) == drivers::SensorHealth::DEGRADED);
        CHECK(k.mon.sample_ok(k.a.get()));
    }

    std::printf("== saved offsets ==\n");
    {
        Bench k(true);   // compasses registered, but the monitor has not seen them yet
        k.mon.set_saved_offset_axis(1, 1, 0.12f);
        k.mon.set_saved_offset_axis(0, 0, -0.05f);
        k.run(0.1);
        CHECK_NEAR(k.b->get_cal_offset().y, 0.12f, 1e-6);
        CHECK_NEAR(k.a->get_cal_offset().x, -0.05f, 1e-6);
        k.mon.set_saved_offset_axis(0, 2, 0.03f);   // compass present: applied at once, x kept
        CHECK_NEAR(k.a->get_cal_offset().x, -0.05f, 1e-6);
        CHECK_NEAR(k.a->get_cal_offset().z, 0.03f, 1e-6);
        Vector3f o;
        CHECK(k.mon.current_offset(1, o) && std::fabs(o.y - 0.12f) < 1e-6f);
        CHECK(!k.mon.current_offset(2, o));
    }
}

void closed_loop() {
    using sitl::Rig;
    std::printf("== SITL: interference on compass 1 in flight, saved after landing ==\n");
    Rig r(false);
    auto mag2 = std::make_shared<sim::SimCompass>(&r.ctx, "SIM_MAG2");
    r.vm->get_sensors()->register_sensor(mag2);
    std::shared_ptr<sim::SimCompass> mag1;
    for (const auto& s : r.vm->get_sensors()->get_all_sensors())
        if (s.get() != mag2.get() && s->type() == drivers::SensorType::MAGNETOMETER)
            mag1 = std::static_pointer_cast<sim::SimCompass>(s);
    CHECK(mag1 != nullptr);
    comms::ParamStore ps;
    comms::register_vehicle_params(ps, *r.vm);
    r.uav->set_mode(vehicles::UAVFlightMode::ALT_HOLD);
    r.run(2.0);
    std::string err;
    CHECK(r.vm->arm(err));
    r.rc[3] = 0.8f; r.run(3.0);
    r.rc[3] = 0.5f; r.run(3.0);
    const auto* fu = r.vm->get_fusion();
    mag1->interference = sim::V3(0.2, -0.15, 0.05);
    double worst_yaw = 0.0;
    for (int i = 0; i < 4000; ++i) {   // 16 s
        r.step();
        const double e = std::fabs(std::remainder(r.vm->get_latest_state().euler_rad.z - r.quad.yaw(), 2.0 * M_PI));
        worst_yaw = std::fmax(worst_yaw, e * sitl::RAD2DEG);
    }
    std::printf("  worst heading error %.2f deg, compass 1 error left %.4f G, relearns %u\n", worst_yaw,
                mag1->calibration_error().length(), fu->compass_monitor().status(0).relearns);
    CHECK(worst_yaw < 3.0);
    CHECK(r.vm->get_sensors()->get_active_compass() == mag2.get());
    CHECK(fu->compass_monitor().status(0).relearns >= 1);
    CHECK(mag1->calibration_error().length() < 0.02f);
    CHECK(fu->get_state().mag_inconsistent == 0);
    // Land, disarm, and the learned offset goes into the parameters.
    r.rc[3] = 0.1f; r.run(8.0);
    r.rc[3] = 0.0f; r.run(1.0);
    comms::sync_learned_params(ps, *r.vm);   // still armed: nothing written
    CHECK(ps.value(ps.find("COMPASS_OFS_X")) == 0.0f);
    r.vm->disarm();
    comms::sync_learned_params(ps, *r.vm);
    CHECK_NEAR(ps.value(ps.find("COMPASS_OFS_X")), 0.2f, 0.02);
    CHECK_NEAR(ps.value(ps.find("COMPASS_OFS_Y")), -0.15f, 0.02);
    CHECK(ps.value(ps.find("COMPASS2_OFS_X")) == 0.0f);
    std::printf("  saved COMPASS_OFS = %.3f %.3f %.3f\n", ps.value(ps.find("COMPASS_OFS_X")),
                ps.value(ps.find("COMPASS_OFS_Y")), ps.value(ps.find("COMPASS_OFS_Z")));

    // Next boot: the parameter is applied to the driver.
    {
        Rig r2(false);
        comms::ParamStore ps2;
        comms::register_vehicle_params(ps2, *r2.vm);
        CHECK(ps2.set("COMPASS_OFS_Y", -0.15f) == comms::ParamStore::SetResult::OK);
        r2.run(0.1);
        drivers::CompassSensor* c = r2.vm->get_sensors()->get_active_compass();
        CHECK(c && std::fabs(c->get_cal_offset().y + 0.15f) < 1e-6f);
        CHECK(ps2.set("COMPASS_LEARN", 0.0f) == comms::ParamStore::SetResult::OK);
        CHECK(!r2.vm->get_fusion()->compass_monitor().learning_enabled());
    }

    std::printf("== pre-arm: an inconsistent compass blocks arming ==\n");
    {
        Rig r3(false);
        auto m2 = std::make_shared<sim::SimCompass>(&r3.ctx, "SIM_MAG2");
        r3.vm->get_sensors()->register_sensor(m2);
        r3.uav->set_mode(vehicles::UAVFlightMode::ALT_HOLD);
        r3.run(2.0);
        m2->interference = sim::V3(0.0, 0.2, 0.0);
        r3.run(1.5);
        std::string why;
        CHECK(!r3.vm->arm(why));
        std::printf("  refused: %s\n", why.c_str());
        CHECK(why.find("Compass inconsistent") != std::string::npos);
        m2->interference = sim::V3(0, 0, 0);
        r3.run(4.0);
        CHECK(r3.vm->arm(why));
    }
}
} // namespace

int main() {
    unit_tests();
    closed_loop();
    return test::finish("test_compass_monitor");
}
