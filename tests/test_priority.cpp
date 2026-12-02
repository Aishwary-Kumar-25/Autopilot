/**
 * Priority tiers for pub/sub topics and scheduler tasks (system/priority.hpp).
 *
 * The CPU is simulated: every task "costs" time by advancing the HAL's manual
 * clock, so the tests are exact and repeatable.
 *
 *  1. Topics carry a tier and a deadline; the registry counts deadline misses
 *     per tier and flags stale CRITICAL data.
 *  2. Overload: a 400 Hz flight loop plus GCS, logging and a 30 ms settings
 *     flush. The old single-tier scheduler (everything NORMAL) lets the flush
 *     and the bursts delay the flight loop; with tiers the flight loop never
 *     starts late and the lower tiers still get the time that is left.
 *  3. Unknown run times are learned; max_wait gives bounded starvation.
 *  4. Closed loop: the real flight stack flying the SITL quad, scheduled with
 *     the same competing work. Tiered: the flight-loop period never stretches
 *     and the state topic never misses its deadline.
 */
#include "system/pubsub.hpp"
#include "system/scheduler.hpp"
#include "tests/sitl_rig.hpp"
#include "tests/test_common.hpp"
#include <cmath>
#include <algorithm>
#include <cstdio>

using namespace autopilot;
using system::Priority;

namespace {

void test_topic_qos() {
    std::printf("[topic tiers, deadlines and the registry]\n");
    system::Topic<int> imu("imu", Priority::CRITICAL, 5000);
    system::Topic<int> telem("telemetry", Priority::NORMAL, 200000);
    system::Topic<int> legacy;   // default: NORMAL, no deadline
    CHECK(imu.priority() == Priority::CRITICAL && legacy.priority() == Priority::NORMAL);
    system::TopicRegistry reg;
    CHECK(reg.add(imu) && reg.add(telem) && reg.add(legacy) && reg.add(imu));
    CHECK(reg.size() == 3);

    auto sub = imu.subscribe();
    uint64_t now = 1000000;
    reg.check(now);
    CHECK(reg.critical_ok());              // never published yet: not "stale"
    for (int i = 0; i < 10; ++i) {         // 1 kHz IMU
        imu.publish(i, now);
        telem.publish(i, now);
        legacy.publish(i);
        now += 1000;
        reg.check(now);
    }
    CHECK(reg.critical_ok());
    CHECK(!sub.stale(now) && sub.age_us(now) == 1000);
    now += 8000;                           // IMU publisher starved for 9 ms > 5 ms deadline
    reg.check(now);
    CHECK(!reg.critical_ok());
    CHECK(sub.stale(now));
    CHECK(reg.tier(Priority::CRITICAL).misses == 1 && reg.tier(Priority::CRITICAL).stale_now == 1);
    CHECK(reg.tier(Priority::NORMAL).misses == 0);   // 9 ms is fine for telemetry
    now += 1000;
    reg.check(now);
    CHECK(reg.tier(Priority::CRITICAL).misses == 1); // one stale episode = one miss
    imu.publish(99, now);
    reg.check(now);
    CHECK(reg.critical_ok());
    CHECK(reg.tier(Priority::CRITICAL).worst_age_us == 10000);
    int v = 0;
    CHECK(sub.copy(v) && v == 99);         // data path unchanged
    std::printf("  CRITICAL misses %u, worst gap %u us\n", reg.tier(Priority::CRITICAL).misses,
                reg.tier(Priority::CRITICAL).worst_age_us);
}

struct LoadResult {
    uint32_t flight_runs, flight_overruns, flight_max_late_us;
    uint32_t gcs_runs, log_runs, flush_runs, flush_shed;
};

/**
 * 2 s of a busy flight controller on a simulated CPU:
 *   flight  400 Hz, 400 us                 (CRITICAL)
 *   gcs      50 Hz, 600 us, every 10th run a 3 ms burst (param download)  (HIGH)
 *   logger  100 Hz, 900 us                 (NORMAL)
 *   flush     2 Hz, 30 ms (settings / flash) (LOW)
 * tiered = false: all NORMAL (the old scheduler).
 */
LoadResult run_load(bool tiered) {
    hal::PosixHAL hal;
    hal.time().set_manual_time_mode(true);
    auto& clk = hal.time();
    system::Scheduler s(&clk);
    int gcs_calls = 0;
    auto P = [&](Priority p) { return tiered ? p : Priority::NORMAL; };
    s.add_task("flight", [&] { clk.delay_us(400); }, 400, P(Priority::CRITICAL), 400);
    s.add_task("gcs", [&] { clk.delay_us(++gcs_calls % 10 == 0 ? 3000 : 600); }, 50, P(Priority::HIGH), 600);
    s.add_task("logger", [&] { clk.delay_us(900); }, 100, P(Priority::NORMAL), 900);
    s.add_task("flush", [&] { clk.delay_us(30000); }, 2, P(Priority::LOW), 30000);
    const uint64_t end = clk.micros() + 2000000;
    while (clk.micros() < end) {
        s.run();
        clk.delay_us(50);   // main-loop poll granularity
    }
    const auto& t = s.tasks();
    return {t[0].runs, t[0].overruns, t[0].max_late_micros, t[1].runs, t[2].runs, t[3].runs, t[3].shed};
}

void test_overload() {
    std::printf("[overload: flight loop vs GCS bursts, logging and a 30 ms flash write]\n");
    const LoadResult old = run_load(false);
    const LoadResult tier = run_load(true);
    for (const auto* r : {&old, &tier}) {
        std::printf("  %-11s flight %u runs (want 800), %u overruns, worst start delay %5u us | gcs %u, log %u, flush %u (shed %u)\n",
                    r == &old ? "single tier" : "tiered", r->flight_runs, r->flight_overruns, r->flight_max_late_us,
                    r->gcs_runs, r->log_runs, r->flush_runs, r->flush_shed);
    }
    // The hazard is real with one tier: the flight loop starts late, by up to the flush.
    CHECK(old.flight_max_late_us > 20000);
    CHECK(old.flight_overruns > 0);
    CHECK(old.flight_runs < 790);
    // Tiered: flight loop on time, every time.
    CHECK(tier.flight_runs >= 799 && tier.flight_runs <= 801);
    CHECK(tier.flight_overruns == 0);
    CHECK(tier.flight_max_late_us <= 50 + 3000 - 600);   // poll step + one undeclared GCS burst overrun at most
    // ...and the lower tiers still get the time left over.
    CHECK(tier.gcs_runs >= 99);
    CHECK(tier.log_runs >= 195);
    CHECK(tier.flush_runs == 0 && tier.flush_shed > 0);   // a 30 ms job never fits a 2.5 ms flight period
}

void test_learning_and_max_wait() {
    std::printf("[unknown cost is learned; max_wait bounds starvation]\n");
    hal::PosixHAL hal;
    hal.time().set_manual_time_mode(true);
    auto& clk = hal.time();
    system::Scheduler s(&clk);
    s.add_task("flight", [&] { clk.delay_us(500); }, 400, Priority::CRITICAL, 500);
    // No declared budget: the first run is a surprise, after that it is known.
    const int slow = s.add_task("diag", [&] { clk.delay_us(4000); }, 10, Priority::LOW);
    // Same cost, but must run at least every 0.5 s even if that stretches the loop.
    const int must = s.add_task("must", [&] { clk.delay_us(4000); }, 10, Priority::LOW, 4000, 500000);
    const uint64_t end = clk.micros() + 3000000;
    while (clk.micros() < end) { s.run(); clk.delay_us(50); }
    const auto& d = s.tasks()[static_cast<size_t>(slow)];
    const auto& m = s.tasks()[static_cast<size_t>(must)];
    std::printf("  diag: %u runs (learned cost %u us), shed %u | must: %u runs, %u forced | flight overruns %u\n",
                d.runs, d.est_run_micros, d.shed, m.runs, m.forced, s.tasks()[0].overruns);
    CHECK(d.runs == 1 && d.est_run_micros >= 4000);   // ran once, learned, then waits
    CHECK(m.runs >= 5 && m.runs <= 7 && m.forced == m.runs);   // every 0.5 s over 3 s
    CHECK(s.add_task("bad", [] {}, 0) == -1);
}

void test_single_tier_unchanged() {
    std::printf("[no CRITICAL task: same as the old scheduler]\n");
    hal::PosixHAL hal;
    hal.time().set_manual_time_mode(true);
    system::Scheduler s(&hal.time());
    int a = 0, b = 0;
    s.add_task("a", [&] { ++a; }, 400);
    s.add_task("b", [&] { ++b; }, 50, Priority::LOW);
    for (int i = 0; i < 3334; ++i) { s.run(); hal.time().delay_us(300); }
    CHECK(a >= 399 && a <= 401);
    CHECK(b >= 49 && b <= 51);
    CHECK(s.tasks()[1].shed == 0);
}

// ---------------- closed loop ----------------

struct FlightResult {
    double max_period_ms{0};     // longest gap between two flight-loop runs
    uint32_t state_misses{0};    // CRITICAL topic deadline misses seen by the monitor
    double max_pitch_deg{0};     // cross-axis upset during the roll doublets
    double alt_err_m{0};         // worst altitude error from the hold target
    bool flew{false};
    uint32_t flush_runs{0}, gcs_runs{0};
};

/**
 * The real flight stack (Rig: VehicleManager + SITL quad), but scheduled like a
 * flight controller: physics follows the simulated CPU clock, and the flight
 * loop gets dt from it. Competing work: GCS (HIGH, 0.5-1 ms, parameter download bursts),
 * logger (NORMAL, 1.5 ms), settings flush (LOW, 150 ms at 1 Hz).
 */
FlightResult fly_scheduled(bool tiered) {
    sitl::Rig r;
    FlightResult out;
    auto& clk = r.hal.time();
    system::Scheduler s(&clk);
    auto P = [&](Priority p) { return tiered ? p : Priority::NORMAL; };
    uint64_t phys_us = clk.micros(), last_flight_us = 0;
    double max_gap = 0;
    bool measuring = false;
    // Physics catches up with the CPU clock, motors holding their last output.
    auto catch_up = [&] {
        double cmd[sim::QuadModel::MAX_MOTORS]{};
        for (int i = 0; i < r.quad.n_motors; ++i) {
            const uint16_t us = r.hal.pwm().is_enabled() ? r.hal.pwm().get_channel(i) : 1000;
            cmd[i] = (static_cast<double>(us) - 1000.0) / 1000.0;
        }
        while (phys_us + 1000 <= clk.micros()) {
            r.quad.step(cmd, 1e-3);
            phys_us += 1000;
            // 1 kHz timer interrupt: the topic monitor runs outside the cooperative
            // loop, so it sees a stalled flight loop while the stall is going on.
            r.vm->topics().check(phys_us);
        }
    };
    s.add_task("flight", [&] {
        catch_up();
        const uint64_t now = clk.micros();
        const float dt = last_flight_us ? float(now - last_flight_us) * 1e-6f : 0.004f;
        if (measuring && last_flight_us) max_gap = std::fmax(max_gap, (now - last_flight_us) * 1e-3);
        last_flight_us = now;
        r.vm->set_user_inputs(r.rc[0], r.rc[1], r.rc[2], r.rc[3]);
        r.vm->step(std::fmin(dt, 0.1f));
        clk.delay_us(500);
    }, 250, P(Priority::CRITICAL), 500);
    // GCS: 0.5 ms per call, plus a 6 ms parameter download every half second that a
    // well-behaved task works off in chunks of at most 1 ms per call.
    int gcs_calls = 0;
    uint32_t gcs_backlog_us = 0;
    s.add_task("gcs", [&] {
        if (++gcs_calls % 25 == 0) gcs_backlog_us += 6000;
        const uint32_t chunk = std::min<uint32_t>(gcs_backlog_us, 500);
        gcs_backlog_us -= chunk;
        clk.delay_us(500 + chunk);
    }, 50, P(Priority::HIGH), 1000);
    s.add_task("logger", [&] { clk.delay_us(1500); }, 50, P(Priority::NORMAL), 1500);
    // Settings save: an STM32 flash sector erase blocks the CPU for a long time.
    s.add_task("flush", [&] { clk.delay_us(150000); }, 1, P(Priority::LOW), 150000);

    auto run_for = [&](double sec) {
        const uint64_t end = clk.micros() + static_cast<uint64_t>(sec * 1e6);
        while (clk.micros() < end) {
            s.run();
            clk.delay_us(50);
            catch_up();
        }
    };
    r.uav->set_mode(vehicles::UAVFlightMode::ALT_HOLD);
    run_for(1.0);
    std::string err;
    if (!r.vm->arm(err)) return out;
    run_for(0.5);
    r.rc[3] = 0.8f;
    run_for(2.5);
    r.rc[3] = 0.5f;
    run_for(2.0);
    const float target_alt = r.uav->get_target_altitude();
    const uint32_t misses0 = r.vm->topics().tier(Priority::CRITICAL).misses;
    measuring = true;
    // 8 s: roll doublets every 2 s (+-15 deg commands)
    for (int k = 0; k < 4; ++k) {
        r.rc[0] = 0.33f;
        const uint64_t t0 = clk.micros();
        while (clk.micros() - t0 < 1000000) {
            s.run();
            clk.delay_us(50);
            catch_up();
            out.max_pitch_deg = std::fmax(out.max_pitch_deg, std::fabs(r.quad.pitch()) * sitl::RAD2DEG);
            out.alt_err_m = std::fmax(out.alt_err_m, std::fabs(r.quad.altitude() - target_alt));
        }
        r.rc[0] = 0.0f;
        run_for(1.0);
    }
    out.max_period_ms = max_gap;
    out.state_misses = r.vm->topics().tier(Priority::CRITICAL).misses - misses0;
    out.flew = r.quad.altitude() > 1.0 && r.vm->is_armed();
    out.gcs_runs = s.tasks()[1].runs;
    out.flush_runs = s.tasks()[3].runs;
    return out;
}

void test_closed_loop() {
    std::printf("[SITL: flight stack scheduled next to GCS bursts, logging and 150 ms flash writes]\n");
    const FlightResult old = fly_scheduled(false);
    const FlightResult tier = fly_scheduled(true);
    for (const auto* f : {&old, &tier}) {
        std::printf("  %-11s longest flight-loop gap %5.1f ms, state topic deadline misses %3u, worst alt error %.2f m, "
                    "max pitch %.1f deg, gcs runs %u, flush runs %u%s\n",
                    f == &old ? "single tier" : "tiered", f->max_period_ms, f->state_misses, f->alt_err_m,
                    f->max_pitch_deg, f->gcs_runs, f->flush_runs, f->flew ? "" : "  (did not fly)");
    }
    CHECK(old.flew && tier.flew);
    CHECK(old.max_period_ms > 40.0);        // single tier: the flash write stalls the flight loop
    CHECK(old.state_misses > 5);            // and the monitor sees CRITICAL data go stale
    CHECK(tier.max_period_ms <= 4.0 + 0.1); // tiered: never longer than one 250 Hz period
    CHECK(tier.state_misses == 0);
    CHECK(tier.gcs_runs > 600);             // GCS kept flowing (50 Hz over ~14 s, minus a few deferred bursts)
}

} // namespace

int main() {
    test_topic_qos();
    test_overload();
    test_learning_and_max_wait();
    test_single_tier_unchanged();
    test_closed_loop();
    return test::finish("test_priority");
}
