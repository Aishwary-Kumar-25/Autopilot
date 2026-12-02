/**
 * Gyro notch filters with a phase-lag budget (control/gyro_filter.hpp).
 *
 * Part 1, the filter bank on its own:
 *   - the analytic frequency response matches what the running filter does
 *   - an unclamped notch removes its band; harmless filters are left alone
 *   - the harmonic notch follows ESC RPM or throttle, and aliases correctly
 *   - moving the notch while it runs causes no output transient
 *   - 3000 random filter setups: the chain lag at the crossover never exceeds
 *     the budget and no notch sits in the control band
 *
 * Part 2, closed loop (the real flight stack flying the SITL quad, with motor
 * vibration on the gyro):
 *   - vibration goes straight into the motors without filtering; the RPM notch
 *     takes it out (ESC telemetry or throttle estimate)
 *   - a gyro low-pass set far too low (3 Hz) makes the quad oscillate and crash
 *     without the clamp; with the clamp it flies normally
 */
#include "control/gyro_filter.hpp"
#include "tests/sitl_rig.hpp"
#include "tests/test_common.hpp"
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using namespace autopilot;
using control::GyroFilterBank;

namespace {
constexpr double PI = 3.14159265358979;

/** Gain and phase lag (deg) of the bank's x axis at f, measured by running a sine through it. */
void measure(GyroFilterBank& b, float f, float fs, double& gain, double& lag_deg) {
    b.reset();
    const int n = static_cast<int>(fs * 6.0);   // 6 s: let the transient die
    double si = 0, co = 0, in_si = 0, in_co = 0;
    for (int i = 0; i < n; ++i) {
        const double t = i / fs;
        const double x = std::sin(2 * PI * f * t);
        const double y = b.apply(math::Vector3f(float(x), 0, 0), 1.0f / fs).x;
        if (i >= n / 2) {
            si += y * std::sin(2 * PI * f * t);
            co += y * std::cos(2 * PI * f * t);
            in_si += x * std::sin(2 * PI * f * t);
            in_co += x * std::cos(2 * PI * f * t);
        }
    }
    gain = std::sqrt(si * si + co * co) / std::sqrt(in_si * in_si + in_co * in_co);
    lag_deg = -(std::atan2(co, si) - std::atan2(in_co, in_si)) * 180.0 / PI;
    while (lag_deg > 180) lag_deg -= 360;
    while (lag_deg <= -180) lag_deg += 360;
}

void test_response_matches_filter() {
    std::printf("[analytic response = measured response]\n");
    GyroFilterBank b;
    GyroFilterBank::Config c;
    c.sample_hz = 400;
    c.lpf_hz = 60;
    c.notch_hz = 90;
    c.notch_bw_hz = 30;
    c.max_lag_deg = 0;   // no clamp: test the raw chain
    b.configure(c);
    b.apply(math::Vector3f(), 1.0f / 400);
    for (float f : {3.0f, 12.0f, 40.0f, 75.0f, 150.0f}) {
        double g, lag;
        measure(b, f, 400, g, lag);
        std::printf("  %5.1f Hz: gain %.3f (model %.3f), lag %6.1f deg (model %6.1f)\n", f, g, b.chain_gain(f), lag,
                    b.chain_lag_deg(f));
        CHECK_NEAR(g, b.chain_gain(f), 0.01);
        CHECK_NEAR(lag, b.chain_lag_deg(f), 1.0);
    }
}

void test_notch_and_harmless_setup() {
    std::printf("[a notch away from the control band is left exactly as configured]\n");
    GyroFilterBank b;
    GyroFilterBank::Config c;
    c.sample_hz = 400;
    c.lpf_hz = 80;
    c.notch_hz = 120;
    c.notch_bw_hz = 40;
    c.crossover_hz = 5;
    c.max_lag_deg = 30;
    b.configure(c);
    b.apply(math::Vector3f(), 1.0f / 400);
    const auto& s = b.status();
    std::printf("  lag at 5 Hz %.1f deg, lpf %.1f Hz, notch %.1f/%.1f Hz, clamps %u\n", s.lag_deg, s.lpf_hz,
                s.notch[0].hz, s.notch[0].bw_hz, s.clamp_events);
    CHECK(!s.lpf_clamped && !s.notch[0].clamped && s.clamp_events == 0);
    CHECK_NEAR(s.lpf_hz, 80, 1e-3);
    CHECK_NEAR(s.notch[0].hz, 120, 1e-3);
    CHECK_NEAR(s.notch[0].bw_hz, 40, 1e-3);
    CHECK(b.chain_gain(120) < 0.02f);                  // > 34 dB at the centre
    CHECK_NEAR(b.chain_gain(2), 1.0, 0.01);            // control band untouched
    CHECK(s.lag_deg < 10.0f);
}

void test_harmonic_tracking() {
    std::printf("[harmonic notch follows ESC rpm / throttle, aliases above fs/2]\n");
    GyroFilterBank b;
    GyroFilterBank::Config c;
    c.sample_hz = 400;
    c.hnotch_enable = true;
    c.hnotch_harmonics = 0x03;   // 1st and 2nd
    c.hnotch_ref_hz = 80;
    c.crossover_hz = 5;
    c.max_lag_deg = 30;
    b.configure(c);
    for (int i = 0; i < 8; ++i) {
        b.update_motor_frequency(5100.0f, 0.5f, 0.5f);   // ESC: 85 Hz
        b.apply(math::Vector3f(), 1.0f / 400);
    }
    const auto& s = b.status();
    std::printf("  ESC 5100 rpm: notches %.1f / %.1f Hz\n", s.notch[1].hz, s.notch[2].hz);
    CHECK(s.rpm_from_esc);
    CHECK_NEAR(s.notch[1].hz, 85, 0.5);
    CHECK_NEAR(s.notch[2].hz, 170, 0.5);
    CHECK(!s.notch[1].clamped && !s.notch[2].clamped);
    for (int i = 0; i < 8; ++i) {
        b.update_motor_frequency(0.0f, 0.5f * 1.44f, 0.5f);   // no telemetry: 80 * sqrt(1.44) = 96 Hz
        b.apply(math::Vector3f(), 1.0f / 400);
    }
    std::printf("  throttle 1.44 x hover: fundamental %.1f Hz, notch %.1f Hz\n", s.motor_hz, s.notch[1].hz);
    CHECK(!s.rpm_from_esc);
    CHECK_NEAR(s.motor_hz, 96, 0.5);
    CHECK_NEAR(s.notch[1].hz, 96, 1.0);
    CHECK_NEAR(GyroFilterBank::alias_hz(300, 400), 100, 1e-3);
    CHECK_NEAR(GyroFilterBank::alias_hz(140, 250), 110, 1e-3);
    CHECK_NEAR(GyroFilterBank::alias_hz(60, 250), 60, 1e-3);
}

void test_retune_no_transient() {
    std::printf("[moving notch: no output transient]\n");
    GyroFilterBank b;
    GyroFilterBank::Config c;
    c.sample_hz = 1000;
    c.hnotch_enable = true;
    c.hnotch_harmonics = 0x01;
    c.crossover_hz = 10;
    c.max_lag_deg = 40;
    b.configure(c);
    double worst = 0;
    for (int i = 0; i < 4000; ++i) {
        const float rpm = 3000.0f + 3000.0f * std::sin(i * 0.002f);   // 50..100 Hz sweep and back
        b.update_motor_frequency(rpm, 0.5f, 0.5f);
        const float y = b.apply(math::Vector3f(0.5f, 0.5f, 0.5f), 1e-3f).x;
        if (i > 10) worst = std::fmax(worst, std::fabs(y - 0.5));
    }
    std::printf("  constant 0.5 rad/s in, worst deviation out %.4f rad/s\n", worst);
    CHECK(worst < 0.01);
}

void test_random_setups_respect_budget() {
    std::printf("[3000 random filter setups: lag at crossover <= budget]\n");
    std::mt19937 rng(7);
    auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
    int clamped = 0, violations = 0, in_band = 0;
    double worst_excess = -1e9;
    for (int k = 0; k < 3000; ++k) {
        GyroFilterBank b;
        GyroFilterBank::Config c;
        const float fs = std::vector<float>{250, 400, 1000, 2000}[k % 4];
        c.sample_hz = fs;
        c.lpf_hz = U(0, 1) < 0.7 ? float(U(1, 0.5 * fs)) : 0.0f;
        c.notch_hz = U(0, 1) < 0.7 ? float(U(0.5, 0.5 * fs)) : 0.0f;
        c.notch_bw_hz = float(U(0.5, 80));
        c.hnotch_enable = U(0, 1) < 0.7;
        c.hnotch_harmonics = static_cast<uint8_t>(1 + (k % 7));
        c.hnotch_bw_ratio = float(U(0.05, 0.6));
        c.hnotch_min_hz = float(U(1, 40));
        c.crossover_hz = float(U(2, 30));
        c.max_lag_deg = float(U(10, 60));
        b.configure(c);
        for (int i = 0; i < 8; ++i) {
            b.update_motor_frequency(float(U(0, 1) < 0.5 ? U(0, 15000) : 0.0), float(U(0, 1)), 0.5f);
            b.apply(math::Vector3f(), 1.0f / fs);
        }
        const auto& s = b.status();
        const float lag = b.chain_lag_deg(c.crossover_hz);
        worst_excess = std::fmax(worst_excess, lag - c.max_lag_deg);
        if (lag > c.max_lag_deg + 0.1f) {
            ++violations;
            if (violations < 4) std::printf("  VIOLATION fs %.0f lpf %.1f notch %.1f/%.1f xo %.1f budget %.1f -> %.1f\n",
                                            fs, c.lpf_hz, c.notch_hz, c.notch_bw_hz, c.crossover_hz, c.max_lag_deg, lag);
        }
        for (const auto& n : s.notch)
            if (n.active && n.hz < 1.5f * c.crossover_hz - 1e-3f) ++in_band;
        clamped += s.clamp_events > 0;
    }
    std::printf("  %d of 3000 setups needed clamping; worst lag minus budget %.2f deg; %d over budget; %d notches in band\n",
                clamped, worst_excess, violations, in_band);
    CHECK(violations == 0);
    CHECK(in_band == 0);
    CHECK(clamped > 300);   // the sweep really exercised the clamp
}

// ---------------- closed loop ----------------

struct Flight {
    double tilt_max_deg{0};
    double pwm_jitter_us{0};   // mean |change| of motor 1's PWM per loop: vibration reaching the motors
    double gyro_filt_rms{0};   // rms of the filtered roll rate in hover
    bool crashed{false};
    float lag_deg{0};
    bool lpf_clamped{false};
    float lpf_hz{0};
};

/** ALT_HOLD climb, then 10 s of hover with roll doublets every 4 s. 10-inch-prop quad (hover ~70 Hz). */
Flight fly(double vibration, const GyroFilterBank::Config& cfg, bool esc_telemetry) {
    sitl::Rig r;
    Flight out;
    r.quad.max_rpm = 6000;
    for (auto* imu : {r.imu0.get(), r.imu1.get()}) {
        imu->vibration = vibration;
        imu->vibration_ref_rpm = 4200;
    }
    r.esc_telemetry = esc_telemetry;
    r.uav->gyro_filters().configure(cfg);
    r.uav->set_mode(vehicles::UAVFlightMode::ALT_HOLD);
    r.run(1.0);
    std::string err;
    if (!r.vm->arm(err)) { out.crashed = true; return out; }
    r.run(0.5);
    r.rc[3] = 0.8f;
    r.run(2.5);
    r.rc[3] = 0.5f;
    r.run(2.0);
    double prev = r.hal.pwm().get_channel(0), jit = 0;
    int n = 0;
    for (int i = 0; i < 2500; ++i) {
        r.rc[0] = std::fmod(i * 0.004, 4.0) < 0.5 ? 0.3f : 0.0f;
        r.step();
        out.tilt_max_deg = std::fmax(out.tilt_max_deg,
                                     std::fmax(std::fabs(r.quad.roll()), std::fabs(r.quad.pitch())) * sitl::RAD2DEG);
        const double p = r.hal.pwm().get_channel(0);
        jit += std::fabs(p - prev);
        prev = p;
        ++n;
    }
    out.pwm_jitter_us = jit / n;
    out.crashed = r.quad.altitude() < 0.5 || out.tilt_max_deg > 60;
    const auto& s = r.uav->gyro_filters().status();
    out.lag_deg = s.lag_deg;
    out.lpf_clamped = s.lpf_clamped;
    out.lpf_hz = s.lpf_hz;
    return out;
}

void print(const char* what, const Flight& f) {
    std::printf("  %-44s max tilt %5.1f deg, motor jitter %6.1f us/loop, filter lag %5.1f deg%s\n", what,
                f.tilt_max_deg, f.pwm_jitter_us, f.lag_deg, f.crashed ? "  CRASHED" : "");
}

void test_closed_loop_notch() {
    std::printf("[SITL: motor vibration on the gyro, RPM-tracking notch]\n");
    GyroFilterBank::Config off;
    off.crossover_hz = 5;
    off.max_lag_deg = 30;
    const Flight clean = fly(0.0, off, false);
    const Flight raw = fly(0.3, off, false);
    GyroFilterBank::Config esc = off;
    esc.hnotch_enable = true;
    const Flight notch_esc = fly(0.3, esc, true);
    GyroFilterBank::Config thr = off;
    thr.hnotch_enable = true;
    thr.hnotch_ref_hz = 70;   // fundamental at hover, from a bench test / FFT
    const Flight notch_thr = fly(0.3, thr, false);
    GyroFilterBank::Config both = esc;
    both.lpf_hz = 40;
    const Flight notch_lpf = fly(0.3, both, true);
    print("no vibration, no filter", clean);
    print("vibration, no filter", raw);
    print("vibration, RPM notch (ESC telemetry)", notch_esc);
    print("vibration, RPM notch (throttle estimate)", notch_thr);
    print("vibration, RPM notch + 40 Hz low-pass", notch_lpf);
    CHECK(!clean.crashed && !raw.crashed && !notch_esc.crashed && !notch_thr.crashed && !notch_lpf.crashed);
    CHECK(raw.pwm_jitter_us > 10 * clean.pwm_jitter_us);        // the vibration really reaches the motors
    CHECK(notch_esc.pwm_jitter_us < 0.3 * raw.pwm_jitter_us);    // the notch takes most of it out
    CHECK(notch_thr.pwm_jitter_us < 0.4 * raw.pwm_jitter_us);
    CHECK(notch_lpf.pwm_jitter_us < 2.5 * clean.pwm_jitter_us);  // close to a clean gyro
    CHECK(notch_esc.tilt_max_deg < raw.tilt_max_deg);
    CHECK(notch_lpf.tilt_max_deg < clean.tilt_max_deg + 1.0);
    CHECK(notch_esc.lag_deg < 5.0f && notch_lpf.lag_deg <= 30.0f);
}

void test_closed_loop_lag_clamp() {
    std::printf("[SITL: low-pass set far too low (3 Hz), with and without the lag clamp]\n");
    GyroFilterBank::Config c;
    c.crossover_hz = 5;
    c.lpf_hz = 3;
    c.max_lag_deg = 0;   // clamp off
    const Flight unclamped = fly(0.3, c, false);
    c.max_lag_deg = 30;
    const Flight clamped = fly(0.3, c, false);
    print("3 Hz low-pass, no clamp", unclamped);
    print("3 Hz low-pass, 30 deg clamp", clamped);
    std::printf("  clamp raised the cut-off to %.1f Hz\n", clamped.lpf_hz);
    CHECK(unclamped.crashed || unclamped.tilt_max_deg > 30);   // the hazard is real
    CHECK(!clamped.crashed);
    CHECK(clamped.tilt_max_deg < 12.0);
    CHECK(clamped.lpf_clamped && clamped.lpf_hz > 15.0f);
    CHECK(clamped.lag_deg <= 30.0f + 0.1f);
}

} // namespace

int main() {
    test_response_matches_filter();
    test_notch_and_harmless_setup();
    test_harmonic_tracking();
    test_retune_no_transient();
    test_random_setups_respect_budget();
    test_closed_loop_notch();
    test_closed_loop_lag_clamp();
    return test::finish("test_gyro_filter");
}
