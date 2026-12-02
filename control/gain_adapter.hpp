#pragma once
/**
 * In-flight adaptive gain tuning for one control axis (online adaptive PID).
 *
 * Idea: a PID loop around an "acceleration plant"  y' = b * u  (body rate from a
 * torque demand, vertical speed from a thrust demand, ...) has a loop crossover
 * of about kp * b. The saved gains were tuned for one value of b. A heavier
 * payload, bigger props, a different airframe or simply a bad tune change b (or
 * kp) and the loop becomes sluggish or oscillates. This adapter
 *
 *   1. identifies b online from what the loop is already doing: band-passed
 *      actuator demand u (through a model of the motor lag) against the
 *      band-passed derivative of the measured rate y, least squares with
 *      forgetting. A sample batch is only trusted when it carries enough
 *      excitation (pilot input, a gust, a manoeuvre) and the fit explains most
 *      of the motion (r^2), so sensor noise and disturbances don't steer it;
 *   2. scales the saved PID gains so the loop keeps its target bandwidth:
 *      scale = (target_bw / b) / kp_saved, slewed slowly and bounded to
 *      [min_scale, max_scale] of the saved gains (ratios Ki/Kp, Kd/Kp stay);
 *   3. watches for oscillation (high-passed body rate that keeps reversing at
 *      several Hz with a large RMS, for a second or more) as a
 *      safety net independent of the identification. What to do about it
 *      (back off / return to the saved gains) is the vehicle's policy.
 *
 * The saved gains are never changed by this class: PID::set_gain_scale() applies
 * the result at run time, so dropping back to the saved gains is just scale 1.
 */
#include <cstdint>

namespace autopilot {
namespace control {

class GainAdapter {
public:
    struct Config {
        float target_bw{20.0f};      // rad/s, desired kp * b of the loop
        float min_scale{0.25f};      // bounds relative to the saved gains
        float max_scale{4.0f};
        float act_tau{0.035f};       // s, actuator (motor/ESC) lag model applied to u
        float bp_lo_hz{0.5f};        // identification band
        float bp_hi_hz{6.0f};
        float forget_s{2.0f};        // least-squares memory
        float min_excitation{0.004f};// RMS of band-passed u needed to learn (demand units)
        float min_r2{0.6f};          // fit quality needed to learn
        float learn_tau_s{1.5f};     // how fast the trusted estimate follows a good fit
        float slew_per_s{0.6f};      // max relative scale change per second
        float b_range{8.0f};         // estimates beyond nominal * / b_range are rejected as implausible
        float osc_hz{4.0f};          // oscillation detector: high-pass on the measured rate
        float osc_max_hz{30.0f};     // ... and low-pass: motor vibration the gyro filters leave is not the loop ringing
        float osc_rms{0.12f};        // rad/s (or the rate's unit): RMS that counts as oscillation
        float osc_min_hz{3.0f};      // ... only if it keeps reversing at least this often
        float osc_hold_s{1.0f};      // ... sustained this long
    };

    GainAdapter() = default;

    /** Set the configuration and the saved kp of the loop; starts at scale 1. */
    void configure(const Config& cfg, float kp_saved);
    const Config& config() const { return _cfg; }
    Config& config_mut() { return _cfg; }

    /** Back to the saved gains (scale 1) and forget what was learned (call at arming). */
    void reset();
    /** The saved kp changed (parameter write): re-anchor without losing the identification. */
    void set_saved_kp(float kp_saved);

    /**
     * One control step.
     * @param u      demand the loop sent to the actuators last step (its output)
     * @param y      measured rate (the quantity u accelerates)
     * @param y_sp   rate setpoint the loop was tracking
     * @param learn  false freezes identification and scale (on the ground, saturated
     *               mixer, failsafe, ...); the oscillation detector still runs
     */
    void update(float u, float y, float y_sp, float dt, bool learn);

    /** Gain multiplier to apply to the saved gains. */
    float scale() const { return _scale; }
    /** Identified effectiveness b (y' per unit u); before any good data: the nominal one. */
    float effectiveness() const { return _b; }
    /** b the saved gains were made for (target_bw / kp_saved). */
    float nominal_effectiveness() const;
    /** Fraction of learning batches accepted recently (0..1), for telemetry. */
    float confidence() const { return _confidence; }
    /** Learning has accepted at least ~1 s worth of good data this flight. */
    bool converged() const { return _good_s >= 1.0f; }

    /** RMS of the high-passed rate error (oscillation measure). */
    float oscillation_rms() const { return _osc_rms; }
    /** True once per oscillation episode (edge); the vehicle decides the response. */
    bool take_oscillation_event() {
        const bool e = _osc_event;
        _osc_event = false;
        return e;
    }

    /** Force the scale down to at most `cap` (and keep it there for this flight). */
    void cap_scale(float cap);
    /** Freeze at the saved gains for the rest of the flight (fallback). */
    void lock_to_saved();
    bool locked() const { return _locked; }
    float scale_cap() const { return _cap; }

private:
    Config _cfg;
    float _kp_saved{0.0f};
    float _scale{1.0f};
    float _cap{1e9f};
    bool _locked{false};
    float _b{0.0f};
    float _confidence{0.0f};
    float _good_s{0.0f};

    // Filters (first-order sections; band-pass = LP_hi - LP_lo)
    float _u_act{0.0f};
    float _u_hi{0.0f}, _u_lo{0.0f};
    float _y_hi{0.0f}, _y_lo{0.0f};
    float _prev_ybp{0.0f};
    bool _primed{false};
    float _prime_s{0.0f};
    // Least squares (one parameter): yd = b x
    float _sxx{0.0f}, _sxy{0.0f}, _syy{0.0f}, _n{0.0f};

    // Oscillation detector
    float _e_lp{0.0f};
    float _e_vlp{0.0f};       // rate, low-passed at osc_max_hz
    float _e_prev_hp{0.0f};   // sign state of the trigger (+1 / -1)
    float _cross_rate{0.0f};   // sign reversals per second (low-passed)
    float _osc_ms{0.0f};
    float _osc_rms{0.0f};
    float _osc_timer{0.0f};
    bool _osc_active{false};
    bool _osc_event{false};

    float target_scale() const;
};

} // namespace control
} // namespace autopilot
