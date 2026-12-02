#pragma once

#include "math/biquad_filter.hpp"
#include "math/vector3.hpp"
#include <cstdint>

namespace autopilot {
namespace control {

/**
 * Gyro filter chain for the multicopter rate loop, with a phase-lag budget.
 *
 *   gyro -> [static notch] -> [harmonic notches, RPM tracking] -> [2-pole low-pass] -> rate PIDs
 *
 * Why a lag budget: every filter in front of the rate PIDs delays the signal the
 * loop corrects on. A notch removes motor / prop vibration (which otherwise goes
 * straight into the D term and the motors), but a notch sits close to the
 * control band when the motors turn slowly (low throttle, big props), or when
 * someone configures it too low or too wide. Its phase lag at the loop's
 * crossover frequency then eats the phase margin and the vehicle oscillates or
 * flips. The same happens with a low-pass cut-off set too low.
 *
 * So the bank works out the total phase lag of the whole chain at the crossover
 * frequency (exact frequency response of the discrete filters) and never lets
 * it exceed max_lag_deg:
 *   1. The low-pass may use at most lpf_share of the budget; past that its
 *      cut-off is raised.
 *   2. Each notch (static first, then harmonics 1, 2, 3) gets what is left. If a
 *      notch doesn't fit, it is first narrowed (down to min_bw_ratio x centre),
 *      then moved up in frequency, and only if neither helps it is switched off.
 *   3. A notch centre is never placed below min_center_ratio x crossover: there
 *      it would cut the loop's own gain.
 * Every adjustment is counted in status() so the GCS / logs can show it.
 *
 * Harmonic notch frequency: the motor rotation rate from ESC telemetry (mean of
 * the motors reporting) or, without telemetry, estimated from throttle:
 * f = ref_hz * sqrt(throttle / hover_throttle) (thrust ~ rpm^2). A harmonic
 * above half the gyro sample rate is placed at its alias frequency, which is
 * where the sampled gyro sees it.
 */
class GyroFilterBank {
public:
    static constexpr int MAX_HARMONICS = 3;
    static constexpr int NUM_NOTCHES = 1 + MAX_HARMONICS;   // static + harmonics

    struct Config {
        float sample_hz{0.0f};        // gyro / rate-loop rate; 0 = take it from the loop dt
        float lpf_hz{0.0f};           // 2-pole low-pass cut-off, 0 = off
        float notch_hz{0.0f};         // static notch centre, 0 = off
        float notch_bw_hz{0.0f};      // static notch -3 dB bandwidth
        // Harmonic (RPM-tracking) notch
        bool hnotch_enable{false};
        uint8_t hnotch_harmonics{0x01};   // bit 0 = fundamental, bit 1 = 2nd, bit 2 = 3rd
        float hnotch_bw_ratio{0.25f};     // bandwidth / centre
        float hnotch_ref_hz{0.0f};        // fundamental at hover throttle (no ESC telemetry); 0 = needs ESC rpm
        float hnotch_min_hz{20.0f};       // don't follow the motors below this
        // Phase-lag budget
        // Rate-loop crossover: where lag costs phase margin. ~4 Hz for the default gains on
        // the 450-class SITL quad (a 3-4 Hz low-pass makes it oscillate); raise it for a
        // tighter tune (typically 10-30 Hz on a well-tuned real quad).
        float crossover_hz{5.0f};
        float max_lag_deg{30.0f};     // total chain lag allowed there; <= 0 = no clamp (not recommended)
        float lpf_share{0.6f};        // fraction of the budget the low-pass may use
        float min_bw_ratio{0.08f};    // narrowest a clamped notch gets (bandwidth / centre)
        float min_center_ratio{1.5f}; // notch centre >= this x crossover
    };

    struct NotchState {
        bool requested{false};   // configured / tracking a frequency
        bool active{false};      // running (false = switched off by the clamp or not requested)
        float want_hz{0.0f}, want_bw_hz{0.0f};   // what was asked for
        float hz{0.0f}, bw_hz{0.0f};             // what runs
        float lag_deg{0.0f};                     // its lag at the crossover
        bool clamped{false};                     // narrowed, moved or switched off
    };

    struct Status {
        float lag_deg{0.0f};         // total chain lag at the crossover (<= budget)
        float unclamped_lag_deg{0.0f};   // what the requested chain would have had
        float lpf_hz{0.0f};          // low-pass cut-off actually used (0 = off)
        bool lpf_clamped{false};
        NotchState notch[NUM_NOTCHES];
        uint32_t clamp_events{0};    // design updates where something had to give
        float motor_hz{0.0f};        // fundamental the harmonic notch follows (0 = none)
        bool rpm_from_esc{false};
    };

    GyroFilterBank() = default;

    void configure(const Config& cfg);
    const Config& config() const { return _cfg; }

    /**
     * Feed the motor rotation rate before apply(). Pass esc_rpm_mean > 0 when ESC
     * telemetry is fresh; otherwise throttle / hover_throttle are used with
     * hnotch_ref_hz. Cheap: the notches are only redesigned when the frequency
     * moved by more than ~2 % (and at most every few samples).
     */
    void update_motor_frequency(float esc_rpm_mean, float throttle, float hover_throttle);

    /** Filter one gyro sample (rad/s). dt is the loop period (sets sample_hz if 0). */
    math::Vector3f apply(const math::Vector3f& gyro, float dt);

    /** Total phase lag (deg, positive = lag) of the running chain at f_hz. */
    float chain_lag_deg(float f_hz) const;
    /** Gain (linear) of the running chain at f_hz. */
    float chain_gain(float f_hz) const;

    const Status& status() const { return _status; }
    float sample_hz() const { return _fs; }
    void reset();

    // ---- design helpers (static so tests can check them on their own) ----
    /** Lag (deg) at f_hz of a notch centred at c_hz with bandwidth bw_hz at sample rate fs. */
    static float notch_lag_deg(float c_hz, float bw_hz, float fs, float f_hz);
    /** Lag (deg) at f_hz of the 2-pole Butterworth low-pass with cut-off fc_hz. */
    static float lpf_lag_deg(float fc_hz, float fs, float f_hz);
    /** A frequency as the sampled signal sees it (folded into 0..fs/2). */
    static float alias_hz(float f_hz, float fs);

private:
    Config _cfg{};
    float _fs{0.0f};
    Status _status{};
    bool _dirty{true};
    uint16_t _since_design{0};
    float _designed_motor_hz{-1.0f};
    bool _last_design_clamped{false};
    math::BiquadFilter _lpf[3];
    math::BiquadFilter _notch[NUM_NOTCHES][3];

    void design();
    /** Fit one notch into lag_left (deg); returns the lag it uses. */
    float fit_notch(NotchState& n, float lag_left) const;
};

} // namespace control
} // namespace autopilot
