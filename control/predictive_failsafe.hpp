#pragma once
/**
 * Predictive failsafe: acts BEFORE a limit is hit, while the vehicle can still
 * make it home, instead of after (when the only option left is to land where it is).
 *
 * Vehicle-agnostic, like control::Failsafe: each loop the vehicle hands it the
 * battery, where home is and how it would get there, and the GPS quality. It
 * answers with failsafe reasons (FS_ENERGY / FS_GPS_TREND) that the normal
 * failsafe turns into a committed return home (or a landing / stop when the
 * vehicle can't return).
 *
 * 1. Energy to get home (FS_ENERGY)
 *    Time home = climb to RTL_ALT + distance / return speed + descent (fast to
 *    LAND_SLOW_ALT, then slow) + braking / settling, mirroring the navigator's RTL.
 *    With a current sensor and a pack capacity (BATT_CAPACITY):
 *        needed = return current x time home   (return current = the average
 *                 current while flying, a slow 10 s filter, so a climb or a gust
 *                 doesn't trip it)
 *        left   = capacity x (1 - reserve%) - consumed
 *        needed x margin >= left  for 2 s   ->  return now
 *    Without a capacity (or current sensor) it falls back to the voltage trend: a
 *    least-squares slope of the (load-compensated, when the current is known)
 *    voltage over the last 60 s predicts when it reaches FS_BATT_LOW_V, the
 *    threshold that would make it land in place. If that comes before it can be
 *    home (x margin), return now.
 *
 * 2. GPS getting worse (FS_GPS_TREND)
 *    Satellite count and HDOP, sampled at 1 Hz over 20 s. If the fix is already
 *    marginal and the trend says it becomes unusable (fewer than GPS_MIN_SATS
 *    satellites or HDOP above GPS_MAX_HDOP) before the vehicle could be home, it
 *    returns while the position is still good. Once the GPS is gone a return is
 *    impossible and the vehicle can only land wherever it is. Only used when the
 *    vehicle's failsafe really returns home (multicopter with FS_RTL = 1).
 *
 * Both latch until disarm (like the battery failsafe): a trend that "recovers"
 * is not a reason to fly back out.
 */
#include <cstdint>

namespace autopilot {
namespace control {

/** Power module reading. Negative = not measured. */
struct BatteryStatus {
    float voltage_v{-1.0f};
    float current_a{-1.0f};
    float consumed_mah{-1.0f};   // since the pack was plugged in
};

/** How the vehicle would get home from here (filled from the navigator). */
struct ReturnProfile {
    bool can_return{false};        // the failsafe flies home (else it lands / stops right here)
    bool home_valid{false};
    bool position_valid{false};
    bool ground_vehicle{false};
    float dist_home_m{0.0f};       // horizontal
    float height_m{0.0f};          // above home (aircraft)
    float return_speed_m_s{5.0f};
    float rtl_alt_m{15.0f};        // return altitude above home
    float home_radius_m{5.0f};     // this close: no climb, land at once
    float climb_rate_m_s{2.0f};
    float land_speed_high_m_s{1.5f};
    float land_speed_m_s{0.6f};
    float land_slow_alt_m{5.0f};
    float brake_accel_m_s2{2.5f};
};

struct GpsQuality {
    bool present{false};
    bool has_fix{false};
    uint8_t satellites{0};         // 0 = not reported
    float hdop{99.99f};            // >= 50 = not reported
};

struct PredictInputs {
    uint32_t now_ms{0};
    float dt{0.0f};
    bool flying{false};            // in the air / under way (the average current only learns then)
    BatteryStatus battery;
    float battery_low_v{0.0f};     // the reactive low-voltage threshold (0 = none)
    ReturnProfile ret;
    GpsQuality gps;
};

class PredictiveFailsafe {
public:
    enum Feature : uint8_t { ENERGY = 1 << 0, GPS_TREND = 1 << 1 };

    struct Config {
        uint8_t enable{ENERGY | GPS_TREND};   // FS_PREDICT bitmask
        float capacity_mah{0.0f};             // BATT_CAPACITY; 0 = unknown (voltage trend only)
        float reserve_pct{15.0f};             // FS_PRED_RESERVE: land with at least this much left
        float margin{1.2f};                   // FS_PRED_MARGIN: safety factor on the time / energy needed
    };

    // Thresholds (not parameters: they describe "unusable", not a tuning choice)
    static constexpr uint8_t GPS_MIN_SATS = 6;
    static constexpr float GPS_MAX_HDOP = 5.0f;
    static constexpr uint8_t GPS_MARGINAL_SATS = 10;   // trend only counts at or below this ...
    static constexpr float GPS_MARGINAL_HDOP = 1.5f;   // ... or at or above this
    static constexpr float GPS_EXTRA_S = 10.0f;        // GPS must last this much longer than the trip
    static constexpr uint32_t ENERGY_DEBOUNCE_MS = 2000;
    static constexpr uint32_t GPS_DEBOUNCE_MS = 3000;
    static constexpr float CURRENT_TAU_S = 10.0f;
    static constexpr int V_WINDOW = 60;     // 1 s voltage samples for the trend
    static constexpr int GPS_WINDOW = 20;   // 1 s GPS samples for the trend

    PredictiveFailsafe() = default;
    explicit PredictiveFailsafe(const Config& c) : _cfg(c) {}
    Config& config() { return _cfg; }
    const Config& config() const { return _cfg; }

    /** Call on arm / disarm: clears the latches and the trends. */
    void reset();

    /** One step. Returns the latched reasons (FS_ENERGY / FS_GPS_TREND bits). */
    uint8_t update(const PredictInputs& in);
    uint8_t reasons() const { return _latched; }

    /** Seconds to get home (and land) from here, as the navigator's RTL would fly it. */
    static float time_to_home(const ReturnProfile& r);

    /** Telemetry. Negative = not available. */
    struct Status {
        float time_home_s{-1.0f};      // return (or land here) time, before the margin
        float current_avg_a{-1.0f};    // the current used for the prediction
        float mah_needed{-1.0f};       // energy to get home, before the margin
        float mah_left{-1.0f};         // usable energy left (above the reserve)
        float time_to_low_v_s{-1.0f};  // voltage trend: until FS_BATT_LOW_V
        float gps_time_left_s{-1.0f};  // GPS trend: until unusable
        float r_internal_ohm{-1.0f};   // voltage trend: fitted pack resistance
        bool warned{false};            // "head home soon" already announced
    };
    const Status& status() const { return _st; }

    /**
     * True once when it is worth telling the pilot that the energy margin is
     * getting small (needed > 70 % of what is left). For the GCS message queue.
     */
    bool take_warning() {
        const bool w = _warn_pending;
        _warn_pending = false;
        return w;
    }

private:
    Config _cfg;
    Status _st;
    uint8_t _latched{0};
    bool _warn_pending{false};

    // energy
    bool _i_init{false};
    float _i_avg{0.0f};
    bool _e_timing{false};
    uint32_t _e_since_ms{0};

    // voltage trend: 1 s means of the (load-compensated) voltage
    float _v_hist[V_WINDOW]{};
    float _i_hist[V_WINDOW]{};     // matching 1 s mean current (-1 = not measured)
    int _v_head{0}, _v_count{0};
    double _v_acc{0.0}, _i_acc{0.0};
    int _v_n{0};
    uint32_t _v_bin_ms{0};
    bool _v_bin_started{false};
    float _r_int{0.0f};            // fitted pack internal resistance, ohm
    bool _v_timing{false};
    uint32_t _v_since_ms{0};

    // GPS trend: 1 s samples
    float _sats_hist[GPS_WINDOW]{};
    float _hdop_hist[GPS_WINDOW]{};
    int _g_head{0}, _g_count{0};
    uint32_t _g_last_ms{0};
    bool _g_started{false};
    bool _g_timing{false};
    uint32_t _g_since_ms{0};

    void update_energy(const PredictInputs& in, float t_home);
    void update_voltage_trend(const PredictInputs& in, float t_home);
    void update_gps_trend(const PredictInputs& in, float t_home);
    /** Least-squares slope (per sample) of the last n samples of a ring buffer. */
    static float slope(const float* buf, int size, int head, int n);
};

} // namespace control
} // namespace autopilot
