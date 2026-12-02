#include "predictive_failsafe.hpp"
#include "failsafe.hpp"
#include <algorithm>
#include <cmath>

namespace autopilot {
namespace control {

namespace {
constexpr float LAND_SETTLE_S = 3.0f;    // braking to a stop over the landing point
constexpr float TOUCHDOWN_S = 3.0f;      // land detector confirming touchdown
constexpr float INF_S = 1e9f;

float descent_time(const ReturnProfile& r, float h) {
    h = std::max(0.0f, h);
    const float slow = std::min(h, r.land_slow_alt_m);
    const float fast = h - slow;
    return fast / std::max(0.1f, r.land_speed_high_m_s) + slow / std::max(0.1f, r.land_speed_m_s) + TOUCHDOWN_S;
}
} // namespace

void PredictiveFailsafe::reset() {
    const Config c = _cfg;
    *this = PredictiveFailsafe(c);
}

float PredictiveFailsafe::time_to_home(const ReturnProfile& r) {
    const float v = std::max(0.2f, r.return_speed_m_s);
    const float brake = v / std::max(0.1f, r.brake_accel_m_s2);
    if (!r.can_return || !r.home_valid || !r.position_valid) {
        // The failsafe lands (or stops) right here.
        return r.ground_vehicle ? brake : brake + descent_time(r, r.height_m);
    }
    if (r.ground_vehicle) return r.dist_home_m / v + 2.0f * brake;
    if (r.dist_home_m < r.home_radius_m) return descent_time(r, r.height_m);
    const float climb = std::max(0.0f, r.rtl_alt_m - r.height_m) / std::max(0.1f, r.climb_rate_m_s);
    const float cruise_h = std::max(r.height_m, r.rtl_alt_m);
    // accelerate + brake ~ 2 x v/a, minus the distance covered while doing so (ignored: conservative)
    return climb + r.dist_home_m / v + 2.0f * brake + LAND_SETTLE_S + descent_time(r, cruise_h);
}

uint8_t PredictiveFailsafe::update(const PredictInputs& in) {
    const float t_home = time_to_home(in.ret);
    _st.time_home_s = t_home;

    // Average current while flying (the return will draw about the same).
    const float i_now = in.battery.current_a;
    if (i_now >= 0.0f && in.flying && in.dt > 0.0f) {
        if (!_i_init) {
            _i_avg = i_now;
            _i_init = true;
        } else {
            _i_avg += (i_now - _i_avg) * std::min(1.0f, in.dt / CURRENT_TAU_S);
        }
    }
    _st.current_avg_a = _i_init ? _i_avg : -1.0f;

    if (_cfg.enable & ENERGY) {
        update_energy(in, t_home);
        update_voltage_trend(in, t_home);
    }
    if (_cfg.enable & GPS_TREND) update_gps_trend(in, t_home);
    return _latched;
}

void PredictiveFailsafe::update_energy(const PredictInputs& in, float t_home) {
    const BatteryStatus& b = in.battery;
    if (_cfg.capacity_mah <= 0.0f || b.consumed_mah < 0.0f || !_i_init) {
        _st.mah_needed = _st.mah_left = -1.0f;
        _e_timing = false;
        return;
    }
    const float needed = _i_avg * t_home / 3.6f;   // A x s -> mAh
    const float left = _cfg.capacity_mah * (1.0f - _cfg.reserve_pct * 0.01f) - b.consumed_mah;
    _st.mah_needed = needed;
    _st.mah_left = left;
    if (!in.flying) {
        _e_timing = false;
        return;
    }
    if (!_st.warned && needed * _cfg.margin >= 0.6f * left) {
        _st.warned = true;
        _warn_pending = true;
    }
    if (needed * _cfg.margin >= left) {
        if (!_e_timing) {
            _e_timing = true;
            _e_since_ms = in.now_ms;
        } else if (in.now_ms - _e_since_ms >= ENERGY_DEBOUNCE_MS) {
            _latched |= FS_ENERGY;
        }
    } else {
        _e_timing = false;
    }
}

void PredictiveFailsafe::update_voltage_trend(const PredictInputs& in, float t_home) {
    const float v = in.battery.voltage_v;
    if (in.battery_low_v <= 0.0f || v < 0.0f || !in.flying) {
        _v_timing = false;
        if (!in.flying) _v_bin_started = false;   // don't bridge a gap on the ground into the trend
        return;
    }
    // 1 s means of voltage and current: (v, i) pairs for a trend + load fit.
    if (!_v_bin_started) {
        _v_bin_started = true;
        _v_bin_ms = in.now_ms;
        _v_acc = 0.0;
        _v_n = 0;
        _i_acc = 0.0;
    }
    _v_acc += v;
    _i_acc += std::max(0.0f, in.battery.current_a);
    ++_v_n;
    if (in.now_ms - _v_bin_ms < 1000) return;
    const float v_mean = static_cast<float>(_v_acc / _v_n);
    const float i_mean = in.battery.current_a >= 0.0f ? static_cast<float>(_i_acc / _v_n) : -1.0f;
    _v_bin_ms = in.now_ms;
    _v_acc = 0.0;
    _v_n = 0;
    _i_acc = 0.0;
    _v_hist[_v_head] = v_mean;
    _i_hist[_v_head] = i_mean;
    _v_head = (_v_head + 1) % V_WINDOW;
    if (_v_count < V_WINDOW) ++_v_count;
    if (_v_count < 30) {
        _st.time_to_low_v_s = -1.0f;
        return;
    }

    // Least squares v = a + b t (+ c i when the current is known), t in seconds.
    const int n = _v_count;
    double mt = 0, mv = 0, mi = 0;
    bool have_i = true;
    for (int k = 0; k < n; ++k) {
        const int idx = (_v_head - n + k + V_WINDOW) % V_WINDOW;
        mt += k;
        mv += _v_hist[idx];
        if (_i_hist[idx] < 0.0f) have_i = false;
        mi += _i_hist[idx];
    }
    mt /= n; mv /= n; mi /= n;
    double stt = 0, sii = 0, sti = 0, stv = 0, siv = 0;
    for (int k = 0; k < n; ++k) {
        const int idx = (_v_head - n + k + V_WINDOW) % V_WINDOW;
        const double dt_ = k - mt, dv = _v_hist[idx] - mv, di = have_i ? _i_hist[idx] - mi : 0.0;
        stt += dt_ * dt_; sii += di * di; sti += dt_ * di; stv += dt_ * dv; siv += di * dv;
    }
    double b = stv / stt, c = 0.0;
    const double det = stt * sii - sti * sti;
    if (have_i && sii > 0.05 * n && det > 1e-9 * stt * sii) {
        const double b2 = (stv * sii - siv * sti) / det;
        const double c2 = (siv * stt - stv * sti) / det;
        if (c2 <= 0.0 && c2 >= -0.5) {   // a pack's resistance: 0 .. 0.5 ohm
            b = b2;
            c = c2;
        }
    }
    _r_int = static_cast<float>(-c);
    _st.r_internal_ohm = _r_int;
    // Voltage now under the load the return will draw.
    const double t_now = n - 1;
    const double i_ret = have_i && _i_init ? _i_avg : mi;
    const double v_now = mv + b * (t_now - mt) + c * (i_ret - mi);
    float t_low = INF_S;
    if (v_now <= in.battery_low_v) t_low = 0.0f;
    else if (b < -1e-5) t_low = static_cast<float>((v_now - in.battery_low_v) / -b);
    _st.time_to_low_v_s = t_low >= INF_S ? -1.0f : t_low;

    if (t_low < t_home * _cfg.margin) {
        if (!_v_timing) {
            _v_timing = true;
            _v_since_ms = in.now_ms;
        } else if (in.now_ms - _v_since_ms >= 2000) {   // two consecutive 1 s bins
            _latched |= FS_ENERGY;
        }
    } else {
        _v_timing = false;
    }
}

float PredictiveFailsafe::slope(const float* buf, int size, int head, int n) {
    double mt = 0, mv = 0;
    for (int k = 0; k < n; ++k) {
        mt += k;
        mv += buf[(head - n + k + size) % size];
    }
    mt /= n; mv /= n;
    double stt = 0, stv = 0;
    for (int k = 0; k < n; ++k) {
        const double d = k - mt;
        stt += d * d;
        stv += d * (buf[(head - n + k + size) % size] - mv);
    }
    return stt > 0 ? static_cast<float>(stv / stt) : 0.0f;
}

void PredictiveFailsafe::update_gps_trend(const PredictInputs& in, float t_home) {
    const GpsQuality& g = in.gps;
    const ReturnProfile& r = in.ret;
    if (!g.present || !g.has_fix || !in.flying) {
        // Lost already (nothing left to predict) or on the ground: start the trend afresh.
        _g_count = 0;
        _g_started = false;
        _g_timing = false;
        _st.gps_time_left_s = -1.0f;
        return;
    }
    if (_g_started && in.now_ms - _g_last_ms < 1000) return;
    _g_started = true;
    _g_last_ms = in.now_ms;
    _sats_hist[_g_head] = g.satellites;
    _hdop_hist[_g_head] = g.hdop;
    _g_head = (_g_head + 1) % GPS_WINDOW;
    if (_g_count < GPS_WINDOW) ++_g_count;
    if (_g_count < 10) {
        _st.gps_time_left_s = -1.0f;
        return;
    }

    // Recent value: mean of the last 3 samples (a satellite count flickers by one).
    auto recent = [&](const float* buf) {
        float s = 0.0f;
        for (int k = 1; k <= 3; ++k) s += buf[(_g_head - k + GPS_WINDOW) % GPS_WINDOW];
        return s / 3.0f;
    };
    const bool sats_known = g.satellites > 0;
    const bool hdop_known = g.hdop > 0.0f && g.hdop < 50.0f;
    float t_left = INF_S;
    bool marginal = false;
    if (sats_known) {
        const float s_now = recent(_sats_hist);
        const float ds = slope(_sats_hist, GPS_WINDOW, _g_head, _g_count);
        if (s_now <= GPS_MARGINAL_SATS) marginal = true;
        if (s_now < GPS_MIN_SATS) t_left = 0.0f;
        else if (ds < -0.02f) t_left = std::min(t_left, (s_now - GPS_MIN_SATS) / -ds);
    }
    if (hdop_known) {
        const float h_now = recent(_hdop_hist);
        const float dh = slope(_hdop_hist, GPS_WINDOW, _g_head, _g_count);
        if (h_now >= GPS_MARGINAL_HDOP) marginal = true;
        if (h_now > GPS_MAX_HDOP) t_left = 0.0f;
        else if (dh > 0.01f) t_left = std::min(t_left, (GPS_MAX_HDOP - h_now) / dh);
    }
    _st.gps_time_left_s = t_left >= INF_S ? -1.0f : t_left;

    // Only worth acting on when the vehicle would fly home, is away from it and
    // still knows where it is.
    const bool away = r.can_return && r.home_valid && r.position_valid && r.dist_home_m > 2.0f * r.home_radius_m;
    if (away && marginal && t_left < t_home * _cfg.margin + GPS_EXTRA_S) {
        if (!_g_timing) {
            _g_timing = true;
            _g_since_ms = in.now_ms;
        } else if (in.now_ms - _g_since_ms >= GPS_DEBOUNCE_MS) {
            _latched |= FS_GPS_TREND;
        }
    } else {
        _g_timing = false;
    }
}

} // namespace control
} // namespace autopilot
