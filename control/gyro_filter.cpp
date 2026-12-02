#include "control/gyro_filter.hpp"
#include <algorithm>
#include <cmath>

namespace autopilot {
namespace control {

namespace {
constexpr float RAD2DEG = 57.2957795f;
constexpr int BISECT_STEPS = 18;
}

float GyroFilterBank::notch_lag_deg(float c_hz, float bw_hz, float fs, float f_hz) {
    math::BiquadFilter n;
    n.set_notch(c_hz, bw_hz, fs);
    float g, ph;
    n.response(f_hz, fs, g, ph);
    return -ph * RAD2DEG;
}

float GyroFilterBank::lpf_lag_deg(float fc_hz, float fs, float f_hz) {
    math::BiquadFilter l;
    l.set_lowpass(fc_hz, fs);
    float g, ph;
    l.response(f_hz, fs, g, ph);
    return -ph * RAD2DEG;
}

float GyroFilterBank::alias_hz(float f_hz, float fs) {
    if (fs <= 0.0f || f_hz <= 0.0f) return f_hz;
    float r = std::fmod(f_hz, fs);
    if (r > 0.5f * fs) r = fs - r;
    return r;
}

void GyroFilterBank::configure(const Config& cfg) {
    _cfg = cfg;
    if (cfg.sample_hz > 0.0f) _fs = cfg.sample_hz;
    _dirty = true;
}

void GyroFilterBank::reset() {
    for (auto& f : _lpf) f.reset();
    for (auto& axes : _notch)
        for (auto& f : axes) f.reset();
}

void GyroFilterBank::update_motor_frequency(float esc_rpm_mean, float throttle, float hover_throttle) {
    float f = 0.0f;
    bool esc = false;
    if (_cfg.hnotch_enable) {
        if (esc_rpm_mean > 0.0f) {
            f = esc_rpm_mean / 60.0f;
            esc = true;
        } else if (_cfg.hnotch_ref_hz > 0.0f && hover_throttle > 0.05f) {
            f = _cfg.hnotch_ref_hz * std::sqrt(std::max(0.0f, throttle) / hover_throttle);
        }
    }
    _status.motor_hz = f;
    _status.rpm_from_esc = esc;
    if (_since_design < 0xFFFF) ++_since_design;
    // Redesign when the frequency moved > 2 % (or 1 Hz), at most every 4th call.
    const float moved = std::fabs(f - _designed_motor_hz);
    if (moved > std::max(1.0f, 0.02f * _designed_motor_hz) && _since_design >= 4) _dirty = true;
}

float GyroFilterBank::fit_notch(NotchState& n, float lag_left) const {
    n.active = false;
    n.clamped = false;
    n.lag_deg = 0.0f;
    if (!n.requested || _fs <= 0.0f) return 0.0f;
    const bool clamp = _cfg.max_lag_deg > 0.0f;
    const float xo = std::max(0.1f, _cfg.crossover_hz);
    const float max_c = 0.98f * math::BiquadFilter::MAX_FRACTION_OF_FS * _fs;
    const float min_c = clamp ? std::min(max_c, _cfg.min_center_ratio * xo) : 0.5f;
    float c = n.want_hz, bw = n.want_bw_hz;
    if (c > max_c) { c = max_c; n.clamped = true; }
    if (c < min_c) { c = min_c; n.clamped = true; }
    bw = std::clamp(bw, 0.01f * c, 0.95f * c);
    auto lag = [&](float cc, float bb) { return notch_lag_deg(cc, bb, _fs, xo); };

    if (clamp) {
        float l = lag(c, bw);
        if (l > lag_left) {
            n.clamped = true;
            const float bw_min = std::min(bw, _cfg.min_bw_ratio * c);
            if (lag_left > 0.0f && lag(c, bw_min) <= lag_left) {
                // 1. Narrow it: widest bandwidth that still fits.
                float lo = bw_min, hi = bw;
                for (int i = 0; i < BISECT_STEPS; ++i) {
                    const float mid = 0.5f * (lo + hi);
                    (lag(c, mid) <= lag_left ? lo : hi) = mid;
                }
                bw = lo;
            } else if (lag_left > 0.0f && lag(max_c, _cfg.min_bw_ratio * max_c) <= lag_left) {
                // 2. Narrowest and moved up: lowest centre that fits.
                float lo = c, hi = max_c;
                for (int i = 0; i < BISECT_STEPS; ++i) {
                    const float mid = 0.5f * (lo + hi);
                    (lag(mid, _cfg.min_bw_ratio * mid) <= lag_left ? hi : lo) = mid;
                }
                c = hi;
                bw = _cfg.min_bw_ratio * c;
            } else {
                // 3. No room at all: off.
                n.hz = n.bw_hz = 0.0f;
                return 0.0f;
            }
        }
    }
    n.active = true;
    n.hz = c;
    n.bw_hz = bw;
    n.lag_deg = lag(c, bw);
    return n.lag_deg;
}

void GyroFilterBank::design() {
    _dirty = false;
    _since_design = 0;
    _designed_motor_hz = _status.motor_hz;
    if (_fs <= 0.0f) return;
    const bool clamp = _cfg.max_lag_deg > 0.0f;
    const float xo = std::max(0.1f, _cfg.crossover_hz);
    const float budget = clamp ? _cfg.max_lag_deg : 1e9f;
    const float max_f = 0.98f * math::BiquadFilter::MAX_FRACTION_OF_FS * _fs;
    bool any_clamp = false;
    float unclamped = 0.0f;

    // ---- low-pass ----
    float lpf = _cfg.lpf_hz > 0.0f ? std::min(_cfg.lpf_hz, max_f) : 0.0f;
    float lpf_lag = 0.0f;
    _status.lpf_clamped = false;
    if (lpf > 0.0f) {
        lpf_lag = lpf_lag_deg(lpf, _fs, xo);
        unclamped += lpf_lag;
        const float share = std::clamp(_cfg.lpf_share, 0.0f, 1.0f) * budget;
        if (lpf_lag > share) {
            _status.lpf_clamped = any_clamp = true;
            if (lpf_lag_deg(max_f, _fs, xo) > share) {
                lpf = 0.0f;   // even the highest cut-off doesn't fit: off
                lpf_lag = 0.0f;
            } else {
                float lo = lpf, hi = max_f;   // lowest cut-off that fits the share
                for (int i = 0; i < BISECT_STEPS; ++i) {
                    const float mid = 0.5f * (lo + hi);
                    (lpf_lag_deg(mid, _fs, xo) <= share ? hi : lo) = mid;
                }
                lpf = hi;
                lpf_lag = lpf_lag_deg(lpf, _fs, xo);
            }
        }
    }
    if (std::fabs(lpf - _status.lpf_hz) > 1e-3f || (lpf > 0.0f) != _lpf[0].enabled()) {
        for (auto& f : _lpf) {
            if (lpf > 0.0f) f.set_lowpass(lpf, _fs); else f.set_passthrough();
        }
    }
    _status.lpf_hz = lpf;

    // ---- notches: static first (the operator chose it), then harmonics 1..3 ----
    NotchState* n = _status.notch;
    n[0].requested = _cfg.notch_hz > 0.0f && _cfg.notch_bw_hz > 0.0f;
    n[0].want_hz = _cfg.notch_hz;
    n[0].want_bw_hz = _cfg.notch_bw_hz;
    for (int k = 1; k <= MAX_HARMONICS; ++k) {
        NotchState& h = n[k];
        h.requested = _cfg.hnotch_enable && (_cfg.hnotch_harmonics & (1u << (k - 1))) && _status.motor_hz > 0.0f;
        if (!h.requested) continue;
        const float f = std::max(_cfg.hnotch_min_hz, k * _status.motor_hz);
        const float a = alias_hz(f, _fs);
        h.want_hz = a;
        h.want_bw_hz = std::min(std::max(0.01f, _cfg.hnotch_bw_ratio) * f, 0.9f * a);
        h.requested = a > 0.5f;
    }
    float left = budget - lpf_lag;
    for (int k = 0; k < NUM_NOTCHES; ++k) {
        if (n[k].requested) {
            const float c = std::clamp(n[k].want_hz, 0.5f, max_f);
            unclamped += notch_lag_deg(c, std::clamp(n[k].want_bw_hz, 0.01f * c, 0.95f * c), _fs, xo);
        }
        const bool was_active = n[k].active;
        left -= fit_notch(n[k], left);
        any_clamp = any_clamp || n[k].clamped;
        for (auto& f : _notch[k]) {
            if (!n[k].active) f.set_passthrough();
            else if (was_active) f.retune_notch(n[k].hz, n[k].bw_hz, _fs);
            else f.set_notch(n[k].hz, n[k].bw_hz, _fs);
        }
    }
    if (any_clamp && !_last_design_clamped) ++_status.clamp_events;
    _last_design_clamped = any_clamp;
    _status.unclamped_lag_deg = unclamped;
    _status.lag_deg = chain_lag_deg(xo);
}

math::Vector3f GyroFilterBank::apply(const math::Vector3f& gyro, float dt) {
    if (_cfg.sample_hz <= 0.0f && dt > 0.0f) {
        const float fs = 1.0f / dt;
        if (_fs <= 0.0f || std::fabs(fs - _fs) > 0.1f * _fs) {
            _fs = fs;
            _dirty = true;
        }
    }
    if (_dirty) design();
    float v[3] = {gyro.x, gyro.y, gyro.z};
    for (int a = 0; a < 3; ++a) {
        for (int k = 0; k < NUM_NOTCHES; ++k) v[a] = _notch[k][a].apply(v[a]);
        v[a] = _lpf[a].apply(v[a]);
    }
    return math::Vector3f(v[0], v[1], v[2]);
}

float GyroFilterBank::chain_lag_deg(float f_hz) const {
    float lag = 0.0f, g, ph;
    _lpf[0].response(f_hz, _fs, g, ph);
    lag -= ph;
    for (int k = 0; k < NUM_NOTCHES; ++k) {
        _notch[k][0].response(f_hz, _fs, g, ph);
        lag -= ph;
    }
    return lag * RAD2DEG;
}

float GyroFilterBank::chain_gain(float f_hz) const {
    float gain = 1.0f, g, ph;
    _lpf[0].response(f_hz, _fs, g, ph);
    gain *= g;
    for (int k = 0; k < NUM_NOTCHES; ++k) {
        _notch[k][0].response(f_hz, _fs, g, ph);
        gain *= g;
    }
    return gain;
}

} // namespace control
} // namespace autopilot
