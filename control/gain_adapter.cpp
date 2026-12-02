#include "control/gain_adapter.hpp"
#include <algorithm>
#include <cmath>

namespace autopilot {
namespace control {

namespace {
constexpr float TWO_PI = 6.28318531f;
inline float lp_alpha(float hz, float dt) {
    if (hz <= 0.0f) return 1.0f;
    const float rc = 1.0f / (TWO_PI * hz);
    return dt / (dt + rc);
}
} // namespace

void GainAdapter::configure(const Config& cfg, float kp_saved) {
    _cfg = cfg;
    _kp_saved = kp_saved;
    reset();
}

float GainAdapter::nominal_effectiveness() const {
    return _kp_saved > 1e-6f ? _cfg.target_bw / _kp_saved : 0.0f;
}

void GainAdapter::reset() {
    _scale = 1.0f;
    _cap = 1e9f;
    _locked = false;
    _b = nominal_effectiveness();
    _confidence = 0.0f;
    _good_s = 0.0f;
    _u_act = _u_hi = _u_lo = 0.0f;
    _y_hi = _y_lo = _prev_ybp = 0.0f;
    _primed = false;
    _prime_s = 0.0f;
    _sxx = _sxy = _syy = _n = 0.0f;
    _e_lp = _e_vlp = _osc_ms = _osc_rms = _osc_timer = 0.0f;
    _e_prev_hp = _cross_rate = 0.0f;
    _osc_active = false;
    _osc_event = false;
}

void GainAdapter::set_saved_kp(float kp_saved) {
    _kp_saved = kp_saved;
    if (_good_s <= 0.0f) _b = nominal_effectiveness();   // nothing learned yet: stay at scale 1
}

float GainAdapter::target_scale() const {
    if (_kp_saved <= 1e-6f || _b <= 1e-6f) return 1.0f;
    return (_cfg.target_bw / _b) / _kp_saved;
}

void GainAdapter::cap_scale(float cap) {
    _cap = std::min(_cap, std::max(cap, _cfg.min_scale));
    _scale = std::min(_scale, _cap);
}

void GainAdapter::lock_to_saved() {
    _locked = true;
    _scale = 1.0f;
}

void GainAdapter::update(float u, float y, float y_sp, float dt, bool learn) {
    if (dt <= 1e-6f || !std::isfinite(u) || !std::isfinite(y) || !std::isfinite(y_sp)) return;

    // ---- oscillation detector ----
    // A loop tuned too hot rings at several Hz, above what the pilot or the outer
    // loops ask for: high-pass the measured rate, and call it oscillation only when
    // that signal is both large (RMS) and keeps reversing (sign changes per second).
    // A stick step or a gust gives one or two reversals and dies out.
    (void)y_sp;
    // Band: osc_hz..osc_max_hz. Vibration from the motors (tens of Hz and up, what the
    // notch doesn't take out) is not a loop oscillation and must not cut the gains.
    _e_vlp += (_cfg.osc_max_hz > 0.0f ? lp_alpha(_cfg.osc_max_hz, dt) : 1.0f) * (y - _e_vlp);
    _e_lp += lp_alpha(_cfg.osc_hz, dt) * (_e_vlp - _e_lp);
    const float ehp = _e_vlp - _e_lp;
    constexpr float OSC_RMS_TAU = 0.3f;
    _osc_ms += (ehp * ehp - _osc_ms) * std::min(1.0f, dt / OSC_RMS_TAU);
    _osc_rms = std::sqrt(std::max(_osc_ms, 0.0f));
    // Schmitt trigger: a reversal is a swing through +-h, so sensor noise around
    // zero doesn't count.
    const float h = 0.5f * _cfg.osc_rms;
    bool reversal = false;
    if (_e_prev_hp >= 0.0f && ehp < -h) { _e_prev_hp = -1.0f; reversal = true; }
    else if (_e_prev_hp < 0.0f && ehp > h) { _e_prev_hp = 1.0f; reversal = true; }
    constexpr float CROSS_TAU = 1.0f;
    _cross_rate += ((reversal ? 1.0f / dt : 0.0f) - _cross_rate) * std::min(1.0f, dt / CROSS_TAU);
    // Two reversals per cycle.
    if (_osc_rms > _cfg.osc_rms && _cross_rate > 2.0f * _cfg.osc_min_hz) {
        _osc_timer += dt;
        if (_osc_timer >= _cfg.osc_hold_s && !_osc_active) {
            _osc_active = true;
            _osc_event = true;
        }
    } else if (_osc_rms < 0.5f * _cfg.osc_rms) {
        _osc_timer = 0.0f;
        _osc_active = false;
    }

    if (_locked) {
        _scale = 1.0f;
        return;
    }

    // ---- identification: band-passed (lagged demand) vs d/dt band-passed rate ----
    _u_act += (u - _u_act) * dt / (_cfg.act_tau + dt);
    const float a_hi = lp_alpha(_cfg.bp_hi_hz, dt), a_lo = lp_alpha(_cfg.bp_lo_hz, dt);
    _u_hi += a_hi * (_u_act - _u_hi);
    _u_lo += a_lo * (_u_act - _u_lo);
    _y_hi += a_hi * (y - _y_hi);
    _y_lo += a_lo * (y - _y_lo);
    const float x = _u_hi - _u_lo;
    const float ybp = _y_hi - _y_lo;
    const float yd = _primed ? (ybp - _prev_ybp) / dt : 0.0f;
    _prev_ybp = ybp;
    if (!_primed) {
        // Let the filters settle on the in-flight trim before trusting anything.
        _prime_s += dt;
        if (_prime_s >= 1.0f / std::max(_cfg.bp_lo_hz, 0.05f)) _primed = true;
        return;
    }
    if (!learn) return;

    const float lambda = std::exp(-dt / std::max(_cfg.forget_s, dt));
    _sxx = lambda * _sxx + x * x;
    _sxy = lambda * _sxy + x * yd;
    _syy = lambda * _syy + yd * yd;
    _n = lambda * _n + 1.0f;

    bool good = false;
    if (_n > 1.0f && _sxx / _n > _cfg.min_excitation * _cfg.min_excitation && _syy > 0.0f) {
        const float b_ls = _sxy / _sxx;
        const float r2 = (_sxy * _sxy) / (_sxx * _syy);
        const float b_nom = nominal_effectiveness();
        const bool plausible = b_ls > 0.0f && (b_nom <= 0.0f || (b_ls > b_nom / _cfg.b_range && b_ls < b_nom * _cfg.b_range));
        if (r2 >= _cfg.min_r2 && plausible && std::isfinite(b_ls)) {
            good = true;
            _b += (b_ls - _b) * std::min(1.0f, dt / std::max(_cfg.learn_tau_s, dt));
            _good_s += dt;
        }
    }
    _confidence += ((good ? 1.0f : 0.0f) - _confidence) * std::min(1.0f, dt / 2.0f);

    // ---- scale: toward the target, slew limited, bounded ----
    const float tgt = std::clamp(std::min(target_scale(), _cap), _cfg.min_scale, _cfg.max_scale);
    const float step = _cfg.slew_per_s * dt * std::max(_scale, _cfg.min_scale);
    _scale += std::clamp(tgt - _scale, -step, step);
    _scale = std::clamp(_scale, _cfg.min_scale, std::min(_cfg.max_scale, _cap));
}

} // namespace control
} // namespace autopilot
