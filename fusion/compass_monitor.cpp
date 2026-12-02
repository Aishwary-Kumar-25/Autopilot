#include "compass_monitor.hpp"
#include <algorithm>
#include <cmath>

namespace autopilot {
namespace fusion {

namespace {
constexpr float PI_F = 3.14159265f;
constexpr float DEG = PI_F / 180.0f;

float wrap_pi(float a) {
    while (a > PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

bool finite3(const math::Vector3f& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

float comp(const math::Vector3f& v, int k) { return k == 0 ? v.x : (k == 1 ? v.y : v.z); }

// Tilt-compensated magnetic heading (same convention as SensorFusion::mag_heading_correction).
bool field_heading(const math::Vector3f& m, float roll, float pitch, float& out) {
    const float sr = std::sin(roll), cr = std::cos(roll), sp = std::sin(pitch), cp = std::cos(pitch);
    const float mx = m.x * cp + m.y * sr * sp + m.z * cr * sp;
    const float my = m.y * cr - m.z * sr;
    if (mx * mx + my * my < 1e-6f) return false;
    out = std::atan2(-my, mx);
    return true;
}
} // namespace

void CompassMonitor::reset() {
    const bool learn = _learn_enabled;
    Slot saved[MAX_COMPASSES];
    for (int i = 0; i < MAX_COMPASSES; ++i) {
        saved[i].pending_offset = _st[i].pending_offset;
        saved[i].saved_offset = _st[i].saved_offset;
    }
    *this = CompassMonitor{};
    _learn_enabled = learn;
    for (int i = 0; i < MAX_COMPASSES; ++i) {
        _st[i].pending_offset = saved[i].pending_offset;
        _st[i].saved_offset = saved[i].saved_offset;
    }
}

void CompassMonitor::set_saved_offset(int i, const math::Vector3f& offset) {
    if (i < 0 || i >= MAX_COMPASSES || !finite3(offset)) return;
    _st[i].saved_offset = offset;
    _st[i].pending_offset = true;
    if (i < _n && _st[i].sensor) {
        _st[i].sensor->set_calibration(offset, _st[i].sensor->get_cal_scale());
        _st[i].pending_offset = false;
        // The learner's offset was relative to the old calibration.
        _st[i].learn.active = false;
    }
}

void CompassMonitor::set_saved_offset_axis(int i, int axis, float value) {
    if (i < 0 || i >= MAX_COMPASSES || axis < 0 || axis > 2 || !std::isfinite(value)) return;
    math::Vector3f o = _st[i].saved_offset;
    if (i < _n && _st[i].sensor && !_st[i].pending_offset) o = _st[i].sensor->get_cal_offset();
    (axis == 0 ? o.x : axis == 1 ? o.y : o.z) = value;
    set_saved_offset(i, o);
}

bool CompassMonitor::current_offset(int i, math::Vector3f& out) const {
    if (i < 0 || i >= _n || !_st[i].sensor) return false;
    out = _st[i].sensor->get_cal_offset();
    return true;
}

int CompassMonitor::index_of(const drivers::CompassSensor* c) const {
    for (int i = 0; i < _n; ++i) if (_st[i].sensor == c) return i;
    return -1;
}

bool CompassMonitor::sample_ok(const drivers::CompassSensor* c) const {
    const int i = index_of(c);
    return i < 0 || _st[i].pub.sample_ok;
}

uint32_t CompassMonitor::inconsistent_mask() const {
    uint32_t m = 0;
    for (int i = 0; i < _n; ++i) if (_st[i].pub.inconsistent) m |= 1u << i;
    return m;
}

uint32_t CompassMonitor::total_relearns() const {
    uint32_t n = 0;
    for (int i = 0; i < _n; ++i) n += _st[i].pub.relearns;
    return n;
}

void CompassMonitor::collect(drivers::SensorManager* sm) {
    for (const auto& p : sm->get_all_sensors()) {
        if (!p || p->type() != drivers::SensorType::MAGNETOMETER) continue;
        auto* c = static_cast<drivers::CompassSensor*>(p.get());
        if (index_of(c) >= 0 || _n >= MAX_COMPASSES) continue;
        Slot& s = _st[_n++];
        s.sensor = c;
        s.pub.sensor = c;
        if (s.pending_offset) {
            c->set_calibration(s.saved_offset, c->get_cal_scale());
            s.pending_offset = false;
        }
    }
    // A compass that was removed (hot-swap): drop its slot, keep the order of the rest.
    for (int i = 0; i < _n;) {
        bool present = false;
        for (const auto& p : sm->get_all_sensors()) present = present || p.get() == _st[i].sensor;
        if (present) { ++i; continue; }
        sm->set_compass_inconsistent(_st[i].sensor, false);
        for (int j = i; j + 1 < _n; ++j) _st[j] = _st[j + 1];
        _st[--_n] = Slot{};
    }
}

void CompassMonitor::check(Slot& s, const math::Quaternion& q, bool armed, float roll, float pitch) {
    Status& st = s.pub;
    const math::Vector3f& m = s.sensor->get_field_gauss();
    const float len = finite3(m) ? m.length() : 0.0f;
    if (len < 1e-3f) {
        st.sample_ok = false;
        return;
    }
    bool ok = true;
    const bool level_enough = std::cos(roll) * std::cos(pitch) > std::cos(MAX_TILT_DEG * DEG);
    if (_ref_valid) {
        const float ref = _b_ref.length();
        st.field_ratio = len / ref;
        if (std::fabs(st.field_ratio - 1.0f) > FIELD_RATIO_TOL) ok = false;
        if (level_enough) {
            const math::Vector3f m_ned = q.rotate_vector(m);
            const float dip = std::asin(std::max(-1.0f, std::min(1.0f, m_ned.z / len)));
            const float dip_ref = std::asin(std::max(-1.0f, std::min(1.0f, _b_ref.z / ref)));
            st.dip_err_deg = std::fabs(dip - dip_ref) / DEG;
            if (st.dip_err_deg > DIP_TOL_DEG) ok = false;
        }
    } else {
        st.field_ratio = 1.0f;
        st.dip_err_deg = 0.0f;
        if (len < FIELD_MIN_G || len > FIELD_MAX_G) ok = false;
    }
    st.heading_innov_deg = 0.0f;
    float h;
    if (armed && _heading_valid && level_enough && field_heading(m, roll, pitch, h)) {
        st.heading_innov_deg = wrap_pi(h - _heading_ref) / DEG;
        if (std::fabs(st.heading_innov_deg) > HEADING_TOL_DEG) ok = false;
    }
    st.sample_ok = ok;
}

void CompassMonitor::update(drivers::SensorManager* sm, const math::Quaternion& q, const math::Vector3f& gyro,
                            bool armed, bool learn_allowed, float dt) {
    if (!sm || !(dt > 0.0f)) return;
    collect(sm);
    if (_n == 0) return;

    float roll, pitch, yaw;
    q.to_euler(roll, pitch, yaw);
    if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw)) return;

    // Gyro-held heading: Euler yaw rate from the body rates, pulled slowly to the estimate.
    if (!_heading_valid || (armed && !_was_armed)) {
        _heading_ref = yaw;
        _heading_valid = true;
    } else {
        const float cp = std::max(0.05f, std::cos(pitch));
        const float yaw_rate = (gyro.y * std::sin(roll) + gyro.z * std::cos(roll)) / cp;
        if (std::isfinite(yaw_rate)) _heading_ref = wrap_pi(_heading_ref + yaw_rate * dt);
        const float tau = armed ? HEADING_REF_TAU_S : HEADING_REF_TAU_GROUND_S;
        _heading_ref = wrap_pi(_heading_ref + std::min(1.0f, dt / tau) * wrap_pi(yaw - _heading_ref));
    }

    // Per-compass checks.
    for (int i = 0; i < _n; ++i) {
        Slot& s = _st[i];
        if (sm->verdict(s.sensor) == drivers::SensorHealth::FAILED) {
            s.pub.sample_ok = false;
            continue;
        }
        check(s, q, armed, roll, pitch);
    }

    // Pairs: two compasses pointing different ways can't both be right. Blame the one
    // that fits the Earth field / gyro heading worse; if that's a draw, keep the
    // primary (the compass SensorManager is using) and blame the other.
    const drivers::CompassSensor* active = sm->get_active_compass();
    for (int i = 0; i < _n; ++i) _st[i].pub.pair_err_deg = 0.0f;
    for (int i = 0; i < _n; ++i) {
        for (int j = i + 1; j < _n; ++j) {
            Slot& a = _st[i];
            Slot& b = _st[j];
            if (sm->verdict(a.sensor) == drivers::SensorHealth::FAILED ||
                sm->verdict(b.sensor) == drivers::SensorHealth::FAILED) continue;
            const math::Vector3f& ma = a.sensor->get_field_gauss();
            const math::Vector3f& mb = b.sensor->get_field_gauss();
            const float la = ma.length(), lb = mb.length();
            if (!(la > 1e-3f) || !(lb > 1e-3f)) continue;
            const float c = std::max(-1.0f, std::min(1.0f, ma.dot(mb) / (la * lb)));
            const float ang = std::acos(c) / DEG;
            a.pub.pair_err_deg = std::max(a.pub.pair_err_deg, ang);
            b.pub.pair_err_deg = std::max(b.pub.pair_err_deg, ang);
            const bool len_differs = std::fabs(la - lb) > FIELD_RATIO_TOL * std::max(la, lb);
            if (ang <= PAIR_TOL_DEG && !len_differs) continue;
            if (!a.pub.sample_ok || !b.pub.sample_ok) continue;   // already caught one
            auto score = [&](const Status& st) {
                float sc = std::fabs(st.field_ratio - 1.0f) / FIELD_RATIO_TOL;
                sc = std::max(sc, st.dip_err_deg / DIP_TOL_DEG);
                sc = std::max(sc, std::fabs(st.heading_innov_deg) / HEADING_TOL_DEG);
                return sc;
            };
            const float sa = score(a.pub), sb = score(b.pub);
            Slot* bad;
            if (sa > sb + 0.25f) bad = &a;
            else if (sb > sa + 0.25f) bad = &b;
            else bad = (a.sensor == active) ? &b : &a;
            bad->pub.sample_ok = false;
        }
    }

    // Persistence -> inconsistent / recovered, and tell SensorManager (DEGRADED -> failover).
    for (int i = 0; i < _n; ++i) {
        Slot& s = _st[i];
        if (s.pub.sample_ok) {
            // Leaky: a compass that fails a third of its samples (a disturbance right at
            // the edge of the checks) is still caught. Recovery needs a clean run.
            s.bad_s = std::max(0.0f, s.bad_s - 0.5f * dt);
            s.good_s += dt;
            if (s.pub.inconsistent && s.good_s > RECOVER_TIME_S) s.pub.inconsistent = false;
        } else {
            s.good_s = 0.0f;
            s.bad_s += dt;
            if (s.bad_s > FAIL_TIME_S) s.pub.inconsistent = true;
        }
        sm->set_compass_inconsistent(s.sensor, s.pub.inconsistent);
    }

    // Earth field reference: learned on the ground from the compass in use, frozen while armed.
    if (!armed) {
        const int ai = index_of(active);
        if (ai >= 0 && _st[ai].pub.sample_ok && !_st[ai].pub.inconsistent) {
            const math::Vector3f m_ned = q.rotate_vector(_st[ai].sensor->get_field_gauss());
            if (finite3(m_ned)) {
                if (_ref_time_s == 0.0f) _b_ref = m_ned;
                _b_ref += (m_ned - _b_ref) * std::min(1.0f, dt / REF_TAU_S);
                _ref_time_s += dt;
                if (_ref_time_s > 0.5f) _ref_valid = true;   // starts at the first sample, then averages
            }
        }
    }

    // Offset learning in flight.
    _calm_s = gyro.length() > LEARN_MAX_RATE ? 0.0f : _calm_s + dt;
    const bool learning = armed && learn_allowed && _learn_enabled && _ref_valid;
    // Reference compass for the pair measurement: the one being fused, if it passes everything.
    const int ref_i = index_of(active);
    const bool ref_ok = ref_i >= 0 && _st[ref_i].pub.sample_ok && !_st[ref_i].pub.inconsistent &&
                        sm->verdict(active) == drivers::SensorHealth::HEALTHY;
    for (int i = 0; i < _n; ++i) {
        Slot& s = _st[i];
        // Only a compass that is left out is learned: its heading reference (the other
        // compass, or the gyro) is then independent of it. Learning the compass that
        // steers the heading feeds its own error back (seen with an unlearned gyro bias:
        // the vehicle creeps round, and the creep was read as an offset).
        if (!learning || !s.pub.inconsistent) {
            s.learn.active = false;
            continue;
        }
        if (sm->verdict(s.sensor) == drivers::SensorHealth::FAILED) continue;
        if (!s.learn.active) start_learner(s.learn);
        s.learn.since_update_s += dt;
        if (s.learn.since_update_s < 1.0f / LEARN_RATE_HZ) continue;
        if (_calm_s < LEARN_SETTLE_S) continue;   // keep accumulating the process noise time
        // Only for a compass already caught by the checks: a healthy backup must not be
        // pulled toward a primary that drifts slowly (it is the evidence against it).
        const math::Vector3f* ref = (ref_ok && ref_i != i && s.pub.inconsistent)
                                        ? &_st[ref_i].sensor->get_field_gauss() : nullptr;
        learn(s, q, ref, s.learn.since_update_s);
        s.learn.since_update_s = 0.0f;
        maybe_apply(s);
    }
    _was_armed = armed;
}

void CompassMonitor::start_learner(Learner& l) const {
    l = Learner{};
    l.active = true;
    l.x[0] = _b_ref.x;
    l.x[1] = _b_ref.y;
    l.x[2] = _b_ref.z;
    for (int k = 0; k < 3; ++k) {
        l.P[k][k] = double(LEARN_B_STD) * LEARN_B_STD;   // the field may have changed too
        l.P[3 + k][3 + k] = double(LEARN_O_STD) * LEARN_O_STD;
    }
}

void CompassMonitor::learn(Slot& s, const math::Quaternion& q, const math::Vector3f* ref_field, float dt) {
    Learner& l = s.learn;
    const math::Vector3f& z = s.sensor->get_field_gauss();
    if (!finite3(z)) return;
    l.time_s += dt;

    // Process noise: the field along the flight path and the offset may both wander.
    for (int k = 0; k < 3; ++k) {
        l.P[k][k] += double(LEARN_B_NOISE) * LEARN_B_NOISE * dt;
        l.P[3 + k][3 + k] += double(LEARN_O_NOISE) * LEARN_O_NOISE * dt;
    }

    // Rt = R^T (earth -> body): column j = R^T e_j.
    const math::Quaternion qc = q.conjugate();
    const math::Vector3f c0 = qc.rotate_vector(math::Vector3f(1, 0, 0));
    const math::Vector3f c1 = qc.rotate_vector(math::Vector3f(0, 1, 0));
    const math::Vector3f c2 = qc.rotate_vector(math::Vector3f(0, 0, 1));
    double Rt[3][3];
    for (int k = 0; k < 3; ++k) {
        Rt[k][0] = comp(c0, k);
        Rt[k][1] = comp(c1, k);
        Rt[k][2] = comp(c2, k);
    }

    // Residual before the update (for the restart and apply decisions).
    double r2 = 0.0;
    for (int k = 0; k < 3; ++k) {
        const double h = Rt[k][0] * l.x[0] + Rt[k][1] * l.x[1] + Rt[k][2] * l.x[2] + l.x[3 + k];
        const double r = comp(z, k) - h;
        r2 += r * r;
    }
    const float rlen = static_cast<float>(std::sqrt(r2));
    l.resid_var += std::min(1.0f, dt / 2.0f) * (static_cast<float>(r2 / 3.0) - l.resid_var);
    // A new disturbance (or one that went away): the converged filter would take minutes
    // to follow. Forget the offset and learn it again.
    l.big_resid_s = rlen > LEARN_RESET_INNOV ? l.big_resid_s + dt : 0.0f;
    if (l.big_resid_s > 1.0f) {
        // Body-fixed (offset) or ground-fixed (field)? Unknown until the vehicle turns.
        for (int k = 0; k < 6; ++k)
            for (int j = 0; j < 6; ++j) l.P[k][j] = 0.0;
        for (int k = 0; k < 3; ++k) {
            l.P[k][k] = double(LEARN_B_STD) * LEARN_B_STD;
            l.P[3 + k][3 + k] = double(LEARN_O_STD) * LEARN_O_STD;
        }
        l.big_resid_s = 0.0f;
        l.time_s = 0.0f;
        l.resid_var = static_cast<float>(r2 / 3.0);
    }

    // Sequential scalar updates, one body axis at a time.
    const double Rn = double(LEARN_MEAS_STD) * LEARN_MEAS_STD;
    for (int k = 0; k < 3; ++k) {
        double H[6] = {Rt[k][0], Rt[k][1], Rt[k][2], 0.0, 0.0, 0.0};
        H[3 + k] = 1.0;
        double PH[6];
        for (int a = 0; a < 6; ++a) {
            PH[a] = 0.0;
            for (int b = 0; b < 6; ++b) PH[a] += l.P[a][b] * H[b];
        }
        double S = Rn;
        for (int a = 0; a < 6; ++a) S += H[a] * PH[a];
        double hx = 0.0;
        for (int a = 0; a < 6; ++a) hx += H[a] * l.x[a];
        const double innov = comp(z, k) - hx;
        for (int a = 0; a < 6; ++a) l.x[a] += PH[a] / S * innov;
        for (int a = 0; a < 6; ++a)
            for (int b = 0; b < 6; ++b) l.P[a][b] -= PH[a] * PH[b] / S;
    }
    // Pair measurement: m_i - m_ref = o_i (the reference is trusted, its own offset ~0).
    if (ref_field && finite3(*ref_field)) {
        const double Rp = double(LEARN_PAIR_STD) * LEARN_PAIR_STD;
        for (int k = 0; k < 3; ++k) {
            const int o = 3 + k;
            const double S = l.P[o][o] + Rp;
            const double innov = (comp(z, k) - comp(*ref_field, k)) - l.x[o];
            double Pk[6];
            for (int a = 0; a < 6; ++a) Pk[a] = l.P[a][o];
            for (int a = 0; a < 6; ++a) l.x[a] += Pk[a] / S * innov;
            for (int a = 0; a < 6; ++a)
                for (int b = 0; b < 6; ++b) l.P[a][b] -= Pk[a] * Pk[b] / S;
        }
    }
    // Keep P symmetric and its diagonal positive (float drift over long flights).
    for (int a = 0; a < 6; ++a) {
        l.P[a][a] = std::max(l.P[a][a], 1e-10);
        for (int b = a + 1; b < 6; ++b) l.P[a][b] = l.P[b][a] = 0.5 * (l.P[a][b] + l.P[b][a]);
    }

    s.pub.learned_offset = math::Vector3f(float(l.x[3]), float(l.x[4]), float(l.x[5]));
    s.pub.offset_std = math::Vector3f(float(std::sqrt(l.P[3][3])), float(std::sqrt(l.P[4][4])),
                                      float(std::sqrt(l.P[5][5])));
}

void CompassMonitor::maybe_apply(Slot& s) {
    Learner& l = s.learn;
    if (l.time_s < APPLY_MIN_TIME_S || std::sqrt(l.resid_var) > APPLY_RESIDUAL) return;
    const bool refine = s.pub.relearns > 0;
    double d[3] = {0, 0, 0};
    bool worth = false;
    for (int k = 0; k < 3; ++k) {
        const double sd = std::sqrt(l.P[3 + k][3 + k]);
        if (sd >= APPLY_STD) continue;
        d[k] = l.x[3 + k];
        const double a = std::fabs(d[k]);
        if (a >= APPLY_MIN || (refine && a >= APPLY_REFINE_MIN && a > 3.0 * sd)) worth = true;
    }
    if (!worth) return;
    // corrected = (raw - offset) * scale: a reading too large by d needs offset += d / scale.
    const math::Vector3f sc = s.sensor->get_cal_scale();
    const math::Vector3f off = s.sensor->get_cal_offset();
    const math::Vector3f add(float(d[0]) / (sc.x != 0.0f ? sc.x : 1.0f), float(d[1]) / (sc.y != 0.0f ? sc.y : 1.0f),
                             float(d[2]) / (sc.z != 0.0f ? sc.z : 1.0f));
    s.sensor->set_calibration(off + add, sc);
    for (int k = 0; k < 3; ++k) l.x[3 + k] -= d[k];
    s.pub.learned_offset = math::Vector3f(float(l.x[3]), float(l.x[4]), float(l.x[5]));
    ++s.pub.relearns;
}

} // namespace fusion
} // namespace autopilot
