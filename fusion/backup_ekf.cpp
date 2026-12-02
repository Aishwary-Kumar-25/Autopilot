#include "backup_ekf.hpp"
#include <algorithm>
#include <cmath>

namespace autopilot {
namespace fusion {

namespace {
constexpr float G = 9.80665f;

bool finite3(const math::Vector3f& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

// q * exp(theta): rotate by a small body-frame rotation vector.
math::Quaternion apply_rotvec(const math::Quaternion& q, const math::Vector3f& th) {
    const float a = th.length();
    math::Quaternion d;
    if (a < 1e-6f) {
        d = math::Quaternion(1.0f, 0.5f * th.x, 0.5f * th.y, 0.5f * th.z);
    } else {
        const float s = std::sin(0.5f * a) / a;
        d = math::Quaternion(std::cos(0.5f * a), th.x * s, th.y * s, th.z * s);
    }
    math::Quaternion r = q * d;
    r.normalize();
    return r;
}

// Rotation matrix body -> NED.
void rot_matrix(const math::Quaternion& q, float R[3][3]) {
    const float w = q.q0, x = q.q1, y = q.q2, z = q.q3;
    R[0][0] = 1 - 2 * (y * y + z * z); R[0][1] = 2 * (x * y - w * z);     R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z);     R[1][1] = 1 - 2 * (x * x + z * z); R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y);     R[2][1] = 2 * (y * z + w * x);     R[2][2] = 1 - 2 * (x * x + y * y);
}
} // namespace

void BackupEkf::reset() {
    _q = math::Quaternion(1, 0, 0, 0);
    _bias = math::Vector3f(0, 0, 0);
    for (auto& row : _cov)
        for (float& v : row) v = 0.0f;
    _init = false;
    _test_ratio = 0.0f;
}

void BackupEkf::init(const math::Quaternion& q, bool reset_bias) {
    _q = q;
    _q.normalize();
    for (auto& row : _cov)
        for (float& v : row) v = 0.0f;
    for (int i = 0; i < 3; ++i) _cov[i][i] = INIT_ANGLE_SD * INIT_ANGLE_SD;
    if (reset_bias || !finite3(_bias)) _bias = math::Vector3f(0, 0, 0);
    for (int i = 3; i < 6; ++i) _cov[i][i] = INIT_BIAS_SD * INIT_BIAS_SD;
    _test_ratio = 0.0f;
    _init = true;
}

bool BackupEkf::healthy() const {
    if (!_init) return false;
    if (!std::isfinite(_q.q0) || !std::isfinite(_q.q1) || !std::isfinite(_q.q2) || !std::isfinite(_q.q3)) return false;
    if (!finite3(_bias)) return false;
    for (int i = 0; i < 6; ++i)
        if (!std::isfinite(_cov[i][i]) || _cov[i][i] < 0.0f) return false;
    return true;
}

float BackupEkf::tilt_sd() const {
    return std::sqrt(std::max(0.0f, std::max(_cov[0][0], _cov[1][1])));
}

void BackupEkf::predict(const math::Vector3f& w, float dt) {
    _q = apply_rotvec(_q, w * dt);

    // Phi = [[I - [w]x dt, -I dt], [0, I]]
    float F[6][6]{};
    for (int i = 0; i < 6; ++i) F[i][i] = 1.0f;
    F[0][1] = w.z * dt;  F[0][2] = -w.y * dt;
    F[1][0] = -w.z * dt; F[1][2] = w.x * dt;
    F[2][0] = w.y * dt;  F[2][1] = -w.x * dt;
    for (int i = 0; i < 3; ++i) F[i][i + 3] = -dt;

    float FP[6][6]{};
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) {
            float s = 0.0f;
            for (int k = 0; k < 6; ++k) s += F[i][k] * _cov[k][j];
            FP[i][j] = s;
        }
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) {
            float s = 0.0f;
            for (int k = 0; k < 6; ++k) s += FP[i][k] * F[j][k];
            _cov[i][j] = s;
        }
    for (int i = 0; i < 3; ++i) _cov[i][i] += GYRO_NOISE * GYRO_NOISE * dt;
    for (int i = 3; i < 6; ++i) _cov[i][i] += BIAS_WALK * BIAS_WALK * dt;
    // keep symmetric
    for (int i = 0; i < 6; ++i)
        for (int j = i + 1; j < 6; ++j) _cov[i][j] = _cov[j][i] = 0.5f * (_cov[i][j] + _cov[j][i]);
}

float BackupEkf::scalar_update(const float H[6], float y, float r, float dx[6]) {
    float PHt[6];
    for (int i = 0; i < 6; ++i) {
        float s = 0.0f;
        for (int j = 0; j < 6; ++j) s += _cov[i][j] * H[j];
        PHt[i] = s;
    }
    float hx = 0.0f, hph = 0.0f;
    for (int i = 0; i < 6; ++i) {
        hx += H[i] * dx[i];
        hph += H[i] * PHt[i];
    }
    const float innov = y - hx;
    float S = hph + r;
    if (!(S > 1e-12f)) return 0.0f;
    const float nis = innov * innov / S;
    // De-weight outliers instead of rejecting them: a filter that only ever rejects
    // can lock itself out after a disturbance.
    const float gate2 = INNOV_GATE * INNOV_GATE;
    if (nis > gate2) {
        r *= nis / gate2;
        S = hph + r;
    }
    float K[6];
    for (int i = 0; i < 6; ++i) K[i] = PHt[i] / S;
    for (int i = 0; i < 6; ++i) dx[i] += K[i] * innov;
    // P = P - K (H P)   (H P = PHt^T, P symmetric)
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) _cov[i][j] -= K[i] * PHt[j];
    for (int i = 0; i < 6; ++i) {
        if (_cov[i][i] < 1e-10f) _cov[i][i] = 1e-10f;
        for (int j = i + 1; j < 6; ++j) _cov[i][j] = _cov[j][i] = 0.5f * (_cov[i][j] + _cov[j][i]);
    }
    return nis;
}

void BackupEkf::inject(const float dx[6]) {
    _q = apply_rotvec(_q, math::Vector3f(dx[0], dx[1], dx[2]));
    _bias += math::Vector3f(dx[3], dx[4], dx[5]);
    _bias.x = std::max(-BIAS_MAX, std::min(BIAS_MAX, _bias.x));
    _bias.y = std::max(-BIAS_MAX, std::min(BIAS_MAX, _bias.y));
    _bias.z = std::max(-BIAS_MAX, std::min(BIAS_MAX, _bias.z));
}

void BackupEkf::update(const math::Vector3f& gyro, const math::Vector3f& accel, const math::Vector3f* mag,
                       const math::Vector3f* kin_accel_ned, bool mc_in_air, float dt) {
    if (!_init || !(dt > 0.0f) || dt > 0.5f) return;
    if (!finite3(gyro)) return;
    const math::Vector3f w = gyro - _bias;
    predict(w, dt);

    float R[3][3];
    rot_matrix(_q, R);
    float dx[6]{};

    // ---- accelerometer: direction of the specific force ----
    const float fn = accel.length();
    if (finite3(accel) && fn > 0.3f * G && fn < 3.0f * G) {
        math::Vector3f a_ned(0, 0, 0);
        const bool have_kin = kin_accel_ned && finite3(*kin_accel_ned);
        if (have_kin) a_ned = *kin_accel_ned;
        const math::Vector3f sf_ned(a_ned.x, a_ned.y, a_ned.z - G);
        // predicted specific force in body = R^T sf_ned
        const math::Vector3f v(R[0][0] * sf_ned.x + R[1][0] * sf_ned.y + R[2][0] * sf_ned.z,
                               R[0][1] * sf_ned.x + R[1][1] * sf_ned.y + R[2][1] * sf_ned.z,
                               R[0][2] * sf_ned.x + R[1][2] * sf_ned.y + R[2][2] * sf_ned.z);
        const float vn = v.length();
        if (vn > 0.3f * G) {
            // Compare directions only (scaled to g): thrust changes and climb rate change
            // the magnitude, not the direction.
            const math::Vector3f u = v * (G / vn);
            const math::Vector3f m = accel * (G / fn);
            const math::Vector3f y = m - u;
            float sd = have_kin ? ACC_NOISE_GPS : (mc_in_air ? ACC_NOISE_AIR : ACC_NOISE_STILL);
            sd += ACC_NOISE_PER_G_ERR * std::fabs(fn - vn) + ACC_NOISE_PER_RATE * w.length();
            const float r = sd * sd;
            // H_theta = [u]x
            const float H[3][6] = {{0.0f, -u.z, u.y, 0, 0, 0},
                                   {u.z, 0.0f, -u.x, 0, 0, 0},
                                   {-u.y, u.x, 0.0f, 0, 0, 0}};
            const float yv[3] = {y.x, y.y, y.z};
            float nis = 0.0f;
            for (int i = 0; i < 3; ++i) nis += scalar_update(H[i], yv[i], r, dx);
            const float k = std::min(1.0f, dt / 1.0f);
            _test_ratio += k * (nis / 3.0f - _test_ratio);
        }
    }

    // ---- magnetometer: heading only ----
    if (mag && finite3(*mag) && mag->length() > 0.05f) {
        const math::Vector3f mb = *mag;
        const float mn = R[0][0] * mb.x + R[0][1] * mb.y + R[0][2] * mb.z;
        const float me = R[1][0] * mb.x + R[1][1] * mb.y + R[1][2] * mb.z;
        if (mn * mn + me * me > 1e-4f) {
            // estimated field points at heading atan2(me, mn); the true one at 0 (magnetic north)
            const float yaw_err = -std::atan2(me, mn);
            const float H[6] = {R[2][0], R[2][1], R[2][2], 0, 0, 0};
            float dm[6]{};
            for (int i = 0; i < 6; ++i) dm[i] = dx[i];
            scalar_update(H, yaw_err, MAG_YAW_NOISE * MAG_YAW_NOISE, dm);
            // Keep the compass off the tilt: only the earth-Z part of its attitude correction.
            float c[3];
            for (int i = 0; i < 3; ++i) c[i] = dm[i] - dx[i];
            const float cz = R[2][0] * c[0] + R[2][1] * c[1] + R[2][2] * c[2];
            for (int i = 0; i < 3; ++i) dx[i] += R[2][i] * cz;
            for (int i = 3; i < 6; ++i) dx[i] = dm[i];
        }
    }

    inject(dx);
}

} // namespace fusion
} // namespace autopilot
