#include "nav/landing_target.hpp"
#include <cmath>

namespace autopilot {
namespace nav {

namespace {
bool finite3(float a, float b, float c) { return std::isfinite(a) && std::isfinite(b) && std::isfinite(c); }
} // namespace

bool landing_target_to_local(const LandingTargetMeas& m, const fusion::VehicleState& st, float height_agl_m,
                             float& north, float& east) {
    const float pn = st.position_ned.x, pe = st.position_ned.y;
    if (m.position_valid) {
        if (!finite3(m.x, m.y, m.frame == LT_FRAME_BODY_FRD ? m.z : 0.0f)) return false;
        switch (m.frame) {
            case LT_FRAME_LOCAL_NED:
                north = m.x;
                east = m.y;
                return true;
            case LT_FRAME_LOCAL_OFFSET_NED:
                if (!st.position_valid) return false;
                north = pn + m.x;
                east = pe + m.y;
                return true;
            case LT_FRAME_BODY_FRD: {
                if (!st.position_valid || !st.attitude_valid) return false;
                const math::Vector3f v = st.attitude_q.rotate_vector(math::Vector3f(m.x, m.y, m.z));
                north = pn + v.x;
                east = pe + v.y;
                return true;
            }
            case LT_FRAME_LOCAL_FRD: {
                if (!st.position_valid || !st.attitude_valid) return false;
                const float c = std::cos(st.euler_rad.z), s = std::sin(st.euler_rad.z);
                north = pn + c * m.x - s * m.y;
                east = pe + s * m.x + c * m.y;
                return true;
            }
            default:
                return false;
        }
    }
    // Angles in a downward camera: image right = body right, image down = body back.
    if (!finite3(m.angle_x, m.angle_y, m.distance) || !st.position_valid || !st.attitude_valid) return false;
    if (std::fabs(m.angle_x) > 1.4f || std::fabs(m.angle_y) > 1.4f) return false;   // beyond ~80 deg: nonsense
    math::Vector3f los(-std::tan(m.angle_y), std::tan(m.angle_x), 1.0f);
    los = los * (1.0f / los.length());
    const math::Vector3f ned = st.attitude_q.rotate_vector(los);
    if (ned.z < 0.1f) return false;   // not looking down
    float range;
    if (m.distance > 0.0f) {
        range = m.distance;
    } else {
        if (!(height_agl_m > 0.3f)) return false;
        range = height_agl_m / ned.z;
    }
    north = pn + ned.x * range;
    east = pe + ned.y * range;
    return true;
}

} // namespace nav
} // namespace autopilot
