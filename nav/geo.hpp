#pragma once
/**
 * Latitude / longitude <-> local NED metres, with the same flat-earth
 * (equirectangular) projection the estimator uses for its position
 * (fusion/ahrs_interface.cpp), so a waypoint lands exactly where the estimate
 * says the vehicle is. Accurate to centimetres over a few kilometres.
 */
#include <cmath>
#include <cstdint>

namespace autopilot {
namespace nav {

constexpr double EARTH_RADIUS_M = 6378137.0;
constexpr double DEG2RAD_D = 3.14159265358979323846 / 180.0;

struct GeoOrigin {
    bool valid{false};
    double lat_deg{0.0}, lon_deg{0.0};

    /** North / east metres of (lat, lon) from the origin. */
    void to_ne(double lat_deg_in, double lon_deg_in, float& north, float& east) const {
        north = static_cast<float>((lat_deg_in - lat_deg) * DEG2RAD_D * EARTH_RADIUS_M);
        east = static_cast<float>((lon_deg_in - lon_deg) * DEG2RAD_D * EARTH_RADIUS_M * std::cos(lat_deg * DEG2RAD_D));
    }
    /** Inverse of to_ne(). */
    void to_latlon(float north, float east, double& lat_out, double& lon_out) const {
        lat_out = lat_deg + static_cast<double>(north) / EARTH_RADIUS_M / DEG2RAD_D;
        const double c = std::cos(lat_deg * DEG2RAD_D);
        lon_out = lon_deg + (c > 1e-9 ? static_cast<double>(east) / (EARTH_RADIUS_M * c) / DEG2RAD_D : 0.0);
    }
};

/** MAVLink degE7 integers. */
inline double from_e7(int32_t v) { return static_cast<double>(v) * 1e-7; }
inline int32_t to_e7(double deg) { return static_cast<int32_t>(std::llround(deg * 1e7)); }

} // namespace nav
} // namespace autopilot
