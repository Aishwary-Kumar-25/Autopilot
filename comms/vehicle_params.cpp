#include "comms/vehicle_params.hpp"
#include <algorithm>
#include "system/build_config.hpp"
#include <cctype>
#include <cmath>
#include <string>

namespace autopilot {
namespace comms {

using vehicles::UAVPid;
using vehicles::UAVVehicle;
using vehicles::VehicleManager;
using vehicles::VehicleType;

namespace {

enum class Gain : uint8_t { P, I, D };

struct PidParam {
    const char* name;
    UAVPid loop;
    Gain gain;
    float fallback;   // used when the active vehicle isn't a UAV at registration
    float max;
};

// Defaults mirror UAVVehicle::setup_pids(); the live UAV's gains win if present.
[[maybe_unused]] const PidParam PID_PARAMS[] = {
    {"MC_ROLL_P",       UAVPid::ROLL_ANGLE,  Gain::P, 4.5f,   20.0f},
    {"MC_PITCH_P",      UAVPid::PITCH_ANGLE, Gain::P, 4.5f,   20.0f},
    {"MC_ROLLRATE_P",   UAVPid::ROLL_RATE,   Gain::P, 0.15f,  2.0f},
    {"MC_ROLLRATE_I",   UAVPid::ROLL_RATE,   Gain::I, 0.10f,  2.0f},
    {"MC_ROLLRATE_D",   UAVPid::ROLL_RATE,   Gain::D, 0.004f, 0.1f},
    {"MC_PITCHRATE_P",  UAVPid::PITCH_RATE,  Gain::P, 0.15f,  2.0f},
    {"MC_PITCHRATE_I",  UAVPid::PITCH_RATE,  Gain::I, 0.10f,  2.0f},
    {"MC_PITCHRATE_D",  UAVPid::PITCH_RATE,  Gain::D, 0.004f, 0.1f},
    {"MC_YAWRATE_P",    UAVPid::YAW_RATE,    Gain::P, 0.20f,  2.0f},
    {"MC_YAWRATE_I",    UAVPid::YAW_RATE,    Gain::I, 0.05f,  2.0f},
    {"MC_ALT_P",        UAVPid::ALTITUDE,    Gain::P, 1.0f,   5.0f},
    {"MC_CLIMB_P",      UAVPid::CLIMB_RATE,  Gain::P, 0.3f,   2.0f},
    {"MC_CLIMB_I",      UAVPid::CLIMB_RATE,  Gain::I, 0.1f,   2.0f},
    {"MC_CLIMB_D",      UAVPid::CLIMB_RATE,  Gain::D, 0.02f,  0.5f},
};

// The active vehicle as a multicopter / ROV, or nullptr. Only call these inside
// `if constexpr (cfg::VEHICLE_UAV / VEHICLE_ROV)`: without that vehicle in the
// build its class has no code to call (see system/build_config.hpp).
[[maybe_unused]] UAVVehicle* active_uav(VehicleManager& vm) {
    if constexpr (cfg::VEHICLE_UAV) return dynamic_cast<UAVVehicle*>(vm.get_active_vehicle());
    else return nullptr;
}
[[maybe_unused]] vehicles::ROVVehicle* active_rov(VehicleManager& vm) {
    if constexpr (cfg::VEHICLE_ROV) return dynamic_cast<vehicles::ROVVehicle*>(vm.get_active_vehicle());
    else return nullptr;
}

[[maybe_unused]] float read_gain(const math::PID& pid, Gain g) {
    const auto& c = pid.config();
    return g == Gain::P ? c.kp : g == Gain::I ? c.ki : c.kd;
}

} // namespace

namespace {
const char* const UAV_MODES[] = {"MANUAL", "STABILIZE", "ALT_HOLD", "POS_HOLD", "AUTO", "RTL", "LAND"};
const char* const UGV_MODES[] = {"MANUAL", "HEADING_HOLD", "SPEED_HOLD", "HOLD", "AUTO", "RTL"};
const char* const ROV_MODES[] = {"MANUAL", "STABILIZE", "DEPTH_HOLD"};
constexpr uint32_t NUM_UAV_MODES = sizeof(UAV_MODES) / sizeof(UAV_MODES[0]);
constexpr uint32_t NUM_UGV_MODES = sizeof(UGV_MODES) / sizeof(UGV_MODES[0]);
constexpr uint32_t NUM_ROV_MODES = sizeof(ROV_MODES) / sizeof(ROV_MODES[0]);
static_assert(NUM_UAV_MODES <= NUM_VEHICLE_MODES, "mode table");
} // namespace

uint32_t vehicle_mode_count(VehicleType type) {
    switch (type) {
        case VehicleType::UGV_GROUND_ROVER:
        case VehicleType::USV_SURFACE_BOAT: return NUM_UGV_MODES;
        case VehicleType::ROV_SUBMARINE: return NUM_ROV_MODES;
        case VehicleType::UAV_MULTICOPTER:
        default: return NUM_UAV_MODES;
    }
}

bool set_vehicle_mode(VehicleManager& vm, uint32_t mode, const char** why) {
    auto* v = vm.get_active_vehicle();
    if (!v) return false;
    if (mode >= vehicle_mode_count(vm.get_active_type())) {
        if (why) *why = "mode not available on this vehicle";
        return false;
    }
    if constexpr (cfg::VEHICLE_UAV) {
        if (auto* u = dynamic_cast<UAVVehicle*>(v)) return u->set_mode(static_cast<vehicles::UAVFlightMode>(mode), why);
    }
    if constexpr (cfg::UGV_CODE) {
        if (auto* g = dynamic_cast<vehicles::UGVVehicle*>(v)) return g->set_mode(static_cast<vehicles::UGVMode>(mode), why);
    }
    if constexpr (cfg::VEHICLE_ROV) {
        if (auto* r = dynamic_cast<vehicles::ROVVehicle*>(v)) {
            r->set_mode(static_cast<vehicles::ROVMode>(mode));
            return true;
        }
    }
    return false;
}

uint32_t get_vehicle_mode(VehicleManager& vm) {
    auto* v = vm.get_active_vehicle();
    if constexpr (cfg::VEHICLE_UAV) {
        if (auto* u = dynamic_cast<UAVVehicle*>(v)) return static_cast<uint32_t>(u->get_mode());
    }
    if constexpr (cfg::UGV_CODE) {
        if (auto* g = dynamic_cast<vehicles::UGVVehicle*>(v)) return static_cast<uint32_t>(g->get_mode());
    }
    if constexpr (cfg::VEHICLE_ROV) {
        if (auto* r = dynamic_cast<vehicles::ROVVehicle*>(v)) return static_cast<uint32_t>(r->get_mode());
    }
    return 0;
}

const char* vehicle_mode_name(VehicleType type, uint32_t mode) {
    if (mode >= vehicle_mode_count(type)) return "UNKNOWN";
    switch (type) {
        case VehicleType::UGV_GROUND_ROVER:
        case VehicleType::USV_SURFACE_BOAT: return UGV_MODES[mode];
        case VehicleType::ROV_SUBMARINE: return ROV_MODES[mode];
        case VehicleType::UAV_MULTICOPTER:
        default: return UAV_MODES[mode];
    }
}

int vehicle_mode_from_name(VehicleType type, const std::string& name) {
    std::string up;
    for (char c : name) up += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    if (up == "LOITER" || up == "POSHOLD" || up == "POSITION") up = "POS_HOLD";
    if (up == "MISSION") up = "AUTO";
    for (uint32_t i = 0; i < vehicle_mode_count(type); ++i) {
        if (up == vehicle_mode_name(type, i)) return static_cast<int>(i);
    }
    return -1;
}

void register_vehicle_params(ParamStore& store, VehicleManager& vm) {
    using T = ParamStore::Type;
    VehicleManager* m = &vm;

    // Flight mode as a parameter too: works from any GCS's parameter editor, even
    // ones that only know their own firmware's mode names.
    const int fltmode = store.add_live("FLTMODE", T::INT32, 0, NUM_VEHICLE_MODES - 1,
        [m] { return static_cast<float>(get_vehicle_mode(*m)); },
        [m](float v) { return set_vehicle_mode(*m, static_cast<uint32_t>(v), nullptr); });
    // The mode is state, not configuration: always boot in the vehicle's default mode.
    if (fltmode >= 0) store.set_persistent(static_cast<size_t>(fltmode), false);

    // ---- vehicle profile / frame (live: other code can change these too) ----
    // 0 multicopter, 1 rover, 2 ROV/sub, 3 boat
    store.add_live("VEHICLE_TYPE", T::INT32, 0, 3,
        [m] { return static_cast<float>(m->get_active_type()); },
        [m](float v) {
            if (m->is_armed()) return false;   // never swap the controller of a flying vehicle
            std::string reason;
            return m->switch_vehicle(static_cast<VehicleType>(static_cast<int>(v)), reason);
        });
    // Parameters of one vehicle type only exist in builds that contain it.
    if constexpr (cfg::VEHICLE_UAV) {
        store.add_live("UAV_ROTORS", T::INT32, 3, 16,
            [m] { auto* u = active_uav(*m); return u ? static_cast<float>(u->get_rotor_count()) : 4.0f; },
            [m](float v) {
                auto* u = active_uav(*m);
                if (!u || m->is_armed()) return false;
                return u->set_rotor_count(static_cast<uint8_t>(v));
            });
        // 1 = detect a dead motor in flight and re-allocate control to the others
        // (see control/motor_failure_detector.hpp), 0 = off.
        store.add("MOT_FAIL_DETECT", T::INT32, 1.0f, 0, 1, [m](float v) {
            if (auto* u = active_uav(*m)) u->set_motor_failure_detection(v >= 0.5f);
            return true;
        });
    }
    if constexpr (cfg::VEHICLE_ROV) {
        store.add_live("ROV_THRUSTERS", T::INT32, 2, 16,
            [m] { auto* r = active_rov(*m); return r ? static_cast<float>(r->get_thruster_count()) : 6.0f; },
            [m](float v) {
                auto* r = active_rov(*m);
                if (!r || m->is_armed()) return false;
                return r->set_thruster_count(static_cast<uint8_t>(v));
            });
    }

    // ---- failsafe (applies to whichever vehicle is active) ----
    const auto* veh = vm.get_active_vehicle();
    const control::Failsafe::Config fs = veh ? veh->get_failsafe().config() : control::Failsafe::Config{};
    store.add("FS_RC_TIMEOUT", T::INT32, static_cast<float>(fs.rc_timeout_ms), 100, 5000, [m](float v) {
        if (auto* a = m->get_active_vehicle()) {
            auto c = a->get_failsafe().config();
            c.rc_timeout_ms = static_cast<uint32_t>(v);
            a->get_failsafe().set_config(c);
        }
        return true;
    });
    store.add("FS_BATT_LOW_V", T::FLOAT, fs.battery_low_v, 0.0f, 60.0f, [m](float v) {
        if (auto* a = m->get_active_vehicle()) {
            auto c = a->get_failsafe().config();
            c.battery_low_v = v;
            a->get_failsafe().set_config(c);
        }
        return true;
    });

    // RC loss / low battery with a good GPS position: 1 = return home and land (default),
    // 0 = land where it is.
    if constexpr (cfg::VEHICLE_UAV) {
        store.add("FS_RTL", T::INT32, 1.0f, 0, 1, [m](float v) {
            if (auto* u = active_uav(*m)) u->set_failsafe_rtl(v >= 0.5f);
            return true;
        });
    }

    // ---- predictive failsafe (shared by every profile; control/predictive_failsafe.hpp) ----
    control::PredictiveFailsafe* pf = &vm.get_predictor();
    const control::PredictiveFailsafe::Config pc = pf->config();
    // Pack capacity in mAh; 0 = unknown (then only the voltage trend is used, which
    // needs FS_BATT_LOW_V).
    store.add("BATT_CAPACITY", T::FLOAT, pc.capacity_mah, 0.0f, 200000.0f, [pf](float v) {
        pf->config().capacity_mah = v;
        return true;
    });
    // Bitmask: 1 = return when the battery only just covers the trip home,
    // 2 = return when the GPS is getting worse. 0 = off.
    store.add("FS_PREDICT", T::INT32, static_cast<float>(pc.enable), 0, 3, [pf](float v) {
        pf->config().enable = static_cast<uint8_t>(v);
        return true;
    });
    // Land with at least this % of the pack left.
    store.add("FS_PRED_RESERVE", T::FLOAT, pc.reserve_pct, 0.0f, 50.0f, [pf](float v) {
        pf->config().reserve_pct = v;
        return true;
    });
    // Safety factor on the time / energy the trip home needs.
    store.add("FS_PRED_MARGIN", T::FLOAT, pc.margin, 1.0f, 3.0f, [pf](float v) {
        pf->config().margin = v;
        return true;
    });

    // ---- navigation / missions (shared navigator; see nav/navigator.hpp) ----
    nav::Navigator* nv = &vm.get_navigator();
    const nav::Navigator::Config nc = nv->config();
    auto nav_param = [&store, nv](const char* name, float def, float lo, float hi, float nav::Navigator::Config::*field) {
        store.add(name, ParamStore::Type::FLOAT, def, lo, hi, [nv, field](float v) {
            nv->config().*field = v;
            return true;
        });
    };
    nav_param("WP_SPEED", nc.cruise_speed_m_s, 0.5f, 20.0f, &nav::Navigator::Config::cruise_speed_m_s);
    nav_param("WP_SPEED_GND", nc.ground_speed_m_s, 0.2f, 10.0f, &nav::Navigator::Config::ground_speed_m_s);
    nav_param("WP_RADIUS", nc.wp_radius_m, 0.3f, 50.0f, &nav::Navigator::Config::wp_radius_m);
    nav_param("RTL_ALT", nc.rtl_alt_m, 2.0f, 120.0f, &nav::Navigator::Config::rtl_alt_m);
    nav_param("LAND_SPEED", nc.land_speed_m_s, 0.2f, 2.0f, &nav::Navigator::Config::land_speed_m_s);
    // Vision safe landing: a companion computer's LANDING_TARGET moves the landing (nav/navigator.hpp)
    store.add("VLAND_ENABLE", T::INT32, nc.vland_enable ? 1.0f : 0.0f, 0, 1, [nv](float v) {
        nv->config().vland_enable = v >= 0.5f;
        return true;
    });
    nav_param("VLAND_MAX_M", nc.vland_max_m, 1.0f, 50.0f, &nav::Navigator::Config::vland_max_m);
    nav_param("VLAND_LOCK_ALT", nc.vland_lock_alt_m, 0.0f, 10.0f, &nav::Navigator::Config::vland_lock_alt_m);
    nav_param("VLAND_WAIT", nc.vland_wait_s, 0.0f, 60.0f, &nav::Navigator::Config::vland_wait_s);
    nav_param("VLAND_TIMEOUT", nc.vland_timeout_s, 0.2f, 10.0f, &nav::Navigator::Config::vland_timeout_s);
    // Position controller gains (multicopter POS_HOLD / AUTO)
    if constexpr (cfg::VEHICLE_UAV) {
        UAVVehicle* u0 = active_uav(vm);
        const UAVVehicle::PosGains pg = u0 ? u0->pos_gains() : UAVVehicle::PosGains{};
        store.add("WPNAV_POS_P", T::FLOAT, pg.pos_p, 0.1f, 5.0f, [m](float v) {
            if (auto* u = active_uav(*m)) u->pos_gains().pos_p = v;
            return true;
        });
        store.add("WPNAV_VEL_P", T::FLOAT, pg.vel_p, 0.1f, 10.0f, [m](float v) {
            if (auto* u = active_uav(*m)) u->pos_gains().vel_p = v;
            return true;
        });
        store.add("WPNAV_VEL_I", T::FLOAT, pg.vel_i, 0.0f, 5.0f, [m](float v) {
            if (auto* u = active_uav(*m)) u->pos_gains().vel_i = v;
            return true;
        });

        // ---- multicopter tuning (stored; applied whenever a UAV is active) ----
        UAVVehicle* uav = active_uav(vm);
        store.add("MC_HOVER_THR", T::FLOAT, uav ? uav->get_hover_throttle() : 0.5f, 0.15f, 0.85f, [m](float v) {
            if (auto* u = active_uav(*m)) u->set_hover_throttle(v);
            return true;
        });
        for (const PidParam& p : PID_PARAMS) {
            const float def = uav ? read_gain(uav->pid(p.loop), p.gain) : p.fallback;
            const UAVPid loop = p.loop;
            const Gain gain = p.gain;
            store.add(p.name, T::FLOAT, def, 0.0f, p.max, [m, loop, gain](float v) {
                if (auto* u = active_uav(*m)) {
                    math::PID& pid = u->pid(loop);
                    const auto c = pid.config();
                    pid.set_gains(gain == Gain::P ? v : c.kp, gain == Gain::I ? v : c.ki,
                                  gain == Gain::D ? v : c.kd, c.kff);
                }
                return true;
            });
        }

        // ---- multicopter gyro filtering (control/gyro_filter.hpp) ----
        // Static notch, RPM-tracking harmonic notch and low-pass in front of the rate
        // PIDs. Whatever is configured, the chain's phase lag at GYRO_XOVER_HZ is held
        // under GYRO_LAG_MAX: filters that would cost too much phase margin are
        // narrowed, moved up or switched off (and the GCS is told).
        using GF = control::GyroFilterBank::Config;
        const GF gf = uav ? uav->gyro_filters().config() : GF{};
        auto gyro_param = [&store, m](const char* name, ParamStore::Type type, float def, float lo, float hi,
                                      void (*set)(GF&, float)) {
            store.add(name, type, def, lo, hi, [m, set](float v) {
                if (auto* u = active_uav(*m)) {
                    GF c = u->gyro_filters().config();
                    set(c, v);
                    u->gyro_filters().configure(c);
                }
                return true;
            });
        };
        gyro_param("GYRO_LPF_HZ", T::FLOAT, gf.lpf_hz, 0.0f, 500.0f, [](GF& c, float v) { c.lpf_hz = v; });
        gyro_param("GYRO_NOTCH_HZ", T::FLOAT, gf.notch_hz, 0.0f, 500.0f, [](GF& c, float v) { c.notch_hz = v; });
        gyro_param("GYRO_NOTCH_BW", T::FLOAT, gf.notch_bw_hz, 0.0f, 250.0f, [](GF& c, float v) { c.notch_bw_hz = v; });
        // Harmonic notch: 1 = follow the motors (ESC telemetry, else throttle x GYRO_HNTCH_REF).
        gyro_param("GYRO_HNTCH_EN", T::INT32, gf.hnotch_enable ? 1.0f : 0.0f, 0.0f, 1.0f,
                   [](GF& c, float v) { c.hnotch_enable = v >= 0.5f; });
        gyro_param("GYRO_HNTCH_REF", T::FLOAT, gf.hnotch_ref_hz, 0.0f, 500.0f, [](GF& c, float v) { c.hnotch_ref_hz = v; });
        gyro_param("GYRO_HNTCH_HMNC", T::INT32, gf.hnotch_harmonics, 1.0f, 7.0f,
                   [](GF& c, float v) { c.hnotch_harmonics = static_cast<uint8_t>(v); });
        gyro_param("GYRO_HNTCH_BW", T::FLOAT, gf.hnotch_bw_ratio, 0.05f, 1.0f, [](GF& c, float v) { c.hnotch_bw_ratio = v; });
        gyro_param("GYRO_HNTCH_MIN", T::FLOAT, gf.hnotch_min_hz, 5.0f, 200.0f, [](GF& c, float v) { c.hnotch_min_hz = v; });
        // Phase-lag budget: rate-loop crossover frequency and the most lag the filters may add there.
        gyro_param("GYRO_XOVER_HZ", T::FLOAT, gf.crossover_hz, 1.0f, 100.0f, [](GF& c, float v) { c.crossover_hz = v; });
        gyro_param("GYRO_LAG_MAX", T::FLOAT, gf.max_lag_deg, 0.0f, 90.0f, [](GF& c, float v) { c.max_lag_deg = v; });

        // ---- in-flight adaptive gain tuning (multicopter; vehicles/uav/uav_vehicle.hpp) ----
        // ATUNE_ENABLE 1: the rate and climb loops adapt their gains around the saved MC_*
        // gains in flight (bounded, fallback to the saved gains). ATUNE_SAVE 1 (disarmed,
        // after a flight): write the gains the last flight ended with into the MC_* gains.
        const UAVVehicle::TuneConfig tc = uav ? uav->tune_config() : UAVVehicle::TuneConfig{};
        store.add("ATUNE_ENABLE", T::INT32, 0.0f, 0, 1, [m](float v) {
            if (auto* u = active_uav(*m)) u->set_adaptive_tuning(v >= 0.5f);
            return true;
        });
        auto tune_param = [&store, m](const char* name, float def, float lo, float hi, float UAVVehicle::TuneConfig::*field) {
            store.add(name, T::FLOAT, def, lo, hi, [m, field](float v) {
                if (auto* u = active_uav(*m)) {
                    if (u->is_armed()) return false;   // re-anchoring mid-flight would jump the gains
                    auto c = u->tune_config();
                    c.*field = v;
                    u->set_tune_config(c);
                }
                return true;
            });
        };
        tune_param("ATUNE_RP_BW", tc.rp_bw, 5.0f, 100.0f, &UAVVehicle::TuneConfig::rp_bw);
        tune_param("ATUNE_Y_BW", tc.yaw_bw, 1.0f, 40.0f, &UAVVehicle::TuneConfig::yaw_bw);
        tune_param("ATUNE_Z_BW", tc.z_bw, 1.0f, 30.0f, &UAVVehicle::TuneConfig::z_bw);
        tune_param("ATUNE_MIN", tc.min_scale, 0.1f, 1.0f, &UAVVehicle::TuneConfig::min_scale);
        tune_param("ATUNE_MAX", tc.max_scale, 1.0f, 10.0f, &UAVVehicle::TuneConfig::max_scale);
        const int save_idx = store.add("ATUNE_SAVE", T::INT32, 0.0f, 0, 1, [m](float v) {
            // A request, acted on by sync_learned_params() once disarmed.
            return v < 0.5f || !m->is_armed();
        });
        if (save_idx >= 0) store.set_persistent(static_cast<size_t>(save_idx), false);
    }   // cfg::VEHICLE_UAV

    // ---- attitude estimation (shared by every vehicle; drag model is multicopter-only) ----
    fusion::SensorFusion* f = vm.get_fusion();
    using SF = fusion::SensorFusion;
    // Rotor (momentum) drag: body X/Y acceleration per m/s of airspeed. Learned in flight
    // and written back here by sync_learned_params().
    store.add("EKF_DRAG_MCOEF", T::FLOAT, f ? f->drag_mcoef() : SF::DRAG_MCOEF_DEFAULT, SF::DRAG_MCOEF_MIN,
              SF::DRAG_MCOEF_MAX, [m](float v) {
                  auto* fu = m->get_fusion();
                  if (fu) fu->set_drag_model(v, fu->drag_bcoef());
                  return true;
              });
    // Body ballistic coefficient, kg/m^2 (mass / (Cd * area)); 0 = no quadratic drag term.
    store.add("EKF_DRAG_BCOEF", T::FLOAT, f ? f->drag_bcoef() : SF::DRAG_BCOEF_DEFAULT, 0.0f, 1000.0f, [m](float v) {
        auto* fu = m->get_fusion();
        if (fu) fu->set_drag_model(fu->drag_mcoef(), v);
        return true;
    });
    store.add("EKF_DRAG_AID", T::INT32, 1.0f, 0.0f, 1.0f, [m](float v) {
        if (auto* fu = m->get_fusion()) fu->set_drag_aiding_enabled(v > 0.5f);
        return true;
    });
    store.add("EKF_DRAG_CAL", T::INT32, 1.0f, 0.0f, 1.0f, [m](float v) {
        if (auto* fu = m->get_fusion()) fu->set_drag_calibration(v > 0.5f);
        return true;
    });
    store.add("EKF_GBIAS_LEARN", T::INT32, 1.0f, 0.0f, 1.0f, [m](float v) {
        if (auto* fu = m->get_fusion()) fu->set_gyro_bias_learning(v > 0.5f);
        return true;
    });

    // ---- compasses (fusion/compass_monitor.hpp) ----
    // In-flight offset learning on/off.
    store.add("COMPASS_LEARN", T::INT32, 1.0f, 0.0f, 1.0f, [m](float v) {
        if (auto* fu = m->get_fusion()) fu->compass_monitor().set_learning_enabled(v > 0.5f);
        return true;
    });
    // Hard-iron offsets (gauss, body frame) of compass 1 and 2, in the order they were
    // found. Corrections learned in flight are written back here after landing
    // (sync_learned_params), so they are saved with the other settings.
    static const char* const OFS[2][3] = {{"COMPASS_OFS_X", "COMPASS_OFS_Y", "COMPASS_OFS_Z"},
                                          {"COMPASS2_OFS_X", "COMPASS2_OFS_Y", "COMPASS2_OFS_Z"}};
    for (int c = 0; c < 2; ++c) {
        for (int a = 0; a < 3; ++a) {
            store.add(OFS[c][a], T::FLOAT, 0.0f, -2.0f, 2.0f, [m, c, a](float v) {
                if (auto* fu = m->get_fusion()) fu->compass_monitor().set_saved_offset_axis(c, a, v);
                return true;
            });
        }
    }
}

namespace {
/** ATUNE_SAVE: saved gains x the scales the last flight ended with -> MC_* parameters. */
void save_tuned_gains(ParamStore& store, vehicles::VehicleManager& vm) {
    const int req = store.find("ATUNE_SAVE");
    if (req < 0 || store.value(static_cast<size_t>(req)) < 0.5f) return;
    store.set(static_cast<size_t>(req), 0.0f);   // one-shot
    if constexpr (cfg::VEHICLE_UAV) {   // (the parameter only exists with multicopter code)
        UAVVehicle* u = active_uav(vm);
        if (!u || !u->learned_gains_available()) {
            if (u) u->notify("Tune: nothing learned to save");
            return;
        }
        for (const PidParam& p : PID_PARAMS) {
            const float s = u->tune_scale(p.loop);
            if (std::fabs(s - 1.0f) < 1e-3f) continue;
            const int i = store.find(p.name);
            if (i < 0) continue;
            const float v = std::clamp(store.value(static_cast<size_t>(i)) * s, 0.0f, p.max);
            store.set(static_cast<size_t>(i), v);
        }
        u->clear_learned_tuning();
        u->notify("Tune: learned gains saved");
    }
}
} // namespace

void sync_learned_params(ParamStore& store, vehicles::VehicleManager& vm) {
    if (vm.is_armed()) return;   // settings are only committed while disarmed anyway
    save_tuned_gains(store, vm);
    const auto* f = vm.get_fusion();
    if (!f) return;
    const int i = store.find("EKF_DRAG_MCOEF");
    if (i >= 0) {
        const float stored = store.value(static_cast<size_t>(i));
        const float learned = f->drag_mcoef();
        if (std::fabs(learned - stored) > 0.02f * stored) store.set(static_cast<size_t>(i), learned);
    }
    // Compass offsets corrected in flight.
    static const char* const OFS[2][3] = {{"COMPASS_OFS_X", "COMPASS_OFS_Y", "COMPASS_OFS_Z"},
                                          {"COMPASS2_OFS_X", "COMPASS2_OFS_Y", "COMPASS2_OFS_Z"}};
    for (int c = 0; c < 2; ++c) {
        math::Vector3f o;
        if (!f->compass_monitor().current_offset(c, o)) continue;
        const float v[3] = {o.x, o.y, o.z};
        for (int a = 0; a < 3; ++a) {
            const int k = store.find(OFS[c][a]);
            if (k >= 0 && std::fabs(store.value(static_cast<size_t>(k)) - v[a]) > 0.001f) store.set(static_cast<size_t>(k), v[a]);
        }
    }
}

} // namespace comms
} // namespace autopilot
