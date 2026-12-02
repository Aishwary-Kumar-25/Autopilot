#include "comms/companion_link.hpp"
#include "comms/vehicle_params.hpp"

namespace autopilot {
namespace comms {

using namespace mavlink;

bool handle_landing_target(vehicles::VehicleManager& vm, const LandingTarget& lt) {
    nav::LandingTargetMeas m;
    m.position_valid = lt.position_valid != 0;
    m.frame = lt.frame;
    m.x = lt.x;
    m.y = lt.y;
    m.z = lt.z;
    m.angle_x = lt.angle_x;
    m.angle_y = lt.angle_y;
    m.distance = lt.distance;
    return vm.get_navigator().set_landing_target(m, vm.get_latest_state());
}

CompanionLink::CompanionLink(hal::UARTDevice* port, vehicles::VehicleManager* vm, const Config& cfg)
    : _port(port), _vm(vm), _cfg(cfg) {}

void CompanionLink::update(uint32_t now_ms) {
    if (!_port || !_vm) return;
    uint8_t buf[256];
    size_t n;
    for (int chunk = 0; chunk < 16 && (n = _port->read(buf, sizeof(buf))) > 0; ++chunk) {
        for (size_t i = 0; i < n; ++i) {
            if (!_parser.parse(buf[i])) continue;
            const Message& msg = _parser.msg();
            if (msg.sysid == _cfg.sysid && msg.compid == _cfg.compid) continue;   // our own echo
            ++_stats.rx_messages;
            _seen = true;
            _last_rx_ms = now_ms;
            if (msg.msgid == LandingTarget::ID) {
                if (handle_landing_target(*_vm, LandingTarget::decode(msg.payload))) ++_stats.landing_targets;
                else ++_stats.landing_targets_bad;
            }
        }
    }

    if (!_started || now_ms - _last_hb_ms >= 1000) {
        _started = true;
        _last_hb_ms = now_ms;
        Heartbeat hb;
        hb.type = _vm->get_active_type() == vehicles::VehicleType::UAV_MULTICOPTER ? MAV_TYPE_QUADROTOR
                                                                                    : MAV_TYPE_GENERIC;
        hb.autopilot = MAV_AUTOPILOT_GENERIC;
        hb.base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (_vm->is_armed() ? MAV_MODE_FLAG_SAFETY_ARMED : 0);
        hb.custom_mode = get_vehicle_mode(*_vm);
        hb.system_status = _vm->is_armed() ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY;
        send(hb);
    }
    const uint32_t period = _cfg.pose_rate_hz > 0.0f ? static_cast<uint32_t>(1000.0f / _cfg.pose_rate_hz) : 0;
    if (period && now_ms - _last_pose_ms >= period) {
        _last_pose_ms = now_ms;
        const auto& st = _vm->get_latest_state();
        Attitude a;
        a.time_boot_ms = now_ms;
        a.roll = st.euler_rad.x;
        a.pitch = st.euler_rad.y;
        a.yaw = st.euler_rad.z;
        a.rollspeed = st.angular_velocity.x;
        a.pitchspeed = st.angular_velocity.y;
        a.yawspeed = st.angular_velocity.z;
        send(a);
        if (st.position_valid) {
            LocalPositionNed p;
            p.time_boot_ms = now_ms;
            p.x = st.position_ned.x;
            p.y = st.position_ned.y;
            p.z = -st.altitude_m;
            p.vx = st.velocity_ned.x;
            p.vy = st.velocity_ned.y;
            p.vz = -st.vertical_velocity_m_s;
            send(p);
        }
    }
}

} // namespace comms
} // namespace autopilot
