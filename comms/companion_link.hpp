#pragma once
/**
 * MAVLink link to a companion computer (Raspberry Pi / Jetson on a second
 * telemetry port, TELEM2), for vision safe landing.
 *
 * Deliberately small, separate from GcsLink: the companion is not a ground
 * station (it doesn't take parameters, missions, arming or the STATUSTEXT
 * queue), it only needs the vehicle's pose and gives back where to land.
 *
 * Sends    HEARTBEAT 1 Hz, ATTITUDE and LOCAL_POSITION_NED at `pose_rate_hz`
 *          (the pose the companion projects its camera / depth image with).
 * Handles  LANDING_TARGET -> nav::Navigator::set_landing_target (see
 *          nav/landing_target.hpp for the accepted frames), HEARTBEAT (presence).
 *
 * The same LANDING_TARGET is also accepted on the GCS link (GcsLink), for a
 * companion that shares the telemetry radio through a MAVLink router.
 */
#include "comms/mavlink/mavlink_messages.hpp"
#include "hal/hal.hpp"
#include "vehicles/vehicle_manager.hpp"
#include <cstdint>

namespace autopilot {
namespace comms {

/** Pass one LANDING_TARGET to the navigator. Returns false if it couldn't be used. */
bool handle_landing_target(vehicles::VehicleManager& vm, const mavlink::LandingTarget& lt);

class CompanionLink {
public:
    struct Config {
        uint8_t sysid{1};
        uint8_t compid{mavlink::MAV_COMP_ID_AUTOPILOT1};
        float pose_rate_hz{20.0f};
        uint32_t timeout_ms{3000};   // companion counts as connected this long after its last message
    };
    struct Stats {
        uint32_t rx_messages{0};
        uint32_t landing_targets{0};       // accepted
        uint32_t landing_targets_bad{0};   // unusable frame / values
        uint32_t tx_messages{0};
    };

    CompanionLink(hal::UARTDevice* port, vehicles::VehicleManager* vm, const Config& cfg);
    CompanionLink(hal::UARTDevice* port, vehicles::VehicleManager* vm) : CompanionLink(port, vm, Config{}) {}

    /** Receive + handle + stream; call every loop. */
    void update(uint32_t now_ms);
    bool connected(uint32_t now_ms) const { return _seen && now_ms - _last_rx_ms < _cfg.timeout_ms; }
    const Stats& stats() const { return _stats; }

private:
    hal::UARTDevice* _port;
    vehicles::VehicleManager* _vm;
    Config _cfg;
    Stats _stats;
    mavlink::Parser _parser;
    uint8_t _tx_seq{0};
    bool _seen{false};
    uint32_t _last_rx_ms{0}, _last_hb_ms{0}, _last_pose_ms{0};
    bool _started{false};

    template <typename Msg> void send(const Msg& m) {
        uint8_t frame[mavlink::MAX_FRAME];
        const size_t n = mavlink::pack(frame, _tx_seq++, _cfg.sysid, _cfg.compid, m);
        if (_port) _port->write(frame, n);
        ++_stats.tx_messages;
    }
};

} // namespace comms
} // namespace autopilot
