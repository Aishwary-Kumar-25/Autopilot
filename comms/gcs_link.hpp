#pragma once
/**
 * MAVLink v2 ground-station link (QGroundControl, Mission Planner, MAVProxy, pymavlink).
 *
 * Transport-agnostic: it reads and writes bytes through a hal::UARTDevice, so
 * the same code runs over a telemetry radio on a real UART or over UDP in SITL
 * (hal/posix/udp_link.hpp). Call update() from the main loop at 50-400 Hz; it
 * parses everything received, answers it, and sends telemetry streams when due.
 *
 * Sends   HEARTBEAT 1 Hz, SYS_STATUS 1 Hz, ATTITUDE 10 Hz, VFR_HUD 4 Hz,
 *         GLOBAL_POSITION_INT 5 Hz + GPS_RAW_INT 2 Hz (when a GPS exists),
 *         SERVO_OUTPUT_RAW 2 Hz (the PWM pins), STATUSTEXT on events
 *         (arm/disarm, failsafe, sensor health, profile switch, refused commands).
 * Handles HEARTBEAT (GCS presence), PARAM_REQUEST_LIST / _READ / PARAM_SET,
 *         COMMAND_LONG + COMMAND_INT: ARM_DISARM, DO_SET_MODE, SET_MESSAGE_INTERVAL,
 *         REQUEST_MESSAGE, REQUEST_AUTOPILOT_CAPABILITIES (others -> UNSUPPORTED),
 *         SET_MODE, MANUAL_CONTROL (joystick / QGC virtual joystick -> RC input),
 *         TIMESYNC, PING.
 * Missions (MAVLink mission protocol, as QGroundControl's Plan view speaks it):
 *         upload (MISSION_COUNT -> MISSION_REQUEST_INT ... -> MISSION_ACK), download
 *         (MISSION_REQUEST_LIST -> MISSION_COUNT, MISSION_REQUEST_INT -> MISSION_ITEM_INT),
 *         MISSION_CLEAR_ALL, MISSION_SET_CURRENT; the deprecated float MISSION_ITEM /
 *         MISSION_REQUEST too. Every item is checked on upload (nav::Mission::validate)
 *         and the plan only replaces the current one once all items arrived. Fence and
 *         rally lists: empty (uploads of them are refused). Commands MISSION_START,
 *         NAV_RETURN_TO_LAUNCH, NAV_LAND, DO_SET_MISSION_CURRENT, DO_PAUSE_CONTINUE,
 *         GET_HOME_POSITION.
 *         Sends MISSION_CURRENT 1 Hz (+ on change), MISSION_ITEM_REACHED,
 *         HOME_POSITION 0.2 Hz (+ on arming), NAV_CONTROLLER_OUTPUT 2 Hz while navigating,
 *         AVAILABLE_MODES (on request) + AVAILABLE_MODES_MONITOR so QGC shows mode names.
 *
 *         SETUP_SIGNING, COMMAND PREFLIGHT_STORAGE (read / write / reset params).
 *
 * Safety rules: disarming a multicopter that is not landed needs the force
 * flag (param2 = 21196); vehicle profile / frame changes are refused while armed.
 *
 * Signing (set_signing): once a key is installed, every frame we send is
 * signed and every frame we receive must carry a valid, fresh signature, or it
 * is dropped before it is looked at (one STATUSTEXT every 10 s says why). A key
 * is installed with SETUP_SIGNING, accepted only while disarmed and only if
 * the link is trusted (Config::trusted_link: USB / wired, never a radio) or the
 * request itself is signed with the current key (key rotation / turning it off).
 * Saved settings (set_settings): parameter changes are saved to storage while
 * disarmed, and the signing key + clock are saved with them.
 */
#include "comms/mavlink/mavlink_messages.hpp"
#include "comms/mavlink/mavlink_signing.hpp"
#include "comms/params.hpp"
#include "comms/settings.hpp"
#include "hal/hal.hpp"
#include "vehicles/vehicle_manager.hpp"
#include <cstdint>

namespace autopilot {
namespace comms {

class GcsLink {
public:
    struct Config {
        uint8_t sysid{1};
        uint8_t compid{mavlink::MAV_COMP_ID_AUTOPILOT1};
        uint32_t gcs_timeout_ms{3000};
        bool accept_manual_control{true}; // false when a real RC receiver is the pilot input
        size_t params_per_update{10};     // PARAM_VALUE burst size while streaming the list
        /**
         * The link is physically private (USB cable, SITL on this PC): unsigned
         * SETUP_SIGNING is accepted here, so a key can be installed or replaced.
         * Leave false for telemetry radios: there only a request signed with the
         * current key can change it, so nobody in radio range can take over.
         */
        bool trusted_link{false};
    };

    struct Stats {
        uint32_t rx_messages{0};
        uint32_t rx_crc_errors{0};
        uint32_t rx_lost{0};
        uint32_t tx_messages{0};
        uint32_t manual_control_msgs{0};
        uint32_t rx_rejected_unsigned{0};   // signing on, frame had no signature
        uint32_t rx_rejected_signature{0};  // wrong key, tampered, replayed or stale
    };

    GcsLink(hal::UARTDevice* port, vehicles::VehicleManager* vm, ParamStore* params, const Config& cfg);
    GcsLink(hal::UARTDevice* port, vehicles::VehicleManager* vm, ParamStore* params)
        : GcsLink(port, vm, params, Config{}) {}
    ~GcsLink();
    GcsLink(const GcsLink&) = delete;
    GcsLink& operator=(const GcsLink&) = delete;

    /** Receive + handle + stream. Uses the HAL clock. */
    void update();

    /** Queue a STATUSTEXT (truncated to 50 chars). Safe to call from anywhere. */
    void send_statustext(mavlink::MavSeverity severity, const char* text);

    /** Battery monitor values for SYS_STATUS (voltage < 0 = no monitor). */
    void set_battery(float voltage_v, float current_a = -1.0f, int remaining_pct = -1);

    /** Change a telemetry stream rate. interval_ms 0 disables. Returns false if not a stream. */
    bool set_stream_interval(uint32_t msgid, uint32_t interval_ms);

    /** Turn on MAVLink signing support (key state lives in `signing`; may already hold a loaded key). */
    void set_signing(mavlink::Signing* signing) { _signing = signing; }
    /** Saved parameters; also where the signing key is saved. */
    void set_settings(Settings* settings) { _settings = settings; }
    bool signing_enabled() const { return _signing && _signing->enabled(); }

    bool gcs_connected() const { return _gcs_seen && (now() - _last_gcs_heartbeat_ms) < _cfg.gcs_timeout_ms; }
    const Stats& stats() const { return _stats; }
    const Config& config() const { return _cfg; }

private:
    hal::UARTDevice* _port;
    vehicles::VehicleManager* _vm;
    ParamStore* _params;
    mavlink::Signing* _signing{nullptr};
    Settings* _settings{nullptr};
    uint32_t _last_reject_text_ms{0};
    bool _reject_text_sent{false};
    Config _cfg;
    Stats _stats;
    mavlink::Parser _parser;
    uint8_t _tx_seq{0};

    // GCS identity (learned from its HEARTBEAT / first message)
    bool _gcs_seen{false};
    uint32_t _last_gcs_heartbeat_ms{0};
    uint8_t _gcs_sysid{255}, _gcs_compid{190};

    // Telemetry streams
    struct Stream { uint32_t msgid; uint32_t default_ms; uint32_t interval_ms; uint32_t last_ms; };
    static constexpr size_t NUM_STREAMS = 11;
    Stream _streams[NUM_STREAMS];

    // Parameter list streaming
    bool _param_streaming{false};
    size_t _param_next{0};

    // Status text ring
    static constexpr size_t TEXT_QUEUE = 8;
    struct Text { uint8_t severity; char text[51]; };
    Text _texts[TEXT_QUEUE]{};
    size_t _text_head{0}, _text_count{0};

    // Event detection
    const vehicles::VehicleBase* _last_vehicle{nullptr};
    bool _last_armed{false};
    control::FailsafeAction _last_fs{control::FailsafeAction::NONE};
    bool _last_gps_rejected{false};
    bool _last_gps_spoof{false};
    uint8_t _last_att_source{0};
    uint8_t _last_alt_source{0};
    uint8_t _last_mag_incons{0};
    uint32_t _last_mag_relearns{0};
    bool _sensor_callback_installed{false};

    // Battery
    float _batt_v{-1.0f}, _batt_a{-1.0f};
    int _batt_pct{-1};

    // Mission protocol: an upload in progress is collected here and only replaces
    // the vehicle's mission once every item has arrived and passed validation.
    struct MissionUpload {
        bool active{false};
        uint16_t count{0}, next{0};
        uint8_t sysid{0}, compid{0};
        bool legacy{false};          // GCS sent float MISSION_ITEMs: request with MISSION_REQUEST
        uint32_t last_ms{0};
        uint8_t retries{0};
    };
    MissionUpload _mup;
    nav::MissionItem _upload_items[nav::Mission::MAX_ITEMS];
    uint16_t _last_mission_seq{0xFFFF};
    uint8_t _last_mission_state{0xFF};
    uint32_t _last_mode{0xFFFFFFFF};
    uint8_t _modes_seq{1};           // AVAILABLE_MODES_MONITOR: bumped when the mode list changes
    static constexpr uint32_t MISSION_TIMEOUT_MS = 1500;
    static constexpr uint8_t MISSION_RETRIES = 5;

    uint32_t now() const;
    void receive();
    void handle(const mavlink::Message& msg, bool signature_ok);
    bool accept_frame(const mavlink::Message& msg, bool& signature_ok);
    void handle_setup_signing(const mavlink::Message& msg, bool signature_ok);
    uint8_t handle_preflight_storage(int action);
    void save_signing();
    void handle_command(uint16_t command, const float p[7], uint8_t src_sys, uint8_t src_comp);
    void handle_manual_control(const mavlink::ManualControl& mc);
    bool set_custom_mode(uint32_t custom_mode);
    // missions (comms/gcs_mission.cpp)
    bool handle_mission(const mavlink::Message& msg);   // true if it was a mission message
    void mission_upload_item(const nav::MissionItem& it, uint16_t seq, uint8_t mission_type, uint8_t src_sys,
                             uint8_t src_comp, bool legacy);
    void mission_request_next();
    void mission_update(uint32_t now_ms);
    void send_mission_ack(uint8_t sys, uint8_t comp, uint8_t result, uint8_t mission_type);
    void send_mission_item(uint16_t seq, uint8_t sys, uint8_t comp, bool legacy);
    void send_mission_current();
    void send_home_position();
    void send_nav_controller();
    void send_available_mode(uint8_t index);   // 1-based
    void send_current_mode();
    void send_modes_monitor();
    uint8_t handle_mission_command(uint16_t command, const float p[7]);   // MAV_RESULT, or 255 = not ours
    bool mission_mode_active() const;
    bool set_base_mode(uint8_t base_mode, uint32_t custom_mode);
    void detect_events();
    void stream_telemetry(uint32_t now_ms);
    void stream_params();
    void flush_texts();
    bool send_message_by_id(uint32_t msgid);   // one-shot (REQUEST_MESSAGE)
    bool for_us(uint8_t target_sys, uint8_t target_comp) const;

    template <typename Msg> void send(const Msg& m) {
        uint8_t frame[mavlink::MAX_FRAME];
        const bool sign = _signing && _signing->enabled();
        size_t n = mavlink::pack(frame, _tx_seq++, _cfg.sysid, _cfg.compid, m,
                                 sign ? mavlink::INCOMPAT_FLAG_SIGNED : 0);
        if (sign) n = _signing->sign(frame, n);
        if (_port) _port->write(frame, n);
        ++_stats.tx_messages;
    }

    // Message builders
    void send_heartbeat();
    void send_sys_status();
    void send_attitude();
    void send_vfr_hud();
    void send_global_position();
    void send_gps_raw();
    void send_servo_output();
    void send_autopilot_version();
    void send_param(size_t index);
    void send_ack(uint16_t command, uint8_t result, uint8_t target_sys, uint8_t target_comp);

    uint8_t mav_type() const;
    const drivers::GPSSensor* telemetry_gps() const;
    uint32_t custom_mode() const;
};

} // namespace comms
} // namespace autopilot
