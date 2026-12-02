#pragma once
/**
 * The ground-station-visible parameter set for the flight stack: vehicle
 * profile, frame size, failsafe thresholds and the multicopter PID gains.
 *
 * Stored values are pushed into whatever vehicle is active; GcsLink calls
 * ParamStore::apply_all() when the active vehicle object changes, so tuning
 * survives a profile switch. Profile / frame changes are refused while armed.
 */
#include "comms/params.hpp"
#include "vehicles/vehicle_manager.hpp"
#include <string>

namespace autopilot {
namespace comms {

void register_vehicle_params(ParamStore& store, vehicles::VehicleManager& vm);

/**
 * Copy values the flight code learned in flight into their parameters, so they are
 * saved and used from the next boot: the rotor-drag coefficient that the fusion
 * calibrates in the air (EKF_DRAG_MCOEF, when it moved by more than 2 %), compass
 * offsets corrected in flight (COMPASS_OFS_*, COMPASS2_OFS_*) and, on request
 * (ATUNE_SAVE = 1), the gains the in-flight tuner ended the last flight with. Only
 * while disarmed. Call it from the main loop now and then (e.g. 1 Hz).
 */
void sync_learned_params(ParamStore& store, vehicles::VehicleManager& vm);

/**
 * Flight modes = MAVLink custom_mode, numbered the same on every vehicle where they exist:
 *   UAV  0 MANUAL, 1 STABILIZE, 2 ALT_HOLD, 3 POS_HOLD, 4 AUTO, 5 RTL, 6 LAND
 *   UGV  0 MANUAL, 1 HEADING_HOLD, 2 SPEED_HOLD, 3 HOLD, 4 AUTO, 5 RTL   (boat: same as UGV)
 *   ROV  0 MANUAL, 1 STABILIZE, 2 DEPTH_HOLD
 */
constexpr uint32_t NUM_VEHICLE_MODES = 7;   // largest mode table (FLTMODE range)
constexpr uint32_t MODE_POS_HOLD = 3, MODE_AUTO = 4, MODE_RTL = 5, MODE_LAND = 6;
uint32_t vehicle_mode_count(vehicles::VehicleType type);
/** Returns false (and a reason in *why when given) if the mode is unknown or can't be entered now. */
bool set_vehicle_mode(vehicles::VehicleManager& vm, uint32_t mode, const char** why = nullptr);
uint32_t get_vehicle_mode(vehicles::VehicleManager& vm);
const char* vehicle_mode_name(vehicles::VehicleType type, uint32_t mode);
/** Mode number from a name ("auto", "RTL", "loiter" = POS_HOLD, ...); -1 if unknown. */
int vehicle_mode_from_name(vehicles::VehicleType type, const std::string& name);

} // namespace comms
} // namespace autopilot
