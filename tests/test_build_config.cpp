/**
 * Build configuration (cmake/build_config.cmake, docs/BUILD_CONFIG.md).
 *
 * Runs in every configuration and checks the image matches what was asked for:
 *   - only the compiled-in vehicle types can be started or switched to, from
 *     code and from the ground station's VEHICLE_TYPE parameter; a type that is
 *     not compiled in is refused (never half-built), the rest keeps working;
 *   - vehicle-specific parameters exist only when that vehicle is in the build;
 *   - a sensor on the bus is only bound if its driver is compiled in;
 *   - DroneCAN ESC output does nothing when DroneCAN is left out.
 */
#include "comms/params.hpp"
#include "comms/vehicle_params.hpp"
#include "control/actuator_matrix_mixer.hpp"
#include "hal/posix/posix_hal.hpp"
#include "system/build_config.hpp"
#include "tests/test_common.hpp"
#include "vehicles/vehicle_manager.hpp"

#include <cstdio>
#include <string>

using namespace autopilot;
using vehicles::VehicleType;

namespace {

const VehicleType ALL_TYPES[] = {VehicleType::UAV_MULTICOPTER, VehicleType::UGV_GROUND_ROVER,
                                 VehicleType::USV_SURFACE_BOAT, VehicleType::ROV_SUBMARINE};

void test_vehicle_types() {
    std::printf("-- vehicle types (board '%s': UAV %d UGV %d USV %d ROV %d) --\n", cfg::BOARD, cfg::VEHICLE_UAV,
                cfg::VEHICLE_UGV, cfg::VEHICLE_USV, cfg::VEHICLE_ROV);
    CHECK(vehicles::vehicle_compiled(VehicleType::UAV_MULTICOPTER) == cfg::VEHICLE_UAV);
    CHECK(vehicles::vehicle_compiled(VehicleType::UGV_GROUND_ROVER) == cfg::VEHICLE_UGV);
    CHECK(vehicles::vehicle_compiled(VehicleType::USV_SURFACE_BOAT) == cfg::VEHICLE_USV);
    CHECK(vehicles::vehicle_compiled(VehicleType::ROV_SUBMARINE) == cfg::VEHICLE_ROV);
    CHECK(vehicles::vehicle_compiled(vehicles::default_vehicle_type()));

    for (VehicleType start : ALL_TYPES) {
        hal::PosixHAL hal;
        vehicles::VehicleManager vm(&hal, start);
        CHECK(vm.init());
        // Boots as the requested type if it is in the build, else as the default one.
        const VehicleType expect = vehicles::vehicle_compiled(start) ? start : vehicles::default_vehicle_type();
        CHECK(vm.get_active_type() == expect);
        CHECK(vm.get_active_vehicle() != nullptr);
        CHECK(vm.get_active_vehicle()->get_type() == expect);

        for (VehicleType to : ALL_TYPES) {
            std::string why;
            const bool ok = vm.switch_vehicle(to, why);
            CHECK(ok == vehicles::vehicle_compiled(to));
            if (ok) {
                CHECK(vm.get_active_type() == to);
                CHECK(vm.get_active_vehicle() && vm.get_active_vehicle()->get_type() == to);
            } else {
                CHECK(why.find("not compiled") != std::string::npos);
                CHECK(vm.get_active_vehicle() != nullptr);   // still flying what it had
                CHECK(vehicles::vehicle_compiled(vm.get_active_type()));
            }
        }
        CHECK(vm.configure_uav_rotors(6) == cfg::VEHICLE_UAV);
        CHECK(vm.configure_rov_thrusters(8) == cfg::VEHICLE_ROV);
    }
}

void test_params() {
    std::printf("-- parameters --\n");
    hal::PosixHAL hal;
    vehicles::VehicleManager vm(&hal);
    CHECK(vm.init());
    comms::ParamStore ps;
    comms::register_vehicle_params(ps, vm);

    // Shared parameters are always there.
    for (const char* name : {"FLTMODE", "VEHICLE_TYPE", "FS_RC_TIMEOUT", "WP_SPEED", "EKF_DRAG_MCOEF"}) {
        CHECK(ps.find(name) >= 0);
    }
    // Vehicle-specific ones only with that vehicle.
    for (const char* name : {"UAV_ROTORS", "MOT_FAIL_DETECT", "FS_RTL", "WPNAV_POS_P", "MC_HOVER_THR", "MC_ROLLRATE_P"}) {
        CHECK((ps.find(name) >= 0) == cfg::VEHICLE_UAV);
    }
    CHECK((ps.find("ROV_THRUSTERS") >= 0) == cfg::VEHICLE_ROV);

    // VEHICLE_TYPE from a ground station: 0 multicopter, 1 rover, 2 ROV, 3 boat.
    for (VehicleType t : ALL_TYPES) {
        const auto r = ps.set("VEHICLE_TYPE", static_cast<float>(t));
        CHECK((r == comms::ParamStore::SetResult::OK) == vehicles::vehicle_compiled(t));
        CHECK(vehicles::vehicle_compiled(vm.get_active_type()));
    }
    // Every compiled-in type has its modes.
    for (VehicleType t : ALL_TYPES) {
        std::string why;
        if (!vm.switch_vehicle(t, why)) continue;
        CHECK(comms::set_vehicle_mode(vm, 1));
        CHECK(comms::get_vehicle_mode(vm) == 1);
    }
}

void test_drivers() {
    std::printf("-- sensor drivers (MPU6050 %d ICM20689 %d BMP280 %d QMC5883L %d GPS %d DroneCAN %d) --\n",
                cfg::DRIVER_MPU6050, cfg::DRIVER_ICM20689, cfg::DRIVER_BMP280, cfg::DRIVER_QMC5883L,
                cfg::DRIVER_NMEA_GPS, cfg::DRONECAN);
    hal::PosixHAL hal;
    hal::PosixI2CDevice::RegisterMap mpu;
    mpu[0x75] = 0x68;   // MPU6050 WHO_AM_I
    mpu[0x3F] = 0x10;
    hal.i2c().attach_device(0x68, mpu);
    hal::PosixI2CDevice::RegisterMap bmp;
    bmp[0xD0] = 0x58;   // BMP280 chip id
    for (uint8_t a = 0x88; a <= 0x9F; ++a) bmp[a] = 0x01;   // non-blank calibration NVM
    hal.i2c().attach_device(0x76, bmp);

    vehicles::VehicleManager vm(&hal);
    CHECK(vm.init());
    bool has_mpu = false, has_bmp = false;
    for (const auto& s : vm.get_sensors()->get_all_sensors()) {
        if (s->type() == drivers::SensorType::IMU) has_mpu = true;
        if (s->type() == drivers::SensorType::BAROMETER) has_bmp = true;
    }
    CHECK(has_mpu == cfg::DRIVER_MPU6050);
    CHECK(has_bmp == cfg::DRIVER_BMP280);
    CHECK((vm.get_sensors()->get_dronecan() != nullptr) == cfg::DRONECAN);

    control::ActuatorMatrixMixer mixer;
    control::ControlDemands d{};
    uint8_t tid = 0;
    hal::CANFrame f{};
    CHECK(mixer.generate_dronecan_esc_frame(d, tid, f, false) == cfg::DRONECAN);
}

} // namespace

int main() {
    test_vehicle_types();
    test_params();
    test_drivers();
    return test::finish("test_build_config");
}
