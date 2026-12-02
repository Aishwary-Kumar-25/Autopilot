/**
 * Flight-controller firmware entry point for STM32 boards (bare metal, one loop).
 *
 * Built as `autopilot_fw` when STM32_TARGET=ON. Which drivers, vehicle types and
 * features end up in the image is decided at configure time by the board file
 * (boards/<name>.cmake, picked with -DAP_BOARD=<name>) and the ENABLE_* options;
 * see docs/BUILD_CONFIG.md. Everything that is switched off is not compiled at all.
 *
 * Board bring-up (clocks, GPIO, CubeMX handles) happens in the board's startup
 * code before main(); with USE_HAL_DRIVER undefined the STM32 HAL is a stub, which
 * is enough to link the image and measure its size.
 */
#include "hal/stm32/stm32_hal.hpp"
#include "comms/gcs_link.hpp"
#include "comms/params.hpp"
#include "comms/settings.hpp"
#include "comms/vehicle_params.hpp"
#include "system/build_config.hpp"
#include "vehicles/vehicle_manager.hpp"

using namespace autopilot;

namespace {
constexpr uint32_t LOOP_US = 2500;   // 400 Hz control loop
}

int main() {
    static hal::STM32HAL hal;
    static vehicles::VehicleManager vm(&hal, vehicles::default_vehicle_type());
    if (!vm.init()) {
        for (;;) {}   // no HAL: nothing safe to do; the PWM pins stay disabled
    }

    static comms::ParamStore params;
    comms::register_vehicle_params(params, vm);
    static comms::Settings settings(&params, hal.get_storage());
    settings.load();

    comms::GcsLink::Config cfg;
    cfg.accept_manual_control = true;
    static comms::GcsLink link(hal.get_uart(0), &vm, &params, cfg);
    link.set_settings(&settings);
    static comms::mavlink::Signing signing;   // key + clock come from the saved settings
    signing.load(hal.get_storage());
    link.set_signing(&signing);

    hal::Time* clock = hal.get_time();
    uint64_t next_us = clock->micros();
    uint32_t ticks = 0;
    for (;;) {
        vm.step(LOOP_US * 1e-6f);
        link.update();
        if (++ticks % 250 == 0) comms::sync_learned_params(params, vm);

        next_us += LOOP_US;
        while (clock->micros() < next_us) {}
    }
}
