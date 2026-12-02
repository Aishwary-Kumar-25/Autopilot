#pragma once

#include <cstdint>

namespace autopilot {
namespace system {

/**
 * Priority tiers shared by pub/sub topics and scheduler tasks.
 *
 *   CRITICAL  the flight loop: IMU -> estimator -> rate/attitude control -> mixer
 *             -> outputs. Never shed, never waits for anything below it.
 *   HIGH      things that must keep flowing but can slip by a period: GCS link
 *             (commands, heartbeats), RC input, failsafe checks, navigation.
 *   NORMAL    telemetry streams, sensor housekeeping, logging.
 *   LOW       best effort: parameter/settings saving, log download, diagnostics.
 *
 * Rule: lower tiers only get time that is left over before the next CRITICAL
 * deadline, so a burst of low-priority work can never starve flight-critical data.
 */
enum class Priority : uint8_t { CRITICAL = 0, HIGH = 1, NORMAL = 2, LOW = 3 };

constexpr int NUM_PRIORITIES = 4;

inline const char* priority_name(Priority p) {
    switch (p) {
        case Priority::CRITICAL: return "CRITICAL";
        case Priority::HIGH:     return "HIGH";
        case Priority::NORMAL:   return "NORMAL";
        case Priority::LOW:      return "LOW";
    }
    return "?";
}

} // namespace system
} // namespace autopilot
