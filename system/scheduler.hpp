#pragma once

#include "hal/hal.hpp"
#include "system/priority.hpp"
#include <functional>
#include <vector>
#include <cstdint>

namespace autopilot {
namespace system {

struct ScheduledTask {
    const char* name;
    std::function<void()> func;
    uint32_t interval_micros;
    Priority priority{Priority::NORMAL};
    uint32_t budget_micros{0};         // declared worst-case run time (0 = unknown, learned)
    uint32_t max_wait_micros{0};       // lower tiers: run anyway after waiting this long (0 = never force)
    uint64_t next_run_micros{0};
    uint32_t max_run_time_micros{0};   // worst observed execution time
    uint32_t est_run_micros{0};        // cost used for admission: budget, or decaying peak of run times
    uint32_t overruns{0};              // times the task was more than one period late
    uint32_t runs{0};
    uint32_t shed{0};                  // passes where it was due but deferred for a higher tier
    uint32_t forced{0};                // runs forced by max_wait_micros although they did not fit
    uint32_t budget_exceeded{0};       // runs that took longer than budget_micros
    uint32_t max_late_micros{0};       // worst start delay after its deadline
    bool started{false};
};

/**
 * @brief Multi-rate cooperative scheduler with priority tiers.
 * Modeled after ArduPilot AP_Scheduler (fast loop + time-budgeted rest).
 *
 * Every pass:
 *  1. Every due CRITICAL task runs, in the order added. They are never shed.
 *  2. Then HIGH, NORMAL, LOW in that order. A due task of a lower tier runs only
 *     if its cost fits in the slack left before the next CRITICAL deadline;
 *     otherwise it stays due ("shed") and is tried again next pass. So
 *     low-priority work never delays the flight loop, and when the CPU is
 *     overloaded the lowest tiers give way first.
 *  3. Cost = the task's declared budget_micros, or (if 0) the peak of its
 *     recent run times. Declare a budget for anything that can run long.
 *  4. Optional bounded starvation: a lower-tier task with max_wait_micros set
 *     runs anyway once it has waited that long (counted in `forced`).
 *
 * Without any CRITICAL task the slack is unlimited and every due task runs in
 * order, exactly like the old single-tier scheduler.
 */
class Scheduler {
public:
    Scheduler(hal::Time* time);

    /** Returns the task index, or -1 if the rate is invalid. */
    int add_task(const char* name, std::function<void()> func, uint32_t rate_hz,
                 Priority priority = Priority::NORMAL, uint32_t budget_us = 0, uint32_t max_wait_us = 0);

    /**
     * @brief Run scheduled tasks that are due.
     */
    void run();

    const std::vector<ScheduledTask>& tasks() const { return _tasks; }
    /** Microseconds until the next CRITICAL task is due (huge if there is none). */
    int64_t critical_slack_us(uint64_t now_us) const;

private:
    hal::Time* _time{nullptr};
    std::vector<ScheduledTask> _tasks;

    void run_task(ScheduledTask& task, uint64_t now_us);
};

} // namespace system
} // namespace autopilot
