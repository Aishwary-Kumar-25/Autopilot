#include "scheduler.hpp"
#include <limits>

namespace autopilot {
namespace system {

Scheduler::Scheduler(hal::Time* time) : _time(time) {}

int Scheduler::add_task(const char* name, std::function<void()> func, uint32_t rate_hz, Priority priority,
                        uint32_t budget_us, uint32_t max_wait_us) {
    if (rate_hz == 0 || rate_hz > 1000000) return -1;
    ScheduledTask task;
    task.name = name;
    task.func = std::move(func);
    task.interval_micros = 1000000 / rate_hz;
    task.priority = priority;
    task.budget_micros = budget_us;
    task.est_run_micros = budget_us;
    task.max_wait_micros = max_wait_us;
    _tasks.push_back(std::move(task));
    return static_cast<int>(_tasks.size()) - 1;
}

int64_t Scheduler::critical_slack_us(uint64_t now_us) const {
    int64_t slack = std::numeric_limits<int64_t>::max();
    for (const auto& t : _tasks) {
        if (t.priority != Priority::CRITICAL || !t.started) continue;
        const int64_t s = static_cast<int64_t>(t.next_run_micros) - static_cast<int64_t>(now_us);
        if (s < slack) slack = s;
    }
    return slack;
}

void Scheduler::run_task(ScheduledTask& task, uint64_t now_us) {
    const uint64_t late = now_us - task.next_run_micros;
    if (late > task.max_late_micros) task.max_late_micros = static_cast<uint32_t>(late > 0xFFFFFFFFull ? 0xFFFFFFFFull : late);
    // Phase-locked: the next deadline advances by exactly one period, so the
    // average rate is the requested rate. (Re-arming from "now" made every task
    // run slow by the polling jitter, e.g. a 400 Hz loop ran at ~370 Hz.)
    task.next_run_micros += task.interval_micros;
    if (now_us >= task.next_run_micros) {
        // More than a whole period late: don't burst-run to catch up, re-sync.
        ++task.overruns;
        task.next_run_micros = now_us + task.interval_micros;
    }
    if (!task.func) return;
    task.func();
    ++task.runs;
    const uint64_t took64 = _time->micros() - now_us;
    const uint32_t took = static_cast<uint32_t>(took64 > 0xFFFFFFFFull ? 0xFFFFFFFFull : took64);
    if (took > task.max_run_time_micros) task.max_run_time_micros = took;
    if (task.budget_micros > 0) {
        if (took > task.budget_micros) ++task.budget_exceeded;
    } else {
        // Unknown cost: decaying peak (a one-off spike is forgotten after ~100 runs).
        const uint32_t decayed = task.est_run_micros - task.est_run_micros / 32;
        task.est_run_micros = took > decayed ? took : decayed;
    }
}

void Scheduler::run() {
    if (!_time) return;

    // First call: every task is due now.
    for (auto& task : _tasks) {
        if (!task.started) {
            task.started = true;
            task.next_run_micros = _time->micros();
        }
    }

    // 1. CRITICAL: always, in order.
    for (auto& task : _tasks) {
        if (task.priority != Priority::CRITICAL) continue;
        const uint64_t now_us = _time->micros();
        if (now_us < task.next_run_micros) continue;
        run_task(task, now_us);
    }

    // 2. Lower tiers, highest first, only into the slack before the next CRITICAL deadline.
    for (int tier = static_cast<int>(Priority::HIGH); tier < NUM_PRIORITIES; ++tier) {
        for (auto& task : _tasks) {
            if (static_cast<int>(task.priority) != tier) continue;
            const uint64_t now_us = _time->micros();
            if (now_us < task.next_run_micros) continue;
            const int64_t slack = critical_slack_us(now_us);
            const bool fits = static_cast<int64_t>(task.est_run_micros) <= slack;
            const bool force = task.max_wait_micros > 0 && now_us - task.next_run_micros >= task.max_wait_micros;
            if (!fits && !force) {
                ++task.shed;
                continue;
            }
            if (!fits) ++task.forced;
            run_task(task, now_us);
        }
    }
}

} // namespace system
} // namespace autopilot
