#pragma once

#include <cstdint>
#include <cstring>
#include <atomic>
#include <array>
#include "system/priority.hpp"

namespace autopilot {
namespace system {

/**
 * Type-independent part of a topic: its name, priority tier and deadline (the
 * DDS "DEADLINE" QoS: the longest gap between two publishes that subscribers
 * can live with), plus the publish counter and the time of the last publish.
 * TopicRegistry watches these to detect a topic that stopped flowing.
 */
class TopicBase {
public:
    TopicBase() = default;
    TopicBase(const char* name, Priority priority, uint32_t deadline_us)
        : _name(name), _priority(priority), _deadline_us(deadline_us) {}
    TopicBase(const TopicBase&) = delete;
    TopicBase& operator=(const TopicBase&) = delete;

    void set_qos(const char* name, Priority priority, uint32_t deadline_us) {
        _name = name;
        _priority = priority;
        _deadline_us = deadline_us;
    }
    const char* name() const { return _name; }
    Priority priority() const { return _priority; }
    uint32_t deadline_us() const { return _deadline_us; }

    uint32_t get_publish_count() const { return _publish_count.load(std::memory_order_relaxed); }
    /** Time of the last publish that carried a timestamp (32-bit microseconds, wraps after ~71 min). */
    uint32_t last_publish_us() const { return _stamp_us.load(std::memory_order_relaxed); }
    /** Microseconds since the last timestamped publish (0 if never published). */
    uint32_t age_us(uint64_t now_us) const {
        if (get_publish_count() == 0) return 0;
        return static_cast<uint32_t>(now_us) - last_publish_us();
    }
    /** Published at least once and the last publish is older than the deadline. */
    bool stale(uint64_t now_us) const {
        return _deadline_us > 0 && get_publish_count() > 0 && age_us(now_us) > _deadline_us;
    }

protected:
    const char* _name{"topic"};
    Priority _priority{Priority::NORMAL};
    uint32_t _deadline_us{0};   // 0 = no deadline
    // 32-bit: lock-free on every Cortex-M (a 64-bit atomic needs libatomic locks
    // there, which is neither lock-free nor ISR-safe).
    std::atomic<uint32_t> _publish_count{0};
    std::atomic<uint32_t> _stamp_us{0};
};

/**
 * @brief Ultra-lightweight, zero-allocation Publish/Subscribe message topic.
 * Designed for real-time embedded systems (inspired by PX4 uORB and ROS).
 * Decouples sensor drivers, estimators, and vehicle controllers so a single
 * firmware binary can switch between UAV, UGV, and ROV without reflashing.
 */
template <typename T, size_t QUEUE_SIZE = 4>
class Topic : public TopicBase {
public:
    Topic() = default;
    /** Named topic with a priority tier and deadline (0 = none), see TopicRegistry. */
    Topic(const char* name, Priority priority, uint32_t deadline_us) : TopicBase(name, priority, deadline_us) {}

    /**
     * @brief Publish a new message instance to all subscribers.
     * Lock-free and ISR-safe.
     */
    void publish(const T& msg) {
        size_t next_idx = (_write_index.load(std::memory_order_relaxed) + 1) % QUEUE_SIZE;
        _buffer[next_idx] = msg;
        _write_index.store(next_idx, std::memory_order_release);
        _publish_count.fetch_add(1, std::memory_order_release);
    }

    /** Publish and record the time (for deadline / staleness monitoring). */
    void publish(const T& msg, uint64_t now_us) {
        _stamp_us.store(static_cast<uint32_t>(now_us), std::memory_order_relaxed);
        publish(msg);
    }

    static_assert(QUEUE_SIZE >= 3, "need >= 3 slots for tear-free reads");

    /**
     * @brief Subscriber handle tracking its individual read position.
     */
    class Subscriber {
    public:
        Subscriber(Topic<T, QUEUE_SIZE>& topic)
            : _topic(topic), _last_read_count(0) {}

        /**
         * @brief Check if new data has been published since last read.
         */
        bool updated() const {
            return _topic._publish_count.load(std::memory_order_relaxed) != _last_read_count;
        }

        /**
         * @brief Copy latest published message.
         * Returns true if fresh data was copied, false if no new data was published.
         */
        bool copy(T& dest) {
            uint32_t current_count = _topic._publish_count.load(std::memory_order_acquire);
            if (current_count == _last_read_count) {
                return false; // No new data
            }
            _last_read_count = _topic.read_consistent(dest);
            return true;
        }

        /**
         * @brief Get latest message regardless of whether it's new.
         */
        void get_latest(T& dest) const {
            _topic.read_consistent(dest);
        }

        /** The topic's data is older than its deadline: the publisher stopped or is starved. */
        bool stale(uint64_t now_us) const { return _topic.stale(now_us); }
        uint32_t age_us(uint64_t now_us) const { return _topic.age_us(now_us); }

    private:
        Topic<T, QUEUE_SIZE>& _topic;
        uint32_t _last_read_count;
    };

    Subscriber subscribe() {
        return Subscriber(*this);
    }

private:
    std::array<T, QUEUE_SIZE> _buffer{};
    std::atomic<size_t> _write_index{0};

    /**
     * Copy the newest slot without tearing: the slot being read is only reused
     * after QUEUE_SIZE-1 further publishes, so if fewer happened during the copy
     * the data is consistent; otherwise (a publisher/ISR preempted us for a long
     * time) retry. Returns the publish count the copy corresponds to.
     */
    uint32_t read_consistent(T& dest) const {
        for (int attempt = 0; attempt < 8; ++attempt) {
            const uint32_t before = _publish_count.load(std::memory_order_acquire);
            const size_t idx = _write_index.load(std::memory_order_acquire);
            dest = _buffer[idx];
            std::atomic_thread_fence(std::memory_order_acquire);
            const uint32_t after = _publish_count.load(std::memory_order_relaxed);
            if (after - before < QUEUE_SIZE - 1) return before;
        }
        return _publish_count.load(std::memory_order_relaxed);
    }
};

/**
 * Watches every registered topic's deadline, per priority tier.
 *
 * check() is meant to run from a context other than the publishers (a HIGH task,
 * the GCS link, a watchdog): it counts a deadline miss each time a topic goes
 * stale and remembers the worst age seen per tier. critical_ok() is false while
 * any CRITICAL topic is stale, i.e. flight-critical data stopped flowing.
 * Fixed capacity, no allocation.
 */
class TopicRegistry {
public:
    static constexpr size_t MAX_TOPICS = 32;

    struct Entry {
        TopicBase* topic{nullptr};
        bool in_miss{false};
        uint32_t misses{0};
        uint32_t worst_age_us{0};
    };
    struct TierStats {
        uint32_t topics{0};
        uint32_t misses{0};          // deadline misses (stale episodes) since start
        uint32_t worst_age_us{0};    // longest gap between publishes seen at a check
        uint32_t stale_now{0};       // topics stale at the last check
    };

    bool add(TopicBase& t) {
        if (_count >= MAX_TOPICS) return false;
        for (size_t i = 0; i < _count; ++i)
            if (_entries[i].topic == &t) return true;
        _entries[_count++].topic = &t;
        return true;
    }
    size_t size() const { return _count; }
    const Entry& entry(size_t i) const { return _entries[i]; }

    void check(uint64_t now_us) {
        for (auto& t : _tiers) { t.stale_now = 0; t.topics = 0; }
        for (size_t i = 0; i < _count; ++i) {
            Entry& e = _entries[i];
            TierStats& tier = _tiers[static_cast<int>(e.topic->priority())];
            ++tier.topics;
            if (e.topic->get_publish_count() == 0) continue;   // not started yet
            const uint32_t age = e.topic->age_us(now_us);
            if (age > e.worst_age_us) e.worst_age_us = age;
            if (age > tier.worst_age_us) tier.worst_age_us = age;
            const bool stale = e.topic->stale(now_us);
            if (stale) {
                ++tier.stale_now;
                if (!e.in_miss) { ++e.misses; ++tier.misses; }
            }
            e.in_miss = stale;
        }
    }

    const TierStats& tier(Priority p) const { return _tiers[static_cast<int>(p)]; }
    bool critical_ok() const { return _tiers[0].stale_now == 0; }

private:
    Entry _entries[MAX_TOPICS]{};
    size_t _count{0};
    TierStats _tiers[NUM_PRIORITIES]{};
};

} // namespace system
} // namespace autopilot

