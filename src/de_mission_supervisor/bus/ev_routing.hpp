#ifndef EV_ROUTING_H_
#define EV_ROUTING_H_

/**
 * @file ev_routing.hpp
 * @brief P4A-04: pure routing decisions of the supervisor's bus wiring
 * plus the single-drainer delivery queue. Kept out of CSupervisor so the
 * rules are unit-testable without the de_comm singletons.
 */

#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <set>
#include <string>
#include <utility>

#include "../../de_common/helpers/json_nlohmann.hpp"
#include "../../de_common/de_databus/messages.hpp"

namespace de
{
namespace mission_supervisor
{
namespace bus
{

/// the legacy legs of a supervisor emit
struct EvEmitLegs
{
    bool to_modules;        // Sync_EventFire to this unit's modules
    bool to_units;          // Sync_EventFire to _AGN_
    bool tag_event_id;      // the _AGN_ copy carries the 1090 twin's id
};

/// fleet packages replace only the inter-unit leg with 1090; a v1-named
/// emit still rides Sync_EventFire for pre-P4A peers, tagged so fleet
/// peers skip it (they get the envelope)
inline EvEmitLegs evEmitLegs (const bool fleet, const bool v1_wire)
{
    return {true, !fleet || v1_wire, fleet};
}

/// a local module event goes out as a fleet envelope only for an
/// inter-unit message (not intermodule-only), on an active bus, inside
/// a run (there is no run id to scope it otherwise), when the package
/// declares it
inline bool evShouldRepublish (const bool allow_fleet, const bool bus_active,
                               const bool started, const bool declared)
{
    return allow_fleet && bus_active && started && declared;
}

/// a republished v1-named module event needs a tagged Sync_EventFire
/// twin for v1 units (the module's untagged original is suppressed)
inline bool evRepublishNeedsTwin (const std::string& latch_name,
                                  const std::string& wire_name)
{
    return latch_name != wire_name;
}

/// a peer's Sync_EventFire carrying "eid" is the legacy twin of a 1090
/// envelope - a fleet unit delivers the envelope and drops the twin
inline bool evIsFleetTwin (const bool has_fleet, const Json_de& cmd)
{
    return has_fleet && cmd.is_object() && cmd.contains("eid");
}

/// a fleet run id is single-use: peers keep (src, run) ordering, so a
/// START reusing the previous run would replay consumed seq numbers
inline bool evStartRunIdOk (const bool has_fleet, const std::string& run_id,
                            const std::string& prev_run)
{
    return !(has_fleet && !run_id.empty() && run_id == prev_run);
}


/// GE-06: the one module a locally-accepted event is forwarded to
/// ("" = none). ns is the text before the first dot; a name without a
/// dot, a reserved namespace (sys/op/v1), a namespace nobody owns, an
/// owner that is the sender and an owner that is not subscribed+alive
/// never forward. de_comm-owned namespaces fail the subscribed_alive
/// check (de_comm is not in its own module list).
inline std::string evLocalForwardTarget (const std::string& d, const std::string& sender_module_id,
                                         const std::function<std::string(const std::string&)>& owner_of,
                                         const std::function<bool(const std::string&)>& subscribed_alive)
{
    const std::string::size_type dot = d.find('.');
    if (dot == std::string::npos || dot == 0) return std::string();
    const std::string ns = d.substr(0, dot);
    if (ns == "sys" || ns == "op" || ns == "v1") return std::string();
    const std::string owner = owner_of(ns);
    if (owner.empty() || owner == sender_module_id) return std::string();
    if (!subscribed_alive(owner)) return std::string();
    return owner;
}


/**
 * Delivery queue with a single drainer: items are queued in per-source
 * order; drain() delivers them one by one outside the queue lock. A call
 * made while another (or an outer, nested) drain is active returns at
 * once - the active drainer keeps looping until the queue is empty, so
 * nothing queued is left behind and two threads never swap neighbours.
 */
template <typename T>
class CEvDrainQueue
{
    public:
        void push (T v)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_queue.push_back(std::move(v));
        }

        bool empty () const
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            return m_queue.empty();
        }

        void clear ()
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_queue.clear();
        }

        /// returns how many items this call delivered (0 if another
        /// drain owns the queue)
        template <typename F>
        size_t drain (F&& fn)
        {
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                if (m_draining) return 0;
                m_draining = true;
            }
            struct Guard
            {
                CEvDrainQueue* queue; bool armed = true;
                ~Guard ()
                {
                    if (!armed) return;
                    std::lock_guard<std::mutex> lock(queue->m_mutex);
                    queue->m_draining = false;
                }
            } guard{this};
            size_t n = 0;
            for (;;)
            {
                T v;
                {
                    std::lock_guard<std::mutex> lock(m_mutex);
                    if (m_queue.empty())
                    {
                        // released under the same lock a pusher takes:
                        // a later push finds no drainer and drains itself
                        m_draining = false;
                        guard.armed = false;
                        return n;
                    }
                    v = std::move(m_queue.front());
                    m_queue.pop_front();
                }
                fn(v);
                ++n;
            }
        }

    private:
        mutable std::mutex m_mutex;
        std::deque<T>      m_queue;
        bool               m_draining = false;
};

/// P4A-07: the 1092 roster/beacon carries a SHORT op hash - the first 16
/// hex chars (64 bits) of the 1090 "oh" - to keep the 5 s heartbeat small
/// (the full "sha256:<64 hex>" was a fifth of the entry). The 1090
/// envelope keeps the full hash.
inline std::string evOhShort (const std::string& oh)
{
    const std::string pre = "sha256:";
    const std::string hex = oh.compare(0, pre.size(), pre) == 0
                          ? oh.substr(pre.size()) : oh;
    return hex.substr(0, 16);
}

/// a roster's "oh" names our operation: the short form, or (older
/// senders) the full hash
inline bool evOhMatches (const std::string& wire, const std::string& own)
{
    return !wire.empty() && !own.empty() &&
           (wire == own || wire == evOhShort(own));
}


/// P4A-05: top-level wire key (never sent - API_sendCMD takes only
/// tg/mt/ms) carrying the sender mono at which a 1090's age was 0, so
/// the send thread stamps the age when the copy actually leaves
static constexpr const char* EV_WIRE_CREATED_KEY = "_cm";

/**
 * P4A-05: restamp a queued wire message just before it is written: a
 * 1090 carrying EV_WIRE_CREATED_KEY gets ms.age = now - created (a copy
 * that waited in the queue must not claim to be younger than it is,
 * CLOCK.md T1); the key is stripped. Returns false when the event
 * expired while queued - the caller drops it (never send an event past
 * its TTL). Messages without the key pass unchanged.
 */
inline bool evStampAge (Json_de& msg, const int64_t now_mono)
{
    if (!msg.is_object() || !msg.contains(EV_WIRE_CREATED_KEY)) return true;
    const int64_t created = msg[EV_WIRE_CREATED_KEY].is_number()
                          ? msg[EV_WIRE_CREATED_KEY].get<int64_t>()
                          : now_mono;
    msg.erase(EV_WIRE_CREATED_KEY);
    if (!msg.contains("ms") || !msg["ms"].is_object()) return true;
    Json_de& ms = msg["ms"];
    const int64_t age = now_mono > created ? now_mono - created : 0;
    ms["age"] = age;
    const int64_t ttl_s = ms.contains("ttl") && ms["ttl"].is_number()
                        ? ms["ttl"].get<int64_t>() : 0;
    return ttl_s <= 0 || age < ttl_s * 1000;
}


/**
 * P4A-05: the bus sender queue. Acks (1091) always drain before events
 * (1090/1092); each lane keeps FIFO. pop() blocks until an item is
 * available or stop() is called (returns false when stopped AND drained).
 * Other de_comm traffic keeps its own path; only the bus's wire
 * messages ride this queue.
 *
 * Bounded: a stalled socket must not grow it without limit. A copy of an
 * event already queued for the same target (same tg + id, or a second
 * 1092 beacon) is not queued twice - the queued one leaves with a fresh
 * age anyway. A full lane drops its oldest item (the retry schedule
 * resends events; a lost ack only costs one retry).
 */
enum class EvSendPrio { ACK = 0, EVENT = 1 };

class CEvSendQueue
{
    public:
        static constexpr size_t EV_SENDQ_MAX_EVENTS = 512;
        static constexpr size_t EV_SENDQ_MAX_ACKS   = 256;

        void push (const EvSendPrio prio, Json_de msg)
        {
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                if (m_stopped) return;
                const bool ack = prio == EvSendPrio::ACK;
                std::deque<Item>& q = ack ? m_ack_queue : m_event_queue;
                Item it;
                it.key = ack ? std::string() : keyOf(msg);
                if (!it.key.empty() && !m_queued_keys.insert(it.key).second)
                {
                    // P4A-07: a queued roster is "latest wins" - replace
                    // its payload (freshest state) instead of dropping
                    // the new one, so a state change never leaves stale
                    if (it.key == "roster")
                        for (Item& qit : q)
                            if (qit.key == it.key)
                            { qit.msg = std::move(msg); break; }
                    return;                 // the same copy already waits
                }
                if (q.size() >= (ack ? EV_SENDQ_MAX_ACKS
                                     : EV_SENDQ_MAX_EVENTS))
                {
                    if (!q.front().key.empty()) m_queued_keys.erase(q.front().key);
                    q.pop_front();
                    ++m_dropped_count;
                }
                it.msg = std::move(msg);
                q.push_back(std::move(it));
            }
            m_items_cv.notify_one();
        }

        /// false -> stopped and drained; the caller's loop exits
        bool pop (Json_de& out)
        {
            std::unique_lock<std::mutex> lock(m_mutex);
            m_items_cv.wait(lock, [this]
            { return m_stopped || !m_ack_queue.empty() || !m_event_queue.empty(); });
            std::deque<Item>& q = m_ack_queue.empty() ? m_event_queue : m_ack_queue;
            if (q.empty()) return false;    // stopped + drained
            if (!q.front().key.empty()) m_queued_keys.erase(q.front().key);
            out = std::move(q.front().msg);
            q.pop_front();
            return true;
        }

        /// discard = true drops whatever is still queued (shutdown must
        /// not hang behind a stalled socket - the persisted pending table
        /// resumes the retries after a restart; a lost ack costs a retry)
        void stop (const bool discard = false)
        {
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_stopped = true;
                if (discard)
                {
                    m_ack_queue.clear();
                    m_event_queue.clear();
                    m_queued_keys.clear();
                }
            }
            m_items_cv.notify_all();
        }

        void clear ()
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_ack_queue.clear();
            m_event_queue.clear();
            m_queued_keys.clear();
        }

        /// undo a stop() - init() calls it so a re-init reopens the queue
        void reset ()
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stopped = false;
        }

        size_t size () const
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            return m_ack_queue.size() + m_event_queue.size();
        }

        /// items dropped by the bound (status)
        int64_t dropped () const
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            return m_dropped_count;
        }

    private:
        struct Item { Json_de msg; std::string key; };

        /// one queued copy per (target, event id); one queued beacon
        static std::string keyOf (const Json_de& msg)
        {
            if (!msg.is_object() || !msg.contains("ms") ||
                !msg["ms"].is_object())
                return std::string();
            const Json_de& ms = msg["ms"];
            const int mt = msg.value("mt", 0);
            if (mt == TYPE_AndruavMessage_DE_ROSTER) return "roster";
            if (mt != TYPE_AndruavMessage_DE_EVENT || !ms.contains("id") ||
                !ms["id"].is_string())
                return std::string();
            return msg.value("tg", std::string()) + "|" +
                   ms["id"].get<std::string>();
        }

        mutable std::mutex      m_mutex;
        std::condition_variable m_items_cv;
        std::deque<Item>        m_ack_queue;
        std::deque<Item>        m_event_queue;
        std::set<std::string>   m_queued_keys;
        int64_t                 m_dropped_count = 0;
        bool                    m_stopped = false;
};

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_ROUTING_H_
