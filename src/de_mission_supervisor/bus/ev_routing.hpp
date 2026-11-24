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

/// GF-02: the legs of a supervisor emit - only this unit's modules;
/// the inter-unit Sync_EventFire leg is gone (events cross units on
/// the 1090 fleet bus inside a started fleet run, never on 1061)
struct EvEmitLegs
{
    bool to_modules;        // Sync_EventFire to this unit's modules
};

/// emits always reach the unit's own modules
inline EvEmitLegs evEmitLegs ()
{
    return {true};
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

/// DE-0307: an unqualified event name (no dot - the DRONE_*
/// vehicle-state set d_f_a/d_f_f/..., onFenceAction) owns no
/// namespace, so the owner-forward leg can never deliver it. It is a
/// unit-state broadcast every Sync_EventFire subscriber may consume.
/// An empty name or a leading dot still drops.
inline bool evLocalBroadcast (const std::string& d)
{
    return !d.empty() && d.find('.') == std::string::npos;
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
/// the deferred build stamps the age when the copy actually leaves
/// (TASK-07: on the io thread, right before the write)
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
 * TASK-07: the producer key a bus wire message carries into the
 * session's CDeOutboundQueue - one queued copy per (target, event id)
 * (KEEP_FIRST; the same copy waits once, the retry schedule resends),
 * one queued ack batch per (target, run), and one queued roster
 * (REPLACE; a fresher state swaps in). Returns "" for anything keyless.
 */
inline std::string evSendKey (const Json_de& msg)
{
    if (!msg.is_object() || !msg.contains("ms") ||
        !msg["ms"].is_object())
        return std::string();
    const Json_de& ms = msg["ms"];
    const int mt = msg.value("mt", 0);
    if (mt == TYPE_AndruavMessage_DE_ROSTER) return "roster";
    if (mt == TYPE_AndruavMessage_DE_EVENT)
    {
        if (!ms.contains("id") || !ms["id"].is_string()) return std::string();
        return msg.value("tg", std::string()) + "|" +
               ms["id"].get<std::string>();
    }
    if (mt == TYPE_AndruavMessage_DE_EVENT_ACK)
    {
        // one pending ack batch per (target, run); a deduped copy only
        // costs one retry of the acking schedule
        return msg.value("tg", std::string()) + "|ack|" +
               ms.value("run", std::string());
    }
    return std::string();
}

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_ROUTING_H_
