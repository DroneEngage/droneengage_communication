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
#include <mutex>
#include <string>
#include <utility>

#include "../../de_common/helpers/json_nlohmann.hpp"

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
    bool tag_eid;           // the _AGN_ copy carries the 1090 twin's id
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
            std::lock_guard<std::mutex> lock(m_mtx);
            m_q.push_back(std::move(v));
        }

        bool empty () const
        {
            std::lock_guard<std::mutex> lock(m_mtx);
            return m_q.empty();
        }

        void clear ()
        {
            std::lock_guard<std::mutex> lock(m_mtx);
            m_q.clear();
        }

        /// returns how many items this call delivered (0 if another
        /// drain owns the queue)
        template <typename F>
        size_t drain (F&& fn)
        {
            {
                std::lock_guard<std::mutex> lock(m_mtx);
                if (m_draining) return 0;
                m_draining = true;
            }
            struct Guard
            {
                CEvDrainQueue* q; bool armed = true;
                ~Guard ()
                {
                    if (!armed) return;
                    std::lock_guard<std::mutex> lock(q->m_mtx);
                    q->m_draining = false;
                }
            } guard{this};
            size_t n = 0;
            for (;;)
            {
                T v;
                {
                    std::lock_guard<std::mutex> lock(m_mtx);
                    if (m_q.empty())
                    {
                        // released under the same lock a pusher takes:
                        // a later push finds no drainer and drains itself
                        m_draining = false;
                        guard.armed = false;
                        return n;
                    }
                    v = std::move(m_q.front());
                    m_q.pop_front();
                }
                fn(v);
                ++n;
            }
        }

    private:
        mutable std::mutex m_mtx;
        std::deque<T>      m_q;
        bool               m_draining = false;
};

/**
 * P4A-05: the bus sender queue. Acks (1091) always drain before events
 * (1090); each lane keeps FIFO. pop() blocks until an item is available
 * or stop() is called (returns false when stopped AND drained - the
 * sender thread exits only once everything queued has gone out).
 * Other de_comm traffic keeps its own path; only the bus's wire
 * messages ride this queue.
 */
enum class EvSendPrio { ACK = 0, EVENT = 1 };

class CEvSendQueue
{
    public:
        void push (const EvSendPrio prio, Json_de msg)
        {
            {
                std::lock_guard<std::mutex> lock(m_mtx);
                (prio == EvSendPrio::ACK ? m_acks : m_events)
                    .push_back(std::move(msg));
            }
            m_cv.notify_one();
        }

        /// false -> stopped and drained; the caller's loop exits
        bool pop (Json_de& out)
        {
            std::unique_lock<std::mutex> lock(m_mtx);
            m_cv.wait(lock, [this]
            { return m_stop || !m_acks.empty() || !m_events.empty(); });
            std::deque<Json_de>& q = m_acks.empty() ? m_events : m_acks;
            if (q.empty()) return false;    // stopped + drained
            out = std::move(q.front());
            q.pop_front();
            return true;
        }

        void stop ()
        {
            {
                std::lock_guard<std::mutex> lock(m_mtx);
                m_stop = true;
            }
            m_cv.notify_all();
        }

        void clear ()
        {
            std::lock_guard<std::mutex> lock(m_mtx);
            m_acks.clear();
            m_events.clear();
        }

        /// undo a stop() - init() calls it so a re-init reopens the queue
        void reset ()
        {
            std::lock_guard<std::mutex> lock(m_mtx);
            m_stop = false;
        }

        size_t size () const
        {
            std::lock_guard<std::mutex> lock(m_mtx);
            return m_acks.size() + m_events.size();
        }

    private:
        mutable std::mutex      m_mtx;
        std::condition_variable m_cv;
        std::deque<Json_de>     m_acks;
        std::deque<Json_de>     m_events;
        bool                    m_stop = false;
};

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_ROUTING_H_
