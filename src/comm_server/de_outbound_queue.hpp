#ifndef DE_OUTBOUND_QUEUE_H_
#define DE_OUTBOUND_QUEUE_H_

/**
 * @file de_outbound_queue.hpp
 * @brief TASK-07: the per-session bounded class-aware outbound queue
 * plus the 0-3 congestion meter. Pure, std-only, injected now_ms so
 * the whole thing is unit-testable without the websocket layer.
 *
 * Classes align with the comm server's js_outbound_guard.js:
 *   critical     - system messages (ty:"s"), the bus types
 *                  (1090/1091/1092/1093/1094) + errors. Own lane, own
 *                  count cap, always popped first, FIFO.
 *   must_deliver - everything else (same default as the server).
 *   latest_wins  - the server's latest_wins_message_types list; shares
 *                  the FIFO, first to drop under cap pressure, coalesced
 *                  only when also in coalesce_message_types.
 */

#include <chrono>
#include "../de_common/de_platform/de_clock.hpp"
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <set>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
// Json_de = nlohmann::json lives in helpers.hpp (the project-wide alias)
using Json_de = nlohmann::json;

namespace de
{
namespace andruav_servers
{

enum class DeOutClass { CRITICAL = 0, MUST_DELIVER = 1, LATEST_WINS = 2 };

/// producer-key modes (bus only): REPLACE keeps the queued slot and
/// swaps the payload (roster = latest state wins); KEEP_FIRST drops the
/// second copy of the same key (the same event copy waits once, P4A-05)
enum class DeOutKeyMode { NONE = 0, REPLACE = 1, KEEP_FIRST = 2 };

enum class DeOutPushResult
{
    ACCEPTED = 0,   // queued (possibly after evicting older entries)
    COALESCED = 1,  // replaced a queued entry's payload in place
    DEDUPED = 2,    // a copy with the same key already waits
    DROPPED_SELF = 3 // reserved - never returned today; kept so senders
                     // can key off "the message did not queue"
};

/// one queued wire message
struct DeOutEntry
{
    std::string data;       // wire bytes; for a deferred build this
                            // holds the push-time size estimate until
                            // finalize overwrites it
    bool binary = false;
    int mt = 0;
    DeOutClass cls = DeOutClass::MUST_DELIVER;
    std::string key;
    DeOutKeyMode mode = DeOutKeyMode::NONE;
    /// late binding: runs on the io thread right before the write;
    /// false drops the entry (a 1090 past its TTL never leaves)
    std::function<bool(std::string&)> finalize;
    int64_t enqueued_ms = 0;
};

/// send-side metadata the APIs build; the session turns it into an entry
struct COutMeta
{
    int mt = 0;
    bool is_system = false;
    std::string target;
    int cls = -1;               // <0 = deClassify(mt, is_system)
    std::string key;
    DeOutKeyMode mode = DeOutKeyMode::NONE;
    /// runs on the io thread right before the write; false drops the
    /// entry (the servers build it from `deferred`)
    std::function<bool(std::string&)> finalize;
    /// deferred wire build (bus): the raw {tg,mt,ms,_cm} message; each
    /// server turns it into a finalize lambda against its own
    /// m_andruav_message generator + party id
    Json_de deferred;
};

/// the optional "outbound_queue" config block (all keys optional;
/// invalid entries fall back per key with a console error)
struct DeOutboundConfig
{
    bool enabled = true;        // false = unbounded FIFO, old behaviour
    size_t max_bytes = 1048576;
    size_t max_messages = 4096;
    size_t critical_max_messages = 512;
    // the one cited class table (PROTOCOL.md "de_comm send classes"):
    // the fleet-bus types 1090-1094 are all critical - 1092 rides the
    // critical lane on the bus path (a dropped heartbeat reads as a
    // lost peer under congestion); on the server it is latest_wins
    std::set<int> critical_message_types {1008, 1084, 1090, 1091, 1092,
        1093, 1094};
    // copy of droneengage_server server.config latest_wins_message_types,
    // minus 1092 (see critical_message_types)
    std::set<int> latest_wins_message_types {1002, 1003, 1036, 1043, 1053,
        1059, 1078, 1083, 2022, 6001, 6502, 6503, 6506, 6507, 6508, 6510,
        6516, 6520, 6529, 6535};
    std::set<int> coalesce_message_types {1002, 1003, 1036, 1053, 1059,
        6510, 6520, 6529, 6535};
    int64_t window_ms = 1000;
    double level_fill_pct[4]   = {0, 10, 40, 80};
    int64_t level_sojourn_ms[4] = {0, 500, 2000, 5000};
    int64_t down_after_ms[4]   = {0, 5000, 10000, 20000};
};

/// classification aligned with js_outbound_guard.js: system messages
/// and critical_message_types are critical, the copied latest_wins
/// list is latest_wins, everything else is must_deliver
DeOutClass deClassify(const int mt, const bool is_system,
                      const DeOutboundConfig& cfg);

/// parse the optional "outbound_queue" block of the module config;
/// a missing block returns all defaults, an invalid key falls back to
/// its default with a console error (message_timeouts style)
DeOutboundConfig deParseOutboundConfig(const Json_de& cfg_root);

/// coalesce key for a latest_wins message: (mt, target, binary)
inline std::string deCoalesceKey(const int mt, const std::string& target,
                                 const bool binary)
{
    return std::to_string(mt) + "|" + target + "|" + (binary ? "b" : "t");
}

/// the steady-clock ms both the queue's enqueued_ms and the bus's
/// evStampAge use (same base as CSupervisor::nowMs)
inline int64_t deOutboundMonoNowMs ()
{
    // GL-0192: the sim clock seam - same base as CSupervisor::nowMs.
    return static_cast<int64_t>(de::clock::simNowUsec() / 1000);
}

/// TASK-07 A6: build the deferred-wire finalize a bus message carries.
/// The queue entry's data at push is only the size estimate; on the io
/// thread, right before the write, this stamps `wire` (evStampAge: age
/// += queue time, false = expired -> drop) and runs `build` (that
/// session's own generateJSONMessage + dump) into data.
inline std::function<bool(std::string&)> deDeferredFinalize (
    const Json_de& wire,
    const std::function<bool(Json_de&, int64_t)>& stamp,
    const std::function<std::string(Json_de&)>& build)
{
    return [wire, stamp, build] (std::string& data) -> bool
    {
        Json_de w = wire;
        if (!stamp(w, deOutboundMonoNowMs())) return false;
        data = build(w);
        return true;
    };
}

/// the effective key/mode an outgoing meta maps to: the producer's own
/// key stays; a coalesce-listed latest_wins type gets (mt,target,binary)
/// in REPLACE mode; anything else queues keyless
inline void deResolveKeyMode (const DeOutboundConfig& cfg, const DeOutClass cls,
                              const COutMeta& meta, const bool binary,
                              std::string& key, DeOutKeyMode& mode)
{
    key = meta.key;
    mode = meta.mode;
    if (key.empty() && cls == DeOutClass::LATEST_WINS &&
        cfg.coalesce_message_types.count(meta.mt))
    {
        key = deCoalesceKey(meta.mt, meta.target, binary);
        mode = DeOutKeyMode::REPLACE;
    }
}


/**
 * The bounded queue. critical rides its own lane and is always popped
 * first (cross-class reordering is by design - documented in
 * PROTOCOL.md); must_deliver + latest_wins share one FIFO bounded by
 * max_bytes / max_messages. On overflow the oldest latest_wins goes
 * first, then the oldest must_deliver. A single oversized entry is
 * accepted on an empty queue so it is never starved.
 *
 * enabled:false keeps exactly today's behaviour: one unbounded FIFO
 * every class appends to in arrival order.
 *
 * Thread-safe: producers push from any thread, the io thread pops.
 */
class CDeOutboundQueue
{
    public:
        explicit CDeOutboundQueue(const DeOutboundConfig& cfg = DeOutboundConfig{});

        DeOutPushResult push (DeOutEntry e);
        /// pops the next entry (critical lane first); sojourn_ms gets
        /// now - enqueued_ms clamped at 0
        bool pop (DeOutEntry& out, const int64_t now_ms, int64_t& sojourn_ms);
        void clear ();

        /// swap the config (set once at session setup; locked)
        void setConfig (const DeOutboundConfig& cfg);
        DeOutboundConfig config () const;

        size_t size () const;
        size_t criticalSize () const;
        size_t bytes () const;
        int64_t dropped (const DeOutClass cls) const;
        int64_t coalesced () const;
        int64_t deduped () const;
        /// age of the entry the next pop would return (0 = empty)
        int64_t headAge (const int64_t now_ms) const;

    private:
        DeOutboundConfig m_cfg;
        mutable std::mutex m_mutex;
        std::deque<DeOutEntry> m_critical;
        std::deque<DeOutEntry> m_shared;
        size_t m_shared_bytes = 0;
        int64_t m_dropped[3] = {0, 0, 0};
        int64_t m_coalesced = 0;
        int64_t m_deduped = 0;
};


/**
 * The 0-3 congestion meter (informational only - the queue policy does
 * not depend on it).
 *
 * raw = max(band(fill_pct, level_fill_pct),
 *           band(sojourn, level_sojourn_ms)) where band(x,arr) is the
 * highest i with x >= arr[i] (arr[0] = 0).
 * sojourn = the minimum sojourn of messages written inside window_ms;
 *           when nothing was written there, the head's age stands in.
 *
 * Up goes to raw immediately; down steps one level per
 * down_after_ms[level] ms of continuous raw < level. Reset on stop.
 */
class CDeCongestionMeter
{
    public:
        explicit CDeCongestionMeter(const DeOutboundConfig& cfg = DeOutboundConfig{});

        void reset ();
        /// swap the config (set once at session setup; locked)
        void setConfig (const DeOutboundConfig& cfg);
        /// records a completed write's queue sojourn
        void noteWrite (const int64_t now_ms, const int64_t sojourn_ms);
        /// recompute from the current fill % and head age; returns level
        int update (const int64_t now_ms, const double fill_pct,
                    const int64_t head_age_ms);

        int level () const;
        double lastFillPct () const;
        int64_t lastSojournMs () const;

    private:
        static int band (const double x, const double arr[4]);
        static int band (const int64_t x, const int64_t arr[4]);

        mutable std::mutex m_mutex;
        DeOutboundConfig m_cfg;
        int m_level = 0;
        int64_t m_below_since_ms = -1;
        double m_last_fill = 0;
        int64_t m_last_sojourn = 0;
        std::deque<std::pair<int64_t,int64_t>> m_writes;  // {write_ms, sojourn}
};

} // namespace andruav_servers
} // namespace de

#endif // DE_OUTBOUND_QUEUE_H_
