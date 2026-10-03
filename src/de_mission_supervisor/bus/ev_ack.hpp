#ifndef EV_ACK_H_
#define EV_ACK_H_

/**
 * @file ev_ack.hpp
 * @brief P4A-05: the 1091 DE_EVENT_ACK batching (receiver side) and the
 * inbound ack parse (sender side).
 *
 * Pure bookkeeping - no sockets, no globals. The receiver queues an
 * event id per acking target (the event's src) and flushes a 1091 per
 * (target, run) at EV_ACK_MAX_IDS ids or once the batch's first id has
 * waited EV_ACK_FLUSH_MS. "Every 200 ms" is a ceiling on wait, not a
 * timer - the bus calls poll() from its 10 Hz tick and after every
 * accepted envelope.
 */

#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
#include "ev_envelope.hpp"      // Json_de alias

namespace de
{
namespace mission_supervisor
{
namespace bus
{

/// a parsed inbound 1091 "ms": {v:1, run, ids:[...], from:<party>}
struct SvEvAck
{
    std::string              run;
    std::string              from;      // the acking party (vs wire "sd")
    std::vector<std::string> ids;
};

/// parse + validate a 1091 "ms": v==1, run/from non-empty strings, ids a
/// non-empty string array. `why` carries a short drop reason on false.
bool evAckParse (const Json_de& ms, SvEvAck& out, std::string& why);


/// per-source ack batcher - one 1091 per (to, run), sized/timed flush
class CEvAckOut
{
    public:
        static constexpr size_t  EV_ACK_MAX_IDS  = 32;
        static constexpr int64_t EV_ACK_FLUSH_MS = 200;
        /// ids are also deduped per batch; cap per (to,run) backlog so a
        /// flood of events cannot grow the queue without bound
        static constexpr size_t  EV_ACK_BACKLOG  = 512;

        /// a flushed batch - build {v,run,ids,from} and send to `to`
        struct Batch
        {
            std::string              target_party; // tg = the event's src
            std::string              run_id;
            std::vector<std::string> event_ids;
        };

        /// queue `id` for an ack to `to` (`run` scopes the batch);
        /// deduped within the open batch
        void note (const std::string& to, const std::string& run,
                   const std::string& id, const int64_t now_mono);

        /// batches ready now: full ones plus any whose first id has
        /// waited EV_ACK_FLUSH_MS
        std::vector<Batch> poll (const int64_t now_mono);

        /// backlog across all open batches (status/tests)
        size_t size () const;
        void reset ();

    private:
        struct Key
        {
            std::string target_party, run_id;
            bool operator< (const Key& o) const
            { return target_party < o.target_party ||
                     (target_party == o.target_party && run_id < o.run_id); }
        };
        struct BatchState
        {
            std::deque<std::string>  event_ids;      // queued order
            std::set<std::string>    deduplicated_ids;
            int64_t                  first_event_mono_ms = 0;
        };
        std::map<Key, BatchState> m_open_batches;
};

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_ACK_H_
