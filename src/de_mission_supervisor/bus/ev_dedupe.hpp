#ifndef EV_DEDUPE_H_
#define EV_DEDUPE_H_

/**
 * @file ev_dedupe.hpp
 * @brief P4A-04: 1090 duplicate suppression + per-source ordering (F3/F5).
 *
 * Pure bookkeeping - no sockets, no globals. Ordering is per `src`
 * (seq counts per (src, run); a re-START generates a new run, so seq
 * runs per run). A gap is bounded by EV_SEQ_BUFFER (events held per
 * source) and EV_GAP_TIMEOUT_MS (no event is held longer than that);
 * past either bound the held events are flushed in seq order and
 * `on_gap` reports each lost range.
 * `on_late` reports an old-but-never-seen seq so the bus can journal it.
 *
 * Id cache: an id stays a duplicate until BOTH bounds are passed - more
 * than EV_ID_CACHE ids are cached AND the id's keep window (the larger of
 * EV_ID_TTL_MS and the event's ttl) is over. EV_ID_HARD_MAX caps memory.
 */

#include <cstdint>
#include <deque>
#include <functional>
#include <list>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
#include "ev_envelope.hpp"

namespace de
{
namespace mission_supervisor
{
namespace bus
{

enum class EvDedupeVerdict { DELIVER, BUFFERED, DUPLICATE };

class CEvDedupe
{
    public:
        static constexpr int64_t EV_ID_TTL_MS        = 30 * 60 * 1000;
        static constexpr size_t  EV_ID_CACHE         = 4096;
        static constexpr size_t  EV_ID_HARD_MAX      = 65536;
        static constexpr int64_t EV_GAP_TIMEOUT_MS   = 2000;
        static constexpr size_t  EV_SEQ_BUFFER       = 16;
        static constexpr int64_t EV_PRESTART_TTL_MS  = 30 * 1000;
        static constexpr size_t  EV_PRESTART_MAX     = 64;

        /// reported when a gap is given up: [seq_lo, seq_hi] never arrived
        std::function<void (const std::string& src, int64_t lo, int64_t hi)>
                on_gap;
        /// an old seq that was never seen was delivered out of order
        std::function<void (const std::string& src, int64_t seq)> on_late;

        CEvDedupe () { reset(); }

        void reset ();

        /// a received event -> DELIVER / BUFFERED / DUPLICATE.
        /// now_mono = receiver steady ms. After BUFFERED the caller runs
        /// popDue(): a full hold buffer is flushed without waiting.
        EvDedupeVerdict ingest (const SvEvEnvelope& e,
                                const int64_t now_mono);

        /// a held event released by a gap timeout or a full buffer, with
        /// its original receive time so the caller can re-check the TTL
        struct Due { SvEvEnvelope envelope; int64_t received_mono_ms; };
        std::vector<Due> popDue (const int64_t now_mono);

        /// buffered successors that became contiguous after an
        /// in-order ingest for `src` - deliver immediately, in seq order
        std::vector<Due> popContiguous (const std::string& src);

        /// remember an own event id so a server echo is discarded
        /// (publish path)
        void markSeen (const std::string& id, const int64_t now_mono,
                       const int64_t keep_ms = 0);

        /// an accepted id was dropped before delivery (expired while
        /// held): forget it so a later resend of it is not a duplicate
        void forget (const std::string& id);

        /// consume `seq` for `src` without ingesting (publish path:
        /// own emits reserve their sequence so a replay is a dup, not
        /// a held gap)
        void noteSeq (const std::string& src, const int64_t seq);

        /// the id is still in the cache
        bool isDup (const std::string& id) const;

        int64_t nextSeq (const std::string& src) const;
        size_t bufferedFor (const std::string& src) const;
        size_t idCount () const { return m_seen_ids.size(); }

        /// ordering state + the newest `max_ids` ids, for the run file -
        /// a restarted receiver keeps its per-source position and does
        /// not re-deliver recent events. Held events are not persisted.
        Json_de stateJson (const size_t max_ids) const;
        void restoreState (const Json_de& j, const int64_t now_mono);

    private:
        void noteSeen (const std::string& id, const int64_t now_mono,
                       const int64_t keep_ms);
        void evictIdCache (const int64_t now_mono);
        void release (const std::string& src, std::vector<Due>& out,
                      const bool whole);

        struct Seen { int64_t expiration_mono_ms; uint64_t cache_serial; };
        struct RingEnt { std::string event_id; uint64_t cache_serial; };
        /// insertion-ordered ring; an entry whose serial no longer
        /// matches m_seen_ids (forgotten / re-noted) is skipped on
        /// eviction
        std::deque<RingEnt>               m_id_cache_ring;
        std::map<std::string, Seen>       m_seen_ids;
        uint64_t                          m_cache_serial = 0;

        /// ordering is per (src, run): a run change resets next_seq and
        /// drops that source's held buffer (dead events of a dead run)
        struct SrcState { int64_t next_sequence = 1; std::string run_id; };
        std::map<std::string, SrcState>   m_source_states;

        struct Held { SvEvEnvelope envelope; int64_t received_mono_ms; };
        std::map<std::string, std::list<Held>> m_held_events;
        /// sources whose hold buffer overflowed - flushed by popDue now
        std::set<std::string>             m_forced_sources;
};

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_DEDUPE_H_
