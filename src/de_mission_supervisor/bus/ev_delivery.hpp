#ifndef EV_DELIVERY_H_
#define EV_DELIVERY_H_

/**
 * @file ev_delivery.hpp
 * @brief P4A-05: sender-side reliability for the 1090 bus - pending
 * recipient sets, backoff retries, age-based TTL, catch-up.
 *
 * Pure bookkeeping - no sockets, no globals, no threads. The caller
 * (CEventBus) feeds it published envelopes, 1091 acks and a monotonic
 * clock; poll() hands back the retransmits due now and on_report()
 * produces the journal outcomes (DELIVERED / UNDELIVERED /
 * NO_RECIPIENTS).
 *
 * Retry cadence per event: 1 s, 2 s, 4 s, 8 s, then every 10 s, to each
 * still-missing party individually (tg = party), until pending is empty
 * (DELIVERED) or age >= ttl (UNDELIVERED). TTL is age on the sender's
 * own monotonic clock (CLOCK.md T1) - no wall clock anywhere.
 *
 * Catch-up: a party that comes back (roster P4A-07; until then the bus
 * calls it when a party is heard again after EV_BACK_SILENCE_MS of
 * silence) is resent every unexpired event it has not acked, oldest
 * first, paced at EV_CATCHUP_MS per party. An event sent less than
 * EV_ACK_GRACE_MS ago is skipped - its ack may still sit in the
 * receiver's 200 ms batch.
 *
 * Late joiners: a recipient learned after the publish joins every live
 * event of its run it has not acked (join()); the event's next retry
 * moves to EV_ACK_GRACE_MS out, so an ack already on its way cancels
 * the copy and the joiner never waits for the 10 s retry tail. An event
 * stays live until its TTL even when every known party acked, so a
 * party learned later still gets it; an event that never had a
 * recipient ends with a NO_RECIPIENTS report at its TTL (kept out of
 * the delivered stats).
 *
 * Memory bound: at most EV_TRACK_MAX events are tracked; the oldest
 * fully-acked ones are forgotten first, then finished ones; an event
 * with a missing party inside its TTL is never forgotten - a table full
 * of them journals an error via on_table_full.
 *
 * Persistence rides the P2-11 run file ("bus"."dlv"): events carry
 * their age at save + the save-time mono; same boot_id restores them
 * as age + (mono_now - mono_saved) and restaggers resends at 1/s; a new
 * boot means the elapsed time is unknown - every event is reported
 * UNDELIVERED (why "reboot") and dropped.
 *
 * P4F-03 sticky facts (env.st == 1): a fact never TTL-expires and never
 * reports UNDELIVERED "ttl"/"reboot" - it is retried on the same
 * 1/2/4/8/10 s cadence until every expected party acked; after
 * EV_FACT_SLOW_MS without a new ack the interval grows to
 * EV_FACT_TAIL_MS. A fact stops only at run end (reset) or when the
 * party leaves the binding (removeParty). Parties the roster marks lost
 * are skipped at send time (is_lost); "back" catch-up covers them.
 * Restored across a new boot a fact keeps its pending set and restarts
 * the retry schedule (its persisted fq survives on the envelope).
 */

#include <cstdint>
#include <deque>
#include <functional>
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

/// who a fleet event must reach - plug-in point for the PREPARE binding
/// (P4A-09) and the roster's lost/back view (P4A-07)
class IEvRecipients
{
    public:
        virtual ~IEvRecipients () = default;
        /// add the expected recipients of `run` to `out` (excluding self
        /// - the bus filters); implementations union, not replace
        virtual void expected (const std::string& run,
                               std::set<std::string>& out) const = 0;
        /// a party the roster considers lost - skipped until it is back
        virtual bool lost (const std::string& party) const
        { (void) party; return false; }
};

/// the fallback recipient set: parties observed sending 1090/1092 (or
/// acking with 1091) for this operation - the bus feeds note() from
/// authenticated traffic
class CEvLearnedRecipients : public IEvRecipients
{
    public:
        /// remember the (op, run) a peer last spoke for; true when this
        /// is a new (peer, run) association - the caller joins the peer
        /// to the live events of that run
        bool note (const std::string& src, const std::string& oh,
                   const std::string& run);
        /// P4F-03: `party` was authenticated on this run (relay check
        /// when no binding exists)
        bool has (const std::string& party, const std::string& run) const
        {
            const auto it = m_peers.find(party);
            return it != m_peers.end() && it->second.run_id == run;
        }
        void clear () { m_peers.clear(); }
        void expected (const std::string& run,
                       std::set<std::string>& out) const override;
    private:
        struct Seen { std::string operation_hash; std::string run_id; };
        std::map<std::string, Seen> m_peers;
};

/// a single retransmission poll() hands out
struct EvSend
{
    SvEvEnvelope envelope;      // age refreshed to the poll time
    std::string    target_party; // tg = this party
    /// sender mono at which the event's age was 0 - the session
    /// queue's deferred finalize restamps it when the copy actually
    /// leaves (TASK-07)
    int64_t        created_mono_ms = 0;
};

/// a delivery outcome - the bus journals it
struct EvDeliveryReport
{
    std::string              id;
    std::string              name;
    bool                     delivered = false;  // DELIVERED / UNDELIVERED
    std::vector<std::string> missing;            // UNDELIVERED: the parties
    int64_t                  latency_ms = 0;     // DELIVERED: publish->all-acked
    const char*              why = "";           // UNDELIVERED: ttl|reboot|reset
    /// TTL reached and nobody was ever expected - neither delivered nor
    /// undelivered (journal NO_RECIPIENTS, kept out of the stats)
    bool                     no_recipients = false;
    /// DELIVERED again after a late joiner re-opened the event (the
    /// stats count the first DELIVERED only)
    bool                     late = false;
};

class CEvDelivery
{
    public:
        /// inter-retry gaps: 1 s, 2 s, 4 s, 8 s, then every EV_RETRY_TAIL_MS
        static constexpr int64_t EV_RETRY_SCHEDULE_MS[4] = {1000, 2000,
                                                            4000, 8000};
        static constexpr int64_t EV_RETRY_TAIL_MS    = 10000;
        static constexpr size_t  EV_TRACK_MAX        = 256;
        static constexpr int64_t EV_CATCHUP_MS       = 200;   // max 5/s/party
        static constexpr int64_t EV_RESTORE_DRIP_MS  = 1000;  // 1 event/s
        /// a copy sent this recently may have its ack still batched at
        /// the receiver (200 ms window + transit) - no catch-up for it
        static constexpr int64_t EV_ACK_GRACE_MS     = 500;
        /// silence after which a party heard again counts as "back":
        /// more than two missed 5 s presence beacons (CEventBus)
        static constexpr int64_t EV_BACK_SILENCE_MS  = 12000;
        /// P4F-03: after 5 min without a new ack a sticky event's retry
        /// interval grows to EV_FACT_TAIL_MS
        static constexpr int64_t EV_FACT_SLOW_MS   = 300000;
        static constexpr int64_t EV_FACT_TAIL_MS   = 30000;

        std::function<void (const EvDeliveryReport&)> on_report;
        /// the table is full of still-live undelivered events - journal
        std::function<void ()>                        on_table_full;
        /// P4F-03: roster-lost check - sticky retries skip lost parties
        /// (set by the bus from its recipients sources)
        std::function<bool (const std::string&)>      is_lost;

        /// a published event starts tracking; an empty `expected` keeps
        /// it open for late joiners until its TTL. now_mono = sender
        /// steady ms. A repeated id is ignored.
        void track (const SvEvEnvelope& e,
                    const std::set<std::string>& expected,
                    const int64_t now_mono);

        /// a 1091 batch from `from`: resolves pending parties; a report
        /// fires when a tracked event's pending set empties
        void ack (const std::string& from,
                  const std::vector<std::string>& ids,
                  const int64_t now_mono);

        /// retransmits due now: per event past its schedule one EvSend
        /// per missing party, then catch-up sends paced at EV_CATCHUP_MS
        std::vector<EvSend> poll (const int64_t now_mono);

        /// party is reachable again - resend every unexpired event it
        /// has not acked, oldest first, EV_CATCHUP_MS apart per party
        void partyBack (const std::string& party, const int64_t now_mono);

        /// a recipient of `run` learned after the publish: it joins every
        /// live event of that run it has not acked; the event's next
        /// retry is rescheduled EV_ACK_GRACE_MS out. Returns the count.
        size_t join (const std::string& party, const std::string& run,
                     const int64_t now_mono);

        /// P4F-03: the party left the binding - it owes nothing any more;
        /// an event whose pending set drains this way reports DELIVERED
        void removeParty (const std::string& party, const int64_t now_mono);

        /// the party set currently missing for `id` (status/tests)
        std::set<std::string> pendingOf (const std::string& id) const;
        bool isPendingFor (const std::string& party) const;
        size_t trackedCount () const { return m_tracked_events_by_id.size(); }
        size_t orderCount () const   { return m_event_order.size(); }

        /// drop everything; pending events report UNDELIVERED "reset"
        void reset (const int64_t now_mono);

        /// run-file "dlv" block: {mono, boot(set by caller), ev:[...]}
        Json_de stateJson (const int64_t now_mono) const;
        /// same_boot false -> every entry reports UNDELIVERED "reboot";
        /// restored events resend staggered EV_RESTORE_DRIP_MS apart
        void restoreState (const Json_de& dlv, const int64_t now_mono,
                           const bool same_boot);

        // 1087 "bus" status
        int64_t pendingEvents () const;      // tracked, still missing acks
        int64_t undeliveredTotal () const { return m_undelivered_count; }
        int64_t avgDeliveryMs () const;
        /// recent UNDELIVERED detail for the GCS panel (newest last)
        Json_de undeliveredJson () const;

    private:
        struct Tracked
        {
            SvEvEnvelope           envelope;
            /// mono time at which the event's age was 0: for a fresh
            /// publish = now (age 0); restored = now - carried age
            int64_t                created_mono_ms = 0;
            std::set<std::string>  pending_recipients;
            /// parties that acked (a late join never re-adds them)
            std::set<std::string>  acked_recipients;
            int64_t                next_retry_mono_ms = 0;
            int                    retry_index = 0;
            /// last publish/retry send - catch-up skips a fresh copy
            int64_t                last_send_mono_ms = 0;
            /// final: TTL/reset/reboot outcome fired, no more sends
            bool                   report_completed = false;
            /// first DELIVERED reported (the stats count it once)
            bool                   delivered_reported = false;
            /// ever had a party to wait for (NO_RECIPIENTS otherwise)
            bool                   had_recipients = false;
            /// P4F-03: a sticky fact - no TTL expiry, survives reboot,
            /// 30 s retry tail after EV_FACT_SLOW_MS without a new ack
            bool                   is_sticky_fact = false;
            /// the last ack that shrank pending (drives the fact tail)
            int64_t                last_ack_mono_ms = 0;
        };

        int64_t retryGap (const int idx) const;
        /// the due gap for this entry now (facts slow to the 30 s tail)
        int64_t retryGapFor (const Tracked& t, const int64_t now_mono) const;
        void report (Tracked& t, const bool delivered, const char* why,
                     const int64_t now_mono);
        /// pending just emptied: DELIVERED (late on a re-opened event)
        void reportDrained (Tracked& t, const int64_t now_mono);
        /// at TTL: UNDELIVERED / NO_RECIPIENTS / quiet finish
        void finish (Tracked& t, const int64_t now_mono);
        /// the event may be (re)sent to `party` by catch-up now
        bool catchupWanted (const Tracked& t, const std::string& party,
                            const int64_t now_mono) const;
        bool evictOne ();          // oldest acked, else oldest finished
        int64_t ageOf (const Tracked& t, const int64_t now_mono) const;
        bool expired (const Tracked& t, const int64_t now_mono) const;

        std::map<std::string, Tracked> m_tracked_events_by_id;
        std::deque<std::string>        m_event_order; // insertion order
                                                    // (evict)

        /// party -> event ids queued for catch-up, oldest first
        std::map<std::string, std::deque<std::string>> m_catchup_event_ids;
        std::map<std::string, int64_t>                 m_last_catchup_mono_ms;

        int64_t m_delivered_count   = 0;
        int64_t m_undelivered_count = 0;
        int64_t m_delivery_latency_sum_ms = 0;

        static constexpr size_t UNDEL_KEEP = 16;
        std::deque<EvDeliveryReport>   m_recent_undelivered_reports;
};

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_DELIVERY_H_
