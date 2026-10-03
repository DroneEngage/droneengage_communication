#ifndef EV_BUS_H_
#define EV_BUS_H_

/**
 * @file ev_bus.hpp
 * @brief P4A-04: CEventBus - the 1090 fleet event transport.
 *
 * Owns the envelope build/parse (ev_envelope), the dedupe + per-source
 * ordering state (ev_dedupe), the pre-START buffer, and the gap sweep.
 * The supervisor wires:
 *   send_msg(msg)          -> BMSG_sendMsgToModule 1090 -> _GD_
 *   deliver(envelope)      -> the onExternalEvent path
 *   journal(kind, ...)     -> journal_push (BUS_OUT/BUS_IN/BUS_DROP/
 *                             BUS_GAP)
 *   context()              -> {active, op, op_hash, run, src, role,
 *                             event_ttl, started} so the bus needs no
 *                             supervisor/package knowledge
 *   persist_seq()          -> synchronous run-state write; publish()
 *                             calls it after taking a seq and before
 *                             sending, so a crash never reuses a seq
 * and calls publish() on emits, onWire(jMsg, path) from the 1090 parser
 * branch, onStart() on run start, syncContext() whenever context may
 * have changed, and onTick() from the heartbeat.
 *
 * publish() returns the built wire message so callers that have no
 * transport wired (unit tests) can inspect it.
 */

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
#include <set>

#include "ev_ack.hpp"
#include "ev_dedupe.hpp"
#include "ev_delivery.hpp"
#include "ev_envelope.hpp"
#include "ev_routing.hpp"

namespace de
{
namespace mission_supervisor
{
namespace bus
{

struct EvBusContext
{
    bool        fleet_active = false; // a fleet (schema 2.2) package is up
    std::string operation_name;     // pkg.op  (journal context)
    std::string operation_hash;      // pkg op_hash (P4A-02)
    std::string run_id;             // core run id
    std::string self_party_id;      // own party id (the wire "sd")
    std::string role;               // own op role
    bool        run_started = false; // m_started (pre-START buffering)
    /// P4A-07: the full roster sender runs at sv_roster_hz and covers
    /// presence - the minimal 5 s beacon stays silent while it is on
    bool        presence_covered = false;
    std::map<std::string, int64_t> event_ttl_s;
    /// P4F-03: the package's sticky event names (fleet.event_sticky,
    /// target-declared included) - the receiver trusts ITS OWN list, not
    /// the sender's "st" flag; names absent here are normal events even
    /// when the wire says st:1
    std::set<std::string> sticky_events;
    /// P4A-09: the PREPARE binding's parties (incl. self); empty = no
    /// binding. A relayed fact is accepted only for a bound `src`.
    std::set<std::string> bound_parties;
};

class CEventBus
{
    public:
        std::function<void (const Json_de& msg)>     send_msg;
        std::function<void (const SvEvEnvelope&)>    deliver;
        std::function<void (const std::string& kind,
                            const Json_de& fields)>  journal;
        std::function<EvBusContext ()>               context;
        std::function<void ()>                       persist_seq;
        /// steady-clock override (tests inject a fake; default = real
        /// steady_clock ms)
        std::function<int64_t ()>                    now_mono;
        /// P4A-05: an UNDELIVERED event also warns the GCS (the
        /// supervisor maps this to 1087 err + a notification)
        std::function<void (const std::string& text)> notify;
        /// P4A-05: kernel boot_id for the persisted pending table - a
        /// reboot means the saved monotonic ages are meaningless
        std::function<std::string ()>                boot_id;
        /// P4A-07: fleet ms for the envelope "t" (0 = no fleet time -
        /// the supervisor returns 0 while the clock's tq is 0)
        std::function<int64_t ()>                    now_fleet_ms;
        /// P4F-03: the fact-store dedupe check (the supervisor's held
        /// facts; sticky ids outlive the 30-min id cache). Without it
        /// sticky dedupe falls back to the id cache.
        std::function<bool (const std::string& id)>  fact_known;

        CEventBus ();

        /// fleet enabled by context; false -> supervisor keeps the
        /// legacy Sync_EventFire path
        bool isActive () const;

        /// emit `name`/`payload` (target optional) as a 1090 envelope;
        /// persists the seq via flush hooks and delivers locally once.
        /// Returns the wire message ({} when inactive).
        Json_de publish (const std::string& name, const Json_de& payload,
                         const std::string& target = "");

        /// a wire message {ms,sd} received on transport `path` ("srv"
        /// today; a later link adds a value, not a branch). Validate
        /// order: parse -> op hash -> sd identity -> run/pre-START ->
        /// ttl -> dedupe -> ordering. The identity check runs before the
        /// pre-START buffer so a buffered event is already authenticated.
        /// P4A-05: an accepted, duplicate or expired envelope with
        /// "ack":true queues its id for a 1091 back to `src`; "other
        /// operation/run" drops are never acked.
        void onWire (const Json_de& jMsg, const std::string& path = "srv");

        /// P4A-05: a 1091 ack batch {v,run,ids,from} off the wire -
        /// resolves pending parties in the delivery tracker. `sd` must
        /// equal "from" when the transport stamped a sender.
        void onAck (const Json_de& ms, const std::string& sd,
                    const std::string& path = "srv");

        /// P4A-05: a 1092 presence beacon {v,op,oh,run,src,role} off the
        /// wire - a unit of this operation joins the learned recipients
        /// of its run and counts as heard (catch-up trigger). P4A-07
        /// grows the beacon into the full roster entry.
        void onRoster (const Json_de& ms, const std::string& sd);

        /// P4A-05: a peer is reachable again (roster P4A-07 back edge) -
        /// resend every unexpired event it has not acked, oldest first,
        /// AND join it to the live events of the run published while it
        /// was lost (those skipped it at publish)
        void onPartyBack (const std::string& party);

        /// P4A-07: the "heard again after silence" threshold follows the
        /// roster rate (default CEvDelivery::EV_BACK_SILENCE_MS)
        void setBackSilenceMs (const int64_t ms)
        { if (ms > 0) m_back_silence_ms = ms; }

        /// START committed: deliver still-valid buffered events for
        /// this run, drop the rest.
        void onStart ();

        /// heartbeat (~100ms): sweep due gap buffers, flush due ack
        /// batches, run the retry/catch-up schedule, send the 1092
        /// presence beacon (every EV_BEACON_MS of broadcast silence).
        void onTick ();

        /// refresh cached context + idempotent seq persist
        void syncContext ();

        /// CLEAR / new package / fleet-less package: flush state
        void reset ();

        /// P4F-03: a bound party was removed - it owes no pending event
        void onPartyRemoved (const std::string& party);

        /// P4F-03: send a sys.* envelope to one party (sys.facts.req /
        /// sys.facts.done): not a fact, never acked, untracked, and not
        /// delivered locally. Returns the wire message.
        Json_de sendSys (const std::string& name, const Json_de& payload,
                         const std::string& to);

        /// P4F-03: replay a held fact to `to`: the original id/src/fq/p/t
        /// with "rl" = self and st:1. Untracked - the requester re-asks
        /// when its coverage still differs.
        Json_de sendFactReplay (const SvEvEnvelope& fact,
                                const std::string& to);
        /// CLEAR: drop the per-run sequence too (a fresh package starts
        /// seq at 1 again)
        void resetAll ();

        // persisted per-run sequence (sv run_state "bus_seq")
        void            setBusSeq (const int64_t s);
        /// P4F-03: per-(src,run) fact sequence (bus block "fq")
        void            setFactSeq (const int64_t s) { m_fact_sequence = s; }
        int64_t         factSeq () const { return m_fact_sequence; }
        /// receiver state for the run file: per-source ordering + recent
        /// ids, so a restarted unit neither holds every peer's next event
        /// as a false gap nor re-delivers what it already delivered
        Json_de         stateJson () const;
        void            restoreState (const Json_de& j);
        int64_t         busSeq () const;
        void            markDirty ();
        bool            consumeDirty ();

        // 1087 "bus" status counters
        int64_t m_events_out = 0;
        int64_t m_events_in  = 0;
        int64_t m_duplicates = 0;
        int64_t m_drops      = 0;
        int64_t m_gaps       = 0;
        /// received envelopes per transport path (1087 "via")
        std::map<std::string, int64_t> m_received_via;

        // P4A-05 delivery status (the 1087 "bus" block)
        int64_t pendingEvents () const   { return m_delivery_tracker.pendingEvents(); }
        int64_t undeliveredTotal () const { return m_delivery_tracker.undeliveredTotal(); }
        int64_t avgDeliveryMs () const   { return m_delivery_tracker.avgDeliveryMs(); }
        Json_de undeliveredJson () const { return m_delivery_tracker.undeliveredJson(); }

        /// P4A-05: extra recipient sources (the P4A-09 PREPARE binding
        /// plugs in here; the learned set is always registered)
        void addRecipients (IEvRecipients* r) { m_recipient_sources.push_back(r); }

    private:
        static constexpr int64_t DROP_LOG_MIN_MS = 1000; // <=1 line/s
                                                         // per reason
        static constexpr size_t  STATE_IDS_MAX = 256;    // ids persisted
        /// P4A-05: 1092 presence beacon period - slow on purpose (DE
        /// links are thin); a broadcast 1090 of ours resets the timer
        /// since it announces us to every peer just the same
        static constexpr int64_t EV_BEACON_MS  = 5000;

        /// the receive clock (now_mono override or real steady ms)
        int64_t now () const;
        /// drop + journal (rate limited per reason)
        void drop (const char* reason, const Json_de& extra,
                   const EvBusContext& ctx);
        void deliverEnv (const SvEvEnvelope& e, const int64_t rx_mono);
        /// ingest an accepted envelope and deliver whatever it releases
        void ingestAndDeliver (const SvEvEnvelope& e, const int64_t now_ms,
                               const EvBusContext& ctx);
        /// deliver released held events (TTL re-checked; an expired one
        /// is dropped and forgotten so a resend may still land)
        void deliverReleased (std::vector<CEvDedupe::Due>& due,
                              const int64_t now_ms, const EvBusContext& ctx);
        void flushPreStart (const EvBusContext& ctx,
                            const int64_t now_mono);
        /// P4A-05: queue an ack for `e` when it asked for one (never for
        /// our own echo - the ack would target ourselves)
        void noteAck (const SvEvEnvelope& e, const int64_t now_mono,
                      const EvBusContext& ctx);
        /// P4A-05: flush due ack batches as 1091 wire messages
        void flushAcks (const int64_t now_mono, const EvBusContext& ctx);
        /// P4A-05: expected recipients of `run` = union of the
        /// registered sources, minus self, minus roster-lost parties
        std::set<std::string> expectedFor (const std::string& run,
                                           const EvBusContext& ctx) const;
        /// P4A-05: run the retry/catch-up schedule - one wire message
        /// per missing party per due event (tg = party)
        void sendRetries (const int64_t now_mono);
        /// P4A-05: an authenticated peer of `run`: a new (peer, run)
        /// joins the live events of that run (late joiner)
        void learnPeer (const std::string& party, const std::string& oh,
                        const std::string& run, const int64_t now_mono,
                        const EvBusContext& ctx);
        /// P4A-05: any authenticated traffic from `party`; heard again
        /// after EV_BACK_SILENCE_MS while it owes acks -> catch-up
        void heard (const std::string& party, const int64_t now_mono);
        /// P4A-05: the 1092 presence beacon (EV_BEACON_MS)
        void sendBeacon (const int64_t now_mono, const EvBusContext& ctx);

        CEvDedupe   m_dedupe_store;
        CEvDelivery m_delivery_tracker;
        CEvAckOut   m_ack_sender;
        CEvLearnedRecipients m_learned_recipients;
        /// consulted by expectedFor in registration order; the learned
        /// set is always in it (fallback), the PREPARE binding joins in
        /// P4A-09
        std::vector<IEvRecipients*> m_recipient_sources;
        /// P4A-05: last authenticated traffic per party (back detection)
        std::map<std::string, int64_t> m_last_heard_mono_ms;
        int64_t m_back_silence_ms = CEvDelivery::EV_BACK_SILENCE_MS;
        int64_t m_last_beacon_mono_ms = 0;
        bool    m_beacon_sent = false;

        struct PreStart { SvEvEnvelope envelope; int64_t received_mono_ms; };
        std::deque<PreStart> m_pre_start_events;

        int64_t     m_event_sequence = 0; // per-run seq, persisted
        int64_t     m_fact_sequence  = 0; // P4F-03: per-run fact seq (fq)
        bool        m_state_dirty    = false;

        EvBusContext m_bus_context;     // last synced context
        std::map<std::string, int64_t> m_last_drop_mono_ms;
};

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_BUS_H_
