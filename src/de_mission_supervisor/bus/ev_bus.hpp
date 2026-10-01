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
#include "ev_dedupe.hpp"
#include "ev_envelope.hpp"

namespace de
{
namespace mission_supervisor
{
namespace bus
{

struct EvBusContext
{
    bool        active  = false;    // a fleet (schema 2.2) package is up
    std::string op;                 // pkg.op  (journal context)
    std::string op_hash;            // pkg.op_hash (P4A-02)
    std::string run;                // core run id
    std::string src;                // own party id (the wire "sd")
    std::string role;               // own op role
    bool        started = false;    // m_started (pre-START buffering)
    std::map<std::string, int64_t> event_ttl;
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
        void onWire (const Json_de& jMsg, const std::string& path = "srv");

        /// START committed: deliver still-valid buffered events for
        /// this run, drop the rest.
        void onStart ();

        /// heartbeat (~100ms): sweep due gap buffers.
        void onTick ();

        /// refresh cached context + idempotent seq persist
        void syncContext ();

        /// CLEAR / new package / fleet-less package: flush state
        void reset ();

        /// CLEAR: drop the per-run sequence too (a fresh package starts
        /// seq at 1 again)
        void resetAll ();

        // persisted per-run sequence (sv run_state "bus_seq")
        void            setBusSeq (const int64_t s);
        /// receiver state for the run file: per-source ordering + recent
        /// ids, so a restarted unit neither holds every peer's next event
        /// as a false gap nor re-delivers what it already delivered
        Json_de         stateJson () const;
        void            restoreState (const Json_de& j);
        int64_t         busSeq () const;
        void            markDirty ();
        bool            consumeDirty ();

        // 1087 "bus" status counters
        int64_t m_out  = 0;
        int64_t m_in   = 0;
        int64_t m_dup  = 0;
        int64_t m_drop = 0;
        int64_t m_gap  = 0;
        /// received envelopes per transport path (1087 "via")
        std::map<std::string, int64_t> m_via;

    private:
        static constexpr int64_t DROP_LOG_MIN_MS = 1000; // <=1 line/s
                                                         // per reason
        static constexpr size_t  STATE_IDS_MAX = 256;    // ids persisted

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

        CEvDedupe   m_dedupe;

        struct PreStart { SvEvEnvelope env; int64_t rx_mono; };
        std::deque<PreStart> m_pre_start;

        int64_t     m_bus_seq   = 0;    // per-run seq, persisted
        bool        m_dirty     = false;

        EvBusContext m_ctx;             // last synced context
        std::map<std::string, int64_t> m_drop_last;
};

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_BUS_H_
