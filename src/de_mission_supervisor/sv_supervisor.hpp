#ifndef SV_SUPERVISOR_H_
#define SV_SUPERVISOR_H_

/**
 * @file sv_supervisor.hpp
 * @brief CSupervisor - the mission-supervisor IO shell (TASK-P2-03/05).
 *
 * Owns the pure CSupervisorCore plus everything the core must not touch:
 * sockets (nav adapter actions, GCS status/journal/error), the package
 * file, module-command dispatch, the event bus and a 10 Hz tick thread.
 *
 * Engine selection: v2 is active while a package is loaded (any state
 * after NO_PACKAGE) or a NavLoad is in flight. With no package, DE does
 * not own a mission: the FC flies what an outside tool wrote to it.
 *
 * Threading (TASK-P2-05): one std::recursive_mutex guards the core and
 * the run state. Every public input follows the same pattern:
 *   { lock; cmds = m_core.onX(...); } execCommands(cmds);
 * Commands execute AFTER the lock is released, because execution calls
 * back into de_comm (module forwarding, GCS send) and may recursively
 * feed the core again (EMIT_EVENT -> onEvent). journalAppend re-locks
 * briefly on its own.
 */

#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>

#include "sv_types.hpp"
#include "sv_roster_rate.hpp"
#include "sv_journal_store.hpp"
#include "sv_package_file.hpp"
#include "sv_commands.hpp"
#include "sv_core.hpp"
#include "sv_sep.hpp"
#include "sv_sensor_lane.hpp"
#include "sv_action_bridge.hpp"
#include "sv_action_dispatch.hpp"
#include "bus/ev_bus.hpp"
#include "bus/ev_clock.hpp"
#include "bus/ev_facts.hpp"
#include "bus/ev_roster.hpp"
#include "bus/ev_routing.hpp"
#include "world/wm_model.hpp"
#include "alloc/sv_alloc.hpp"
#include "alloc/sv_takeover.hpp"
#include "approval/sv_approval.hpp"
#include "launch/sv_launch_grant.hpp"
#include "launch/sv_launch_decide.hpp"

namespace de
{
namespace mission_supervisor
{

/**
 * @brief P4A-10: the roster/binding view a gate's {event, from, n}
 *  terms consult. The deploy binding while the op has one (a bound but
 *  never-heard peer still counts), else the roster's known peers plus
 *  this unit. Bound once in init; the core and the sensor lane read it
 *  only under m_lock.
 */
class CSvGatePeers final : public ISvGatePeers
{
    public:
        const std::map<std::string, std::string>* party_roles = nullptr;
        const bus::CEvRoster* roster = nullptr;
        const CSupervisorCore* core = nullptr;  // package().role = our role
        std::string self_party_id;

        std::vector<std::string> partiesOfRole (
            const std::string& role) const override;
        bool lost (const std::string& party) const override
        { return roster != nullptr && roster->lost(party); }
        std::string selfParty () const override { return self_party_id; }
};


class CSupervisor;

/**
 * @brief P4B-04: the instantiation-ctx provider the nav core and the
 *  sensor lane share (X3) - answers the world-model target entry and
 *  the vehicle snapshot out of the supervisor's locked state. Read only
 *  under m_lock.
 */
class CSvInstCtx final : public ISvInstCtx
{
    public:
        const CSupervisor* owner = nullptr;
        Json_de svInstTargetJson (const std::string& tid) const override;
        Json_de svInstSelfJson () const override;
        /// P4B-07: ctx.peers - the roster snapshot the climb-first
        /// transit's SEP_NEAR_AT_CLIMB check reads
        Json_de svInstPeersJson () const override;
};


/**
 * @brief MP-0217: the world-model view a sensor TRACK step resolves
 *  against - answers a {target} selector with the confirmed member
 *  detection's (party, trk, cam), and the direct {trk}/{cls} selectors
 *  as a local lock on this unit. Read only under m_lock.
 */
class CSvTrackResolver final : public ISvTrackResolver
{
    public:
        const CSupervisor* owner = nullptr;
        bool svResolveTrack (const SvSensorStep& step,
                             SvTrackLockTarget& out) const override;
};


class CSupervisor
{
        // P4B-04: the ctx provider reads the locked supervisor state
        friend class CSvInstCtx;
        // MP-0217: the track resolver reads the world model
        friend class CSvTrackResolver;
    public:
        static CSupervisor& getInstance()
        {
            static CSupervisor instance;
            return instance;
        }

        CSupervisor(CSupervisor const&)         = delete;
        void operator=(CSupervisor const&)      = delete;

    public:

        /// config-dependent init; call once after config is loaded
        void init ();
        void uninit ();

        // ------------------------------------------------ engine query

        /// a v2 package is loaded (any state) or a NavLoad is in flight
        bool isV2 () const;
        /// v2 engine is RUNNING or PAUSED
        bool isV2Running () const;
        /// a 1085 upload was accepted and its NavLoad is awaiting result
        bool isV2Loading () const;

        // ------------------------------------------------ inputs

        /// GCS 1085 DE_Package_Upload (ms payload)
        void onPackageUpload (const Json_de& cmd);
        /// GCS 1086 DE_Supervisor_Action (ms payload)
        void onSupervisorAction (const std::string& sender, const Json_de& cmd);
        /// intermodule 6541 NAV_ADAPTER_STATUS (ms payload)
        void onNavStatus (const Json_de& ms);
        /// P3-03: intermodule 6544 CAPABILITY_RESULT {id,ok,err,data}
        void onCapabilityResult (const std::string& module_id, const Json_de& ms);
        /// P3-03: intermodule 6545 MODULE_STATE {ns,s,full} - journals
        ///  changes on required namespaces (<= 1 line/s/key)
        void onModuleState (const std::string& module_id, const Json_de& ms);
        /// Sync_EventFire while v2 active (name already mapped to latch form)
        void onExternalEvent (const std::string& d, const Json_de& payload,
                              const std::string& src);
        /// P4A-04: a 1090 DE_EVENT off the comm server. ms is the wire
        /// "ms" envelope, sd the server-stamped sender party id - the
        /// bus validates/hash/run/sd/ttl/dedupe/order, then delivers.
        void onFleetEvent (const Json_de& ms, const std::string& sd);
        /// P4A-05: a 1091 DE_EVENT_ACK batch {v,run,ids,from} - resolves
        /// pending retries in the bus delivery tracker
        void onFleetEventAck (const Json_de& ms, const std::string& sd);
        /// P4A-05: a 1092 roster/presence beacon - feeds the bus's
        /// learned recipients and, P4A-07, the roster table (peer
        /// stale/lost/back, sys.peer_* events)
        void onFleetRoster (const Json_de& ms, const std::string& sd);
        /// P4A-08: a 1093 DE_WORLD operator-decision batch
        /// {v,run,ops:[{o:"state",tid,st,t,by}]} - the permission gate
        /// (WP_CONTROL, GCS only) already ran in the parser
        void onWorldDecision (const Json_de& ms, const std::string& sd);
        /// P4A-09: a 1094 DE_OP_CONTROL - the two-phase fleet deploy
        /// (prepare/start/abort/status)
        void onOpControl (const std::string& sender, const Json_de& cmd);
        /// P4A-07 / CLOCK.md T2: the 9007 connected message's server ts
        /// (ms) - coarse fleet sync + the immediate 3-ping burst
        void onServerTimePush (const int64_t ts_ms);
        /// P4A-07: a 9005 pong: tx/rx steady ms + server ts ms + burst id
        void onServerPong (const int64_t tx_mono_ms, const int64_t ts_ms,
                           const int64_t burst_id);
        /// P4A-04: a module-bus Sync_EventFire (local modules + the
        /// in-process unit events). Feeds the lanes; a package-declared
        /// event on a fleet package is republished as a 1090 envelope
        /// with this unit as the source - the only inter-unit leg after
        /// GF-02. allow_fleet=false (an intermodule-only message) never
        /// leaves the unit.
        void onModuleEvent (const std::string& d, const Json_de& payload,
                            const std::string& sender,
                            const bool allow_fleet = true);
        /// P2-10: a DE geofence hit (1025) passed through the module bus
        void onGeofenceHit ();

        /**
         * @brief P2-12: a GCS connected or asked for this unit's ID - queue
         *  a status push (coalesced on the tick) so its Supervisor panel
         *  appears even when the engine is idle (READY/COMPLETED/...),
         *  where no heartbeat runs. Sent with no package too (eng
         *  reports it) - AN-0229: the deploy wizard binds only units
         *  that announced a supervisor.
         */
        void onGcsSeen ();

        /// TASK-07.1: the comm-server manager's congestion level (0-3)
        /// changed - rescales the roster send rate by
        /// sv_roster_congestion_scale and forces one roster so peers
        /// widen their stale/lost thresholds before the longer gap
        void onCongestionLevel (const int level);

        /// TASK-SU-06: unit-level journal lines written from outside the
        /// engine (position source transitions, static-location config
        /// warnings). Same sink and locking as journalAppend.
        void journalUnit (const std::string& line);

    private:
        /// {e:"fc_mission_changed"} - another GCS (Mission Planner) replaced
        /// the FC mission: FAULT a live v2 run, unload an idle package
        void onFcMissionChanged (const Json_de& ms);
        /// P2-05 start after the pre-start FC mission check passed
        void startRunNow (const std::string& sender, const std::string& mission,
                          const std::string& run_id);

    public:

        /**
         * @brief guard for messages arriving from the comm server, called
         *  BEFORE both CAndruavParser::parseCommand and the module
         *  forwarding in andruav_comm_server.cpp (both call sites).
         *
         *  true  = drop the message entirely (a 1046/1075 upload, v2 owns
         *          the mission, or the message is intermodule-only).
         *  false = let it through. Side effect: a GCS-sourced FC mission
         *          clear while a v2 package sits idle unloads the v2
         *          package first (NavUnload + delete the package file).
         */
        bool shouldBlockServerMessage (const int message_type,
                                       const std::string& sender,
                                       const Json_de& message = Json_de());

        /// 10 Hz tick body (also the thread entry)
        void onTick ();

    private:
        CSupervisor() = default;

        // -------- command execution (called WITHOUT the lock held)
        void execCommands (const std::vector<SvCommand>& cmds);
        void sendNavAction (const Json_de& ms);
        /// P4A-12: any intermodule "mt"/"ms" on the SV_MODULE_KEY envelope
        /// (the shared send behind sendNavAction + the fence installs)
        void sendModuleAction (const int message_type, const Json_de& ms);
        /// P4A-12: erase (1085 "e" / PREPARE) then install the package's
        /// fences through the v1 DE fence path - no-op on a static unit
        void installPackageFences (const SvPackage& pkg, const bool erase_fences);
        void dispatchActionRow (const SvCommand& c);
        /// SU-02: a sensor-lane DISPATCH_ACTION (row_index<0) - the same
        /// INVOKE/BRIDGE planning on a synthetic row carrying do+with
        void dispatchSensorAction (const SvCommand& c);
        /// the shared execute half of dispatchActionRow/SensorAction:
        /// INVOKE -> 6543 + tracker, BRIDGE -> legacy action, else warn
        void execDispatchPlan (const SvRow& row, const SvDispatchPlan& plan,
                               const std::string& action_id);
        /// MP-0217: a TRACK_LOCK/TRACK_UNLOCK command - self/empty party
        /// -> a local visual_tracker.* invoke (the cam pin resolves the
        /// visual_tracker_<cam_id> member); a remote observing party ->
        /// a unicast sys.track.* envelope whose receiver dispatches the
        /// same local invoke. The lock reports back into the lane
        /// (fire-and-forget like the legacy bridge); the unlock's result
        /// drives nothing.
        void dispatchTrackCommand (const SvCommand& c);
        /// P3-03: the Phase-2 bridge half of dispatchActionRow
        void dispatchLegacyAction (const SvRow& row, const SvActionDispatch& d,
                                   const std::string& action_id);
        void emitEvent (const SvCommand& c);
        /// P4A-04: the bus context the publish/validate paths consult
        /// (called with the lock held - reads core + package + party id)
        bus::EvBusContext busContextLocked () const;
        /// P4A-04: deliver an accepted envelope into the core + sensor
        /// lane (the shared event path; meta rides along)
        void deliverBusEvent (const bus::SvEvEnvelope& e);
        /// MP-0521: stamp this unit's position into a declared event
        /// whose payload schema carries pos:"geo" when the producer
        /// omitted it (caller holds m_lock; read-only otherwise)
        Json_de eventPayloadWithSelfPos (const std::string& name,
                                         const Json_de& payload);
        /// P4A-04: pop every envelope the bus queued for delivery and
        /// feed them (calls out of the core - runs WITHOUT the lock)
        void drainBus ();
        /// P4A-07: a local sys.* event (peer_lost/peer_back) enters the
        /// same path an accepted envelope takes - both lanes, src "self"
        std::vector<SvCommand> onLocalEvent (const std::string& name,
                                             const Json_de& payload,
                                             const int64_t now_ms);
        // -------- P4A-07: roster + fleet clock (lock held by callers)
        /// feed a wire 1092 into the roster + bus (learned recipients)
        void rosterNoteLocked (const Json_de& ms, const std::string& sd,
                               const int64_t now,
                               std::vector<SvCommand>& cmds);
        /// the periodic/burst roster send + peer state sweep
        void rosterTickLocked (const int64_t now,
                               std::vector<SvCommand>& cmds);
        /// build + queue this unit's 1092 roster entry
        void rosterSendLocked (const int64_t now,
                               const bus::EvBusContext& ctx);
        // -------- P4B-07: separation (lock held by callers)
        /// the roster peer snapshot [{party,pos,age_ms,is_static}] the
        /// monitor tick and ctx.peers share - LOST peers stay in the
        /// list (the pure filter drops them on age anyway)
        Json_de sepPeersJsonLocked (const int64_t now) const;
        /// the 1 Hz separation monitor: SEP_ALERT lines (<=1/peer/10 s),
        /// the 1087 "sep" field, the block_new horizon. No FC command.
        void sepTickLocked (const int64_t now);
        /// package/run end - the monitor's alert bookkeeping dies with it
        void sepResetLocked ();
        // -------- P4A-08: world model (lock held by callers)
        /// a delivered envelope whose declaration carries "target" is a
        /// detection: store + recompute + emit the diff events
        void wmIngestLocked (const bus::SvEvEnvelope& e,
                             const int64_t now,
                             std::vector<SvCommand>& cmds);
        /// recompute the target table, journal the diff lines
        /// (WM_CAP/WM_NEW/WM_UPDATE/WM_STATE) and queue sys.target_*
        void wmRecomputeLocked (const int64_t now,
                                std::vector<SvCommand>& cmds);
        /// P4B-08: the class policies from pkg.confirm + the veto clock
        /// (fleet form when tq>=1, local otherwise)
        void wmConfigurePoliciesLocked ();
        /// WM_DIVERGE bookkeeping: a peer roster "wm" differing for
        /// more than 10 s journals once per episode
        void wmDivergenceLocked (const int64_t now);
        /// P4A-11: our roster "ph" vs the alive-peers majority - a
        /// >10 s difference journals PHASE_DIVERGE once per episode
        /// (diagnostic only; it never alters the operation)
        void phaseDivergenceLocked (const int64_t now,
                                    const bus::EvBusContext& ctx);
        // -------- P4B-05: allocation (lock held by callers)
        /// bind the CSvAlloc hooks once at init (bus publish, ctx
        /// provider, journal, activation/withdrawal into the core)
        void allocBindHooks ();
        /// an ALLOC_BEGIN command reached the IO layer - bid once/aid
        void allocBeginLocked (const SvCommand& c,
                               std::vector<SvCommand>& out);
        /// a sys.alloc.* envelope accepted by the bus
        void allocEventLocked (const bus::SvEvEnvelope& e,
                               std::vector<SvCommand>& out);
        /// coordinator deadline + fallback + activation retries (tick)
        void allocTickLocked (std::vector<SvCommand>& out);
        // -------- P4B-06: sector progress + takeover (lock held by callers)
        /// bind the CSvTakeover hooks once at init (posture/fleet
        /// snapshots, template + lane geometry, publish, alloc states)
        void takeoverBindHooks ();
        /// drain + execute the takeover machine's deferred commands
        /// (bus publishes, journal lines, sector activate/withdraw)
        void takeoverRunLocked (std::vector<SvCommand>& out);
        /// emit held (rate-limited) sys.target_update once their window
        /// passed - with the target's current state
        void wmHeldUpdatesLocked (const int64_t now,
                                  std::vector<SvCommand>& cmds);
        // -------- P4B-09: approvals + controlled launch (lock held)
        /// an APPROVAL_REQ command - raise the request on m_approval
        /// (deduped), journal APPROVAL_REQ, mark the status dirty
        void approvalRaiseLocked (const SvCommand& c,
                                  std::vector<SvCommand>& out);
        /// an accepted sys.approval envelope {req, decision, by}
        void approvalEventLocked (const bus::SvEvEnvelope& e,
                                  const int64_t now,
                                  std::vector<SvCommand>& out);
        /// tick: veto grants + operator timeouts resolve here
        void approvalTickLocked (const int64_t now,
                                 std::vector<SvCommand>& out);
        /// the shared resolve - journals APPROVAL_OK/DENIED/TIMEOUT and
        /// re-enters the core continuation
        void approvalResolveLocked (const approval::SvApprovalResolution& r,
                                    const int64_t now,
                                    std::vector<SvCommand>& out);
        /// run end / package unload: pending requests die with it
        void approvalResetLocked ();
        /// NAV_LAUNCH - begin the controlled launch sequence:
        ///   upload(load-only, only when the segment is not on the FC)
        ///   -> preflight -> non-forced arm -> goto fc_seq (AUTO)
        /// Steps 1-3 ride their own IO nav ids; the final goto carries
        /// the core's nav_id so its result resolves the ACTIVATING wait.
        /// Called from execCommands WITHOUT the lock.
        void launchStart (const SvCommand& c);
        /// a launch step result owns its nav id - advance or abort
        /// (lock held); returns true when the id was the launch's; the
        /// next step's wire message comes back through `send` (sent by
        /// the caller after the lock)
        bool launchResultLocked (const int nav_id, const bool ok,
                                 const std::string& err, const int64_t now,
                                 std::vector<SvCommand>& out, Json_de& send);
        /// abort the pending launch: journal + report + the core's soft
        /// activation abort (never an arm path)
        void launchAbortLocked (const std::string& why, const int64_t now,
                                std::vector<SvCommand>& out);
        /// build the current stage's nav action into `send`
        /// (lock held; the caller sends it after the lock)
        void launchStepLocked (std::vector<SvCommand>& out, Json_de& send);
        // -------- P4F-05: the launch grant (callers hold m_lock)
        /// the store-transition funnel: journal lines, the {a:"grant"}
        /// ALL_GCS broadcast, status dirty + the grant file write
        void launchGrantApply (const SvGrantResult& r);
        /// {a:"authorize"} - the accept matrix against the bound
        /// run + package envelope (1094 handler)
        void opAuthorize (const std::string& sender, const Json_de& cmd);
        /// {a:"revoke_launch"} - void("revoked") / rejected unknown_grant
        void opRevokeLaunch (const std::string& sender, const Json_de& cmd);
        /// classify a launch request's trigger from its continuation
        /// (event src/rl/via + manual + binding + registry + world model)
        SvLaunchTrigger launchTriggerFor (const Json_de& cont) const;
        /// the party registry's is_gcs flag (registry only - never the
        /// payload)
        bool partyIsGcs (const std::string& party) const;
        /// the launch block for `status`/1087: {st,id8,left_s,uses_left,
        /// standby:{...},refused?}; null when the role has no envelope
        Json_de launchStatusBlock (const int64_t now) const;
        /// write de_launch_grant.json next to the run file (accept /
        /// void / use / every 60 s while valid); the file carries st so
        /// a void is still auditable - NONE removes it
        void persistLaunchGrant (const int64_t now);
        /// read it back after the package + binding restore (boot only)
        void restoreLaunchGrant (const int64_t now);
        /// the tick's grant work: expiry, the engine-edge voids
        /// (run_end/fault), the unattended window and the standby
        /// preflight schedule (its send comes back through `send`)
        void launchTickLocked (const int64_t now,
                               std::vector<SvCommand>& cmds,
                               Json_de& send);
        /// a standby-preflight result owns its nav id - updates the
        /// ready/reasons/age surface and journals on a change only
        /// (never forwarded to launchResultLocked or the core)
        bool standbyPreflightResult (const int nav_id, const bool ok,
                                     const Json_de& ms, const int64_t now);
        // -------- P4A-08 W8: cached digest + the append log
        /// the world-model log: one JSON record per line, next to the run
        /// file ({k:h,run} header, then d/o/x/t records)
        struct WmLogFlush
        {
            enum Mode { NONE, APPEND, REWRITE, REMOVE } mode = NONE;
            std::vector<std::string> lines;
        };
        std::string wmLogPath () const;
        /// 16-hex roster digest, recomputed only when the table changed
        const std::string& wmDigestLocked ();
        /// reset the model and start a fresh log on the next flush
        void wmResetLocked ();
        /// queue one log record (written by the tick, outside the lock)
        void wmLogLocked (const Json_de& rec);
        /// take the queued lines (+ reset / compaction decisions)
        WmLogFlush wmTakeLogLocked ();
        // -------- P4F-03: sticky facts - coverage, sync, serve
        /// 16-hex roster "fx" digest over the coverage text (sha256)
        const std::string& factDigestLocked ();
        /// FACT_DIVERGE bookkeeping - like WM_DIVERGE but on roster "fx"
        void factDivergenceLocked (const int64_t now);
        /// the requester side: pick a responder, send sys.facts.req;
        /// the responder side: drain the paced replay queue, then done
        void factSyncTickLocked (const int64_t now,
                                 const bus::EvBusContext& ctx);
        /// an accepted sys.facts.req: queue the replays for its sender
        void factServeRequestLocked (const bus::SvEvEnvelope& e,
                                     const int64_t now);
        /// rebuild the replay index from the evidence store + the world
        /// model after a run-state restore
        void factsRebuildLocked ();
        /// run end / package unload: drop the index, the sync state and
        /// the divergence bookkeeping
        void factsResetLocked ();
        /// a detection by id - live table first, then the tombstones
        /// (a capped-out detection still serves its replay copy)
        const world::WmDetection* wmDetection (const std::string& id) const;
        /// the replay envelope for a held detection (WM owns payloads)
        bus::SvEvEnvelope factEnvelopeFor (const world::WmDetection& d,
                                     const bus::EvBusContext& ctx) const;
        /// the replay envelope for a held non-detection fact
        bus::SvEvEnvelope factEnvelopeFor (const SvFact& f,
                                     const bus::EvBusContext& ctx) const;
        /// the planner's peer view: live bound peers + bound GCS parties
        std::vector<bus::EvFactPeer> factPeersLocked (
                                     const bus::EvBusContext& ctx) const;
        /// the file I/O - tick thread, no lock
        void wmWriteLog (const WmLogFlush& f);
        /// boot: replay the log of `run` into the model
        void wmReplayLogLocked (const std::string& run);
        /// CLOCK journal line on tq change / every 60 s while running
        void clockTickLocked (const int64_t now);
        /// journal the CLOCK line (helper for the two call sites)
        void clockJournalLocked (const int64_t now);
        // -------- P4A-09: DE_OP_CONTROL (1094) - the two-phase deploy
        void opPrepare (const std::string& sender, const Json_de& cmd);
        void opStart (const std::string& sender, const Json_de& cmd);
        void opAbort (const std::string& sender, const Json_de& cmd);
        /// P6-07: {a:"release", run, aid, index} - the GCS-initiated
        /// sector reassignment (a voluntary sys.alloc.release on the
        /// owner; a by_gcs orphan feed everywhere else)
        void opRelease (const std::string& sender, const Json_de& cmd);
        /// MP-0496: {a:"rebind", run, role, from, to} - swap one bound
        /// party for another inside a RUNNING/PAUSED run (LIVE-OPERATIONS
        /// section 6); idempotent per unit
        void opRebind (const std::string& sender, const Json_de& cmd);
        /// MP-0492: {a:"amend", run, oh, base, pkg, hash} - stage a
        /// validated package merge; {a:"commit", run, hash} - apply it
        /// (LIVE-OPERATIONS sections 1/3/5)
        void opAmend (const std::string& sender, const Json_de& cmd);
        void opCommit (const std::string& sender, const Json_de& cmd);
        void opStatus (const std::string& sender);
        /// a 1094 answer to the requesting GCS party
        void opReply (const std::string& target, const Json_de& ms);
        /// the PREPARE's package load resolved - READY + the roster
        /// binding, or FAIL with the reason
        void opPrepareDone (const bool ok, const std::string& why);
        /// deploy state dies with the package/run it belongs to
        /// (called with the lock held)
        void opResetLocked ();
        /// the unit's resolved vehicle class for the package check -
        /// "" means "not known yet" (caller holds nothing; reads the
        /// unit info + the module registry)
        std::string vehicleClassNow () const;
        /// the 1085/1094-shared upload tail: nav support, engine gate,
        /// caps warnings, persist, then the static / paged / full
        /// NavLoad paths. Fatal errors go through packageLoadFail so a
        /// PREPARE's failure also answers {a:"fail"} to its GCS.
        /// erase_fences rides m_load_pending into the load-ok install
        /// (P4A-12).
        void loadPackageValidated (SvPackage& pkg, const std::string& pkg_text,
                                   const std::string& hash,
                                   const bool erase_fences);
        /// errorToGcs + (while a PREPARE is pending) the FAIL reply
        void packageLoadFail (const std::string& text);
        /// true while a ping burst (or the periodic one) wants a ping
        /// out - the actual API_pingServer runs after the lock
        bool pingTickLocked (const int64_t now);
        void sendStatus ();
        /// P2-12/SG-10: one journal page - `run` empty or the live run
        /// serves the in-memory buffer; any other run pages its retained
        /// <run>.log file (a pruned/unknown id answers "not_retained")
        void sendJournalPage (const std::string& target, const std::string& run,
                              const int64_t from);
        /// TASK-SG-10: {a:"journals"} - the retained-run listing
        /// ({run,size,t0,t1} per entry) on 1088
        void sendJournalList (const std::string& target);
        /// {a:"plan", mission}: one mission's FC items (+ manifest kind/step)
        /// for the GCS map, as a 1087 carrying only "plan", to the requester
        void sendPlan (const std::string& target, const std::string& mission);

        // -------- helpers
        /// SU-02: fresh lane bound to the loaded package (call sites hold
        /// the lock; package() must already be set)
        void bindSensorLane ();
        /// SU-02: drop the lane entirely (package unload paths; the lock
        /// is held) - a lane must be empty by then, slots point into the
        /// package
        void resetSensorLane ();
        /// SU-02: terminal engine state -> sensor on_exit exactly once
        /// (called at the end of every execCommands batch)
        void sensorStopIfTerminal ();
        /// SU-02: feed the run file's "sensor" object once per run
        void restoreSensorLane (const Json_de& saved);
        void journalAppend (const std::string& line);
        /// P2-12: append the formatted line to the current journal file
        /// (<de_journal_dir>/<run_id>.log or <hash-prefix>.pre.log) and
        /// rotate old files; fsync is paced on the tick (<= 1/s)
        void journalFileWrite (const std::string& formatted);
        void journalFileFlush (const int64_t now);
        void journalFileRotate ();
        void errorToGcs (const std::string& text,
                         const int notification_type = 3 /*NOTIFICATION_TYPE_ERROR*/);
        /// MP-0268: record a supervisor-action refusal for the 1087
        /// "aerr" block + journal "REFUSED <a>: <text> by <sender>" (the
        /// replay-parseable line); the error broadcast itself is the
        /// caller's/execCommands' job
        void recordActionRefusal (const std::string& a, const std::string& text,
                                  const std::string& sender);
        /// MP-0268: a shell refusal - recordActionRefusal + the 1008
        /// broadcast (for early returns that never reach execCommands)
        void refuseAction (const std::string& a, const std::string& text,
                           const std::string& sender);
        /// requires-capabilities -> missing namespaces
        std::vector<std::string> missingCapabilities (const SvPackage& pkg) const;
        /// P2-08: wire {"items":[]} for pkg fc_items[first_seq..last_seq]
        Json_de fcItemsJson (const SvPackage& pkg, int first_seq, int last_seq) const;
        /// MP-0492: last package seq a whole-layout "check" may compare -
        /// appended amend items sit past the FC-held prefix
        int fcLayoutLastSeq () const;
        /// P2-08: send a "load" action carrying only mission's segment
        void sendSegmentLoad (const SvPackage& pkg, const SvMission& mission,
                              const std::string& pkg_text, const std::string& hash,
                              const bool erase_fences);
        void persistPackage (const std::string& pkg_text, const std::string& hash,
                             const int fc_layout = -1);
        void deletePackageFile ();
        void rollbackPackageFile ();
        void loadPackageFileAtBoot ();
        // -------- P2-11 run persistence + boot re-sync
        void onPersistRequest ();       // PERSIST command -> write/delete/final
        void persistRunFileNow ();      // atomic tmp+rename write
        void deleteRunFile ();
        void finalizeRunFile ();        // rename to *.last.json (terminal run)
        // MP-0440 (D13): the IO-layer run rows (alloc table, pending
        // approvals) restore; the scheduled fleet START rides the
        // package file's "sched" key
        void restoreIoRunState (const Json_de& saved);
        void persistSchedState ();
        /// MP-0496: the rebind's new party map -> the package file's
        /// "bind"/"op_run" (same read-modify-write as persistSchedState)
        void persistOpBinding ();
        void restoreSchedState (const Json_de& stored, const int64_t now);
        /// read + validate de_run_file against the package hash; the
        /// caller then decides (boot only - before READY wipes it)
        bool readRunFile (const std::string& pkg_hash, Json_de& saved,
                          std::string& reason);
        /// arm the re-sync state machine for a saved live run
        void bootResync (const Json_de& saved);
        void resyncOnHello ();
        void resyncOnCheckResult (const bool ok, const std::string& err);
        void resyncMaybeDecide ();
        /// MP-0212: a de_mavlink hello reporting v2:false while a run is
        /// live re-checks the FC mission so the adapter re-arms v2
        void navRestartRecheck (const Json_de& hello);
        int64_t nowMs () const;
        std::string makeRunId ();

    private:

        mutable std::recursive_mutex m_lock;

        // P4A-04: the 1090 fleet event bus - envelopes, dedupe, per-src
        // ordering, pre-START buffering. deliver() pushes into
        // m_bus_pending (single drainer, without m_lock); context()/journal()/
        // send_msg() are bound in init().
        bus::CEventBus   m_bus;
        // P4A-07: the fleet clock (server-synced offset, CLOCK.md T2) and
        // the roster table (peer states + IEvRecipients for the bus)
        bus::CEvClock    m_clock;
        bus::CEvRoster   m_roster;
        // P4A-10: the peers view the cond evaluators use (deploy binding
        // + roster + self); bound in init
        CSvGatePeers     m_gate_peers;
        // P4B-04/X3: the ctx provider both lanes share (world model +
        // vehicle snapshot); bound in init
        CSvInstCtx       m_inst_ctx;
        // MP-0217: the world-model resolver a sensor TRACK step consults;
        // bound to the lane alongside the package
        CSvTrackResolver m_track_resolver;
        // P4A-08: the world model - detections + operator decisions of
        // the live run; its digest rides the roster "wm" field
        world::CWorldModel m_world_model;
        // WM_DIVERGE: peer -> first-differing ms; journaled once per
        // episode, cleared on match
        std::map<std::string, int64_t> m_world_model_diverge_since;
        std::set<std::string>          m_world_model_diverged;
        // P4A-11 PHASE_DIVERGE: our phase vs the alive-peers majority -
        // one episode flag (not per-peer): the window restarts when the
        // majority value itself changes
        std::string m_phase_diverge_majority;
        int64_t     m_phase_diverge_since = -1;
        bool        m_phase_diverged = false;
        // W8: recompute batched per tick, digest cached by generation,
        // the sets persisted as an append log (not in every run write)
        bool                     m_world_model_dirty = false;
        std::set<std::string>    m_world_model_update_held;   // rate-limited tids
        // P4B-08: tid -> the last journaled veto clock form
        // ("VETO_CLOCK <tid> fleet|local", once per form per target)
        std::map<std::string, std::string> m_world_model_veto_clock_reported;
        std::string              m_world_model_digest;
        uint64_t                 m_world_model_digest_generation = 0;
        std::vector<std::string> m_world_model_log_pending;
        bool                     m_world_model_log_reset = true;
        size_t                   m_world_model_log_lines = 0;
        bool                     m_persist_world_model_snapshot = false;
        // P4B-05: the per-aid allocation state machine - bound in init,
        // driven by ALLOC_BEGIN commands, sys.alloc.* bus envelopes and
        // the supervisor tick; states die with the package
        alloc::CSvAlloc        m_alloc;
        // P4B-06: sector progress + takeover - lane-progress emissions,
        // release/orphan bookkeeping, rank-timed 'remaining' claims and
        // the returning-owner stand-down; shares the sys.alloc.* wire
        CSvTakeover            m_takeover;
        // P4B-07: the separation monitor - 1 Hz pacing, the per-peer
        // SEP_ALERT rate limit (10 s), the live hits for status "sep";
        // the block horizon itself lives in the core (m_sep_block_until_ms)
        int64_t     m_sep_next_ms = 0;
        std::map<std::string, int64_t> m_sep_last_ms;
        Json_de     m_sep_active = Json_de::array();
        // P4F-03: held sticky envelopes (the replay index) + the sync
        // state machine; the roster "fx" digest caches by cover gen
        bus::CEvFacts            m_facts;
        bus::CEvFactSync         m_fact_sync;
        std::map<std::string, int64_t> m_fact_diverge_since;
        std::set<std::string>          m_fact_diverged;
        std::string              m_fact_digest;
        uint64_t                 m_fact_digest_generation = 0;
        bus::CEvDrainQueue<bus::SvEvEnvelope> m_bus_pending;
        // TASK-07: bus wire messages (1090/1091/1092) go straight into
        // the session's outbound queue as class critical - the private
        // CEvSendQueue + sender thread are gone (dedupe/replace ride the
        // session queue's producer keys, age/TTL ride its finalize)

        CSupervisorCore  m_core;
        // SU-02: the sensor lane (de.package/2.1) - up to 4 sensor
        // missions next to the nav lane; its mission pointers index
        // into m_core's package, so it is rebound on every load and
        // reset on every unload
        CSensorLane      m_sensor_lane;
        bool             m_sensor_stopped = true;   // on_exit already ran
        bool             m_sensor_restored = false; // run-file "sensor" fed
        // SU-02: the loaded package has FC segments - a static package
        // never produces a nav-adapter message (NAV_UNLOAD included)
        bool             m_package_needs_fc = true;

        std::string      m_package_file_path;   // config de_package_file
        // restores the previous package file when a new load fails
        SvPackageFileGuard m_package_file_guard;
        std::string      m_run_file_path;       // config de_run_file

        // P2-11: coalesced run-state writes (<= 5/s, latest wins)
        bool             m_persist_dirty = false;
        int64_t          m_persist_last_ms = 0;
        bool             m_run_finalized = false; // blocks writes past the terminal rename

        // P2-11: boot re-sync state machine - armed when de_run_file
        // holds a live run for this package. Stages: 1 wait hello,
        // 2 check in flight, 3 collecting FC mode/current.
        struct {
            bool            active = false;
            int             stage = 0;
            int64_t         deadline_ms = 0;
            Json_de         saved;
            bool            paged = false;
            SvLoadedSegment segment;
            int             check_nav_id = 0;
            bool            have_fc_mode = false;
            std::string     fc_mode;
            bool            armed = false;
            bool            flying = false;
            bool            have_current_seq = false;
            int             current_seq = -1;  // package seq
            int64_t         last_probe_ms = 0; // hello probe pacing
        } m_resync;

        // MP-0212: the one-shot FC mission re-check a de_mavlink
        // restart triggers (hello v2:false while a run is live). Not the
        // boot re-sync - the run stays live in memory; the check only
        // re-arms the adapter's v2 reporting or faults on a mismatch.
        struct {
            bool            active = false;
            int             nav_id = 0;
            int64_t         deadline_ms = 0;
        } m_nav_recheck;

        // pre-start FC mission check: "start" reads the FC mission back and
        // compares it with the package first - another GCS (Mission Planner)
        // may have replaced it with a same-size mission we could not detect
        struct
        {
            bool        active = false;
            int         nav_id = -1;
            int64_t     deadline_ms = 0;
            std::string sender;
            std::string mission;   // run starts with this mission ("" = op.start)
            std::string run_id;    // P4A-04/09: GCS-supplied run id (""
                                   // = generate locally)
            // P4A-09: a fleet START - the check result arms m_op_sched
            // instead of starting now, and failures answer on 1094
            bool        op_reply = false;
            int64_t     scheduled_fleet_ms = 0; // t_start (0 = none)
            int64_t     scheduled_fire_ms = 0;  // mono fire (rel fallback, 0 none)
        } m_start_check;

        // P4A-09 DE_OP_CONTROL (1094): a PREPARE whose package load is
        // still in flight - its result answers READY/FAIL to the GCS
        // (m_op_prepare) instead of the plain 1085 error path
        struct {
            bool        active = false;
            std::string sender;
            std::string run_id;
            std::map<std::string, std::string> party_roles; // party -> role
        } m_op_prepare;
        // the accepted binding: this unit is READY for m_op_run_id - START
        // moves the run id into the core; ABORT/unload clears it
        bool        m_op_bound = false;
        std::string m_op_run_id;
        std::map<std::string, std::string> m_op_party_roles;
        // MP-0496: the last applied 1094 rebind {run,role,from,to} - a
        // retried copy of it answers accept again while any other
        // from->to naming an already-bound role refuses "party not
        // bound"/"already bound". Cleared with the binding.
        Json_de     m_op_last_rebind;
        // a scheduled fleet START: start_fleet_ms (relative=false) fires
        // when the fleet clock reaches t_start; the relative=true
        // fallback fires on the local clock receipt+start_in_ms
        // (CLOCK.md tq 0)
        struct {
            bool        active = false;
            bool        relative = false;
            int64_t     start_fleet_ms = 0;
            int64_t     fire_at_mono_ms = 0;  // local mono (relative=true)
            std::string run_id;
            std::string mission;            // "" = the package's op.start
            std::string sender;
        } m_op_sched;

        // MP-0492: the package document text the core currently flies -
        // the amend merge's "old" side; rewritten on every accepted
        // package load and on a committed amend
        std::string      m_package_doc_text;
        // MP-0492: a staged amend waiting for its {a:"commit"} - the
        // merged package the unit will fly (doc text + parsed model +
        // the appended-segment mission ids). Inert until commit: the
        // live package, hash, FC and run state are untouched.
        struct {
            bool        active = false;
            std::string sender;
            std::string run_id;
            std::string pkg_text;        // canonical merged document
            std::string hash;            // "sha256:<hex>" of pkg_text
            SvPackage   pkg;
            std::set<std::string> appended;
        } m_amend_staged;

        // a 1085 upload whose NavLoad is awaiting the adapter result
        struct {
            bool        active = false;
            int         nav_id = 0;
            int64_t     deadline_ms = 0;
            SvPackage   package;
            std::string package_text;
            std::string hash;
            // P2-08: this load carries only segment's mission segment
            bool            paged = false;
            SvLoadedSegment segment;
            // P4A-12: erase the unit's DE fences before the package's
            // are installed when this load lands (1085 "e"; PREPARE
            // always sets it)
            bool            erase_fences = false;
        } m_load_pending;

        // P4A-12: fences installed by the last successful load/PREPARE.
        // Fences physically persist across ABORT/unload (a flying vehicle
        // must never lose its fences to an operator abort), so this is
        // the count of the last install decision, not a live query;
        // -1 = no install yet (the 1087 "fences" field stays absent)
        int             m_fence_count = -1;

        // P2-08 paged mode: the FC holds only m_loaded_segment's segment,
        // rebased to FC seq 1. While m_upload_pending is active, FC seq
        // reports are dropped (they may come from either segment) until
        // the adapter result commits the new segment.
        bool            m_force_paged = false;   // config sv_force_paged
        bool            m_paged = false;
        SvLoadedSegment m_loaded_segment;
        struct {
            bool            active = false;
            int             nav_id = 0;
            SvLoadedSegment segment;             // segment being uploaded
            int             target_package_seq = -1; // activation target (pkg seq)
            int64_t         deadline_ms = 0;     // stale-flag bound (lost result)
        } m_upload_pending;

        // P4B-09: the pending-approvals table (pure) - APPROVAL_REQ
        // commands raise it, sys.approval/tick resolve it, the 1087
        // "approvals" array mirrors it
        approval::CSvApproval m_approval;
        // P4B-09: config sv_allow_auto_launch (default false) - the
        // site switch: the core's disarmed gate enforces it and the
        // START exemption checks it (sv_supervisor_op.cpp)
        bool                m_cfg_allow_auto_launch = false;
        // P4B-09: the controlled-launch stepper behind NAV_LAUNCH.
        // Stages 1-3 carry their own IO nav ids; stage 4's goto carries
        // the core's pending nav id (its result is the activation's).
        struct SvLaunchState
        {
            bool            active = false;
            int             stage = 0;          // 1..4
            int             nav_id = 0;         // the core's NAV_LAUNCH id
            int             step_nav_id = 0;    // the in-flight step's id
            int             pkg_seq = -1;       // segment start (pkg seq)
            int             fc_seq = -1;        // stage-4 goto target
            int64_t         deadline_ms = -1;   // in-flight step's deadline
            SvLoadedSegment segment;            // what stage 1 wrote
            std::string     mission_id;
            // P4F-05: this launch rides a grant (NAV_LAUNCH payload
            // "grant") - stage 2 merges the envelope's min_bat and the
            // arm consumes a use + arms the unattended window
            bool            grant = false;
            // MP-0518: a signed-plan auto launch inside a declared
            // envelope (NAV_LAUNCH payload "envelope") - stage 2 merges
            // the envelope's min_bat; no grant use, no unattended window
            bool            envelope = false;
        } m_launch;

        // -------- P4F-05: the launch grant store + its shell state
        /// the pure store - accept from 1094 authorize; void on revoke /
        /// abort / re-prepare / run end / fault / expiry / boot restore
        CSvLaunchGrant  m_launch_grant;
        /// engine RUNNING/PAUSED edge detector for the run_end/fault void
        bool            m_engine_was_live = false;
        /// the unattended window: armed on a grant launch's arm - the
        /// tick sends it home at deadline (max_flight_s backstop);
        /// disarm (LAUNCH_DONE) or a pilot mode change
        /// (LAUNCH_PILOT_TAKEOVER) ends it, keeping the grant's uses
        struct {
            bool        active = false;
            std::string grant_id;
            int64_t     deadline_ms = -1;
        } m_unattended;
        /// standby preflight (sv_standby_preflight_s, default 60, 0=off):
        /// a periodic preflight while a grant is valid + the unit sits
        /// disarmed - keeps ready/reasons/age_s, journals on a change
        int64_t     m_cfg_standby_preflight_s = 60;
        int64_t     m_standby_next_ms   = 0;    // next periodic send
        int         m_standby_nav_id    = -1;   // in-flight result id
        int64_t     m_standby_sent_ms   = -1;   // last send (age base)
        bool        m_standby_ready     = false;
        Json_de     m_standby_reasons = Json_de::array(); // wire: string[]
        /// the last grant refusal reasons (the 1087 launch.refused field)
        std::string m_launch_last_refusal;
        int64_t     m_grant_persist_ms  = 0;    // last periodic file write

        int         m_io_nav_counter = 100000;  // supervisor-owned nav ids

        /// D4: the FC failsafe report - {gcs,thr,bl,bc} from the nav
        /// hello + preflight results; null until the adapter reports
        Json_de     m_nav_fs;
        Json_de     m_nav_fs_warn = Json_de::array(); // wire: string[]

        // last nav-adapter "mode" status (armed gate for start, P2-05)
        bool        m_nav_hello_seen = false;
        bool        m_last_armed = false;
        bool        m_last_flying = false;
        int         m_last_mode = -1;

        // P4A-07: last 6541 "health" fields the roster/CLOCK line reuse
        int         m_health_battery_pct = -1; // bat % (-1 unknown/SU)
        int64_t     m_health_gps_ms = 0;     // "tg" - FC GPS ms (journal only)
        // roster send pacing (sv_roster_hz) + change-signature burst
        double      m_cfg_roster_rate_hz = bus::CEvRoster::EV_ROSTER_HZ_DEFAULT; // sv_roster_hz
        int64_t     m_cfg_peer_lost_ms = 15000; // sv_peer_lost_s * 1000
        // TASK-07.1: per-level send-rate scale (sv_roster_congestion_scale)
        // + the effective rate it yields; the roster "hz" field carries
        // the effective value so peers re-derive stale/lost on a change
        std::array<double,4> m_cfg_roster_scale = SV_ROSTER_CONGESTION_SCALE_DEFAULT;
        double      m_roster_effective_hz = bus::CEvRoster::EV_ROSTER_HZ_DEFAULT;
        int         m_congestion_level = 0;    // last manager level
        bool        m_roster_rate_dirty = false; // force one roster send
        int64_t     m_roster_next_ms = 0;    // next periodic send
        int64_t     m_roster_burst_ms = 0;   // last change send (<=5/s)
        std::string m_roster_signature;      // st|mis|mst signature
        // CLOCK.md T2: 3-ping burst on connect + every 2 min (bid groups
        // a burst - the clock keeps the min-RTT sample)
        int64_t     m_ping_burst_id = 0;
        int         m_ping_burst_left = 0;
        int64_t     m_ping_burst_next = 0;   // next ping inside a burst
        int64_t     m_ping_next_burst = 0;   // next periodic burst
        // CLOCK journal: tq edge + every 60 s while running
        int         m_clock_quality_last = -1;
        int64_t     m_clock_log_ms = 0;

        std::deque<std::string> m_journal;      // bounded run journal
        int64_t     m_journal_total = 0;        // lines ever appended

        // P2-12: journal file sink - one file per run in de_journal_dir,
        // written on every line, fsync'd at most once a second
        std::string m_journal_dir;              // config de_journal_dir
        // TASK-SG-10: config de_journal_keep - how many journal files the
        // rotation retains (default SV_JOURNAL_KEEP_FILES)
        std::size_t m_cfg_journal_keep = SV_JOURNAL_KEEP_FILES;
        std::string m_journal_path;             // currently open file
        int         m_journal_fd = -1;
        bool        m_journal_fsync_pending = false;
        int64_t     m_journal_fsync_ms = 0;
        // deferred 1088 page request (1 msg per 200 ms)
        struct {
            bool        pending = false;
            std::string target;
            std::string run;                // SG-10: "" = the live buffer
            int64_t     from = 0;
            int64_t     due_ms = 0;
        } m_journal_req;
        int64_t     m_journal_last_send_ms = 0;

        // P2-12: status pacing - change bursts coalesce to <= 5/s, a
        // heartbeat pushes every 5 s while the run is live
        bool        m_status_dirty = false;
        int64_t     m_status_last_ms = 0;
        // P4A-04: the "seen" delta cursor - sendStatus ships only the
        // latch-log entries appended since this count
        uint64_t    m_seen_sent = 0;
        uint64_t    m_seen_epoch_sent = 0;
        std::set<std::string> m_gcs_seen;       // 1086 senders already greeted

        // P3-03: pending capability invokes (6543) - deadline bookkeeping
        // lives in the pure SvInvokeTracker; the shell owns the resends
        SvInvokeTracker m_invokes;

        // P3-03: last 100 action results (journal + future GCS surface)
        struct SvActionResult
        {
            std::string id;
            bool        ok = false;
            std::string err;
            Json_de     data;
        };
        std::deque<SvActionResult> m_action_results;

        // P3-03: ids that timed out - a later 6544 with one of these is a
        // "late result"; any other unknown id is "unknown (restart)"
        std::set<std::string> m_timed_out_ids;
        // ids whose result was already handled (last 256): the reply to a
        // resend that crossed a slow first reply is a duplicate, not a
        // "restart" result
        std::set<std::string>   m_done_ids;
        std::deque<std::string> m_done_order;

        // P3-03: MODULE_STATE journaling - last value + last journal time,
        // keyed "ns.key", watched only for required namespaces
        std::map<std::string, Json_de>  m_module_state_seen;
        std::map<std::string, int64_t>  m_module_state_journal_ms;

        std::thread m_tick_thread;
        std::atomic<bool> m_tick_exit {false};
        // MP-0467/MP-0468: the tick thread reads this in onTick while
        // init() is still writing it - plain bool is a TSan data race
        std::atomic<bool> m_initialized {false};
};

} // namespace mission_supervisor
} // namespace de

#endif // SV_SUPERVISOR_H_
