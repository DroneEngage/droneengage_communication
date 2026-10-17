#ifndef SV_SENSOR_LANE_H_
#define SV_SENSOR_LANE_H_

/**
 * @file sv_sensor_lane.hpp
 * @brief CSensorLane - the supervisor's sensor lane (TASK-SU-02).
 *
 * Runs up to SV_SENSOR_SLOTS sensor missions (de.package/2.1
 * `missions[].sensor`) concurrently, next to the unchanged nav lane
 * (CSupervisorCore). A sensor mission is a step program - do (capability
 * invoke) / gate / branch / emit - with capability claims, an on_exit
 * list and an end_state of "hold" (one pass) or "repeat" (paced passes).
 * The lane never touches the FC: every input takes values and returns
 * vector<SvCommand>; the IO layer executes them. Sensor DISPATCH_ACTION
 * commands ride the same capability-invoke/legacy-bridge machinery as
 * manifest action rows, and emitted events flow through emitEvent so
 * they can trigger missions in either lane.
 */

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "sv_types.hpp"
#include "sv_commands.hpp"
#include "sv_evidence.hpp"
#include "sv_cond.hpp"
#include "sv_core.hpp"          // ISvInstCtx (P4B-04/X3)
#include "sv_action_dispatch.hpp" // ISvCapRegistryView (TASK-PF-01)
#include "world/wm_core.hpp"    // MP-0217: the resolver's WmTarget/WmDetection view

namespace de
{
namespace mission_supervisor
{

/// TASK-PF-01: the claim keys a sensor mission holds. For each ns in
/// m.claims every `do`/`on_exit` action under it is resolved through the
/// bound unit's advert registry; a namespace narrows to `<ns>.<action>`
/// keys only when every one of those actions advertises
/// "claim":"action" (aliases resolve to the canonical action's key).
/// No resolver, no advert, an unknown action or any unflagged action
/// keeps the plain namespace claim - today's behaviour.
std::set<std::string> svClaimKeys (const SvMission& m,
                                   const ISvCapRegistryView* reg);

/// TASK-PF-01: two claim-key sets contend when they share a key or one
/// holds a namespace the other narrows under (`gpio` vs `gpio.led`).
/// Two different `<ns>.<action>` keys never contend.
bool svClaimKeysConflict (const std::set<std::string>& a,
                          const std::set<std::string>& b);

/**
 * @brief MP-0217: resolve a TRACK step's {target} selector over the
 *  world model - pure. Only CONFIRMED targets of the named class lock;
 *  the freshest member detection carrying a trk wins. `out` carries
 *  that detection's observing party, trk and cam_id; false = no
 *  confirmed tracked match yet (the step keeps waiting). The 'trk'/'cls'
 *  selectors never consult the world model - the resolver answers them
 *  as a direct local lock.
 */
bool svResolveTrackTarget (
        const std::vector<world::WmTarget>& targets,
        const std::map<std::string, world::WmDetection>& detections,
        const Json_de& selector, SvTrackLockTarget& out);

/// MP-0217: the world-model view a TRACK step resolves against - owned
/// by the IO layer, read on its locked thread. Unbound = unresolvable
/// (the step waits out its deadline).
class ISvTrackResolver
{
    public:
        virtual ~ISvTrackResolver() {}
        virtual bool svResolveTrack (const SvSensorStep& step,
                                     SvTrackLockTarget& out) const = 0;
};

/// per-slot lifecycle (README S5/S10)
enum class SvSensorSlotState
{
    RUNNING,        // a pass is in progress
    SUSPENDED,      // lost a claim to a higher-priority mission; resumes
                    // automatically once every claim is free again
    WAIT_REPEAT     // end_state "repeat": pacing until the next pass
};

inline const char* svSensorSlotStateName (const SvSensorSlotState s)
{
    switch (s)
    {
        case SvSensorSlotState::RUNNING:     return "RUNNING";
        case SvSensorSlotState::SUSPENDED:   return "SUSPENDED";
        case SvSensorSlotState::WAIT_REPEAT: return "WAIT_REPEAT";
    }
    return "?";
}


/**
 * @brief one active sensor mission. `mission` points into the package
 *  bound with bindPackage - the IO layer clears the lane before the
 *  package can change, so the pointer cannot dangle.
 */
struct SvSensorSlot
{
    const SvMission* mission = nullptr;
    uint64_t        uid = 0;                    // in-memory identity (loops)
    int             activation_no = 0;          // lane-wide serial per pass
    int             cursor = 0;                 // index into mission->steps
    SvSensorSlotState state = SvSensorSlotState::RUNNING;
    int64_t         deadline_ms = -1;           // do/gate/branch timeout
    int64_t         step_entered_ms = -1;       // edge window for the step
    Json_de         trigger_payload;            // payload of the pass trigger
    // P4A-04: the triggering event's envelope meta (src/role/t/tgt) -
    // kept for P4A-10/P4B-04 world-model consumers
    SvEventMeta     trigger_meta;
    // payloads released by gate/branch steps this pass, keyed by step id
    std::map<std::string, Json_de> released;
    std::string     pending_action_id;          // in-flight do action id
    int64_t         pass_started_ms = -1;       // repeat pacing base (S10)
    int64_t         repeat_at_ms = -1;          // WAIT_REPEAT wake time
    bool            exit_done = false;          // on_exit already dispatched
    // MP-0215: a perceive step dispatched perceive.configure this pass -
    // the pass exit (on_exit time) sends perceive.restore once and the
    // journal line names the step that installed the scope. perceive_cam
    // keeps the step's cam pin so the restore routes to the same
    // perceive_<cam_id> namespace the configure resolved to
    bool            perceive_scope = false;
    std::string     perceive_step;
    std::string     perceive_cam;
    // MP-0217: a track step's lock landed this pass - the pass exit
    // (on_exit time) sends visual_tracker.unlock once to the same
    // (party, cam). track_party names the observing unit; an empty or
    // self party dispatches a local invoke, a remote party rides a
    // sys.track.unlock envelope. The track_* fields are written at
    // dispatch; track_scope flips true only on the ok result, so a
    // failed lock never sends a stray unlock.
    bool            track_scope = false;
    std::string     track_step;
    std::string     track_party;
    std::string     track_trk;
    std::string     track_cam;
    // P4A-10: a waiting cond gate's armed release deadline (the
    // supervisor's 20 ms wake target) + the cursor TIME_GATE_UNARMED
    // was already journaled for
    int64_t         cond_release_ms = -1;
    int             cond_unarmed_step = -1;
};


class CSensorLane
{
    public:

        CSensorLane();

        /// the package every slot's mission pointer indexes into. Called
        /// when a package loads (nullptr on unload - the lane must be
        /// empty by then; onRunStop is the owner's reset).
        void bindPackage (const SvPackage* pkg);

        /// P4F-02: the core's fact store. Bound by the owner right after
        /// bindPackage; gates/branches consult it so a fact that arrived
        /// before the step armed still releases it, and a step's
        /// max_age_s bounds how old that fact may be.
        void bindEvidence (const CSvEvidence* ev) { m_evidence = ev; }

        /// P4A-10: the roster/binding view cond roster terms consult -
        /// owned by the IO layer, read on its locked thread.
        void bindGatePeers (const ISvGatePeers* peers) { m_gate_peers = peers; }

        /// P4B-04/X3: the instantiation-ctx provider and the run's shared
        /// once_per key set - the same objects the nav core holds, so a
        /// sensor trigger's `when`/`once_per` gates identically. Null
        /// provider = no live ctx (unit tests).
        void bindInstCtx (const ISvInstCtx* p) { m_inst_ctx = p; }
        void bindOnceKeys (std::set<std::string>* keys) { m_once_keys = keys; }
        /// TASK-PF-01: the claim scope - the bound unit's capability
        /// registry view. Unbound keeps plain namespace claims.
        void bindClaimScope (const ISvCapRegistryView* v) { m_claim_scope = v; }
        /// MP-0217: the world-model resolver a TRACK step consults.
        void bindTrackResolver (const ISvTrackResolver* r) { m_track_resolver = r; }
        /// P4A-10: the fleet-clock snapshot (same one the nav core gets)
        void setFleetClock (const int tq, const int64_t offset_ms)
        { m_fleet_time_quality = tq; m_fleet_offset_ms = offset_ms; }
        /// P4A-10: the run start after_start_s gates count from - the
        /// core's restored value on a reboot, onRunStart's now otherwise
        void setRunStartMs (const int64_t ms) { m_run_start_ms = ms; }
        /// P4A-10: the earliest armed cond-time release across waiting
        /// slots (the 20 ms near-deadline wake target); -1 = none
        int64_t nextTimeReleaseMs () const;

        // ---------------- inputs (each returns commands for the IO layer)

        /// RUNNING entry: activates every sensor mission whose trigger is
        /// "op.start"; clears the previous run's op-end state.
        std::vector<SvCommand> onRunStart (const std::string& run_id,
                                           const int64_t now_ms);

        /// run end (operator stop, sys.op_end, FAULT): every slot runs
        /// its on_exit (once) and is cleared.
        std::vector<SvCommand> onRunStop (const std::string& reason);

        /// an event edge: releases waiting gates/branches (nav lane
        /// ordering - triggers first, then the waiting steps) and
        /// activates event-triggered sensor missions. `meta` is the
        /// P4A-04 envelope meta (kept on the slot for world-model use).
        /// P4A-11: "sys.op_end" stops the lane on every vehicle - every
        /// slot's on_exit dispatches once, then no mission activates
        /// again this run (idempotent).
        std::vector<SvCommand> onEvent (const std::string& name,
                                        const Json_de& payload,
                                        const std::string& src,
                                        const int64_t now_ms,
                                        const SvEventMeta& meta = SvEventMeta());

        /// a trigger match, a branch target, or an operator activation of
        /// a sensor mission. Full slots / claim conflicts refuse.
        std::vector<SvCommand> onActivate (const SvMission& mission,
                                           const std::string& trigger_event,
                                           const Json_de& trigger_payload,
                                           const int64_t now_ms,
                                           const SvEventMeta& meta = SvEventMeta());

        /// P6-07: the operator's {a:"end_mission", lane:"sensor"} - ends
        /// the slot holding mission_id (any state: RUNNING, SUSPENDED or
        /// a parked WAIT_REPEAT), running on_exit once and freeing the
        /// slot unconditionally; a suspended slot whose claims free up
        /// resumes. Refuses with an ERROR_CMD when no slot matches.
        std::vector<SvCommand> onEndMission (const std::string& mission_id,
                                             const int64_t now_ms);

        /// a capability-invoke result (6544 or the timeout path) for a
        /// pending do step.
        std::vector<SvCommand> onActionResult (const std::string& action_id,
                                               const bool ok,
                                               const std::string& err,
                                               const int64_t now_ms);

        /// step deadlines, repeat pacing and suspended-slot rechecks.
        std::vector<SvCommand> onTick (const int64_t now_ms);

        /// restore the persisted "sensor" object after a reboot: slots
        /// come back at their cursor, >= 5 s left; a pending do is
        /// re-dispatched with the same action id (idempotent).
        std::vector<SvCommand> onRestore (const std::string& run_id,
                                          const Json_de& saved_sensor,
                                          const int64_t now_ms);

        // ---------------- state access

        inline bool empty () const { return m_slots.empty(); }
        inline int  slotCount () const { return (int) m_slots.size(); }
        inline const std::vector<SvSensorSlot>& slots () const { return m_slots; }
        inline const std::string& runId () const { return m_run_id; }
        /// P4A-11: sys.op_end already drained the lane this run
        inline bool ended () const { return m_operation_ended; }
        /// SG-05: the exact cause of the last gate/branch release in
        /// this lane (status 1087 "rel"; cleared on run start)
        inline const SvReleaseCause& lastRelease () const
        { return m_last_release; }

        /// the persisted "sensor" object (P2-11 run file)
        Json_de serializeState (const int64_t now_ms) const;

        /// 6541 status "sensors": [{m, step, st, left_s, act}]
        Json_de statusSensors (const int64_t now_ms) const;

    protected:

        /// cursor's step enters: do dispatches, gate/branch arm the
        /// deadline, emit fires and advances; walking off the end of
        /// steps ends the pass.
        void advanceSlot (const int slot_index, const int64_t now_ms,
                          std::vector<SvCommand>& cmds);
        /// pass finished (last step or an "end" policy): hold frees the
        /// slot after on_exit; repeat parks it until the pacing time.
        /// Returns true when the slot was erased.
        bool endPass (const int slot_index, const int64_t now_ms,
                      std::vector<SvCommand>& cmds);
        /// dispatch every on_exit action; ids run_id:s:<m>:<act>:x<i>
        void dispatchOnExit (SvSensorSlot& s,
                             std::vector<SvCommand>& cmds);
        /// a branch target: sensor mission -> onActivate with the event
        /// payload; flight mission -> NAV_ACTIVATE for the nav lane;
        /// "standby" -> nothing.
        void activateBranchTarget (const std::string& target,
                                   const std::string& trigger_event,
                                   const Json_de& trigger_payload,
                                   const int64_t now_ms,
                                   const SvEventMeta& meta,
                                   std::vector<SvCommand>& cmds);
        /// a step deadline expired: do -> on_error, gate -> on_timeout,
        /// branch -> else/standby. Returns true when the slot was freed.
        bool stepTimedOut (const int slot_index, const int64_t now_ms,
                           std::vector<SvCommand>& cmds);
        /// MP-0217: a TRACK step's resolve-or-lock attempt - the
        /// resolver's hit dispatches TRACK_LOCK (pending id set) and
        /// returns true; a miss leaves the step waiting on its deadline.
        bool trackTryLock (const int slot_index, const SvSensorStep& st,
                           const int64_t now_ms,
                           std::vector<SvCommand>& cmds);
        /// repeat wake: a fresh activation_no + cursor, payloads cleared
        bool startNextPass (const int slot_index, const int64_t now_ms,
                            std::vector<SvCommand>& cmds);
        /// every claim key of m free for a new occupant (ignore = a slot
        /// being evaluated against itself). TASK-PF-01: keys are the
        /// svClaimKeys set - namespaces or `<ns>.<action>` keys.
        bool claimsFreeFor (const SvMission& m,
                            const SvSensorSlot* ignore) const;
        /// the mission id holding a key conflicting with `want`,
        /// "" when free
        std::string holderOf (const std::set<std::string>& want,
                              const SvSensorSlot* ignore) const;
        /// suspended slots whose claims are free again resume: the
        /// suspension's on_exit undid whatever the pass had set up, so
        /// the pass restarts at step 0 as a new activation (a repeat
        /// mission still pacing waits out repeat_min_s first)
        void recheckSuspended (const int64_t now_ms,
                               std::vector<SvCommand>& cmds);
        /// suspend a claim loser: on_exit runs, cursor kept
        void suspendSlot (SvSensorSlot& s, const std::string& winner,
                          std::vector<SvCommand>& cmds);
        /// run_id:s:<mission>:<activation_no>:<step_index> (S action ids)
        std::string makeActionId (const SvSensorSlot& s,
                                  const int step_index) const;
        /// index of the first slot matching `pred` whose uid is not in
        /// `seen`, -1 when none. Loops over slots use it instead of an
        /// index walk: any step may erase or append slots (endPass,
        /// branch targets, resumes), so indices shift under the loop.
        template <typename Pred>
        int nextUnseen (const std::vector<uint64_t>& seen, Pred pred) const;
        /// append a new slot with a fresh uid; returns its index
        int pushSlot (SvSensorSlot s);
        /// P4A-10: evaluate a GATE step's cond. On release this records
        /// the payload ({} - a cond release carries no event payload),
        /// journals it and returns true; a wait keeps the deadline the
        /// entry armed. TIME_GATE_UNARMED journals once per step entry.
        bool evalCondGate (const int slot_index, const SvSensorStep& st,
                           const int64_t now_ms,
                           std::vector<SvCommand>& cmds);
        /// P4A-10: the ctx svEvalCond needs - same inputs as the nav
        /// lane plus the S8 edge floor (plain event terms count only
        /// evidence received at/after step_entered_ms)
        SvCondCtx condCtx (const int64_t step_entered_ms,
                           const int64_t now_ms) const;
        /// P4B-04/X3: the {event,target,self,op} ctx a sensor trigger's
        /// `when`/`once_per` evaluates against - same shape the nav core
        /// builds for its candidates
        Json_de instCtxFor (const std::string& name, const Json_de& payload,
                            const std::string& src,
                            const SvEventMeta& meta) const;

    protected:

        const SvPackage*   m_package = nullptr;
        const CSvEvidence* m_evidence = nullptr;   // P4F-02 fact store
        // P4A-10: cond inputs (same snapshots the nav core holds)
        const ISvGatePeers* m_gate_peers = nullptr;
        int              m_fleet_time_quality = 0;
        int64_t          m_fleet_offset_ms = 0;
        int64_t          m_run_start_ms = -1;
        std::string      m_run_id;
        int              m_activation_serial = 0;  // lane-wide pass counter
        int              m_emit_counter = 0;
        uint64_t         m_slot_uid_serial = 0;
        // P4A-11: the operation ended (sys.op_end) - activations refuse
        bool             m_operation_ended = false;
        // SG-05: the last release's exact cause - the 1087 "rel" block
        SvReleaseCause   m_last_release;
        // P4B-04/X3: ctx provider + the run's shared once_per keys
        const ISvInstCtx* m_inst_ctx = nullptr;
        std::set<std::string>* m_once_keys = nullptr;
        // TASK-PF-01: the claim scope (bound unit's advert registry);
        // nullptr keeps plain namespace claims
        const ISvCapRegistryView* m_claim_scope = nullptr;
        // MP-0217: the world-model resolver TRACK steps consult
        // (nullptr = unresolvable)
        const ISvTrackResolver* m_track_resolver = nullptr;
        std::vector<SvSensorSlot> m_slots;
};

}
}

#endif
