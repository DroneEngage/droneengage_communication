#ifndef SV_CORE_H_
#define SV_CORE_H_

/**
 * @file sv_core.hpp
 * @brief CSupervisorCore - pure state machine + decisions (TASK-P2-02).
 *
 * Engine states: NO_PACKAGE -> READY -> RUNNING <-> PAUSED
 *                -> COMPLETED | STOPPED ; FAULT from any state.
 * Mission states (only while RUNNING/PAUSED): ACTIVATING -> ACTIVE -> ENDING.
 *
 * Every input method takes values and returns vector<SvCommand>; the IO
 * layer executes the commands. No sockets, files or FC access here.
 * Decision pieces scheduled for later tasks journal "not implemented
 * (P2-0x)" so the seams stay visible:
 *   trigger matching / preemption / resume  -> P2-07
 *   gate & branch release                   -> P2-06
 *   upload-on-activate (segment-less)       -> P2-08
 *   guided behaviours                       -> P2-09
 * (step tracking / actions / emits landed in P2-05.)
 */

#include <cstdint>
#include <ctime>
#include <deque>
#include <set>
#include <string>
#include <vector>

#include "sv_types.hpp"
#include "sv_commands.hpp"
#include "sv_evidence.hpp"
#include "sv_cond.hpp"
#include "launch/sv_launch_decide.hpp"   // P4F-05: the launch envelope + route check

namespace de
{
namespace mission_supervisor
{

/**
 * @brief P2-06 pure hold decision: while MISSION_CURRENT == row.seq.
 *  NONE         - keep waiting (event not latched, or not at the hold)
 *  RELEASE_HOLD - gate.hold -> NavGoto{seq} (the compiled release target)
 *  BRANCH       - branch.hold -> NavGoto{seq} + activate mission `mission`
 *            (row.then_seq / row.then for the if_event path; the else
 *            path comes from the FC timeout transition, not decideHold)
 */
struct SvHoldDecision
{
    enum class Kind { NONE, RELEASE_HOLD, BRANCH } kind = Kind::NONE;
    int seq = -1;
    std::string mission;
};

SvHoldDecision svDecideHold (const SvRow& row, int cur_seq, bool event_latched);

/**
 * @brief P2-07 resume point for a preempted mission whose FC was on
 *  cur_seq: NAV rows resume at themselves (re-fly the leg), *.hold rows
 *  resume at the nearest NAV item before cur_seq (the approach position),
 *  nav.guided_flag resumes at the nav.guided item before it, DO rows
 *  resume at the nearest NAV before cur_seq. Returns < 1 when the row is
 *  a contingency/guard row - the mission was already ending and must
 *  never be resumed.
 */
int svResumeTarget (const SvPackage& pkg, int cur_seq);

/**
 * @brief P2-08 paged mode: which package segment is currently on the FC.
 *  The FC holds only this segment, rebased so package seq `start` is FC
 *  seq 1:  fc = pkg - offset, pkg = fc + offset.
 */
struct SvLoadedSegment
{
    bool        valid = false;
    std::string mission;    // owning mission id
    int         offset = 0; // seg_start - 1
    int         start = 0;  // pkg seq of loaded FC seq 1
    int         end = 0;    // pkg seq of the last loaded FC item
    int         count = 0;  // end - start + 1
    // P4B-04: a dynamic segment's identity is its instantiation hash -
    // the resync proves the FC still runs this exact instance
    bool        dynamic = false;
    std::string instance_key;
    std::string hash;
};

/// FC seq -> package seq through `loaded`; -1 when the FC seq is outside
/// the loaded segment (a supervisor/adapter desync -> bug). fc_seq <= 0
/// (home) passes through unchanged.
int svFcSeqToPkgSeq (int fc_seq, const SvLoadedSegment& loaded);

/**
 * @brief P2-08: how to reach package seq `pkg_seq`.
 *  upload=false, fc_seq>=1 -> plain "goto" at that FC seq.
 *  upload=true             -> "upload_start" of mission's segment with
 *                             start=fc_seq (already rebased).
 *  upload=false, fc_seq<0  -> seq is outside every segment: a bug; the
 *                             caller faults and sends no FC command.
 */
struct SvNavPlan
{
    bool upload = false;
    int  fc_seq = -1;
    const SvMission* mission = nullptr;
};

SvNavPlan svNavPlanForSeq (const SvPackage& pkg, bool paged,
                           const SvLoadedSegment& loaded, int pkg_seq);

/// P4B-04: the plan for a dynamic mission - never on the FC layout, so
/// it rides upload_start unless that exact instance (same hash) is
/// already loaded. fc_seq is the segment-relative seq.
SvNavPlan svNavPlanForSeqDynamic (const SvMission& mission,
                                  const SvLoadedSegment& loaded, int pkg_seq);

/// MP-0492: the plan for an amended mission - its segment was appended
/// by a live amend and is not on the FC layout, so it rides upload_start
/// unless that exact segment is already loaded (paged mode after the
/// first amended activation). fc_seq is the segment-relative seq.
SvNavPlan svNavPlanForSeqAmended (const SvMission& mission,
                                  const SvLoadedSegment& loaded, int pkg_seq);

/// the mission whose segment gets loaded first in paged mode: the
/// op.start mission, else the lowest-seg_start mission with a segment.
const SvMission* svPagedStartMission (const SvPackage& pkg);

/// the loaded-segment descriptor for mission's segment
SvLoadedSegment svSegmentFor (const SvMission& mission);

/**
 * @brief P2-09: the on_end policy sent with a guided behaviour.
 *  resume_pkg_seq is a package seq. Non-paged it maps 1:1; in paged mode
 *  it maps to an FC seq only when the resumed mission's segment is the
 *  loaded one - otherwise there is nothing on the FC to resume to and
 *  "rtl" is the safe backstop. note explains an rtl fallback.
 */
Json_de svGuidedOnEnd (const SvPackage& pkg, bool paged,
                       const SvLoadedSegment& loaded, int resume_pkg_seq,
                       std::string& note,
                       const std::set<std::string>* amended = nullptr);


// ------------------------------------------------------------------ P2-10

/// andruav unit mode (VEHICLE_MODE_*, de_mavlink defines.hpp) -> a short
/// name: "auto", "guided", "rtl", "land", "loiter", "brake",
/// "smart_rtl", ... ; "mode_<n>" for anything unmapped
std::string svModeName (int andruav_mode);

/// modes that always mean "FC failsafe / operator contingency" when they
/// appear uncommanded during a run (P2-10 table): RTL, LAND, SMART_RTL,
/// BRAKE (+ the Q variants for quadplanes)
bool svModeIsFailsafe (const std::string& name);

/// package handlers.<name> policy: "continue" | "rtl" | "land"
/// (default "continue" for a missing key; unknown values also degrade to
/// "continue" - TASK-01 rule 9 validates them at authoring time)
std::string svHandlerPolicy (const SvPackage& pkg, const std::string& name);


// ------------------------------------------------------------------ P4B-04

/// P4B-04: supplies the instantiation-ctx inputs the core cannot own -
/// the world-model target table and the vehicle snapshot. The IO layer
/// owns the object and calls the getters on its locked thread; the same
/// provider feeds the sensor lane (X3). nullptr = no live context (unit
/// tests drive svInstantiate with a literal ctx instead).
class ISvInstCtx
{
    public:
        virtual ~ISvInstCtx() = default;
        /// the world-model entry for tid ({tid,cls,pos,unc_m,conf,st,
        /// members,srcs}) or null when absent
        virtual Json_de svInstTargetJson (const std::string& tid) const = 0;
        /// {pos:[lat,lng,alt_m]|null, bat, role, party, alt_layer}
        virtual Json_de svInstSelfJson () const = 0;
        /// P4B-07: the roster peer snapshot [{party,pos,age_ms,
        /// is_static?}] ctx.peers carries - the climb-first transit's
        /// near check filters it (null default = no roster, e.g. tests)
        virtual Json_de svInstPeersJson () const { return Json_de(nullptr); }
};

/// P4B-04: a trigger candidate - a static mission or a template.
/// `order` is the deterministic tiebreak inside a priority level
/// (seg_start for missions, declaration order for templates).
struct SvTrigCandidate
{
    const SvMission*  mission = nullptr;
    const SvTemplate* tmpl    = nullptr;
    int priority = 0;
    int order    = 0;
};


// ------------------------------------------------------------------ P2-11

/// P2-11: what the boot re-sync decided for the saved run. `cur_seq` is
/// a PACKAGE seq (the IO layer rebases the FC report first).
struct SvResyncDecision
{
    enum class What
    {
        COMPLETED,  // disarmed while down - the flight ended
        RUNNING,    // AUTO inside the saved segment - continue, no goto
        PAUSED,     // any pause reason (mismatch/pilot/fc/guided/segment)
        FAULTED     // the saved run was already in FAULT
    } what = What::PAUSED;
    std::string reason;         // pause reason / fault text
    bool clear_stack = false;   // contingency/mismatch drops the stack
    bool guided_frame = false;  // restore the stacked pre-guided mission
    bool nav_idle = false;      // SU-02: RUNNING with an idle nav lane
                                // (sensor package, vehicle disarmed)
};

/// P2-11 decision table (pure, tested):
///  saved.st==FAULT -> FAULTED | disarmed -> COMPLETED | failsafe mode ->
///  PAUSED "fc:<m>" + stack cleared | guided behaviour saved -> PAUSED
///  "resync:guided" | saved PAUSED -> PAUSED with the saved reason |
///  AUTO+seq in the saved active segment -> RUNNING | AUTO elsewhere ->
///  PAUSED "resync:unexpected_segment" | anything else -> PAUSED
///  "pilot:<mode>".
SvResyncDecision svDecideResync (const SvPackage& pkg, const Json_de& saved,
                                 const std::string& fc_mode, bool armed,
                                 bool flying, int cur_seq);


// MP-0466 (D11b): max triggers kept while the mission lane is busy
// (same bound as the paused queue's SV_PAUSED_QUEUE_MAX)
constexpr size_t SV_KEPT_TRIGGER_MAX = 16;

/// MP-0466 (D11b): one kept trigger - an event trigger keeps its own
/// detection (name + envelope id, the m_paused_events shape) so the
/// replay resolves its own envelope, not the newest event with the same
/// name; a manual keep is a mission or template id in `cause`.
struct SvKeptTrigger
{
    bool        manual = false;   ///< cause is a mission/template id
    std::string cause;            ///< event name, or mission/template id
    std::string mission;          ///< MP-0500: the candidate id (mission
                                  ///< or template) the trigger was kept
                                  ///< for - the on_busy 'replace' match
    SvEventSeen seen;             ///< the detection (has_seen only)
    bool        has_seen = false;
};


class CSupervisorCore
{
    public:

        CSupervisorCore();

    public:

        // ---------------- inputs (each returns commands for the IO layer)

        /// NO_PACKAGE/READY/COMPLETED/STOPPED/FAULT -> READY.
        /// RUNNING/PAUSED -> rejected with an Error command.
        std::vector<SvCommand> onPackageLoaded (const SvPackage& pkg);

        /// MP-0492 (LIVE-OPERATIONS §1/§4): a committed amend swaps the
        /// package content in place while a run is live. Every run-state
        /// field survives - run id, active mission, pause stack, latched
        /// events, once keys, evidence; the dynamic segments re-inject at
        /// the new static end. `appended_missions` are the ids whose FC
        /// segment is not on the FC layout - their activations ride
        /// upload_start for the rest of the run (m_amended_missions).
        /// RUNNING/PAUSED only; any other engine is an Error command.
        std::vector<SvCommand> onPackageAmended (
                const SvPackage& pkg,
                const std::set<std::string>& appended_missions);

        /// drop the package: READY/COMPLETED/STOPPED/FAULT -> NO_PACKAGE.
        std::vector<SvCommand> onPackageUnloaded ();

        /// READY/COMPLETED/STOPPED -> RUNNING; clears the latch, starts a run,
        /// feeds "op.start".
        /// first_mission: begin the run with this mission (operator choice)
        /// instead of the package's op.start mission; "" = op.start
        std::vector<SvCommand> onStart (const std::string& run_id, const int64_t now_ms,
                                        const std::string& first_mission = std::string());

        /// RUNNING/PAUSED/FAULT -> STOPPED; no FC command (the vehicle keeps
        /// flying its current FC mission with its backstops).
        std::vector<SvCommand> onStop ();

        /// P2-10: PAUSED with reason "operator"; no FC command unless the
        /// operator asked to hold (NavMode loiter). LOITER/HOLD is never
        /// an implicit fault response. While already PAUSED a bare pause
        /// is still refused, but pause{hold:true} upgrades an
        /// "operator"-reason pause into a vehicle hold (other reasons
        /// mean the pilot/FC/handler owns the vehicle - still refused).
        std::vector<SvCommand> onPause (const bool hold = false);
        /// P2-10: PAUSED -> RUNNING. Refused while the vehicle is not
        /// armed+flying or is still in an RTL/LAND-class mode; otherwise
        /// sends NavGoto{resumeTarget(pause_seq), auto:true} and replays
        /// the queued trigger events.
        std::vector<SvCommand> onResume (const int64_t now_ms);

        /// latch the event for the rest of the run (D5); evaluate triggers
        /// and gates while RUNNING. `meta` carries the P4A-04 envelope
        /// fields (role/t/tgt); src doubles for meta.source_party on legacy paths.
        std::vector<SvCommand> onEvent (const std::string& name, const Json_de& payload,
                                        const std::string& src, const int64_t now_ms,
                                        const SvEventMeta& meta = SvEventMeta());

        std::vector<SvCommand> onFcCurrent (const int seq, const int64_t now_ms);
        std::vector<SvCommand> onFcReached (const int seq, const int64_t now_ms);
        std::vector<SvCommand> onNavResult (const int nav_id, const bool ok, const std::string& err,
                                            const int64_t now_ms);
        std::vector<SvCommand> onTick (const int64_t now_ms);

        /// mode status edge: a disarm during a run -> COMPLETED (P2-05)
        std::vector<SvCommand> onVehicleDisarmed (const int64_t now_ms);

        /// P4A-11 (A2): the sensor lane drained after sys.op_end - a
        /// static package completes here; a hybrid completes when the
        /// vehicle is disarmed (at once when it already is). A no-op
        /// while the operation has not ended or the run already left
        /// RUNNING.
        std::vector<SvCommand> onOpEndLaneDrained (const int64_t now_ms);

        /// operator "activate <mission>" action (manual trigger)
        std::vector<SvCommand> onActivateMission (const std::string& mission_id, const int64_t now_ms);

        /// P4B-09: a granted activate/launch approval re-enters the
        /// normal activation path. `cont` is the request's stored
        /// continuation ({event,alloc,manual,cause}); `approved_kind` is
        /// "activate", "launch" or (P4F-05) "launch_grant" - a grant
        /// covers the activation approval, admits the controlled launch
        /// path and arms the envelope route check
        std::vector<SvCommand> onActivationApproved (
                const std::string& mission_id, const Json_de& cont,
                const std::string& approved_kind, const int64_t now_ms);
        /// P4B-09: a denied/timed-out activation consumes its once_per
        /// key so the same trigger never re-raises; the operator retries
        /// manually through {a:"activate"}
        std::vector<SvCommand> onActivationDenied (
                const std::string& mission_id, const std::string& once_key,
                const int64_t now_ms);
        /// P4B-09: a granted action approval dispatches the stored row;
        /// a denied/timed-out one journals and never dispatches (the row
        /// is already consumed by the anchor pass either way)
        std::vector<SvCommand> onActionApproved (const Json_de& cont,
                                                 const int64_t now_ms);
        std::vector<SvCommand> onActionDenied (const std::string& action,
                                               const int row_index);
        /// P4B-09: the shell aborted an ACTIVATING wait without a nav
        /// failure (a controlled-launch step refused: upload/preflight/
        /// arm failed, or a second launch collided). Soft, never a
        /// fault: the vehicle stayed on the ground, the run keeps
        /// running, the mission parks at NONE and may be re-triggered.
        std::vector<SvCommand> onActivationAborted (
                const std::string& why, const int64_t now_ms);
        /// P4F-05: the unattended launch window expired while armed -
        /// reuse the handler rtl path (CONTINGENCY + NAV_MODE rtl) and
        /// journal LAUNCH_TIME_LIMIT. Called by the shell's tick.
        std::vector<SvCommand> onLaunchTimeLimit (const int64_t now_ms);

        /// P2-08: the IO layer detected an adapter/supervisor desync
        /// (e.g. an FC seq outside the loaded segment) - always a FAULT
        std::vector<SvCommand> onAdapterFault (const std::string& reason);

        // -------- P2-10 mode policy + contingency inputs

        /// 6541 e:"mode" report: `mode` is the andruav mode name (the IO
        /// layer maps the VEHICLE_MODE_* int through svModeName). Feeds
        /// the armed/flying state and applies the unexpected-mode table:
        /// failsafe modes -> PAUSED "fc:<mode>" + stack cleared +
        /// CONTINGENCY; anything else unexpected -> PAUSED "pilot:<mode>".
        std::vector<SvCommand> onFcMode (const std::string& mode, const bool armed,
                                         const bool flying, const int64_t now_ms);

        /// comm line connectivity edge (DRONE_COMM_LINE_* events): the
        /// comm_lost handler needs `sv_comm_lost_s` seconds of offline
        std::vector<SvCommand> onCommLine (const bool online, const int64_t now_ms);

        /// 6541 e:"health" report: bat is percent remaining (-1 unknown),
        /// gps is the MAVLink fix type. Low battery for SV_BATTERY_LOW_MS
        /// fires the battery_low handler.
        std::vector<SvCommand> onHealth (const int bat_pct, const int gps_fix,
                                         const int64_t now_ms);

        /// de_comm saw a GEOFenceHit (1025) pass through
        std::vector<SvCommand> onGeofenceHit (const int64_t now_ms);

        // -------- P2-09 guided behaviours (lease-guarded goto/orbit)

        /// operator / Phase-4B request: {k:"goto"|"orbit", lat,lng,alt,
        /// r,max_s}. Pushes the active mission like a P2-07 preemption and
        /// emits NAV_GUIDED with on_end_seq = the resume target (a package
        /// seq - the IO layer rebases it to an FC seq, "rtl" fallback).
        std::vector<SvCommand> onGuidedRequest (const Json_de& params,
                                                const std::string& reason,
                                                const int64_t now_ms);
        /// operator "guided_end" - ends the behaviour through on_end
        std::vector<SvCommand> onGuidedEndRequest ();
        /// adapter e:"guided" state:"ended" - pop the preemption stack;
        /// with on_end seq the FC is already in AUTO at the resume seq,
        /// so only the verification deadline is armed (no goto)
        std::vector<SvCommand> onGuidedEnded (const std::string& why,
                                              const int64_t now_ms);

        /// P4B-11: adapter e:"hold" state:"ended" - an owned mission
        /// hold (DE-Pilot op 5) was ended by an external party.
        /// "gcs"/"depilot" hand control over -> pause; "mode"/"cmd"
        /// are journal-only (onFcMode already owns the mode path)
        std::vector<SvCommand> onHoldEnded (const std::string& why,
                                            const int64_t now_ms);

        /// P2-08: paged mode turns activations into adapter uploads -
        /// the activation deadline must cover the 20 s upload_start
        /// budget instead of the in-layout goto budget
        inline void setPagedUploads (const bool on) { m_paged_uploads = on; }

        /// P4B-04: the ctx provider (world model + vehicle snapshot) -
        /// bound by the IO layer after every package load
        inline void setInstCtx (const ISvInstCtx* p) { m_inst_ctx = p; }
        /// P4B-04: the run's consumed once_per keys (shared with the
        /// sensor lane; persisted in the run file)
        inline std::set<std::string>& onceKeys () { return m_once_keys; }
        /// P4B-04: the instantiated dynamic segments, injection order
        inline const std::vector<SvDynamicSegment>& dynamicSegments () const
        { return m_dyn_segments; }
        /// P4B-04: re-register the run file's dynamic segments so the
        /// resync check and every seq lookup see the package seq space
        /// the run was saved with. Idempotent (keyed by instance_key).
        void restoreDynamicSegments (const Json_de& saved);

        // -------- P4B-05 allocation (driven by the IO layer's CSvAlloc)

        /// the assignment accepted + our sector claimed: instantiate the
        /// template with ctx.alloc set and activate the dynamic segment
        /// (goes through maybeActivate like the trigger path did).
        /// P4F-05: `approved_kind` rides the ALLOC_BEGIN payload so a
        /// granted launch does not raise a second approval (D7)
        std::vector<SvCommand> onAllocActivate (const std::string& mission_id,
                                                const Json_de& event,
                                                const Json_de& alloc,
                                                const int64_t now_ms,
                                                const std::string& approved_kind
                                                    = std::string());
        /// a lost sector claim ends the sector mission through its
        /// end_state like a normal completion; `reason` journals as
        /// "withdrawn (<reason>)" - empty keeps the claim-lost default
        std::vector<SvCommand> onMissionWithdrawn (const std::string& mission_id,
                                                   const int64_t now_ms,
                                                   const std::string& reason =
                                                       "claim lost");
        /// P6-07: the operator's {a:"end_mission"} - the active (or
        /// ACTIVATING) mission ends through the normal completion path:
        /// end_state applies and the preemption stack resumes. Refused
        /// (ERROR_CMD) when no mission is active/activating.
        std::vector<SvCommand> onMissionEndedByOperator (const int64_t now_ms);
        /// the instantiation ctx for a stored event envelope:
        /// {event,target,self,op} — the same shape instCtx builds for a
        /// live trigger; used by the allocation spec expressions
        Json_de buildInstCtx (const Json_de& event) const;

        /// P2-11: restore a persisted run after a de_comm reboot. `saved`
        /// is the run-file JSON (hash already matched by the IO layer);
        /// fc_* is the FC state collected after the adapter `check`.
        /// `cur_seq` is a package seq. A non-empty force_pause_reason
        /// skips the FC table (check mismatch / no FC report) -> PAUSED
        /// that reason + stack cleared. RUNNING restores keep the
        /// activation + fired rows, send no goto, journal missed rows and
        /// re-emit missed emits with ed.late.
        std::vector<SvCommand> onRestoreRun (const Json_de& saved,
                                             const std::string& fc_mode,
                                             bool armed, bool flying,
                                             int cur_seq,
                                             const std::string& force_pause_reason,
                                             const int64_t now_ms);

        // ---------------- state access

        inline SvEngineState engineState() const  { return m_engine; }
        inline SvMissionState missionState() const { return m_mission_state; }
        inline const std::string& runId() const   { return m_run_id; }
        inline const std::string& activeMissionId() const { return m_active_mission; }
        /// P4B-10: our own comm-server line is up (no comm_lost window open)
        inline bool commLineOnline() const      { return m_comm_offline_since_ms < 0; }
        /// P4B-10: the paged activation deadline for the active mission's
        /// segment size (svPagedActivationTimeoutMs)
        int64_t pagedActivationTimeoutMs () const;
        inline const std::string& lastError() const { return m_last_error; }
        inline int currentSeq() const             { return m_current_seq; }
        inline const std::string& currentStep() const { return m_current_step; }
        inline int lastReachedSeq() const         { return m_last_reached_seq; }
        inline int pendingNavId() const           { return m_pending_nav_id; }
        inline int activationNo() const           { return m_activation_no; }
        inline bool hasPackage() const            { return m_package_loaded; }
        inline const SvPackage& package() const   { return m_package; }
        inline const std::set<std::string>& latched() const { return m_latched_events; }
        /// P4A-04: latched events with their envelope meta (newest last,
        /// capped) - the world-model seed persisted in the run file
        inline const std::deque<SvEventSeen>& eventSeen() const { return m_seen_events; }
        /// P4A-04: lifetime latch count - sendStatus pushes only the
        /// entries appended since its last send (a front-pop at the cap
        /// keeps the deque's size, so size alone misses appends)
        inline uint64_t seenTotal() const { return m_seen_total; }
        /// bumps whenever the log is replaced (fresh run / restore) - the
        /// status cursor resends the whole log on a new epoch
        inline uint64_t seenEpoch() const { return m_seen_epoch; }
        inline const std::vector<SvFrame>& stack() const    { return m_preemption_stack; }
        /// MP-0492: this mission's segment is not on the FC layout - its
        /// activation (and resume) rides upload_start for the run
        inline bool isAmendedMission (const std::string& id) const
        { return m_amended_missions.count(id) != 0; }
        /// MP-0492: every amended mission id (persisted in the run file)
        inline const std::set<std::string>& amendedMissions () const
        { return m_amended_missions; }
        /// MP-0492: how many leading fc_items a full-layout "load" put
        /// on the FC - the amended tail is never part of it, so every
        /// whole-layout "check" compares only this prefix. -1 = no
        /// package; the boot restore overrides it from the package
        /// file's "fc_base" (an amended package's own size is larger).
        inline int fcLayoutCount () const { return m_fc_layout_count; }
        inline void setFcLayoutCount (const int n) { m_fc_layout_count = n; }
        /// P2-09: a lease-guarded guided behaviour is in flight
        inline bool guidedActive() const            { return m_guided_active; }
        inline const std::string& guidedKind() const { return m_guided_kind; }
        inline int  guidedNavId() const             { return m_guided_nav_id; }
        /// P2-10: why the engine is PAUSED ("operator"|"pilot:<m>"|
        /// "fc:<m>"|"handler:<h>"), empty otherwise
        inline const std::string& pauseReason() const { return m_pause_reason; }
        /// a hold NavMode was commanded for this pause and no PAUSED mode
        /// report has contradicted it (the GCS keeps its Hold pressed)
        inline bool pauseHoldSent() const { return m_pause_hold_sent; }
        /// MP-0268: the last refused supervisor action - the shell
        /// records it here (this is the testable seam), sendStatus
        /// publishes it as the 1087 "aerr" block. Cleared by every
        /// engineTransition and by the shell before each new mutating
        /// action (a fresh refusal re-sets it).
        inline const SvActionError& actionError () const
        { return m_last_action_error; }
        inline bool hasActionError () const { return m_last_action_error.valid; }
        inline void noteActionError (const std::string& a,
                                     const std::string& text,
                                     const std::string& by)
        {
            m_last_action_error = {a, text, by, (int64_t) std::time(nullptr), true};
        }
        inline void clearActionError () { m_last_action_error = {}; }
        /// MP-0268: the shell's refusal recording - an empty sender is
        /// "local"; returns the REFUSED journal row
        inline std::string recordActionRefusal (const std::string& a,
                                                const std::string& text,
                                                const std::string& sender)
        {
            const std::string by = sender.empty() ? std::string("local") : sender;
            noteActionError(a, text, by);
            return "REFUSED " + a + ": " + text + " by " + by;
        }
        /// MP-0268: the operator actions that retire a pending refusal -
        /// pure queries (status/plan/journal) neither set nor clear
        static inline bool isMutatingAction (const std::string& a)
        {
            return a == "start" || a == "stop" || a == "pause" || a == "resume" ||
                   a == "activate" || a == "fire" || a == "guided" ||
                   a == "guided_end" || a == "clear" || a == "end_mission";
        }
        /// MP-0268: clear a pending refusal before a mutating action;
        /// true when one was cleared (the status must be re-sent)
        inline bool retireActionErrorFor (const std::string& a)
        {
            if (!isMutatingAction(a) || !hasActionError()) return false;
            clearActionError();
            return true;
        }
        /// MP-0268: the refusal in an action's command batch - the first
        /// ERROR_CMD, unless the batch transitioned (a FAULT's ERROR_CMD
        /// rides a STATUS cmd and is a fault, not a refusal)
        static inline const SvCommand* actionRefusalIn (const std::vector<SvCommand>& cmds)
        {
            const SvCommand* err = nullptr;
            for (const SvCommand& c : cmds)
            {
                if (c.kind == SvCmdKind::STATUS) return nullptr;
                if (c.kind == SvCmdKind::ERROR_CMD && err == nullptr) err = &c;
            }
            return err;
        }
        /// DE-Pilot active on the vehicle (6541 mode "dp"): DE-Pilot is the
        /// higher-level owner - resume is refused until it is disabled
        inline void setDePilotActive(const bool active) { m_depilot_active = active; }
        inline bool dePilotActive() const { return m_depilot_active; }
        inline int  pauseSeq() const                 { return m_pause_seq; }
        inline const std::string& fcMode() const     { return m_fc_mode; }
        /// P2-09: the IO layer resolved on_end to rtl/hold instead of a
        /// mission seq (paged resume fallback) - a later end parks the
        /// mission rather than awaiting an AUTO resume that never comes.
        /// `resolved` records which ("rtl"|"hold") for P2-10 expected-mode
        inline void noteGuidedOnEndResolved (const std::string& resolved)
        {
            m_guided_on_end_seq = -1;
            m_guided_on_end_name = resolved;
        }

        /// P2-08/10: the IO layer turned a pending NAV_GOTO into an
        /// upload_start - the adapter holds the vehicle in LOITER/HOLD for
        /// the upload, so those modes are legitimate until it reports AUTO
        void noteUploadStartInFlight ();

        // P2-10 handler thresholds (config sv_comm_lost_s / sv_battery_low_pct)
        inline void setCommLostS (const int s)     { m_cfg_comm_lost_s = s; }
        inline void setBatteryLowPct (const int p) { m_cfg_battery_low_pct = p; }
        /// P4B-09: the site switch (config sv_allow_auto_launch, default
        /// false) - a start:ground+auto_launch role may launch only when
        /// on; off, the activation is refused like any other disarmed one
        inline void setAllowAutoLaunch (const bool on)
        { m_allow_auto_launch = on; }
        /// P4A-11: fleet comm_lost needs "no roster message from any
        /// bound peer for sv_comm_lost_s" - the IO layer feeds the
        /// roster's newest rx stamp every tick (-1 = none heard yet)
        inline void setPeerHeardMs (const int64_t ms) { m_peer_heard_ms = ms; }

        /// P4A-11: the current operation phase ("" = none entered yet)
        inline const std::string& phaseId() const { return m_phase_id; }
        /// P4A-11: the operation ended on a fleet.end.on event (once)
        inline bool opEnded() const { return m_operation_ended; }

        /// P4B-07: sep_policy "block_new" - the IO layer's separation
        /// monitor stamps the block horizon on every journaled SEP_ALERT;
        /// maybeActivate refuses new activations while now < it
        inline void setSepBlockUntil (const int64_t until_ms)
        { if (until_ms > m_sep_block_until_ms) m_sep_block_until_ms = until_ms; }
        inline int64_t sepBlockUntil () const { return m_sep_block_until_ms; }

        bool isLatched (const std::string& name) const;
        /// P4F-01/02: age-aware latch - a sticky fact counts only when
        /// fresh enough (age_at_rx + elapsed <= max_age_s*1000); a TTL
        /// event degrades to the plain latch
        bool isLatched (const std::string& name, const int64_t max_age_s,
                        const int64_t now_ms) const;

        /// P2-06: {"step","event","since"} while holding at a gate/branch,
        /// null otherwise (status 1087 "wait" field)
        Json_de waitStatus (const int64_t now_ms) const;

        /// MP-0266: mission-relative nav progress for the 1087 "mwp"
        /// field - [current,count]: count of the svIsNavKind rows in the
        /// active mission's [seg_start..seg_end], current the 1-based
        /// index of the last nav row at/before m_current_seq (0 before
        /// the first). Null without a package, without an active
        /// mission, while a "guided:" behaviour owns the FC, or for a
        /// segment-less (sensor/upload-on-activate) mission.
        /// m_current_seq is a PACKAGE seq - the IO layer rebases FC
        /// reports through svFcSeqToPkgSeq (P2-08) - so the helper is
        /// paged-transparent.
        Json_de missionNavProgress () const;

        /// SG-05: the exact cause of the last gate/branch release this
        /// lane ran (status 1087 "rel" field; cleared on run start)
        inline const SvReleaseCause& lastRelease () const
        { return m_last_release; }

        /// run_id:activation_no:row_index (idempotent actions, P2-11)
        std::string makeActionId (const int row_index) const;

        /// push a preemption frame; > SV_STACK_MAX frames is a FAULT.
        /// SG-05: `cause` names what is preempting ("<mission> (<event>
        /// id=.. src=..)", "guided <k>") and rides the PREEMPT journal.
        std::vector<SvCommand> pushFrame (const SvFrame& frame,
                                          const std::string& cause = std::string());
        bool popFrame (SvFrame& out);

        /// P2-11: run-state snapshot in the de_run_file format. `paged`
        /// is the loaded segment when the IO layer pages missions
        /// (nullptr otherwise), `unix_s` the wall time stamp. P4F-02:
        /// `now_mono_ms` stamps the "evidence" block so a restore can
        /// fold elapsed-to-write into a fact's age.
        Json_de serializeRunState (const SvLoadedSegment* paged,
                                   const int64_t unix_s,
                                   const int64_t now_mono_ms = -1) const;

        // -------- P4F-02: the fact store --------------------------
        /// the run's evidence. CSupervisor reads it for status + sync.
        inline const CSvEvidence& evidence () const { return m_evidence; }
        /// CSupervisor stamps its boot id so a restored run can tell
        /// "same boot" (fresh facts) from "new boot" (age_unknown).
        void setBootId (const std::string& boot_id) { m_boot_id = boot_id; }

        // -------- P4A-10: condition gates ---------------------------
        /// the roster/binding view {event, from, n} terms consult - the
        /// IO layer owns the object (deploy binding + CEvRoster); the
        /// core only reads it, on the IO layer's locked thread.
        /// nullptr = no fleet view (standalone ops, tests).
        inline void setGatePeers (const ISvGatePeers* peers) { m_gate_peers = peers; }
        /// the fleet-clock snapshot the IO layer refreshes each tick
        /// (CLOCK.md T3): tq + the mono->fleet offset (the offset is
        /// ignored while tq == 0)
        inline void setFleetClock (const int tq, const int64_t offset_ms)
        { m_fleet_time_quality = tq; m_fleet_offset_ms = offset_ms; }
        /// the vehicle default nav speed (6541 "spd" on hello/health) -
        /// the arrive_at leg speed when the row's leg_speed is null;
        /// <= 0 = unknown
        inline void setDefaultNavSpeed (const double mps)
        { m_default_speed_mps = mps; }
        /// config sv_accel_s - the acceleration allowance arrive_at
        /// subtracts (and the no-speed fallback's release offset)
        inline void setAccelS (const double s)
        { if (s >= 0.0) m_accel_s = s; }
        /// while holding at an armed time gate: the mono ms its release
        /// fires (the IO layer's 20 ms near-deadline wake target);
        /// -1 = no armed time gate pending
        inline int64_t holdReleaseMonoMs () const { return m_hold_release_mono_ms; }
        /// this unit's run start (local mono) - the after_start_s base
        inline int64_t runStartMs () const { return m_run_start_ms; }
        /// P4F-05: the compiled launch envelope ("" hash/absent = the
        /// package declares no launch block). The grant store reads the
        /// hash; the shell's checks read the envelope itself.
        inline bool hasLaunchEnvelope () const
        {
            return m_package.launch.is_object() &&
                   m_package.launch.contains("envelope_hash");
        }
        inline std::string launchEnvelopeHash () const
        {
            return hasLaunchEnvelope()
                 ? m_package.launch.value("envelope_hash", std::string())
                 : std::string();
        }
        inline const SvLaunchEnvelope& launchEnvelope () const
        { return m_launch_env; }

    protected:

        /// P2-07: resolve and apply a trigger event (activate / preempt /
        /// suppress / pend while ACTIVATING). P4B-04: candidates include
        /// templates and pass through the when/once_per gate first.
        /// `seen` pins the detection to evaluate (the paused-queue replay
        /// path, D11a); nullptr resolves the newest seen event by name.
        void evaluateTriggers (const std::string& event,
                               const SvEventSeen* seen, const int64_t now_ms,
                               std::vector<SvCommand>& cmds);
        /// any mission or template whose trigger event is `name` (the
        /// paused-queue check; gates are evaluated at replay time)
        bool triggerNameMatch (const std::string& event) const;
        /// P4B-04: candidates matching `event` in priority order, the
        /// when/once_per gate applied per candidate - the first PASS wins.
        /// MP-0521: missions_only skips templates (the post-end recovery
        /// lane activates static missions only)
        SvTrigCandidate bestTriggerCandidate (const std::string& event,
                                              const Json_de& ctx,
                                              std::vector<SvCommand>& cmds,
                                              const bool missions_only = false);
        /// apply the trigger/preemption rules to a resolved candidate
        /// (mission or template; ctx is the gate's context). P4B-09:
        /// `approved_kind` is ""/"activate"/"launch" - a granted request
        /// re-entering through onActivationApproved; "launch" admits the
        /// disarmed launch path, either covers a template's approval field.
        /// P4F-05: "launch_grant" behaves like "launch" and additionally
        /// runs the launch-envelope route check before activation.
        /// MP-0518: "auto_launch" is the signed-plan decision this call
        /// itself makes (by value - the gate may set it)
        void maybeActivate (const SvTrigCandidate& cand, const std::string& cause,
                            const bool manual, const Json_de& ctx,
                            const int64_t now_ms, std::vector<SvCommand>& cmds,
                            std::string approved_kind = std::string());
        /// MP-0466 (D11b): re-evaluate the kept triggers FIFO while the
        /// lane can take a candidate - a free lane activates the first
        /// entry, an ACTIVE/ENDING one makes each compete on priority
        /// (losers re-keep); ACTIVATING/CONTINGENCY keeps them for the
        /// next drain. Runs only while the engine is RUNNING.
        void drainKeptTriggers (const int64_t now_ms, std::vector<SvCommand>& cmds);
        /// MP-0466 (D11b): keep a suppressed trigger for the next
        /// lane-free re-evaluation (bounded: SV_KEPT_TRIGGER_MAX, FIFO).
        /// MP-0500: the candidate's on_busy policy gates the keep -
        /// DROP journals and returns, REPLACE supersedes the kept
        /// entries of the same mission/template id first
        void keepTrigger (const std::string& cause, const bool manual,
                          const Json_de& ctx, const std::string& cand_id,
                          const SvOnBusy on_busy, const std::string& why,
                          std::vector<SvCommand>& cmds);
        /// the FC reported current == the awaited segment start: the
        /// activation is confirmed (clears the deadline; a guided-end
        /// resume has no nav result, so ACTIVE completes here)
        void confirmActivationStart (const int64_t now_ms,
                                     std::vector<SvCommand>& cmds);
        /// the active mission ended (end.hold / branch else standby):
        /// pop the stack and resume, or go idle when it is empty
        void completeActiveMission (const int64_t now_ms,
                                    std::vector<SvCommand>& cmds);
        /// the active mission ended in a contingency (rtl/land): the
        /// vehicle is going home - the whole stack is dropped (P2-07)
        void clearStackForContingency (const std::string& what,
                                       std::vector<SvCommand>& cmds);
        bool missionOnStack (const std::string& mission_id) const;
        /// P2-06: if current sits on a not-yet-acted hold row and its event
        /// is latched, release (gate) or branch-then (branch). P4A-10: a
        /// gate.hold carrying "cond" goes through svEvalCond instead.
        void evaluateHolds (const int64_t now_ms, std::vector<SvCommand>& cmds);
        /// P4A-10: the ctx svEvalCond needs, built from core state
        SvCondCtx condCtx (const int64_t now_ms) const;
        /// P2-06: current moved off a hold row without our release = the FC
        /// hold timer expired (timeout) or someone else jumped it
        void onHoldDeparted (const SvRow& row, const int new_seq,
                             const int64_t now_ms, std::vector<SvCommand>& cmds);
        /// branch (then|else) -> activation of the target mission.
        /// P4F-05: `approved_kind` "launch_grant" route-checks the static
        /// segment against the launch envelope before activation (hook B)
        void activateMissionById (const std::string& mission_id, const char* reason,
                                  const int64_t now_ms, std::vector<SvCommand>& cmds,
                                  const std::string& approved_kind = std::string());
        void beginActivation (const SvMission& mission, const int64_t now_ms,
                              std::vector<SvCommand>& cmds,
                              const char* reason = nullptr,
                              const std::string& approved_kind = std::string());
        /// P4B-04: instantiate a template and activate the resulting
        /// dynamic segment. Precheck/approval/generator failures journal
        /// their code and do not activate (never a FAULT). P4B-09:
        /// a non-empty `approved_kind` skips the approval field check
        /// (a granted request re-entered through onActivationApproved).
        /// P4F-05: "launch_grant" route-checks the generated segment
        /// against the launch envelope before the once key is consumed
        /// and the segment injected (hook A)
        void beginTemplateActivation (const SvTemplate& tmpl,
                                      const std::string& cause,
                                      const bool manual, const Json_de& ctx,
                                      const int64_t now_ms,
                                      std::vector<SvCommand>& cmds,
                                      const std::string& approved_kind
                                          = std::string());
        /// P4B-09: the launch gate's role condition - the package role
        /// declares start:"ground" and auto_launch:true
        bool launchRoleEligible () const
        { return m_package.role_start == "ground" && m_package.auto_launch; }
        /// MP-0518: the operation's signed opt-in for automatic physical
        /// launch - package params.allow_auto_physical === true
        bool autoPhysicalOptIn () const
        {
            return m_package.params.is_object() &&
                   m_package.params.contains("allow_auto_physical") &&
                   m_package.params["allow_auto_physical"].is_boolean() &&
                   m_package.params["allow_auto_physical"].get<bool>();
        }
        /// MP-0518: evaluate every template precheck for the automatic
        /// launch decision - fail-closed like svInstantiate's precheck
        /// step, but journals LAUNCH_AUTO / LAUNCH_AUTO_REFUSED with the
        /// evaluated evidence. True = all prechecks evaluated boolean
        /// true; the caller then activates with approved_kind
        /// "auto_launch" (prechecks still re-run inside svInstantiate)
        bool autoLaunchPrechecksPass (const SvTemplate& tmpl,
                                      const std::string& cand_id,
                                      const Json_de& ctx,
                                      std::vector<SvCommand>& cmds);
        /// route-check `items` against the launch envelope from the
        /// home position in ctx.self.pos ([lat,lng,alt] or null ->
        /// "home unknown"). ok=false fills reasons deterministically.
        SvLaunchRouteResult launchRouteCheckFor (
            const std::vector<SvFcItem>& items, const Json_de& ctx) const;
        /// the grant-launch fallback (D3): journal LAUNCH_REFUSED, then
        /// raise the ordinary live launch approval carrying the same
        /// continuation and `refused:[...]` so the shell's grant check
        /// does not re-decide this raise
        void launchRefuseFallback (const std::string& mission_id,
                                   const std::vector<std::string>& reasons,
                                   const Json_de& ctx, const bool manual,
                                   const std::string& cause,
                                   const std::string& once_key,
                                   std::vector<SvCommand>& cmds);
        /// P4B-09: append an APPROVAL_REQ command the IO layer raises on
        /// its pending table. `payload` carries the kind-specific fields
        /// (policy/mission/continuation ctx/once_key/dedup/...)
        void pushApprovalReq (std::vector<SvCommand>& cmds,
                              const std::string& kind,
                              const std::string& mission_id,
                              const Json_de& policy,
                              const Json_de& continuation,
                              const std::string& once_key,
                              const std::string& dedup,
                              const Json_de& extra = Json_de::object());
        /// P4B-05: the trigger won for an allocated template - emit
        /// ALLOC_BEGIN so the IO layer bids/coordinates/claims before
        /// instantiation (the sector ctx comes back via onAllocActivate).
        /// P4F-05: `approved_kind` rides the payload so the claim's
        /// re-entry keeps it (D7 - a granted launch must not re-ask)
        void beginAllocation (const SvTemplate& tmpl,
                              const Json_de& ctx,
                              const int cur_prio, const bool idle,
                              std::vector<SvCommand>& cmds,
                              const std::string& approved_kind = std::string());
        /// P4B-04: the expression ctx for trigger gates + instantiation:
        /// {event,target,self,op} built from the triggering envelope,
        /// the bound provider and the package op metadata
        Json_de instCtx (const SvEventSeen* ev) const;
        /// the newest stored envelope for `name` (the triggering
        /// envelope ctx.event is built from), nullptr when never seen
        const SvEventSeen* newestEventSeen (const std::string& name) const;
        /// P4B-04: consume the once_per key of an activation that
        /// actually starts ("" = nothing to consume)
        void consumeOnceKey (const std::string& key);
        /// register an instantiated segment in the package (records the
        /// static bases so a fresh run can strip the injections again)
        void injectSegment (SvDynamicSegment& seg);
        /// a fresh run drops the runtime-injected dynamic additions:
        /// fc_items/rows truncate at the recorded bases and dynamic
        /// missions leave the map
        void stripDynamicFromPackage ();
        /// run every not-yet-fired emit/action row anchored at seq (P2-05)
        void dispatchAnchored (const int seq, const std::string& on,
                               std::vector<SvCommand>& cmds);
        /// MP-0519: evaluate an action row's dispatch-time prechecks.
        /// Journals ACTION_ALLOW/ACTION_REFUSED with cause + evidence
        /// whenever the row carries prechecks; false means never dispatch.
        bool evalActionPrechecks (const SvRow& row, const int row_index,
                                  const std::string& action_id,
                                  const std::string& stage,
                                  std::vector<SvCommand>& cmds);
        void engineTransition (const SvEngineState to, std::vector<SvCommand>& cmds);
        void fault (const std::string& err, std::vector<SvCommand>& cmds);
        int  nextNavId ();
        /// P2-09: drop the guided-behaviour state (lifecycle resets)
        void clearGuided ();

        // -------- P2-10 helpers

        /// an FC command we sent expects the FC to be in one of `names`;
        /// a report of the pre-command mode inside SV_MODE_TRANSITION_MS
        /// is the in-flight transition, not a pilot override
        void expectModes (const std::set<std::string>& names, const int64_t now_ms);
        /// PAUSED with `reason` ("operator"|"pilot:<m>"|"fc:<m>"|"handler:<h>");
        /// captures pause_seq = last current seq for the resume target
        void pauseRun (const std::string& reason, std::vector<SvCommand>& cmds);
        /// a package handler fired once per run: journal-only for
        /// "continue"; "rtl"/"land" -> NavMode + PAUSED "handler:<name>"
        /// + stack cleared + CONTINGENCY
        void applyHandler (const std::string& name, const std::string& detail,
                           const int64_t now_ms, std::vector<SvCommand>& cmds);

        // -------- P4A-11 helpers

        /// an event equal to a phase's enter_on enters that phase (once
        /// per phase per run; a backwards display-order step journals a
        /// warning). Runs on every latched event - also while PAUSED.
        void evalPhases (const std::string& event,
                         std::vector<SvCommand>& cmds);
        /// enter phases[index]: PHASE journal + the local
        /// sys.phase_entered emit (never while already current)
        void enterPhase (const int index, std::vector<SvCommand>& cmds);
        /// an event in fleet.end.on ends the operation once: OP_END
        /// journal + the local sys.op_end emit + the role's then policy
        void evalOpEnd (const std::string& event, const int64_t now_ms,
                        std::vector<SvCommand>& cmds);
        /// the resolved end policy: "rtl"/"land" -> NavMode + expected
        /// mode; "hold" -> no FC command. Either way the preemption
        /// stack is dropped and the activation bookkeeping released.
        void applyOpEnd (const std::string& policy, const int64_t now_ms,
                         std::vector<SvCommand>& cmds);

        /// P2-11: every public input funnels through finish() - a batch
        /// that changed run state gets one PERSIST command appended so
        /// the IO layer rewrites de_run_file (a pure error reply does
        /// not count as a change)
        std::vector<SvCommand> finish (std::vector<SvCommand> cmds) const;

        /// P2-11: on a RUNNING restore, rows anchored between last_seq
        /// and cur_seq were passed while de_comm was down - mark them
        /// fired (never run late), journal them, and re-send only the
        /// emits (ed.late:true) since peers may wait on them at gates
        void reconcileMissedRows (const int last_seq, const int cur_seq,
                                  std::vector<SvCommand>& cmds);

    protected:

        SvPackage       m_package;
        bool            m_package_loaded = false;

        SvEngineState   m_engine = SvEngineState::NO_PACKAGE;
        SvMissionState  m_mission_state = SvMissionState::NONE;
        std::string     m_active_mission;

        std::string     m_run_id;
        int             m_activation_no = 0;    // activation of the ACTIVE
                                                // mission (restored on resume)
        int             m_activation_serial = 0; // monotonic - new activations
        int             m_nav_counter = 0;      // NAV_ADAPTER_ACTION ids
        bool            m_depilot_active = false;
        int             m_pending_nav_id = -1;
        int             m_emit_counter = 0;

        int             m_current_seq = -1;     // last MISSION_CURRENT
        std::string     m_current_step;         // manifest step of m_current_seq
        int             m_last_reached_seq = -1;

        // P2-05: manifest row indices already dispatched this activation;
        // cleared by beginActivation so a re-activation fires them again.
        std::set<int>   m_fired_rows;

        // P2-06: hold rows (by seq) already released/branched this
        // activation - a second latched event must not send a second goto
        // while the FC is still moving off the hold.
        std::set<int>   m_hold_acted;
        int64_t         m_hold_since_ms = -1;   // current became a hold seq

        // P2-06: in-flight gate release goto + retry-once state. The
        // retry re-issues the goto 1 s after a failed nav result; a second
        // failure is journaled and the FC is left to its own backstop.
        int             m_release_nav_id = -1;
        int             m_release_seq = -1;
        std::string     m_release_step;
        int64_t         m_release_retry_at_ms = -1;
        bool            m_release_retried = false;
        // SG-05: the last release's exact cause - the 1087 "rel" block
        SvReleaseCause  m_last_release;

        // P2-05: after NAV_GOTO the FC must report current == segment start
        // before this deadline or the activation is a FAULT.
        int             m_awaiting_start_seq = -1;
        int64_t         m_activation_deadline_ms = -1;
        // P2-08: paged mode - activations ride upload_start (20 s budget)
        bool            m_paged_uploads = false;

        // P4B-04: instantiation context + once_per dedup state. The
        // provider (IO layer) answers world-model targets and the
        // vehicle snapshot; the key set is shared with the sensor lane
        // and persisted with the run.
        const ISvInstCtx* m_inst_ctx = nullptr;
        std::set<std::string> m_once_keys;
        // P4B-04: every dynamic segment instantiated this run, in
        // injection order (segment-relative rows; the package copy keeps
        // the rebased ones). Persisted so a reboot rebuilds the same
        // package seq space.
        std::vector<SvDynamicSegment> m_dyn_segments;
        // P4B-04/X2: the active activation's triggering envelope
        // ({id,n,p,src,t,tgt} or null) - pushed into frames on preemption
        Json_de         m_active_trigger_event;
        // P4B-04: the package sizes before the first dynamic injection
        // this run - stripDynamicFromPackage() truncates back to them
        int             m_dyn_fc_base = -1;
        int             m_dyn_rows_base = -1;

        // MP-0492: mission ids whose FC segment was appended by a live
        // amend - not on the FC layout, so their activations ride
        // upload_start (the run flips to paged on the first one). Run
        // scoped: survives STOP/START on the same package (the FC still
        // lacks the appended items), cleared by a package load/unload.
        std::set<std::string> m_amended_missions;
        // MP-0492: count of leading fc_items the FC physically holds
        // from the last full layout load - appended amend items sit
        // after it. Preserved across onPackageAmended, reset on
        // load/unload, restored from the package file's "fc_base".
        int             m_fc_layout_count = -1;

        std::set<std::string> m_latched_events; // D5: latched for the run
        // P4F-02: the fact store. Every accepted event lands here;
        // sticky facts keep payloads + per-src recency while TTL events
        // keep only (name, src) presence - the old m_latched_events
        // semantic. isLatched() is answered by the store;
        // m_latched_events stays for the run-file "latched" field and the
        // status() that reads it.
        CSvEvidence m_evidence;
        /// the boot id CSupervisor stamped (persisted in the run file's
        /// evidence block; "" = not yet stamped -> restores mark facts
        /// age_unknown)
        std::string m_boot_id;
        // P4A-04: latched events with their envelope meta (world-model
        // seed for P4A-10/P4B-04); capped so a run cannot grow it forever
        std::deque<SvEventSeen> m_seen_events;
        /// lifetime count of seen pushes (never shrinks at the cap) -
        /// sendStatus's delta cursor for the 1087 "seen" block
        uint64_t                m_seen_total = 0;
        uint64_t                m_seen_epoch = 0;
        std::vector<SvFrame>  m_preemption_stack;

        // MP-0466 (D11b): triggers kept while the lane is busy - while a
        // mission is ACTIVATING, or while a same/higher-priority mission
        // holds the lane. FIFO, bounded (SV_KEPT_TRIGGER_MAX), drained
        // when the active mission ends or the lane frees. Replaces the
        // P2-07 one-slot pending buffer, which superseded or dropped a
        // second trigger.
        std::deque<SvKeptTrigger> m_kept_triggers;

        // P2-07: trigger events latched while PAUSED are replayed FIFO on
        // resume (max SV_PAUSED_QUEUE_MAX). Each entry keeps the whole
        // detection (D11a): a name-only queue would replay the newest
        // seen row for every queued event
        std::deque<SvEventSeen> m_paused_events;

        // P2-09: a guided behaviour pushed the active mission on the
        // stack and is flying in GUIDED under a lease. The 10 Hz tick
        // renews the lease every second while RUNNING; PAUSED/FAULT stop
        // the renewal so the adapter ends the behaviour on its own.
        bool            m_guided_active = false;
        int             m_guided_nav_id = -1;    // lease/guided_end use it
        std::string     m_guided_kind;           // goto | orbit (status mis)
        int             m_guided_on_end_seq = -1;// on_end as dispatched:
                                                 // a pkg seq, or -1 = rtl/hold
        std::string     m_guided_on_end_name;    // P2-10: "rtl"|"hold" when seq<1
        int64_t         m_guided_lease_at_ms = -1;

        // P2-10: expected-mode tracking. m_expected_modes holds the
        // mode(s) the FC may legitimately be in because WE commanded them
        // (auto for goto/upload_start, guided during a behaviour, rtl/land
        // for handlers and end_state). While empty nothing is enforced
        // except failsafe modes. m_transition_from is the mode the FC was
        // reported in at command time - a report of it within
        // SV_MODE_TRANSITION_MS is the in-flight change, not an override.
        std::set<std::string> m_expected_modes;
        std::string           m_transition_from;
        int64_t               m_mode_cmd_at_ms = -1;

        // P2-10: last reported FC state (feeds the resume gate)
        std::string     m_fc_mode;
        bool            m_fc_armed  = false;
        bool            m_fc_flying = false;
        // SU-02: a mode report (or a restore) told us the armed state -
        // flight activations are refused while disarmed only once the
        // state is actually known (a static unit never reports one)
        bool            m_fc_state_known = false;

        // P2-10: pause bookkeeping - why we paused + the last FC current
        // seq at that moment (resume goes to svResumeTarget(pause_seq));
        // the FC mode at pause + whether it changed since gate a later
        // operator hold upgrade (a round trip auto->guided->auto must
        // still read as "someone else commanded the FC")
        std::string     m_pause_reason;
        std::string     m_pause_fc_mode;
        bool            m_pause_fc_mode_dirty = false;
        /// the pause's hold NavMode is believed in force - cleared when a
        /// PAUSED mode report leaves the hold modes (someone else owns it)
        bool            m_pause_hold_sent = false;
        // MP-0268: the last refused supervisor action (1087 "aerr") -
        // engineTransition clears it so it never outlives the state it
        // described; the shell re-records per refusal
        SvActionError   m_last_action_error;
        int             m_pause_seq = -1;
        int             m_mode_nav_id = -1;    // in-flight NavMode result id

        // P2-10: package handlers - fire once per run while RUNNING
        std::set<std::string> m_handlers_fired;
        int64_t         m_comm_offline_since_ms = -1; // -1 = line online
        int64_t         m_battery_low_since_ms = -1;  // -1 = ok / unknown
        int             m_cfg_comm_lost_s     = 20;   // sv_comm_lost_s
        int             m_cfg_battery_low_pct = 25;   // sv_battery_low_pct
        // P4B-09: config sv_allow_auto_launch (default false) - the site
        // switch the disarmed launch gate checks after the role fields
        bool            m_allow_auto_launch   = false;
        // P4F-05: the parsed package.launch.envelope - filled at package
        // load (malformed/absent -> m_launch_env_ok false, grantless
        // behaviour byte-identical to P4B-09)
        SvLaunchEnvelope m_launch_env;
        bool             m_launch_env_ok    = false;
        // P4A-11: fleet comm_lost - the newest roster rx stamp of any
        /// bound peer (the IO layer feeds it every tick; -1 = none heard)
        int64_t         m_peer_heard_ms       = -1;

        // P4A-11: operation phase tracking - the current phase, its index
        // in m_package.phases (the array is display order; a backwards step
        // journals a warning) and the ids already entered this run
        std::string            m_phase_id;
        int                    m_phase_index = -1;
        std::set<std::string>  m_phase_entered;
        // P4A-11: a fleet.end.on event ended the operation - no new
        // activations, no gate releases; anchored emits still fire so
        // the ending mission can report; COMPLETED comes on disarm
        // (P2-05) or, A2, on the sensor-lane drain for a static package
        bool                   m_operation_ended = false;

        // P4B-07: sep_policy "block_new" horizon - the separation
        // monitor's 1 Hz tick stamps it (monotonic, never moves back)
        int64_t                m_sep_block_until_ms = 0;

        std::string     m_last_error;

        // P4A-10: condition gates (sv_cond.hpp). The peers view and the
        // fleet clock are IO-layer snapshots; run_start feeds
        // after_start_s; hold_release is the pending armed release
        // deadline (the supervisor's 20 ms near-deadline timer).
        const ISvGatePeers* m_gate_peers = nullptr;
        int             m_fleet_time_quality = 0;
        int64_t         m_fleet_offset_ms = 0;
        int64_t         m_run_start_ms = -1;
        double          m_default_speed_mps = 0.0;
        double          m_accel_s = 3.0;    // sv_accel_s
        int64_t         m_hold_release_mono_ms = -1;
        bool            m_time_unarmed_logged = false; // TIME_GATE_UNARMED once/hold
        bool            m_arrive_fallback_logged = false; // no-speed fallback once/hold
        // P4A-10: an arrive_at release arms an ARRIVE_ERR journal line on
        // the release target's MISSION_ITEM_REACHED
        bool            m_arrive_pending = false;
        std::string     m_arrive_step;
        int             m_arrive_seq = -1;
        int64_t         m_arrive_target_ms = 0;
        bool            m_arrive_fleet = false;
};

}
}

#endif
