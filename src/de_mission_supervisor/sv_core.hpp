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
#include <set>
#include <string>
#include <vector>

#include "sv_types.hpp"
#include "sv_commands.hpp"

namespace de
{
namespace mission_supervisor
{

/**
 * @brief P2-06 pure hold decision: while MISSION_CURRENT == row.seq.
 *  NONE    - keep waiting (event not latched, or not at the hold)
 *  RELEASE - gate.hold -> NavGoto{seq} (the compiled release target)
 *  BRANCH  - branch.hold -> NavGoto{seq} + activate mission `mission`
 *            (row.then_seq / row.then for the if_event path; the else
 *            path comes from the FC timeout transition, not decideHold)
 */
struct SvHoldDecision
{
    enum class Kind { NONE, RELEASE, BRANCH } kind = Kind::NONE;
    int seq = -1;
    std::string mission;
};

SvHoldDecision svDecideHold (const SvRow& row, int cur_seq, bool event_latched);


class CSupervisorCore
{
    public:

        CSupervisorCore();

    public:

        // ---------------- inputs (each returns commands for the IO layer)

        /// NO_PACKAGE/READY/COMPLETED/STOPPED/FAULT -> READY.
        /// RUNNING/PAUSED -> rejected with an Error command.
        std::vector<SvCommand> onPackageLoaded (const SvPackage& pkg);

        /// back to v1: READY/COMPLETED/STOPPED/FAULT -> NO_PACKAGE.
        std::vector<SvCommand> onPackageUnloaded ();

        /// READY/COMPLETED/STOPPED -> RUNNING; clears the latch, starts a run,
        /// feeds "op.start".
        std::vector<SvCommand> onStart (const std::string& run_id, const int64_t now_ms);

        /// RUNNING/PAUSED/FAULT -> STOPPED; no FC command (the vehicle keeps
        /// flying its current FC mission with its backstops).
        std::vector<SvCommand> onStop ();

        std::vector<SvCommand> onPause ();      // RUNNING -> PAUSED
        std::vector<SvCommand> onResume (const int64_t now_ms);   // PAUSED -> RUNNING

        /// latch the event for the rest of the run (D5); evaluate triggers
        /// and gates while RUNNING
        std::vector<SvCommand> onEvent (const std::string& name, const Json_de& payload,
                                        const std::string& src, const int64_t now_ms);

        std::vector<SvCommand> onFcCurrent (const int seq, const int64_t now_ms);
        std::vector<SvCommand> onFcReached (const int seq, const int64_t now_ms);
        std::vector<SvCommand> onNavResult (const int nav_id, const bool ok, const std::string& err,
                                            const int64_t now_ms);
        std::vector<SvCommand> onTick (const int64_t now_ms);

        /// mode status edge: a disarm during a run -> COMPLETED (P2-05)
        std::vector<SvCommand> onVehicleDisarmed (const int64_t now_ms);

        /// operator "activate <mission>" action (manual trigger)
        std::vector<SvCommand> onActivateMission (const std::string& mission_id, const int64_t now_ms);

        // ---------------- state access

        inline SvEngineState engineState() const  { return m_engine; }
        inline SvMissionState missionState() const { return m_mission_state; }
        inline const std::string& runId() const   { return m_run_id; }
        inline const std::string& activeMissionId() const { return m_active_mission; }
        inline const std::string& lastError() const { return m_last_error; }
        inline int currentSeq() const             { return m_current_seq; }
        inline const std::string& currentStep() const { return m_current_step; }
        inline int lastReachedSeq() const         { return m_last_reached_seq; }
        inline int pendingNavId() const           { return m_pending_nav_id; }
        inline int activationNo() const           { return m_activation_no; }
        inline bool hasPackage() const            { return m_pkg_loaded; }
        inline const SvPackage& package() const   { return m_pkg; }
        inline const std::set<std::string>& latched() const { return m_latched; }
        inline const std::vector<SvFrame>& stack() const    { return m_stack; }

        bool isLatched (const std::string& name) const;

        /// P2-06: {"step","event","since"} while holding at a gate/branch,
        /// null otherwise (status 1087 "wait" field)
        Json_de waitStatus (const int64_t now_ms) const;

        /// run_id:activation_no:row_index (idempotent actions, P2-11)
        std::string makeActionId (const int row_index) const;

        /// push a preemption frame; > SV_STACK_MAX frames is a FAULT
        std::vector<SvCommand> pushFrame (const SvFrame& frame);
        bool popFrame (SvFrame& out);

        /// run-state snapshot for persistence (P2-11)
        Json_de serializeRunState () const;

    protected:

        void evaluateTriggers (const std::string& event, const int64_t now_ms,
                               std::vector<SvCommand>& cmds);
        /// P2-06: if current sits on a not-yet-acted hold row and its event
        /// is latched, release (gate) or branch-then (branch)
        void evaluateHolds (const int64_t now_ms, std::vector<SvCommand>& cmds);
        /// P2-06: current moved off a hold row without our release = the FC
        /// hold timer expired (timeout) or someone else jumped it
        void onHoldDeparted (const SvRow& row, const int new_seq,
                             const int64_t now_ms, std::vector<SvCommand>& cmds);
        /// branch (then|else) -> activation of the target mission
        void activateMissionById (const std::string& mission_id, const char* reason,
                                  const int64_t now_ms, std::vector<SvCommand>& cmds);
        void beginActivation (const SvMission& mission, const int64_t now_ms,
                              std::vector<SvCommand>& cmds,
                              const char* reason = nullptr);
        /// run every not-yet-fired emit/action row anchored at seq (P2-05)
        void dispatchAnchored (const int seq, const std::string& on,
                               std::vector<SvCommand>& cmds);
        void engineTransition (const SvEngineState to, std::vector<SvCommand>& cmds);
        void fault (const std::string& err, std::vector<SvCommand>& cmds);
        int  nextNavId ();

    protected:

        SvPackage       m_pkg;
        bool            m_pkg_loaded = false;

        SvEngineState   m_engine = SvEngineState::NO_PACKAGE;
        SvMissionState  m_mission_state = SvMissionState::NONE;
        std::string     m_active_mission;

        std::string     m_run_id;
        int             m_activation_no = 0;    // increments per activation
        int             m_nav_counter = 0;      // NAV_ADAPTER_ACTION ids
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

        // P2-05: after NAV_GOTO the FC must report current == segment start
        // before this deadline or the activation is a FAULT.
        int             m_awaiting_start_seq = -1;
        int64_t         m_activation_deadline_ms = -1;

        std::set<std::string> m_latched;        // D5: latched for the run
        std::vector<SvFrame>  m_stack;          // preemption stack
        std::string     m_last_error;
};

}
}

#endif
