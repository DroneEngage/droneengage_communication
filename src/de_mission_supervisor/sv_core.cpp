/**
 * @file sv_core.cpp
 * @brief CSupervisorCore - pure state machine + decisions (TASK-P2-02).
 */

#include "sv_core.hpp"

using namespace de::mission_supervisor;

static bool svIsHoldKind (const std::string& kind);
static bool svIsContingencyKind (const std::string& kind);
static bool svIsNavKind (const std::string& kind);


CSupervisorCore::CSupervisorCore()
{
}


// ---------------------------------------------------------------- helpers

int CSupervisorCore::nextNavId ()
{
    return ++m_nav_counter;
}

void CSupervisorCore::engineTransition (const SvEngineState to, std::vector<SvCommand>& cmds)
{
    m_engine = to;
    cmds.push_back(SvCommand::status());
}

void CSupervisorCore::fault (const std::string& err, std::vector<SvCommand>& cmds)
{
    m_last_error = err;
    // a fault aborts any pending activation - otherwise the deadline keeps
    // ticking and a second spurious "activation timeout" FAULT fires
    m_pending_nav_id = -1;
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    if (m_mission_state == SvMissionState::ACTIVATING)
        m_mission_state = SvMissionState::NONE;
    cmds.push_back(SvCommand::journal("FAULT: " + err));
    cmds.push_back(SvCommand::error(err));
    engineTransition(SvEngineState::FAULT, cmds);
}


// ---------------------------------------------------------------- inputs

std::vector<SvCommand> CSupervisorCore::onPackageLoaded (const SvPackage& pkg)
{
    std::vector<SvCommand> cmds;

    if (m_engine == SvEngineState::RUNNING || m_engine == SvEngineState::PAUSED)
    {
        cmds.push_back(SvCommand::error("package load rejected while " +
                                        std::string(svEngineStateName(m_engine)) +
                                        " - stop the run first"));
        return cmds;
    }

    m_pkg = pkg;
    m_pkg_loaded = true;

    // fresh package: drop any previous run state
    m_run_id.clear();
    m_activation_no = 0;
    m_pending_nav_id = -1;
    m_current_seq = -1;
    m_current_step.clear();
    m_last_reached_seq = -1;
    m_fired_rows.clear();
    m_hold_acted.clear();
    m_hold_since_ms = -1;
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    m_pend_valid = false;
    m_paused_events.clear();
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_latched.clear();
    m_stack.clear();
    m_last_error.clear();
    clearGuided();

    cmds.push_back(SvCommand::journal("package loaded op=" + m_pkg.op +
                                      " role=" + m_pkg.role +
                                      " missions=" + std::to_string(m_pkg.missions.size()) +
                                      " fc_items=" + std::to_string(m_pkg.fc_items.size()) +
                                      " hash=" + m_pkg.hash));
    engineTransition(SvEngineState::READY, cmds);
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onPackageUnloaded ()
{
    std::vector<SvCommand> cmds;

    if (m_engine == SvEngineState::RUNNING || m_engine == SvEngineState::PAUSED)
    {
        cmds.push_back(SvCommand::error("package unload rejected while " +
                                        std::string(svEngineStateName(m_engine)) +
                                        " - stop the run first"));
        return cmds;
    }

    m_pkg = SvPackage();
    m_pkg_loaded = false;
    m_run_id.clear();
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_latched.clear();
    m_stack.clear();
    m_last_error.clear();
    m_current_seq = -1;
    m_current_step.clear();
    m_last_reached_seq = -1;
    m_fired_rows.clear();
    m_hold_acted.clear();
    m_hold_since_ms = -1;
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    m_pend_valid = false;
    m_paused_events.clear();
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    clearGuided();

    SvCommand un; un.kind = SvCmdKind::NAV_UNLOAD; un.nav_id = nextNavId();
    cmds.push_back(un);
    cmds.push_back(SvCommand::journal("package unloaded - v1 engine active"));
    engineTransition(SvEngineState::NO_PACKAGE, cmds);
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onStart (const std::string& run_id, const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    // READY is the normal entry; COMPLETED/STOPPED start a fresh run on the
    // same package.
    if (m_engine != SvEngineState::READY &&
        m_engine != SvEngineState::COMPLETED &&
        m_engine != SvEngineState::STOPPED)
    {
        cmds.push_back(SvCommand::error("start rejected: engine is " +
                                        std::string(svEngineStateName(m_engine)) +
                                        " (expected READY)"));
        return cmds;
    }

    m_run_id = run_id;
    m_activation_no = 0;
    m_activation_serial = 0;
    m_current_seq = -1;
    m_current_step.clear();
    m_last_reached_seq = -1;
    m_fired_rows.clear();
    m_hold_acted.clear();
    m_hold_since_ms = -1;
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    m_pend_valid = false;
    m_paused_events.clear();
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_last_error.clear();
    clearGuided();

    // D4/D5: a fresh run clears the latch, then op.start is latched so
    // gates/branches waiting on it release immediately
    m_latched.clear();
    m_latched.insert("op.start");
    m_stack.clear();

    cmds.push_back(SvCommand::journal("run " + run_id + " started"));
    engineTransition(SvEngineState::RUNNING, cmds);
    evaluateTriggers("op.start", now_ms, cmds);
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onStop ()
{
    std::vector<SvCommand> cmds;

    if (m_engine != SvEngineState::RUNNING &&
        m_engine != SvEngineState::PAUSED &&
        m_engine != SvEngineState::FAULT)
    {
        cmds.push_back(SvCommand::error("stop rejected: engine is " +
                                        std::string(svEngineStateName(m_engine))));
        return cmds;
    }

    // no FC command: the vehicle keeps flying its current mission with its
    // backstops; the operator decides what to do next (P2-10 policy)
    const std::string run = m_run_id;
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_pending_nav_id = -1;
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    m_stack.clear();
    m_hold_acted.clear();
    m_hold_since_ms = -1;
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    m_pend_valid = false;
    m_paused_events.clear();
    clearGuided();

    cmds.push_back(SvCommand::journal("run " + run + " stopped by operator"));
    engineTransition(SvEngineState::STOPPED, cmds);
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onPause ()
{
    std::vector<SvCommand> cmds;
    if (m_engine != SvEngineState::RUNNING)
    {
        cmds.push_back(SvCommand::error("pause rejected: engine is " +
                                        std::string(svEngineStateName(m_engine))));
        return cmds;
    }
    cmds.push_back(SvCommand::journal("paused"));
    engineTransition(SvEngineState::PAUSED, cmds);
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onResume (const int64_t now_ms)
{
    std::vector<SvCommand> cmds;
    if (m_engine != SvEngineState::PAUSED)
    {
        cmds.push_back(SvCommand::error("resume rejected: engine is " +
                                        std::string(svEngineStateName(m_engine))));
        return cmds;
    }
    cmds.push_back(SvCommand::journal("resumed"));
    engineTransition(SvEngineState::RUNNING, cmds);
    // P2-09: PAUSED freezes the activation deadline - restart it here.
    // If the FC already reached the awaited seq while paused (its report
    // updated m_current_seq but the confirm was skipped), confirm now.
    if (m_awaiting_start_seq >= 0)
    {
        if (m_current_seq == m_awaiting_start_seq)
            confirmActivationStart(now_ms, cmds);
        else
            m_activation_deadline_ms = now_ms +
                (m_paged_uploads ? SV_PAGED_ACTIVATION_TIMEOUT_MS
                                 : SV_ACTIVATION_TIMEOUT_MS);
    }
    // P2-07: trigger events queued while PAUSED are evaluated in order
    while (!m_paused_events.empty())
    {
        const std::string ev = m_paused_events.front();
        m_paused_events.pop_front();
        evaluateTriggers(ev, now_ms, cmds);
    }
    // an event latched while PAUSED releases a hold as soon as we resume
    evaluateHolds(now_ms, cmds);
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onEvent (const std::string& name, const Json_de& payload,
                                                 const std::string& src, const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    if (m_engine != SvEngineState::RUNNING && m_engine != SvEngineState::PAUSED)
    {
        // events outside a run are ignored - they can never release gates
        return cmds;
    }

    // D5: latched for the rest of the run
    (void) payload;    // payload rides along to emitted rows in P2-05
    m_latched.insert(name);
    cmds.push_back(SvCommand::journal("event " + name + " latched" +
                                      (src.empty() ? "" : " (from " + src + ")")));

    if (m_engine == SvEngineState::PAUSED || m_guided_active)
    {
        // P2-07: trigger events are queued FIFO and evaluated on resume;
        // P2-09: same while a guided behaviour owns the FC - the queue
        // drains when the guided behaviour ends and the mission resumes
        if (bestTriggerCandidate(name) != nullptr)
        {
            if (m_paused_events.size() < SV_PAUSED_QUEUE_MAX)
            {
                m_paused_events.push_back(name);
                cmds.push_back(SvCommand::journal("trigger " + name +
                    (m_guided_active ? " queued while guided"
                                     : " queued while paused")));
            }
            else
            {
                cmds.push_back(SvCommand::journal("trigger " + name +
                                                  " dropped - queue full"));
            }
        }
        return cmds;
    }

    evaluateTriggers(name, now_ms, cmds);
    evaluateHolds(now_ms, cmds);
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onFcCurrent (const int seq, const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    if (seq == m_current_seq) return cmds;
    const int prev_seq = m_current_seq;
    m_current_seq = seq;

    if (m_engine != SvEngineState::RUNNING)
    {
        m_hold_since_ms = -1;
        return cmds;
    }

    // P2-06: the FC moved off an un-acted hold row on its own = the hold
    // timer expired (gate/branch timeout) or someone else jumped it.
    if (prev_seq >= 0)
    {
        const SvRow* left = m_pkg.rowBySeq(prev_seq);
        if (left != nullptr && svIsHoldKind(left->kind) &&
            left->mission == m_active_mission)
        {
            onHoldDeparted(*left, seq, now_ms, cmds);
        }
    }

    // activation progress: the FC reporting current == segment start
    // confirms the goto took effect; the deadline is cleared.
    if (m_awaiting_start_seq >= 0 && seq == m_awaiting_start_seq)
        confirmActivationStart(now_ms, cmds);

    const SvRow* row = m_pkg.rowBySeq(seq);
    // P2-09: rows of another mission (a guided pseudo-mission is active,
    // or an in-flight activation still reports the old segment) never
    // update the displayed step
    const std::string step =
        (row != nullptr && row->mission == m_active_mission) ? row->step : "";
    if (step != m_current_step)
    {
        m_current_step = step;
        cmds.push_back(SvCommand::status());
    }

    // P2-06: arriving at a hold row starts the wait window; an event
    // already latched releases it immediately (R2 - either order works).
    if (row != nullptr && svIsHoldKind(row->kind) &&
        row->mission == m_active_mission &&
        m_mission_state == SvMissionState::ACTIVE &&
        m_hold_acted.find(row->seq) == m_hold_acted.end())
    {
        m_hold_since_ms = now_ms;
        cmds.push_back(SvCommand::status());
        evaluateHolds(now_ms, cmds);
    }
    else if (!svIsHoldKind(row != nullptr ? row->kind : ""))
    {
        m_hold_since_ms = -1;
    }

    // "start"-anchored emit/action rows fire when the FC starts the leg
    dispatchAnchored(seq, "start", cmds);

    if (m_mission_state == SvMissionState::ACTIVE)
    {
        const auto it = m_pkg.missions.find(m_active_mission);
        if (it != m_pkg.missions.end() && it->second.hasSegment())
        {
            const SvMission& m = it->second;
            if (row != nullptr && row->kind == "end.hold" && row->mission == m.id)
            {
                // the end.hold FC item means the mission layout finished;
                // P2-10 applies end_state - here we complete and resume any
                // preempted mission (P2-07).
                completeActiveMission(now_ms, cmds);
            }
            else if (row != nullptr && row->mission == m.id &&
                     svIsContingencyKind(row->kind))
            {
                // the FC reached the mission's end backstop - it is ending
                // in a contingency; a preempted stack is never resumed
                cmds.push_back(SvCommand::journal("mission " + m.id +
                                                  " ended in " + row->kind));
                m_mission_state = SvMissionState::CONTINGENCY;
                clearStackForContingency(m.id, cmds);
                cmds.push_back(SvCommand::status());
            }
            else if (seq < m.seg_start || seq > m.seg_end)
            {
                // report only; P2-10 owns the contingency policy
                m_last_error = "FC left the active segment (seq " +
                               std::to_string(seq) + ", mission " + m.id +
                               " is " + std::to_string(m.seg_start) + "-" +
                               std::to_string(m.seg_end) + ")";
                cmds.push_back(SvCommand::journal(m_last_error));
                cmds.push_back(SvCommand::status());
            }
        }
    }
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onFcReached (const int seq, const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    (void) now_ms;
    if (seq == m_last_reached_seq) return cmds;
    m_last_reached_seq = seq;

    if (m_engine == SvEngineState::RUNNING)
        dispatchAnchored(seq, "reached", cmds);
    return cmds;
}


void CSupervisorCore::dispatchAnchored (const int seq, const std::string& on,
                                        std::vector<SvCommand>& cmds)
{
    for (const int index : m_pkg.rowsAnchoredAt(seq, on))
    {
        // exactly once per activation
        if (m_fired_rows.find(index) != m_fired_rows.end()) continue;

        const SvRow* row = m_pkg.rowAt(index);
        if (row == nullptr) continue;

        // P2-07: anchored rows belong to the active mission only - a stale
        // current/reached report arriving after a preemption must not burn
        // the preempted mission's rows under the new activation (they are
        // re-armed by the saved fired set when the frame is resumed)
        if (row->mission != m_active_mission) continue;
        m_fired_rows.insert(index);

        if (row->kind == "emit")
        {
            SvCommand c;
            c.kind = SvCmdKind::EMIT_EVENT;
            c.name = row->extraString("event");
            c.payload = (row->hasExtra("payload") && row->extra["payload"].is_object())
                      ? row->extra["payload"]
                      : Json_de::object();
            c.nonce = m_run_id + ":e" + std::to_string(++m_emit_counter);
            cmds.push_back(c);
            cmds.push_back(SvCommand::journal("emit " + c.name +
                                              " (row " + std::to_string(index) + ")"));
        }
        else if (row->kind == "action")
        {
            SvCommand c;
            c.kind = SvCmdKind::DISPATCH_ACTION;
            c.row_index = index;
            c.action_id = makeActionId(index);
            cmds.push_back(c);
            cmds.push_back(SvCommand::journal("action " + row->extraString("do") +
                                              " id=" + c.action_id));
        }
        else
        {
            cmds.push_back(SvCommand::journal("row " + std::to_string(index) +
                                              " kind " + row->kind +
                                              " anchored at seq " + std::to_string(seq) +
                                              " not implemented"));
        }
    }
}


std::vector<SvCommand> CSupervisorCore::onVehicleDisarmed (const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    (void) now_ms;
    if (m_engine != SvEngineState::RUNNING && m_engine != SvEngineState::PAUSED)
        return cmds;

    const std::string run = m_run_id;
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_pending_nav_id = -1;
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    m_hold_acted.clear();
    m_hold_since_ms = -1;
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    m_pend_valid = false;
    m_paused_events.clear();
    clearGuided();

    cmds.push_back(SvCommand::journal("vehicle disarmed - run " + run + " completed"));
    engineTransition(SvEngineState::COMPLETED, cmds);
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onNavResult (const int nav_id, const bool ok,
                                                   const std::string& err,
                                                   const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    if (nav_id != m_pending_nav_id)
    {
        cmds.push_back(SvCommand::journal("nav result id=" + std::to_string(nav_id) +
                                          " ignored (no pending request)"));
        return cmds;
    }
    m_pending_nav_id = -1;

    // P2-09: the guided start result. A rejection (precondition refused,
    // mode not confirmed) unwinds the push so the mission continues
    // undisturbed.
    if (nav_id == m_guided_nav_id && m_guided_active)
    {
        if (ok)
        {
            cmds.push_back(SvCommand::journal("guided " + m_guided_kind +
                                              " started (lease renewing)"));
        }
        else
        {
            cmds.push_back(SvCommand::journal("guided " + m_guided_kind +
                                              " rejected: " + err));
            SvFrame f;
            if (popFrame(f))
            {
                m_active_mission = f.mission;
                m_activation_no = f.activation_no;
                m_fired_rows = f.fired_rows;
                m_hold_acted = f.hold_acted;
                m_last_reached_seq = f.last_reached_seq;
                m_mission_state = SvMissionState::ACTIVE;
            }
            clearGuided();
            cmds.push_back(SvCommand::status());
        }
        return cmds;
    }

    if (m_mission_state == SvMissionState::ACTIVATING)
    {
        if (ok)
        {
            m_mission_state = SvMissionState::ACTIVE;
            cmds.push_back(SvCommand::journal("mission " + m_active_mission +
                                              " active (activation " +
                                              std::to_string(m_activation_no) + ")"));
            cmds.push_back(SvCommand::status());

            // P2-07: a trigger event buffered while ACTIVATING is
            // evaluated now that the new mission is ACTIVE
            evaluatePending(now_ms, cmds);
        }
        else
        {
            m_pend_valid = false;
            fault("activation of mission " + m_active_mission +
                  " failed: " + err, cmds);
        }
        return cmds;
    }

    // P2-06: gate release goto - retry once after 1 s on failure; a second
    // failure is journaled and the FC is left to its own backstop.
    if (nav_id == m_release_nav_id)
    {
        m_release_nav_id = -1;
        if (ok) return cmds;
        if (!m_release_retried)
        {
            m_release_retried = true;
            m_release_retry_at_ms = now_ms + 1000;
            cmds.push_back(SvCommand::journal("gate " + m_release_step +
                                              " release failed (" + err +
                                              ") - retrying in 1 s"));
            return cmds;
        }
        cmds.push_back(SvCommand::journal("gate " + m_release_step +
                                          " release failed twice (" + err +
                                          ") - FC backstop applies"));
        cmds.push_back(SvCommand::error("gate " + m_release_step +
                                        " release failed: " + err));
        return cmds;
    }

    // goto/hold/... results outside activation: later tasks consume them
    if (!ok)
        cmds.push_back(SvCommand::journal("nav request id=" + std::to_string(nav_id) +
                                          " failed: " + err));
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onAdapterFault (const std::string& reason)
{
    std::vector<SvCommand> cmds;
    fault("nav adapter desync: " + reason, cmds);
    return cmds;
}


void CSupervisorCore::clearGuided ()
{
    m_guided_active = false;
    m_guided_nav_id = -1;
    m_guided_kind.clear();
    m_guided_on_end_seq = -1;
    m_guided_lease_at_ms = -1;
}


// ------------------------------------------------------------- P2-09

/**
 * @brief operator/behaviour request for a guided behaviour (goto|orbit).
 *  The active mission is pushed on the preemption stack exactly like a
 *  P2-07 preemption; the guided behaviour becomes "mis" in the status.
 *  on_end.seq is the P2-07 resume target (package seq) - the IO layer
 *  translates it to an FC seq or falls back to "rtl" in paged mode.
 */
std::vector<SvCommand> CSupervisorCore::onGuidedRequest (const Json_de& params,
                                                         const std::string& reason,
                                                         const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    if (m_engine != SvEngineState::RUNNING)
    {
        cmds.push_back(SvCommand::error("guided rejected: engine is " +
                                        std::string(svEngineStateName(m_engine))));
        return cmds;
    }
    if (m_guided_active)
    {
        cmds.push_back(SvCommand::error("guided rejected: a guided behaviour (" +
                                        m_active_mission + ") is already active"));
        return cmds;
    }
    if (m_mission_state != SvMissionState::ACTIVE)
    {
        cmds.push_back(SvCommand::error("guided rejected: no active mission to "
                                        "return to (" +
                                        std::string(svMissionStateName(m_mission_state)) +
                                        ")"));
        return cmds;
    }

    // validate early - the adapter validates again on the wire format
    if (!params.is_object() || !params.contains("k") || !params["k"].is_string())
    {
        cmds.push_back(SvCommand::error("guided needs 'k' (goto|orbit)"));
        return cmds;
    }
    const std::string k = params["k"].get<std::string>();
    if (k != "goto" && k != "orbit")
    {
        cmds.push_back(SvCommand::error("guided 'k' must be goto|orbit"));
        return cmds;
    }
    if (!params.contains("lat") || !params["lat"].is_number() ||
        !params.contains("lng") || !params["lng"].is_number() ||
        !params.contains("alt") || !params["alt"].is_number())
    {
        cmds.push_back(SvCommand::error("guided needs lat/lng/alt"));
        return cmds;
    }
    if (k == "orbit" &&
        (!params.contains("r") || !params["r"].is_number() ||
         params["r"].get<double>() <= 0.0))
    {
        cmds.push_back(SvCommand::error("guided orbit needs 'r' > 0"));
        return cmds;
    }
    if (!params.contains("max_s") || !params["max_s"].is_number() ||
        params["max_s"].get<double>() < 1.0 ||
        params["max_s"].get<double>() > 3600.0)
    {
        cmds.push_back(SvCommand::error("guided 'max_s' must be 1..3600"));
        return cmds;
    }

    // push the active mission like a preemption (P2-07 frame)
    SvFrame f;
    f.mission = m_active_mission;
    f.activation_no = m_activation_no;
    f.fired_rows = m_fired_rows;
    f.hold_acted = m_hold_acted;
    f.last_reached_seq = m_last_reached_seq;
    const auto it = m_pkg.missions.find(m_active_mission);
    f.resume_seq = (m_current_seq < 1 && it != m_pkg.missions.end())
                 ? it->second.seg_start
                 : svResumeTarget(m_pkg, m_current_seq);
    if (f.resume_seq < 1)
    {
        const SvRow* cur_row = m_pkg.rowBySeq(m_current_seq);
        f.ended_kind = (cur_row != nullptr) ? cur_row->kind : "unknown";
        cmds.push_back(SvCommand::journal("guided: " + f.mission +
                                          " has no resume point (in " +
                                          f.ended_kind + ") - on_end rtl"));
    }
    {
        std::vector<SvCommand> pc = pushFrame(f);
        cmds.insert(cmds.end(), pc.begin(), pc.end());
        if (m_engine == SvEngineState::FAULT) return cmds;
    }

    // the guided behaviour replaces the active mission in the status
    m_active_mission = "guided:" + k;
    m_mission_state = SvMissionState::ACTIVE;
    m_current_step.clear();
    m_hold_since_ms = -1;
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    m_pend_valid = false;
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;

    SvCommand c;
    c.kind = SvCmdKind::NAV_GUIDED;
    c.nav_id = nextNavId();
    c.payload = Json_de{{"k", k},
                        {"lat", params["lat"]},
                        {"lng", params["lng"]},
                        {"alt", params["alt"]},
                        {"max_s", params["max_s"]}};
    if (params.contains("r") && params["r"].is_number())
        c.payload["r"] = params["r"];
    if (params.contains("lease_s") && params["lease_s"].is_number())
        c.payload["lease_s"] = params["lease_s"];
    c.on_end_seq = f.resume_seq;      // package seq - rebased by the IO layer
    cmds.push_back(c);

    m_pending_nav_id = c.nav_id;
    m_guided_active = true;
    m_guided_nav_id = c.nav_id;
    m_guided_kind = k;
    m_guided_on_end_seq = f.resume_seq;
    m_guided_lease_at_ms = now_ms;

    cmds.push_back(SvCommand::journal("guided " + k + " requested" +
                                      (reason.empty() ? "" : " (" + reason + ")")));
    cmds.push_back(SvCommand::status());
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onGuidedEndRequest ()
{
    std::vector<SvCommand> cmds;
    if (!m_guided_active)
    {
        cmds.push_back(SvCommand::error("guided_end rejected: no guided behaviour active"));
        return cmds;
    }
    SvCommand c;
    c.kind = SvCmdKind::NAV_GUIDED_END;
    c.nav_id = m_guided_nav_id;
    cmds.push_back(c);
    cmds.push_back(SvCommand::journal("guided " + m_guided_kind +
                                      " end requested by operator"));
    return cmds;
}


/**
 * @brief the adapter reported the guided behaviour ended. The stack pops
 *  like a P2-07 mission completion, but no goto is sent: with an on_end
 *  seq the FC is already in AUTO heading to it, so only the verification
 *  deadline is armed. rtl/hold and pilot-mode ends park the mission.
 */
std::vector<SvCommand> CSupervisorCore::onGuidedEnded (const std::string& why,
                                                     const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    if (!m_guided_active)
    {
        cmds.push_back(SvCommand::journal("guided ended (" + why +
                                          ") ignored - none active"));
        return cmds;
    }

    const std::string kind = m_guided_kind;
    const int dispatched_seq = m_guided_on_end_seq;   // pkg seq, -1 = rtl/hold
    clearGuided();
    cmds.push_back(SvCommand::journal("guided " + kind + " ended (" + why + ")"));

    SvFrame f;
    if (!popFrame(f))
    {
        cmds.push_back(SvCommand::journal("guided ended - preemption stack empty"));
        m_active_mission.clear();
        m_mission_state = SvMissionState::NONE;
        cmds.push_back(SvCommand::status());
        return cmds;
    }

    // restore the preempted mission's activation state (as P2-07 resume)
    m_active_mission = f.mission;
    m_activation_no = f.activation_no;
    m_fired_rows = f.fired_rows;
    m_hold_acted = f.hold_acted;
    m_last_reached_seq = f.last_reached_seq;
    m_current_step.clear();
    m_hold_since_ms = -1;
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    m_pend_valid = false;

    if (dispatched_seq >= 1 && why != "mode")
    {
        // the FC is already in AUTO at the resume seq - arm only the
        // verification deadline; onFcCurrent confirms current == seq.
        // m_current_seq is reset so a report matching the pre-guided seq
        // is not deduped away before it can confirm the resume.
        m_current_seq = -1;
        m_mission_state = SvMissionState::ACTIVATING;
        m_awaiting_start_seq = f.resume_seq;
        m_activation_deadline_ms = now_ms +
            (m_paged_uploads ? SV_PAGED_ACTIVATION_TIMEOUT_MS
                             : SV_ACTIVATION_TIMEOUT_MS);
        cmds.push_back(SvCommand::journal("resuming " + f.mission + " at seq " +
                                          std::to_string(f.resume_seq) +
                                          " (guided end - FC already in AUTO)"));
        // trigger events latched while the behaviour owned the FC are
        // evaluated now (same FIFO as the PAUSED queue)
        while (!m_paused_events.empty())
        {
            const std::string ev = m_paused_events.front();
            m_paused_events.pop_front();
            evaluateTriggers(ev, now_ms, cmds);
        }
        evaluateHolds(now_ms, cmds);
    }
    else
    {
        // rtl / hold / pilot-mode end: the vehicle does not return to the
        // mission by itself - park the run until the operator decides
        m_mission_state = SvMissionState::NONE;
        cmds.push_back(SvCommand::journal("mission " + f.mission +
                                          " parked (guided ended " + why + ")"));
        if (why == "mode")
        {
            cmds.push_back(SvCommand::journal("pilot mode change - run paused "
                                              "(P2-10 policy)"));
            engineTransition(SvEngineState::PAUSED, cmds);
        }
    }
    cmds.push_back(SvCommand::status());
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onTick (const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    // activation deadline: result never arrived or the FC never reported
    // current == segment start (P2-05). The FAULT issues no FC command;
    // P2-10 owns the recovery policy. PAUSED freezes the deadline - it
    // restarts on resume (P2-09: a guided behaviour can end while the
    // run is paused; the lease expiry then resumes the FC into AUTO by
    // itself and the current report may have arrived during the pause).
    if (m_engine == SvEngineState::RUNNING &&
        m_awaiting_start_seq >= 0 &&
        m_activation_deadline_ms >= 0 &&
        now_ms > m_activation_deadline_ms)
    {
        const int seq = m_awaiting_start_seq;
        m_awaiting_start_seq = -1;
        m_activation_deadline_ms = -1;
        m_pending_nav_id = -1;
        fault("activation timeout: mission " + m_active_mission +
              " never reached seq " + std::to_string(seq), cmds);
    }

    // P2-06: retry a failed gate release once, 1 s later. Stays pending
    // while PAUSED - the engine never issues a release while paused.
    if (m_engine == SvEngineState::RUNNING &&
        m_release_retry_at_ms >= 0 && now_ms >= m_release_retry_at_ms)
    {
        m_release_retry_at_ms = -1;
        SvCommand go;
        go.kind = SvCmdKind::NAV_GOTO;
        go.nav_id = nextNavId();
        go.seq = m_release_seq;
        go.auto_mode = true;
        m_pending_nav_id = go.nav_id;
        m_release_nav_id = go.nav_id;
        cmds.push_back(go);
        cmds.push_back(SvCommand::journal("retrying gate " + m_release_step +
                                          " release to seq " +
                                          std::to_string(m_release_seq)));
    }

    // P2-09: the guided lease renews every second while RUNNING; PAUSED
    // or FAULT stops the renewal so the adapter ends the behaviour
    // safely on its own.
    if (m_guided_active && m_engine == SvEngineState::RUNNING &&
        m_guided_lease_at_ms >= 0 && now_ms - m_guided_lease_at_ms >= 1000)
    {
        m_guided_lease_at_ms = now_ms;
        SvCommand c;
        c.kind = SvCmdKind::NAV_GUIDED_LEASE;
        c.nav_id = m_guided_nav_id;
        cmds.push_back(c);
    }
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onActivateMission (const std::string& mission_id,
                                                           const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    if (m_engine != SvEngineState::RUNNING)
    {
        cmds.push_back(SvCommand::error("activate rejected: engine is " +
                                        std::string(svEngineStateName(m_engine))));
        return cmds;
    }
    if (m_guided_active)
    {
        // P2-09: the FC is in GUIDED under a lease - a mission switch has
        // to wait for the guided behaviour to end
        cmds.push_back(SvCommand::error("activate rejected: guided behaviour active"));
        return cmds;
    }
    const auto it = m_pkg.missions.find(mission_id);
    if (it == m_pkg.missions.end())
    {
        cmds.push_back(SvCommand::error("activate rejected: unknown mission '" +
                                        mission_id + "'"));
        return cmds;
    }
    // P2-07: manual activation follows the trigger rules with the
    // mission's own priority (manual missions can start only this way)
    if (it->second.id == m_active_mission)
    {
        cmds.push_back(SvCommand::journal("activate " + mission_id +
                                          " suppressed (already active)"));
        return cmds;
    }
    if (missionOnStack(mission_id))
    {
        cmds.push_back(SvCommand::journal("activate " + mission_id +
                                          " suppressed (on preemption stack)"));
        return cmds;
    }
    maybeActivate(it->second, mission_id, true, now_ms, cmds);
    return cmds;
}


// ---------------------------------------------------------------- decisions

bool CSupervisorCore::missionOnStack (const std::string& mission_id) const
{
    for (const SvFrame& f : m_stack)
        if (f.mission == mission_id) return true;
    return false;
}


const SvMission* CSupervisorCore::bestTriggerCandidate (const std::string& event) const
{
    const SvMission* best = nullptr;
    for (const auto& kv : m_pkg.missions)
    {
        const SvMission& m = kv.second;
        const bool match =
            (m.trigger.type == SvTriggerType::OP_START && event == "op.start") ||
            (m.trigger.type == SvTriggerType::EVENT    && m.trigger.event == event);
        if (!match) continue;
        if (m.id == m_active_mission) continue;       // already active
        if (missionOnStack(m.id)) continue;           // on the preemption stack
        if (best == nullptr ||
            m.priority > best->priority ||
            (m.priority == best->priority && m.seg_start < best->seg_start))
        {
            best = &m;      // ties -> the earlier segment (declaration order)
        }
    }
    return best;
}


void CSupervisorCore::evaluateTriggers (const std::string& event, const int64_t now_ms,
                                        std::vector<SvCommand>& cmds)
{
    const SvMission* cand = bestTriggerCandidate(event);
    if (cand == nullptr)
    {
        // no candidate: journal the suppression when a matching mission
        // exists but is already active or preempted on the stack
        for (const auto& kv : m_pkg.missions)
        {
            const SvMission& m = kv.second;
            const bool match =
                (m.trigger.type == SvTriggerType::OP_START && event == "op.start") ||
                (m.trigger.type == SvTriggerType::EVENT    && m.trigger.event == event);
            if (!match) continue;
            if (m.id == m_active_mission)
                cmds.push_back(SvCommand::journal("trigger " + event + " for " +
                                                  m.id + " suppressed (already active)"));
            else if (missionOnStack(m.id))
                cmds.push_back(SvCommand::journal("trigger " + event + " for " +
                                                  m.id + " suppressed (on preemption stack)"));
        }
        return;
    }
    maybeActivate(*cand, event, false, now_ms, cmds);
}


void CSupervisorCore::confirmActivationStart (const int64_t now_ms,
                                              std::vector<SvCommand>& cmds)
{
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    cmds.push_back(SvCommand::journal("activation confirmed: current == segment start " +
                                      std::to_string(m_current_seq)));
    // P2-09: a guided-end resume sends no goto, so no nav result ever
    // arrives - the current report itself completes the activation and
    // drains the pending trigger slot.
    if (m_mission_state == SvMissionState::ACTIVATING &&
        m_pending_nav_id < 0)
    {
        m_mission_state = SvMissionState::ACTIVE;
        cmds.push_back(SvCommand::journal("mission " + m_active_mission +
                                          " active (activation " +
                                          std::to_string(m_activation_no) + ")"));
        cmds.push_back(SvCommand::status());
        evaluatePending(now_ms, cmds);
    }
}


void CSupervisorCore::evaluatePending (const int64_t now_ms,
                                       std::vector<SvCommand>& cmds)
{
    if (!m_pend_valid) return;
    const std::string key = m_pend_key;
    const bool manual = m_pend_manual;
    const std::string mid = m_pend_mission;
    m_pend_valid = false;
    if (manual)
    {
        const auto it = m_pkg.missions.find(mid);
        if (it != m_pkg.missions.end())
            maybeActivate(it->second, mid, true, now_ms, cmds);
    }
    else
    {
        evaluateTriggers(key, now_ms, cmds);
    }
}


void CSupervisorCore::maybeActivate (const SvMission& cand, const std::string& cause,
                                     const bool manual, const int64_t now_ms,
                                     std::vector<SvCommand>& cmds)
{
    const char* reason = manual ? "manual" : "trigger";

    // P2-07 #6: while a goto result is awaited the trigger is held in a
    // one-slot pending buffer; a competing event replaces it only when
    // its own candidate outranks the pending one.
    if (m_mission_state == SvMissionState::ACTIVATING)
    {
        if (!m_pend_valid)
        {
            m_pend_valid = true;
            m_pend_manual = manual;
            m_pend_key = cause;
            m_pend_mission = cand.id;
            m_pend_prio = cand.priority;
            m_pend_seg = cand.seg_start;
            cmds.push_back(SvCommand::journal("trigger " + cause + " -> " +
                                              cand.id + " pending (activation in progress)"));
            return;
        }
        const bool replace =
            cand.priority > m_pend_prio ||
            (cand.priority == m_pend_prio && cand.seg_start < m_pend_seg);
        if (replace)
        {
            cmds.push_back(SvCommand::journal("trigger " + m_pend_key + " for " +
                                              m_pend_mission +
                                              " superseded by " + cand.id +
                                              " (higher priority)"));
            m_pend_manual = manual;
            m_pend_key = cause;
            m_pend_mission = cand.id;
            m_pend_prio = cand.priority;
            m_pend_seg = cand.seg_start;
        }
        else
        {
            cmds.push_back(SvCommand::journal("trigger " + cause + " for " +
                                              cand.id + " suppressed (pending " +
                                              m_pend_mission + " wins)"));
        }
        return;
    }

    if (m_mission_state == SvMissionState::NONE)
    {
        if (!manual)
            cmds.push_back(SvCommand::journal("trigger " + cause + " -> mission " + cand.id));
        activateMissionById(cand.id, reason, now_ms, cmds);
        return;
    }

    if (m_mission_state == SvMissionState::CONTINGENCY)
    {
        // the vehicle is on an rtl/land backstop - never take over
        cmds.push_back(SvCommand::journal("trigger " + cause + " for " + cand.id +
                                          " suppressed (mission in contingency)"));
        return;
    }

    // ACTIVE (or ENDING): preempt only on strictly higher priority
    const auto it = m_pkg.missions.find(m_active_mission);
    const int cur_prio = (it != m_pkg.missions.end()) ? it->second.priority : 0;
    if (cand.priority <= cur_prio)
    {
        cmds.push_back(SvCommand::journal("trigger " + cause + " for " + cand.id +
                                          " suppressed (priority " +
                                          std::to_string(cand.priority) +
                                          " <= active " + std::to_string(cur_prio) + ")"));
        return;
    }

    // preempt: park the active mission with a safe resume point (D6)
    SvFrame f;
    f.mission = m_active_mission;
    f.activation_no = m_activation_no;
    f.fired_rows = m_fired_rows;
    f.hold_acted = m_hold_acted;
    f.last_reached_seq = m_last_reached_seq;
    // no FC position yet (preempted before the first current report):
    // resume the mission at its own segment start
    f.resume_seq = (m_current_seq < 1 && it != m_pkg.missions.end())
                 ? it->second.seg_start
                 : svResumeTarget(m_pkg, m_current_seq);
    const SvRow* cur_row = m_pkg.rowBySeq(m_current_seq);
    if (f.resume_seq < 1)
    {
        f.ended_kind = (cur_row != nullptr) ? cur_row->kind : "unknown";
    }
    else if (f.resume_seq != m_current_seq && cur_row != nullptr &&
             !svIsHoldKind(cur_row->kind) && !svIsNavKind(cur_row->kind) &&
             cur_row->kind != "end.hold" && cur_row->kind != "nav.guided_flag")
    {
        // a DO row was current (should not happen - R1) - resume at the
        // positioned item before it and say so
        cmds.push_back(SvCommand::journal("warning: seq " +
                                          std::to_string(m_current_seq) + " is a " +
                                          cur_row->kind + " row - resuming " +
                                          f.mission + " at seq " +
                                          std::to_string(f.resume_seq)));
    }
    {
        std::vector<SvCommand> pc = pushFrame(f);   // overflow -> FAULT
        cmds.insert(cmds.end(), pc.begin(), pc.end());
        if (m_engine == SvEngineState::FAULT) return;
    }
    activateMissionById(cand.id, "preempt", now_ms, cmds);
}


void CSupervisorCore::completeActiveMission (const int64_t now_ms,
                                             std::vector<SvCommand>& cmds)
{
    cmds.push_back(SvCommand::journal("mission " + m_active_mission + " completed"));

    // P2-07: pop the preemption stack - resume the preempted mission at
    // its safe NAV point with its saved activation state
    SvFrame f;
    while (popFrame(f))
    {
        if (f.resume_seq < 1)
        {
            cmds.push_back(SvCommand::journal("mission " + f.mission +
                                              " not resumed (was in " +
                                              f.ended_kind + ")"));
            continue;
        }
        cmds.push_back(SvCommand::journal("resume " + f.mission + " at seq " +
                                          std::to_string(f.resume_seq)));
        m_active_mission = f.mission;
        m_activation_no = f.activation_no;      // saved activation continues
        m_fired_rows = f.fired_rows;            // anchored rows do not refire
        m_hold_acted = f.hold_acted;
        m_last_reached_seq = f.last_reached_seq;
        m_mission_state = SvMissionState::ACTIVATING;
        m_current_step.clear();
        m_hold_since_ms = -1;
        m_release_nav_id = -1;
        m_release_retry_at_ms = -1;

        SvCommand go;
        go.kind = SvCmdKind::NAV_GOTO;
        go.nav_id = nextNavId();
        go.seq = f.resume_seq;
        go.auto_mode = true;
        m_pending_nav_id = go.nav_id;
        m_awaiting_start_seq = f.resume_seq;
        m_activation_deadline_ms = now_ms +
            (m_paged_uploads ? SV_PAGED_ACTIVATION_TIMEOUT_MS
                             : SV_ACTIVATION_TIMEOUT_MS);
        cmds.push_back(go);
        cmds.push_back(SvCommand::status());
        return;
    }

    // stack empty (or only unresumable frames) - idle; P2-10 owns end_state
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_current_step.clear();
    cmds.push_back(SvCommand::status());
}


void CSupervisorCore::clearStackForContingency (const std::string& what,
                                                std::vector<SvCommand>& cmds)
{
    if (m_stack.empty()) return;
    cmds.push_back(SvCommand::journal("preemption stack cleared (" + what +
                                      " contingency) - " +
                                      std::to_string(m_stack.size()) +
                                      " preempted mission(s) not resumed"));
    m_stack.clear();
}


SvHoldDecision de::mission_supervisor::svDecideHold (const SvRow& row, const int cur_seq, const bool event_latched)
{
    SvHoldDecision d;
    if (row.seq != cur_seq) return d;          // only while CURRENT == S
    if (!event_latched) return d;

    if (row.kind == "gate.hold")
    {
        const int release = (int) row.extraInt("release", -1);
        if (release < 1) return d;
        d.kind = SvHoldDecision::Kind::RELEASE;
        d.seq = release;
        return d;
    }

    if (row.kind == "branch.hold")
    {
        const int then_seq = (int) row.extraInt("then_seq", -1);
        const std::string then = row.extraString("then");
        if (then_seq < 1 || then.empty()) return d;
        d.kind = SvHoldDecision::Kind::BRANCH;
        d.seq = then_seq;
        d.mission = then;
        return d;
    }
    return d;
}


static bool svIsHoldKind (const std::string& kind)
{
    return kind == "gate.hold" || kind == "branch.hold";
}

static bool svIsContingencyKind (const std::string& kind)
{
    return kind == "gate.contingency" || kind == "branch.contingency" ||
           kind == "end.contingency" || kind == "end.guard";
}

// positioned NAV items are the only legal resume/jump targets (R1)
static bool svIsNavKind (const std::string& kind)
{
    return kind.rfind("nav.", 0) == 0 ||
           kind == "gate.approach" || kind == "branch.approach";
}


// P2-07: see sv_core.hpp - safe resume point for a preempted mission
int de::mission_supervisor::svResumeTarget (const SvPackage& pkg, const int cur_seq)
{
    const SvRow* row = pkg.rowBySeq(cur_seq);
    if (row == nullptr) return -1;
    const std::string& k = row->kind;

    // the mission was already ending - never resume
    if (svIsContingencyKind(k)) return -1;

    if (k == "nav.guided_flag")
    {
        // resume at the nav.guided item that arms the flag (P2-09)
        for (int s = cur_seq - 1; s >= 1; --s)
        {
            const SvRow* r = pkg.rowBySeq(s);
            if (r != nullptr && r->kind == "nav.guided") return s;
        }
        return -1;
    }

    if (svIsHoldKind(k) || k == "end.hold" || !svIsNavKind(k))
    {
        // holds resume at their approach position; DO rows (set.*, or any
        // non-nav row that somehow became current) re-anchor at the last
        // positioned item before them
        for (int s = cur_seq - 1; s >= 1; --s)
        {
            const SvRow* r = pkg.rowBySeq(s);
            if (r != nullptr && svIsNavKind(r->kind)) return s;
        }
        return -1;
    }

    return cur_seq;     // a plain NAV row: re-fly the leg toward cur_seq
}


// ---------------------------------------------------------------- P2-08 paging

// see sv_core.hpp
int de::mission_supervisor::svFcSeqToPkgSeq (const int fc_seq,
                                             const SvLoadedSegment& loaded)
{
    if (fc_seq <= 0) return fc_seq;             // seq 0 = home/reset
    if (!loaded.valid) return fc_seq;
    if (fc_seq > loaded.count) return -1;       // outside the loaded segment
    return fc_seq + loaded.offset;
}


SvLoadedSegment de::mission_supervisor::svSegmentFor (const SvMission& mission)
{
    SvLoadedSegment seg;
    if (!mission.hasSegment()) return seg;
    seg.valid   = true;
    seg.mission = mission.id;
    seg.offset  = mission.seg_start - 1;
    seg.start   = mission.seg_start;
    seg.end     = mission.seg_end;
    seg.count   = mission.seg_end - mission.seg_start + 1;
    return seg;
}


const SvMission* de::mission_supervisor::svPagedStartMission (const SvPackage& pkg)
{
    const SvMission* first = nullptr;
    for (const auto& kv : pkg.missions)
    {
        const SvMission& m = kv.second;
        if (!m.hasSegment()) continue;
        if (m.trigger.type == SvTriggerType::OP_START) return &m;
        if (first == nullptr || m.seg_start < first->seg_start) first = &m;
    }
    return first;
}


SvNavPlan de::mission_supervisor::svNavPlanForSeq (const SvPackage& pkg,
                                                 const bool paged,
                                                 const SvLoadedSegment& loaded,
                                                 const int pkg_seq)
{
    SvNavPlan plan;
    if (!paged || !loaded.valid)
    {
        plan.fc_seq = pkg_seq;
        return plan;
    }
    if (pkg_seq >= loaded.start && pkg_seq <= loaded.end)
    {
        plan.fc_seq = pkg_seq - loaded.offset;   // in-segment: plain goto
        return plan;
    }
    // outside the loaded segment: the target mission's segment must be
    // uploaded, rebased to start at FC seq 1
    const SvMission* m = pkg.missionOfSeq(pkg_seq);
    if (m == nullptr || !m->hasSegment()) return plan;    // fc_seq -1 = bug
    plan.upload  = true;
    plan.mission = m;
    plan.fc_seq  = pkg_seq - (m->seg_start - 1);
    return plan;
}


// P2-09: see sv_core.hpp - the on_end policy for a guided behaviour
Json_de de::mission_supervisor::svGuidedOnEnd (const SvPackage& pkg,
                                               const bool paged,
                                               const SvLoadedSegment& loaded,
                                               const int resume_pkg_seq,
                                               std::string& note)
{
    if (resume_pkg_seq < 1)
    {
        note = "no resume point (preempted row was ending) - on_end rtl";
        return Json_de("rtl");
    }
    const SvNavPlan plan = svNavPlanForSeq(pkg, paged, loaded, resume_pkg_seq);
    if (plan.upload)
    {
        // the resumed mission's segment is not on the FC - there is
        // nothing to jump to; RTL is the backstop
        note = "paged: resume mission " +
               ((plan.mission != nullptr) ? plan.mission->id : "?") +
               " not loaded - on_end rtl";
        return Json_de("rtl");
    }
    if (plan.fc_seq < 1)
    {
        note = "resume seq outside every segment - on_end rtl";
        return Json_de("rtl");
    }
    return Json_de{{"seq", plan.fc_seq}};
}


void CSupervisorCore::evaluateHolds (const int64_t now_ms, std::vector<SvCommand>& cmds)
{
    (void) now_ms;
    if (m_engine != SvEngineState::RUNNING) return;   // PAUSED never releases
    if (m_mission_state != SvMissionState::ACTIVE) return;

    const SvRow* row = m_pkg.rowBySeq(m_current_seq);
    if (row == nullptr || !svIsHoldKind(row->kind)) return;
    if (row->mission != m_active_mission) return;
    if (m_hold_acted.find(row->seq) != m_hold_acted.end()) return;

    const std::string ev = (row->kind == "gate.hold")
                         ? row->extraString("event")
                         : row->extraString("if_event");
    const SvHoldDecision d = svDecideHold(*row, m_current_seq, isLatched(ev));
    if (d.kind == SvHoldDecision::Kind::NONE) return;

    m_hold_acted.insert(row->seq);
    m_hold_since_ms = -1;            // no longer "waiting" for the event

    if (d.kind == SvHoldDecision::Kind::RELEASE)
    {
        SvCommand go;
        go.kind = SvCmdKind::NAV_GOTO;
        go.nav_id = nextNavId();
        go.seq = d.seq;
        go.auto_mode = true;
        m_pending_nav_id = go.nav_id;
        m_release_nav_id = go.nav_id;
        m_release_seq = d.seq;
        m_release_step = row->step;
        m_release_retry_at_ms = -1;
        m_release_retried = false;
        cmds.push_back(go);
        cmds.push_back(SvCommand::journal("gate " + row->step +
                                          " released by " + ev));
        cmds.push_back(SvCommand::status());
        return;
    }

    // BRANCH: replaces the active mission (no preemption stack push)
    cmds.push_back(SvCommand::journal("branch " + row->step + " -> mission " +
                                      d.mission + " (" + ev + ")"));
    activateMissionById(d.mission, "branch", now_ms, cmds);
}


void CSupervisorCore::onHoldDeparted (const SvRow& row, const int new_seq,
                                      const int64_t now_ms, std::vector<SvCommand>& cmds)
{
    // A release/branch we commanded is expected to move the FC off the
    // hold row - the timeout/contingency checks below apply only when the
    // hold ended on its own.
    if (m_hold_acted.find(row.seq) != m_hold_acted.end()) return;

    m_hold_since_ms = -1;
    const std::string on_timeout = row.extraString("on_timeout");
    const SvRow* arrived = m_pkg.rowBySeq(new_seq);

    if (row.kind == "gate.hold")
    {
        if (arrived != nullptr && svIsContingencyKind(arrived->kind))
        {
            m_last_error.clear();
            cmds.push_back(SvCommand::journal("gate " + row.step +
                                              " timed out -> " + on_timeout));
            m_mission_state = SvMissionState::CONTINGENCY;
            clearStackForContingency("gate " + row.step, cmds);
            cmds.push_back(SvCommand::status());
            return;
        }
        if (new_seq == (int) row.extraInt("release", -1) ||
            on_timeout == "continue")
        {
            cmds.push_back(SvCommand::journal("gate " + row.step +
                                              " passed (timeout/continue)"));
            return;
        }
        cmds.push_back(SvCommand::journal("gate " + row.step +
                                          " left hold to seq " +
                                          std::to_string(new_seq)));
        return;
    }

    // branch.hold
    if (on_timeout == "else")
    {
        const std::string els = row.extraString("else");
        const int else_seq = (int) row.extraInt("else_seq", -1);
        if (els.empty() || els == "standby" || else_seq == row.seq + 1)
        {
            // FC fell through to the mission's own end.hold - the normal
            // end-of-mission path completes it.
            return;
        }
        cmds.push_back(SvCommand::journal("branch " + row.step +
                                          " timed out - else -> mission " + els));
        activateMissionById(els, "branch-else", now_ms, cmds);
        return;
    }
    if (arrived != nullptr && svIsContingencyKind(arrived->kind))
    {
        cmds.push_back(SvCommand::journal("branch " + row.step +
                                          " timed out -> " + on_timeout));
        m_mission_state = SvMissionState::CONTINGENCY;
        clearStackForContingency("branch " + row.step, cmds);
        cmds.push_back(SvCommand::status());
        return;
    }
    cmds.push_back(SvCommand::journal("branch " + row.step +
                                      " left hold to seq " +
                                      std::to_string(new_seq)));
}


void CSupervisorCore::activateMissionById (const std::string& mission_id,
                                           const char* reason,
                                           const int64_t now_ms,
                                           std::vector<SvCommand>& cmds)
{
    const auto it = m_pkg.missions.find(mission_id);
    if (it == m_pkg.missions.end())
    {
        cmds.push_back(SvCommand::journal("branch target mission '" +
                                          mission_id + "' not in package"));
        return;
    }
    beginActivation(it->second, now_ms, cmds, reason);
}


void CSupervisorCore::beginActivation (const SvMission& mission, const int64_t now_ms,
                                       std::vector<SvCommand>& cmds,
                                       const char* reason)
{
    m_active_mission = mission.id;
    m_mission_state = SvMissionState::ACTIVATING;
    m_activation_no = ++m_activation_serial;

    // a fresh activation re-arms the anchored rows and hold rows (exactly
    // once per activation, not once per run)
    m_fired_rows.clear();
    m_hold_acted.clear();
    m_hold_since_ms = -1;
    m_last_reached_seq = -1;
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    m_pend_valid = false;
    m_paused_events.clear();

    cmds.push_back(SvCommand::journal("activating mission " + mission.id +
                                      " (activation " + std::to_string(m_activation_no) +
                                      (reason != nullptr ? std::string(", ") + reason : "") +
                                      ")"));

    if (!mission.hasSegment())
    {
        // segment-less missions upload on activate (P2-08)
        cmds.push_back(SvCommand::journal("mission " + mission.id +
                                          " has no FC segment - upload-on-activate "
                                          "not implemented (P2-08)"));
        return;
    }

    // in-layout activation: jump to the segment start (never a *.hold -
    // the compiler guarantees segment.start is a NAV item). The FC must
    // report current == seg_start within the activation deadline. In paged
    // mode the IO layer turns this into an upload_start when the segment
    // is not loaded, so the deadline covers the adapter's 20 s budget.
    SvCommand go;
    go.kind = SvCmdKind::NAV_GOTO;
    go.nav_id = nextNavId();
    go.seq = mission.seg_start;
    go.auto_mode = true;
    m_pending_nav_id = go.nav_id;
    m_awaiting_start_seq = mission.seg_start;
    m_activation_deadline_ms = now_ms +
        (m_paged_uploads ? SV_PAGED_ACTIVATION_TIMEOUT_MS
                         : SV_ACTIVATION_TIMEOUT_MS);
    cmds.push_back(go);
    cmds.push_back(SvCommand::status());
}


// ---------------------------------------------------------------- stack / ids

std::vector<SvCommand> CSupervisorCore::pushFrame (const SvFrame& frame)
{
    std::vector<SvCommand> cmds;
    m_stack.push_back(frame);
    if ((int) m_stack.size() > SV_STACK_MAX)
    {
        fault("preemption stack overflow (> " + std::to_string(SV_STACK_MAX) +
              " frames)", cmds);
        return cmds;
    }
    cmds.push_back(SvCommand::journal("preempted " + frame.mission +
                                      " resume_seq=" + std::to_string(frame.resume_seq)));
    return cmds;
}

bool CSupervisorCore::popFrame (SvFrame& out)
{
    if (m_stack.empty()) return false;
    out = m_stack.back();
    m_stack.pop_back();
    return true;
}

std::string CSupervisorCore::makeActionId (const int row_index) const
{
    return m_run_id + ":" + std::to_string(m_activation_no) + ":" +
           std::to_string(row_index);
}

bool CSupervisorCore::isLatched (const std::string& name) const
{
    return m_latched.find(name) != m_latched.end();
}


Json_de CSupervisorCore::waitStatus (const int64_t now_ms) const
{
    if (m_hold_since_ms < 0) return Json_de();
    const SvRow* row = m_pkg.rowBySeq(m_current_seq);
    if (row == nullptr || !svIsHoldKind(row->kind)) return Json_de();
    if (m_hold_acted.find(row->seq) != m_hold_acted.end()) return Json_de();

    Json_de j;
    j["step"] = row->step;
    j["event"] = (row->kind == "gate.hold") ? row->extraString("event")
                                          : row->extraString("if_event");
    j["since"] = (now_ms - m_hold_since_ms) / 1000;
    return j;
}


Json_de CSupervisorCore::serializeRunState () const
{
    Json_de j;
    j["run"] = m_run_id;
    j["st"] = svEngineStateName(m_engine);
    j["mis"] = m_active_mission;
    j["mst"] = svMissionStateName(m_mission_state);
    j["seq"] = m_current_seq;
    j["step"] = m_current_step;
    j["reached"] = m_last_reached_seq;
    j["act"] = m_activation_no;
    j["latched"] = m_latched;
    Json_de stack = Json_de::array();
    for (const SvFrame& f : m_stack)
        stack.push_back({{"mis", f.mission},
                         {"resume_seq", f.resume_seq},
                         {"act", f.activation_no}});
    j["stack"] = stack;
    j["guided"] = m_guided_active;      // P2-09
    j["err"] = m_last_error;
    return j;
}
