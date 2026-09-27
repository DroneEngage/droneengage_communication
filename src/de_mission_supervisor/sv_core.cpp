/**
 * @file sv_core.cpp
 * @brief CSupervisorCore - pure state machine + decisions (TASK-P2-02).
 */

#include "sv_core.hpp"

using namespace de::mission_supervisor;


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
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_latched.clear();
    m_stack.clear();
    m_last_error.clear();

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
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;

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
    m_current_seq = -1;
    m_current_step.clear();
    m_last_reached_seq = -1;
    m_fired_rows.clear();
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_last_error.clear();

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


std::vector<SvCommand> CSupervisorCore::onResume ()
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

    if (m_engine == SvEngineState::RUNNING)
    {
        evaluateTriggers(name, now_ms, cmds);
        evaluateGates(now_ms, cmds);
    }
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onFcCurrent (const int seq, const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    (void) now_ms;
    if (seq == m_current_seq) return cmds;
    m_current_seq = seq;

    if (m_engine != SvEngineState::RUNNING) return cmds;

    // activation progress: the FC reporting current == segment start
    // confirms the goto took effect; the deadline is cleared.
    if (m_awaiting_start_seq >= 0 && seq == m_awaiting_start_seq)
    {
        m_awaiting_start_seq = -1;
        m_activation_deadline_ms = -1;
        cmds.push_back(SvCommand::journal("activation confirmed: current == segment start " +
                                          std::to_string(seq)));
    }

    const SvRow* row = m_pkg.rowBySeq(seq);
    const std::string step = (row != nullptr) ? row->step : "";
    if (step != m_current_step)
    {
        m_current_step = step;
        cmds.push_back(SvCommand::status());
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
                // P2-10 applies end_state - here we only report completion.
                cmds.push_back(SvCommand::journal("mission " + m.id + " completed"));
                m_active_mission.clear();
                m_mission_state = SvMissionState::NONE;
                m_current_step.clear();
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
        m_fired_rows.insert(index);

        const SvRow* row = m_pkg.rowAt(index);
        if (row == nullptr) continue;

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

    cmds.push_back(SvCommand::journal("vehicle disarmed - run " + run + " completed"));
    engineTransition(SvEngineState::COMPLETED, cmds);
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onNavResult (const int nav_id, const bool ok,
                                                   const std::string& err)
{
    std::vector<SvCommand> cmds;

    if (nav_id != m_pending_nav_id)
    {
        cmds.push_back(SvCommand::journal("nav result id=" + std::to_string(nav_id) +
                                          " ignored (no pending request)"));
        return cmds;
    }
    m_pending_nav_id = -1;

    if (m_mission_state == SvMissionState::ACTIVATING)
    {
        if (ok)
        {
            m_mission_state = SvMissionState::ACTIVE;
            cmds.push_back(SvCommand::journal("mission " + m_active_mission +
                                              " active (activation " +
                                              std::to_string(m_activation_no) + ")"));
            cmds.push_back(SvCommand::status());
        }
        else
        {
            fault("activation of mission " + m_active_mission +
                  " failed: " + err, cmds);
        }
        return cmds;
    }

    // goto/hold/... results outside activation: later tasks consume them
    if (!ok)
        cmds.push_back(SvCommand::journal("nav request id=" + std::to_string(nav_id) +
                                          " failed: " + err));
    return cmds;
}


std::vector<SvCommand> CSupervisorCore::onTick (const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    // activation deadline: result never arrived or the FC never reported
    // current == segment start (P2-05). The FAULT issues no FC command;
    // P2-10 owns the recovery policy.
    if (m_awaiting_start_seq >= 0 &&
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

    // gate/branch timers (on_timeout:else) land in P2-06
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
    const auto it = m_pkg.missions.find(mission_id);
    if (it == m_pkg.missions.end())
    {
        cmds.push_back(SvCommand::error("activate rejected: unknown mission '" +
                                        mission_id + "'"));
        return cmds;
    }
    if (m_mission_state != SvMissionState::NONE)
    {
        cmds.push_back(SvCommand::journal("activate " + mission_id +
                                          " while " + m_active_mission +
                                          " active - preemption not implemented (P2-07)"));
        return cmds;
    }
    beginActivation(it->second, now_ms, cmds);
    return cmds;
}


// ---------------------------------------------------------------- decisions

void CSupervisorCore::evaluateTriggers (const std::string& event, const int64_t now_ms,
                                        std::vector<SvCommand>& cmds)
{
    // minimal edge-triggered activation: pick the highest-priority mission
    // whose trigger matches. Priority + preemption + resume land in P2-07.
    const SvMission* best = nullptr;
    for (const auto& kv : m_pkg.missions)
    {
        const SvMission& m = kv.second;
        const bool match =
            (m.trigger.type == SvTriggerType::OP_START && event == "op.start") ||
            (m.trigger.type == SvTriggerType::EVENT    && m.trigger.event == event);
        if (!match) continue;
        if (best == nullptr || m.priority > best->priority) best = &m;
    }

    if (best == nullptr) return;

    if (m_mission_state != SvMissionState::NONE)
    {
        cmds.push_back(SvCommand::journal("trigger " + event + " -> " + best->id +
                                          " while " + m_active_mission +
                                          " active - preemption not implemented (P2-07)"));
        return;
    }

    cmds.push_back(SvCommand::journal("trigger " + event + " -> mission " + best->id));
    beginActivation(*best, now_ms, cmds);
}


void CSupervisorCore::evaluateGates (const int64_t now_ms, std::vector<SvCommand>& cmds)
{
    (void) now_ms;
    // P2-06: release the current gate/branch hold when its event is latched
    const SvRow* row = m_pkg.rowBySeq(m_current_seq);
    if (row == nullptr) return;
    if ((row->kind != "gate.hold" && row->kind != "branch.hold")) return;

    const std::string ev = row->kind == "gate.hold"
                         ? row->extraString("event")
                         : row->extraString("if_event");
    if (!ev.empty() && isLatched(ev))
        cmds.push_back(SvCommand::journal("gate " + row->step + " at seq " +
                                          std::to_string(m_current_seq) +
                                          " release not implemented (P2-06)"));
}


void CSupervisorCore::beginActivation (const SvMission& mission, const int64_t now_ms,
                                       std::vector<SvCommand>& cmds)
{
    m_active_mission = mission.id;
    m_mission_state = SvMissionState::ACTIVATING;
    ++m_activation_no;

    // a fresh activation re-arms the anchored rows (exactly once per
    // activation, not once per run)
    m_fired_rows.clear();

    cmds.push_back(SvCommand::journal("activating mission " + mission.id +
                                      " (activation " + std::to_string(m_activation_no) + ")"));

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
    // report current == seg_start within SV_ACTIVATION_TIMEOUT_MS.
    SvCommand go;
    go.kind = SvCmdKind::NAV_GOTO;
    go.nav_id = nextNavId();
    go.seq = mission.seg_start;
    go.auto_mode = true;
    m_pending_nav_id = go.nav_id;
    m_awaiting_start_seq = mission.seg_start;
    m_activation_deadline_ms = now_ms + SV_ACTIVATION_TIMEOUT_MS;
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
    j["err"] = m_last_error;
    return j;
}
