/**
 * @file sv_core.cpp
 * @brief CSupervisorCore - pure state machine + decisions (TASK-P2-02).
 */

#include "sv_core.hpp"
#include "sv_package_io.hpp"
#include "inst/de_inst.hpp"

using namespace de::mission_supervisor;

static bool svIsHoldKind (const std::string& kind);
static bool svIsContingencyKind (const std::string& kind);
static bool svIsNavKind (const std::string& kind);

/// VG-04: the effective approval spec for an action row - the row's own
/// `approval` when present; for a `payload.*` action the documented
/// schema default is "operator", so a package that carries none still
/// fails safe instead of auto-dispatching. Anything else defaults to
/// null (auto, ungated)
static Json_de svEffectiveActionApproval (const SvRow& row)
{
    if (row.hasExtra("approval")) return row.extra["approval"];
    if (row.extraString("do").rfind("payload.", 0) == 0)
        return Json_de("operator");
    return Json_de(nullptr);
}

/// P4B-05: the template carries an `allocate` spec (stored verbatim by
/// the package model; an empty object still counts as allocated)
static bool svTemplateIsAllocated (const SvTemplate& t)
{
    return t.allocate.is_object() && !t.allocate.is_null();
}

/// SG-05: the {id,src} pair of ctx["event"] ("" each when absent) - the
/// exact firing envelope a mission switch journals as its cause
static std::pair<std::string, std::string> svCtxEventIdSrc (const Json_de& ctx)
{
    std::string id, src;
    if (ctx.contains("event") && ctx["event"].is_object())
    {
        const Json_de& e = ctx["event"];
        if (e.contains("id") && e["id"].is_string())
            id = e["id"].get<std::string>();
        if (e.contains("src") && e["src"].is_string())
            src = e["src"].get<std::string>();
    }
    return {id, src};
}


/// MP-0519: journal tokens are single whitespace-free fields.
static std::string svJournalToken (const std::string& text, const char* empty = "-")
{
    if (text.empty()) return empty;
    std::string out = text;
    for (char& c : out)
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') c = '_';
    return out;
}


/// MP-0519: the inner text of a "${…}" expression field, mirroring
/// svInstEvalTemplateExpr's bare-string belt.
static std::string svActionExprInner (const std::string& src)
{
    const bool wrapped = src.size() >= 3 && src[0] == '$' && src[1] == '{' &&
                         src.back() == '}';
    return wrapped ? src.substr(2, src.size() - 3) : src;
}


/// MP-0519: compact surface form of one AST node. This is evidence text,
/// not a parser input — binary nodes keep parentheses so the journal is
/// unambiguous.
static std::string svExprEvidenceRender (const de::expr::ExprNode& node)
{
    switch (node.kind)
    {
        case de::expr::ExprKind::Num:   return Json_de(node.num).dump();
        case de::expr::ExprKind::Str:   return Json_de(node.text).dump();
        case de::expr::ExprKind::Bool:  return node.boolean ? "true" : "false";
        case de::expr::ExprKind::Null:  return "null";
        case de::expr::ExprKind::Name:  return node.text;
        case de::expr::ExprKind::Member:
            return node.args.empty() ? node.text
                 : svExprEvidenceRender(node.args[0]) + "." + node.text;
        case de::expr::ExprKind::Index:
            return node.args.empty() ? "[]"
                 : svExprEvidenceRender(node.args[0]) + "[" +
                   std::to_string(node.index) + "]";
        case de::expr::ExprKind::Arr:
        {
            std::string out = "[";
            for (size_t i = 0; i < node.args.size(); ++i)
            {
                if (i != 0) out += ",";
                out += svExprEvidenceRender(node.args[i]);
            }
            return out + "]";
        }
        case de::expr::ExprKind::Un:
            return node.args.empty() ? node.text
                 : node.text + svExprEvidenceRender(node.args[0]);
        case de::expr::ExprKind::Bin:
            return node.args.size() < 2 ? node.text
                 : "(" + svExprEvidenceRender(node.args[0]) + " " + node.text +
                   " " + svExprEvidenceRender(node.args[1]) + ")";
        case de::expr::ExprKind::Call:
        {
            std::string out = node.text + "(";
            for (size_t i = 0; i < node.args.size(); ++i)
            {
                if (i != 0) out += ",";
                out += svExprEvidenceRender(node.args[i]);
            }
            return out + ")";
        }
    }
    return "?";
}


/// MP-0519: evidence values stay compact. Large arrays/objects (target
/// tables, polygons) keep a byte-size marker instead of flooding the journal.
static Json_de svExprEvidenceValue (const Json_de& value)
{
    if (value.is_string() && value.get<std::string>().size() > 120)
        return value.get<std::string>().substr(0, 117) + "...";
    if (!value.is_array() && !value.is_object()) return value;
    const std::string dump = value.dump();
    if (dump.size() <= 160) return value;
    return std::string("<json ") + std::to_string(dump.size()) + "B>";
}


/// MP-0519: collect the evaluated member/index/call subexpressions of one
/// precheck. This re-evaluates pure AST fragments only for the journal;
/// control flow never depends on it.
static void svExprCollectInputs (const de::expr::ExprNode& node, const Json_de& ctx,
                                 Json_de& inputs)
{
    if (node.kind == de::expr::ExprKind::Member ||
        node.kind == de::expr::ExprKind::Index ||
        node.kind == de::expr::ExprKind::Call)
    {
        const std::string key = svExprEvidenceRender(node);
        if (!key.empty() && !inputs.contains(key))
        {
            const de::expr::ExprResult r = de::expr::eval(node, ctx);
            if (r.ok) inputs[key] = svExprEvidenceValue(r.value);
            else inputs[key] = Json_de{{"err", r.error}, {"at", r.path}};
        }
    }
    for (const de::expr::ExprNode& child : node.args)
        svExprCollectInputs(child, ctx, inputs);
}


/// MP-0519: one evaluated precheck's journal object.
static Json_de svActionPrecheckEvidence (const int index, const std::string& src,
                                         const de::expr::ExprResult& result,
                                         const Json_de& ctx)
{
    const std::string inner = svActionExprInner(src);
    Json_de inputs = Json_de::object();
    const de::expr::ExprParseResult parsed = de::expr::parse(inner);
    if (parsed.ok) svExprCollectInputs(parsed.ast, ctx, inputs);

    Json_de item = {{"i", index}, {"x", inner}, {"in", inputs}};
    if (result.ok) item["r"] = svExprEvidenceValue(result.value);
    else
    {
        item["r"] = nullptr;
        item["err"] = result.error;
        item["at"] = result.path;
    }
    return item;
}


/// MP-0519: cap one evidence array. Individual input values are already
/// compact; this final cap protects the journal from a pathological hand-built
/// package while keeping the line readable.
static std::string svActionEvidenceDump (const Json_de& evidence)
{
    const std::string dump = evidence.dump();
    if (dump.size() <= 1200) return dump;
    return dump.substr(0, 1197) + "...";
}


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
    // MP-0268: an engine state change retires any recorded action
    // refusal - "pause rejected: engine is PAUSED" must not outlive the
    // state it described
    m_last_action_error = {};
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
    // P2-10 FAULT policy: no more FC commands, lease renewal stops, the
    // vehicle keeps whatever FC behaviour/backstop is already active -
    // the Supervisor never removes an FC backstop.
    clearGuided();
    m_expected_modes.clear();
    m_transition_from.clear();
    m_mode_nav_id = -1;
    cmds.push_back(SvCommand::journal("FAULT: " + err));
    cmds.push_back(SvCommand::error(err));
    engineTransition(SvEngineState::FAULT, cmds);
}


std::vector<SvCommand> CSupervisorCore::finish (std::vector<SvCommand> cmds) const
{
    // P2-11: a batch that touched run state carries one PERSIST - the IO
    // layer rewrites de_run_file. A pure error reply mutates nothing and
    // does not persist.
    for (const SvCommand& c : cmds)
    {
        if (c.kind != SvCmdKind::ERROR_CMD)
        {
            SvCommand p;
            p.kind = SvCmdKind::PERSIST;
            cmds.push_back(p);
            break;
        }
    }
    return cmds;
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
        return finish(std::move(cmds));
    }

    m_package = pkg;
    m_package_loaded = true;
    // MP-0492: a fresh package's whole static layout is what a full
    // "load" puts on the FC - appended amend items never are
    m_fc_layout_count = (int) pkg.fc_items.size();
    // P4F-05: the launch envelope parses once at load - a package whose
    // launch block is absent/malformed behaves exactly like P4B-09
    // (the grant store's no_envelope reject covers it)
    m_launch_env = SvLaunchEnvelope();
    m_launch_env_ok =
        m_package.launch.is_object() &&
        m_package.launch.contains("envelope") &&
        svLaunchEnvelopeFromJson(m_package.launch["envelope"], m_launch_env);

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
    m_kept_triggers.clear();
    m_paused_events.clear();
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_latched_events.clear();
    m_preemption_stack.clear();
    m_last_error.clear();
    clearGuided();
    // P2-10
    m_expected_modes.clear();
    m_transition_from.clear();
    m_pause_reason.clear();
    m_pause_fc_mode.clear();
    m_pause_fc_mode_dirty = false;
    m_pause_hold_sent = false;
    m_pause_seq = -1;
    m_mode_nav_id = -1;
    m_handlers_fired.clear();
    m_battery_low_since_ms = -1;
    m_evidence.clear();                   // P4F-02: facts die with the run
    // P4A-10
    m_run_start_ms = -1;
    m_hold_release_mono_ms = -1;
    m_time_unarmed_logged = false;
    m_arrive_fallback_logged = false;
    m_arrive_pending = false;
    // P4A-11
    m_phase_id.clear();
    m_phase_index = -1;
    m_phase_entered.clear();
    m_operation_ended = false;
    m_last_release = SvReleaseCause();       // SG-05
    // P4B-04
    m_once_keys.clear();
    m_dyn_segments.clear();
    m_active_trigger_event = Json_de(nullptr);
    m_dyn_fc_base = -1;
    m_dyn_rows_base = -1;
    // MP-0492: a fresh package upload puts every segment on the FC -
    // nothing rides upload_start for an amend anymore
    m_amended_missions.clear();
    // m_comm_offline_since_ms / m_fc_* survive a reload - they are the
    // physical line/vehicle state, not run state

    cmds.push_back(SvCommand::journal("package loaded op=" + m_package.operation_name +
                                      " role=" + m_package.role +
                                      " missions=" + std::to_string(m_package.missions.size()) +
                                      " fc_items=" + std::to_string(m_package.fc_items.size()) +
                                      " hash=" + m_package.hash));
    engineTransition(SvEngineState::READY, cmds);
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onPackageAmended (
        const SvPackage& pkg, const std::set<std::string>& appended_missions)
{
    std::vector<SvCommand> cmds;

    if (!m_package_loaded)
    {
        cmds.push_back(SvCommand::error("amend rejected: no package"));
        return finish(std::move(cmds));
    }
    const SvEngineState st = m_engine;
    if (st != SvEngineState::RUNNING && st != SvEngineState::PAUSED)
    {
        cmds.push_back(SvCommand::error("amend rejected: engine is " +
                                        std::string(svEngineStateName(st))));
        return finish(std::move(cmds));
    }

    const std::string old_hash = m_package.hash;

    // swap the package content field-by-field. The missions map is
    // updated per node (operator[] on an existing key keeps the node
    // address) because the sensor lane holds const SvMission* into it;
    // dynamic instances are not part of pkg.missions and stay untouched.
    m_package.hash            = pkg.hash;
    m_package.operation_name  = pkg.operation_name;
    m_package.role            = pkg.role;
    m_package.vehicle_type    = pkg.vehicle_type;
    m_package.operation_hash  = pkg.operation_hash;
    m_package.has_fleet       = pkg.has_fleet;
    m_package.fleet           = pkg.fleet;
    m_package.phases          = pkg.phases;
    m_package.op_end          = pkg.op_end;
    m_package.required_caps   = pkg.required_caps;
    m_package.fc_items        = pkg.fc_items;
    m_package.rows            = pkg.rows;
    m_package.events          = pkg.events;
    m_package.handlers        = pkg.handlers;
    m_package.fences          = pkg.fences;
    m_package.templates       = pkg.templates;
    m_package.area            = pkg.area;
    m_package.alt_layers      = pkg.alt_layers;
    m_package.confirm         = pkg.confirm;
    m_package.params          = pkg.params;
    m_package.role_start      = pkg.role_start;
    m_package.auto_launch     = pkg.auto_launch;
    m_package.launch          = pkg.launch;
    m_package.role_layer      = pkg.role_layer;
    m_package.reserved_layers = pkg.reserved_layers;
    for (const auto& kv : pkg.missions)
        m_package.missions[kv.first] = kv.second;
    // the merged doc has no dynamic content - drop the stale injected
    // missions (their seg ranges point into the pre-amend seq space);
    // injectSegment re-creates them at the new static end below
    for (auto it = m_package.missions.begin(); it != m_package.missions.end();)
        it = it->second.is_dynamic ? m_package.missions.erase(it)
                                   : std::next(it);
    m_package.buildIndexes();

    // the appended amend items sit between the base layout and the
    // dynamic suffix: re-inject every dynamic segment at the new static
    // end so the package seq space matches what the run file persists
    m_dyn_fc_base = -1;
    m_dyn_rows_base = -1;
    for (SvDynamicSegment& seg : m_dyn_segments)
        injectSegment(seg);

    // run-scoped: appended segments stay off the FC layout until the run
    // ends or a fresh package load replaces them (a second amend unions)
    m_amended_missions.insert(appended_missions.begin(),
                              appended_missions.end());

    cmds.push_back(SvCommand::journal(
        "package amended " + old_hash + " -> " + pkg.hash +
        " (run " + m_run_id + ")"));
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onPackageUnloaded ()
{
    std::vector<SvCommand> cmds;

    if (m_engine == SvEngineState::RUNNING || m_engine == SvEngineState::PAUSED)
    {
        cmds.push_back(SvCommand::error("package unload rejected while " +
                                        std::string(svEngineStateName(m_engine)) +
                                        " - stop the run first"));
        return finish(std::move(cmds));
    }

    m_package = SvPackage();
    m_package_loaded = false;
    m_fc_layout_count = -1;                 // MP-0492
    m_launch_env = SvLaunchEnvelope();      // P4F-05
    m_launch_env_ok = false;
    m_run_id.clear();
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_latched_events.clear();
    m_evidence.clear();
    m_preemption_stack.clear();
    m_last_error.clear();
    m_current_seq = -1;
    m_current_step.clear();
    m_last_reached_seq = -1;
    m_fired_rows.clear();
    m_hold_acted.clear();
    m_hold_since_ms = -1;
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    m_kept_triggers.clear();
    m_paused_events.clear();
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    clearGuided();
    m_expected_modes.clear();
    m_transition_from.clear();
    m_pause_reason.clear();
    m_pause_fc_mode.clear();
    m_pause_fc_mode_dirty = false;
    m_pause_hold_sent = false;
    m_pause_seq = -1;
    m_mode_nav_id = -1;
    m_handlers_fired.clear();
    m_battery_low_since_ms = -1;
    // P4A-10
    m_run_start_ms = -1;
    m_hold_release_mono_ms = -1;
    m_time_unarmed_logged = false;
    m_arrive_fallback_logged = false;
    m_arrive_pending = false;
    // P4A-11
    m_phase_id.clear();
    m_phase_index = -1;
    m_phase_entered.clear();
    m_operation_ended = false;
    m_last_release = SvReleaseCause();       // SG-05
    // P4B-04
    m_once_keys.clear();
    m_dyn_segments.clear();
    m_active_trigger_event = Json_de(nullptr);
    m_dyn_fc_base = -1;
    m_dyn_rows_base = -1;
    m_amended_missions.clear();              // MP-0492

    SvCommand un; un.kind = SvCmdKind::NAV_UNLOAD; un.nav_id = nextNavId();
    cmds.push_back(un);
    cmds.push_back(SvCommand::journal("package unloaded"));
    engineTransition(SvEngineState::NO_PACKAGE, cmds);
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onStart (const std::string& run_id, const int64_t now_ms,
                                                 const std::string& first_mission)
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
        return finish(std::move(cmds));
    }
    const SvMission* first = nullptr;
    if (!first_mission.empty())
    {
        const auto it = m_package.missions.find(first_mission);
        if (it == m_package.missions.end())
        {
            cmds.push_back(SvCommand::error("start rejected: unknown mission '" +
                                            first_mission + "'"));
            return finish(std::move(cmds));
        }
        first = &it->second;
    }

    m_run_id = run_id;
    // P4A-10: this unit's run start is the after_start_s base (local
    // monotonic - the relative gates keep working while tq == 0)
    m_run_start_ms = now_ms;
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
    m_kept_triggers.clear();
    m_paused_events.clear();
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_last_error.clear();
    clearGuided();
    // P2-10: a fresh run re-arms the handlers; the FC/comm state survives
    m_expected_modes.clear();
    m_transition_from.clear();
    m_pause_reason.clear();
    m_pause_fc_mode.clear();
    m_pause_fc_mode_dirty = false;
    m_pause_hold_sent = false;
    m_pause_seq = -1;
    m_mode_nav_id = -1;
    m_handlers_fired.clear();
    m_battery_low_since_ms = -1;

    // D4/D5: a fresh run clears the latch, then op.start is latched so
    // gates/branches waiting on it release immediately
    m_latched_events.clear();
    m_latched_events.insert("op.start");
    // P4F-02: op.start is evidence too (a locally-emitted signal entry)
    m_evidence.clear();
    {
        SvFact f;
        f.name = "op.start";
        f.source_party  = "";                // locally emitted - no fleet src
        f.sticky = m_package.isStickyEvent("op.start");
        f.rx_mono_ms = now_ms;
        m_evidence.add(f);
    }
    m_seen_events.clear();               // P4A-04: fresh run, fresh log
    ++m_seen_epoch;                      // the GCS cursor restarts
    m_preemption_stack.clear();
    // P4B-04: a fresh run drops the previous run's dynamic segments and
    // once_per keys - the package strips back to its static layout
    stripDynamicFromPackage();
    // P4A-10
    m_hold_release_mono_ms = -1;
    m_time_unarmed_logged = false;
    m_arrive_fallback_logged = false;
    m_arrive_pending = false;
    // P4A-11: a fresh run starts with no phase and the operation not
    // ended; the first phase without enter_on (display order) is the
    // start phase and is entered now
    m_phase_id.clear();
    m_phase_index = -1;
    m_phase_entered.clear();
    m_operation_ended = false;
    m_last_release = SvReleaseCause();       // SG-05

    cmds.push_back(SvCommand::journal("run " + run_id + " started" +
                                      (first != nullptr ? " with mission " + first->id +
                                                          " (operator)" : std::string())));
    engineTransition(SvEngineState::RUNNING, cmds);
    for (int i = 0; i < (int) m_package.phases.size(); ++i)
        if (m_package.phases[i].enter_on.empty())
        {
            enterPhase(i, cmds);
            break;
        }
    if (first != nullptr && first->is_sensor)
    {
        // SU-02: starting with a sensor mission leaves the nav lane
        // idle - the IO layer routes it to the sensor lane
        SvCommand sa;
        sa.kind = SvCmdKind::SENSOR_ACTIVATE;
        sa.name = first->id;
        sa.text = "start";
        cmds.push_back(sa);
        cmds.push_back(SvCommand::journal("start mission " + first->id +
                                          " is a sensor mission - nav lane idle"));
        cmds.push_back(SvCommand::status());
    }
    else if (first != nullptr)
        // the op.start mission stays idle until the operator starts it -
        // a P4B-04 template start runs the when/once gate against the
        // event-less ctx like any manual activation
        maybeActivate({first, nullptr, first->priority, first->seg_start},
                      first->id, true, instCtx(nullptr), now_ms, cmds);
    else
        evaluateTriggers("op.start", nullptr, now_ms, cmds);
    return finish(std::move(cmds));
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
        return finish(std::move(cmds));
    }

    // no FC command: the vehicle keeps flying its current mission with its
    // backstops; the operator decides what to do next (P2-10 policy)
    const std::string run = m_run_id;
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_pending_nav_id = -1;
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    m_preemption_stack.clear();
    m_hold_acted.clear();
    m_hold_since_ms = -1;
    m_hold_release_mono_ms = -1;           // P4A-10
    m_arrive_pending = false;              // P4A-10
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    m_kept_triggers.clear();
    m_paused_events.clear();
    clearGuided();
    m_expected_modes.clear();
    m_transition_from.clear();
    m_pause_reason.clear();
    m_pause_fc_mode.clear();
    m_pause_fc_mode_dirty = false;
    m_pause_hold_sent = false;
    m_pause_seq = -1;
    m_mode_nav_id = -1;

    cmds.push_back(SvCommand::journal("run " + run + " stopped by operator"));
    engineTransition(SvEngineState::STOPPED, cmds);
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onPause (const bool hold)
{
    std::vector<SvCommand> cmds;
    if (m_engine == SvEngineState::PAUSED)
    {
        // an operator plan-pause may still be upgraded to a vehicle
        // hold - the bare pause never commanded the FC, so this is the
        // first mode request, not a takeover. Other pause reasons mean
        // the pilot/FC/handler owns the vehicle - never answer those
        // with a mode command
        if (hold && m_pause_reason == "operator")
        {
            // the hold we sent is still believed in force - a repeat is
            // idempotent, no second NavMode
            if (m_pause_hold_sent)
            {
                cmds.push_back(SvCommand::journal("pause hold: already holding"));
                return finish(std::move(cmds));
            }
            // review (MP-0265): "operator" is stale the moment the pause
            // lands - while PAUSED onFcMode only records, so a pilot
            // takeover, an FC failsafe or a disarm since the pause all
            // leave the reason untouched. The hold upgrade is allowed
            // only while the vehicle is still exactly what the operator
            // paused: same mode, not failsafe-class, armed+flying, and
            // not under DE-Pilot - a NavMode would otherwise pull the
            // vehicle out of an FC backstop or seize it from the pilot
            if (!m_fc_armed || !m_fc_flying)
            {
                cmds.push_back(SvCommand::error(
                    "pause hold refused: vehicle not armed and flying"));
                return finish(std::move(cmds));
            }
            if (svModeIsFailsafe(m_fc_mode))
            {
                cmds.push_back(SvCommand::error(
                    "pause hold refused: vehicle is in " + m_fc_mode));
                return finish(std::move(cmds));
            }
            if (m_pause_fc_mode_dirty || m_fc_mode != m_pause_fc_mode)
            {
                cmds.push_back(SvCommand::error(
                    "pause hold refused: fc mode changed since pause (" +
                    m_pause_fc_mode + " -> " + m_fc_mode + ")"));
                return finish(std::move(cmds));
            }
            if (m_depilot_active)
            {
                cmds.push_back(SvCommand::error(
                    "pause hold refused: DE-Pilot is active - disable DE-Pilot first"));
                return finish(std::move(cmds));
            }
            SvCommand c;
            c.kind = SvCmdKind::NAV_MODE;
            c.nav_id = nextNavId();
            c.name = "loiter";
            cmds.push_back(c);
            m_mode_nav_id = c.nav_id;
            m_pause_hold_sent = true;
            cmds.push_back(SvCommand::journal("pause hold: NavMode loiter sent"));
            return finish(std::move(cmds));
        }
        cmds.push_back(SvCommand::error("pause rejected: engine is " +
                                        std::string(svEngineStateName(m_engine))));
        return finish(std::move(cmds));
    }
    if (m_engine != SvEngineState::RUNNING)
    {
        cmds.push_back(SvCommand::error("pause rejected: engine is " +
                                        std::string(svEngineStateName(m_engine))));
        return finish(std::move(cmds));
    }

    pauseRun("operator", cmds);
    // P2-10: NavMode "loiter" (the adapter's hold mode - copter GUIDED)
    // only when the operator explicitly asks for it;
    // hold modes are never an implicit fault/pause response
    if (hold)
    {
        SvCommand c;
        c.kind = SvCmdKind::NAV_MODE;
        c.nav_id = nextNavId();
        c.name = "loiter";
        cmds.push_back(c);
        m_mode_nav_id = c.nav_id;
        m_pause_hold_sent = true;
        cmds.push_back(SvCommand::journal("pause hold: NavMode loiter sent"));
    }
    return finish(std::move(cmds));
}


void CSupervisorCore::pauseRun (const std::string& reason,
                                std::vector<SvCommand>& cmds)
{
    // the FC position at pause is what `resume` re-navigates to
    m_pause_seq = m_current_seq;
    m_pause_reason = reason;
    // the mode at pause is what a later hold upgrade is gated on -
    // while PAUSED mode reports are only recorded, so a pilot/FC change
    // after the pause must not be answered with a NavMode
    m_pause_fc_mode = m_fc_mode;
    m_pause_fc_mode_dirty = false;
    m_pause_hold_sent = false;
    // while PAUSED the Supervisor commands nothing - the expected-mode
    // table re-arms on resume
    m_expected_modes.clear();
    m_transition_from.clear();
    cmds.push_back(SvCommand::journal("paused (" + reason + ")"));
    engineTransition(SvEngineState::PAUSED, cmds);
}


std::vector<SvCommand> CSupervisorCore::onResume (const int64_t now_ms)
{
    std::vector<SvCommand> cmds;
    if (m_engine != SvEngineState::PAUSED)
    {
        cmds.push_back(SvCommand::error("resume rejected: engine is " +
                                        std::string(svEngineStateName(m_engine))));
        return finish(std::move(cmds));
    }
    // P2-10: resume needs a vehicle back under control - armed, flying
    // and out of any RTL/LAND-class failsafe mode
    if (!m_fc_armed || !m_fc_flying)
    {
        cmds.push_back(SvCommand::error("resume refused: vehicle not armed and flying"));
        return finish(std::move(cmds));
    }
    if (svModeIsFailsafe(m_fc_mode))
    {
        cmds.push_back(SvCommand::error("resume refused: vehicle is in " +
                                        m_fc_mode));
        return finish(std::move(cmds));
    }
    // DE-Pilot flies the drone above the AP mode - resuming (AUTO) would
    // silently take the vehicle away from it. The operator disables it first.
    if (m_depilot_active)
    {
        cmds.push_back(SvCommand::error(
            "resume refused: DE-Pilot is active - disable DE-Pilot first"));
        return finish(std::move(cmds));
    }

    const int pause_seq = m_pause_seq;
    const std::string reason = m_pause_reason;
    m_pause_reason.clear();
    m_pause_fc_mode.clear();
    m_pause_fc_mode_dirty = false;
    m_pause_hold_sent = false;
    m_pause_seq = -1;
    cmds.push_back(SvCommand::journal("resumed (was " + reason + ")"));
    engineTransition(SvEngineState::RUNNING, cmds);

    // P2-07: trigger events queued while PAUSED are evaluated first - a
    // winning preempt/branch issues its own activation and supersedes the
    // resume goto below
    while (!m_paused_events.empty())
    {
        const SvEventSeen ev = m_paused_events.front();
        m_paused_events.pop_front();
        evaluateTriggers(ev.name, &ev, now_ms, cmds);
    }
    // an event latched while PAUSED releases a hold as soon as we resume -
    // the release goto IS the re-navigation, so no resume goto follows
    evaluateHolds(now_ms, cmds);

    // P2-10: navigate back to the resume point of the pause-time seq (D6).
    // Also covers a guided-end park and an fc contingency - the operator
    // asked for the mission back explicitly.
    if (m_pending_nav_id >= 0)
    {
        // an activation command is still in flight (paused mid-activate)
        // or a queued trigger/hold release just commanded the FC - it
        // supersedes the resume goto; re-arm the frozen deadline
        if (m_awaiting_start_seq >= 0)
            m_activation_deadline_ms = now_ms +
                (m_paged_uploads ? pagedActivationTimeoutMs()
                                 : SV_ACTIVATION_TIMEOUT_MS);
    }
    else if (m_awaiting_start_seq >= 0 && m_current_seq == m_awaiting_start_seq)
    {
        // a guided-end resume (no pending goto): the FC already sits on
        // the awaited seq - confirm now
        confirmActivationStart(now_ms, cmds);
    }
    else if (!m_active_mission.empty())
    {
        int seq = (pause_seq >= 1) ? pause_seq : m_current_seq;
        // the resume point must be inside the ACTIVE mission's segment -
        // a pause taken while the FC was still heading to the new
        // segment (mid-activation failsafe) restarts the mission at its
        // segment start instead of navigating into a dead mission's row
        const SvMission* am = nullptr;
        const auto mit = m_package.missions.find(m_active_mission);
        if (mit != m_package.missions.end()) am = &mit->second;
        if (am != nullptr && m_package.missionOfSeq(seq) != am)
            seq = am->seg_start;
        const int target = svResumeTarget(m_package, seq);
        if (target >= 1)
        {
            SvCommand go;
            go.kind = SvCmdKind::NAV_GOTO;
            go.nav_id = nextNavId();
            go.seq = target;
            go.auto_mode = true;
            m_pending_nav_id = go.nav_id;
            m_awaiting_start_seq = target;
            m_activation_deadline_ms = now_ms +
                (m_paged_uploads ? pagedActivationTimeoutMs()
                                 : SV_ACTIVATION_TIMEOUT_MS);
            m_mission_state = SvMissionState::ACTIVATING;
            expectModes({"auto"}, now_ms);
            cmds.push_back(go);
            cmds.push_back(SvCommand::journal("resuming " + m_active_mission +
                                              " at seq " + std::to_string(target)));
            cmds.push_back(SvCommand::status());
        }
        else
        {
            const SvRow* r = m_package.rowBySeq(seq);
            cmds.push_back(SvCommand::journal(
                "resume: no resume point (seq " + std::to_string(seq) +
                " is " + (r != nullptr ? r->kind : std::string("outside the layout")) +
                ") - mission stays parked"));
            if (m_awaiting_start_seq >= 0)
                m_activation_deadline_ms = now_ms +
                    (m_paged_uploads ? pagedActivationTimeoutMs()
                                     : SV_ACTIVATION_TIMEOUT_MS);
        }
    }
    else if (m_awaiting_start_seq >= 0)
    {
        m_activation_deadline_ms = now_ms +
            (m_paged_uploads ? pagedActivationTimeoutMs()
                             : SV_ACTIVATION_TIMEOUT_MS);
    }
    // MP-0466: a park while PAUSED left kept triggers unevaluated - the
    // resume is the first RUNNING moment they can try again
    drainKeptTriggers(now_ms, cmds);
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onEvent (const std::string& name, const Json_de& payload,
                                                 const std::string& src, const int64_t now_ms,
                                                 const SvEventMeta& meta)
{
    std::vector<SvCommand> cmds;

    if (m_engine != SvEngineState::RUNNING && m_engine != SvEngineState::PAUSED)
    {
        // events outside a run are ignored - they can never release gates
        return finish(std::move(cmds));
    }

    // D5: latched for the rest of the run
    m_latched_events.insert(name);
    // P4F-02: the same event enters the fact store. A sticky event keeps
    // its payload (a detection keeps src presence only - the payload is
    // the world model's); a TTL event keeps the bare latch.
    {
        SvFact f;
        f.id   = meta.id;
        f.name = name;
        f.source_party  = !meta.source_party.empty() ? meta.source_party : src;
        f.role = meta.role;
        f.fleet_time_ms = meta.fleet_time_ms;
        f.detection = m_package.isTargetEvent(name);
        f.sticky    = m_package.isStickyEvent(name);
        f.fact_sequence        = meta.fact_sequence;
        if (f.sticky && !f.detection && !payload.is_null())
            f.payload_json = payload.dump();
        f.age_at_rx_ms = meta.age_ms;
        f.rx_mono_ms   = now_ms;
        const CSvEvidence::AddResult ar = m_evidence.add(f);
        for (const std::string& why : ar.drops)
            cmds.push_back(SvCommand::journal("FACT_DROP " + why));
        if (ar.stored && f.sticky)
            cmds.push_back(SvCommand::journal("FACT_NEW " + name +
                " src=" + f.source_party +
                (f.id.empty() ? "" : " id=" + f.id.substr(0, 8))));
    }
    // P4A-04: keep the envelope meta with the latch - the world-model
    // seed (P4A-10 conditions, P4B-04 world state read it back)
    {
        SvEventSeen seen;
        seen.name   = name;
        seen.source_party    = !meta.source_party.empty() ? meta.source_party : src;
        seen.role   = meta.role;
        seen.at_ms  = now_ms;
        seen.fleet_time_ms = meta.fleet_time_ms;
        seen.target_id    = meta.target_id;
        seen.payload = payload;
        seen.envelope_id   = meta.id;
        seen.rl   = meta.rl;                 // P4F-05: provenance rides
        seen.via  = meta.via;                // the trigger record
        m_seen_events.push_back(std::move(seen));
        ++m_seen_total;
        while (m_seen_events.size() > SV_EVENT_SEEN_MAX)
            m_seen_events.pop_front();
    }
    // SL-0061: the payload's class rides the latched row - a projected
    // detection's cls is only observable here (module-side prints are a
    // DEBUG-only assert surface and not durable evidence)
    const std::string cls =
        (payload.is_object() && payload.contains("class") &&
         payload["class"].is_string())
            ? payload["class"].get<std::string>() : "";
    cmds.push_back(SvCommand::journal("event " + name + " latched" +
                                      (src.empty() ? "" : " (from " + src + ")") +
                                      (cls.empty() ? "" : " cls=" + cls)));

    // P4A-11: the progress model follows the latched events - also while
    // PAUSED/guided (the operation's phase and its end are not nav
    // decisions; who owns the FC does not change what was seen)
    evalPhases(name, cmds);
    evalOpEnd(name, now_ms, cmds);
    // P4A-11: the peer_lost handler rides the roster's local event -
    // once per run, and (as every handler) only while RUNNING
    if (name == "sys.peer_lost" && m_engine == SvEngineState::RUNNING)
    {
        const std::string party = payload.value("party", std::string());
        applyHandler("peer_lost",
                     "peer " + (party.empty() ? std::string("?") : party) +
                     " lost",
                     now_ms, cmds);
    }

    if (m_engine == SvEngineState::PAUSED || m_guided_active)
    {
        // P2-07: trigger events are queued FIFO and evaluated on resume;
        // P2-09: same while a guided behaviour owns the FC - the queue
        // drains when the guided behaviour ends and the mission resumes.
        // P4A-11: an ended operation activates nothing - the queue stays
        // empty so a resume replays nothing (evaluateTriggers would
        // journal the suppression either way)
        if (!m_operation_ended && triggerNameMatch(name))
        {
            if (m_paused_events.size() < SV_PAUSED_QUEUE_MAX)
            {
                // D11a: queue the detection, not just its name - the seen
                // log can age the row out before resume, and a name-only
                // replay would resolve every queued event to the newest
                // detection
                m_paused_events.push_back(m_seen_events.back());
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
        return finish(std::move(cmds));
    }

    evaluateTriggers(name, &m_seen_events.back(), now_ms, cmds);
    evaluateHolds(now_ms, cmds);
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onFcCurrent (const int seq, const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    if (seq == m_current_seq) return finish(std::move(cmds));
    const int prev_seq = m_current_seq;
    m_current_seq = seq;

    if (m_engine != SvEngineState::RUNNING)
    {
        m_hold_since_ms = -1;
        return finish(std::move(cmds));
    }

    // P2-06: the FC moved off an un-acted hold row on its own = the hold
    // timer expired (gate/branch timeout) or someone else jumped it.
    if (prev_seq >= 0)
    {
        const SvRow* left = m_package.rowBySeq(prev_seq);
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

    const SvRow* row = m_package.rowBySeq(seq);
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
        // P4A-10: a fresh hold episode re-arms the once-per-hold journals
        m_time_unarmed_logged = false;
        m_arrive_fallback_logged = false;
        m_hold_release_mono_ms = -1;
        cmds.push_back(SvCommand::status());
        evaluateHolds(now_ms, cmds);
    }
    else if (!svIsHoldKind(row != nullptr ? row->kind : ""))
    {
        m_hold_since_ms = -1;
        m_hold_release_mono_ms = -1;
    }

    // "start"-anchored emit/action rows fire when the FC starts the leg
    dispatchAnchored(seq, "start", cmds);

    if (m_mission_state == SvMissionState::ACTIVE)
    {
        const auto it = m_package.missions.find(m_active_mission);
        if (it != m_package.missions.end() && it->second.hasSegment())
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
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onFcReached (const int seq, const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    (void) now_ms;
    if (seq == m_last_reached_seq) return finish(std::move(cmds));
    m_last_reached_seq = seq;

    if (m_engine == SvEngineState::RUNNING)
    {
        // P4A-10: an arrive_at release armed an arrival-error report on
        // the next positioned item - MISSION_ITEM_REACHED closes it
        if (m_arrive_pending && seq == m_arrive_seq)
        {
            m_arrive_pending = false;
            const int64_t actual = m_arrive_fleet
                                 ? now_ms + m_fleet_offset_ms : now_ms;
            const int64_t err_ms = actual - m_arrive_target_ms;
            // tenths of a second with an explicit sign (e.g. -1.5 s)
            const int64_t ds = (err_ms >= 0 ? err_ms + 50 : err_ms - 50) / 100;
            const int64_t ads = (ds < 0) ? -ds : ds;
            cmds.push_back(SvCommand::journal(
                "ARRIVE_ERR " + m_arrive_step + " " +
                (ds < 0 ? "-" : "+") +
                std::to_string(ads / 10) + "." +
                std::to_string(ads % 10) + " s"));
        }
        dispatchAnchored(seq, "reached", cmds);
    }
    return finish(std::move(cmds));
}


bool CSupervisorCore::evalActionPrechecks (const SvRow& row, const int row_index,
                                           const std::string& action_id,
                                           const std::string& stage,
                                           std::vector<SvCommand>& cmds)
{
    if (!row.hasExtra("precheck")) return true;
    if (!row.extra["precheck"].is_array() || row.extra["precheck"].empty())
    {
        // A missing/empty array is no guard. A malformed one is not: fail
        // closed, because ignoring it would silently arm a physical action.
        if (row.extra["precheck"].is_array() && row.extra["precheck"].empty())
            return true;
    }

    const Json_de ctx = buildInstCtx(m_active_trigger_event);
    const auto cause = svCtxEventIdSrc(ctx);
    const std::string cause_text = svJournalToken(cause.first) + "/" +
                                   svJournalToken(cause.second);
    const std::string action = row.extraString("do");
    Json_de evidence = Json_de::array();
    int failed_index = -1;
    std::string failure = "malformed";

    if (!row.extra["precheck"].is_array())
    {
        evidence.push_back(Json_de{{"i", 0}, {"r", nullptr}, {"err", "malformed"}});
        failed_index = 0;
    }
    else
    {
        const Json_de& prechecks = row.extra["precheck"];
        for (int i = 0; i < (int) prechecks.size(); ++i)
        {
            if (!prechecks[i].is_string())
            {
                evidence.push_back(Json_de{{"i", i}, {"r", nullptr},
                                           {"err", "malformed"}});
                failed_index = i;
                failure = "malformed";
                break;
            }
            const std::string src = prechecks[i].get<std::string>();
            const de::expr::ExprResult result =
                inst::svInstEvalTemplateExpr(src, ctx);
            evidence.push_back(svActionPrecheckEvidence(i, src, result, ctx));
            if (!result.ok)
            {
                failed_index = i;
                failure = "error:" + result.error;
                break;
            }
            if (!result.value.is_boolean() || !result.value.get<bool>())
            {
                failed_index = i;
                failure = "false";
                break;
            }
        }
    }

    if (failed_index < 0)
    {
        cmds.push_back(SvCommand::journal(
            "ACTION_ALLOW " + action +
            " row=" + std::to_string(row_index) +
            " id=" + svJournalToken(action_id) +
            " cause=" + cause_text +
            " stage=" + stage +
            " evidence=" + svActionEvidenceDump(evidence)));
        return true;
    }

    cmds.push_back(SvCommand::journal(
        "ACTION_REFUSED " + action +
        " row=" + std::to_string(row_index) +
        " cause=" + cause_text +
        " stage=" + stage +
        " precheck=" + std::to_string(failed_index) +
        " result=" + failure +
        " evidence=" + svActionEvidenceDump(evidence)));
    return false;
}


void CSupervisorCore::dispatchAnchored (const int seq, const std::string& on,
                                        std::vector<SvCommand>& cmds)
{
    for (const int index : m_package.rowsAnchoredAt(seq, on))
    {
        // exactly once per activation
        if (m_fired_rows.find(index) != m_fired_rows.end()) continue;

        const SvRow* row = m_package.rowAt(index);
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
            // P4B-09: an approval field other than "auto" gates the
            // action - the anchor arms the request, the row is consumed
            // here and dispatch happens only through onActionApproved.
            // The validator (TS + C++) already requires a hold anchor;
            // a hand-built package fails safe: the request is refused,
            // the action never dispatched
            const Json_de spec = svEffectiveActionApproval(*row);
            // VG-04: journal the applied default once, so the journal
            // explains why a package with no approval still gated
            if (!row->hasExtra("approval") &&
                row->extraString("do").rfind("payload.", 0) == 0)
            {
                cmds.push_back(SvCommand::journal(
                    "APPROVAL_DEFAULT operator for " +
                    row->extraString("do") +
                    " (row " + std::to_string(index) +
                    ") - package carried no approval"));
            }
            const bool gated = !(spec.is_null() ||
                                 (spec.is_string() &&
                                  spec.get<std::string>() == "auto"));
            // MP-0519: the action-point guard runs before every dispatch
            // path. A false/error refuses this action only; the row stays
            // consumed like any anchored row and the mission continues.
            const std::string action_id = makeActionId(index);
            if (!evalActionPrechecks(*row, index, action_id, "anchor", cmds))
                continue;
            if (gated)
            {
                const SvRow* anchor = m_package.rowBySeq(row->at_seq);
                const bool hold = anchor != nullptr &&
                                  (svIsHoldKind(anchor->kind) ||
                                   anchor->kind == "gen.loiter" ||
                                   anchor->kind == "nav.loiter");
                if (!hold)
                {
                    cmds.push_back(SvCommand::journal(
                        "APPROVAL_REFUSED action " + row->extraString("do") +
                        " (row " + std::to_string(index) +
                        ") not anchored on a hold item - not dispatched"));
                    continue;
                }
                Json_de cont = {
                    {"mission",    row->mission},
                    {"action",     row->extraString("do")},
                    {"row_index",  index},
                    {"at_seq",     row->at_seq},
                    {"action_id",  action_id},
                };
                pushApprovalReq(cmds, "action", row->mission, spec, cont,
                                std::string(),
                                "action|" +
                                    std::to_string(m_activation_no) + "|" +
                                    std::to_string(index),
                                Json_de{{"action", row->extraString("do")}});
                cmds.push_back(SvCommand::journal(
                    "action " + row->extraString("do") +
                    " (row " + std::to_string(index) +
                    ") awaits approval"));
                continue;
            }
            SvCommand c;
            c.kind = SvCmdKind::DISPATCH_ACTION;
            c.row_index = index;
            c.action_id = action_id;
            cmds.push_back(c);
            cmds.push_back(SvCommand::journal("action " + row->extraString("do") +
                                              " id=" + c.action_id +
                                              // SG-05: a generated lane step
                                              // names its instance (generator)
                                              (row->step.rfind("gen:", 0) == 0
                                                   ? " gen=" + row->mission
                                                   : "")));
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
        return finish(std::move(cmds));

    const std::string run = m_run_id;
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_pending_nav_id = -1;
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    m_hold_acted.clear();
    m_hold_since_ms = -1;
    m_hold_release_mono_ms = -1;           // P4A-10
    m_arrive_pending = false;              // P4A-10
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    m_kept_triggers.clear();
    m_paused_events.clear();
    clearGuided();

    // SU-02: a package with sensor missions keeps the run alive - the
    // nav lane goes idle, the sensor lane keeps running. P4A-11 (A2):
    // once the operation ended the lane was already stopped by
    // sys.op_end - the exception no longer applies and a disarm
    // completes the run.
    if (m_package.hasSensorMissions() && !m_operation_ended)
    {
        cmds.push_back(SvCommand::journal("vehicle disarmed - nav lane idle"
                                          " (sensor lane continues)"));
        cmds.push_back(SvCommand::status());
        return finish(std::move(cmds));
    }

    cmds.push_back(SvCommand::journal("vehicle disarmed - run " + run +
                    " completed" +
                    (m_operation_ended ? " (op ended - vehicle disarmed)"
                                : "")));
    engineTransition(SvEngineState::COMPLETED, cmds);
    return finish(std::move(cmds));
}


// ------------------------------------------------------------------ P4A-11
// operation phases + the operation end rule

/**
 * @brief A2 completion check the IO layer runs right after the sensor
 *  lane saw sys.op_end. The end already happened (m_operation_ended); what the
 *  drain decides is when the run is done:
 *    - static package (no flight missions): the run ends with the lane
 *    - hybrid package: the nav lane still owns the run - it completes
 *      on disarm (onVehicleDisarmed), or at once when the disarm already
 *      happened (the S12 sensor exception suppressed it before the end)
 */
std::vector<SvCommand> CSupervisorCore::onOpEndLaneDrained (const int64_t now_ms)
{
    std::vector<SvCommand> cmds;
    (void) now_ms;

    if (!m_operation_ended) return finish(std::move(cmds));
    if (m_engine != SvEngineState::RUNNING) return finish(std::move(cmds));

    if (!m_package.hasFlightMissions())
    {
        cmds.push_back(SvCommand::journal("run " + m_run_id +
                    " completed (op ended - sensor lane drained)"));
        engineTransition(SvEngineState::COMPLETED, cmds);
        return finish(std::move(cmds));
    }
    if (m_fc_state_known && !m_fc_armed)
    {
        cmds.push_back(SvCommand::journal("run " + m_run_id +
                    " completed (op ended - vehicle already disarmed)"));
        engineTransition(SvEngineState::COMPLETED, cmds);
    }
    return finish(std::move(cmds));
}


void CSupervisorCore::evalPhases (const std::string& event,
                                  std::vector<SvCommand>& cmds)
{
    for (int i = 0; i < (int) m_package.phases.size(); ++i)
    {
        const SvPhase& p = m_package.phases[i];
        if (p.enter_on != event) continue;
        if (m_phase_entered.count(p.id)) continue;   // once per run
        enterPhase(i, cmds);
        return;                 // one event enters one phase
    }
}


void CSupervisorCore::enterPhase (const int index,
                                  std::vector<SvCommand>& cmds)
{
    const SvPhase& p = m_package.phases[index];
    // the phase array is display order only - a step "backwards" is
    // legal but journaled so a mis-ordered package stays visible
    if (m_phase_index >= 0 && index < m_phase_index)
        cmds.push_back(SvCommand::journal(
            "warning: phase " + p.id + " entered after " + m_phase_id +
            " (earlier in display order)"));
    m_phase_index = index;
    m_phase_id = p.id;
    m_phase_entered.insert(p.id);
    cmds.push_back(SvCommand::journal("PHASE " + p.id));
    // the local progress event - the IO layer feeds it to both lanes
    // (a gate or trigger may wait on it); it never leaves the unit
    SvCommand c;
    c.kind = SvCmdKind::EMIT_EVENT;
    c.name = "sys.phase_entered";
    c.payload = Json_de{{"id", p.id}};
    c.nonce = m_run_id + ":e" + std::to_string(++m_emit_counter);
    cmds.push_back(c);
    cmds.push_back(SvCommand::status());    // status carries the new ph
}


void CSupervisorCore::evalOpEnd (const std::string& event,
                                 const int64_t now_ms,
                                 std::vector<SvCommand>& cmds)
{
    if (m_operation_ended) return;                              // once per run
    if (m_package.op_end.ending_events.find(event) == m_package.op_end.ending_events.end()) return;

    m_operation_ended = true;
    // then[our role] -> then["*"] -> "hold"; unknown values degrade to
    // "hold" (the compiler validates upstream - a hand edit must not
    // become an FC command)
    std::string policy = "hold";
    const auto rt = m_package.op_end.role_end_actions.find(m_package.role);
    if (rt != m_package.op_end.role_end_actions.end())            policy = rt->second;
    else
    {
        const auto wc = m_package.op_end.role_end_actions.find("*");
        if (wc != m_package.op_end.role_end_actions.end())        policy = wc->second;
    }
    if (policy != "rtl" && policy != "land")      policy = "hold";
    cmds.push_back(SvCommand::journal("OP_END " + event + " -> " + policy));
    // the local end signal - the IO layer feeds it to both lanes (the
    // sensor lane drains every slot's on_exit on it); never republished
    {
        SvCommand c;
        c.kind = SvCmdKind::EMIT_EVENT;
        c.name = "sys.op_end";
        c.payload = Json_de::object();
        c.nonce = m_run_id + ":e" + std::to_string(++m_emit_counter);
        cmds.push_back(c);
    }

    applyOpEnd(policy, now_ms, cmds);
    cmds.push_back(SvCommand::status());
}


void CSupervisorCore::applyOpEnd (const std::string& policy,
                                  const int64_t now_ms,
                                  std::vector<SvCommand>& cmds)
{
    // the nav lane stops steering: no activation may still be pending,
    // no queued trigger replays, no gate release waits for a retry
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    m_kept_triggers.clear();
    m_paused_events.clear();
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    clearStackForContingency("op end", cmds);   // journals when non-empty

    if (policy == "rtl" || policy == "land")
    {
        SvCommand c;
        c.kind = SvCmdKind::NAV_MODE;
        c.nav_id = nextNavId();
        c.name = policy;
        cmds.push_back(c);
        m_mode_nav_id = c.nav_id;
        cmds.push_back(SvCommand::journal("op end then -> NavMode " + policy));
        expectModes({policy}, now_ms);
    }
    else
    {
        // "hold": no FC command - the current segment's backstop applies
        cmds.push_back(SvCommand::journal("op end then -> hold"
                                          " (no FC command)"));
    }
}


// ------------------------------------------------------------------ P2-10
// mode policy + contingency inputs

void CSupervisorCore::expectModes (const std::set<std::string>& names,
                                   const int64_t now_ms)
{
    m_expected_modes = names;
    m_transition_from = m_fc_mode;
    m_mode_cmd_at_ms = now_ms;
}


void CSupervisorCore::noteUploadStartInFlight ()
{
    // the adapter holds the vehicle while it swaps the mission - copter
    // GUIDED with no target (P4B-10: stick-free; LOITER sank with no RC),
    // plane LOITER, rover HOLD->BRAKE - those reports are ours
    m_expected_modes.insert("guided");
    m_expected_modes.insert("loiter");
    m_expected_modes.insert("brake");
}


void CSupervisorCore::applyHandler (const std::string& name,
                                    const std::string& detail,
                                    const int64_t now_ms,
                                    std::vector<SvCommand>& cmds)
{
    // once per run - a latched condition must not re-fire
    if (m_handlers_fired.find(name) != m_handlers_fired.end()) return;
    m_handlers_fired.insert(name);

    const std::string policy = svHandlerPolicy(m_package, name);
    // P4A-11: journal the declared value - peer_lost's "hold_gates" is a
    // real policy that simply needs no FC command; `policy` carries the
    // normalized action ("continue"/"rtl"/"land")
    const std::string declared =
        (m_package.handlers.is_object() && m_package.handlers.contains(name) &&
         m_package.handlers[name].is_string())
        ? m_package.handlers[name].get<std::string>() : std::string("continue");
    cmds.push_back(SvCommand::journal("handler " + name + " fired (" +
                                      detail + ") -> " + declared));
    if (policy != "rtl" && policy != "land") return;    // journal-only

    SvCommand c;
    c.kind = SvCmdKind::NAV_MODE;
    c.nav_id = nextNavId();
    c.name = policy;
    cmds.push_back(c);
    m_mode_nav_id = c.nav_id;

    // the vehicle is flying an FC backstop, not the mission - same
    // posture as an fc: pause: stack dropped, mission in contingency
    m_mission_state = SvMissionState::CONTINGENCY;
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    clearStackForContingency("handler " + name, cmds);
    pauseRun("handler:" + name, cmds);
    expectModes({policy}, now_ms);      // after pauseRun (it clears the set)
}


std::vector<SvCommand> CSupervisorCore::onFcMode (const std::string& mode,
                                                  const bool armed,
                                                  const bool flying,
                                                  const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    m_fc_armed = armed;
    m_fc_flying = flying;
    m_fc_state_known = true;    // SU-02: the D7 gate applies once armed
                                // state is actually known
    const std::string prev = m_fc_mode;
    if (mode == prev) return finish(std::move(cmds));          // diff-sent upstream anyway
    m_fc_mode = mode;

    if (m_engine != SvEngineState::RUNNING)
    {
        // a mode change seen while PAUSED bars a later operator hold
        // upgrade - even when the vehicle comes back to the pause-time
        // mode, someone else commanded the FC in between
        if (m_engine == SvEngineState::PAUSED)
        {
            m_pause_fc_mode_dirty = true;
            // a commanded hold only survives reports that are themselves
            // hold-class (the adapter's loiter maps to them); anything
            // else means the hold is broken - the GCS Hold unpins
            if (mode != "guided" && mode != "loiter" &&
                mode != "hold" && mode != "brake")
                m_pause_hold_sent = false;
        }
        // PAUSED/other: just record - a failsafe class is still worth a
        // journal line for post-mortems
        if (svModeIsFailsafe(mode))
            cmds.push_back(SvCommand::journal("fc mode " + mode + " while " +
                                              svEngineStateName(m_engine)));
        return finish(std::move(cmds));
    }

    if (m_expected_modes.find(mode) != m_expected_modes.end())
    {
        m_transition_from.clear();          // commanded transition complete
        return finish(std::move(cmds));
    }
    if (!m_transition_from.empty() && mode == m_transition_from &&
        now_ms - m_mode_cmd_at_ms < SV_MODE_TRANSITION_MS)
    {
        // in-flight report of the pre-command mode - the change is on
        // the way, not an override
        return finish(std::move(cmds));
    }

    if (m_expected_modes.empty() && !svModeIsFailsafe(mode))
    {
        // nothing commanded yet and the report is a normal mode - the
        // pilot may simply be holding position between activations
        return finish(std::move(cmds));
    }

    // unexpected mode - someone else controls the vehicle (P2-10 table)
    if (svModeIsFailsafe(mode))
    {
        cmds.push_back(SvCommand::journal("unexpected fc mode " + mode +
                                          " - failsafe/contingency"));
        m_mission_state = SvMissionState::CONTINGENCY;
        m_awaiting_start_seq = -1;
        m_activation_deadline_ms = -1;
        clearStackForContingency("fc " + mode, cmds);
        pauseRun("fc:" + mode, cmds);
    }
    else
    {
        cmds.push_back(SvCommand::journal("unexpected mode " + mode +
                                          " - pilot/GCS controls the vehicle"));
        pauseRun("pilot:" + mode, cmds);
    }
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onCommLine (const bool online,
                                                    const int64_t now_ms)
{
    std::vector<SvCommand> cmds;
    if (online)
    {
        if (m_comm_offline_since_ms >= 0)
            cmds.push_back(SvCommand::journal("comm line online"));
        m_comm_offline_since_ms = -1;
    }
    else if (m_comm_offline_since_ms < 0)
    {
        m_comm_offline_since_ms = now_ms;
        cmds.push_back(SvCommand::journal("comm line offline"));
    }
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onHealth (const int bat_pct,
                                                  const int gps_fix,
                                                  const int64_t now_ms)
{
    std::vector<SvCommand> cmds;
    (void) gps_fix;

    // -1 = no battery telemetry; the low timer only runs on real data
    if (bat_pct < 0 || bat_pct > m_cfg_battery_low_pct)
    {
        m_battery_low_since_ms = -1;
        return finish(std::move(cmds));
    }
    if (m_battery_low_since_ms < 0)
    {
        m_battery_low_since_ms = now_ms;
        return finish(std::move(cmds));
    }
    if (m_engine == SvEngineState::RUNNING &&
        now_ms - m_battery_low_since_ms >= SV_BATTERY_LOW_MS)
    {
        applyHandler("battery_low",
                     "bat " + std::to_string(bat_pct) + "% <= " +
                         std::to_string(m_cfg_battery_low_pct) + "% for " +
                         std::to_string((now_ms - m_battery_low_since_ms) / 1000) + "s",
                     now_ms, cmds);
    }
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onGeofenceHit (const int64_t now_ms)
{
    std::vector<SvCommand> cmds;
    if (m_engine != SvEngineState::RUNNING)
        return finish(std::move(cmds));
    applyHandler("geofence", "DE geofence hit", now_ms, cmds);
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onLaunchTimeLimit (const int64_t now_ms)
{
    // P4F-05: the grant's max_flight_s backstop fired while armed - the
    // same posture as a package-handler rtl: CONTINGENCY, stack cleared,
    // PAUSED under the handler reason (pilot takeover / disarm ends it)
    std::vector<SvCommand> cmds;
    if (m_engine != SvEngineState::RUNNING &&
        m_engine != SvEngineState::PAUSED)
        return finish(std::move(cmds));
    cmds.push_back(SvCommand::journal("LAUNCH_TIME_LIMIT"));
    SvCommand c;
    c.kind = SvCmdKind::NAV_MODE;
    c.nav_id = nextNavId();
    c.name = "rtl";
    cmds.push_back(c);
    m_mode_nav_id = c.nav_id;
    m_mission_state = SvMissionState::CONTINGENCY;
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    clearStackForContingency("launch time limit", cmds);
    pauseRun("handler:launch_time_limit", cmds);
    expectModes({"rtl"}, now_ms);
    cmds.push_back(SvCommand::status());
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onNavResult (const int nav_id, const bool ok,
                                                   const std::string& err,
                                                   const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    // P2-10: an explicit NavMode resolves when the adapter reports the
    // mode was reached (or the attempt failed). It never held pending.
    if (nav_id == m_mode_nav_id)
    {
        m_mode_nav_id = -1;
        cmds.push_back(SvCommand::journal(
            std::string("NavMode ") +
            (ok ? "confirmed" : ("failed: " + err)) +
            " (id=" + std::to_string(nav_id) + ")"));
        // a failed handler/end_state mode command leaves the FC backstop
        // untouched - the vehicle keeps whatever mode it is already in
        return finish(std::move(cmds));
    }

    if (nav_id != m_pending_nav_id)
    {
        cmds.push_back(SvCommand::journal("nav result id=" + std::to_string(nav_id) +
                                          " ignored (no pending request)"));
        return finish(std::move(cmds));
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
            expectModes({"auto"}, now_ms);   // the FC stayed in AUTO
            cmds.push_back(SvCommand::status());
        }
        return finish(std::move(cmds));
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

            // the FC already sat on the target seq (e.g. resume to the
            // pause seq): no MISSION_CURRENT change will ever arrive, and
            // an ok goto means the adapter saw that seq in AUTO - confirm
            if (m_awaiting_start_seq >= 0 &&
                m_current_seq == m_awaiting_start_seq)
                confirmActivationStart(now_ms, cmds);

            // P2-07/MP-0466: triggers kept while ACTIVATING re-evaluate
            // now that the new mission is ACTIVE
            drainKeptTriggers(now_ms, cmds);
        }
        else
        {
            if (m_engine != SvEngineState::RUNNING)
            {
                // P4B-11: the activation was superseded while the run was
                // already paused (a hold takeover aborts an in-flight
                // upload_start; a pilot mode change pauses the same way) -
                // journal and park the mission instead of faulting
                cmds.push_back(SvCommand::journal(
                    "activation of " + m_active_mission + " aborted while " +
                    svEngineStateName(m_engine) + ": " + err));
                m_mission_state = SvMissionState::NONE;
                cmds.push_back(SvCommand::status());
            }
            else
            {
                fault("activation of mission " + m_active_mission +
                      " failed: " + err, cmds);
            }
        }
        return finish(std::move(cmds));
    }

    // P2-06: gate release goto - retry once after 1 s on failure; a second
    // failure is journaled and the FC is left to its own backstop.
    if (nav_id == m_release_nav_id)
    {
        m_release_nav_id = -1;
        if (ok) return finish(std::move(cmds));
        if (!m_release_retried)
        {
            m_release_retried = true;
            m_release_retry_at_ms = now_ms + 1000;
            cmds.push_back(SvCommand::journal("gate " + m_release_step +
                                              " release failed (" + err +
                                              ") - retrying in 1 s"));
            return finish(std::move(cmds));
        }
        cmds.push_back(SvCommand::journal("gate " + m_release_step +
                                          " release failed twice (" + err +
                                          ") - FC backstop applies"));
        cmds.push_back(SvCommand::error("gate " + m_release_step +
                                        " release failed: " + err));
        return finish(std::move(cmds));
    }

    // goto/hold/... results outside activation: later tasks consume them
    if (!ok)
        cmds.push_back(SvCommand::journal("nav request id=" + std::to_string(nav_id) +
                                          " failed: " + err));
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onAdapterFault (const std::string& reason)
{
    std::vector<SvCommand> cmds;
    fault("nav adapter desync: " + reason, cmds);
    return finish(std::move(cmds));
}


void CSupervisorCore::clearGuided ()
{
    m_guided_active = false;
    m_guided_nav_id = -1;
    m_guided_kind.clear();
    m_guided_on_end_seq = -1;
    m_guided_on_end_name.clear();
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
        return finish(std::move(cmds));
    }
    if (m_guided_active)
    {
        cmds.push_back(SvCommand::error("guided rejected: a guided behaviour (" +
                                        m_active_mission + ") is already active"));
        return finish(std::move(cmds));
    }
    if (m_mission_state != SvMissionState::ACTIVE)
    {
        cmds.push_back(SvCommand::error("guided rejected: no active mission to "
                                        "return to (" +
                                        std::string(svMissionStateName(m_mission_state)) +
                                        ")"));
        return finish(std::move(cmds));
    }

    // validate early - the adapter validates again on the wire format
    if (!params.is_object() || !params.contains("k") || !params["k"].is_string())
    {
        cmds.push_back(SvCommand::error("guided needs 'k' (goto|orbit)"));
        return finish(std::move(cmds));
    }
    const std::string k = params["k"].get<std::string>();
    if (k != "goto" && k != "orbit")
    {
        cmds.push_back(SvCommand::error("guided 'k' must be goto|orbit"));
        return finish(std::move(cmds));
    }
    if (!params.contains("lat") || !params["lat"].is_number() ||
        !params.contains("lng") || !params["lng"].is_number() ||
        !params.contains("alt") || !params["alt"].is_number())
    {
        cmds.push_back(SvCommand::error("guided needs lat/lng/alt"));
        return finish(std::move(cmds));
    }
    if (k == "orbit" &&
        (!params.contains("r") || !params["r"].is_number() ||
         params["r"].get<double>() <= 0.0))
    {
        cmds.push_back(SvCommand::error("guided orbit needs 'r' > 0"));
        return finish(std::move(cmds));
    }
    if (!params.contains("max_s") || !params["max_s"].is_number() ||
        params["max_s"].get<double>() < 1.0 ||
        params["max_s"].get<double>() > 3600.0)
    {
        cmds.push_back(SvCommand::error("guided 'max_s' must be 1..3600"));
        return finish(std::move(cmds));
    }

    // push the active mission like a preemption (P2-07 frame)
    SvFrame f;
    f.mission = m_active_mission;
    f.activation_no = m_activation_no;
    f.fired_rows = m_fired_rows;
    f.hold_acted = m_hold_acted;
    f.last_reached_seq = m_last_reached_seq;
    const auto it = m_package.missions.find(m_active_mission);
    f.resume_seq = (m_current_seq < 1 && it != m_package.missions.end())
                 ? it->second.seg_start
                 : svResumeTarget(m_package, m_current_seq);
    if (f.resume_seq < 1)
    {
        const SvRow* cur_row = m_package.rowBySeq(m_current_seq);
        f.ended_kind = (cur_row != nullptr) ? cur_row->kind : "unknown";
        cmds.push_back(SvCommand::journal("guided: " + f.mission +
                                          " has no resume point (in " +
                                          f.ended_kind + ") - on_end rtl"));
    }
    {
        // SG-05: the guided behaviour is what preempts the mission
        std::vector<SvCommand> pc = pushFrame(f, "guided " + k);
        cmds.insert(cmds.end(), pc.begin(), pc.end());
        if (m_engine == SvEngineState::FAULT) return finish(std::move(cmds));
    }

    // the guided behaviour replaces the active mission in the status
    m_active_mission = "guided:" + k;
    m_mission_state = SvMissionState::ACTIVE;
    m_current_step.clear();
    m_hold_since_ms = -1;
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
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
    expectModes({"guided"}, now_ms);    // P2-10: the FC transits to GUIDED

    cmds.push_back(SvCommand::journal("guided " + k + " requested" +
                                      (reason.empty() ? "" : " (" + reason + ")")));
    cmds.push_back(SvCommand::status());
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onGuidedEndRequest ()
{
    std::vector<SvCommand> cmds;
    if (!m_guided_active)
    {
        cmds.push_back(SvCommand::error("guided_end rejected: no guided behaviour active"));
        return finish(std::move(cmds));
    }
    SvCommand c;
    c.kind = SvCmdKind::NAV_GUIDED_END;
    c.nav_id = m_guided_nav_id;
    cmds.push_back(c);
    cmds.push_back(SvCommand::journal("guided " + m_guided_kind +
                                      " end requested by operator"));
    return finish(std::move(cmds));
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
        return finish(std::move(cmds));
    }

    const std::string kind = m_guided_kind;
    const int dispatched_seq = m_guided_on_end_seq;   // pkg seq, -1 = rtl/hold
    const std::string end_name = m_guided_on_end_name; // "rtl"/"hold" if resolved
    clearGuided();
    cmds.push_back(SvCommand::journal("guided " + kind + " ended (" + why + ")"));

    SvFrame f;
    if (!popFrame(f))
    {
        cmds.push_back(SvCommand::journal("guided ended - preemption stack empty"));
        m_active_mission.clear();
        m_mission_state = SvMissionState::NONE;
        // MP-0466: the lane is free - kept triggers re-evaluate (a pause
        // keeps them for the resume)
        drainKeptTriggers(now_ms, cmds);
        cmds.push_back(SvCommand::status());
        return finish(std::move(cmds));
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

    // "mode" = pilot changed the FC mode; "depilot" = the operator switched
    // DE-Pilot (the owner of DE-driven GUIDED flight) to another operation
    // or disabled it. Both hand control over: nothing returns to AUTO.
    const bool handed_over = (why == "mode" || why == "depilot");
    if (dispatched_seq >= 1 && !handed_over)
    {
        // the FC is already in AUTO at the resume seq - arm only the
        // verification deadline; onFcCurrent confirms current == seq.
        // m_current_seq is reset so a report matching the pre-guided seq
        // is not deduped away before it can confirm the resume.
        m_current_seq = -1;
        m_mission_state = SvMissionState::ACTIVATING;
        m_awaiting_start_seq = f.resume_seq;
        m_activation_deadline_ms = now_ms +
            (m_paged_uploads ? pagedActivationTimeoutMs()
                             : SV_ACTIVATION_TIMEOUT_MS);
        // P2-10: AUTO at the resume seq is our commanded transition
        if (m_engine == SvEngineState::RUNNING)
            expectModes({"auto"}, now_ms);
        cmds.push_back(SvCommand::journal("resuming " + f.mission + " at seq " +
                                          std::to_string(f.resume_seq) +
                                          " (guided end - FC already in AUTO)"));
        // trigger events latched while the behaviour owned the FC are
        // evaluated now (same FIFO as the PAUSED queue)
        while (!m_paused_events.empty())
        {
            const SvEventSeen ev = m_paused_events.front();
            m_paused_events.pop_front();
            evaluateTriggers(ev.name, &ev, now_ms, cmds);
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
            // the mode report may have paused the run already - capture
            // the reason only when it has not
            if (m_engine == SvEngineState::RUNNING)
                pauseRun("pilot:" + (m_fc_mode.empty() ? std::string("mode")
                                                       : m_fc_mode), cmds);
        }
        else if (why == "depilot")
        {
            if (m_engine == SvEngineState::RUNNING)
                pauseRun("pilot:depilot", cmds);
        }
        else if (m_engine == SvEngineState::RUNNING && end_name == "hold")
        {
            // a "hold" on_end leaves the FC in its hold mode (copter
            // GUIDED, plane LOITER, rover HOLD->BRAKE) - expected.
            // rtl/land resolutions stay unexpected: a failsafe-class mode
            // reports through the CONTINGENCY table even when we asked.
            expectModes({"guided", "loiter", "brake"}, now_ms);
        }
    }
    // MP-0466: a parked lane is free - kept triggers re-evaluate while
    // RUNNING; a pauseRun above keeps them for the resume instead
    drainKeptTriggers(now_ms, cmds);
    cmds.push_back(SvCommand::status());
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onHoldEnded (const std::string& why,
                                                     const int64_t now_ms)
{
    std::vector<SvCommand> cmds;
    (void) now_ms;

    cmds.push_back(SvCommand::journal("hold ended (" + why + ")"));

    const bool direct_takeover = (why == "gcs" || why == "depilot");
    const bool operator_parked = (m_engine == SvEngineState::PAUSED &&
                                  m_pause_reason == "operator");
    if ((m_engine == SvEngineState::RUNNING && direct_takeover) ||
        (operator_parked && (direct_takeover || why == "mode")))
    {
        // another owner controls the vehicle - same posture as a pilot
        // mode change; the stack is kept. A mode takeover reaches here
        // after the mode report, so m_fc_mode names the pilot's mode.
        const std::string reason = (why == "mode")
            ? "pilot:" + (m_fc_mode.empty() ? std::string("mode") : m_fc_mode)
            : "pilot:" + why;
        pauseRun(reason, cmds);
        // an in-flight activation must not FAULT on the late
        // ok:false "hold taken over" result - disarm its bookkeeping;
        // onNavResult journals the result without faulting a PAUSED run
        m_awaiting_start_seq = -1;
        m_activation_deadline_ms = -1;
    }
    cmds.push_back(SvCommand::status());
    return finish(std::move(cmds));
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

    // P2-10: the comm line offline longer than sv_comm_lost_s fires the
    // comm_lost handler (once per run, RUNNING only - applyHandler gates).
    // P4A-11: on a fleet package comm_lost means ISOLATED - the server
    // link down AND no roster message from any bound peer for the same
    // threshold. A vehicle still hearing a peer is not comm-lost.
    if (m_engine == SvEngineState::RUNNING && m_comm_offline_since_ms >= 0 &&
        now_ms - m_comm_offline_since_ms >= (int64_t) m_cfg_comm_lost_s * 1000)
    {
        if (m_package.has_fleet)
        {
            const int64_t heard_ago =
                (m_peer_heard_ms >= 0) ? now_ms - m_peer_heard_ms : -1;
            const bool peers_silent =
                heard_ago < 0 ||
                heard_ago >= (int64_t) m_cfg_comm_lost_s * 1000;
            if (peers_silent)
                applyHandler("comm_lost",
                    "server offline " +
                        std::to_string((now_ms - m_comm_offline_since_ms) / 1000) +
                        "s >= " + std::to_string(m_cfg_comm_lost_s) + "s" +
                        (heard_ago >= 0
                            ? ", last peer heard " +
                              std::to_string(heard_ago / 1000) + "s ago"
                            : ", no bound peer heard"),
                    now_ms, cmds);
            // else: a bound peer is still heard - not isolated
        }
        else
        {
            applyHandler("comm_lost",
                         "offline " +
                             std::to_string((now_ms - m_comm_offline_since_ms) / 1000) +
                             "s >= " + std::to_string(m_cfg_comm_lost_s) + "s",
                         now_ms, cmds);
        }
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

    // P4A-10: level-based conditions (time gates, roster counts, peer
    // loss) change without an event - the hold re-evaluates every tick;
    // the IO layer shortens the tick to 20 ms inside the last 1.5 s
    evaluateHolds(now_ms, cmds);
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onActivateMission (const std::string& mission_id,
                                                           const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    if (m_engine != SvEngineState::RUNNING)
    {
        cmds.push_back(SvCommand::error("activate rejected: engine is " +
                                        std::string(svEngineStateName(m_engine))));
        return finish(std::move(cmds));
    }
    if (m_guided_active)
    {
        // P2-09: the FC is in GUIDED under a lease - a mission switch has
        // to wait for the guided behaviour to end
        cmds.push_back(SvCommand::error("activate rejected: guided behaviour active"));
        return finish(std::move(cmds));
    }
    // P4A-11: the operation ended - no new activations (a sensor mission
    // is refused again in the lane, which stops it at the source)
    if (m_operation_ended)
    {
        cmds.push_back(SvCommand::journal("activate " + mission_id +
                                          " suppressed (op ended)"));
        return finish(std::move(cmds));
    }
    const auto it = m_package.missions.find(mission_id);
    const auto tit = m_package.templates.find(mission_id);
    if (it == m_package.missions.end() && tit == m_package.templates.end())
    {
        cmds.push_back(SvCommand::error("activate rejected: unknown mission '" +
                                        mission_id + "'"));
        return finish(std::move(cmds));
    }
    // SU-02: a sensor mission goes to the sensor lane - it never
    // occupies the nav mission state or sends an FC command
    if (it != m_package.missions.end() && it->second.is_sensor)
    {
        SvCommand sa;
        sa.kind = SvCmdKind::SENSOR_ACTIVATE;
        sa.name = mission_id;
        sa.text = "manual";
        cmds.push_back(sa);
        return finish(std::move(cmds));
    }
    // P2-07: manual activation follows the trigger rules with the
    // mission's own priority (manual missions can start only this way)
    if (mission_id == m_active_mission)
    {
        cmds.push_back(SvCommand::journal("activate " + mission_id +
                                          " suppressed (already active)"));
        return finish(std::move(cmds));
    }
    if (missionOnStack(mission_id))
    {
        cmds.push_back(SvCommand::journal("activate " + mission_id +
                                          " suppressed (on preemption stack)"));
        return finish(std::move(cmds));
    }
    // P4B-04: a manual template activation runs without a triggering
    // envelope - ctx.event is null and once_per resolves to 'event'
    const Json_de ctx = instCtx(nullptr);
    if (tit != m_package.templates.end())
        maybeActivate({nullptr, &tit->second, tit->second.priority, 0},
                      mission_id, true, ctx, now_ms, cmds);
    else
        maybeActivate({&it->second, nullptr, it->second.priority,
                       it->second.seg_start},
                      mission_id, true, ctx, now_ms, cmds);
    return finish(std::move(cmds));
}


// ---------------------------------------------------------------- P4B-09

std::vector<SvCommand> CSupervisorCore::onActivationApproved (
        const std::string& mission_id, const Json_de& cont,
        const std::string& approved_kind, const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    // a granted request re-enters the normal activation path - every
    // gate re-runs fresh (the world may have moved while the request
    // was pending; the only thing the grant skips is asking again)
    if (m_engine != SvEngineState::RUNNING)
    {
        cmds.push_back(SvCommand::journal("approval grant for " + mission_id +
                                          " dropped: engine is " +
                                          svEngineStateName(m_engine)));
        return finish(std::move(cmds));
    }
    if (m_operation_ended)
    {
        cmds.push_back(SvCommand::journal("approval grant for " + mission_id +
                                          " suppressed (op ended)"));
        return finish(std::move(cmds));
    }
    const auto it = m_package.missions.find(mission_id);
    const auto tit = m_package.templates.find(mission_id);
    if (it == m_package.missions.end() && tit == m_package.templates.end())
    {
        cmds.push_back(SvCommand::journal("approval grant for unknown " +
                                          mission_id + " dropped"));
        return finish(std::move(cmds));
    }
    if (mission_id == m_active_mission || missionOnStack(mission_id))
    {
        cmds.push_back(SvCommand::journal("approval grant for " + mission_id +
                                          " suppressed (already active/on stack)"));
        return finish(std::move(cmds));
    }

    // rebuild the deferred ctx: the stored envelope + the live
    // self/target/op/peers view (moved since raise time)
    const Json_de event = (cont.is_object() && cont.contains("event"))
                        ? cont["event"] : Json_de(nullptr);
    Json_de ctx = buildInstCtx(event);
    if (cont.is_object() && cont.contains("alloc") &&
        cont["alloc"].is_object())
        ctx["alloc"] = cont["alloc"];
    const bool manual = cont.is_object() && cont.contains("manual") &&
                        cont["manual"].is_boolean() &&
                        cont["manual"].get<bool>();
    const std::string cause =
        (cont.is_object() && cont.contains("cause") &&
         cont["cause"].is_string())
            ? cont["cause"].get<std::string>() : mission_id;

    if (tit != m_package.templates.end())
        maybeActivate({nullptr, &tit->second, tit->second.priority, 0},
                      cause, manual, ctx, now_ms, cmds, approved_kind);
    else
        maybeActivate({&it->second, nullptr, it->second.priority,
                       it->second.seg_start},
                      cause, manual, ctx, now_ms, cmds, approved_kind);
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onActivationDenied (
        const std::string& mission_id, const std::string& once_key,
        const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    (void) now_ms;
    // a denied activation consumes the once_per key - the same trigger
    // never re-raises the request; the operator retries manually
    consumeOnceKey(once_key);
    cmds.push_back(SvCommand::journal("activation approval for " +
                                      mission_id + " denied" +
                                      (once_key.empty() ? std::string()
                                       : " (once " + once_key + " consumed)")));
    cmds.push_back(SvCommand::status());
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onActionApproved (
        const Json_de& cont, const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    (void) now_ms;
    const int row_index = (cont.is_object() && cont.contains("row_index") &&
                           cont["row_index"].is_number())
                        ? cont["row_index"].get<int>() : -1;
    const SvRow* row = m_package.rowAt(row_index);
    // the row may belong to a mission preempted while the request was
    // pending - dispatch only if it is still the active one (the frame's
    // fired set already counts it consumed). And the action only fires
    // WHILE its anchor hold is still the FC's current item - a grant
    // that lands after the hold expired/released drops nothing
    if (row == nullptr || row->kind != "action" ||
        row->mission != m_active_mission ||
        (row->at_seq >= 1 && row->at_seq != m_current_seq))
    {
        cmds.push_back(SvCommand::journal(
            "action approval grant dropped (row " +
            std::to_string(row_index) + " stale" +
            ((row != nullptr && row->at_seq >= 1 &&
              row->at_seq != m_current_seq)
                 ? ", hold seq " + std::to_string(row->at_seq) +
                   " no longer current" : "") + ")"));
        return finish(std::move(cmds));
    }
    const std::string action_id =
        (cont.contains("action_id") && cont["action_id"].is_string())
            ? cont["action_id"].get<std::string>()
            : makeActionId(row_index);
    // MP-0519: approval is permission, not a frozen fact snapshot. The
    // physical world may have changed while the operator decided, so the
    // prechecks run again immediately before dispatch.
    if (!evalActionPrechecks(*row, row_index, action_id, "grant", cmds))
        return finish(std::move(cmds));
    SvCommand c;
    c.kind = SvCmdKind::DISPATCH_ACTION;
    c.row_index = row_index;
    c.action_id = action_id;
    cmds.push_back(c);
    cmds.push_back(SvCommand::journal("action " + row->extraString("do") +
                                      " approved id=" + c.action_id +
                                      (row->step.rfind("gen:", 0) == 0
                                           ? " gen=" + row->mission
                                           : "")));
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onActionDenied (
        const std::string& action, const int row_index)
{
    std::vector<SvCommand> cmds;

    cmds.push_back(SvCommand::journal("action " + action +
                                      " (row " + std::to_string(row_index) +
                                      ") approval denied - not dispatched"));
    cmds.push_back(SvCommand::status());
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onActivationAborted (
        const std::string& why, const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    (void) now_ms;
    if (m_mission_state != SvMissionState::ACTIVATING)
    {
        cmds.push_back(SvCommand::journal("activation abort ignored (" + why +
                                          " - not activating)"));
        return finish(std::move(cmds));
    }
    // park the mission: the vehicle never moved, so the run continues
    // and the same trigger (or a manual activate) can try again
    cmds.push_back(SvCommand::journal("activation of mission " +
                                      m_active_mission + " aborted: " + why));
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_pending_nav_id = -1;
    m_awaiting_start_seq = -1;
    m_activation_deadline_ms = -1;
    // MP-0466: the lane is free - kept triggers re-evaluate now (the
    // abort comment above is exactly the "try again" they get)
    drainKeptTriggers(now_ms, cmds);
    cmds.push_back(SvCommand::status());
    return finish(std::move(cmds));
}


// ---------------------------------------------------------------- decisions

bool CSupervisorCore::missionOnStack (const std::string& mission_id) const
{
    for (const SvFrame& f : m_preemption_stack)
        if (f.mission == mission_id) return true;
    return false;
}


// ---------------------------------------------------------------- P4B-04 ctx

Json_de CSupervisorCore::instCtx (const SvEventSeen* ev) const
{
    // event = the triggering envelope {id,n,p,src,t,tgt} (null for a
    // manual/op.start activation)
    Json_de event = Json_de(nullptr);
    if (ev != nullptr)
        event = {{"id", ev->envelope_id}, {"n", ev->name},
                 {"p", ev->payload.is_object() ? ev->payload : Json_de::object()},
                 {"src", ev->source_party}, {"t", ev->fleet_time_ms},
                 {"tgt", ev->target_id},
                 {"rl", ev->rl}, {"via", ev->via}};   // P4F-05
    return buildInstCtx(event);
}


Json_de CSupervisorCore::buildInstCtx (const Json_de& event) const
{
    // target = the world-model entry the envelope names (payload tid,
    // else envelope tgt) - null when there is no match
    Json_de target = Json_de(nullptr);
    const std::string tid = inst::svInstEventTid(event);
    if (!tid.empty() && m_inst_ctx != nullptr)
        target = m_inst_ctx->svInstTargetJson(tid);

    const Json_de self = (m_inst_ctx != nullptr)
                       ? m_inst_ctx->svInstSelfJson() : Json_de(nullptr);
    // P4B-07: the roster peer snapshot the climb-first transit's near
    // check consults (ctx.peers; null on a context-free test core)
    const Json_de peers = (m_inst_ctx != nullptr)
                        ? m_inst_ctx->svInstPeersJson() : Json_de(nullptr);
    const Json_de op = {
        {"area",   m_package.area.is_null()   ? Json_de(nullptr) : m_package.area},
        {"params", m_package.params.is_null() ? Json_de(nullptr) : m_package.params},
        // P4B-09: the takeoff prepend resolves self.alt_layer through it
        {"alt_layers", m_package.alt_layers.is_null()
                     ? Json_de(nullptr) : m_package.alt_layers}};

    return {{"event", event}, {"target", target},
            {"self", self}, {"op", op}, {"peers", peers}};
}


const SvEventSeen* CSupervisorCore::newestEventSeen (const std::string& name) const
{
    for (auto it = m_seen_events.rbegin(); it != m_seen_events.rend(); ++it)
        if (it->name == name) return &*it;
    return nullptr;
}


void CSupervisorCore::consumeOnceKey (const std::string& key)
{
    if (!key.empty()) m_once_keys.insert(key);
}


// ---------------------------------------------------------------- P4F-05
// launch-grant route check + the live-approval fallback (D3)

SvLaunchRouteResult CSupervisorCore::launchRouteCheckFor (
        const std::vector<SvFcItem>& items, const Json_de& ctx) const
{
    SvLaunchRouteResult r;
    if (!m_launch_env_ok)
    {
        r.ok = false;
        r.reasons.push_back("no envelope");
        return r;
    }
    // home = ctx.self.pos ([lat,lng,alt_rel] - the roster/self snapshot);
    // a null/missing position cannot prove the area or range bounds
    const Json_de pos = (ctx.is_object() && ctx.contains("self") &&
                         ctx["self"].is_object())
                      ? ctx["self"].value("pos", Json_de(nullptr))
                      : Json_de(nullptr);
    if (!pos.is_array() || pos.size() < 2 ||
        !pos[0].is_number() || !pos[1].is_number())
    {
        r.ok = false;
        r.reasons.push_back("home unknown");
        return r;
    }
    const geo::GeoLla home{pos[0].get<double>(), pos[1].get<double>()};
    return svLaunchRouteCheck(m_launch_env, items, home);
}


void CSupervisorCore::launchRefuseFallback (
        const std::string& mission_id,
        const std::vector<std::string>& reasons,
        const Json_de& ctx, const bool manual,
        const std::string& cause, const std::string& once_key,
        std::vector<SvCommand>& cmds)
{
    std::string joined;
    for (const std::string& w : reasons)
    {
        if (!joined.empty()) joined += ",";
        joined += w;
    }
    cmds.push_back(SvCommand::journal("LAUNCH_REFUSED " + mission_id +
                                      " " + joined));
    // the status surface mirrors every refusal - the decision-path
    // refusals set it directly, this core fallback rides a command
    cmds.push_back(SvCommand::launch_refusal(joined));
    // the same continuation the original launch request carried - the
    // refused array tells the shell's grant check not to re-decide and
    // the GCS why the grant failed (D3)
    const Json_de event = ctx.contains("event") ? ctx["event"]
                                                : Json_de(nullptr);
    std::string eid;
    if (event.is_object() && event.contains("id") && event["id"].is_string())
        eid = event["id"].get<std::string>();
    if (eid.empty()) eid = manual ? "manual" : "0";
    Json_de cont = {{"event", event},
                    {"manual", manual},
                    {"cause", cause}};
    if (ctx.contains("alloc")) cont["alloc"] = ctx["alloc"];
    Json_de refused = Json_de::array();
    for (const std::string& w : reasons) refused.push_back(w);
    pushApprovalReq(cmds, "launch", mission_id, Json_de("operator"), cont,
                    once_key, "launch|" + mission_id + "|" + eid,
                    {{"refused", refused}});
    cmds.push_back(SvCommand::journal("launch of " + mission_id +
                                      " awaits approval"));
}


void CSupervisorCore::pushApprovalReq (std::vector<SvCommand>& cmds,
                                       const std::string& kind,
                                       const std::string& mission_id,
                                       const Json_de& policy,
                                       const Json_de& continuation,
                                       const std::string& once_key,
                                       const std::string& dedup,
                                       const Json_de& extra)
{
    // P4B-09: APPROVAL_REQ - the IO layer raises the request on its
    // pending table (uuid + deadline) and journals it; the stored
    // continuation comes back verbatim on resolve
    SvCommand c;
    c.kind = SvCmdKind::APPROVAL_REQ;
    c.name = mission_id;
    Json_de p = {
        {"kind",     kind},
        {"mission",  mission_id},
        {"policy",   policy.is_null() ? Json_de("operator") : policy},
        {"ctx",      continuation},
        {"once_key", once_key},
        {"dedup",    dedup},
    };
    if (extra.is_object())
        for (auto it = extra.begin(); it != extra.end(); ++it)
            p[it.key()] = it.value();
    c.payload = p;
    cmds.push_back(c);
}


void CSupervisorCore::injectSegment (SvDynamicSegment& seg)
{
    if (m_dyn_fc_base < 0)
    {
        // remember the static layout end - a fresh run strips the
        // injections back to these bases
        m_dyn_fc_base = (int) m_package.fc_items.size();
        m_dyn_rows_base = (int) m_package.rows.size();
    }
    inst::svInjectDynamicSegment(m_package, seg);
}


void CSupervisorCore::stripDynamicFromPackage ()
{
    if (m_dyn_fc_base >= 0)
    {
        m_package.fc_items.resize((size_t) m_dyn_fc_base);
        m_dyn_fc_base = -1;
    }
    if (m_dyn_rows_base >= 0)
    {
        m_package.rows.resize((size_t) m_dyn_rows_base);
        m_dyn_rows_base = -1;
    }
    for (auto it = m_package.missions.begin(); it != m_package.missions.end();)
        it = it->second.is_dynamic ? m_package.missions.erase(it)
                                   : std::next(it);
    m_package.buildIndexes();
    m_dyn_segments.clear();
    m_once_keys.clear();
    m_active_trigger_event = Json_de(nullptr);
}


void CSupervisorCore::restoreDynamicSegments (const Json_de& saved)
{
    if (!saved.is_object() || !saved.contains("dyn") ||
        !saved["dyn"].is_array()) return;
    for (const Json_de& dj : saved["dyn"])
    {
        SvDynamicSegment seg;
        if (!inst::svDynamicSegmentFromJson(dj, seg)) continue;
        // idempotent: bootResync and onRestoreRun both call this
        bool have = false;
        for (const SvDynamicSegment& s : m_dyn_segments)
            if (s.instance_key == seg.instance_key) { have = true; break; }
        if (have) continue;
        const int declared_base = seg.seg_start;
        injectSegment(seg);
        if (declared_base >= 1 && declared_base != seg.seg_start)
        {
            // the package the run file was written against differs -
            // the saved seqs cannot be trusted
            m_last_error = "dynamic segment " + seg.instance_key +
                           " rebased " + std::to_string(declared_base) + " -> " +
                           std::to_string(seg.seg_start);
        }
        m_dyn_segments.push_back(seg);
    }
}


bool CSupervisorCore::triggerNameMatch (const std::string& event) const
{
    for (const auto& kv : m_package.missions)
    {
        const SvMission& m = kv.second;
        if (m.is_sensor || m.is_dynamic) continue;
        const bool match =
            (m.trigger.type == SvTriggerType::OP_START && event == "op.start") ||
            (m.trigger.type == SvTriggerType::EVENT    && m.trigger.event == event);
        if (!match) continue;
        if (m.id == m_active_mission) continue;
        if (missionOnStack(m.id)) continue;
        return true;
    }
    for (const auto& kv : m_package.templates)
    {
        const SvTemplate& t = kv.second;
        const bool match =
            (t.trigger.type == SvTriggerType::OP_START && event == "op.start") ||
            (t.trigger.type == SvTriggerType::EVENT    && t.trigger.event == event);
        if (!match) continue;
        if (t.id == m_active_mission) continue;
        if (missionOnStack(t.id)) continue;
        return true;
    }
    return false;
}


SvTrigCandidate CSupervisorCore::bestTriggerCandidate (const std::string& event,
                                                     const Json_de& ctx,
                                                     std::vector<SvCommand>& cmds,
                                                     const bool missions_only)
{
    // candidates in declaration order: missions by segment start, then
    // templates by id (the map order) - the list is then stable-sorted
    // by priority so ties keep that order (P2-07's earlier-segment rule)
    std::vector<SvTrigCandidate> cands;
    for (const auto& kv : m_package.missions)
    {
        const SvMission& m = kv.second;
        if (m.is_sensor) continue;   // SU-02: the sensor lane owns its
                                     // missions' triggers
        if (m.is_dynamic) continue;  // P4B-04: the instance records the
                                     // template's trigger; the template
                                     // itself is the candidate (a new
                                     // instance), never the old segment
        const bool match =
            (m.trigger.type == SvTriggerType::OP_START && event == "op.start") ||
            (m.trigger.type == SvTriggerType::EVENT    && m.trigger.event == event);
        if (!match) continue;
        if (m.id == m_active_mission) continue;       // already active
        if (missionOnStack(m.id)) continue;           // on the preemption stack
        cands.push_back({&m, nullptr, m.priority, m.seg_start});
    }
    if (!missions_only)
    {
        int order = (int) m_package.fc_items.size() + 1; // after every
                                                       // static segment
        for (const auto& kv : m_package.templates)
        {
            const SvTemplate& t = kv.second;
            const bool match =
                (t.trigger.type == SvTriggerType::OP_START && event == "op.start") ||
                (t.trigger.type == SvTriggerType::EVENT    && t.trigger.event == event);
            if (!match) continue;
            if (t.id == m_active_mission) continue;
            if (missionOnStack(t.id)) continue;
            cands.push_back({nullptr, &t, t.priority, order++});
        }
    }
    std::stable_sort(cands.begin(), cands.end(),
        [] (const SvTrigCandidate& a, const SvTrigCandidate& b)
        { return a.priority > b.priority; });

    // P4B-04: the when/once_per gate - a failed gate skips the candidate
    // and the next one in priority order is tried
    for (const SvTrigCandidate& c : cands)
    {
        const SvTrigger& trig = (c.mission != nullptr) ? c.mission->trigger
                                                       : c.tmpl->trigger;
        const std::string& id = (c.mission != nullptr) ? c.mission->id
                                                       : c.tmpl->id;
        const inst::SvTrigGateResult g =
            inst::svTriggerGate(trig, id, ctx, m_once_keys);
        switch (g.gate)
        {
            case inst::SvTrigGate::PASS:
                return c;
            case inst::SvTrigGate::WHEN_ERROR:
                cmds.push_back(SvCommand::journal(g.error));   // EXPR_ERR ...
                break;
            case inst::SvTrigGate::ONCE_USED:
                cmds.push_back(SvCommand::journal("ONCE_SKIP " + id +
                                                  " key=" + g.once_key));
                break;
            case inst::SvTrigGate::WHEN_FALSE:
            default:
                break;      // a false `when` is the common case - silent
        }
    }
    return SvTrigCandidate{};
}


void CSupervisorCore::evaluateTriggers (const std::string& event,
                                        const SvEventSeen* seen, const int64_t now_ms,
                                        std::vector<SvCommand>& cmds)
{
    // P4A-11: after OP_END no mission activates - a matching trigger is
    // journaled as suppressed and the nav lane stays as it is. Covers
    // every caller (live events, the resume/queued replay, op.start).
    // MP-0521: the one exception is the post-end recovery lane - while
    // the vehicle is still airborne (the run completes on disarm) a
    // declared event may activate a STATIC mission, e.g. island_rescue's
    // deck.landing_failed -> safe_land_fallback during the return leg.
    // Templates stay suppressed: their approval/alloc machinery is wound
    // down at op end and a fresh instantiation has no place in a closing
    // run.
    if (m_operation_ended)
    {
        const SvEventSeen* seenv = (seen != nullptr) ? seen
                                                  : newestEventSeen(event);
        const Json_de ctx = instCtx(seenv);
        const SvTrigCandidate cand = bestTriggerCandidate(event, ctx, cmds,
                                                          true);
        if (cand.mission != nullptr)
        {
            std::string why;
            if (seenv != nullptr && seenv->payload.is_object()
                && seenv->payload.contains("reason")
                && seenv->payload["reason"].is_string())
                why = " reason=" + seenv->payload["reason"].get<std::string>();
            cmds.push_back(SvCommand::journal("post-end trigger " + event +
                                              " -> mission " + cand.mission->id + why));
            maybeActivate(cand, event, false, ctx, now_ms, cmds);
            return;
        }
        for (const auto& kv : m_package.missions)
        {
            const SvMission& m = kv.second;
            if (m.is_sensor || m.is_dynamic) continue;
            const bool match =
                (m.trigger.type == SvTriggerType::OP_START && event == "op.start") ||
                (m.trigger.type == SvTriggerType::EVENT    && m.trigger.event == event);
            if (!match) continue;
            if (m.id == m_active_mission || missionOnStack(m.id)) continue;
            cmds.push_back(SvCommand::journal("trigger " + event + " for " +
                                              m.id + " suppressed (op ended)"));
        }
        for (const auto& kv : m_package.templates)
        {
            const SvTemplate& t = kv.second;
            const bool match =
                (t.trigger.type == SvTriggerType::OP_START && event == "op.start") ||
                (t.trigger.type == SvTriggerType::EVENT    && t.trigger.event == event);
            if (!match) continue;
            if (t.id == m_active_mission || missionOnStack(t.id)) continue;
            cmds.push_back(SvCommand::journal("trigger " + event + " for " +
                                              t.id + " suppressed (op ended)"));
        }
        return;
    }

    // P4B-04: the ctx is built once per trigger event - every candidate's
    // `when` and the winning template's instantiation share it. A queued
    // replay carries its own detection (D11a); a live trigger resolves
    // the newest seen row by name
    const Json_de ctx = instCtx(seen != nullptr ? seen
                                              : newestEventSeen(event));
    const SvTrigCandidate cand = bestTriggerCandidate(event, ctx, cmds);
    if (cand.mission == nullptr && cand.tmpl == nullptr)
    {
        // no candidate: journal the suppression when a matching mission
        // exists but is already active or preempted on the stack
        for (const auto& kv : m_package.missions)
        {
            const SvMission& m = kv.second;
            if (m.is_sensor || m.is_dynamic) continue;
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
        for (const auto& kv : m_package.templates)
        {
            const SvTemplate& t = kv.second;
            const bool match =
                (t.trigger.type == SvTriggerType::OP_START && event == "op.start") ||
                (t.trigger.type == SvTriggerType::EVENT    && t.trigger.event == event);
            if (!match) continue;
            if (t.id == m_active_mission)
                cmds.push_back(SvCommand::journal("trigger " + event + " for " +
                                                  t.id + " suppressed (already active)"));
            else if (missionOnStack(t.id))
                cmds.push_back(SvCommand::journal("trigger " + event + " for " +
                                                  t.id + " suppressed (on preemption stack)"));
        }
        return;
    }
    maybeActivate(cand, event, false, ctx, now_ms, cmds);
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
    // drains the kept trigger queue.
    if (m_mission_state == SvMissionState::ACTIVATING &&
        m_pending_nav_id < 0)
    {
        m_mission_state = SvMissionState::ACTIVE;
        cmds.push_back(SvCommand::journal("mission " + m_active_mission +
                                          " active (activation " +
                                          std::to_string(m_activation_no) + ")"));
        cmds.push_back(SvCommand::status());
        drainKeptTriggers(now_ms, cmds);
    }
}


/// MP-0466 (D11b): rebuild the firing detection from an instantiation
/// ctx's "event" block (the fields instCtx writes: id,n,p,src,t,tgt,
/// rl,via). A ctx without an event envelope (manual, op.start) returns
/// false - the keep then replays by name like the old pending slot did.
static bool svEventSeenFromCtx (const Json_de& ctx, SvEventSeen& out)
{
    if (!ctx.contains("event") || !ctx["event"].is_object()) return false;
    const Json_de& e = ctx["event"];
    if (!e.contains("n") || !e["n"].is_string() ||
        e["n"].get<std::string>().empty())
        return false;
    out = SvEventSeen();
    out.name = e["n"].get<std::string>();
    if (e.contains("id") && e["id"].is_string())
        out.envelope_id = e["id"].get<std::string>();
    if (e.contains("p") && e["p"].is_object())
        out.payload = e["p"];
    if (e.contains("src") && e["src"].is_string())
        out.source_party = e["src"].get<std::string>();
    if (e.contains("t") && e["t"].is_number())
        out.fleet_time_ms = e["t"].get<int64_t>();
    if (e.contains("tgt") && e["tgt"].is_string())
        out.target_id = e["tgt"].get<std::string>();
    if (e.contains("rl") && e["rl"].is_string())
        out.rl = e["rl"].get<std::string>();
    if (e.contains("via") && e["via"].is_string())
        out.via = e["via"].get<std::string>();
    return true;
}


void CSupervisorCore::keepTrigger (const std::string& cause, const bool manual,
                                   const Json_de& ctx, const std::string& cand_id,
                                   const SvOnBusy on_busy,
                                   const std::string& why,
                                   std::vector<SvCommand>& cmds)
{
    // MP-0500: the candidate's on_busy policy gates the keep. 'drop'
    // discards the trigger while the lane is busy; 'replace' keeps only
    // the newest kept trigger for this mission/template id - an older
    // kept entry for it is superseded before the new one queues.
    if (on_busy == SvOnBusy::DROP)
    {
        cmds.push_back(SvCommand::journal("trigger " + cause + " for " +
                                          cand_id + " dropped (on_busy drop)"));
        return;
    }
    SvKeptTrigger k;
    k.manual   = manual;
    k.cause    = cause;
    k.mission  = cand_id;
    k.has_seen = !manual && svEventSeenFromCtx(ctx, k.seen);
    if (on_busy == SvOnBusy::REPLACE)
    {
        for (auto it = m_kept_triggers.begin(); it != m_kept_triggers.end(); )
        {
            if (it->mission == cand_id)
            {
                cmds.push_back(SvCommand::journal("replaced kept trigger " +
                                                  it->cause + " for " +
                                                  cand_id +
                                                  " (on_busy replace)"));
                it = m_kept_triggers.erase(it);
            }
            else
                ++it;
        }
    }
    // a resend of a detection that is already queued adds nothing - same
    // cause, same envelope id. An entry without an envelope id cannot be
    // proven the same detection, so it always keeps (the queue cap is
    // its bound)
    if (k.has_seen && !k.seen.envelope_id.empty())
        for (const SvKeptTrigger& q : m_kept_triggers)
            if (q.has_seen && q.cause == k.cause &&
                q.seen.envelope_id == k.seen.envelope_id)
            {
                cmds.push_back(SvCommand::journal("trigger " + cause +
                                                  " for " + cand_id +
                                                  " already kept"));
                return;
            }
    // the queue is bounded - past the cap the trigger drops, same as the
    // paused queue's overflow policy
    if (m_kept_triggers.size() >= SV_KEPT_TRIGGER_MAX)
    {
        cmds.push_back(SvCommand::journal("trigger " + cause + " for " + cand_id +
                                          " dropped - trigger queue full"));
        return;
    }
    m_kept_triggers.push_back(k);
    cmds.push_back(SvCommand::journal("trigger " + cause + " for " + cand_id +
                                      " kept (" + why + ")"));
}


void CSupervisorCore::drainKeptTriggers (const int64_t now_ms,
                                         std::vector<SvCommand>& cmds)
{
    // the run must be RUNNING - a park while PAUSED (or a fault) keeps
    // the queue for the next drain, the same rule live events obey
    if (m_engine != SvEngineState::RUNNING) return;
    // each entry evaluates at most once per call - an entry that
    // re-keeps waits for the next lane change, so the loop can never
    // chase a re-queued tail forever
    std::size_t left = m_kept_triggers.size();
    while (left-- > 0 && !m_kept_triggers.empty() &&
           m_mission_state != SvMissionState::ACTIVATING &&
           m_mission_state != SvMissionState::CONTINGENCY)
    {
        const SvKeptTrigger k = m_kept_triggers.front();
        m_kept_triggers.pop_front();
        if (k.manual)
        {
            const auto it = m_package.missions.find(k.cause);
            if (it != m_package.missions.end() && !it->second.is_dynamic)
            {
                maybeActivate({&it->second, nullptr, it->second.priority,
                               it->second.seg_start},
                              k.cause, true, instCtx(nullptr), now_ms, cmds);
            }
            else
            {
                const auto tt = m_package.templates.find(k.cause);
                if (tt != m_package.templates.end())
                    maybeActivate({nullptr, &tt->second, tt->second.priority, 0},
                                  k.cause, true, instCtx(nullptr), now_ms, cmds);
            }
        }
        else
            evaluateTriggers(k.cause, k.has_seen ? &k.seen : nullptr,
                             now_ms, cmds);
    }
}


// MP-0518: the signed-plan automatic launch decision. Every template
// precheck must evaluate boolean true; a false value, an expression
// error or an empty-evaluated list journals LAUNCH_AUTO_REFUSED and the
// vehicle stays disarmed. A pass journals LAUNCH_AUTO with the same
// evidence shape ACTION_ALLOW/REFUSED uses, and the caller activates
// with approved_kind "auto_launch" - svInstantiate re-runs the
// prechecks fail-closed before the segment is generated.
bool CSupervisorCore::autoLaunchPrechecksPass (const SvTemplate& tmpl,
        const std::string& cand_id, const Json_de& ctx,
        std::vector<SvCommand>& cmds)
{
    const auto cause = svCtxEventIdSrc(ctx);
    const std::string cause_text = svJournalToken(cause.first) + "/" +
                                   svJournalToken(cause.second);
    Json_de evidence = Json_de::array();
    int failed_index = -1;
    std::string failure;

    for (int i = 0; i < (int) tmpl.precheck.size(); ++i)
    {
        const std::string& src = tmpl.precheck[i];
        const de::expr::ExprResult result =
            inst::svInstEvalTemplateExpr(src, ctx);
        evidence.push_back(svActionPrecheckEvidence(i, src, result, ctx));
        if (!result.ok)
        {
            failed_index = i;
            failure = "error:" + result.error;
            break;
        }
        if (!(result.value.is_boolean() && result.value.get<bool>()))
        {
            failed_index = i;
            failure = "false";
            break;
        }
    }

    if (failed_index < 0)
    {
        cmds.push_back(SvCommand::journal(
            "LAUNCH_AUTO " + cand_id +
            " cause=" + cause_text +
            " evidence=" + svActionEvidenceDump(evidence)));
        return true;
    }

    cmds.push_back(SvCommand::journal(
        "LAUNCH_AUTO_REFUSED " + cand_id +
        " cause=" + cause_text +
        " precheck=" + std::to_string(failed_index) +
        " result=" + failure +
        " evidence=" + svActionEvidenceDump(evidence)));
    return false;
}


void CSupervisorCore::maybeActivate (const SvTrigCandidate& cand, const std::string& cause,
                                     const bool manual, const Json_de& ctx,
                                     const int64_t now_ms,
                                     std::vector<SvCommand>& cmds,
                                     std::string approved_kind)
{
    const char* reason = manual ? "manual" : "trigger";
    const std::string cand_id = (cand.mission != nullptr) ? cand.mission->id
                                                          : cand.tmpl->id;
    // MP-0500: the candidate's on_busy policy gates every keep below
    const SvOnBusy cand_on_busy = (cand.mission != nullptr)
                                ? cand.mission->on_busy : cand.tmpl->on_busy;

    // P4B-07: sep_policy "block_new" - a fresh SEP_ALERT refuses new
    // activations for 30 s; the trigger is refused, never consumed (it
    // can win a later event)
    if (now_ms < m_sep_block_until_ms)
    {
        cmds.push_back(SvCommand::journal("SEP_BLOCK " + cand_id));
        return;
    }

    // SU-02 (D7): a flight mission can never activate while the vehicle
    // is disarmed - the run continues, the trigger is refused. The check
    // only applies once an armed report exists; a static unit never
    // reports one and never gets here (its sensor missions are elsewhere).
    // P4B-09: for a start:"ground"+auto_launch role the launch approval
    // replaces the refusal (the request rides APPROVAL_REQ; the granted
    // re-entry sets approved_kind "launch" and beginActivation emits
    // NAV_LAUNCH). A launch approval is NEVER "auto" - an auto policy
    // field degrades to "operator" here.
    // P4F-05: "launch_grant" passes the same gate - the shell already
    // decided the grant, the route check runs at activation time.
    // MP-0518: "auto_launch" passes too - this call already made the
    // signed-plan decision (prechecks evaluated, evidence journaled);
    // it re-enters through allocation claims, not through an approval.
    if (m_fc_state_known && !m_fc_armed &&
        !((approved_kind == "launch" || approved_kind == "launch_grant" ||
           approved_kind == "auto_launch") &&
          launchRoleEligible()))
    {
        if (launchRoleEligible())
        {
            if (!m_allow_auto_launch)
            {
                cmds.push_back(SvCommand::journal(
                    "activation of '" + cand_id +
                    "' refused: auto-launch disabled by site config"));
                return;
            }
            // MP-0518: the deliberate signed-plan path - the operation
            // opted in (params.allow_auto_physical) and the template's
            // own approval is 'auto'. Every precheck must evaluate true
            // (fail-closed, evidence journaled); a pass activates with
            // approved_kind "auto_launch" - beginActivation still emits
            // NAV_LAUNCH, so the upload/preflight/arm stepper and the
            // launch-envelope route check are unchanged. Anything else
            // (static mission, non-auto approval, no opt-in, a granted
            // re-entry) keeps the operator launch approval below.
            if (cand.tmpl != nullptr && approved_kind.empty() &&
                cand.tmpl->approval.is_string() &&
                cand.tmpl->approval.get<std::string>() == "auto" &&
                autoPhysicalOptIn())
            {
                if (!autoLaunchPrechecksPass(*cand.tmpl, cand_id, ctx, cmds))
                    return;             // refused - the vehicle stays disarmed
                approved_kind = "auto_launch";
            }
            else
            {
                // the launch request carries the deferred activation ctx -
                // on grant the shell re-enters through onActivationApproved
                // and the whole gate set re-runs fresh
                const SvTrigger& trig = (cand.mission != nullptr)
                                      ? cand.mission->trigger : cand.tmpl->trigger;
                const Json_de event = ctx.contains("event") ? ctx["event"]
                                                            : Json_de(nullptr);
                std::string eid;
                if (event.is_object() && event.contains("id") &&
                    event["id"].is_string())
                    eid = event["id"].get<std::string>();
                if (eid.empty()) eid = manual ? "manual" : "0";
                Json_de policy = (cand.tmpl != nullptr) ? cand.tmpl->approval
                                                      : Json_de("operator");
                // a ground launch is operator-gated only: neither "auto" nor
                // {auto_with_veto} may start a vehicle without a human yes
                policy = Json_de("operator");
                Json_de cont = {{"event", event},
                                {"manual", manual},
                                {"cause", cause}};
                if (ctx.contains("alloc")) cont["alloc"] = ctx["alloc"];
                pushApprovalReq(cmds, "launch", cand_id, policy, cont,
                                inst::svInstOnceKey(trig, cand_id, ctx),
                                "launch|" + cand_id + "|" + eid);
                cmds.push_back(SvCommand::journal("launch of " + cand_id +
                                                  " awaits approval"));
                return;
            }
        }
        else
        {
            cmds.push_back(SvCommand::journal("flight mission '" + cand_id +
                                              "' needs an armed vehicle"));
            return;
        }
    }

    // MP-0466 (D11b): while a goto result is awaited every trigger is
    // kept in a bounded FIFO queue and re-evaluated when the lane frees
    // (was: a one-slot pending buffer that superseded or dropped a
    // second trigger)
    if (m_mission_state == SvMissionState::ACTIVATING)
    {
        keepTrigger(cause, manual, ctx, cand_id, cand_on_busy,
                    "activation in progress", cmds);
        return;
    }

    if (m_mission_state == SvMissionState::NONE)
    {
        if (!manual)
        {
            // SG-05: the firing envelope's id/src rides the switch line
            const auto [ce_id, ce_src] = svCtxEventIdSrc(ctx);
            cmds.push_back(SvCommand::journal("trigger " + cause +
                                              " -> mission " + cand_id +
                                              svReleaseCauseSuffix(ce_id,
                                                                   ce_src)));
        }
        // P4B-04/X2: the activation keeps its triggering envelope
        m_active_trigger_event = ctx.contains("event") ? ctx["event"]
                                                       : Json_de(nullptr);
        if (cand.tmpl != nullptr)
        {
            // P4B-05: an allocated template bids first - the assignment
            // (not this trigger) instantiates it via onAllocActivate
            if (svTemplateIsAllocated(*cand.tmpl) && !ctx.contains("alloc"))
                beginAllocation(*cand.tmpl, ctx, 0, true, cmds,
                                approved_kind);
            else
                beginTemplateActivation(*cand.tmpl, cause, manual, ctx,
                                        now_ms, cmds, approved_kind);
        }
        else if (approved_kind == "launch_grant" && cand.mission != nullptr)
        {
            // P4F-05 hook B: a granted launch on a static mission checks
            // the package segment against the envelope BEFORE the
            // activation (a refusal raises the live approval instead)
            const SvMission& mm = *cand.mission;
            std::vector<SvFcItem> seg_items;
            if (mm.hasSegment() &&
                mm.seg_start >= 1 &&
                mm.seg_end <= (int) m_package.fc_items.size())
                seg_items.assign(m_package.fc_items.begin() + mm.seg_start - 1,
                                 m_package.fc_items.begin() + mm.seg_end);
            const SvLaunchRouteResult rc =
                launchRouteCheckFor(seg_items, ctx);
            if (!rc.ok)
            {
                launchRefuseFallback(cand_id, rc.reasons, ctx, manual,
                                     cause,
                                     inst::svInstOnceKey(mm.trigger,
                                                         cand_id, ctx),
                                     cmds);
                return;
            }
            cmds.push_back(SvCommand::journal(
                "LAUNCH_ROUTE_OK " + cand_id + " est=" +
                std::to_string((int) rc.est_s) + "s"));
            activateMissionById(cand_id, reason, now_ms, cmds,
                                approved_kind);
        }
        else
            activateMissionById(cand_id, reason, now_ms, cmds);
        return;
    }

    if (m_mission_state == SvMissionState::CONTINGENCY)
    {
        // the vehicle is on an rtl/land backstop - never take over
        cmds.push_back(SvCommand::journal("trigger " + cause + " for " + cand_id +
                                          " suppressed (mission in contingency)"));
        return;
    }

    // ACTIVE (or ENDING): preempt only on strictly higher priority
    const auto it = m_package.missions.find(m_active_mission);
    const int cur_prio = (it != m_package.missions.end()) ? it->second.priority : 0;
    // MP-0466 (D11b): a trigger that does not outrank the active (or
    // ENDING) mission is kept, not dropped - it re-evaluates when the
    // active mission ends or a higher winner frees the lane
    if (cand.priority <= cur_prio)
    {
        keepTrigger(cause, manual, ctx, cand_id, cand_on_busy,
                    "priority " + std::to_string(cand.priority) +
                    " <= active " + std::to_string(cur_prio), cmds);
        return;
    }

    // P4B-05: an allocated template bids instead of preempting - the
    // active mission keeps flying while the assignment resolves; if our
    // claim wins a sector, onAllocActivate re-enters here and the
    // preempt happens then (a not-selected bid changes nothing)
    if (cand.tmpl != nullptr && svTemplateIsAllocated(*cand.tmpl) &&
        !ctx.contains("alloc"))
    {
        beginAllocation(*cand.tmpl, ctx, cur_prio, false, cmds,
                        approved_kind);
        return;
    }

    // preempt: park the active mission with a safe resume point (D6).
    // P4B-04: the frame keeps the triggering envelope - ctx.event
    // survives the preemption (and the run file).
    SvFrame f;
    f.mission = m_active_mission;
    f.activation_no = m_activation_no;
    f.fired_rows = m_fired_rows;
    f.hold_acted = m_hold_acted;
    f.last_reached_seq = m_last_reached_seq;
    f.trigger_event = m_active_trigger_event;
    // no FC position yet (preempted before the first current report):
    // resume the mission at its own segment start
    f.resume_seq = (m_current_seq < 1 && it != m_package.missions.end())
                 ? it->second.seg_start
                 : svResumeTarget(m_package, m_current_seq);
    const SvRow* cur_row = m_package.rowBySeq(m_current_seq);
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
        // SG-05: the preemption cause is the winner's id and the firing
        // envelope ("by <mission> (<event> id=.. src=..)")
        const auto [ce_id, ce_src] = svCtxEventIdSrc(ctx);
        if (m_operation_ended)
        {
            // MP-0521: post-end there is no resume - the ended
            // operation's active mission is abandoned, not parked (a
            // parked frame would pop back mid-landing)
            cmds.push_back(SvCommand::journal("preempt " + m_active_mission +
                                              " post-end - not parked"));
        }
        else
        {
            std::vector<SvCommand> pc =
                pushFrame(f, cand_id + " (" + cause +
                             svReleaseCauseSuffix(ce_id, ce_src) + ")");
            cmds.insert(cmds.end(), pc.begin(), pc.end());
            if (m_engine == SvEngineState::FAULT) return;
        }
    }
    m_active_trigger_event = ctx.contains("event") ? ctx["event"]
                                                   : Json_de(nullptr);
    if (cand.tmpl != nullptr)
        beginTemplateActivation(*cand.tmpl, "preempt", manual, ctx, now_ms,
                                cmds, approved_kind);
    else
        activateMissionById(cand_id, "preempt", now_ms, cmds);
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
        // SG-05: the resume's cause is the mission that just completed
        // (end -> next switch); m_active_mission still names it here
        cmds.push_back(SvCommand::journal("resume " + f.mission + " at seq " +
                                          std::to_string(f.resume_seq) +
                                          " after " + m_active_mission +
                                          " ended"));
        m_active_mission = f.mission;
        m_activation_no = f.activation_no;      // saved activation continues
        m_fired_rows = f.fired_rows;            // anchored rows do not refire
        m_hold_acted = f.hold_acted;
        m_last_reached_seq = f.last_reached_seq;
        m_active_trigger_event = f.trigger_event;   // P4B-04/X2: restore ctx.event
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
        // a dynamic resume always rides upload_start (P4B-04) - paged
        // deadline even if the flag was somehow lost; MP-0492: an
        // amended mission's appended segment does too
        const auto rm = m_package.missions.find(f.mission);
        const bool resume_dynamic =
            (rm != m_package.missions.end() && rm->second.is_dynamic);
        m_activation_deadline_ms = now_ms +
            ((m_paged_uploads || resume_dynamic ||
              isAmendedMission(f.mission)) ? pagedActivationTimeoutMs()
                                           : SV_ACTIVATION_TIMEOUT_MS);
        cmds.push_back(go);
        cmds.push_back(SvCommand::status());
        return;
    }

    // stack empty (or only unresumable frames) - the run goes idle.
    // MP-0466 review fix: free the lane and drain kept triggers BEFORE
    // the end_state block. A kept winner activates on its own envelope;
    // an end_state NavMode sent first would ride the same batch as the
    // activation goto, expectModes would end on {"auto"}, and the FC's
    // report of the commanded hold mode would read as unexpected and
    // pause the run.
    const std::string ended_mission = m_active_mission;
    m_active_mission.clear();
    m_mission_state = SvMissionState::NONE;
    m_current_step.clear();
    drainKeptTriggers(now_ms, cmds);

    // P2-10: apply the completed mission's end_state only while the
    // lane stays free - a kept trigger that activated owns the vehicle
    // now. "hold" commands the adapter's hold mode (NavMode "loiter") -
    // a rover's compiled end.hold item only delays in AUTO, so without
    // it the HOLD report comes late; the FC's own end_backstop still
    // runs after its timeout. "rtl"/"land" are explicit NavMode
    // commands too; the engine stays RUNNING (triggers still work)
    // until disarm completes the run (P2-05).
    if (m_mission_state == SvMissionState::NONE)
    {
        const auto it = m_package.missions.find(ended_mission);
        if (it != m_package.missions.end())
        {
            const std::string& end_state = it->second.end_state;
            if (end_state == "rtl" || end_state == "land")
            {
                SvCommand c;
                c.kind = SvCmdKind::NAV_MODE;
                c.nav_id = nextNavId();
                c.name = end_state;
                cmds.push_back(c);
                m_mode_nav_id = c.nav_id;
                expectModes({end_state}, now_ms);
                cmds.push_back(SvCommand::journal("mission " + ended_mission +
                                                  " end_state " + end_state +
                                                  " -> NavMode"));
            }
            else if (end_state == "hold")
            {
                // "hold" leaves the vehicle in its hold mode - NavMode
                // "loiter" is the adapter's hold mode (copter GUIDED, plane
                // LOITER, rover HOLD->BRAKE, same as pause hold). On a rover
                // the compiled end.hold item only delays in AUTO, so without
                // the command the mode report arrives late and the "brake"
                // reads as a failsafe. Expect the hold-mode reports (same
                // set as the on_end hold path, plus "hold" itself).
                SvCommand c;
                c.kind = SvCmdKind::NAV_MODE;
                c.nav_id = nextNavId();
                c.name = "loiter";
                cmds.push_back(c);
                m_mode_nav_id = c.nav_id;
                expectModes({"guided", "loiter", "brake", "hold"}, now_ms);
                cmds.push_back(SvCommand::journal("mission " + ended_mission +
                                                  " end_state hold -> NavMode loiter"));
            }
        }
    }
    cmds.push_back(SvCommand::status());
}


void CSupervisorCore::clearStackForContingency (const std::string& what,
                                                std::vector<SvCommand>& cmds)
{
    if (m_preemption_stack.empty()) return;
    cmds.push_back(SvCommand::journal("preemption stack cleared (" + what +
                                      " contingency) - " +
                                      std::to_string(m_preemption_stack.size()) +
                                      " preempted mission(s) not resumed"));
    m_preemption_stack.clear();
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
        d.kind = SvHoldDecision::Kind::RELEASE_HOLD;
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
    // gen.* = P4B-04 dynamic rows - same semantics as nav.* for
    // resume/re-anchoring; every generated item is a positioned item
    return kind.rfind("nav.", 0) == 0 ||
           kind.rfind("gen.", 0) == 0 ||
           kind == "gate.approach" || kind == "branch.approach";
}


// ------------------------------------------------------------------ P2-10

// andruav unit modes (mirror of de_mavlink defines.hpp ANDRUAV_UNIT_MODE -
// de_comm never sees that header, so the numbers are repeated here)
std::string de::mission_supervisor::svModeName (const int andruav_mode)
{
    switch (andruav_mode)
    {
        case 2:    return "rtl";          // VEHICLE_MODE_RTL
        case 3:    return "follow_me";
        case 5:    return "auto";
        case 6:    return "stabilize";
        case 7:    return "alt_hold";
        case 8:    return "manual";
        case 9:                          // VEHICLE_MODE_GUIDED
        case 1000: return "guided";      // VEHICLE_MODE_GUIDED_NO_GPS
        case 10:   return "loiter";
        case 11:   return "poshold";
        case 12:   return "land";
        case 13:   return "circle";
        case 14:   return "fbwa";
        case 15:   return "cruise";
        case 16:   return "fbwb";
        case 17:   return "brake";       // rover/boat HOLD reports as this
        case 21:   return "smart_rtl";
        case 22:   return "takeoff";
        case 23:   return "qhover";
        case 24:   return "qloiter";
        case 25:   return "qstabilize";
        case 26:   return "qland";
        case 27:   return "qrtl";
        case 28:   return "acro";
        default:   return "mode_" + std::to_string(andruav_mode);
    }
}

bool de::mission_supervisor::svModeIsFailsafe (const std::string& name)
{
    return name == "rtl" || name == "land" || name == "smart_rtl" ||
           name == "brake" || name == "qrtl" || name == "qland";
}

std::string de::mission_supervisor::svHandlerPolicy (const SvPackage& pkg,
                                                     const std::string& name)
{
    if (!pkg.handlers.is_object() || !pkg.handlers.contains(name) ||
        !pkg.handlers[name].is_string())
        return "continue";
    const std::string p = pkg.handlers[name].get<std::string>();
    return (p == "rtl" || p == "land") ? p : "continue";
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
    // P4B-04: a dynamic segment's identity is its instantiation hash -
    // the tracking row carries it so a resume/resync can prove the FC
    // still runs this exact instance
    seg.dynamic      = mission.is_dynamic;
    seg.instance_key = mission.dynamic_instance_key;
    seg.hash         = mission.dynamic_hash;
    return seg;
}


const SvMission* de::mission_supervisor::svPagedStartMission (const SvPackage& pkg)
{
    const SvMission* first = nullptr;
    for (const auto& kv : pkg.missions)
    {
        const SvMission& m = kv.second;
        if (!m.hasSegment()) continue;
        if (m.is_dynamic) continue;   // P4B-04: never the initial segment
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


// P4B-04: same plan for a dynamic mission - the segment is never part of
// the on-FC layout, so it always rides upload_start UNLESS that exact
// instance (same hash) is already loaded. FC seq = segment-relative seq.
SvNavPlan de::mission_supervisor::svNavPlanForSeqDynamic (const SvMission& mission,
                                                         const SvLoadedSegment& loaded,
                                                         const int pkg_seq)
{
    SvNavPlan plan;
    plan.fc_seq = pkg_seq - (mission.seg_start - 1);
    if (plan.fc_seq < 1) { plan.fc_seq = -1; return plan; }
    if (loaded.valid && loaded.dynamic &&
        loaded.mission == mission.id &&
        loaded.hash == mission.dynamic_hash &&
        pkg_seq >= loaded.start && pkg_seq <= loaded.end)
    {
        return plan;    // in-segment: plain goto
    }
    plan.upload  = true;
    plan.mission = &mission;
    return plan;
}


// MP-0492: same plan for an amended mission - its segment was appended
// by a live amend and is never part of the on-FC layout, so it always
// rides upload_start UNLESS that exact segment is already loaded (the
// run is paged by then). FC seq = segment-relative seq.
SvNavPlan de::mission_supervisor::svNavPlanForSeqAmended (
        const SvMission& mission, const SvLoadedSegment& loaded,
        const int pkg_seq)
{
    SvNavPlan plan;
    plan.fc_seq = pkg_seq - (mission.seg_start - 1);
    if (plan.fc_seq < 1) { plan.fc_seq = -1; return plan; }
    if (loaded.valid && !loaded.dynamic &&
        loaded.mission == mission.id &&
        pkg_seq >= loaded.start && pkg_seq <= loaded.end)
    {
        return plan;    // in-segment: plain goto
    }
    plan.upload  = true;
    plan.mission = &mission;
    return plan;
}


// P2-09: see sv_core.hpp - the on_end policy for a guided behaviour
Json_de de::mission_supervisor::svGuidedOnEnd (const SvPackage& pkg,
                                               const bool paged,
                                               const SvLoadedSegment& loaded,
                                               const int resume_pkg_seq,
                                               std::string& note,
                                               const std::set<std::string>* amended)
{
    if (resume_pkg_seq < 1)
    {
        note = "no resume point (preempted row was ending) - on_end rtl";
        return Json_de("rtl");
    }
    const SvMission* rm = pkg.missionOfSeq(resume_pkg_seq);
    const SvNavPlan plan =
        (rm != nullptr && rm->is_dynamic)
      ? svNavPlanForSeqDynamic(*rm, loaded, resume_pkg_seq)
      : (rm != nullptr && amended != nullptr &&
         amended->count(rm->id) != 0)
      ? svNavPlanForSeqAmended(*rm, loaded, resume_pkg_seq)
      : svNavPlanForSeq(pkg, paged, loaded, resume_pkg_seq);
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
    // P4A-11: the operation ended - gates are no longer released by the
    // Supervisor (the current segment's backstop owns the hold now)
    if (m_operation_ended) return;

    const SvRow* row = m_package.rowBySeq(m_current_seq);
    if (row == nullptr || !svIsHoldKind(row->kind)) return;
    if (row->mission != m_active_mission) return;
    if (m_hold_acted.find(row->seq) != m_hold_acted.end()) return;

    bool released = false;
    std::string released_by;
    // SG-05: the releasing fact's envelope identity - "" for a
    // cond/time_at/arrive_at release (the token is the whole cause)
    std::string released_id;
    std::string released_src;

    // P4A-10: a gate.hold carrying "cond" evaluates the condition
    // object (event barriers, per-role counts, time gates); every other
    // row keeps the Phase-2 event latch byte-identically.
    const bool has_cond = (row->kind == "gate.hold") &&
                          row->hasExtra("cond") &&
                          row->extra["cond"].is_object() &&
                          !row->extra["cond"].empty();
    if (has_cond)
    {
        const SvCondResult r = svEvalCond(row->extra["cond"],
                                          condCtx(now_ms),
                                          row->extraNumber("leg_m", -1.0),
                                          row->extraNumber("leg_speed", -1.0));
        m_hold_release_mono_ms = r.release_mono_ms;
        if (r.unarmed && !m_time_unarmed_logged)
        {
            // CLOCK.md T5: an at_ms gate never releases while tq == 0;
            // it arms later, mid-hold, once the fleet clock syncs
            m_time_unarmed_logged = true;
            cmds.push_back(SvCommand::journal("TIME_GATE_UNARMED " +
                                              row->step + " (tq=0)"));
        }
        if (r.arrive_fallback && !m_arrive_fallback_logged)
        {
            // no leg_speed and no vehicle speed: release at T - accel_s
            m_arrive_fallback_logged = true;
            cmds.push_back(SvCommand::journal(
                "gate " + row->step + " arrive_at: no nav speed - " +
                "time_at semantics"));
        }
        released = r.released;
        released_by = r.arrive ? "arrive_at"
                    : (r.time_gate ? "time_at" : "cond");
        if (released && r.arrive)
        {
            // LATE: the release was already due when the vehicle
            // arrived at the hold (the first eval of this episode)
            if (r.late_ms > 0 && m_hold_since_ms == now_ms)
                cmds.push_back(SvCommand::journal(
                    "LATE " + row->step + " by " +
                    std::to_string(r.late_ms / 1000) + " s"));
            // the actual arrival error journals on the release
            // target's MISSION_ITEM_REACHED (onFcReached)
            m_arrive_pending   = true;
            m_arrive_step      = row->step;
            m_arrive_seq       = (int) row->extraInt("release", -1);
            m_arrive_target_ms = r.arrive_target_ms;
            m_arrive_fleet     = r.arrive_fleet;
        }
    }
    else
    {
        m_hold_release_mono_ms = -1;
        const std::string ev = (row->kind == "gate.hold")
                             ? row->extraString("event")
                             : row->extraString("if_event");
        // P4F-01/02: max_age_s bounds how old the fact may be; absent (-1)
        // keeps the Phase-2 latch. The compiler emits it for sticky events
        // only - a hand-edited package degrades to the plain latch.
        const int64_t max_age_s = row->extraInt("max_age_s", -1);
        released = (max_age_s > 0)
                 ? m_evidence.isLatched(ev, max_age_s, now_ms)
                 : isLatched(ev);
        released_by = ev;
        if (released)
        {
            // SG-05: the newest stored occurrence's envelope id/src is
            // the exact cause - the firing that latched this gate
            const SvFact* rf = m_evidence.fact(ev);
            if (rf != nullptr)
            {
                released_id  = rf->id;
                released_src = rf->source_party;
            }
        }
        if (!released && max_age_s > 0 && m_evidence.hasFact(ev))
        {
            // a fact exists but is too old - the gate stays blocked and the
            // journal records the freshness that failed
            const int64_t age_ms = m_evidence.freshestAgeMs(ev, now_ms);
            cmds.push_back(SvCommand::journal("FACT_STALE " + row->step + " " +
                ev + " age=" + std::to_string(age_ms >= 0 ? age_ms / 1000 : -1)));
        }
    }
    const SvHoldDecision d = svDecideHold(*row, m_current_seq, released);
    if (d.kind == SvHoldDecision::Kind::NONE) return;

    m_hold_acted.insert(row->seq);
    m_hold_since_ms = -1;            // no longer "waiting" for the event
    m_hold_release_mono_ms = -1;

    if (d.kind == SvHoldDecision::Kind::RELEASE_HOLD)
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
                                          " released by " + released_by +
                                          svReleaseCauseSuffix(released_id,
                                                               released_src)));
        // SG-05: the 1087 "rel" block carries the exact cause
        m_last_release = { row->step, released_by, released_id, released_src,
                           now_ms + m_fleet_offset_ms, now_ms, true };
        cmds.push_back(SvCommand::status());
        return;
    }

    // BRANCH: replaces the active mission (no preemption stack push)
    cmds.push_back(SvCommand::journal("branch " + row->step + " -> mission " +
                                      d.mission + " (" + released_by + ")" +
                                      svReleaseCauseSuffix(released_id,
                                                           released_src)));
    m_last_release = { row->step, released_by, released_id, released_src,
                       now_ms + m_fleet_offset_ms, now_ms, true };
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
    m_hold_release_mono_ms = -1;    // P4A-10
    const std::string on_timeout = row.extraString("on_timeout");
    const SvRow* arrived = m_package.rowBySeq(new_seq);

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
        // P4A-11: after OP_END no new activations - the else target is
        // journaled but never activated
        if (!m_operation_ended)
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
                                           std::vector<SvCommand>& cmds,
                                           const std::string& approved_kind)
{
    // P4B-04: a named template instantiates a fresh dynamic segment -
    // the id resolves against templates before missions so a branch or
    // manual activation gets the same path a trigger takes
    const auto tit = m_package.templates.find(mission_id);
    if (tit != m_package.templates.end())
    {
        const Json_de ctx = instCtx(nullptr);   // no triggering envelope
        // P4B-05: an allocated branch/manual target still goes through
        // the bid/assign/claim round (eid "0" - every vehicle that sees
        // the same branch derives the same aid)
        if (svTemplateIsAllocated(tit->second))
        {
            const auto am = m_package.missions.find(m_active_mission);
            const int cp = (am != m_package.missions.end())
                         ? am->second.priority : 0;
            beginAllocation(tit->second, ctx, cp,
                            m_mission_state == SvMissionState::NONE, cmds);
        }
        else
            beginTemplateActivation(tit->second, mission_id, true, ctx,
                                    now_ms, cmds, approved_kind);
        return;
    }
    const auto it = m_package.missions.find(mission_id);
    if (it == m_package.missions.end())
    {
        cmds.push_back(SvCommand::journal("branch target mission '" +
                                          mission_id + "' not in package"));
        return;
    }
    // SU-02: a branch into a sensor mission goes to the sensor lane
    if (it->second.is_sensor)
    {
        cmds.push_back(SvCommand::journal("branch target " + mission_id +
                                          " is a sensor mission - sensor lane"));
        SvCommand sa;
        sa.kind = SvCmdKind::SENSOR_ACTIVATE;
        sa.name = mission_id;
        sa.text = (reason != nullptr) ? reason : "";
        cmds.push_back(sa);
        return;
    }
    beginActivation(it->second, now_ms, cmds, reason, approved_kind);
}


int64_t CSupervisorCore::pagedActivationTimeoutMs () const
{
    const auto it = m_package.missions.find(m_active_mission);
    const int items = (it != m_package.missions.end() && it->second.hasSegment())
                    ? it->second.seg_end - it->second.seg_start + 1 : 0;
    return svPagedActivationTimeoutMs(items);
}


void CSupervisorCore::beginActivation (const SvMission& mission, const int64_t now_ms,
                                       std::vector<SvCommand>& cmds,
                                       const char* reason,
                                       const std::string& approved_kind)
{
    if (!mission.hasSegment())
    {
        // D9: a nav mission with no FC segment cannot activate -
        // upload-on-activate (P2-08) is not implemented. Report the
        // fault and leave the lane free; the old flow parked the run
        // in ACTIVATING with no command and no deadline.
        cmds.push_back(SvCommand::journal("mission " + mission.id +
                                          " has no FC segment - activation "
                                          "refused (upload-on-activate "
                                          "not implemented, P2-08)"));
        cmds.push_back(SvCommand::error("mission " + mission.id +
                                        " has no FC segment - "
                                        "activation refused"));
        cmds.push_back(SvCommand::status());
        // DE-0184: a refused activation never ran - the triggering
        // envelope must not stay latched and leak into the next
        // preemption frame's trigger_event
        m_active_trigger_event = Json_de(nullptr);
        return;
    }

    m_active_mission = mission.id;
    m_mission_state = SvMissionState::ACTIVATING;
    m_activation_no = ++m_activation_serial;

    // a fresh activation re-arms the anchored rows and hold rows (exactly
    // once per activation, not once per run)
    m_fired_rows.clear();
    m_hold_acted.clear();
    m_hold_since_ms = -1;
    m_hold_release_mono_ms = -1;    // P4A-10
    m_arrive_pending = false;       // P4A-10
    m_last_reached_seq = -1;
    m_release_nav_id = -1;
    m_release_retry_at_ms = -1;
    // MP-0466: the kept trigger queue survives the new activation - the
    // entries wait for the next free lane (the old one-slot pending
    // buffer was dropped here)
    m_paused_events.clear();

    cmds.push_back(SvCommand::journal("activating mission " + mission.id +
                                      " (activation " + std::to_string(m_activation_no) +
                                      (reason != nullptr ? std::string(", ") + reason : "") +
                                      ")"));

    // in-layout activation: jump to the segment start (never a *.hold -
    // the compiler guarantees segment.start is a NAV item). The FC must
    // report current == seg_start within the activation deadline. In paged
    // mode the IO layer turns this into an upload_start when the segment
    // is not loaded, so the deadline covers the adapter's 20 s budget.
    // A dynamic segment ALWAYS rides upload_start (it is never part of
    // the on-FC layout) - its deadline is the paged one even before the
    // IO layer flips m_paged_uploads for the first dynamic segment.
    // MP-0492: an amended mission's appended segment is off the FC
    // layout the same way.
    const bool will_upload = m_paged_uploads || mission.is_dynamic ||
                             isAmendedMission(mission.id);

    // P4B-09: the granted controlled launch - only reachable through a
    // granted "launch" approval (approved_kind) on a start:ground+
    // auto_launch role with sv_allow_auto_launch on, and only while the
    // vehicle is still disarmed. The IO layer steps it:
    // upload(load-only) -> preflight -> non-forced arm -> goto start.
    // The deadline covers the whole chain; any nav failure lands in the
    // normal activation-timeout/NAV_ERR path.
    const bool launch = m_fc_state_known && !m_fc_armed &&
                        launchRoleEligible();
    SvCommand go;
    go.kind = launch ? SvCmdKind::NAV_LAUNCH : SvCmdKind::NAV_GOTO;
    go.nav_id = nextNavId();
    go.seq = mission.seg_start;
    go.auto_mode = true;
    // P4F-05: a grant launch marks the stepper command - the shell's
    // launchStart picks the grant min_bat / use / unattended window up.
    // MP-0518: an auto launch inside a declared envelope marks it too -
    // the stepper merges the envelope's min_bat (never a grant use)
    if (launch && approved_kind == "launch_grant")
        go.payload = {{"grant", true}};
    else if (launch && approved_kind == "auto_launch" && hasLaunchEnvelope())
        go.payload = {{"envelope", true}};
    m_pending_nav_id = go.nav_id;
    m_awaiting_start_seq = mission.seg_start;
    m_activation_deadline_ms = now_ms +
        (launch ? SV_LAUNCH_ACTIVATION_TIMEOUT_MS
        : will_upload ? pagedActivationTimeoutMs()
                      : SV_ACTIVATION_TIMEOUT_MS);
    expectModes({"auto"}, now_ms);      // P2-10
    cmds.push_back(go);
    cmds.push_back(SvCommand::status());
}


void CSupervisorCore::beginTemplateActivation (const SvTemplate& tmpl,
                                               const std::string& cause,
                                               const bool manual, const Json_de& ctx,
                                               const int64_t now_ms,
                                               std::vector<SvCommand>& cmds,
                                               const std::string& approved_kind)
{
    // P4B-04: a dynamic activation while DE-Pilot owns the vehicle is
    // refused cleanly - the trigger stays consumable for a later event
    if (m_depilot_active)
    {
        cmds.push_back(SvCommand::journal("GEN_BLOCKED depilot"));
        return;
    }

    // P4B-09: an approved re-entry skips the approval field - run the
    // instantiation against a copy whose field is "auto" so every other
    // step (precheck/when/once/generation) re-evaluates fresh
    SvTemplate tmpl_eff = tmpl;
    if (!approved_kind.empty()) tmpl_eff.approval = Json_de("auto");
    const inst::SvInstResult res =
        inst::svInstantiate(tmpl.id, tmpl_eff, ctx, m_once_keys);

    if (!res.ok)
    {
        if (!res.skip.empty())
        {
            // when/once skips were already journaled by the gate; the
            // rest journal their own code (spec §Instantiation)
            if (res.skip == "precheck")
            {
                cmds.push_back(SvCommand::journal("SKIP precheck " +
                                                  std::to_string(res.index)));
                if (!res.error.empty())
                    cmds.push_back(SvCommand::journal(res.error));
            }
            else if (res.skip == "approval")
            {
                // P4B-09: raise an approval request instead of the bare
                // journal - the deferred ctx re-enters through
                // onActivationApproved on a grant; a deny/timeout
                // consumes the once key there (carried in the payload)
                const Json_de event = ctx.contains("event") ? ctx["event"]
                                                            : Json_de(nullptr);
                std::string eid;
                if (event.is_object() && event.contains("id") &&
                    event["id"].is_string())
                    eid = event["id"].get<std::string>();
                if (eid.empty()) eid = manual ? "manual" : "0";
                Json_de cont = {{"event", event},
                                {"manual", manual},
                                {"cause", cause}};
                if (ctx.contains("alloc")) cont["alloc"] = ctx["alloc"];
                pushApprovalReq(cmds, "activate", tmpl.id, tmpl.approval,
                                cont, res.once_key,
                                "activate|" + tmpl.id + "|" + eid);
                cmds.push_back(SvCommand::journal("APPROVAL_REQUIRED " + tmpl.id));
            }
            else if (res.skip == "once")
            {
                cmds.push_back(SvCommand::journal("ONCE_SKIP " + tmpl.id +
                                                  " key=" + res.once_key));
            }
            else if (res.skip == "when" && ctx.contains("alloc"))
            {
                // an allocation re-entry has no trigger-gate journal of
                // its own - never drop a claimed sector silently
                cmds.push_back(SvCommand::journal("WHEN_SKIP " + tmpl.id +
                                                  " (allocated activation)"));
            }
            else if (!res.error.empty())
            {
                cmds.push_back(SvCommand::journal(res.error));
            }
        }
        else if (!res.error.empty())
        {
            cmds.push_back(SvCommand::journal(res.error));   // GEN_ERR/EXPR_ERR
        }
        return;
    }

    // P4F-05 hook A: a grant launch checks the generated segment against
    // the launch envelope BEFORE the once key is consumed and the
    // segment injected - a refusal falls back to the live approval.
    // MP-0518: the signed-plan auto launch keeps the same envelope
    // check when the role declares one (a package without a launch
    // block has nothing to check against)
    if (approved_kind == "launch_grant" ||
        (approved_kind == "auto_launch" && hasLaunchEnvelope()))
    {
        const SvLaunchRouteResult rc =
            launchRouteCheckFor(res.segment.items, ctx);
        if (!rc.ok)
        {
            launchRefuseFallback(tmpl.id, rc.reasons, ctx, manual,
                                 cause, res.once_key, cmds);
            return;
        }
        cmds.push_back(SvCommand::journal(
            "LAUNCH_ROUTE_OK " + tmpl.id + " est=" +
            std::to_string((int) rc.est_s) + "s"));
    }

    // a successful instantiation consumes the once_per key
    consumeOnceKey(res.once_key);
    for (const std::string& w : res.warnings)
        cmds.push_back(SvCommand::journal("GEN_WARN " + w));
    // P4B-07: a fresh peer inside min_hsep at climb time is a journal
    // fact only - the climb still runs, the layers differ
    for (const std::string& p : res.near_at_climb)
        cmds.push_back(SvCommand::journal("SEP_NEAR_AT_CLIMB " + p));

    // register the segment in the package: items + rebased rows + the
    // synthetic mission (keyed by instance key), then activate it like
    // any other segment
    SvDynamicSegment seg = res.segment;
    seg.trigger_event = ctx.contains("event") ? ctx["event"] : Json_de(nullptr);
    const std::string hash8 = (seg.hash.size() > 15) ? seg.hash.substr(7, 8)
                                                   : seg.hash;
    injectSegment(seg);
    m_dyn_segments.push_back(seg);
    // SG-05: the instance key maps every gen:* row back to the static
    // template (the generator node); the allocation's aid rides along
    // when the instantiation came through an alloc round
    std::string gen_line = "GEN " + tmpl.id + " " +
                           std::to_string(seg.items.size()) + " items " + hash8;
    if (ctx.contains("alloc") && ctx["alloc"].is_object() &&
        ctx["alloc"].contains("aid") && ctx["alloc"]["aid"].is_string())
        gen_line += " aid=" + ctx["alloc"]["aid"].get<std::string>();
    gen_line += " inst=" + seg.instance_key;
    cmds.push_back(SvCommand::journal(gen_line));

    m_active_trigger_event = seg.trigger_event;
    beginActivation(m_package.missions[seg.instance_key], now_ms, cmds, "gen",
                    approved_kind);
}


// ---------------------------------------------------------------- P4B-05

void CSupervisorCore::beginAllocation (const SvTemplate& tmpl,
                                       const Json_de& ctx,
                                       const int cur_prio, const bool idle,
                                       std::vector<SvCommand>& cmds,
                                       const std::string& approved_kind)
{
    // same refusal as instantiation - DE-Pilot owns the vehicle
    if (m_depilot_active)
    {
        cmds.push_back(SvCommand::journal("GEN_BLOCKED depilot"));
        return;
    }
    // S15: a role without flight missions (incl. static units) never
    // bids for geometry - eligibility is a role property
    if (!m_package.hasFlightMissions())
    {
        cmds.push_back(SvCommand::journal("ALLOC_BID skipped " + tmpl.id +
                                          " (no flight missions)"));
        return;
    }
    // the bid gate mirrors svInstantiate's precheck step - a vehicle
    // whose prechecks fail never bids
    for (int i = 0; i < (int) tmpl.precheck.size(); ++i)
    {
        const de::expr::ExprResult pr =
            inst::svInstEvalTemplateExpr(tmpl.precheck[i], ctx);
        if (!pr.ok)
        {
            cmds.push_back(SvCommand::journal("SKIP precheck " +
                                              std::to_string(i)));
            cmds.push_back(SvCommand::journal(inst::svInstExprErr(pr)));
            return;
        }
        if (!(pr.value.is_boolean() && pr.value.get<bool>()))
        {
            cmds.push_back(SvCommand::journal("SKIP precheck " +
                                              std::to_string(i)));
            return;
        }
    }

    // instance_key/aid - byte-identical derivation on every participant:
    //   aid = sha256-16("<run id>|<mission>|<mission>|<eid|0>")
    // the run id scopes the aid (D8): a second run of the same package
    // must not find a previous run's state and skip the bid
    std::string eid = "0";
    if (ctx.contains("event") && ctx["event"].is_object() &&
        ctx["event"].contains("id") && ctx["event"]["id"].is_string())
        eid = ctx["event"]["id"].get<std::string>();
    const std::string instance_key = tmpl.id + "|" + eid;
    const std::string aid =
        svSha256Hex(m_run_id + "|" + tmpl.id + "|" + instance_key)
            .substr(7, 16);

    SvCommand c;
    c.kind = SvCmdKind::ALLOC_BEGIN;
    c.name = tmpl.id;
    c.payload = {
        {"aid",      aid},
        {"event",    ctx.contains("event") ? ctx["event"] : Json_de(nullptr)},
        {"alloc",    tmpl.allocate},
        {"cur_prio", cur_prio},
        {"idle",     idle},
    };
    // P4F-05 (D7): a granted approval kind survives the bid round - the
    // claim's re-entry must not raise the same approval twice
    if (!approved_kind.empty()) c.payload["ak"] = approved_kind;
    cmds.push_back(c);
}


std::vector<SvCommand> CSupervisorCore::onAllocActivate (
        const std::string& mission_id, const Json_de& event,
        const Json_de& alloc, const int64_t now_ms,
        const std::string& approved_kind)
{
    std::vector<SvCommand> cmds;
    const auto it = m_package.templates.find(mission_id);
    if (it == m_package.templates.end())
    {
        cmds.push_back(SvCommand::journal("ALLOC_ERR unknown template " +
                                          mission_id));
        return finish(std::move(cmds));
    }
    // P4A-11: after OP_END no mission activates - an allocation or a
    // takeover that resolves late must not override the op-end policy
    if (m_operation_ended)
    {
        cmds.push_back(SvCommand::journal("alloc activation of " + mission_id +
                                          " suppressed (op ended)"));
        return finish(std::move(cmds));
    }
    Json_de ctx = buildInstCtx(event);
    ctx["alloc"] = alloc;
    // cause = the trigger event name when the claim came from one - the
    // pending replay after an ACTIVATING predecessor re-runs its gates
    std::string cause = mission_id;
    if (event.is_object() && event.contains("n") && event["n"].is_string())
        cause = event["n"].get<std::string>();
    maybeActivate({nullptr, &it->second, it->second.priority, 0},
                  cause, false, ctx, now_ms, cmds, approved_kind);
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onMissionWithdrawn (
        const std::string& mission_id, const int64_t now_ms,
        const std::string& reason)
{
    std::vector<SvCommand> cmds;
    if (m_active_mission != mission_id ||
        (m_mission_state != SvMissionState::ACTIVE &&
         m_mission_state != SvMissionState::ACTIVATING))
        return finish(std::move(cmds));
    // P4B-12: the takeover layer names the cause (e.g. "takeover moot")
    const std::string r = reason.empty() ? "claim lost" : reason;
    cmds.push_back(SvCommand::journal("mission " + mission_id +
                                      " withdrawn (" + r + ")"));
    // ends cleanly through its end_state and pops the preempted mission
    // back up - the same path a natural completion takes
    completeActiveMission(now_ms, cmds);
    return finish(std::move(cmds));
}


std::vector<SvCommand> CSupervisorCore::onMissionEndedByOperator (
        const int64_t now_ms)
{
    std::vector<SvCommand> cmds;
    // P6-07: {a:"end_mission"} - refused while no mission is flying;
    // the same ACTIVE/ACTIVATING gate onMissionWithdrawn applies
    if (m_active_mission.empty() ||
        (m_mission_state != SvMissionState::ACTIVE &&
         m_mission_state != SvMissionState::ACTIVATING))
    {
        cmds.push_back(SvCommand::error("end_mission rejected: "
                                        "no active mission"));
        return finish(std::move(cmds));
    }
    cmds.push_back(SvCommand::journal("mission " + m_active_mission +
                                      " ended by operator"));
    // the same path a natural completion takes: end_state applies and
    // the preemption stack resumes
    completeActiveMission(now_ms, cmds);
    return finish(std::move(cmds));
}


// ---------------------------------------------------------------- stack / ids

std::vector<SvCommand> CSupervisorCore::pushFrame (const SvFrame& frame,
                                                   const std::string& cause)
{
    std::vector<SvCommand> cmds;
    m_preemption_stack.push_back(frame);
    if ((int) m_preemption_stack.size() > SV_STACK_MAX)
    {
        fault("preemption stack overflow (> " + std::to_string(SV_STACK_MAX) +
              " frames)", cmds);
        return finish(std::move(cmds));
    }
    cmds.push_back(SvCommand::journal("preempted " + frame.mission +
                                      " resume_seq=" + std::to_string(frame.resume_seq) +
                                      (cause.empty() ? "" : " by " + cause)));
    return finish(std::move(cmds));
}

bool CSupervisorCore::popFrame (SvFrame& out)
{
    if (m_preemption_stack.empty()) return false;
    out = m_preemption_stack.back();
    m_preemption_stack.pop_back();
    return true;
}

std::string CSupervisorCore::makeActionId (const int row_index) const
{
    return m_run_id + ":" + std::to_string(m_activation_no) + ":" +
           std::to_string(row_index);
}

bool CSupervisorCore::isLatched (const std::string& name) const
{
    return m_evidence.isLatched(name);
}


SvCondCtx CSupervisorCore::condCtx (const int64_t now_ms) const
{
    SvCondCtx ctx;
    ctx.evidence = &m_evidence;
    ctx.peers = m_gate_peers;
    ctx.clock_quality = m_fleet_time_quality;
    ctx.now_mono_ms = now_ms;
    ctx.now_fleet_ms = now_ms + m_fleet_offset_ms;
    ctx.run_start_mono_ms = m_run_start_ms;
    // handlers.peer_lost: "hold_gates" keeps LOST peers required at
    // n:"all" barriers; anything else drops them (P4A-10 table)
    ctx.peer_lost_policy = (m_package.handlers.is_object() &&
                     m_package.handlers.contains("peer_lost") &&
                     m_package.handlers["peer_lost"].is_string())
                  ? m_package.handlers["peer_lost"].get<std::string>()
                  : "continue";
    ctx.default_speed_mps = m_default_speed_mps;
    ctx.accel_s = m_accel_s;
    ctx.self_party_id = (m_gate_peers != nullptr) ? m_gate_peers->selfParty()
                                             : "";
    return ctx;
}


bool CSupervisorCore::isLatched (const std::string& name,
                                 const int64_t max_age_s,
                                 const int64_t now_ms) const
{
    return m_evidence.isLatched(name, max_age_s, now_ms);
}


Json_de CSupervisorCore::waitStatus (const int64_t now_ms) const
{
    if (m_hold_since_ms < 0) return Json_de();
    const SvRow* row = m_package.rowBySeq(m_current_seq);
    if (row == nullptr || !svIsHoldKind(row->kind)) return Json_de();
    if (m_hold_acted.find(row->seq) != m_hold_acted.end()) return Json_de();

    Json_de j;
    j["step"] = row->step;
    j["event"] = (row->kind == "gate.hold") ? row->extraString("event")
                                          : row->extraString("if_event");
    // P4A-10: a cond gate shows the missing part instead of the event
    // name (e.g. "staging.ready from searcher: 2/3 (missing fleet3)")
    if (row->kind == "gate.hold" && row->hasExtra("cond") &&
        row->extra["cond"].is_object() && !row->extra["cond"].empty())
    {
        const SvCondResult r = svEvalCond(row->extra["cond"],
                                          condCtx(now_ms),
                                          row->extraNumber("leg_m", -1.0),
                                          row->extraNumber("leg_speed", -1.0));
        j["wait"] = r.wait;
    }
    j["since"] = (now_ms - m_hold_since_ms) / 1000;
    return j;
}


Json_de CSupervisorCore::missionNavProgress () const
{
    // MP-0266: [current,count] of the active mission's nav rows - null
    // without a package/active mission, while a "guided:" behaviour owns
    // the FC, or for a segment-less mission (nothing to count)
    if (!m_package_loaded || m_active_mission.empty() ||
        m_active_mission.rfind("guided:", 0) == 0)
        return Json_de(nullptr);
    const auto it = m_package.missions.find(m_active_mission);
    if (it == m_package.missions.end() || !it->second.hasSegment())
        return Json_de(nullptr);
    const SvMission& m = it->second;
    int count = 0, current = 0;
    for (const SvRow& row : m_package.rows)
    {
        if (row.seq < m.seg_start || row.seq > m.seg_end) continue;
        if (!svIsNavKind(row.kind)) continue;
        ++count;
        if (row.seq <= m_current_seq) current = count;
    }
    return Json_de::array({current, count});
}


// ------------------------------------------------------------- P2-11
// run persistence + boot re-sync

static std::set<std::string> svJsonStrSet (const Json_de& j, const char* key)
{
    std::set<std::string> out;
    if (j.contains(key) && j[key].is_array())
        for (const auto& e : j[key])
            if (e.is_string()) out.insert(e.get<std::string>());
    return out;
}

static std::set<int> svJsonIntSet (const Json_de& j, const char* key)
{
    std::set<int> out;
    if (j.contains(key) && j[key].is_array())
        for (const auto& e : j[key])
            if (e.is_number()) out.insert(e.get<int>());
    return out;
}

// scalar int with a default - a corrupt run file must never throw
static int svJsonInt (const Json_de& j, const char* key, const int def)
{
    return j.contains(key) && j[key].is_number() ? j[key].get<int>() : def;
}

// same for 64-bit fields (mono + fleet stamps cross 2^31 on long ops)
static int64_t svJsonInt64 (const Json_de& j, const char* key, const int64_t def)
{
    return j.contains(key) && j[key].is_number() ? j[key].get<int64_t>() : def;
}


SvResyncDecision de::mission_supervisor::svDecideResync (
        const SvPackage& pkg, const Json_de& saved,
        const std::string& fc_mode, const bool armed,
        const bool flying, const int cur_seq)
{
    SvResyncDecision d;

    const std::string st = saved.value("st", "");
    if (st == "FAULT")
    {
        // a run that died in FAULT stays in FAULT - never resurrects
        d.what = SvResyncDecision::What::FAULTED;
        d.reason = saved.value("err", "run faulted before restart");
        return d;
    }
    if (!armed && !flying)
    {
        // SU-02: a package with sensor missions restores RUNNING with an
        // idle nav lane - the sensor lane restores its slots separately
        if (pkg.hasSensorMissions())
        {
            d.what = SvResyncDecision::What::RUNNING;
            d.nav_idle = true;
            return d;
        }
        d.what = SvResyncDecision::What::COMPLETED;
        return d;
    }
    if (svModeIsFailsafe(fc_mode))
    {
        // P2-10 contingency posture: the FC backstop drives, stack drops
        d.what = SvResyncDecision::What::PAUSED;
        d.reason = "fc:" + fc_mode;
        d.clear_stack = true;
        return d;
    }
    const bool had_guided = saved.contains("guided") &&
                            saved["guided"].is_object();
    if (had_guided)
    {
        // a guided behaviour was in flight - its lease died with de_comm
        // so the adapter already applied on_end (or parked); the operator
        // resumes the preempted mission. (FC in GUIDED without our marker
        // is a pilot/GCS behaviour and lands in pilot:guided below.)
        d.what = SvResyncDecision::What::PAUSED;
        d.reason = "resync:guided";
        d.guided_frame = true;
        return d;
    }
    if (st == "PAUSED")
    {
        // the operator's pause survives a restart
        d.what = SvResyncDecision::What::PAUSED;
        d.reason = saved.value("pause", "operator");
        return d;
    }
    if (fc_mode == "auto")
    {
        const std::string mis = saved.contains("active") &&
                                saved["active"].is_object()
                              ? saved["active"].value("mis", "") : "";
        const auto it = pkg.missions.find(mis);
        const SvMission* m = (it != pkg.missions.end()) ? &it->second : nullptr;
        if (m != nullptr && m->hasSegment() &&
            cur_seq >= m->seg_start && cur_seq <= m->seg_end)
        {
            // the FC still flies the saved mission - resume tracking with
            // the same activation and fired rows; NO goto
            d.what = SvResyncDecision::What::RUNNING;
            return d;
        }
        d.what = SvResyncDecision::What::PAUSED;
        d.reason = "resync:unexpected_segment";
        return d;
    }
    d.what = SvResyncDecision::What::PAUSED;
    d.reason = "pilot:" + fc_mode;
    return d;
}


std::vector<SvCommand> CSupervisorCore::onRestoreRun (
        const Json_de& saved, const std::string& fc_mode,
        const bool armed, const bool flying, const int cur_seq,
        const std::string& force_pause_reason, const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    if (!m_package_loaded)
    {
        cmds.push_back(SvCommand::error("restore rejected: no package"));
        return finish(std::move(cmds));
    }
    if (m_engine != SvEngineState::READY)
    {
        cmds.push_back(SvCommand::error("restore rejected: engine is " +
                                        std::string(svEngineStateName(m_engine))));
        return finish(std::move(cmds));
    }

    const Json_de sj_active = saved.contains("active") && saved["active"].is_object()
                            ? saved["active"] : Json_de::object();
    const int last_seq = svJsonInt(saved, "last_seq", -1);

    // run-scoped state every outcome needs - wrapped: a corrupt field
    // (right JSON, wrong type) leaves the engine in READY, never throws
    try
    {
        m_run_id = saved.value("run", "");
        m_latched_events = svJsonStrSet(saved, "latched");
        // P4B-04: once_per keys + dynamic segments. The segments are
        // re-injected into the package BEFORE any seq is interpreted -
        // the saved seqs only make sense in that seq space. A segment
        // whose declared base no longer matches is recorded in
        // m_last_error so the FC check can fail it.
        m_once_keys = svJsonStrSet(saved, "once");
        // MP-0492: the amended (appended-segment) mission ids - their
        // activations keep riding upload_start after the reboot
        m_amended_missions = svJsonStrSet(saved, "amended");
        // no m_dyn_segments.clear() here: the boot resync already
        // re-injected these segments into the package (bootResync), and
        // clearing the list made this second call inject them AGAIN at
        // a new base - the active mission's seqs moved off the FC's and
        // the run parked as resync:unexpected_segment
        restoreDynamicSegments(saved);
        // P4A-10: rebuild the run start on this boot's mono clock so
        // after_start_s gates stay sane - the downtime counts as elapsed
        m_run_start_ms = (saved.contains("rs_age_s") &&
                          saved["rs_age_s"].is_number())
                       ? now_ms - saved["rs_age_s"].get<int64_t>() * 1000
                       : -1;
        m_hold_release_mono_ms = -1;
        m_time_unarmed_logged = false;
        m_arrive_fallback_logged = false;
        m_arrive_pending = false;
        // P4F-02: sticky facts restore from the evidence block. A block
        // whose boot id matches ours is a same-boot re-read; anything
        // else marks the facts age_unknown. A pre-P4F file has no block:
        // its "latched" list still rebuilds the gate evidence (payload-
        // less, age_unknown facts for the package's sticky names).
        {
            m_evidence.clear();
            CSvEvidence::RestoreResult rr;
            const std::string saved_boot =
                (saved.contains("evidence") && saved["evidence"].is_object())
                  ? saved["evidence"].value("boot", "") : "";
            rr = m_evidence.restoreFacts(
                    saved.contains("evidence") ? saved["evidence"] : Json_de(),
                    !m_boot_id.empty() && m_boot_id == saved_boot,
                    now_ms);
            // the "latched" list covers names the evidence block does not
            // have (TTL events latched before the write, or a pre-P4F
            // file): rebuild them payload-less so a restored run's gates
            // see the same latch state. Sticky names already restored are
            // skipped by the store.
            int legacy = 0;
            if (saved.contains("latched"))
            {
                std::vector<std::string> names(
                    m_latched_events.begin(), m_latched_events.end());
                legacy = m_evidence.restoreLegacyLatched(names, "",
                    [this](const std::string& n) {
                        return m_package.isStickyEvent(n);
                    }, now_ms);
            }
            if (rr.restored_count > 0 || legacy > 0)
                cmds.push_back(SvCommand::journal(
                    "FACT_RESTORED n=" + std::to_string(rr.restored_count + legacy) +
                    " unknown_age=" + std::to_string(rr.unknown_age_count + legacy)));
        }
        // P4A-04: the persisted event log restores verbatim
        const auto parse_seen = [](const Json_de& se, SvEventSeen& e) -> bool
        {
            if (!se.is_object()) return false;
            e.name    = se.value("n", "");
            e.source_party = se.value("src", "");
            e.role    = se.value("role", "");
            e.at_ms   = svJsonInt64(se, "at", 0);
            e.fleet_time_ms = svJsonInt64(se, "t", 0);
            e.target_id     = se.value("tgt", "");
            e.envelope_id   = se.value("eid", "");
            e.rl    = se.value("rl", "");       // P4F-05
            e.via   = se.value("via", "");      // P4F-05
            e.payload = (se.contains("p") && se["p"].is_object())
                      ? se["p"] : Json_de::object();
            return !e.name.empty();
        };
        m_seen_events.clear();
        if (saved.contains("seen") && saved["seen"].is_array())
            for (const Json_de& se : saved["seen"])
            {
                SvEventSeen e;
                if (parse_seen(se, e)) m_seen_events.push_back(std::move(e));
            }
        // MP-0440 (D13): the paused trigger queue restores verbatim -
        // the resume replay still drains the rows that were waiting
        m_paused_events.clear();
        if (saved.contains("paused_q") && saved["paused_q"].is_array())
            for (const Json_de& se : saved["paused_q"])
            {
                SvEventSeen e;
                if (parse_seen(se, e)) m_paused_events.push_back(std::move(e));
            }
        // the restored rows were never pushed on the wire - the delta
        // cursor counts them as unsent (a smaller total than the sender's
        // ack makes the next status carry the whole restored log)
        m_seen_total = m_seen_events.size();
        ++m_seen_epoch;
        m_handlers_fired = svJsonStrSet(saved, "handlers_fired");
        // P4A-11: phase + op-end state (a pre-P4A-11 run file lacks them
        // and restores empty/false - an ended run keeps suppressing
        // activations after the reboot)
        m_phase_id = saved.value("ph", "");
        m_phase_entered = svJsonStrSet(saved, "phases");
        m_operation_ended = saved.value("oend", false);
        m_phase_index = -1;
        for (int i = 0; i < (int) m_package.phases.size(); ++i)
            if (m_package.phases[i].id == m_phase_id)
            {
                m_phase_index = i;
                break;
            }
        m_emit_counter = svJsonInt(saved, "emit_counter", 0);
        m_activation_serial = std::max(svJsonInt(saved, "act_serial", 0),
                                       svJsonInt(sj_active, "act", 0));
        m_preemption_stack.clear();
        if (saved.contains("stack") && saved["stack"].is_array())
            for (const Json_de& sf : saved["stack"])
            {
                if (!sf.is_object()) continue;
                SvFrame f;
                f.mission = sf.value("mis", "");
                f.resume_seq = svJsonInt(sf, "resume", -1);
                f.activation_no = svJsonInt(sf, "act", 0);
                f.fired_rows = svJsonIntSet(sf, "fired");
                f.hold_acted = svJsonIntSet(sf, "hold_acted");
                f.last_reached_seq = svJsonInt(sf, "reached", -1);
                f.ended_kind = sf.value("ended", "");
                // P4B-04/X2: the frame's triggering envelope
                f.trigger_event = sf.contains("trig") ? sf["trig"]
                                                      : Json_de(nullptr);
                m_preemption_stack.push_back(f);
                m_activation_serial = std::max(m_activation_serial, f.activation_no);
            }
        // the run file is written coalesced: the saved serials can lag
        // the last increments. Skip ahead so a new activation never
        // re-uses an action id and an emit never re-uses a nonce
        m_activation_serial += SV_RESTORE_SERIAL_SKIP;
        m_emit_counter += SV_RESTORE_SERIAL_SKIP;
        m_fc_mode = fc_mode;
        m_fc_armed = armed;
        m_fc_flying = flying;
        m_fc_state_known = true;
        m_current_seq = (cur_seq >= 1) ? cur_seq : last_seq;
        m_pause_seq = m_current_seq;

        SvResyncDecision d;
        if (!force_pause_reason.empty())
        {
            // check failed / no FC report - a decision the FC table cannot
            // take: park and let the operator decide (stack cleared)
            d.what = SvResyncDecision::What::PAUSED;
            d.reason = force_pause_reason;
            d.clear_stack = true;
        }
        else
        {
            d = svDecideResync(m_package, saved, fc_mode, armed, flying, cur_seq);
        }

        const auto install_active = [&](const Json_de& act)
        {
            m_active_mission = act.value("mis", "");
            m_activation_no = svJsonInt(act, "act", 0);
            m_fired_rows = svJsonIntSet(act, "fired");
            m_hold_acted = svJsonIntSet(act, "hold_acted");
            m_last_reached_seq = svJsonInt(act, "reached", -1);
            m_active_trigger_event = act.contains("trig") ? act["trig"]
                                                          : Json_de(nullptr);
            const SvRow* r = m_package.rowBySeq(m_current_seq);
            m_current_step = (r != nullptr && r->mission == m_active_mission)
                           ? r->step : "";
        };

        switch (d.what)
        {
            case SvResyncDecision::What::FAULTED:
                m_last_error = d.reason;
                cmds.push_back(SvCommand::journal("run " + m_run_id +
                            " restored as FAULT: " + d.reason));
                engineTransition(SvEngineState::FAULT, cmds);
                break;

            case SvResyncDecision::What::COMPLETED:
                cmds.push_back(SvCommand::journal("run " + m_run_id +
                            " restored as COMPLETED (vehicle disarmed while down)"));
                engineTransition(SvEngineState::COMPLETED, cmds);
                break;

            case SvResyncDecision::What::RUNNING:
                if (d.nav_idle)
                {
                    // SU-02: the vehicle is disarmed (or never had an FC)
                    // - the nav lane restores idle, no active mission
                    m_active_mission.clear();
                    m_mission_state = SvMissionState::NONE;
                    cmds.push_back(SvCommand::journal("run " + m_run_id +
                                " restored as RUNNING - nav lane idle"));
                    engineTransition(SvEngineState::RUNNING, cmds);
                    break;
                }
                install_active(sj_active);
                m_mission_state = SvMissionState::ACTIVE;
                // the FC still flies the saved segment - AUTO is ours; no goto
                expectModes({"auto"}, now_ms);
                reconcileMissedRows(last_seq, cur_seq, cmds);
                cmds.push_back(SvCommand::journal("run " + m_run_id +
                            " restored as RUNNING - FC in AUTO at seq " +
                            std::to_string(cur_seq) + " (no goto)"));
                engineTransition(SvEngineState::RUNNING, cmds);
                break;

            case SvResyncDecision::What::PAUSED:
            {
                if (d.clear_stack) m_preemption_stack.clear();
                int guided_resume = -1;
                if (d.guided_frame)
                {
                    // the guided behaviour died with its lease - the stacked
                    // mission it preempted becomes the parked active one
                    SvFrame f;
                    if (popFrame(f))
                    {
                        m_active_mission = f.mission;
                        m_activation_no = f.activation_no;
                        m_fired_rows = f.fired_rows;
                        m_hold_acted = f.hold_acted;
                        m_last_reached_seq = f.last_reached_seq;
                        m_active_trigger_event = f.trigger_event;
                        guided_resume = f.resume_seq;
                    }
                    else install_active(sj_active);
                }
                else install_active(sj_active);
                m_mission_state =
                    (d.reason.rfind("fc:", 0) == 0 ||
                     d.reason == "resync:fc_mission_mismatch" ||
                     sj_active.value("state", "") == "CONTINGENCY")
                  ? SvMissionState::CONTINGENCY
                  : SvMissionState::ACTIVE;
                pauseRun(d.reason, cmds);   // journals + PAUSED + pause_seq
                if (guided_resume >= 1) m_pause_seq = guided_resume;
                // a saved operator hold survives a restart - the FC keeps
                // its pinned target while we were down (P4B-11)
                if (d.reason == "operator" && saved.value("hold", false))
                    m_pause_hold_sent = true;
                cmds.push_back(SvCommand::journal("run " + m_run_id +
                            " restored as PAUSED (" + d.reason + ")"));
                break;
            }
        }
    }
    catch (const std::exception& e)
    {
        // corrupt-but-parseable run file: the engine stays READY - the
        // vehicle keeps flying, the operator decides what to do
        cmds.push_back(SvCommand::journal("restore aborted - " +
                                          std::string(e.what())));
    }
    return finish(std::move(cmds));
}


void CSupervisorCore::reconcileMissedRows (const int last_seq,
        const int cur_seq, std::vector<SvCommand>& cmds)
{
    if (cur_seq <= last_seq) return;

    std::string missed;
    for (int i = 0; i < (int) m_package.rows.size(); ++i)
    {
        const SvRow& row = m_package.rows[i];
        if (row.at_seq < 1 || row.mission != m_active_mission) continue;
        if (m_fired_rows.find(i) != m_fired_rows.end()) continue;
        // a "start" row fires when current becomes its anchor; a
        // "reached" row fires when the FC completes the anchor item -
        // both happened while we were down inside the travelled window
        const bool hit = (row.anchor_on == "start" && row.at_seq > last_seq &&
                          row.at_seq <= cur_seq) ||
                         (row.anchor_on == "reached" && row.at_seq >= last_seq &&
                          row.at_seq < cur_seq);
        if (!hit) continue;
        m_fired_rows.insert(i);
        missed += (missed.empty() ? "" : ",") + std::to_string(i);

        if (row.kind == "emit")
        {
            // emits are the exception - a peer may hold a gate on it:
            // send it late with ed.late so receivers can tell
            SvCommand c;
            c.kind = SvCmdKind::EMIT_EVENT;
            c.name = row.extraString("event");
            c.payload = (row.hasExtra("payload") && row.extra["payload"].is_object())
                      ? row.extra["payload"]
                      : Json_de::object();
            c.payload["late"] = true;
            c.nonce = m_run_id + ":e" + std::to_string(++m_emit_counter);
            cmds.push_back(c);
            cmds.push_back(SvCommand::journal("emit " + c.name +
                            " (row " + std::to_string(i) + ", late)"));
        }
    }
    if (!missed.empty())
        cmds.push_back(SvCommand::journal("missed rows: [" + missed +
                    "] anchored between seq " + std::to_string(last_seq) +
                    " and " + std::to_string(cur_seq) +
                    " (passed while de_comm was down)"));
}


Json_de CSupervisorCore::serializeRunState (const SvLoadedSegment* paged,
                                              const int64_t unix_s,
                                              const int64_t now_mono_ms) const
{
    Json_de j;
    j["v"] = 1;
    j["pkg_hash"] = m_package.hash;
    j["run"] = m_run_id;
    j["st"] = svEngineStateName(m_engine);
    j["latched"] = m_latched_events;
    // P4F-02: sticky facts survive a de_comm restart. The block carries
    // the boot id + write-time mono so a NEW boot folds the downtime
    // into each fact's age and marks it age_unknown; a same-boot
    // restore (a same process re-read) keeps rx verbatim.
    j["evidence"] = m_evidence.serializeFacts(m_boot_id, now_mono_ms);

    Json_de active;
    active["mis"] = m_active_mission;
    active["act"] = m_activation_no;
    active["fired"] = m_fired_rows;
    active["hold_acted"] = m_hold_acted;
    active["state"] = svMissionStateName(m_mission_state);
    active["seq"] = m_current_seq;
    active["reached"] = m_last_reached_seq;
    // P4B-04/X2: the activation's triggering envelope (ctx.event)
    if (!m_active_trigger_event.is_null())
        active["trig"] = m_active_trigger_event;
    j["active"] = active;

    Json_de stack = Json_de::array();
    for (const SvFrame& f : m_preemption_stack)
    {
        Json_de sf = {{"mis", f.mission},
                      {"resume", f.resume_seq},
                      {"act", f.activation_no},
                      {"fired", f.fired_rows},
                      {"hold_acted", f.hold_acted},
                      {"reached", f.last_reached_seq},
                      {"ended", f.ended_kind}};
        if (!f.trigger_event.is_null()) sf["trig"] = f.trigger_event;
        stack.push_back(sf);
    }
    j["stack"] = stack;

    if (paged != nullptr && paged->valid)
    {
        Json_de pg = {{"mis", paged->mission}, {"offset", paged->offset}};
        // P4B-04: a paged dynamic segment persists its instance identity
        if (paged->dynamic)
        {
            pg["dyn"] = true;
            pg["key"] = paged->instance_key;
            pg["hash"] = paged->hash;
        }
        j["paged"] = pg;
    }
    else
    {
        j["paged"] = Json_de(nullptr);
    }

    // P4B-04: dynamic segments + the once_per keys that produced them -
    // a restore re-injects the segments BEFORE the run state reads seqs,
    // so the package's seq space is the one the run was written against
    if (!m_dyn_segments.empty())
    {
        Json_de dyn = Json_de::array();
        for (const SvDynamicSegment& seg : m_dyn_segments)
        {
            Json_de dj = inst::svDynamicSegmentToJson(seg);
            if (!seg.trigger_event.is_null()) dj["trig"] = seg.trigger_event;
            dyn.push_back(dj);
        }
        j["dyn"] = dyn;
    }
    if (!m_once_keys.empty())
    {
        Json_de once = Json_de::array();
        for (const std::string& k : m_once_keys) once.push_back(k);
        j["once"] = once;
    }
    // MP-0492: appended amend segments stay off the FC layout - the
    // restore keeps their activations on upload_start
    if (!m_amended_missions.empty())
    {
        Json_de amd = Json_de::array();
        for (const std::string& id : m_amended_missions) amd.push_back(id);
        j["amended"] = amd;
    }
    j["guided"] = m_guided_active ? Json_de{{"k", m_guided_kind}}
                                  : Json_de(nullptr);
    j["handlers_fired"] = m_handlers_fired;
    // P4A-11: the phase + op-end state - a restored run keeps its phase,
    // never re-enters one, and keeps suppressing activations after
    // OP_END. "phases" holds the entered ids (re-entry suppression).
    j["ph"] = m_phase_id;
    j["oend"] = m_operation_ended;
    {
        Json_de ph = Json_de::array();
        for (const std::string& id : m_phase_entered) ph.push_back(id);
        j["phases"] = ph;
    }
    // P4A-04: the event log rides the run file so a restored run's
    // world model starts with what the run actually saw
    {
        Json_de seen = Json_de::array();
        for (const SvEventSeen& e : m_seen_events)
            seen.push_back(svEventSeenJson(e));
        j["seen"] = seen;
    }
    // MP-0440 (D13): the paused trigger queue rides too - a de_comm
    // restart while PAUSED must not drop the detections that were
    // waiting for the resume replay
    {
        Json_de pq = Json_de::array();
        for (const SvEventSeen& e : m_paused_events)
            pq.push_back(svEventSeenJson(e));
        if (!pq.empty()) j["paused_q"] = pq;
    }
    if (!m_pause_reason.empty()) j["pause"] = m_pause_reason;
    if (m_pause_hold_sent)       j["hold"] = true;
    if (m_pause_seq >= 0)        j["pause_seq"] = m_pause_seq;
    if (!m_fc_mode.empty())      j["fcmode"] = m_fc_mode;
    j["emit_counter"] = m_emit_counter;
    j["act_serial"] = m_activation_serial;
    if (!m_last_error.empty())   j["err"] = m_last_error;
    j["last_seq"] = m_current_seq;
    // P4A-10: the run start can't ride this boot's mono clock through a
    // reboot - the file stores elapsed seconds (the downtime counts as
    // elapsed, so a restored gate fires late, never early)
    if (m_run_start_ms >= 0)
        j["rs_age_s"] = (now_mono_ms - m_run_start_ms) / 1000;
    j["t"] = unix_s;
    return j;
}
