/**
 * @file test_sv_core.cpp
 * @brief standalone tests for the Mission Supervisor core (TASK-P2-02).
 *
 * Pure core only - no de_comm objects, no sockets, no FC. The test package
 * below mirrors the Phase-1 golden packages (gate_copter_hold / triggers)
 * shrunk to the pieces the core exercises.
 *
 * Build & run:  make -C src/test sv-core   &&   ./src/test/test_sv_core
 */
#include <iostream>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/sv_types.hpp"
#include "../de_mission_supervisor/sv_commands.hpp"
#include "../de_mission_supervisor/sv_package_model.hpp"
#include "../de_mission_supervisor/sv_core.hpp"

using namespace de::mission_supervisor;
using Json = nlohmann::json;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))


// main: takeoff, wp (action on start / emit on reached), gate, wp, end block
// alert: event-triggered preempt mission with its own end block
static const char* TEST_PACKAGE = R"json(
{
  "schema": "de.package/2",
  "op": "test_op",
  "role": "solo",
  "vehicle": { "type": "copter" },
  "requires": [],
  "fc_items": [
    { "c": 22, "ft": 3, "mv": [0,0,0,0,0,0,30] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,30.1,31.1,50] },
    { "c": 19, "ft": 3, "mv": [120,0,0,0,30.1,31.1,50] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,30.1,31.1,50] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,30.2,31.2,50] },
    { "c": 19, "ft": 3, "mv": [300,0,0,0,30.2,31.2,50] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,30.2,31.2,50] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,40.1,41.1,50] },
    { "c": 21, "ft": 3, "mv": [0,0,0,0,40.1,41.1,0] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,40.1,41.1,0] }
  ],
  "missions": {
    "main": {
      "trigger": { "type": "op.start" },
      "priority": 0,
      "segment": { "start": 1, "end": 8 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    },
    "alert": {
      "trigger": { "type": "event", "event": "ev.alert" },
      "priority": 5,
      "segment": { "start": 9, "end": 12 },
      "end_state": "land",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    }
  },
  "manifest": [
    { "seq": 1, "mission": "main", "step": "t",  "kind": "nav.takeoff" },
    { "seq": 2, "mission": "main", "step": "w1", "kind": "nav.wp" },
    { "at_seq": 2, "on": "start",   "mission": "main", "step": "w1", "kind": "action", "do": "camera.capture" },
    { "at_seq": 2, "on": "reached", "mission": "main", "step": "w1", "kind": "emit", "event": "go.mark" },
    { "seq": 3, "mission": "main", "step": "g",  "kind": "gate.hold",
      "event": "drop.ready", "timeout": 120, "on_timeout": "hold", "release": 5 },
    { "seq": 4, "mission": "main", "step": "g",  "kind": "gate.contingency" },
    { "seq": 5, "mission": "main", "step": "w2", "kind": "nav.wp" },
    { "seq": 6, "mission": "main", "step": "end", "kind": "end.hold" },
    { "seq": 7, "mission": "main", "step": "end", "kind": "end.contingency" },
    { "seq": 8, "mission": "main", "step": "end", "kind": "end.guard" },
    { "seq": 9,  "mission": "alert", "step": "w",   "kind": "nav.wp" },
    { "seq": 10, "mission": "alert", "step": "end", "kind": "end.hold" },
    { "seq": 11, "mission": "alert", "step": "end", "kind": "end.contingency" },
    { "seq": 12, "mission": "alert", "step": "end", "kind": "end.guard" }
  ],
  "events": { "drop.ready": {}, "go.mark": {}, "ev.alert": {} },
  "handlers": {},
  "hash": "sha256:0000"
})json";


static int countKind (const std::vector<SvCommand>& cmds, const SvCmdKind k)
{
    int n = 0;
    for (const SvCommand& c : cmds) if (c.kind == k) ++n;
    return n;
}

static bool hasJournalContaining (const std::vector<SvCommand>& cmds, const std::string& needle)
{
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::JOURNAL && c.text.find(needle) != std::string::npos)
            return true;
    return false;
}

static SvPackage loadTestPackage ()
{
    return svPackageFromJson(Json::parse(TEST_PACKAGE));
}


bool test_loader_valid ()
{
    std::cout << "Testing: package loader accepts a valid package..." << std::endl;

    SvPackage pkg = loadTestPackage();
    ASSERT_EQ(pkg.op, "test_op");
    ASSERT_EQ(pkg.role, "solo");
    ASSERT_EQ(pkg.vehicle_type, "copter");
    ASSERT_EQ(pkg.fc_items.size(), 12u);
    ASSERT_EQ(pkg.fc_items[1].c, 16);
    ASSERT_EQ(pkg.fc_items[1].mv[4], 30.1);
    ASSERT_EQ(pkg.missions.size(), 2u);
    ASSERT_EQ(pkg.rows.size(), 14u);
    ASSERT_EQ(pkg.missions.at("main").seg_start, 1);
    ASSERT_EQ(pkg.missions.at("main").seg_end, 8);
    ASSERT_EQ(pkg.missions.at("alert").trigger.type, SvTriggerType::EVENT);
    ASSERT_EQ(pkg.missions.at("alert").trigger.event, "ev.alert");
    ASSERT_EQ(pkg.missions.at("alert").priority, 5);
    ASSERT_EQ(pkg.missions.at("alert").end_state, "land");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_loader_rejects_bad ()
{
    std::cout << "Testing: loader rejects malformed packages..." << std::endl;

    // bad schema
    try {
        Json j = Json::parse(TEST_PACKAGE); j["schema"] = "de.package/1";
        svPackageFromJson(j); ASSERT_TRUE(false);
    } catch (const std::invalid_argument&) {}

    // mv not 7 elements
    try {
        Json j = Json::parse(TEST_PACKAGE);
        j["fc_items"][0]["mv"] = Json::array({1,2,3});
        svPackageFromJson(j); ASSERT_TRUE(false);
    } catch (const std::invalid_argument&) {}

    // row with both seq and at_seq
    try {
        Json j = Json::parse(TEST_PACKAGE);
        j["manifest"][0]["at_seq"] = 2;
        svPackageFromJson(j); ASSERT_TRUE(false);
    } catch (const std::invalid_argument&) {}

    // row referencing an unknown mission
    try {
        Json j = Json::parse(TEST_PACKAGE);
        j["manifest"][0]["mission"] = "ghost";
        svPackageFromJson(j); ASSERT_TRUE(false);
    } catch (const std::invalid_argument&) {}

    // overlapping segments
    try {
        Json j = Json::parse(TEST_PACKAGE);
        j["missions"]["alert"]["segment"] = {{"start", 8}, {"end", 12}};
        svPackageFromJson(j); ASSERT_TRUE(false);
    } catch (const std::invalid_argument&) {}

    // seq beyond fc_items
    try {
        Json j = Json::parse(TEST_PACKAGE);
        j["manifest"][0]["seq"] = 99;
        svPackageFromJson(j); ASSERT_TRUE(false);
    } catch (const std::invalid_argument&) {}

    std::cout << "passed" << std::endl;
    return true;
}


bool test_index_lookups ()
{
    std::cout << "Testing: rowBySeq / rowsAnchoredAt / missionOfSeq..." << std::endl;

    SvPackage pkg = loadTestPackage();

    const SvRow* r3 = pkg.rowBySeq(3);
    ASSERT_TRUE(r3 != nullptr);
    ASSERT_EQ(r3->kind, "gate.hold");
    ASSERT_EQ(r3->extraString("event"), "drop.ready");
    ASSERT_EQ(r3->extraInt("release"), 5);
    ASSERT_TRUE(pkg.rowBySeq(99) == nullptr);

    std::vector<int> s = pkg.rowsAnchoredAt(2, "start");
    ASSERT_EQ(s.size(), 1u);
    ASSERT_EQ(pkg.rows[s[0]].kind, "action");
    ASSERT_EQ(pkg.rows[s[0]].extraString("do"), "camera.capture");

    std::vector<int> r = pkg.rowsAnchoredAt(2, "reached");
    ASSERT_EQ(r.size(), 1u);
    ASSERT_EQ(pkg.rows[r[0]].kind, "emit");
    ASSERT_EQ(pkg.rows[r[0]].extraString("event"), "go.mark");

    // missionOfSeq at the segment edges
    ASSERT_EQ(pkg.missionOfSeq(1)->id, "main");
    ASSERT_EQ(pkg.missionOfSeq(8)->id, "main");
    ASSERT_EQ(pkg.missionOfSeq(9)->id, "alert");
    ASSERT_EQ(pkg.missionOfSeq(12)->id, "alert");
    ASSERT_TRUE(pkg.missionOfSeq(0) == nullptr);
    ASSERT_TRUE(pkg.missionOfSeq(13) == nullptr);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_engine_transitions ()
{
    std::cout << "Testing: legal and illegal engine transitions..." << std::endl;

    CSupervisorCore sv;
    SvPackage pkg = loadTestPackage();

    // start/pause/resume/stop before a package -> errors, stays NO_PACKAGE
    ASSERT_EQ(countKind(sv.onStart("r", 0), SvCmdKind::ERROR_CMD), 1);
    ASSERT_EQ(countKind(sv.onPause(), SvCmdKind::ERROR_CMD), 1);
    ASSERT_EQ(countKind(sv.onResume(), SvCmdKind::ERROR_CMD), 1);
    ASSERT_EQ(countKind(sv.onStop(), SvCmdKind::ERROR_CMD), 1);
    ASSERT_TRUE(sv.engineState() == SvEngineState::NO_PACKAGE);

    // load -> READY
    std::vector<SvCommand> cmds = sv.onPackageLoaded(pkg);
    ASSERT_TRUE(sv.engineState() == SvEngineState::READY);
    ASSERT_EQ(countKind(cmds, SvCmdKind::STATUS), 1);

    // load again in READY is fine
    sv.onPackageLoaded(pkg);
    ASSERT_TRUE(sv.engineState() == SvEngineState::READY);

    // pause/resume not allowed in READY
    ASSERT_EQ(countKind(sv.onPause(), SvCmdKind::ERROR_CMD), 1);
    ASSERT_EQ(countKind(sv.onResume(), SvCmdKind::ERROR_CMD), 1);

    // start -> RUNNING, op.start latched, NavGoto to the segment start
    cmds = sv.onStart("run-1", 1000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_EQ(sv.runId(), "run-1");
    ASSERT_TRUE(sv.isLatched("op.start"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    int goto_seq = -1, nav_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) { goto_seq = c.seq; nav_id = c.nav_id; }
    ASSERT_EQ(goto_seq, 1);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);
    ASSERT_EQ(sv.activeMissionId(), "main");
    ASSERT_EQ(sv.pendingNavId(), nav_id);

    // double start -> error
    ASSERT_EQ(countKind(sv.onStart("run-2", 2000), SvCmdKind::ERROR_CMD), 1);
    ASSERT_EQ(sv.runId(), "run-1");

    // package load while RUNNING -> rejected
    ASSERT_EQ(countKind(sv.onPackageLoaded(pkg), SvCmdKind::ERROR_CMD), 1);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    // nav result completes ACTIVATING -> ACTIVE
    ASSERT_EQ(countKind(sv.onNavResult(nav_id + 99, true, ""), SvCmdKind::STATUS), 0);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);
    sv.onNavResult(nav_id, true, "");
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    // pause <-> resume
    sv.onPause();  ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    sv.onResume(); ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    // stop -> STOPPED, no FC command, mission cleared
    cmds = sv.onStop();
    ASSERT_TRUE(sv.engineState() == SvEngineState::STOPPED);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_HOLD), 0);
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);

    // reload -> READY again
    sv.onPackageLoaded(pkg);
    ASSERT_TRUE(sv.engineState() == SvEngineState::READY);

    // unload -> NO_PACKAGE + NAV_UNLOAD command
    cmds = sv.onPackageUnloaded();
    ASSERT_TRUE(sv.engineState() == SvEngineState::NO_PACKAGE);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_UNLOAD), 1);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_nav_result_failure_faults ()
{
    std::cout << "Testing: failed activation -> FAULT..." << std::endl;

    CSupervisorCore sv;
    sv.onPackageLoaded(loadTestPackage());
    std::vector<SvCommand> cmds = sv.onStart("run-1", 0);
    int nav_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
    ASSERT_TRUE(nav_id > 0);

    cmds = sv.onNavResult(nav_id, false, "fc refused");
    ASSERT_TRUE(sv.engineState() == SvEngineState::FAULT);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    ASSERT_EQ(sv.lastError().find("fc refused") != std::string::npos, true);

    // stop from FAULT recovers to STOPPED
    sv.onStop();
    ASSERT_TRUE(sv.engineState() == SvEngineState::STOPPED);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_event_latch ()
{
    std::cout << "Testing: event latch (D5) semantics..." << std::endl;

    CSupervisorCore sv;
    sv.onPackageLoaded(loadTestPackage());
    sv.onStart("run-1", 0);

    // events outside run? we are running; fire the same event twice
    sv.onEvent("drop.ready", Json::object(), "gcs", 10);
    sv.onEvent("drop.ready", Json::object(), "gcs", 20);
    ASSERT_TRUE(sv.isLatched("drop.ready"));
    ASSERT_EQ(sv.latched().count("drop.ready"), 1u);
    ASSERT_EQ(sv.latched().size(), 2u);   // op.start + drop.ready

    // while PAUSED events latch but do not evaluate gates/triggers
    sv.onPause();
    std::vector<SvCommand> cmds = sv.onEvent("ev.other", Json::object(), "x", 30);
    ASSERT_TRUE(sv.isLatched("ev.other"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::JOURNAL), 1);

    // events while STOPPED are ignored entirely
    sv.onStop();
    cmds = sv.onEvent("ev.late", Json::object(), "x", 40);
    ASSERT_FALSE(sv.isLatched("ev.late"));
    ASSERT_EQ(cmds.size(), 0u);

    // a new run clears the latch and re-latches op.start only
    sv.onPackageLoaded(loadTestPackage());
    sv.onStart("run-2", 50);
    ASSERT_FALSE(sv.isLatched("drop.ready"));
    ASSERT_FALSE(sv.isLatched("ev.other"));
    ASSERT_TRUE(sv.isLatched("op.start"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_gate_stub ()
{
    std::cout << "Testing: gate release seam journals P2-06 stub..." << std::endl;

    CSupervisorCore sv;
    sv.onPackageLoaded(loadTestPackage());
    std::vector<SvCommand> cmds = sv.onStart("run-1", 0);
    int nav_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
    sv.onNavResult(nav_id, true, "");

    // hold at seq 3 (gate.hold): an unrelated event produces no gate journal
    sv.onFcCurrent(3, 100);
    cmds = sv.onEvent("unrelated", Json::object(), "", 105);
    ASSERT_FALSE(hasJournalContaining(cmds, "(P2-06)"));

    // latching the gate event does -> stub journal
    cmds = sv.onEvent("drop.ready", Json::object(), "", 110);
    ASSERT_TRUE(hasJournalContaining(cmds, "(P2-06)"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_preemption_stack ()
{
    std::cout << "Testing: preemption stack push/pop + overflow FAULT..." << std::endl;

    CSupervisorCore sv;
    sv.onPackageLoaded(loadTestPackage());
    sv.onStart("run-1", 0);

    for (int i = 0; i < SV_STACK_MAX; ++i)
    {
        SvFrame f{"m" + std::to_string(i), i + 1, i};
        ASSERT_EQ(countKind(sv.pushFrame(f), SvCmdKind::ERROR_CMD), 0);
    }
    ASSERT_EQ(sv.stack().size(), (size_t) SV_STACK_MAX);

    SvFrame f{"overflow", 1, 9};
    ASSERT_EQ(countKind(sv.pushFrame(f), SvCmdKind::ERROR_CMD), 1);
    ASSERT_TRUE(sv.engineState() == SvEngineState::FAULT);

    // pop still works after the fault (draining for diagnostics)
    SvFrame out;
    ASSERT_TRUE(sv.popFrame(out));
    ASSERT_EQ(out.mission, "overflow");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_action_id_and_serialization ()
{
    std::cout << "Testing: action ids + run-state serialization..." << std::endl;

    CSupervisorCore sv;
    sv.onPackageLoaded(loadTestPackage());
    sv.onStart("run-7", 0);

    ASSERT_EQ(sv.makeActionId(3), "run-7:1:3");

    Json_de j = sv.serializeRunState();
    ASSERT_EQ(j["run"], "run-7");
    ASSERT_EQ(j["st"], "RUNNING");
    ASSERT_EQ(j["mis"], "main");
    ASSERT_EQ(j["mst"], "ACTIVATING");
    ASSERT_TRUE(j["latched"].is_array());
    ASSERT_TRUE(j["stack"].is_array());

    std::cout << "passed" << std::endl;
    return true;
}


// P2-05: helper - load + start + ack the activation nav result
static int startRunAndGetNavId (CSupervisorCore& sv)
{
    sv.onPackageLoaded(loadTestPackage());
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    int nav_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
    return nav_id;
}


bool test_p205_step_tracking ()
{
    std::cout << "Testing: P2-05 step tracking + anchored rows fire once..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    ASSERT_TRUE(nav_id > 0);

    // goto ack -> ACTIVE
    sv.onNavResult(nav_id, true, "");
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    // fc current = 1 (takeoff): no anchored rows; step updates
    std::vector<SvCommand> cmds = sv.onFcCurrent(1, 2000);
    ASSERT_EQ(sv.currentSeq(), 1);
    ASSERT_EQ(sv.currentStep(), "t");

    // fc current = 2 (w1 start): action row (camera.capture) fires
    cmds = sv.onFcCurrent(2, 3000);
    ASSERT_EQ(sv.currentStep(), "w1");
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 1);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::DISPATCH_ACTION)
        {
            ASSERT_EQ(c.row_index, 2);          // manifest row index of the action
            ASSERT_EQ(c.action_id, "run-1:1:2");
        }

    // same seq again -> nothing refires
    cmds = sv.onFcCurrent(2, 3100);
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);

    // reached 2 -> emit row fires (go.mark), action does not refire
    cmds = sv.onFcReached(2, 3200);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::EMIT_EVENT)
            ASSERT_EQ(c.name, "go.mark");

    // repeated reached -> nothing
    cmds = sv.onFcReached(2, 3300);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p205_end_hold_and_out_of_segment ()
{
    std::cout << "Testing: P2-05 end.hold completion + out-of-segment report..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "");

    // jump mid-segment then out
    sv.onFcCurrent(2, 2000);
    std::vector<SvCommand> cmds = sv.onFcCurrent(13, 3000);   // outside main [1,8] and alert [9,12]
    ASSERT_TRUE(hasJournalContaining(cmds, "FC left the active segment"));
    ASSERT_TRUE(sv.lastError().find("FC left the active segment") != std::string::npos);

    // back into the segment clears nothing but stops reporting
    sv.onFcCurrent(5, 3100);

    // end.hold seq=6 (row kind end.hold, mission main) -> completed
    cmds = sv.onFcCurrent(6, 4000);
    ASSERT_TRUE(hasJournalContaining(cmds, "mission main completed"));
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_TRUE(sv.activeMissionId().empty());
    // engine stays RUNNING and idle
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p205_activation_deadline ()
{
    std::cout << "Testing: P2-05 activation deadline -> FAULT..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    ASSERT_TRUE(nav_id > 0);

    // result arrives ok but the FC never reports current == 1 within 5 s
    sv.onNavResult(nav_id, true, "");
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    std::vector<SvCommand> cmds = sv.onTick(1000 + 4000);   // 4 s - still fine
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 0);

    cmds = sv.onTick(1000 + 5001);                          // past the deadline
    ASSERT_TRUE(sv.engineState() == SvEngineState::FAULT);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    ASSERT_TRUE(sv.lastError().find("activation timeout") != std::string::npos);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p205_activation_confirmed_by_current ()
{
    std::cout << "Testing: P2-05 activation confirmed by current==start, deadline cleared..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "");

    // FC reports current == segment start (1) before the deadline
    std::vector<SvCommand> cmds = sv.onFcCurrent(1, 2000);
    ASSERT_TRUE(hasJournalContaining(cmds, "activation confirmed"));

    // tick far past the deadline -> no fault
    cmds = sv.onTick(1000 + 60000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p205_reactivation_refires_rows ()
{
    std::cout << "Testing: P2-05 a new activation re-arms anchored rows..." << std::endl;

    CSupervisorCore sv;
    int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "");

    // fire the start-anchored action on seq 2
    std::vector<SvCommand> cmds = sv.onFcCurrent(2, 2000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 1);

    // complete the mission (end.hold at seq 6)
    sv.onFcCurrent(6, 3000);
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);

    // re-activate "main" manually -> rows re-arm
    cmds = sv.onActivateMission("main", 4000);
    int nav2 = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) nav2 = c.nav_id;
    ASSERT_TRUE(nav2 > nav_id);
    sv.onNavResult(nav2, true, "");

    // seq 2 again: the action fires a second time (new activation)
    cmds = sv.onFcCurrent(2, 5000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 1);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p205_disarm_completes_run ()
{
    std::cout << "Testing: P2-05 disarm -> COMPLETED, restart allowed..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "");
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    std::vector<SvCommand> cmds = sv.onVehicleDisarmed(9000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::COMPLETED);
    ASSERT_TRUE(hasJournalContaining(cmds, "completed"));

    // disarm outside a run is a no-op
    cmds = sv.onVehicleDisarmed(9100);
    ASSERT_EQ(cmds.size(), 0u);

    // a new run is allowed from COMPLETED
    cmds = sv.onStart("run-2", 9500);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_EQ(sv.runId(), "run-2");
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);

    std::cout << "passed" << std::endl;
    return true;
}


int main ()
{
    std::cout << "=== Supervisor Core tests (TASK-P2-02) ===" << std::endl;

    if (!test_loader_valid())              return 1;
    if (!test_loader_rejects_bad())        return 1;
    if (!test_index_lookups())             return 1;
    if (!test_engine_transitions())        return 1;
    if (!test_nav_result_failure_faults()) return 1;
    if (!test_event_latch())               return 1;
    if (!test_gate_stub())                 return 1;
    if (!test_preemption_stack())          return 1;
    if (!test_action_id_and_serialization()) return 1;
    if (!test_p205_step_tracking())              return 1;
    if (!test_p205_end_hold_and_out_of_segment()) return 1;
    if (!test_p205_activation_deadline())        return 1;
    if (!test_p205_activation_confirmed_by_current()) return 1;
    if (!test_p205_reactivation_refires_rows())  return 1;
    if (!test_p205_disarm_completes_run())       return 1;

    std::cout << "=== all tests passed ===" << std::endl;
    return 0;
}
