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
#include "../de_mission_supervisor/alloc/sv_alloc.hpp"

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

static const SvCommand* findCmd (const std::vector<SvCommand>& cmds,
                                 SvCmdKind k);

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


// MP-0492: TEST_PACKAGE with mission "alert" amended - its body changed
// (end_state) and its segment re-pointed at four appended fc_items
// (seq 13..16), exactly what svAmendMergePackages produces on commit:
// the base layout stays verbatim, the amended mission's new items ride
// the tail, and its manifest rows replace the old ones re-anchored.
static Json amendedTestPackageJson ()
{
    Json j = Json::parse(TEST_PACKAGE);
    Json_de& alert = j["missions"]["alert"];
    alert["end_state"] = "rtl";
    alert["segment"] = {{"start", 13}, {"end", 16}};
    j["fc_items"].push_back(Json_de{{"c", 16}, {"ft", 3},
        {"mv", {0, 5, 0, 0, 30.3, 31.3, 50}}});
    j["fc_items"].push_back(Json_de{{"c", 21}, {"ft", 3},
        {"mv", {0, 0, 0, 0, 40.3, 41.3, 0}}});
    j["fc_items"].push_back(Json_de{{"c", 20}, {"ft", 2},
        {"mv", {0, 0, 0, 0, 0, 0, 0}}});
    j["fc_items"].push_back(Json_de{{"c", 17}, {"ft", 3},
        {"mv", {0, 0, 0, 0, 40.3, 41.3, 0}}});
    Json_de kept = Json_de::array();
    for (const Json_de& r : j["manifest"])
        if (r.value("mission", "") != "alert") kept.push_back(r);
    kept.push_back(Json_de{{"seq", 13}, {"mission", "alert"},
                            {"step", "w"},   {"kind", "nav.wp"}});
    kept.push_back(Json_de{{"seq", 14}, {"mission", "alert"},
                            {"step", "end"}, {"kind", "end.hold"}});
    kept.push_back(Json_de{{"seq", 15}, {"mission", "alert"},
                            {"step", "end"}, {"kind", "end.contingency"}});
    kept.push_back(Json_de{{"seq", 16}, {"mission", "alert"},
                            {"step", "end"}, {"kind", "end.guard"}});
    j["manifest"] = kept;
    j["hash"] = "sha256:2222222222222222222222222222222222222222222222222222222222222222";
    return j;
}


// a second amend of the same base: only main's end_state moves, its
// segment items are identical so nothing new is appended
static Json amendedMainPackageJson ()
{
    Json j = amendedTestPackageJson();
    j["missions"]["main"]["end_state"] = "land";
    j["hash"] = "sha256:3333333333333333333333333333333333333333333333333333333333333333";
    return j;
}


bool test_loader_valid ()
{
    std::cout << "Testing: package loader accepts a valid package..." << std::endl;

    SvPackage pkg = loadTestPackage();
    ASSERT_EQ(pkg.operation_name, "test_op");
    ASSERT_EQ(pkg.role, "solo");
    ASSERT_EQ(pkg.vehicle_type, "copter");
    ASSERT_EQ(pkg.fc_items.size(), 12u);
    ASSERT_EQ(pkg.fc_items[1].command, 16);
    ASSERT_EQ(pkg.fc_items[1].params[4], 30.1);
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
    ASSERT_EQ(countKind(sv.onResume(0), SvCmdKind::ERROR_CMD), 1);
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
    ASSERT_EQ(countKind(sv.onResume(0), SvCmdKind::ERROR_CMD), 1);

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
    ASSERT_EQ(countKind(sv.onNavResult(nav_id + 99, true, "", 0), SvCmdKind::STATUS), 0);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);
    sv.onNavResult(nav_id, true, "", 0);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    // pause <-> resume (P2-10: resume needs the vehicle armed+flying)
    sv.onPause();  ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    sv.onFcMode("auto", true, true, 0);
    sv.onResume(0); ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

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

    cmds = sv.onNavResult(nav_id, false, "fc refused", 0);
    ASSERT_TRUE(sv.engineState() == SvEngineState::FAULT);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    ASSERT_EQ(sv.lastError().find("fc refused") != std::string::npos, true);

    // stop from FAULT recovers to STOPPED
    sv.onStop();
    ASSERT_TRUE(sv.engineState() == SvEngineState::STOPPED);

    std::cout << "passed" << std::endl;
    return true;
}


class SvProbeCore : public CSupervisorCore
{
    public:
        bool activeTriggerIsNull () const { return m_active_trigger_event.is_null(); }
};


bool test_segless_mission_frees_lane ()
{
    std::cout << "Testing: nav mission with no FC segment refuses, lane stays free..." << std::endl;

    // D9 (MP-0436): drop the op.start mission's segment - the package
    // still parses, the activation is refused with a reported fault and
    // the lane stays NONE so the next mission activates
    Json j = Json::parse(TEST_PACKAGE);
    j["missions"]["main"].erase("segment");
    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(j));

    std::vector<SvCommand> cmds = sv.onStart("run-1", 0);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_EQ(sv.activeMissionId(), "");

    // the lane is free - an event-triggered mission activates next
    cmds = sv.onEvent("ev.alert", Json::object(), "x", 100);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);
    ASSERT_EQ(sv.activeMissionId(), "alert");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_segless_activation_clears_trigger_event ()
{
    std::cout << "Testing: refused activation clears the trigger event..." << std::endl;

    // DE-0184: an event-triggered mission with no FC segment is refused;
    // the triggering envelope must not stay latched on the core - it used
    // to leak into the next preemption frame's trigger_event
    Json j = Json::parse(TEST_PACKAGE);
    j["missions"]["main"].erase("segment");   // op.start refuses, lane stays free
    j["missions"]["alert"].erase("segment");  // the event path refuses next
    SvProbeCore sv;
    sv.onPackageLoaded(svPackageFromJson(j));

    const std::vector<SvCommand> start_cmds = sv.onStart("run-1", 0);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_EQ(countKind(start_cmds, SvCmdKind::ERROR_CMD), 1);

    const std::vector<SvCommand> cmds = sv.onEvent("ev.alert", Json::object(), "x", 100);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_EQ(sv.activeMissionId(), "");
    ASSERT_TRUE(sv.activeTriggerIsNull());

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


// defined below with the other P2-05 helpers
static int startRunAndGetNavId (CSupervisorCore& sv);


bool test_p206_decide_hold ()
{
    std::cout << "Testing: svDecideHold truth table..." << std::endl;

    SvRow gate;
    gate.seq = 3; gate.kind = "gate.hold";
    gate.extra = {{"event", "drop.ready"}, {"release", 5}};

    // not at the hold seq / event not latched -> NONE
    ASSERT_TRUE(svDecideHold(gate, 2, true).kind == SvHoldDecision::Kind::NONE);
    ASSERT_TRUE(svDecideHold(gate, 3, false).kind == SvHoldDecision::Kind::NONE);
    // at the hold and latched -> RELEASE 5
    SvHoldDecision d = svDecideHold(gate, 3, true);
    ASSERT_TRUE(d.kind == SvHoldDecision::Kind::RELEASE_HOLD);
    ASSERT_EQ(d.seq, 5);

    // missing release target -> NONE
    gate.extra.erase("release");
    ASSERT_TRUE(svDecideHold(gate, 3, true).kind == SvHoldDecision::Kind::NONE);

    SvRow branch;
    branch.seq = 7; branch.kind = "branch.hold";
    branch.extra = {{"if_event", "ev.found"}, {"then", "track"}, {"then_seq", 9}};
    ASSERT_TRUE(svDecideHold(branch, 7, false).kind == SvHoldDecision::Kind::NONE);
    d = svDecideHold(branch, 7, true);
    ASSERT_TRUE(d.kind == SvHoldDecision::Kind::BRANCH);
    ASSERT_EQ(d.seq, 9);
    ASSERT_EQ(d.mission, "track");

    // a nav row never decides
    SvRow nav; nav.seq = 1; nav.kind = "nav.wp";
    ASSERT_TRUE(svDecideHold(nav, 1, true).kind == SvHoldDecision::Kind::NONE);

    std::cout << "passed" << std::endl;
    return true;
}


// P2-06 gate tests use TEST_PACKAGE: gate.hold at seq 3, release -> 5,
// on_timeout "hold" with an unbounded gate.contingency at seq 4.
bool test_p206_gate_release ()
{
    std::cout << "Testing: gate release - event before and at arrival..." << std::endl;

    // --- event latched BEFORE arrival: release the moment current == S
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);

        sv.onFcCurrent(1, 100);
        sv.onFcCurrent(2, 200);
        // fire while on the approach leg (current == 2, hold at 3)
        std::vector<SvCommand> cmds = sv.onEvent("drop.ready", Json::object(), "gcs", 250);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);   // no early release

        cmds = sv.onFcCurrent(3, 300);   // arrive at the gate
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        for (const SvCommand& c : cmds)
            if (c.kind == SvCmdKind::NAV_GOTO) ASSERT_EQ(c.seq, 5);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by drop.ready"));
        // wait window closed by the release
        ASSERT_TRUE(sv.waitStatus(400).is_null());
    }

    // --- event latched WHILE holding: release on the event
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcCurrent(1, 100);

        std::vector<SvCommand> cmds = sv.onFcCurrent(3, 300);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        // wait status reports the hold while waiting
        Json_de w = sv.waitStatus(5300);
        ASSERT_EQ(w["step"], "g");
        ASSERT_EQ(w["event"], "drop.ready");
        ASSERT_EQ(w["since"], 5);

        cmds = sv.onEvent("drop.ready", Json::object(), "", 400);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by drop.ready"));

        // a second event while still at the hold must NOT re-release
        cmds = sv.onEvent("drop.ready", Json::object(), "", 500);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    }
    std::cout << "passed" << std::endl;
    return true;
}


static int startP207RunAndGetNavId (CSupervisorCore& sv);
static void confirmGoto (CSupervisorCore& sv, const std::vector<SvCommand>& cmds,
                         const int seq, const int64_t now_ms);


// SG-05: every event/fact gate-release line appends id=<env.id>
// src=<env.src>; the 1087 "rel" block carries the last release
// {st,by,id,src,t}; mission switches journal their exact cause.
bool test_sg05_causality_ids ()
{
    std::cout << "Testing: SG-05 causality ids (release/switch journal + 1087 rel)..." << std::endl;

    // --- release with a full envelope: journal carries id + src, the
    //     last-release record feeds the 1087 "rel" block
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcCurrent(1, 100);
        sv.onFcCurrent(3, 300);        // park at the gate (hold row)

        SvEventMeta meta;
        meta.id = "env-drop-9";
        meta.source_party = "uav_2";
        std::vector<SvCommand> cmds =
            sv.onEvent("drop.ready", Json::object(), "uav_2", 400, meta);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        ASSERT_TRUE(hasJournalContaining(cmds,
            "gate g released by drop.ready id=env-drop-9 src=uav_2"));

        const SvReleaseCause& rel = sv.lastRelease();
        ASSERT_TRUE(rel.valid);
        ASSERT_EQ(rel.step, "g");
        ASSERT_EQ(rel.by, "drop.ready");
        ASSERT_EQ(rel.id, "env-drop-9");
        ASSERT_EQ(rel.src, "uav_2");

        // the 1087 "rel" block: {st,by,id,src,t}
        const Json_de rj = svReleaseStatusJson(rel);
        ASSERT_EQ(rj["st"], "g");
        ASSERT_EQ(rj["by"], "drop.ready");
        ASSERT_EQ(rj["id"], "env-drop-9");
        ASSERT_EQ(rj["src"], "uav_2");
        ASSERT_TRUE(rj.contains("t"));
    }

    // --- a legacy/local firing still releases; src falls back to the
    //     sender arg, id stays empty
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcCurrent(1, 100);
        sv.onFcCurrent(3, 300);
        std::vector<SvCommand> cmds =
            sv.onEvent("drop.ready", Json::object(), "gcs", 400);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by drop.ready"));
        ASSERT_TRUE(sv.lastRelease().valid);
        ASSERT_EQ(sv.lastRelease().id, "");
        ASSERT_EQ(sv.lastRelease().src, "gcs");
    }

    // --- mission switches carry their cause:
    //     activate ("trigger <ev> -> mission <m> id= src="),
    //     preempt  ("preempted <m> resume_seq=N by <winner> (<ev> id= src=)"),
    //     resume   ("resume <m> at seq N after <completed> ended")
    {
        CSupervisorCore sv;
        const int nav_id = startP207RunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcCurrent(1, 100);
        std::vector<SvCommand> cmds = sv.onFcCurrent(2, 200);
        ASSERT_EQ(sv.activeMissionId(), "main");

        // ev.hi preempts main (priority 20 > 10)
        SvEventMeta meta;
        meta.id = "env-hi-1";
        meta.source_party = "uav_2";
        cmds = sv.onEvent("ev.hi", Json::object(), "uav_2", 300, meta);
        ASSERT_TRUE(hasJournalContaining(cmds,
            "preempted main resume_seq=2 by hi (ev.hi id=env-hi-1 src=uav_2)"));
        confirmGoto(sv, cmds, 11, 400);

        // hi completes -> main resumes; the resume names the ending cause
        sv.onFcCurrent(12, 500);
        cmds = sv.onFcCurrent(13, 600);          // hi end.hold
        ASSERT_TRUE(hasJournalContaining(cmds, "mission hi completed"));
        ASSERT_TRUE(hasJournalContaining(cmds,
            "resume main at seq 2 after hi ended"));

        // run main out: park at its gate, release it, reach end.hold ->
        // mission NONE; the next event trigger is the activate switch
        confirmGoto(sv, cmds, 2, 700);
        cmds = sv.onFcCurrent(3, 800);
        cmds = sv.onFcCurrent(4, 900);
        cmds = sv.onFcCurrent(5, 1000);          // gate.hold on drop.ready
        cmds = sv.onEvent("drop.ready", Json::object(), "", 1100);
        cmds = sv.onFcCurrent(7, 1200);          // release target wp
        cmds = sv.onFcCurrent(8, 1300);          // main end.hold -> done
        ASSERT_TRUE(hasJournalContaining(cmds, "mission main completed"));
        ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);

        meta.id = "env-hi-2";
        meta.source_party = "uav_3";
        cmds = sv.onEvent("ev.hi", Json::object(), "uav_3", 1400, meta);
        ASSERT_TRUE(hasJournalContaining(cmds,
            "trigger ev.hi -> mission hi id=env-hi-2 src=uav_3"));
        ASSERT_EQ(sv.activeMissionId(), "hi");
    }

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p206_gate_timeout_and_continue ()
{
    std::cout << "Testing: gate timeout contingency + continue pass-through..." << std::endl;

    // on_timeout "hold": FC moves 3 -> 4 (unbounded contingency hold)
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcCurrent(1, 100);
        sv.onFcCurrent(3, 300);

        std::vector<SvCommand> cmds = sv.onFcCurrent(4, 3000);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g timed out -> hold"));
        ASSERT_TRUE(sv.missionState() == SvMissionState::CONTINGENCY);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    }

    // on_timeout "continue": no contingency item, FC moves 3 -> 5 directly
    {
        Json j = Json::parse(TEST_PACKAGE);
        for (auto& row : j["manifest"])
            if (row.value("kind", "") == "gate.hold") row["on_timeout"] = "continue";
        CSupervisorCore sv;
        sv.onPackageLoaded(svPackageFromJson(j));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 0);
        int nav_id = -1;
        for (const SvCommand& c : cmds)
            if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcCurrent(1, 100);
        sv.onFcCurrent(3, 300);
        cmds = sv.onFcCurrent(5, 3000);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g passed (timeout/continue)"));
        ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    }
    std::cout << "passed" << std::endl;
    return true;
}


bool test_p206_gate_release_retry ()
{
    std::cout << "Testing: gate release retry-once then leave FC alone..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(3, 300);

    std::vector<SvCommand> cmds = sv.onEvent("drop.ready", Json::object(), "", 400);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    int rel_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) rel_id = c.nav_id;

    // first failure -> nothing immediate; retry goes out ~1 s later
    cmds = sv.onNavResult(rel_id, false, "busy", 1000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds, "retrying in 1 s"));
    cmds = sv.onTick(1500);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    cmds = sv.onTick(2001);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    int retry_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) { retry_id = c.nav_id; ASSERT_EQ(c.seq, 5); }

    // second failure -> journaled error, NO fault, no further retry
    cmds = sv.onNavResult(retry_id, false, "busy", 3000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    cmds = sv.onTick(4500);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p206_gate_paused_never_releases ()
{
    std::cout << "Testing: PAUSED gates never release; resume does..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(3, 300);

    sv.onPause();
    std::vector<SvCommand> cmds = sv.onEvent("drop.ready", Json::object(), "", 400);
    ASSERT_TRUE(sv.isLatched("drop.ready"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);   // held while PAUSED

    // P2-10: resume first re-navigates to the pause-time seq's resume
    // point, then the latched event releases the gate (goto seq 5)
    sv.onFcMode("auto", true, true, 450);
    cmds = sv.onResume(500);
    bool released = false;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO && c.seq == 5) released = true;
    ASSERT_TRUE(released);

    std::cout << "passed" << std::endl;
    return true;
}


// P2-06 branch package mirrors golden branch.pkg.json: search ends in a
// branch.hold (seq 3, else standby -> own end.hold at seq 4); track is
// event-triggered at [7,11]; rescue is a plain manual mission [12,15]
// used as the else target in the patched variant.
static const char* TEST_PACKAGE_BRANCH = R"json(
{
  "schema": "de.package/2",
  "op": "test_branch",
  "role": "solo",
  "vehicle": { "type": "copter" },
  "requires": [],
  "fc_items": [
    { "c": 22, "ft": 3, "mv": [0,0,0,0,0,0,30] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,30.1,31.1,50] },
    { "c": 19, "ft": 3, "mv": [30,0,0,0,30.1,31.1,50] },
    { "c": 19, "ft": 3, "mv": [300,0,0,0,30.1,31.1,50] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,30.1,31.1,50] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,40.1,41.1,50] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,40.1,41.1,50] },
    { "c": 19, "ft": 3, "mv": [300,0,0,0,40.1,41.1,50] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,40.1,41.1,50] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,50.1,51.1,50] },
    { "c": 19, "ft": 3, "mv": [300,0,0,0,50.1,51.1,50] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,50.1,51.1,50] }
  ],
  "missions": {
    "search": {
      "trigger": { "type": "op.start" },
      "priority": 0,
      "segment": { "start": 1, "end": 6 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    },
    "track": {
      "trigger": { "type": "event", "event": "ev.found" },
      "priority": 0,
      "segment": { "start": 7, "end": 11 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    },
    "rescue": {
      "trigger": { "type": "manual" },
      "priority": 0,
      "segment": { "start": 12, "end": 15 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    }
  },
  "manifest": [
    { "seq": 1, "mission": "search", "step": "t", "kind": "nav.takeoff" },
    { "seq": 2, "mission": "search", "step": "w", "kind": "nav.wp" },
    { "seq": 3, "mission": "search", "step": "b", "kind": "branch.hold",
      "if_event": "ev.found", "timeout": 30, "on_timeout": "else",
      "then": "track", "else": "standby", "then_seq": 7, "else_seq": 4 },
    { "seq": 4, "mission": "search", "step": "end", "kind": "end.hold" },
    { "seq": 5, "mission": "search", "step": "end", "kind": "end.contingency" },
    { "seq": 6, "mission": "search", "step": "end", "kind": "end.guard" },
    { "seq": 7,  "mission": "track", "step": "w",   "kind": "nav.wp" },
    { "seq": 8,  "mission": "track", "step": "lo",  "kind": "nav.loiter" },
    { "seq": 9,  "mission": "track", "step": "end", "kind": "end.hold" },
    { "seq": 10, "mission": "track", "step": "end", "kind": "end.contingency" },
    { "seq": 11, "mission": "track", "step": "end", "kind": "end.guard" },
    { "seq": 12, "mission": "rescue", "step": "w",   "kind": "nav.wp" },
    { "seq": 13, "mission": "rescue", "step": "end", "kind": "end.hold" },
    { "seq": 14, "mission": "rescue", "step": "end", "kind": "end.contingency" },
    { "seq": 15, "mission": "rescue", "step": "end", "kind": "end.guard" }
  ],
  "events": { "ev.found": {} },
  "handlers": {},
  "hash": "sha256:0000"
})json";


static int startBranchRunAndGetNavId (CSupervisorCore& sv, const Json& pkg_json)
{
    sv.onPackageLoaded(svPackageFromJson(pkg_json));
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    int nav_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
    return nav_id;
}


bool test_p206_branch_then ()
{
    std::cout << "Testing: branch if_event -> goto then_seq + activate then..." << std::endl;

    CSupervisorCore sv;
    const Json pkg_json = Json::parse(TEST_PACKAGE_BRANCH);
    const int nav_id = startBranchRunAndGetNavId(sv, pkg_json);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);

    // fire early on the approach leg - no branch yet
    std::vector<SvCommand> cmds = sv.onEvent("ev.found", Json::object(), "gcs", 250);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);

    // arriving at the branch hold -> goto then_seq + activation of "track"
    cmds = sv.onFcCurrent(3, 300);
    ASSERT_TRUE(hasJournalContaining(cmds, "branch b -> mission track (ev.found)"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    int then_nav = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) then_nav = c.nav_id;
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);
    ASSERT_EQ(sv.activeMissionId(), "track");
    ASSERT_EQ(sv.activationNo(), 2);          // branch = new activation
    ASSERT_TRUE(sv.stack().empty());         // replaces, never pushes

    // the goto ack + current == then_seq confirm the new activation
    sv.onNavResult(then_nav, true, "", 400);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    cmds = sv.onFcCurrent(7, 500);
    ASSERT_TRUE(hasJournalContaining(cmds, "activation confirmed: current == segment start 7"));
    ASSERT_EQ(sv.currentStep(), "w");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p206_branch_same_mission ()
{
    std::cout << "Testing: branch then == same mission -> re-activation..." << std::endl;

    CSupervisorCore sv;
    Json pkg_json = Json::parse(TEST_PACKAGE_BRANCH);
    for (Json& row : pkg_json["manifest"])
    {
        if (row.value("kind", "") == "branch.hold")
        {
            row["then"] = "search";
            row["then_seq"] = 1;
        }
    }
    const int nav_id = startBranchRunAndGetNavId(sv, pkg_json);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);
    sv.onFcCurrent(3, 300);                 // holding at the branch

    const std::vector<SvCommand> cmds = sv.onEvent("ev.found", Json::object(), "gcs", 400);
    ASSERT_TRUE(hasJournalContaining(cmds, "branch b -> mission search (ev.found)"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) ASSERT_EQ(c.seq, 1);
    ASSERT_EQ(sv.activeMissionId(), "search");
    ASSERT_EQ(sv.activationNo(), 2);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p206_branch_else_standby ()
{
    std::cout << "Testing: branch timeout + else standby -> normal end..." << std::endl;

    CSupervisorCore sv;
    const Json pkg_json = Json::parse(TEST_PACKAGE_BRANCH);
    const int nav_id = startBranchRunAndGetNavId(sv, pkg_json);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(3, 300);

    // hold expires: FC falls through to the own end.hold (seq 4) - the
    // mission completes normally, nothing is jumped or activated
    std::vector<SvCommand> cmds = sv.onFcCurrent(4, 31000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds, "mission search completed"));
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_TRUE(sv.activeMissionId().empty());

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p206_branch_else_mission ()
{
    std::cout << "Testing: branch timeout + else mission -> goto + activate..." << std::endl;

    // else = "rescue" (real mission, else_seq 12 - not the own end.hold)
    Json pkg_json = Json::parse(TEST_PACKAGE_BRANCH);
    for (auto& row : pkg_json["manifest"])
        if (row.value("kind", "") == "branch.hold")
        {
            row["else"] = "rescue";
            row["else_seq"] = 12;
        }

    CSupervisorCore sv;
    const int nav_id = startBranchRunAndGetNavId(sv, pkg_json);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(3, 300);

    std::vector<SvCommand> cmds = sv.onFcCurrent(4, 31000);
    ASSERT_TRUE(hasJournalContaining(cmds, "branch b timed out - else -> mission rescue"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) ASSERT_EQ(c.seq, 12);   // rescue seg_start
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);
    ASSERT_EQ(sv.activeMissionId(), "rescue");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p206_branch_rtl_contingency ()
{
    std::cout << "Testing: branch timeout + on_timeout rtl -> CONTINGENCY..." << std::endl;

    // on_timeout "rtl": a real branch.contingency item at S+1 (seq 4),
    // no else jump
    Json pkg_json = Json::parse(TEST_PACKAGE_BRANCH);
    for (auto& row : pkg_json["manifest"])
    {
        if (row.value("kind", "") == "branch.hold")
        {
            row["on_timeout"] = "rtl";
            row.erase("else");
            row.erase("else_seq");
        }
        if (row.value("kind", "") == "end.hold" && row.value("seq", 0) == 4)
            row["kind"] = "branch.contingency";
    }

    CSupervisorCore sv;
    const int nav_id = startBranchRunAndGetNavId(sv, pkg_json);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(3, 300);

    std::vector<SvCommand> cmds = sv.onFcCurrent(4, 31000);
    ASSERT_TRUE(hasJournalContaining(cmds, "branch b timed out -> rtl"));
    ASSERT_TRUE(sv.missionState() == SvMissionState::CONTINGENCY);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);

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

    Json_de j = sv.serializeRunState(nullptr, 1700000000);
    ASSERT_EQ(j["v"], 1);
    ASSERT_EQ(j["run"], "run-7");
    ASSERT_EQ(j["st"], "RUNNING");
    ASSERT_EQ(j["pkg_hash"], "sha256:0000");
    ASSERT_EQ(j["active"]["mis"], "main");
    ASSERT_EQ(j["active"]["state"], "ACTIVATING");
    ASSERT_EQ(j["active"]["act"], 1);
    ASSERT_TRUE(j["active"]["fired"].is_array());
    ASSERT_TRUE(j["latched"].is_array());
    ASSERT_TRUE(j["stack"].is_array());
    ASSERT_TRUE(j["paged"].is_null());
    ASSERT_TRUE(j["handlers_fired"].is_array());
    ASSERT_TRUE(j.contains("last_seq"));
    ASSERT_EQ(j["t"], 1700000000);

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
    sv.onNavResult(nav_id, true, "", 0);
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
    sv.onNavResult(nav_id, true, "", 0);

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
    sv.onNavResult(nav_id, true, "", 0);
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
    sv.onNavResult(nav_id, true, "", 0);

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
    sv.onNavResult(nav_id, true, "", 0);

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
    sv.onNavResult(nav2, true, "", 0);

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
    sv.onNavResult(nav_id, true, "", 0);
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


// ------------------------------------------------------------------ SU-02

// a static package: sensor missions only, no fc_items, vehicle "static"
static const char* TEST_PACKAGE_STATIC = R"json(
{
  "schema": "de.package/2.1",
  "op": "rf_watch", "role": "sdr_mast",
  "vehicle": { "type": "static" }, "requires": [],
  "fc_items": [],
  "missions": {
    "watch": {
      "trigger": { "type": "op.start" }, "sensor": true,
      "end_state": "repeat", "repeat_min_s": 30,
      "claims": ["sdr"],
      "steps": [ {"id": "g", "k": "gate", "event": "sdr.sig", "timeout": 600} ]
    },
    "sniff": {
      "trigger": { "type": "event", "event": "rf.hit" }, "sensor": true,
      "end_state": "hold", "claims": [],
      "steps": [ {"id": "e", "k": "emit", "event": "sniff.report"} ]
    }
  },
  "manifest": [], "events": {}, "handlers": {},
  "hash": "sha256:0000"
})json";

// a hybrid package: one flight mission + one sensor mission
static const char* TEST_PACKAGE_HYBRID = R"json(
{
  "schema": "de.package/2.1",
  "op": "hybrid_patrol", "role": "patrol",
  "vehicle": { "type": "copter" }, "requires": [],
  "fc_items": [
    { "c": 22, "ft": 3, "mv": [0,0,0,0,0,0,30] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,30.1,31.1,50] },
    { "c": 21, "ft": 3, "mv": [0,0,0,0,30.1,31.1,0] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,40.1,41.1,50] },
    { "c": 21, "ft": 3, "mv": [0,0,0,0,40.1,41.1,0] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] }
  ],
  "missions": {
    "fly": {
      "trigger": { "type": "op.start" }, "priority": 0,
      "segment": { "start": 1, "end": 4 }, "end_state": "hold"
    },
    "intercept": {
      "trigger": { "type": "event", "event": "ev.i" }, "priority": 5,
      "segment": { "start": 5, "end": 7 }, "end_state": "hold"
    },
    "sniff": {
      "trigger": { "type": "event", "event": "rf.hit" }, "sensor": true,
      "end_state": "hold", "claims": ["sdr"],
      "steps": [ {"id": "e", "k": "emit", "event": "sniff.report"} ]
    }
  },
  "manifest": [
    { "seq": 1, "mission": "fly", "step": "t",   "kind": "nav.takeoff" },
    { "seq": 2, "mission": "fly", "step": "w",   "kind": "nav.wp" },
    { "seq": 3, "mission": "fly", "step": "end", "kind": "end.hold" },
    { "seq": 4, "mission": "fly", "step": "end", "kind": "end.guard" },
    { "seq": 5, "mission": "intercept", "step": "w",   "kind": "nav.wp" },
    { "seq": 6, "mission": "intercept", "step": "end", "kind": "end.hold" },
    { "seq": 7, "mission": "intercept", "step": "end", "kind": "end.guard" }
  ],
  "events": { "rf.hit": {}, "ev.i": {} }, "handlers": {},
  "hash": "sha256:0000"
})json";


// a static run starts with an idle nav lane: RUNNING, no NavGoto, the
// sensor mission routed to the sensor lane as SENSOR_ACTIVATE
static bool test_su02_idle_nav_start ()
{
    std::cout << "Testing: SU-02 idle-nav run start (static package)..." << std::endl;

    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_STATIC)));

    std::vector<SvCommand> cmds = sv.onStart("run-s", 1000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::SENSOR_ACTIVATE), 0);  // op.start
                                                // missions are the lane's own

    // starting with a sensor mission explicitly routes it to the lane
    sv.onStop();
    cmds = sv.onStart("run-s2", 2000, "sniff");
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    const SvCommand* sa = findCmd(cmds, SvCmdKind::SENSOR_ACTIVATE);
    ASSERT_TRUE(sa != nullptr);
    ASSERT_EQ(sa->name, "sniff");
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);

    // an operator activate of a sensor mission routes to the lane too
    cmds = sv.onActivateMission("sniff", 3000);
    sa = findCmd(cmds, SvCmdKind::SENSOR_ACTIVATE);
    ASSERT_TRUE(sa != nullptr);
    ASSERT_EQ(sa->name, "sniff");

    // sensor mission triggers are NOT matched by the nav lane
    cmds = sv.onEvent("rf.hit", Json::object(), "test", 4000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);

    std::cout << "passed" << std::endl;
    return true;
}


// disarm with sensor missions: nav state cleared, engine stays RUNNING
static bool test_su02_disarm_with_sensors ()
{
    std::cout << "Testing: SU-02 disarm with sensor missions keeps the run..." << std::endl;

    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_HYBRID)));

    std::vector<SvCommand> cmds = sv.onStart("run-h", 1000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);
    sv.onNavResult(go->nav_id, true, "", 1100);
    sv.onFcCurrent(1, 1200);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    cmds = sv.onVehicleDisarmed(9000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);    // stays up
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_EQ(sv.activeMissionId(), "");
    ASSERT_TRUE(hasJournalContaining(cmds, "nav lane idle"));

    std::cout << "passed" << std::endl;
    return true;
}


// flight activation while disarmed is refused once the armed state is
// known; the run continues (D7 - trigger/branch/operator mid-run)
static bool test_su02_flight_activate_disarmed_refused ()
{
    std::cout << "Testing: SU-02 flight activation while disarmed refused..." << std::endl;

    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_HYBRID)));

    // armed report seen, then a disarm before the run starts
    sv.onFcMode("guided", true, false, 500);
    sv.onFcMode("stabilize", false, false, 600);

    std::vector<SvCommand> cmds = sv.onStart("run-d", 1000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);   // fly refused
    ASSERT_TRUE(hasJournalContaining(cmds,
                    "flight mission 'fly' needs an armed vehicle"));

    // mid-run trigger + operator activate are refused the same way
    cmds = sv.onEvent("ev.i", Json::object(), "test", 2000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds,
                    "flight mission 'intercept' needs an armed vehicle"));
    cmds = sv.onActivateMission("intercept", 2500);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);

    // the sensor mission still activates (the lane gets SENSOR_ACTIVATE)
    cmds = sv.onActivateMission("sniff", 3000);
    ASSERT_TRUE(findCmd(cmds, SvCmdKind::SENSOR_ACTIVATE) != nullptr);

    // before any mode report (state unknown) the gate stays open -
    // flight-only packages behave exactly as before
    CSupervisorCore sv2;
    sv2.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE)));
    cmds = sv2.onStart("run-u", 100);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);

    std::cout << "passed" << std::endl;
    return true;
}


// a sensor package restores RUNNING with an idle nav lane when the
// vehicle is disarmed (or has no FC at all)
static bool test_su02_restore_nav_idle ()
{
    std::cout << "Testing: SU-02 restore - sensor package, disarmed -> nav idle..." << std::endl;

    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_STATIC)));

    const Json saved = {{"run", "run-9"}, {"st", "RUNNING"},
                        {"latched", Json::array()}, {"act_serial", 3}};
    std::vector<SvCommand> cmds =
        sv.onRestoreRun(saved, "", false, false, -1, "", 5000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_EQ(sv.activeMissionId(), "");
    ASSERT_TRUE(hasJournalContaining(cmds, "nav lane idle"));

    // a flight-only package in the same situation completes as before
    CSupervisorCore sv2;
    sv2.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE)));
    const Json saved2 = {{"run", "run-8"}, {"st", "RUNNING"},
                         {"latched", Json::array()},
                         {"active", {{"mis", "main"}, {"act", 1}}}};
    cmds = sv2.onRestoreRun(saved2, "", false, false, -1, "", 6000);
    ASSERT_TRUE(sv2.engineState() == SvEngineState::COMPLETED);

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ P2-07

// P2-07 package: main [1,10] op.start prio 10 with a gate (hold at 5, a DO
// row set.speed at 4 between approach 3 and the hold), an on:start action at
// seq 2 and an end block; event missions hi [11,15] prio 20 (ev.hi),
// mid [16,20] prio 15 (ev.mid), midb [21,25] prio 15 (ev.mid - tie-break),
// lo [26,30] prio 5 (ev.lo) and a manual-only mission man [31,35] prio 30.
static const char* TEST_PACKAGE_P207 = R"json(
{
  "schema": "de.package/2",
  "op": "test_p207",
  "role": "solo",
  "vehicle": { "type": "copter" },
  "requires": [],
  "fc_items": [
    { "c": 22,  "ft": 3, "mv": [0,0,0,0,0,0,30] },
    { "c": 16,  "ft": 3, "mv": [0,5,0,0,30.1,31.1,50] },
    { "c": 16,  "ft": 3, "mv": [0,5,0,0,30.2,31.2,50] },
    { "c": 178, "ft": 3, "mv": [2,0,0,0,0,0,0] },
    { "c": 19,  "ft": 3, "mv": [30,0,0,0,30.3,31.3,50] },
    { "c": 20,  "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 16,  "ft": 3, "mv": [0,5,0,0,30.4,31.4,50] },
    { "c": 19,  "ft": 3, "mv": [300,0,0,0,30.4,31.4,50] },
    { "c": 20,  "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17,  "ft": 3, "mv": [0,0,0,0,30.4,31.4,50] },
    { "c": 16,  "ft": 3, "mv": [0,5,0,0,40.1,41.1,50] },
    { "c": 17,  "ft": 3, "mv": [0,0,0,0,40.1,41.1,50] },
    { "c": 19,  "ft": 3, "mv": [300,0,0,0,40.1,41.1,50] },
    { "c": 20,  "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17,  "ft": 3, "mv": [0,0,0,0,40.1,41.1,50] },
    { "c": 16,  "ft": 3, "mv": [0,5,0,0,50.1,51.1,50] },
    { "c": 17,  "ft": 3, "mv": [0,0,0,0,50.1,51.1,50] },
    { "c": 19,  "ft": 3, "mv": [300,0,0,0,50.1,51.1,50] },
    { "c": 20,  "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17,  "ft": 3, "mv": [0,0,0,0,50.1,51.1,50] },
    { "c": 16,  "ft": 3, "mv": [0,5,0,0,55.1,56.1,50] },
    { "c": 17,  "ft": 3, "mv": [0,0,0,0,55.1,56.1,50] },
    { "c": 19,  "ft": 3, "mv": [300,0,0,0,55.1,56.1,50] },
    { "c": 20,  "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17,  "ft": 3, "mv": [0,0,0,0,55.1,56.1,50] },
    { "c": 16,  "ft": 3, "mv": [0,5,0,0,60.1,61.1,50] },
    { "c": 17,  "ft": 3, "mv": [0,0,0,0,60.1,61.1,50] },
    { "c": 19,  "ft": 3, "mv": [300,0,0,0,60.1,61.1,50] },
    { "c": 20,  "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17,  "ft": 3, "mv": [0,0,0,0,60.1,61.1,50] },
    { "c": 16,  "ft": 3, "mv": [0,5,0,0,70.1,71.1,50] },
    { "c": 17,  "ft": 3, "mv": [0,0,0,0,70.1,71.1,50] },
    { "c": 19,  "ft": 3, "mv": [300,0,0,0,70.1,71.1,50] },
    { "c": 20,  "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17,  "ft": 3, "mv": [0,0,0,0,70.1,71.1,50] }
  ],
  "missions": {
    "main": {
      "trigger": { "type": "op.start" },
      "priority": 10,
      "segment": { "start": 1, "end": 10 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    },
    "hi": {
      "trigger": { "type": "event", "event": "ev.hi" },
      "priority": 20,
      "segment": { "start": 11, "end": 15 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    },
    "mid": {
      "trigger": { "type": "event", "event": "ev.mid" },
      "priority": 15,
      "segment": { "start": 16, "end": 20 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    },
    "midb": {
      "trigger": { "type": "event", "event": "ev.mid" },
      "priority": 15,
      "segment": { "start": 21, "end": 25 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    },
    "lo": {
      "trigger": { "type": "event", "event": "ev.lo" },
      "priority": 5,
      "segment": { "start": 26, "end": 30 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    },
    "man": {
      "trigger": { "type": "manual" },
      "priority": 30,
      "segment": { "start": 31, "end": 35 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    }
  },
  "manifest": [
    { "seq": 1, "mission": "main", "step": "t",  "kind": "nav.takeoff" },
    { "seq": 2, "mission": "main", "step": "w1", "kind": "nav.wp" },
    { "at_seq": 2, "on": "start",   "mission": "main", "step": "w1",
      "kind": "action", "do": "camera.capture" },
    { "at_seq": 2, "on": "reached", "mission": "main", "step": "w1",
      "kind": "emit", "event": "go.mark" },
    { "seq": 3, "mission": "main", "step": "ga", "kind": "gate.approach" },
    { "seq": 4, "mission": "main", "step": "ss", "kind": "set.speed" },
    { "seq": 5, "mission": "main", "step": "g",  "kind": "gate.hold",
      "event": "drop.ready", "timeout": 30, "on_timeout": "rtl", "release": 7 },
    { "seq": 6, "mission": "main", "step": "g",   "kind": "gate.contingency" },
    { "seq": 7, "mission": "main", "step": "w2",  "kind": "nav.wp" },
    { "seq": 8, "mission": "main", "step": "end", "kind": "end.hold" },
    { "seq": 9, "mission": "main", "step": "end", "kind": "end.contingency" },
    { "seq": 10, "mission": "main", "step": "end", "kind": "end.guard" },
    { "seq": 11, "mission": "hi", "step": "w",   "kind": "nav.wp" },
    { "seq": 12, "mission": "hi", "step": "lo",  "kind": "nav.loiter" },
    { "seq": 13, "mission": "hi", "step": "end", "kind": "end.hold" },
    { "seq": 14, "mission": "hi", "step": "end", "kind": "end.contingency" },
    { "seq": 15, "mission": "hi", "step": "end", "kind": "end.guard" },
    { "seq": 16, "mission": "mid", "step": "w",   "kind": "nav.wp" },
    { "seq": 17, "mission": "mid", "step": "lo",  "kind": "nav.loiter" },
    { "seq": 18, "mission": "mid", "step": "end", "kind": "end.hold" },
    { "seq": 19, "mission": "mid", "step": "end", "kind": "end.contingency" },
    { "seq": 20, "mission": "mid", "step": "end", "kind": "end.guard" },
    { "seq": 21, "mission": "midb", "step": "w",   "kind": "nav.wp" },
    { "seq": 22, "mission": "midb", "step": "lo",  "kind": "nav.loiter" },
    { "seq": 23, "mission": "midb", "step": "end", "kind": "end.hold" },
    { "seq": 24, "mission": "midb", "step": "end", "kind": "end.contingency" },
    { "seq": 25, "mission": "midb", "step": "end", "kind": "end.guard" },
    { "seq": 26, "mission": "lo", "step": "w",   "kind": "nav.wp" },
    { "seq": 27, "mission": "lo", "step": "lo",  "kind": "nav.loiter" },
    { "seq": 28, "mission": "lo", "step": "end", "kind": "end.hold" },
    { "seq": 29, "mission": "lo", "step": "end", "kind": "end.contingency" },
    { "seq": 30, "mission": "lo", "step": "end", "kind": "end.guard" },
    { "seq": 31, "mission": "man", "step": "w",   "kind": "nav.wp" },
    { "seq": 32, "mission": "man", "step": "lo",  "kind": "nav.loiter" },
    { "seq": 33, "mission": "man", "step": "end", "kind": "end.hold" },
    { "seq": 34, "mission": "man", "step": "end", "kind": "end.contingency" },
    { "seq": 35, "mission": "man", "step": "end", "kind": "end.guard" }
  ],
  "events": { "drop.ready": {}, "go.mark": {}, "ev.hi": {}, "ev.mid": {}, "ev.lo": {} },
  "handlers": {},
  "hash": "sha256:0000"
})json";


static int startP207RunAndGetNavId (CSupervisorCore& sv)
{
    sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_P207)));
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    int nav_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
    return nav_id;
}

// ack whatever activation goto is pending in cmds and report current==seq
static void confirmGoto (CSupervisorCore& sv, const std::vector<SvCommand>& cmds,
                         const int seq, const int64_t now_ms)
{
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO)
            sv.onNavResult(c.nav_id, true, "", now_ms);
    sv.onFcCurrent(seq, now_ms + 1);
}


bool test_p207_resume_target ()
{
    std::cout << "Testing: svResumeTarget row table..." << std::endl;

    const SvPackage pkg = svPackageFromJson(Json::parse(TEST_PACKAGE_P207));

    // plain NAV rows resume at themselves (re-fly the leg)
    ASSERT_EQ(svResumeTarget(pkg, 1), 1);    // nav.takeoff
    ASSERT_EQ(svResumeTarget(pkg, 2), 2);    // nav.wp
    ASSERT_EQ(svResumeTarget(pkg, 3), 3);    // gate.approach (NAV)
    ASSERT_EQ(svResumeTarget(pkg, 7), 7);    // nav.wp
    ASSERT_EQ(svResumeTarget(pkg, 11), 11);  // nav.wp
    ASSERT_EQ(svResumeTarget(pkg, 12), 12);  // nav.loiter

    // holds resume at the nearest NAV before them, skipping DO rows:
    // gate.hold 5 -> approach 3 (set.speed at 4 is skipped)
    ASSERT_EQ(svResumeTarget(pkg, 5), 3);
    ASSERT_EQ(svResumeTarget(pkg, 8), 7);    // end.hold -> last NAV

    // DO row between approach and hold -> the approach (warned upstream)
    ASSERT_EQ(svResumeTarget(pkg, 4), 3);

    // contingency/guard rows mean the mission was already ending
    ASSERT_EQ(svResumeTarget(pkg, 6), -1);   // gate.contingency
    ASSERT_EQ(svResumeTarget(pkg, 9), -1);   // end.contingency
    ASSERT_EQ(svResumeTarget(pkg, 10), -1);  // end.guard

    // no row -> never resumed
    ASSERT_EQ(svResumeTarget(pkg, -1), -1);
    ASSERT_EQ(svResumeTarget(pkg, 99), -1);

    // nav.guided_flag resumes at the preceding nav.guided (P2-09 hook)
    {
        Json j = Json::parse(TEST_PACKAGE_P207);
        j["fc_items"].push_back({{"c",16},{"ft",3},{"mv",{0,5,0,0,80.1,81.1,50}}});
        j["fc_items"].push_back({{"c",16},{"ft",3},{"mv",{0,5,0,0,80.2,81.2,50}}});
        j["manifest"].push_back({{"seq",36},{"mission","man"},{"step","g"},
                                 {"kind","nav.guided"}});
        j["manifest"].push_back({{"seq",37},{"mission","man"},{"step","g"},
                                 {"kind","nav.guided_flag"}});
        j["missions"]["man"]["segment"] = {{"start",31},{"end",37}};
        const SvPackage p2 = svPackageFromJson(j);
        ASSERT_EQ(svResumeTarget(p2, 37), 36);
    }

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p207_trigger_priority_tiebreak ()
{
    std::cout << "Testing: trigger priority, tie-break, suppression..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_EQ(sv.activeMissionId(), "main");

    // lower priority than the active mission -> kept for the next lane
    std::vector<SvCommand> cmds = sv.onEvent("ev.lo", Json::object(), "", 300);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds, "trigger ev.lo for lo kept (priority 5 <= active 10)"));

    // equal-priority tie between mid [16] and midb [21] -> lower segment wins
    cmds = sv.onEvent("ev.mid", Json::object(), "", 400);
    ASSERT_TRUE(hasJournalContaining(cmds, "preempted main resume_seq=2"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) ASSERT_EQ(c.seq, 16);   // mid, not midb
    ASSERT_EQ(sv.activeMissionId(), "mid");
    ASSERT_EQ(sv.stack().size(), 1u);
    ASSERT_EQ(sv.stack()[0].mission, "main");
    ASSERT_EQ(sv.stack()[0].resume_seq, 2);

    sv.onNavResult(sv.pendingNavId(), true, "", 500);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    // ev.mid again: mid is active, midb ties it -> kept for the next lane
    cmds = sv.onEvent("ev.mid", Json::object(), "", 600);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds, "kept (priority 15 <= active 15)"));

    // op.start matches main - which sits on the stack -> suppressed
    cmds = sv.onEvent("op.start", Json::object(), "", 700);
    ASSERT_TRUE(hasJournalContaining(cmds, "for main suppressed (on preemption stack)"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p207_preempt_resume ()
{
    std::cout << "Testing: preempt -> complete -> resume without refiring..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    std::vector<SvCommand> cmds = sv.onFcCurrent(2, 200);
    ASSERT_EQ(sv.activationNo(), 1);
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 1);   // seq2 action fired

    // hi preempts main at seq 2
    cmds = sv.onEvent("ev.hi", Json::object(), "", 300);
    ASSERT_TRUE(hasJournalContaining(cmds, "preempted main resume_seq=2"));
    ASSERT_TRUE(hasJournalContaining(cmds, "activating mission hi (activation 2, preempt)"));
    ASSERT_EQ(sv.activeMissionId(), "hi");
    ASSERT_EQ(sv.activationNo(), 2);                 // fresh activation
    confirmGoto(sv, cmds, 11, 400);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    // hi flies to its end.hold -> completes -> main resumes at seq 2
    sv.onFcCurrent(12, 500);
    cmds = sv.onFcCurrent(13, 600);                  // hi end.hold
    ASSERT_TRUE(hasJournalContaining(cmds, "mission hi completed"));
    ASSERT_TRUE(hasJournalContaining(cmds, "resume main at seq 2"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) ASSERT_EQ(c.seq, 2);
    ASSERT_TRUE(sv.stack().empty());
    ASSERT_EQ(sv.activeMissionId(), "main");
    ASSERT_EQ(sv.activationNo(), 1);                 // saved activation restored

    sv.onNavResult(sv.pendingNavId(), true, "", 700);
    cmds = sv.onFcCurrent(2, 800);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    // the on:start action of seq 2 already fired for activation 1 - no refire
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);

    // a second trigger preempts again (SITL scenario 3)
    cmds = sv.onEvent("ev.hi", Json::object(), "", 900);
    ASSERT_EQ(sv.activeMissionId(), "hi");
    ASSERT_EQ(sv.stack().size(), 1u);
    ASSERT_EQ(sv.activationNo(), 3);                 // new activation of hi

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p207_stale_report_is_mission_scoped ()
{
    std::cout << "Testing: stale reached under the preempting mission is dropped..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);                          // seq2 action fired (act 1)

    // hi preempts while current == 2; the FC's "reached 2" arrives late,
    // while orbit_here owns the bus - it must NOT fire main's emit row
    std::vector<SvCommand> cmds = sv.onEvent("ev.hi", Json::object(), "", 300);
    confirmGoto(sv, cmds, 11, 400);
    ASSERT_EQ(sv.activeMissionId(), "hi");

    cmds = sv.onFcReached(2, 450);                   // stale report for main
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);

    // hi completes -> resume main at 2; the re-flown leg fires the emit once
    sv.onFcCurrent(12, 500);
    cmds = sv.onFcCurrent(13, 600);
    ASSERT_TRUE(hasJournalContaining(cmds, "resume main at seq 2"));
    sv.onNavResult(sv.pendingNavId(), true, "", 700);
    sv.onFcCurrent(2, 800);

    cmds = sv.onFcReached(2, 900);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::EMIT_EVENT) ASSERT_EQ(c.name, "go.mark");
    ASSERT_EQ(sv.activationNo(), 1);

    // a second trigger preempts again (SITL scenario 3)
    cmds = sv.onEvent("ev.hi", Json::object(), "", 900);
    ASSERT_EQ(sv.activeMissionId(), "hi");
    ASSERT_EQ(sv.stack().size(), 1u);
    ASSERT_EQ(sv.activationNo(), 3);                 // new activation of hi

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p207_preempt_at_hold_resumes_approach ()
{
    std::cout << "Testing: preempt while holding -> resume at approach, hold again..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);
    sv.onFcCurrent(3, 300);                          // gate.approach
    sv.onFcCurrent(4, 400);                          // set.speed DO row
    sv.onFcCurrent(5, 500);                          // gate.hold -> waiting
    ASSERT_FALSE(sv.waitStatus(600).is_null());

    // preempted on the hold: resume at the approach (3), skipping the DO row
    std::vector<SvCommand> cmds = sv.onEvent("ev.hi", Json::object(), "", 600);
    ASSERT_EQ(sv.stack().size(), 1u);
    ASSERT_EQ(sv.stack()[0].mission, "main");
    ASSERT_EQ(sv.stack()[0].resume_seq, 3);
    confirmGoto(sv, cmds, 11, 700);

    // hi completes -> resume at 3; the vehicle re-flys approach and holds again
    sv.onFcCurrent(12, 800);
    cmds = sv.onFcCurrent(13, 900);
    ASSERT_TRUE(hasJournalContaining(cmds, "resume main at seq 3"));
    confirmGoto(sv, cmds, 3, 1000);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    sv.onFcCurrent(4, 1100);
    sv.onFcCurrent(5, 1200);                         // at the hold again
    ASSERT_FALSE(sv.waitStatus(1300).is_null());     // waits - not released

    // the gate still works after resume
    cmds = sv.onEvent("drop.ready", Json::object(), "", 1400);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) ASSERT_EQ(c.seq, 7);
    ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by drop.ready"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p207_pending_during_activation ()
{
    std::cout << "Testing: kept trigger queue while ACTIVATING..." << std::endl;

    // events during ACTIVATING are kept and drain FIFO on the nav result
    {
        CSupervisorCore sv;
        startP207RunAndGetNavId(sv);
        ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);

        std::vector<SvCommand> cmds = sv.onEvent("ev.hi", Json::object(), "", 100);
        ASSERT_TRUE(hasJournalContaining(cmds, "kept (activation in progress)"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);

        // a weaker event is kept too - it is not superseded or dropped
        cmds = sv.onEvent("ev.lo", Json::object(), "", 200);
        ASSERT_TRUE(hasJournalContaining(cmds, "kept (activation in progress)"));

        // the result completes activation; hi (20 > 10) preempts main and
        // lo stays queued while the lane is busy again
        cmds = sv.onNavResult(sv.pendingNavId(), true, "", 300);
        ASSERT_TRUE(hasJournalContaining(cmds, "preempted main"));
        ASSERT_TRUE(hasJournalContaining(cmds, "activating mission hi"));
        ASSERT_EQ(sv.activeMissionId(), "hi");
        // preempted before any current report -> resume at the segment start
        ASSERT_EQ(sv.stack()[0].resume_seq, 1);

        // hi confirms -> the kept lo re-evaluates against it and is kept
        // again (5 <= 20): it waits for the next free lane
        const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
        ASSERT_TRUE(go != nullptr);
        cmds = sv.onNavResult(go->nav_id, true, "", 400);
        ASSERT_TRUE(hasJournalContaining(cmds, "mission hi active"));
        ASSERT_TRUE(hasJournalContaining(cmds, "for lo kept (priority 5 <= active 20)"));
    }

    // FIFO order: the first-kept trigger evaluates first, loses to the
    // now-active main and re-keeps; the later hi then preempts
    {
        CSupervisorCore sv;
        startP207RunAndGetNavId(sv);
        sv.onEvent("ev.lo", Json::object(), "", 100);           // kept
        std::vector<SvCommand> cmds = sv.onEvent("ev.hi", Json::object(), "", 200);
        ASSERT_TRUE(hasJournalContaining(cmds, "kept"));       // kept - not superseded

        cmds = sv.onNavResult(sv.pendingNavId(), true, "", 300);
        ASSERT_TRUE(hasJournalContaining(cmds,
                    "for lo kept (priority 5 <= active 10)"));   // lo re-kept
        ASSERT_TRUE(hasJournalContaining(cmds, "preempted main"));
        ASSERT_TRUE(hasJournalContaining(cmds, "by hi"));        // hi won the lane
        ASSERT_EQ(sv.activeMissionId(), "hi");
        ASSERT_EQ(sv.stack().size(), 1u);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0466 (D11b): two triggers that fire while a mission is ACTIVATING
// are both kept - the old one-slot pending buffer superseded or dropped
// the second. The queue drains FIFO on the activation result: mid
// evaluates first and preempts main, hi then wins against mid.
bool test_d11b_kept_two_during_activating ()
{
    std::cout << "Testing: two triggers while ACTIVATING both run (D11b)..."
              << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);

    std::vector<SvCommand> cmds = sv.onEvent("ev.mid", Json::object(), "", 100);
    ASSERT_TRUE(hasJournalContaining(cmds, "kept (activation in progress)"));
    cmds = sv.onEvent("ev.hi", Json::object(), "", 200);
    ASSERT_TRUE(hasJournalContaining(cmds, "kept (activation in progress)"));

    // main's goto lands -> the queue drains: mid (first in) preempts main
    cmds = sv.onNavResult(nav_id, true, "", 300);
    ASSERT_TRUE(hasJournalContaining(cmds, "preempted main"));
    ASSERT_TRUE(hasJournalContaining(cmds, "by mid"));
    const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);
    ASSERT_EQ(go->seq, 16);                  // mid's segment start

    // mid confirms -> hi (20 > 15) preempts it
    cmds = sv.onNavResult(go->nav_id, true, "", 400);
    ASSERT_TRUE(hasJournalContaining(cmds, "mission mid active"));
    ASSERT_TRUE(hasJournalContaining(cmds, "by hi"));
    go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);
    ASSERT_EQ(go->seq, 11);                  // hi's segment start

    cmds = sv.onNavResult(go->nav_id, true, "", 500);
    ASSERT_TRUE(hasJournalContaining(cmds, "mission hi active"));
    ASSERT_EQ(sv.activeMissionId(), "hi");

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0466 (D11b): a trigger that loses on priority while a mission is
// ACTIVE is kept and runs when the active mission ends - the old path
// journaled the suppression and dropped the trigger for good.
bool test_d11b_lower_priority_runs_after_end ()
{
    std::cout << "Testing: lower-priority trigger runs after the active "
                 "mission ends (D11b)..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_EQ(sv.activeMissionId(), "main");

    // lo (5 <= 10) loses to the active mission but is kept, not dropped
    std::vector<SvCommand> cmds = sv.onEvent("ev.lo", Json::object(), "", 300);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds, "for lo kept"));

    // run main out: latch the gate event, then fly the release and the
    // end block
    sv.onEvent("drop.ready", Json::object(), "", 350);
    sv.onFcCurrent(3, 360);
    sv.onFcCurrent(4, 370);
    cmds = sv.onFcCurrent(5, 380);           // gate releases to 7
    const SvCommand* rel = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(rel != nullptr);
    sv.onNavResult(rel->nav_id, true, "", 390);
    sv.onFcCurrent(7, 395);
    cmds = sv.onFcCurrent(8, 400);           // end.hold -> main completes
    ASSERT_TRUE(hasJournalContaining(cmds, "mission main completed"));

    // the kept lo trigger fires as the lane frees
    ASSERT_TRUE(hasJournalContaining(cmds, "trigger ev.lo -> mission lo"));
    const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);
    ASSERT_EQ(go->seq, 26);                  // lo's segment start
    ASSERT_EQ(sv.activeMissionId(), "lo");

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0466 (D11b): the kept queue keeps a fixed bound - the trigger that
// arrives past it while the lane is busy is dropped. The bound is pinned
// at 16 (same as the paused queue's SV_PAUSED_QUEUE_MAX).
bool test_d11b_kept_queue_overflow ()
{
    std::cout << "Testing: kept trigger queue keeps its bound (D11b)..."
              << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);

    int kept = 0, dropped = 0;
    for (int i = 0; i < 17; ++i)                 // bound 16 + one over
    {
        const std::vector<SvCommand> c =
            sv.onEvent("ev.hi", Json::object(), "", 100 + i);
        for (const SvCommand& j : c)
        {
            if (j.kind != SvCmdKind::JOURNAL) continue;
            if (j.text.find(" kept (") != std::string::npos) ++kept;
            if (j.text.find("queue full") != std::string::npos) ++dropped;
        }
    }
    ASSERT_EQ(kept, 16);
    ASSERT_EQ(dropped, 1);

    // the kept entries still drain: the first one preempts main
    const std::vector<SvCommand> cmds = sv.onNavResult(nav_id, true, "", 300);
    ASSERT_TRUE(hasJournalContaining(cmds, "preempted main"));
    ASSERT_TRUE(hasJournalContaining(cmds, "activating mission hi"));

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0466 review: a kept trigger that wins the lane when the active
// mission completes must not share the batch with the completed
// mission's end_state NavMode. The old order sent mode loiter and the
// activation goto in one batch; expectModes ended on {"auto"} and the
// FC's report of the commanded hold mode read as unexpected - the run
// paused on its own command
bool test_d11b_end_state_skipped_when_kept_wins ()
{
    std::cout << "Testing: kept trigger wins the lane - end_state sends "
                 "no mode command (D11b)..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_EQ(sv.activeMissionId(), "main");

    // lo (5 <= 10) loses to the active mission but is kept, not dropped
    std::vector<SvCommand> cmds = sv.onEvent("ev.lo", Json::object(), "", 300);
    ASSERT_TRUE(hasJournalContaining(cmds, "for lo kept"));

    // run main out: latch the gate event, then fly the release and the
    // end block
    sv.onEvent("drop.ready", Json::object(), "", 350);
    sv.onFcCurrent(3, 360);
    sv.onFcCurrent(4, 370);
    cmds = sv.onFcCurrent(5, 380);           // gate releases to 7
    const SvCommand* rel = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(rel != nullptr);
    sv.onNavResult(rel->nav_id, true, "", 390);
    sv.onFcCurrent(7, 395);
    cmds = sv.onFcCurrent(8, 400);           // end.hold -> main completes
    ASSERT_TRUE(hasJournalContaining(cmds, "mission main completed"));

    // the kept lo trigger takes the lane; main's end_state "hold" sends
    // no NavMode - the batch carries the activation goto only
    ASSERT_TRUE(hasJournalContaining(cmds, "trigger ev.lo -> mission lo"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
    const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);
    ASSERT_EQ(go->seq, 26);                  // lo's segment start

    // the vehicle stays in AUTO through the handoff: the report keeps
    // the run alive on the new mission
    sv.onFcMode("auto", true, false, 410);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_EQ(sv.activeMissionId(), "lo");

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0466 review: a resend of a detection that is already queued is kept
// once - the same cause with the same envelope id reports "already kept"
// and does not eat a queue slot. A different detection of the same event
// keeps normally
bool test_d11b_kept_dedup_same_envelope ()
{
    std::cout << "Testing: same envelope id is kept once (D11b)..."
              << std::endl;

    CSupervisorCore sv;
    startP207RunAndGetNavId(sv);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);

    SvEventMeta m1;  m1.id = "env-1";
    SvEventMeta m2;  m2.id = "env-1";    // resend of the same detection
    SvEventMeta m3;  m3.id = "env-2";    // a different detection

    std::vector<SvCommand> cmds =
        sv.onEvent("ev.hi", Json::object(), "", 100, m1);
    ASSERT_TRUE(hasJournalContaining(cmds, "kept (activation in progress)"));
    cmds = sv.onEvent("ev.hi", Json::object(), "", 110, m2);
    ASSERT_TRUE(hasJournalContaining(cmds, "already kept"));
    cmds = sv.onEvent("ev.hi", Json::object(), "", 120, m3);
    ASSERT_TRUE(hasJournalContaining(cmds, "kept (activation in progress)"));

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0500: start a P207 run with one mission's on_busy field set
static int startOnBusyRun (CSupervisorCore& sv, const char* mission_id,
                           const char* on_busy)
{
    Json j = Json::parse(TEST_PACKAGE_P207);
    j["missions"][mission_id]["on_busy"] = on_busy;
    sv.onPackageLoaded(svPackageFromJson(j));
    const std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    int nav_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
    return nav_id;
}


// MP-0500: on_busy 'drop' - a trigger for the mission while the lane is
// busy is discarded with one journal line; it is not kept and never
// runs. Other missions keep today's queue behaviour.
bool test_mp0500_on_busy_drop ()
{
    std::cout << "Testing: on_busy drop discards a busy-lane trigger..."
              << std::endl;

    CSupervisorCore sv;
    const int nav_id = startOnBusyRun(sv, "lo", "drop");
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);

    // while ACTIVATING: lo drops, hi (queue default) still keeps
    std::vector<SvCommand> cmds = sv.onEvent("ev.lo", Json::object(), "", 100);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds,
                "trigger ev.lo for lo dropped (on_busy drop)"));
    ASSERT_FALSE(hasJournalContaining(cmds, "for lo kept"));

    cmds = sv.onEvent("ev.hi", Json::object(), "", 110);
    ASSERT_TRUE(hasJournalContaining(cmds, "for hi kept (activation in progress)"));

    // the kept hi wins the lane on the activation result; the dropped
    // lo trigger leaves no trace in the drain
    cmds = sv.onNavResult(nav_id, true, "", 300);
    ASSERT_TRUE(hasJournalContaining(cmds, "preempted main"));
    ASSERT_TRUE(hasJournalContaining(cmds, "by hi"));
    ASSERT_FALSE(hasJournalContaining(cmds, "ev.lo"));

    const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);
    cmds = sv.onNavResult(go->nav_id, true, "", 400);
    ASSERT_TRUE(hasJournalContaining(cmds, "mission hi active"));
    ASSERT_EQ(sv.activeMissionId(), "hi");

    // the priority-keep path drops it too: lo (5) does not outrank the
    // active hi (20), and on_busy drop refuses the keep
    cmds = sv.onEvent("ev.lo", Json::object(), "", 500);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds,
                "trigger ev.lo for lo dropped (on_busy drop)"));
    ASSERT_FALSE(hasJournalContaining(cmds, "for lo kept"));

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0500: on_busy 'replace' - while the lane is busy only the newest
// kept trigger for the mission survives; the older detection's envelope
// id is superseded and the newer one is what runs.
bool test_mp0500_on_busy_replace ()
{
    std::cout << "Testing: on_busy replace keeps only the newest trigger..."
              << std::endl;

    CSupervisorCore sv;
    const int nav_id = startOnBusyRun(sv, "hi", "replace");
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);

    SvEventMeta m1;  m1.id = "env-1";
    SvEventMeta m2;  m2.id = "env-2";

    std::vector<SvCommand> cmds =
        sv.onEvent("ev.hi", Json::object(), "", 100, m1);
    ASSERT_TRUE(hasJournalContaining(cmds, "kept (activation in progress)"));

    // the second detection of the same mission replaces the first
    cmds = sv.onEvent("ev.hi", Json::object(), "", 110, m2);
    ASSERT_TRUE(hasJournalContaining(cmds,
                "replaced kept trigger ev.hi for hi (on_busy replace)"));
    ASSERT_TRUE(hasJournalContaining(cmds, "kept (activation in progress)"));

    // main's goto lands -> the drain re-evaluates the single kept entry:
    // hi wins and the firing envelope is env-2, never env-1
    cmds = sv.onNavResult(nav_id, true, "", 300);
    ASSERT_TRUE(hasJournalContaining(cmds, "preempted main"));
    ASSERT_TRUE(hasJournalContaining(cmds, "by hi"));
    int n_env1 = 0, n_env2 = 0;
    for (const SvCommand& c : cmds)
    {
        if (c.kind != SvCmdKind::JOURNAL) continue;
        if (c.text.find("env-1") != std::string::npos) ++n_env1;
        if (c.text.find("env-2") != std::string::npos) ++n_env2;
    }
    ASSERT_EQ(n_env1, 0);
    ASSERT_TRUE(n_env2 > 0);

    const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);
    ASSERT_EQ(go->seq, 11);                  // hi's segment start
    cmds = sv.onNavResult(go->nav_id, true, "", 400);
    ASSERT_TRUE(hasJournalContaining(cmds, "mission hi active"));
    ASSERT_EQ(sv.activeMissionId(), "hi");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p207_contingency_clears_stack ()
{
    std::cout << "Testing: preempting mission ends in contingency -> stack cleared..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);

    const std::vector<SvCommand> pc = sv.onEvent("ev.hi", Json::object(), "", 300);
    ASSERT_EQ(countKind(pc, SvCmdKind::NAV_GOTO), 1);
    confirmGoto(sv, pc, 11, 340);
    ASSERT_EQ(sv.activeMissionId(), "hi");
    ASSERT_EQ(sv.stack().size(), 1u);

    // the FC reports hi's end.contingency -> contingency, stack dropped
    const std::vector<SvCommand> cmds = sv.onFcCurrent(14, 400);
    ASSERT_TRUE(hasJournalContaining(cmds, "mission hi ended in end.contingency"));
    ASSERT_TRUE(hasJournalContaining(cmds, "preemption stack cleared"));
    ASSERT_TRUE(sv.missionState() == SvMissionState::CONTINGENCY);
    ASSERT_TRUE(sv.stack().empty());

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p207_stack_overflow ()
{
    std::cout << "Testing: 9 nested preemptions -> FAULT..." << std::endl;

    // generated package: main (op.start, p0) + e1..e9 (ev_i, prio i),
    // each mission a single nav.wp so preemption keeps chaining
    Json j;
    j["schema"] = "de.package/2"; j["op"] = "ovf"; j["role"] = "solo";
    j["vehicle"] = {{"type", "copter"}};
    j["requires"] = Json::array();
    j["fc_items"] = Json::array();
    j["manifest"] = Json::array();
    j["missions"] = Json::object();
    j["events"] = Json::object();
    j["handlers"] = Json::object();
    j["hash"] = "sha256:0000";

    auto addMission = [&](const std::string& id, const std::string& trig,
                          const std::string& ev, const int prio, const int seq)
    {
        j["fc_items"].push_back({{"c",16},{"ft",3},
                                 {"mv",{0,5,0,0,10.0+seq,20.0+seq,50}}});
        j["manifest"].push_back({{"seq",seq},{"mission",id},
                                 {"step","w"},{"kind","nav.wp"}});
        Json t = {{"type", trig}};
        if (!ev.empty()) t["event"] = ev;
        j["missions"][id] = {{"trigger", t}, {"priority", prio},
                             {"segment", {{"start",seq},{"end",seq}}},
                             {"end_state","hold"},
                             {"end_backstop",{{"timeout",300},{"then","rtl"}}}};
        if (!ev.empty()) j["events"][ev] = Json::object();
    };
    addMission("main", "op.start", "", 0, 1);
    for (int i = 1; i <= 9; ++i)
        addMission("e" + std::to_string(i), "event",
                   "ev" + std::to_string(i), i, i + 1);

    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(j));
    std::vector<SvCommand> cmds = sv.onStart("run-1", 0);
    int nav_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
    sv.onNavResult(nav_id, true, "", 10);
    sv.onFcCurrent(1, 20);

    // e1..e8 preempt in turn - the stack holds main + e1..e7 = 8 frames
    for (int i = 1; i <= 8; ++i)
    {
        cmds = sv.onEvent("ev" + std::to_string(i), Json::object(), "", 30 + i);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        ASSERT_EQ(sv.activeMissionId(), "e" + std::to_string(i));
        sv.onNavResult(sv.pendingNavId(), true, "", 40 + i);
        sv.onFcCurrent(i + 1, 50 + i);
        ASSERT_EQ(sv.stack().size(), (size_t) i);
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    }

    // the 9th nested preemption exceeds the stack -> FAULT, no FC command
    cmds = sv.onEvent("ev9", Json::object(), "", 100);
    ASSERT_TRUE(sv.engineState() == SvEngineState::FAULT);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(sv.lastError().find("stack overflow") != std::string::npos);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p207_paused_queue ()
{
    std::cout << "Testing: paused trigger queue drains FIFO on resume..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);

    sv.onPause();
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);

    // events still latch while paused; trigger candidates queue up
    std::vector<SvCommand> cmds = sv.onEvent("ev.lo", Json::object(), "", 300);
    ASSERT_TRUE(sv.isLatched("ev.lo"));
    ASSERT_TRUE(hasJournalContaining(cmds, "queued while paused"));
    cmds = sv.onEvent("ev.hi", Json::object(), "", 310);
    ASSERT_TRUE(hasJournalContaining(cmds, "queued while paused"));
    cmds = sv.onEvent("random", Json::object(), "", 320);
    ASSERT_TRUE(sv.isLatched("random"));                          // latched
    ASSERT_FALSE(hasJournalContaining(cmds, "queued"));           // not queued

    // resume drains the queue in order: lo kept (5<=10), hi preempts
    sv.onFcMode("auto", true, true, 390);
    cmds = sv.onResume(400);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    int first_suppress = -1, first_activate = -1, idx = 0;
    for (const SvCommand& c : cmds)
    {
        if (c.kind == SvCmdKind::JOURNAL)
        {
            if (first_suppress < 0 &&
                c.text.find("for lo kept") != std::string::npos)
                first_suppress = idx;
            if (first_activate < 0 &&
                c.text.find("activating mission hi") != std::string::npos)
                first_activate = idx;
        }
        ++idx;
    }
    ASSERT_TRUE(first_suppress >= 0);
    ASSERT_TRUE(first_activate > first_suppress);
    ASSERT_EQ(sv.activeMissionId(), "hi");
    ASSERT_EQ(sv.stack()[0].mission, "main");

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0440 (D13): the paused trigger queue rides the run file - a
// de_comm restart mid-pause restores PAUSED plus the queued rows, and
// the resume replay drains them in order
bool test_p440_paused_queue_persists ()
{
    std::cout << "Testing: D13 paused trigger queue persists..." << std::endl;

    CSupervisorCore live;
    const int nav_id = startP207RunAndGetNavId(live);
    live.onNavResult(nav_id, true, "", 0);
    live.onFcCurrent(1, 100);
    live.onFcCurrent(2, 200);

    live.onPause();
    ASSERT_TRUE(live.engineState() == SvEngineState::PAUSED);

    // two trigger events queue while PAUSED
    std::vector<SvCommand> cmds =
        live.onEvent("ev.lo", Json::object(), "", 300);
    ASSERT_TRUE(hasJournalContaining(cmds, "queued while paused"));
    cmds = live.onEvent("ev.hi", Json::object(), "", 310);
    ASSERT_TRUE(hasJournalContaining(cmds, "queued while paused"));

    const Json_de saved = live.serializeRunState(nullptr, 1700000000);
    ASSERT_TRUE(saved.contains("paused_q"));
    ASSERT_EQ(saved["paused_q"].size(), 2u);
    ASSERT_EQ(saved["paused_q"][0]["n"], "ev.lo");
    ASSERT_EQ(saved["paused_q"][1]["n"], "ev.hi");

    // the restart: a fresh core restores PAUSED + the queue
    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_P207)));
    cmds = sv.onRestoreRun(saved, "auto", true, true, 2, "", 400);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);

    // resume replays the two rows in order: lo kept, hi preempts
    sv.onFcMode("auto", true, true, 490);
    cmds = sv.onResume(500);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    int first_suppress = -1, first_activate = -1, idx = 0;
    for (const SvCommand& c : cmds)
    {
        if (c.kind == SvCmdKind::JOURNAL)
        {
            if (first_suppress < 0 &&
                c.text.find("for lo kept") != std::string::npos)
                first_suppress = idx;
            if (first_activate < 0 &&
                c.text.find("activating mission hi") != std::string::npos)
                first_activate = idx;
        }
        ++idx;
    }
    ASSERT_TRUE(first_suppress >= 0);         // ev.lo replayed first
    ASSERT_TRUE(first_activate > first_suppress);
    ASSERT_EQ(sv.activeMissionId(), "hi");
    ASSERT_EQ(sv.stack()[0].mission, "main");

    // a malformed row degrades to an empty queue, not a crash
    Json_de bad = saved;
    bad["paused_q"] = Json::array({42, Json{{"n", ""}},
                                   Json{{"n", "ev.lo"}}});
    CSupervisorCore sv2;
    sv2.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_P207)));
    sv2.onRestoreRun(bad, "auto", true, true, 2, "", 400);
    ASSERT_TRUE(sv2.engineState() == SvEngineState::PAUSED);
    sv2.onFcMode("auto", true, true, 590);
    cmds = sv2.onResume(600);
    ASSERT_TRUE(hasJournalContaining(cmds, "for lo kept"));
    ASSERT_FALSE(hasJournalContaining(cmds, "activating mission hi"));

    std::cout << "passed" << std::endl;
    return true;
}


// D11a: the paused queue keeps its fixed bound - the 17th+ matching
// event is not queued, and the drain replays exactly the kept rows.
bool test_d11a_paused_queue_overflow ()
{
    std::cout << "Testing: D11a paused queue keeps its bound..."
              << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);

    sv.onPause();
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);

    int queued = 0;
    for (int i = 0; i < 20; ++i)
    {
        SvEventMeta meta;
        meta.id = "e-q" + std::to_string(i);
        std::vector<SvCommand> c =
            sv.onEvent("ev.lo", Json::object(), "", 300 + i, meta);
        for (const SvCommand& j : c)
            if (j.kind == SvCmdKind::JOURNAL &&
                j.text.find("queued while paused") != std::string::npos)
                ++queued;
    }
    ASSERT_EQ(queued, 16);                     // SV_PAUSED_QUEUE_MAX

    sv.onFcMode("auto", true, true, 2390);
    const std::vector<SvCommand> cmds = sv.onResume(2400);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    int replays = 0;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::JOURNAL &&
            c.text.find("trigger ev.lo") != std::string::npos)
            ++replays;
    ASSERT_EQ(replays, 16);                    // every kept row replays

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p207_manual_activate ()
{
    std::cout << "Testing: manual activation follows the priority rules..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);

    // lower priority than active -> kept for the next free lane (D11b)
    std::vector<SvCommand> cmds = sv.onActivateMission("lo", 300);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds, "kept"));

    // unknown mission -> error
    ASSERT_EQ(countKind(sv.onActivateMission("ghost", 310), SvCmdKind::ERROR_CMD), 1);

    // the manual-only mission preempts main (30 > 10)
    cmds = sv.onActivateMission("man", 400);
    ASSERT_TRUE(hasJournalContaining(cmds, "activating mission man"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) ASSERT_EQ(c.seq, 31);
    ASSERT_EQ(sv.activeMissionId(), "man");
    ASSERT_EQ(sv.stack()[0].mission, "main");

    // activating the already-active mission is suppressed, not re-run
    cmds = sv.onActivateMission("man", 500);
    ASSERT_TRUE(hasJournalContaining(cmds, "suppressed (already active)"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ P2-08

// the rebasing layer: fc <-> pkg seq translation + the goto/upload_start
// decision (sv_supervisor executes whatever plan these produce)
static bool test_p208_paging_helpers ()
{
    std::cout << "test: P2-08 paging helpers ... " << std::flush;
    const SvPackage pkg = svPackageFromJson(Json::parse(TEST_PACKAGE_P207));

    // svPagedStartMission prefers the op.start mission (main [1,10])
    const SvMission* m = svPagedStartMission(pkg);
    ASSERT_TRUE(m != nullptr);
    ASSERT_EQ(m->id, "main");

    const SvLoadedSegment main_seg = svSegmentFor(*m);
    ASSERT_TRUE(main_seg.valid);
    ASSERT_EQ(main_seg.offset, 0);
    ASSERT_EQ(main_seg.start, 1);
    ASSERT_EQ(main_seg.end, 10);
    ASSERT_EQ(main_seg.count, 10);

    // no loaded segment -> identity, both directions
    const SvLoadedSegment none;
    ASSERT_EQ(svFcSeqToPkgSeq(7, none), 7);
    ASSERT_EQ(svFcSeqToPkgSeq(0, none), 0);
    SvNavPlan plan = svNavPlanForSeq(pkg, false, none, 13);
    ASSERT_FALSE(plan.upload);
    ASSERT_EQ(plan.fc_seq, 13);

    // "hi" [11,15] loaded: fc 1..5 <-> pkg 11..15 (offset 10)
    const SvLoadedSegment hi_seg = svSegmentFor(pkg.missions.at("hi"));
    ASSERT_EQ(hi_seg.offset, 10);
    ASSERT_EQ(svFcSeqToPkgSeq(1, hi_seg), 11);
    ASSERT_EQ(svFcSeqToPkgSeq(5, hi_seg), 15);
    ASSERT_EQ(svFcSeqToPkgSeq(6, hi_seg), -1);    // outside -> desync bug
    ASSERT_EQ(svFcSeqToPkgSeq(0, hi_seg), 0);     // home/reset passes through

    // paged, in-segment target -> rebased goto
    plan = svNavPlanForSeq(pkg, true, hi_seg, 14);
    ASSERT_FALSE(plan.upload);
    ASSERT_EQ(plan.fc_seq, 4);

    // paged, out-of-segment target -> upload_start of the owning segment,
    // start rebased (pkg 27 = lo [26,30] -> fc 2)
    plan = svNavPlanForSeq(pkg, true, hi_seg, 27);
    ASSERT_TRUE(plan.upload);
    ASSERT_TRUE(plan.mission != nullptr);
    ASSERT_EQ(plan.mission->id, "lo");
    ASSERT_EQ(plan.fc_seq, 2);

    // same check at a segment boundary (pkg 26 -> fc 1)
    plan = svNavPlanForSeq(pkg, true, hi_seg, 26);
    ASSERT_TRUE(plan.upload);
    ASSERT_EQ(plan.mission->id, "lo");
    ASSERT_EQ(plan.fc_seq, 1);

    // paged, seq outside every segment -> bug marker, no FC command
    plan = svNavPlanForSeq(pkg, true, hi_seg, 36);
    ASSERT_FALSE(plan.upload);
    ASSERT_EQ(plan.fc_seq, -1);

    std::cout << "passed" << std::endl;
    return true;
}


// paged mode widens the activation deadline to cover the adapter's 20 s
// upload_start budget (the in-layout deadline is 5 s)
static bool test_p208_paged_activation_budget ()
{
    std::cout << "test: P2-08 paged activation budget ... " << std::flush;
    CSupervisorCore sv;
    sv.setPagedUploads(true);
    const int nav_id = startP207RunAndGetNavId(sv);
    ASSERT_TRUE(nav_id > 0);

    // 6 s in: an in-layout activation would already be FAULT; paged waits
    std::vector<SvCommand> cmds = sv.onTick(1000 + 6000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    // past 25 s the paged deadline faults
    cmds = sv.onTick(1000 + 26000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::FAULT);
    ASSERT_TRUE(hasJournalContaining(cmds, "activation timeout"));

    std::cout << "passed" << std::endl;
    return true;
}


// adapter/supervisor desync (fc seq outside the loaded segment) -> FAULT
static bool test_p208_adapter_desync_fault ()
{
    std::cout << "test: P2-08 adapter desync fault ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAndGetNavId(sv);
    std::vector<SvCommand> cmds =
        sv.onAdapterFault("fc seq 99 outside loaded segment main");
    ASSERT_TRUE(sv.engineState() == SvEngineState::FAULT);
    ASSERT_TRUE(hasJournalContaining(cmds, "outside loaded segment"));

    std::cout << "passed" << std::endl;
    return true;
}


// regression: m_segments holds pointers into the missions map - a copied
// package must rebuild its indexes or missionOfSeq goes dangling (this is
// exactly what the core does with m_package = pkg)
static bool test_p208_package_copy_indexes ()
{
    std::cout << "test: P2-08 package copy keeps indexes ... " << std::flush;
    SvPackage copy;
    {
        SvPackage pkg = svPackageFromJson(Json::parse(TEST_PACKAGE_P207));
        copy = pkg;
    }   // pkg dies here - the copy's indexes must point at its own map

    const SvMission* m = copy.missionOfSeq(13);
    ASSERT_TRUE(m != nullptr);
    ASSERT_EQ(m->id, "hi");
    const SvMission* l = copy.missionOfSeq(28);
    ASSERT_TRUE(l != nullptr);
    ASSERT_EQ(l->id, "lo");
    ASSERT_TRUE(copy.missionOfSeq(99) == nullptr);

    std::cout << "passed" << std::endl;
    return true;
}


// ==================================================================== P2-09

static const SvCommand* findCmd (const std::vector<SvCommand>& cmds,
                                 const SvCmdKind k)
{
    for (const SvCommand& c : cmds) if (c.kind == k) return &c;
    return nullptr;
}

// a running package on "main" at the given seq (P2-07 package)
static void startP207RunAtSeq (CSupervisorCore& sv, const int seq)
{
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(seq, 200);
}

// the NAV_GUIDED command carries the wire params + the resume target as
// a PACKAGE seq; svGuidedOnEnd rebases it to an FC seq (paged mode can
// fall back to "rtl" when the resumed segment is not loaded)
static bool test_p209_guided_on_end_translation ()
{
    std::cout << "test: P2-09 guided on_end translation ... " << std::flush;
    const SvPackage pkg = svPackageFromJson(Json::parse(TEST_PACKAGE_P207));
    const SvLoadedSegment main_seg = svSegmentFor(pkg.missions.at("main"));
    const SvLoadedSegment hi_seg   = svSegmentFor(pkg.missions.at("hi"));
    const SvLoadedSegment none;
    std::string note;

    // non-paged: the package seq maps 1:1 to the FC seq
    Json_de oe = svGuidedOnEnd(pkg, false, none, 7, note);
    ASSERT_TRUE(oe.is_object());
    ASSERT_EQ(oe["seq"].get<int>(), 7);

    // paged, resume inside the loaded segment: pkg seqs rebase through
    // the segment offset (main [1,10] offset 0; hi [11,15] offset 10)
    oe = svGuidedOnEnd(pkg, true, main_seg, 7, note);
    ASSERT_TRUE(oe.is_object());
    ASSERT_EQ(oe["seq"].get<int>(), 7);
    oe = svGuidedOnEnd(pkg, true, hi_seg, 12, note);
    ASSERT_TRUE(oe.is_object());
    ASSERT_EQ(oe["seq"].get<int>(), 2);

    // paged, resume target in a segment that is NOT loaded -> rtl
    note.clear();
    oe = svGuidedOnEnd(pkg, true, hi_seg, 7, note);
    ASSERT_TRUE(oe.is_string());
    ASSERT_EQ(oe.get<std::string>(), "rtl");
    ASSERT_TRUE(note.find("not loaded") != std::string::npos);

    // no resume point at all (preempted on a contingency row) -> rtl
    note.clear();
    oe = svGuidedOnEnd(pkg, false, none, -1, note);
    ASSERT_TRUE(oe.is_string());
    ASSERT_EQ(oe.get<std::string>(), "rtl");
    ASSERT_FALSE(note.empty());

    std::cout << "passed" << std::endl;
    return true;
}


// a guided request pushes the active mission like a preemption, swaps
// mis to "guided:<k>" and emits NAV_GUIDED with the resume target
static bool test_p209_guided_request_pushes_stack ()
{
    std::cout << "test: P2-09 guided request pushes the stack ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAtSeq(sv, 5);      // holding at the gate.hold seq 5
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_EQ(sv.activeMissionId(), "main");

    // bad requests are rejected with an error and no FC command
    std::vector<SvCommand> cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"fly","lat":30,"lng":31,"alt":50,"max_s":60})"),
        "op", 300);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"orbit","lat":30,"lng":31,"alt":50,"max_s":60})"),
        "op", 300);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);   // orbit needs r
    cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"goto","lat":30,"lng":31,"alt":50,"max_s":0})"),
        "op", 300);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);   // max_s < 1

    // valid orbit: seq 5 is gate.hold -> resume at approach seq 3
    cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"orbit","lat":30.0,"lng":31.0,"alt":50,
                        "r":30,"max_s":60})"), "operator", 400);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GUIDED), 1);
    const SvCommand* g = findCmd(cmds, SvCmdKind::NAV_GUIDED);
    ASSERT_TRUE(g != nullptr);
    ASSERT_EQ(g->payload["k"].get<std::string>(), "orbit");
    ASSERT_EQ(g->on_end_seq, 3);               // pkg seq of the resume NAV
    ASSERT_EQ(sv.activeMissionId(), "guided:orbit");
    ASSERT_EQ(sv.stack().size(), 1u);
    ASSERT_EQ(sv.stack()[0].mission, "main");
    ASSERT_EQ(sv.stack()[0].resume_seq, 3);
    ASSERT_TRUE(sv.guidedActive());
    ASSERT_TRUE(hasJournalContaining(cmds, "guided orbit requested"));

    // a second guided while one is active is rejected
    cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"goto","lat":1,"lng":2,"alt":3,"max_s":10})"),
        "op", 500);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    // and manual activate is blocked while the FC is in GUIDED
    cmds = sv.onActivateMission("man", 600);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);

    std::cout << "passed" << std::endl;
    return true;
}


// the lease renews at 1 Hz while RUNNING and stops while PAUSED/FAULT
static bool test_p209_guided_lease_renewal ()
{
    std::cout << "test: P2-09 guided lease renewal ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    std::vector<SvCommand> cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"goto","lat":30.0,"lng":31.0,"alt":50,
                        "max_s":60})"), "operator", 300);
    const SvCommand* g = findCmd(cmds, SvCmdKind::NAV_GUIDED);
    ASSERT_TRUE(g != nullptr);
    const int gid = g->nav_id;

    ASSERT_EQ(countKind(sv.onTick(400), SvCmdKind::NAV_GUIDED_LEASE), 0);
    cmds = sv.onTick(1400);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GUIDED_LEASE), 1);
    ASSERT_EQ(findCmd(cmds, SvCmdKind::NAV_GUIDED_LEASE)->nav_id, gid);
    ASSERT_EQ(countKind(sv.onTick(1500), SvCmdKind::NAV_GUIDED_LEASE), 0);
    ASSERT_EQ(countKind(sv.onTick(2500), SvCmdKind::NAV_GUIDED_LEASE), 1);

    // PAUSED stops renewing - de_mavlink ends the behaviour itself
    sv.onPause();
    ASSERT_EQ(countKind(sv.onTick(3600), SvCmdKind::NAV_GUIDED_LEASE), 0);
    ASSERT_EQ(countKind(sv.onTick(4700), SvCmdKind::NAV_GUIDED_LEASE), 0);

    std::cout << "passed" << std::endl;
    return true;
}


// guided ended (on_end seq): the frame pops with NO goto - the FC is
// already in AUTO at the resume seq; only the confirm deadline is armed
static bool test_p209_guided_end_resumes_stack ()
{
    std::cout << "test: P2-09 guided end resumes without a goto ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    std::vector<SvCommand> cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"goto","lat":30.0,"lng":31.0,"alt":50,
                        "max_s":60})"), "operator", 300);
    const int gid = findCmd(cmds, SvCmdKind::NAV_GUIDED)->nav_id;
    sv.onNavResult(gid, true, "", 400);        // behaviour started

    cmds = sv.onGuidedEnded("max", 5000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_EQ(sv.activeMissionId(), "main");
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);
    ASSERT_TRUE(sv.stack().empty());
    ASSERT_FALSE(sv.guidedActive());
    ASSERT_TRUE(hasJournalContaining(cmds, "guided goto ended (max)"));
    ASSERT_TRUE(hasJournalContaining(cmds, "resuming main at seq 2"));

    // the FC reporting current == resume seq confirms the restore
    cmds = sv.onFcCurrent(2, 6000);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_TRUE(hasJournalContaining(cmds, "activation confirmed"));

    std::cout << "passed" << std::endl;
    return true;
}


// an adapter rejection of the guided start unwinds the pushed frame -
// the mission continues as if the request never happened
static bool test_p209_guided_rejection_unwinds ()
{
    std::cout << "test: P2-09 guided rejection unwinds the push ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    std::vector<SvCommand> cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"orbit","lat":30.0,"lng":31.0,"alt":50,
                        "r":30,"max_s":60})"), "operator", 300);
    const int gid = findCmd(cmds, SvCmdKind::NAV_GUIDED)->nav_id;

    cmds = sv.onNavResult(gid, false, "vehicle not flying", 400);
    ASSERT_EQ(sv.activeMissionId(), "main");
    ASSERT_TRUE(sv.stack().empty());
    ASSERT_FALSE(sv.guidedActive());
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_TRUE(hasJournalContaining(cmds, "guided orbit rejected"));

    std::cout << "passed" << std::endl;
    return true;
}


// why:"mode" parks the mission and pauses the run (pilot in control)
static bool test_p209_guided_mode_end_pauses ()
{
    std::cout << "test: P2-09 pilot mode change parks + pauses ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    std::vector<SvCommand> cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"orbit","lat":30.0,"lng":31.0,"alt":50,
                        "r":30,"max_s":60})"), "operator", 300);
    const int gid = findCmd(cmds, SvCmdKind::NAV_GUIDED)->nav_id;
    sv.onNavResult(gid, true, "", 400);

    cmds = sv.onGuidedEnded("mode", 5000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(sv.activeMissionId(), "main");      // frame restored
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_TRUE(sv.stack().empty());
    ASSERT_TRUE(hasJournalContaining(cmds, "guided orbit ended (mode)"));
    ASSERT_TRUE(hasJournalContaining(cmds, "parked"));

    std::cout << "passed" << std::endl;
    return true;
}


// why:"depilot" - the operator switched DE-Pilot (owner of the plan's
// GUIDED flight) to another operation or disabled it: park + pause, and
// no resume into AUTO is expected
static bool test_p209_guided_depilot_end_pauses ()
{
    std::cout << "test: P2-09 DE-Pilot takeover parks + pauses ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    std::vector<SvCommand> cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"orbit","lat":30.0,"lng":31.0,"alt":50,
                        "r":30,"max_s":60})"), "operator", 300);
    const int gid = findCmd(cmds, SvCmdKind::NAV_GUIDED)->nav_id;
    sv.onNavResult(gid, true, "", 400);

    cmds = sv.onGuidedEnded("depilot", 5000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(sv.pauseReason(), "pilot:depilot");
    ASSERT_EQ(sv.activeMissionId(), "main");
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);   // not ACTIVATING
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds, "parked"));

    // DE-Pilot now flies the drone: resume is refused until it is disabled
    sv.onFcMode("guided", true, true, 5100);
    sv.setDePilotActive(true);
    cmds = sv.onResume(5200);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);

    sv.setDePilotActive(false);
    cmds = sv.onResume(5300);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 0);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    std::cout << "passed" << std::endl;
    return true;
}


// start a run with a chosen mission (operator): that mission is activated
// at its segment start and the op.start mission stays idle; an unknown
// mission is rejected without touching the engine
static bool test_start_with_mission ()
{
    std::cout << "test: start with a chosen first mission ... " << std::flush;
    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_P207)));

    std::vector<SvCommand> cmds = sv.onStart("run-x", 1000, "nope");
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    ASSERT_TRUE(sv.engineState() == SvEngineState::READY);

    cmds = sv.onStart("run-1", 1000, "hi");
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);
    ASSERT_EQ(go->seq, 11);                       // hi's segment start, not main's 1
    ASSERT_EQ(sv.activeMissionId(), "hi");
    ASSERT_TRUE(hasJournalContaining(cmds, "started with mission hi"));

    // stop, then a plain start runs op.start (main) again
    sv.onNavResult(go->nav_id, true, "", 1100);
    sv.onStop();
    cmds = sv.onStart("run-2", 2000);
    go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);
    ASSERT_EQ(go->seq, 1);
    ASSERT_EQ(sv.activeMissionId(), "main");

    std::cout << "passed" << std::endl;
    return true;
}


// resume to the seq the FC already sits on: no MISSION_CURRENT change
// comes, the ok goto result itself must confirm (no activation FAULT)
static bool test_resume_at_same_seq_confirms ()
{
    std::cout << "test: resume at the FC's current seq confirms on the goto result ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    sv.onFcMode("loiter", true, true, 1000);           // pilot -> PAUSED
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    sv.onFcMode("guided", true, true, 1100);
    std::vector<SvCommand> cmds = sv.onResume(1200);
    const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);
    ASSERT_EQ(go->seq, 2);
    cmds = sv.onNavResult(go->nav_id, true, "", 1300);  // FC was already at 2
    ASSERT_TRUE(hasJournalContaining(cmds, "activation confirmed"));
    cmds = sv.onTick(1300 + 60000);                     // far past any deadline
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    std::cout << "passed" << std::endl;
    return true;
}


// trigger events fired while a guided behaviour owns the FC are queued
// and evaluated when the mission resumes (same FIFO as PAUSED)
static bool test_p209_guided_events_queue ()
{
    std::cout << "test: P2-09 events queued during guided ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    std::vector<SvCommand> cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"goto","lat":30.0,"lng":31.0,"alt":50,
                        "max_s":60})"), "operator", 300);
    const int gid = findCmd(cmds, SvCmdKind::NAV_GUIDED)->nav_id;
    sv.onNavResult(gid, true, "", 400);

    // hi (prio 20) outranks main but must NOT preempt while guided
    cmds = sv.onEvent("ev.hi", Json::object(), "test", 500);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds, "queued while guided"));
    ASSERT_EQ(sv.activeMissionId(), "guided:goto");

    // guided ends (cmd -> on_end seq): main resumes, the queued trigger
    // is held pending while the resume activates
    cmds = sv.onGuidedEnded("cmd", 600);
    ASSERT_TRUE(hasJournalContaining(cmds, "resuming main at seq 2"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);

    // resume confirmed -> the pending trigger preempts into "hi"
    cmds = sv.onFcCurrent(2, 700);
    ASSERT_TRUE(hasJournalContaining(cmds, "activation confirmed"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_EQ(go->seq, 11);                    // hi's segment start
    ASSERT_EQ(sv.activeMissionId(), "hi");
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);
    cmds = sv.onNavResult(go->nav_id, true, "", 800);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    std::cout << "passed" << std::endl;
    return true;
}


// pause during guided: the lease stops, the adapter ends the behaviour
// on its own and applies on_end (AUTO at the resume seq). The current
// report arrives while PAUSED - the confirm must survive until resume
static bool test_p209_guided_pause_then_end ()
{
    std::cout << "test: P2-09 guided end while PAUSED ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    std::vector<SvCommand> cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"goto","lat":30.0,"lng":31.0,"alt":50,
                        "max_s":60})"), "operator", 300);
    const int gid = findCmd(cmds, SvCmdKind::NAV_GUIDED)->nav_id;
    sv.onNavResult(gid, true, "", 400);

    sv.onPause();
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    // lease renewal stops while paused (adapter will end it in lease_s)
    ASSERT_EQ(countKind(sv.onTick(2000), SvCmdKind::NAV_GUIDED_LEASE), 0);

    // the adapter's lease expires: it applies on_end - AUTO at seq 2 -
    // and reports ended + the FC's current while we are paused
    cmds = sv.onGuidedEnded("lease", 4000);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);
    ASSERT_EQ(sv.activeMissionId(), "main");
    // the current report while PAUSED updates the seq but cannot confirm
    cmds = sv.onFcCurrent(2, 4500);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);
    // the frozen deadline must NOT fault while paused
    cmds = sv.onTick(40000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(countKind(cmds, SvCmdKind::JOURNAL), 0);

    // resume: the FC is already at seq 2 - the activation confirms
    sv.onFcMode("auto", true, true, 40500);
    cmds = sv.onResume(41000);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_TRUE(hasJournalContaining(cmds, "activation confirmed"));
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    std::cout << "passed" << std::endl;
    return true;
}


// paged fallback: the resume mission's segment is not loaded, so the
// IO layer resolved on_end to "rtl" - a guided end parks the mission
// instead of arming a resume verification that can never confirm
static bool test_p209_guided_rtl_fallback_parks ()
{
    std::cout << "test: P2-09 guided rtl fallback parks ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    std::vector<SvCommand> cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"goto","lat":30.0,"lng":31.0,"alt":50,
                        "max_s":60})"), "operator", 300);
    const int gid = findCmd(cmds, SvCmdKind::NAV_GUIDED)->nav_id;
    sv.onNavResult(gid, true, "", 400);
    // execCommands resolved on_end to "rtl" (resume segment not loaded)
    sv.noteGuidedOnEndResolved("rtl");

    cmds = sv.onGuidedEnded("lease", 4000);
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);   // parked, running
    ASSERT_TRUE(sv.stack().empty());
    ASSERT_TRUE(hasJournalContaining(cmds, "parked"));
    // no verification is armed - the tick stays quiet forever
    cmds = sv.onTick(60000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    std::cout << "passed" << std::endl;
    return true;
}


// ================================================================ P2-10
// mode policy, handlers, end_state, FAULT/STOP policy

// load TEST_PACKAGE with extra handlers merged in
static SvPackage loadP210Package (const Json_de& handlers)
{
    Json_de j = Json_de::parse(TEST_PACKAGE);
    j["handlers"] = handlers;
    return svPackageFromJson(j);
}

// expected-mode tracking: our own AUTO transition is fine; a stale
// pre-command mode report inside the window is the in-flight change;
// anything else unexpected pauses the run
static bool test_p210_expected_mode ()
{
    std::cout << "test: P2-10 expected-mode tracking ... " << std::flush;
    CSupervisorCore sv;
    sv.onPackageLoaded(loadTestPackage());
    // pilot is holding in MANUAL before the run starts
    sv.onFcMode("manual", true, true, 900);
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);

    // in-flight report of the pre-command mode - still the transition
    cmds = sv.onFcMode("manual", true, true, 1100);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_TRUE(sv.pauseReason().empty());
    // AUTO reported - the expected mode lands
    cmds = sv.onFcMode("auto", true, true, 1500);
    ASSERT_TRUE(sv.pauseReason().empty());
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    sv.onNavResult(go->nav_id, true, "", 1600);
    sv.onFcCurrent(1, 1700);
    sv.onFcCurrent(2, 1800);

    std::cout << "passed" << std::endl;
    return true;
}


// pilot/GCS override: a non-failsafe unexpected mode pauses with
// pilot:<mode>; the stack is kept; resume needs armed+flying+non-rtl and
// re-navigates to resumeTarget(pause_seq)
static bool test_p210_pilot_override ()
{
    std::cout << "test: P2-10 pilot override pause/resume ... " << std::flush;
    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcMode("auto", true, true, 50);
    sv.onFcCurrent(2, 200);          // nav.wp - resume target is itself

    // pilot flips to LOITER mid-mission
    std::vector<SvCommand> cmds = sv.onFcMode("loiter", true, true, 300);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(sv.pauseReason(), "pilot:loiter");
    ASSERT_EQ(sv.pauseSeq(), 2);
    ASSERT_TRUE(hasJournalContaining(cmds, "unexpected mode loiter"));
    // no FC command - the pilot is in control
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);

    // a trigger event while paused queues (P2-07)
    cmds = sv.onEvent("ev.alert", Json::object(), "", 350);
    ASSERT_TRUE(hasJournalContaining(cmds, "queued while paused"));

    // resume refused: vehicle not yet reported armed+flying post-override
    sv.onFcMode("loiter", false, false, 360);
    cmds = sv.onResume(400);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);

    // armed+flying again -> resume drains the queue first: ev.alert
    // preempts main, and that activation goto supersedes the resume goto
    sv.onFcMode("loiter", true, true, 450);
    cmds = sv.onResume(500);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    const SvCommand* g2 = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(g2 != nullptr);
    ASSERT_EQ(g2->seq, 9);           // alert seg_start, not the seq-2 resume
    ASSERT_TRUE(g2->auto_mode);
    ASSERT_TRUE(hasJournalContaining(cmds, "resumed (was pilot:loiter)"));
    ASSERT_TRUE(hasJournalContaining(cmds, "activating mission alert"));

    std::cout << "passed" << std::endl;
    return true;
}


// FC failsafe: an uncommanded RTL/LAND-class mode lands the run in
// CONTINGENCY, pauses with fc:<mode>, clears the stack and refuses
// resume while still in the failsafe mode
static bool test_p210_fc_failsafe ()
{
    std::cout << "test: P2-10 fc failsafe contingency ... " << std::flush;
    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcMode("auto", true, true, 50);
    sv.onFcCurrent(2, 200);

    // preempt first so the stack has a frame to drop
    std::vector<SvCommand> cmds = sv.onEvent("ev.alert", Json::object(), "", 250);
    const SvCommand* g = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(g != nullptr);
    sv.onNavResult(g->nav_id, true, "", 300);
    ASSERT_EQ(sv.stack().size(), 1u);

    // the FC itself goes RTL (failsafe) while alert is ACTIVATING/ACTIVE
    cmds = sv.onFcMode("rtl", true, true, 400);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(sv.pauseReason(), "fc:rtl");
    ASSERT_TRUE(sv.missionState() == SvMissionState::CONTINGENCY);
    ASSERT_TRUE(sv.stack().empty());    // contingency drops the stack
    ASSERT_TRUE(hasJournalContaining(cmds, "unexpected fc mode rtl"));

    // resume refused while the vehicle still reports RTL
    cmds = sv.onResume(500);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);

    // pilot recovers to LOITER armed+flying -> resume re-navigates:
    // pause_seq was the alert activation target (seq 9)
    sv.onFcMode("loiter", true, true, 600);
    cmds = sv.onResume(700);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    const SvCommand* rg = nullptr;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) rg = &c;
    ASSERT_TRUE(rg != nullptr);
    ASSERT_EQ(rg->seq, 9);

    std::cout << "passed" << std::endl;
    return true;
}


// pause {hold:true} is the only pause that commands a mode (LOITER);
// a plain operator pause sends nothing
static bool test_p210_pause_hold_mode ()
{
    std::cout << "test: P2-10 pause hold:true -> NavMode loiter ... " << std::flush;
    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcMode("auto", true, true, 50);

    std::vector<SvCommand> cmds = sv.onPause(false);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);

    sv.onFcMode("auto", true, true, 100);
    sv.onResume(200);

    cmds = sv.onPause(true);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_TRUE(sv.pauseHoldSent());
    const SvCommand* mc = findCmd(cmds, SvCmdKind::NAV_MODE);
    ASSERT_TRUE(mc != nullptr);
    ASSERT_EQ(mc->name, "loiter");
    ASSERT_TRUE(mc->nav_id > 0);

    // the adapter reports the mode applied -> result journal, no pause
    cmds = sv.onNavResult(mc->nav_id, true, "", 300);
    ASSERT_TRUE(hasJournalContaining(cmds, "NavMode confirmed"));
    // the hold report is hold-class - the flag stays (the GCS Hold
    // stays pressed)
    sv.onFcMode("guided", true, true, 310);
    ASSERT_TRUE(sv.pauseHoldSent());
    // a mode leaving the hold class breaks it
    sv.onFcMode("stabilize", true, true, 320);
    ASSERT_TRUE(!sv.pauseHoldSent());

    std::cout << "passed" << std::endl;
    return true;
}


// a bare operator pause can still be upgraded to a vehicle hold while
// PAUSED (pause{hold:true} -> NavMode loiter, run stays PAUSED on
// "operator"); pilot/fc/handler pauses never get an FC command, and a
// repeated bare pause is refused
static bool test_p210_paused_hold_upgrade ()
{
    std::cout << "test: PAUSED + pause{hold:true} -> NavMode loiter ... " << std::flush;

    // operator pause -> hold upgrade
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);

        std::vector<SvCommand> cmds = sv.onPause(false);
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);

        // a repeated bare pause is still refused
        cmds = sv.onPause(false);
        ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);

        cmds = sv.onPause(true);
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        ASSERT_EQ(sv.pauseReason(), "operator");
        ASSERT_TRUE(sv.pauseHoldSent());
        const SvCommand* mc = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(mc != nullptr);
        ASSERT_EQ(mc->name, "loiter");
        ASSERT_TRUE(mc->nav_id > 0);

        cmds = sv.onNavResult(mc->nav_id, true, "", 300);
        ASSERT_TRUE(hasJournalContaining(cmds, "NavMode confirmed"));

        // the hold-class report keeps the flag; a repeat is then
        // idempotent - no second NavMode, no error
        sv.onFcMode("guided", true, true, 310);
        ASSERT_TRUE(sv.pauseHoldSent());
        cmds = sv.onPause(true);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "already holding"));
    }

    // pilot-override pause -> refused (the pilot owns the vehicle)
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);
        sv.onFcMode("loiter", true, true, 60);   // uncommanded -> pilot:loiter
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        ASSERT_EQ(sv.pauseReason(), "pilot:loiter");

        std::vector<SvCommand> cmds = sv.onPause(true);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
        ASSERT_EQ(sv.pauseReason(), "pilot:loiter");
    }

    // handler pause -> refused (the handler already commanded the FC)
    {
        CSupervisorCore sv;
        SvPackage pkg = loadP210Package(Json_de{{"battery_low", "rtl"}});
        sv.onPackageLoaded(pkg);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);
        sv.setBatteryLowPct(25);
        sv.onHealth(10, 3, 1000);
        cmds = sv.onHealth(10, 3, 6100);
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        ASSERT_EQ(sv.pauseReason(), "handler:battery_low");

        cmds = sv.onPause(true);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_EQ(sv.pauseReason(), "handler:battery_low");
    }

    // MP-0265 review: "operator" is stale while PAUSED - a hold must not
    // pull the vehicle out of an FC failsafe it entered after the pause
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);

        sv.onPause(false);
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        // while PAUSED the mode is only recorded - the reason stays
        // "operator" even across a failsafe
        sv.onFcMode("rtl", true, true, 60);
        ASSERT_EQ(sv.pauseReason(), "operator");

        std::vector<SvCommand> cmds = sv.onPause(true);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    }

    // ...nor seize the vehicle from the pilot (mode changed since pause)
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);

        sv.onPause(false);
        sv.onFcMode("loiter", true, true, 60);   // pilot took over
        ASSERT_EQ(sv.pauseReason(), "operator");

        std::vector<SvCommand> cmds = sv.onPause(true);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    }

    // ...even when the mode came back to the pause-time one - a round
    // trip auto->guided->auto still means someone commanded the FC
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);

        sv.onPause(false);
        sv.onFcMode("guided", true, true, 60);
        sv.onFcMode("auto", true, true, 70);     // back at "auto"

        std::vector<SvCommand> cmds = sv.onPause(true);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    }

    // ...nor command a vehicle that landed/disarmed since the pause
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);

        sv.onPause(false);
        sv.onFcMode("auto", false, false, 60);   // disarmed, on ground
        ASSERT_EQ(sv.pauseReason(), "operator");

        std::vector<SvCommand> cmds = sv.onPause(true);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    }

    // ...nor override DE-Pilot flying the drone
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);

        sv.onPause(false);
        sv.setDePilotActive(true);

        std::vector<SvCommand> cmds = sv.onPause(true);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
        sv.setDePilotActive(false);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// battery_low handler: <= sv_battery_low_pct for 5 s fires once per run;
// "continue" is journal-only; "rtl" sends NavMode rtl + PAUSED
static bool test_p210_battery_low ()
{
    std::cout << "test: P2-10 battery_low handler ... " << std::flush;

    // continue policy: journal only, engine stays RUNNING
    {
        CSupervisorCore sv;
        SvPackage pkg = loadP210Package(Json_de{{"battery_low", "continue"}});
        sv.onPackageLoaded(pkg);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);
        sv.onHealth(10, 3, 1000);
        cmds = sv.onHealth(10, 3, 6100);          // 5.1 s under threshold
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
        ASSERT_TRUE(hasJournalContaining(cmds, "battery_low"));
    }

    // rtl policy: NavMode rtl + PAUSED handler:battery_low, fires once
    {
        CSupervisorCore sv;
        SvPackage pkg = loadP210Package(Json_de{{"battery_low", "rtl"}});
        sv.onPackageLoaded(pkg);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);
        sv.setBatteryLowPct(25);

        // under threshold - the 5 s debounce runs
        cmds = sv.onHealth(20, 3, 1000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        cmds = sv.onHealth(10, 3, 5500);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);   // 4.5 s
        cmds = sv.onHealth(10, 3, 6100);                     // 5.1 s -> fires
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        ASSERT_EQ(sv.pauseReason(), "handler:battery_low");
        const SvCommand* mc = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(mc != nullptr);
        ASSERT_EQ(mc->name, "rtl");

        // fires once - further low reports while paused do nothing anyway
        sv.onFcMode("auto", true, true, 6200);
        sv.onResume(6300);
        cmds = sv.onHealth(10, 3, 12000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    }

    // recovery above the threshold resets the debounce
    {
        CSupervisorCore sv;
        SvPackage pkg = loadP210Package(Json_de{{"battery_low", "rtl"}});
        sv.onPackageLoaded(pkg);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);
        sv.onHealth(10, 3, 1000);
        sv.onHealth(10, 3, 4000);
        cmds = sv.onHealth(80, 3, 4500);          // recovered - timer resets
        cmds = sv.onHealth(10, 3, 4600);          // new low period
        cmds = sv.onHealth(10, 3, 9500);          // only 4.9 s into it
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// comm_lost handler: comm line offline longer than sv_comm_lost_s fires
// once; reconnecting resets the timer
static bool test_p210_comm_lost ()
{
    std::cout << "test: P2-10 comm_lost handler ... " << std::flush;
    CSupervisorCore sv;
    SvPackage pkg = loadP210Package(Json_de{{"comm_lost", "rtl"}});
    sv.onPackageLoaded(pkg);
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id, true, "", 0);
    sv.onFcMode("auto", true, true, 50);
    sv.onFcCurrent(1, 100);          // confirms activation - no deadline
    sv.setCommLostS(10);

    cmds = sv.onCommLine(false, 2000);
    ASSERT_TRUE(hasJournalContaining(cmds, "comm line offline"));
    // 9 s offline - under the threshold
    cmds = sv.onTick(10900);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
    // reconnect clears the timer
    sv.onCommLine(true, 11000);
    cmds = sv.onTick(11500);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
    // a fresh outage runs its own 10 s
    sv.onCommLine(false, 12000);
    cmds = sv.onTick(21500);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
    cmds = sv.onTick(22100);
    const SvCommand* mc = findCmd(cmds, SvCmdKind::NAV_MODE);
    ASSERT_TRUE(mc != nullptr);
    ASSERT_EQ(mc->name, "rtl");
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(sv.pauseReason(), "handler:comm_lost");

    std::cout << "passed" << std::endl;
    return true;
}


// geofence handler: a DE fence hit applies the package policy once
static bool test_p210_geofence ()
{
    std::cout << "test: P2-10 geofence handler ... " << std::flush;
    CSupervisorCore sv;
    SvPackage pkg = loadP210Package(Json_de{{"geofence", "land"}});
    sv.onPackageLoaded(pkg);
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id, true, "", 0);
    sv.onFcMode("auto", true, true, 50);

    cmds = sv.onGeofenceHit(2000);
    const SvCommand* mc = findCmd(cmds, SvCmdKind::NAV_MODE);
    ASSERT_TRUE(mc != nullptr);
    ASSERT_EQ(mc->name, "land");
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(sv.pauseReason(), "handler:geofence");

    // a second hit does not re-fire the handler
    cmds = sv.onGeofenceHit(3000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);

    std::cout << "passed" << std::endl;
    return true;
}


// end_state: a mission completing with an empty stack applies its
// end_state (rtl/land -> NavMode, hold -> nothing); with a non-empty
// stack the pop wins and no end_state command is sent
static bool test_p210_end_state ()
{
    std::cout << "test: P2-10 mission end_state ... " << std::flush;

    // alert has end_state "land" - completing it alone sends NavMode land
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadTestPackage());
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);
        // finish main first (end_state hold -> no command, stack empty)
        sv.onEvent("drop.ready", Json::object(), "", 100);
        sv.onFcCurrent(1, 150);
        cmds = sv.onFcCurrent(3, 160);   // gate releases (event latched)
        const SvCommand* rel = findCmd(cmds, SvCmdKind::NAV_GOTO);
        ASSERT_TRUE(rel != nullptr);
        sv.onNavResult(rel->nav_id, true, "", 170);
        sv.onFcCurrent(5, 200);
        cmds = sv.onFcCurrent(6, 300);   // end.hold -> main completes
        const SvCommand* hold_cmd = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(hold_cmd != nullptr);            // "hold" -> NavMode loiter
        ASSERT_EQ(hold_cmd->name, "loiter");
        ASSERT_TRUE(sv.activeMissionId().empty());

        // activate alert by event, fly it to its end.hold
        cmds = sv.onEvent("ev.alert", Json::object(), "", 400);
        const SvCommand* g = findCmd(cmds, SvCmdKind::NAV_GOTO);
        ASSERT_TRUE(g != nullptr);
        ASSERT_EQ(g->seq, 9);
        sv.onNavResult(g->nav_id, true, "", 500);
        sv.onFcCurrent(9, 600);
        cmds = sv.onFcCurrent(10, 700);  // alert end.hold -> completes
        const SvCommand* mc = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(mc != nullptr);
        ASSERT_EQ(mc->name, "land");
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING); // waits disarm
        ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    }

    // a completed mission with a non-empty stack pops instead - the
    // completed mission's end_state does not fire
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadTestPackage());
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);
        sv.onFcCurrent(2, 100);
        // alert preempts main -> stack [main]
        cmds = sv.onEvent("ev.alert", Json::object(), "", 150);
        const SvCommand* g = findCmd(cmds, SvCmdKind::NAV_GOTO);
        sv.onNavResult(g->nav_id, true, "", 200);
        sv.onFcCurrent(9, 300);
        cmds = sv.onFcCurrent(10, 400);   // alert ends; stack non-empty
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);   // no land
        const SvCommand* rg = findCmd(cmds, SvCmdKind::NAV_GOTO);
        ASSERT_TRUE(rg != nullptr);       // pops: resume goto to main
        ASSERT_EQ(rg->seq, 2);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// DE-0107: a rover reports HOLD as "brake". After a mission completes
// with end_state "hold" that report is expected, not a failsafe; a
// brake report with no hold behind it still goes to CONTINGENCY.
static bool test_de0107_end_state_hold_brake ()
{
    std::cout << "test: DE-0107 end_state hold accepts brake ... " << std::flush;

    // main has end_state "hold": completing it must not treat a later
    // "brake" report as a failsafe
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadTestPackage());
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);
        sv.onEvent("drop.ready", Json::object(), "", 100);
        sv.onFcCurrent(1, 150);
        cmds = sv.onFcCurrent(3, 160);   // gate releases (event latched)
        const SvCommand* rel = findCmd(cmds, SvCmdKind::NAV_GOTO);
        ASSERT_TRUE(rel != nullptr);
        sv.onNavResult(rel->nav_id, true, "", 170);
        sv.onFcCurrent(5, 200);
        cmds = sv.onFcCurrent(6, 300);   // end.hold -> main completes
        ASSERT_TRUE(sv.activeMissionId().empty());
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
        // the end_state hold commands the adapter's hold mode
        const SvCommand* hold_cmd = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(hold_cmd != nullptr);
        ASSERT_EQ(hold_cmd->name, "loiter");

        cmds = sv.onFcMode("brake", true, false, 400);   // rover HOLD
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
        ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
        ASSERT_FALSE(hasJournalContaining(cmds, "failsafe"));
        ASSERT_FALSE(hasJournalContaining(cmds, "CONTINGENCY"));
    }

    // a "brake" report with no hold behind it is still a failsafe
    {
        CSupervisorCore sv;
        const int nav_id = startRunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcMode("auto", true, true, 50);
        sv.onFcCurrent(2, 200);
        std::vector<SvCommand> cmds = sv.onFcMode("brake", true, true, 300);
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        ASSERT_EQ(sv.pauseReason(), "fc:brake");
        ASSERT_TRUE(sv.missionState() == SvMissionState::CONTINGENCY);
        ASSERT_TRUE(hasJournalContaining(cmds, "unexpected fc mode brake"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// FC RTL during a guided behaviour: CONTINGENCY + pause, the stack
// (holding the preempted mission's frame) is cleared - spec table row
static bool test_p210_rtl_during_guided ()
{
    std::cout << "test: P2-10 RTL during guided ... " << std::flush;
    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    sv.onFcMode("auto", true, true, 250);
    std::vector<SvCommand> cmds = sv.onGuidedRequest(
        Json::parse(R"({"k":"goto","lat":30.0,"lng":31.0,"alt":50,
                        "max_s":60})"), "operator", 300);
    const int gid = findCmd(cmds, SvCmdKind::NAV_GUIDED)->nav_id;
    sv.onNavResult(gid, true, "", 400);
    // the FC reports GUIDED - our commanded mode, no reaction
    cmds = sv.onFcMode("guided", true, true, 500);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    // an FC failsafe mid-behaviour: RTL is never expected here
    cmds = sv.onFcMode("rtl", true, true, 600);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(sv.pauseReason(), "fc:rtl");
    ASSERT_TRUE(sv.missionState() == SvMissionState::CONTINGENCY);
    ASSERT_TRUE(sv.stack().empty());
    // the lease stops - the adapter ends the behaviour on its own
    ASSERT_EQ(countKind(sv.onTick(3000), SvCmdKind::NAV_GUIDED_LEASE), 0);

    std::cout << "passed" << std::endl;
    return true;
}


// a guided behaviour in progress makes GUIDED an expected mode; an
// uncommanded GUIDED report outside a behaviour is a pilot/GCS override
static bool test_p210_guided_mode_expected ()
{
    std::cout << "test: P2-10 guided expected/unexpected mode ... " << std::flush;
    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcMode("auto", true, true, 50);
    sv.onFcCurrent(2, 100);

    // GUIDED with no behaviour active -> pilot override
    std::vector<SvCommand> cmds = sv.onFcMode("guided", true, true, 200);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(sv.pauseReason(), "pilot:guided");

    std::cout << "passed" << std::endl;
    return true;
}


// FAULT/STOP policy: neither issues an FC command - the vehicle keeps
// whatever FC behaviour/backstop is already active
static bool test_p210_fault_no_fc_command ()
{
    std::cout << "test: P2-10 fault/stop issue no FC command ... " << std::flush;
    CSupervisorCore sv;
    const int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcMode("auto", true, true, 50);
    sv.onFcCurrent(1, 100);

    // force a fault: adapter desync while running
    std::vector<SvCommand> cmds = sv.onAdapterFault("fc seq outside segment");
    ASSERT_TRUE(sv.engineState() == SvEngineState::FAULT);
    for (const SvCommand& c : cmds)
    {
        ASSERT_TRUE(c.kind != SvCmdKind::NAV_GOTO);
        ASSERT_TRUE(c.kind != SvCmdKind::NAV_MODE);
        ASSERT_TRUE(c.kind != SvCmdKind::NAV_HOLD);
    }

    // restart: STOP issues no FC command either
    sv.onPackageLoaded(loadTestPackage());
    cmds = sv.onStart("run-2", 1000);
    sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id, true, "", 0);
    cmds = sv.onStop();
    ASSERT_TRUE(sv.engineState() == SvEngineState::STOPPED);
    for (const SvCommand& c : cmds)
    {
        ASSERT_TRUE(c.kind != SvCmdKind::NAV_GOTO);
        ASSERT_TRUE(c.kind != SvCmdKind::NAV_MODE);
        ASSERT_TRUE(c.kind != SvCmdKind::NAV_HOLD);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------- P2-11
// run persistence + boot re-sync

#include <cstdio>
#include <fstream>
#include "../de_mission_supervisor/sv_package_io.hpp"


bool test_p211_decide_resync ()
{
    std::cout << "Testing: P2-11 decideResync table..." << std::endl;

    SvPackage pkg = loadTestPackage();
    Json_de saved = {
        {"v", 1}, {"pkg_hash", pkg.hash}, {"run", "r1"}, {"st", "RUNNING"},
        {"active", {{"mis", "main"}, {"act", 1}, {"fired", {2, 3}},
                    {"state", "ACTIVE"}}},
        {"stack", Json::array()}, {"last_seq", 2}
    };

    // AUTO + seq inside the saved segment -> RUNNING (continue, no goto)
    SvResyncDecision d = svDecideResync(pkg, saved, "auto", true, true, 3);
    ASSERT_TRUE(d.what == SvResyncDecision::What::RUNNING);

    // disarmed while de_comm was down -> the flight ended -> COMPLETED
    d = svDecideResync(pkg, saved, "auto", false, false, 3);
    ASSERT_TRUE(d.what == SvResyncDecision::What::COMPLETED);

    // AUTO but the FC sits outside the saved active segment -> PAUSED
    d = svDecideResync(pkg, saved, "auto", true, true, 10);
    ASSERT_TRUE(d.what == SvResyncDecision::What::PAUSED);
    ASSERT_EQ(d.reason, "resync:unexpected_segment");

    // failsafe-class mode -> PAUSED fc:<mode>, stack dropped
    d = svDecideResync(pkg, saved, "rtl", true, true, 3);
    ASSERT_TRUE(d.what == SvResyncDecision::What::PAUSED);
    ASSERT_EQ(d.reason, "fc:rtl");
    ASSERT_TRUE(d.clear_stack);

    // anything else -> PAUSED pilot:<mode>
    d = svDecideResync(pkg, saved, "loiter", true, true, 3);
    ASSERT_TRUE(d.what == SvResyncDecision::What::PAUSED);
    ASSERT_EQ(d.reason, "pilot:loiter");

    // the operator's pause survives a restart
    saved["st"] = "PAUSED"; saved["pause"] = "operator";
    d = svDecideResync(pkg, saved, "auto", true, true, 3);
    ASSERT_TRUE(d.what == SvResyncDecision::What::PAUSED);
    ASSERT_EQ(d.reason, "operator");

    // a FAULTed run never resurrects
    saved["st"] = "FAULT"; saved["err"] = "nav timeout";
    d = svDecideResync(pkg, saved, "auto", true, true, 3);
    ASSERT_TRUE(d.what == SvResyncDecision::What::FAULTED);
    ASSERT_EQ(d.reason, "nav timeout");

    // a saved guided behaviour -> PAUSED resync:guided, stack frame pops
    saved["st"] = "RUNNING"; saved.erase("err");
    saved["guided"] = {{"k", "orbit"}};
    d = svDecideResync(pkg, saved, "auto", true, true, 3);
    ASSERT_TRUE(d.what == SvResyncDecision::What::PAUSED);
    ASSERT_EQ(d.reason, "resync:guided");
    ASSERT_TRUE(d.guided_frame);

    // FC in GUIDED without our marker = a pilot/GCS behaviour
    saved.erase("guided");
    d = svDecideResync(pkg, saved, "guided", true, true, 3);
    ASSERT_TRUE(d.what == SvResyncDecision::What::PAUSED);
    ASSERT_EQ(d.reason, "pilot:guided");

    std::cout << "passed" << std::endl;
    return true;
}


// helper: run `main` to ACTIVE at FC current == seq, firing the seq-2
// anchored rows, then return the serialized run state
static Json_de snapshotLiveRun (CSupervisorCore& sv, const int seq)
{
    const int nav_id = startRunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 100);
    sv.onFcCurrent(1, 200);
    sv.onFcCurrent(seq, 300);
    if (seq >= 2)
        sv.onFcReached(2, 350);      // "go.mark" emit on reached
    return sv.serializeRunState(nullptr, 1700000000);
}


bool test_p211_restore_running_no_repeat ()
{
    std::cout << "Testing: P2-11 RUNNING restore - fired rows never repeat..." << std::endl;

    CSupervisorCore live;
    live.onPackageLoaded(loadTestPackage());
    Json_de saved = snapshotLiveRun(live, 2);
    ASSERT_EQ(saved["st"], "RUNNING");

    CSupervisorCore sv;
    sv.onPackageLoaded(loadTestPackage());
    std::vector<SvCommand> cmds =
        sv.onRestoreRun(saved, "auto", true, true, 2, "", 400);

    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_EQ(sv.runId(), "run-1");
    ASSERT_EQ(sv.activeMissionId(), "main");
    // no FC command of any kind - the vehicle is already flying the leg
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GUIDED), 0);
    // every restore carries the persist marker + journal + status
    ASSERT_TRUE(countKind(cmds, SvCmdKind::PERSIST) >= 1);
    ASSERT_TRUE(hasJournalContaining(cmds, "restored as RUNNING"));

    // the seq-2 rows fired before the save: a repeated current report
    // must not re-dispatch the action or re-emit the emit
    cmds = sv.onFcCurrent(2, 500);
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);
    cmds = sv.onFcReached(2, 600);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);

    // the run continues tracking normally - the gate at seq 3 holds
    cmds = sv.onFcCurrent(3, 700);
    ASSERT_TRUE(sv.waitStatus(700).is_object());

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p211_missed_rows_late_emit ()
{
    std::cout << "Testing: P2-11 missed rows skipped + emits replayed late..." << std::endl;

    // craft the save by hand: seq-2 action fired but the emit did not;
    // the FC reached seq 3 while de_comm was down
    SvPackage pkg = loadTestPackage();
    Json_de saved = {
        {"v", 1}, {"pkg_hash", pkg.hash}, {"run", "r2"}, {"st", "RUNNING"},
        {"latched", Json::array()},
        {"active", {{"mis", "main"}, {"act", 1}, {"fired", {2}},
                    {"state", "ACTIVE"}}},
        {"stack", Json::array()}, {"emit_counter", 0}, {"last_seq", 2}
    };

    CSupervisorCore sv;
    sv.onPackageLoaded(pkg);
    std::vector<SvCommand> cmds =
        sv.onRestoreRun(saved, "auto", true, true, 3, "", 400);

    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    // the missed emit IS replayed - late - so peers' gates still release
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::EMIT_EVENT)
        {
            ASSERT_EQ(c.name, "go.mark");
            ASSERT_TRUE(c.payload.value("late", false));
            // the saved counter can lag the last emit (coalesced run-file
            // write): restore skips 64 ahead so a nonce is never re-used
            ASSERT_EQ(c.nonce, "r2:e65");
        }
    // no action dispatch, no goto
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(hasJournalContaining(cmds, "missed rows"));
    ASSERT_TRUE(hasJournalContaining(cmds, "late"));

    // the late emit latched the fired row - a replayed reached report
    // must not emit it a second time
    cmds = sv.onFcReached(2, 500);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);

    // and rows anchored ahead (seq 5+) were NOT burned by the restore
    cmds = sv.onFcCurrent(5, 600);
    Json_de j = sv.serializeRunState(nullptr, 0);
    bool saw_5_anchored = false;
    for (const int idx : j["active"]["fired"])
        if (idx > 3) saw_5_anchored = true;
    ASSERT_FALSE(saw_5_anchored);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p211_restore_paused_and_completed ()
{
    std::cout << "Testing: P2-11 PAUSED/COMPLETED/FAULTED restores..." << std::endl;

    CSupervisorCore live;
    live.onPackageLoaded(loadTestPackage());
    Json_de saved = snapshotLiveRun(live, 2);

    // FC mission mismatch -> PAUSED with the forced reason, stack cleared,
    // no FC command
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadTestPackage());
        std::vector<SvCommand> cmds =
            sv.onRestoreRun(saved, "auto", true, true, -1,
                            "resync:fc_mission_mismatch", 400);
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        ASSERT_EQ(sv.pauseReason(), "resync:fc_mission_mismatch");
        ASSERT_TRUE(sv.stack().empty());
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "restored as PAUSED"));
    }

    // vehicle disarmed while down -> COMPLETED
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadTestPackage());
        std::vector<SvCommand> cmds =
            sv.onRestoreRun(saved, "auto", false, false, -1, "", 400);
        ASSERT_TRUE(sv.engineState() == SvEngineState::COMPLETED);
        ASSERT_TRUE(hasJournalContaining(cmds, "restored as COMPLETED"));
    }

    // saved FAULT -> FAULTED restore (no FC contact needed)
    {
        Json_de fsave = saved;
        fsave["st"] = "FAULT"; fsave["err"] = "adapter fault";
        CSupervisorCore sv;
        sv.onPackageLoaded(loadTestPackage());
        sv.onRestoreRun(fsave, "", false, false, -1, "", 400);
        ASSERT_TRUE(sv.engineState() == SvEngineState::FAULT);
        ASSERT_EQ(sv.lastError(), "adapter fault");
    }

    // saved operator pause -> PAUSED restored, the reason survives
    {
        Json_de psave = saved;
        psave["st"] = "PAUSED"; psave["pause"] = "operator";
        CSupervisorCore sv;
        sv.onPackageLoaded(loadTestPackage());
        sv.onRestoreRun(psave, "auto", true, true, 2, "", 400);
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        ASSERT_EQ(sv.pauseReason(), "operator");
    }

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p211_restore_stack_and_latches ()
{
    std::cout << "Testing: P2-11 stack/latch/serial restoration..." << std::endl;

    // preempt main by alert, then save mid-alert: the stack holds main
    CSupervisorCore live;
    live.onPackageLoaded(loadTestPackage());
    const int nav_id = startRunAndGetNavId(live);
    live.onNavResult(nav_id, true, "", 100);
    live.onFcCurrent(1, 200);
    live.onEvent("ev.alert", Json::object(), "gcs", 300);   // latched + preempt
    Json_de saved = live.serializeRunState(nullptr, 1700000000);
    ASSERT_TRUE(saved["stack"].size() >= 1u);
    ASSERT_EQ(saved["stack"][0]["mis"], "main");

    CSupervisorCore sv;
    sv.onPackageLoaded(loadTestPackage());
    std::vector<SvCommand> cmds =
        sv.onRestoreRun(saved, "auto", true, true, 9, "", 400);

    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_EQ(sv.activeMissionId(), "alert");
    // the preempted main stays parked on the restored stack
    ASSERT_TRUE(sv.stack().size() >= 1u);
    ASSERT_EQ(sv.stack()[0].mission, "main");
    // the latched trigger event survives the reboot
    ASSERT_TRUE(sv.isLatched("ev.alert"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p211_restore_guided_pops_frame ()
{
    std::cout << "Testing: P2-11 guided run restores the stacked mission..." << std::endl;

    SvPackage pkg = loadTestPackage();
    Json_de saved = {
        {"v", 1}, {"pkg_hash", pkg.hash}, {"run", "r3"}, {"st", "RUNNING"},
        {"latched", Json::array()},
        {"active", {{"mis", "guided:orbit"}, {"act", 2}, {"fired", Json::array()},
                    {"state", "ACTIVE"}}},
        {"stack", {{{"mis", "main"}, {"resume", 2}, {"act", 1},
                    {"fired", {2, 3}}}}},
        {"guided", {{"k", "orbit"}}},
        {"emit_counter", 0}, {"last_seq", 5}
    };

    CSupervisorCore sv;
    sv.onPackageLoaded(pkg);
    std::vector<SvCommand> cmds =
        sv.onRestoreRun(saved, "auto", true, true, 2, "", 400);

    // the lease died with de_comm - PAUSED resync:guided, the pre-guided
    // mission is the parked active one with its fired rows intact
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(sv.pauseReason(), "resync:guided");
    ASSERT_EQ(sv.activeMissionId(), "main");
    ASSERT_TRUE(sv.stack().empty());
    ASSERT_TRUE(hasJournalContaining(cmds, "restored as PAUSED"));
    // a repeated seq-2 current must not refire the frame's saved rows
    cmds = sv.onFcCurrent(2, 500);
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p211_atomic_writer ()
{
    std::cout << "Testing: P2-11 atomic run-file writer..." << std::endl;

    const std::string path = "/tmp/test_p211_run.json";
    std::remove(path.c_str());
    std::remove((path + ".tmp").c_str());

    // hammer the writer; every read-back must be complete, valid JSON -
    // a kill mid-write can only ever see the old file or the new one
    for (int i = 0; i < 200; ++i)
    {
        const Json_de j = {{"v", 1}, {"i", i}, {"st", "RUNNING"},
                           {"blob", std::string((i % 64) + 1, 'x')}};
        ASSERT_TRUE(svAtomicWriteFile(path, j.dump()));
        std::ifstream f(path);
        const Json_de back = Json_de::parse(
            std::string((std::istreambuf_iterator<char>(f)),
                        std::istreambuf_iterator<char>()));
        ASSERT_EQ(back["i"], i);
    }
    std::ifstream f(path);
    const Json_de last = Json_de::parse(
        std::string((std::istreambuf_iterator<char>(f)),
                    std::istreambuf_iterator<char>()));
    ASSERT_EQ(last["i"], 199);
    ASSERT_FALSE(std::filesystem::exists(path + ".tmp"));

    // a bad target fails cleanly and leaves no tmp behind
    ASSERT_FALSE(svAtomicWriteFile("/nonexistent-dir-x/run.json", "{}"));
    ASSERT_FALSE(std::filesystem::exists("/nonexistent-dir-x/run.json.tmp"));

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------
// TASK-P4F-02: the fact store drives gates and the run file

// TEST_PACKAGE upgraded to schema 2.2: drop.ready is a sticky fact and
// the seq-3 gate.hold bounds its freshness (max_age_s >= 0 only)
static SvPackage loadFactsPackage (const int64_t max_age_s)
{
    Json_de j = Json_de::parse(TEST_PACKAGE);
    j["schema"] = "de.package/2.2";
    j["op_hash"] = "sha256:op";
    j["fleet"] = {{"event_sticky", Json_de::array({"drop.ready"})},
                  {"event_ttl", Json_de::object({{"ev.alert", 30}})}};
    if (max_age_s >= 0)
        for (Json_de& row : j["manifest"])
            if (row.value("kind", "") == "gate.hold")
                row["max_age_s"] = max_age_s;
    return svPackageFromJson(j);
}

static int startRunWith (CSupervisorCore& sv, const SvPackage& pkg)
{
    sv.onPackageLoaded(pkg);
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) return c.nav_id;
    return -1;
}


bool test_p4f02_sticky_fact_journal ()
{
    std::cout << "Testing: P4F-02 sticky fact journal + payload kept..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startRunWith(sv, loadFactsPackage(-1));
    sv.onNavResult(nav_id, true, "", 0);

    SvEventMeta meta;
    meta.source_party = "u2"; meta.id = "abcdef01-0000-4000-8000-000000000000";
    meta.age_ms = 500;
    std::vector<SvCommand> cmds =
        sv.onEvent("drop.ready", Json::object({{"x", 7}}), "u2", 2000, meta);
    ASSERT_TRUE(hasJournalContaining(cmds, "FACT_NEW drop.ready src=u2 id=abcdef01"));
    ASSERT_TRUE(sv.evidence().hasFact("drop.ready"));
    ASSERT_EQ(sv.evidence().fact("drop.ready")->payload_json, "{\"x\":7}");

    // a TTL event latches the same as always - no FACT_NEW, no payload
    cmds = sv.onEvent("ev.alert", Json::object(), "u2", 2100, meta);
    ASSERT_FALSE(hasJournalContaining(cmds, "FACT_NEW ev.alert"));
    ASSERT_TRUE(sv.isLatched("ev.alert"));
    ASSERT_FALSE(sv.evidence().hasFact("ev.alert"));
    ASSERT_EQ(sv.evidence().stickyCount(), 1u);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_sl0061_event_class_journaled ()
{
    std::cout << "Testing: SL-0061 payload class journals on the latched row..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startRunWith(sv, loadFactsPackage(-1));
    sv.onNavResult(nav_id, true, "", 0);

    // an event whose payload carries a class journals it on the latch row
    SvEventMeta meta;
    meta.source_party = "s3"; meta.id = "abcdef01-0000-4000-8000-000000000000";
    std::vector<SvCommand> cmds =
        sv.onEvent("detect.detected", Json::object({{"class", "car"}}), "s3", 2000, meta);
    ASSERT_TRUE(hasJournalContaining(cmds, "event detect.detected latched (from s3) cls=car"));

    // class-less events keep the row unchanged
    cmds = sv.onEvent("ev.alert", Json::object(), "s3", 2100, meta);
    ASSERT_TRUE(hasJournalContaining(cmds, "event ev.alert latched (from s3)"));
    ASSERT_FALSE(hasJournalContaining(cmds, "cls="));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p4f02_gate_max_age ()
{
    std::cout << "Testing: P4F-02 age-bounded gate (fresh/stale fact)..." << std::endl;

    // a stale fact (age > max_age_s) leaves the gate blocked + FACT_STALE
    {
        CSupervisorCore sv;
        const int nav_id = startRunWith(sv, loadFactsPackage(60));
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcCurrent(1, 100);
        sv.onFcCurrent(3, 300);                       // holding at the gate

        SvEventMeta meta;
        meta.source_party = "u2"; meta.id = "i1"; meta.age_ms = 90000;   // 90 s old
        std::vector<SvCommand> cmds =
            sv.onEvent("drop.ready", Json::object(), "u2", 400, meta);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "FACT_STALE g drop.ready"));
        ASSERT_TRUE(sv.waitStatus(400).is_object());  // still waiting

        // a fresh-enough fact from another source releases it
        meta.source_party = "u3"; meta.id = "i2"; meta.age_ms = 5000;
        cmds = sv.onEvent("drop.ready", Json::object(), "u3", 500, meta);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by drop.ready"));
    }

    // a fact fresh at release stays released - it never re-blocks as it
    // ages (m_hold_acted guards the row)
    {
        CSupervisorCore sv;
        const int nav_id = startRunWith(sv, loadFactsPackage(60));
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcCurrent(1, 100);
        sv.onFcCurrent(3, 300);

        SvEventMeta meta;
        meta.source_party = "u2"; meta.id = "i1"; meta.age_ms = 30000;   // 30 s old
        std::vector<SvCommand> cmds =
            sv.onEvent("drop.ready", Json::object(), "u2", 400, meta);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);

        // far past the bound: a repeated current at the same seq must not
        // re-block or re-release
        cmds = sv.onFcCurrent(3, 400 + 120000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    }

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p4f02_gate_fact_before_arrival ()
{
    std::cout << "Testing: P4F-02 fact latched before the gate arms..." << std::endl;

    // the fact arrives while the FC is still on the approach leg - when
    // current reaches the hold row the store already has it
    CSupervisorCore sv;
    const int nav_id = startRunWith(sv, loadFactsPackage(60));
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);

    SvEventMeta meta;
    meta.source_party = "u2"; meta.id = "i1"; meta.age_ms = 5000;
    std::vector<SvCommand> cmds =
        sv.onEvent("drop.ready", Json::object(), "u2", 200, meta);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);

    cmds = sv.onFcCurrent(3, 300);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by drop.ready"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p4f02_evidence_persist_restore ()
{
    std::cout << "Testing: P4F-02 fact persistence across a reboot..." << std::endl;

    CSupervisorCore live;
    live.setBootId("boot-A");
    const int nav_id = startRunWith(live, loadFactsPackage(60));
    live.onNavResult(nav_id, true, "", 0);
    live.onFcCurrent(1, 100);

    SvEventMeta meta;
    meta.source_party = "u2"; meta.id = "i1"; meta.age_ms = 10000;
    live.onEvent("drop.ready", Json::object({{"x", 1}}), "u2", 5000, meta);
    live.onEvent("ev.quiet", Json::object(), "u2", 5200, meta);   // TTL latch

    Json_de saved = live.serializeRunState(nullptr, 1700000000, 6000);
    ASSERT_TRUE(saved.contains("evidence"));
    ASSERT_EQ(saved["evidence"]["boot"], "boot-A");
    ASSERT_EQ(saved["evidence"]["facts"].size(), 1u);  // sticky only

    // same boot: receipt fields restore verbatim - at mono 7000 the fact
    // is 10000 + (7000-5000) = 12 s old, inside the 60 s bound
    {
        CSupervisorCore sv;
        sv.setBootId("boot-A");
        sv.onPackageLoaded(loadFactsPackage(60));
        std::vector<SvCommand> cmds =
            sv.onRestoreRun(saved, "auto", true, true, 3, "", 7000);
        ASSERT_TRUE(hasJournalContaining(cmds, "FACT_RESTORED"));
        ASSERT_TRUE(sv.evidence().isLatched("drop.ready", 60, 7000));
        // the restored fact is fresh enough - the next event evaluation
        // (any event re-runs the hold check) releases the armed gate
        SvEventMeta n2; n2.source_party = "u9"; n2.id = "zz";
        cmds = sv.onEvent("sys.ping", Json::object(), "u9", 7100, n2);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by drop.ready"));
    }

    // a new boot: the age was frozen at the write (10000 + 6000-5000 =
    // 11 s) and marked unknown - an unconstrained gate still sees the
    // latch, an age-bounded one does not
    {
        CSupervisorCore sv;
        sv.setBootId("boot-B");
        sv.onPackageLoaded(loadFactsPackage(60));
        std::vector<SvCommand> cmds =
            sv.onRestoreRun(saved, "auto", true, true, 3, "", 7000);
        ASSERT_TRUE(hasJournalContaining(cmds, "FACT_RESTORED"));
        ASSERT_TRUE(sv.isLatched("drop.ready"));
        ASSERT_FALSE(sv.isLatched("drop.ready", 60, 7000));
        // an age_unknown fact cannot release the bounded gate - the
        // hold stays armed (FACT_STALE journaled, no goto)
        SvEventMeta n2; n2.source_party = "u9"; n2.id = "zz";
        cmds = sv.onEvent("sys.ping", Json::object(), "u9", 7100, n2);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "FACT_STALE g drop.ready"));
    }

    // a pre-P4F run file (no evidence block): the latched names rebuild
    // the gate evidence - sticky names as age_unknown facts
    {
        Json_de old = saved;
        old.erase("evidence");
        CSupervisorCore sv;
        sv.setBootId("boot-B");
        sv.onPackageLoaded(loadFactsPackage(60));
        std::vector<SvCommand> cmds =
            sv.onRestoreRun(old, "auto", true, true, 3, "", 7000);
        ASSERT_TRUE(sv.isLatched("drop.ready"));       // rebuilt
        ASSERT_TRUE(sv.isLatched("ev.quiet"));
        ASSERT_FALSE(sv.isLatched("drop.ready", 60, 7000));  // age unknown
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ P4A-10

// the fake roster/binding view a cond's {event, from, n} terms consult
class FakeGatePeers final : public ISvGatePeers
{
    public:
        std::map<std::string, std::string> party_roles; // party -> role
        std::set<std::string> lost_parties;
        std::string self_party_id;
        std::vector<std::string> partiesOfRole (
            const std::string& role) const override
        {
            std::vector<std::string> out;
            for (const auto& kv : party_roles)
                if (kv.second == role) out.push_back(kv.first);
            return out;
        }
        bool lost (const std::string& p) const override
        { return lost_parties.count(p) != 0; }
        std::string selfParty () const override { return self_party_id; }
};


// TEST_PACKAGE's gate.hold carries `cond` (plus `extra` fields like
// leg_m/leg_speed) instead of "event"; `handlers` merge into the package
static SvPackage loadCondPackage (const Json& cond,
                                  const Json& extra = Json::object(),
                                  const Json& handlers = Json::object())
{
    Json j = Json::parse(TEST_PACKAGE);
    for (auto& row : j["manifest"])
        if (row.value("kind", "") == "gate.hold")
        {
            row.erase("event");
            row["cond"] = cond;
            for (const auto& kv : extra.items()) row[kv.key()] = kv.value();
        }
    for (const auto& kv : handlers.items())
        j["handlers"][kv.key()] = kv.value();
    return svPackageFromJson(j);
}


// load pkg, start at run_start_ms, ack the activation goto, arrive at
// the gate hold seq 3 at gate_ms
static void runToCondGate (CSupervisorCore& sv, const SvPackage& pkg,
                           const int64_t run_start_ms, const int64_t gate_ms)
{
    sv.onPackageLoaded(pkg);
    int nav_id = -1;
    for (const SvCommand& c : sv.onStart("run-1", run_start_ms))
        if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
    sv.onNavResult(nav_id, true, "", run_start_ms + 100);
    sv.onFcCurrent(1, run_start_ms + 200);
    sv.onFcCurrent(3, gate_ms);
}


bool test_p4a10_cond_gates ()
{
    std::cout << "Testing: P4A-10 cond gates - barriers, roster counts, time..." << std::endl;

    // all_of: every term; journals "released by cond"
    {
        CSupervisorCore sv;
        FakeGatePeers peers; sv.setGatePeers(&peers);
        runToCondGate(sv, loadCondPackage(
            Json::parse(R"({"all_of":["e.a","e.b"]})")), 0, 3000);
        std::vector<SvCommand> cmds = sv.onEvent("e.a", Json::object(), "u1", 4000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        cmds = sv.onEvent("e.b", Json::object(), "u1", 5000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by cond"));
    }

    // any_of: either term releases; a term latched BEFORE arrival still
    // releases on entry (Phase-2 latch semantics the plain term keeps)
    {
        CSupervisorCore sv;
        FakeGatePeers peers; sv.setGatePeers(&peers);
        sv.onPackageLoaded(loadCondPackage(
            Json::parse(R"({"any_of":["e.a","e.b"]})")));
        int nav_id = -1;
        for (const SvCommand& c : sv.onStart("run-1", 0))
            if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
        sv.onNavResult(nav_id, true, "", 100);
        sv.onEvent("e.b", Json::object(), "u1", 500);   // before the gate
        std::vector<SvCommand> cmds = sv.onFcCurrent(3, 3000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by cond"));
    }

    // roster n: {event, from, n:2} counts distinct bound parties and the
    // wait status shows who's missing
    {
        CSupervisorCore sv;
        FakeGatePeers peers;
        peers.party_roles = {{"u1","searcher"},{"u2","searcher"},{"u3","searcher"}};
        sv.setGatePeers(&peers);
        runToCondGate(sv, loadCondPackage(Json::parse(
            R"({"all_of":[{"event":"ready","from":"searcher","n":2}]})"),
            Json::object(), Json::object({{"peer_lost","hold_gates"}})), 0, 3000);
        std::vector<SvCommand> cmds = sv.onEvent("ready", Json::object(), "u1", 4000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        const Json_de w = sv.waitStatus(4500);
        ASSERT_TRUE(w["wait"].get<std::string>().find(
            "ready from searcher: 1/2") == 0);
        cmds = sv.onEvent("ready", Json::object(), "u2", 5000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    }

    // n:"all": every bound party, minus LOST under the default "continue"
    // handler - the barrier shrinks and the tick re-eval releases
    {
        CSupervisorCore sv;
        FakeGatePeers peers;
        peers.party_roles = {{"u1","searcher"},{"u2","searcher"},{"u3","searcher"}};
        sv.setGatePeers(&peers);
        runToCondGate(sv, loadCondPackage(Json::parse(
            R"({"all_of":[{"event":"ready","from":"searcher","n":"all"}]})")),
            0, 3000);
        sv.onEvent("ready", Json::object(), "u1", 4000);
        std::vector<SvCommand> cmds = sv.onEvent("ready", Json::object(), "u2", 5000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);   // u3 missing
        peers.lost_parties.insert("u3");
        cmds = sv.onTick(6000);          // u3 drops out -> 2/2
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    }

    // an own emit (src "self") counts as this unit's bound party
    {
        CSupervisorCore sv;
        FakeGatePeers peers;
        peers.self_party_id = "fleet1";
        peers.party_roles = {{"fleet1","searcher"},{"u2","searcher"}};
        sv.setGatePeers(&peers);
        runToCondGate(sv, loadCondPackage(Json::parse(
            R"({"all_of":[{"event":"ready","from":"searcher","n":"all"}]})")),
            0, 3000);
        std::vector<SvCommand> cmds = sv.onEvent("ready", Json::object(), "self", 4000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);   // u2 missing
        cmds = sv.onEvent("ready", Json::object(), "u2", 5000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    }

    // hold_gates: a LOST party stays required - the gate cannot release
    {
        CSupervisorCore sv;
        FakeGatePeers peers;
        peers.party_roles = {{"u1","searcher"},{"u2","searcher"},{"u3","searcher"}};
        peers.lost_parties.insert("u3");
        sv.setGatePeers(&peers);
        runToCondGate(sv, loadCondPackage(Json::parse(
            R"({"all_of":[{"event":"ready","from":"searcher","n":"all"}]})"),
            Json::object(), Json::object({{"peer_lost","hold_gates"}})), 0, 3000);
        sv.onEvent("ready", Json::object(), "u1", 4000);
        sv.onEvent("ready", Json::object(), "u2", 5000);
        std::vector<SvCommand> cmds = sv.onTick(6000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        const Json_de w = sv.waitStatus(6500);
        ASSERT_TRUE(w["wait"].get<std::string>().find("2/3") != std::string::npos);
    }

    // time_at after_start_s: releases at run start + s on the tick
    {
        CSupervisorCore sv;
        FakeGatePeers peers; sv.setGatePeers(&peers);
        runToCondGate(sv, loadCondPackage(
            Json::parse(R"({"time_at":{"after_start_s":5}})")), 1000, 3000);
        ASSERT_EQ(sv.holdReleaseMonoMs(), 6000);
        std::vector<SvCommand> cmds = sv.onTick(5000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        cmds = sv.onTick(6000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        ASSERT_TRUE(hasJournalContaining(cmds, "released by time_at"));
    }

    // at_ms stays UNARMED while tq == 0 (CLOCK.md T5) and arms on sync
    {
        CSupervisorCore sv;
        FakeGatePeers peers; sv.setGatePeers(&peers);
        sv.setFleetClock(0, 4000);       // no fleet time yet
        sv.onPackageLoaded(loadCondPackage(
            Json::parse(R"({"time_at":{"at_ms":9000}})")));
        int nav_id = -1;
        for (const SvCommand& c : sv.onStart("run-1", 0))
            if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
        sv.onNavResult(nav_id, true, "", 100);
        std::vector<SvCommand> cmds = sv.onFcCurrent(3, 3000);
        ASSERT_TRUE(hasJournalContaining(cmds, "TIME_GATE_UNARMED g (tq=0)"));
        ASSERT_EQ(sv.holdReleaseMonoMs(), -1);      // unarmed = no deadline
        sv.setFleetClock(1, 4000);       // synced: fleet = mono + 4000
        cmds = sv.onTick(4000);          // fleet 8000 < 9000
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        ASSERT_EQ(sv.holdReleaseMonoMs(), 5000);
        cmds = sv.onTick(5000);          // fleet 9000 -> release
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    }

    // arrive_at: T = start + 30 s; 200 m leg at 10 m/s + 3 s accel -
    // release at T - 23 s; ARRIVE_ERR journals the actual error
    {
        CSupervisorCore sv;
        FakeGatePeers peers; sv.setGatePeers(&peers);
        runToCondGate(sv, loadCondPackage(
            Json::parse(R"({"arrive_at":{"after_start_s":30}})"),
            Json::object({{"leg_m",200},{"leg_speed",10}})), 0, 3000);
        ASSERT_EQ(sv.holdReleaseMonoMs(), 7000);   // 30000-20000-3000
        std::vector<SvCommand> cmds = sv.onTick(6999);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        cmds = sv.onTick(7000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        ASSERT_TRUE(hasJournalContaining(cmds, "released by arrive_at"));
        cmds = sv.onFcReached(5, 31000);           // actual - T = +1.0 s
        ASSERT_TRUE(hasJournalContaining(cmds, "ARRIVE_ERR g +1.0 s"));
    }

    // arrive_at with no speed anywhere: time_at fallback journals once,
    // and a late-arriving "spd" re-arms the real release time
    {
        CSupervisorCore sv;
        FakeGatePeers peers; sv.setGatePeers(&peers);
        sv.onPackageLoaded(loadCondPackage(
            Json::parse(R"({"arrive_at":{"after_start_s":30}})"),
            Json::object({{"leg_m",200}})));       // leg_speed null, spd 0
        int nav_id = -1;
        for (const SvCommand& c : sv.onStart("run-1", 0))
            if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
        sv.onNavResult(nav_id, true, "", 100);
        std::vector<SvCommand> cmds = sv.onFcCurrent(3, 3000);
        ASSERT_TRUE(hasJournalContaining(cmds, "arrive_at: no nav speed"));
        ASSERT_EQ(sv.holdReleaseMonoMs(), 27000);  // T - accel_s
        sv.setDefaultNavSpeed(10.0);
        sv.onTick(4000);                           // speed arrived: re-arm
        ASSERT_EQ(sv.holdReleaseMonoMs(), 7000);
    }

    // arrive_at already due at entry: releases on the spot + LATE
    {
        CSupervisorCore sv;
        FakeGatePeers peers; sv.setGatePeers(&peers);
        sv.onPackageLoaded(loadCondPackage(
            Json::parse(R"({"arrive_at":{"after_start_s":5}})"),
            Json::object({{"leg_m",200},{"leg_speed",10}})));
        int nav_id = -1;
        for (const SvCommand& c : sv.onStart("run-1", 0))
            if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
        sv.onNavResult(nav_id, true, "", 100);
        std::vector<SvCommand> cmds = sv.onFcCurrent(3, 3000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        ASSERT_TRUE(hasJournalContaining(cmds, "LATE g"));
    }

    // run-start persistence: rs_age_s survives serialize/restore
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadTestPackage());
        sv.onStart("run-1", 1000);
        const Json_de j = sv.serializeRunState(nullptr, 1700000000, 61000);
        ASSERT_EQ(j.value("rs_age_s", -1), 60);
        CSupervisorCore sv2;
        sv2.onPackageLoaded(loadTestPackage());
        sv2.onRestoreRun(j, "auto", true, true, 1, "", 61000);
        ASSERT_EQ(sv2.runStartMs(), 1000);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ P4A-11

// the default phase list used by the P4A-11 tests: a start phase, then
// two enter_on phases (the last shares its event with the op end)
static Json fleetPhases ()
{
    return Json::array({
        Json::object({{"id", "staging"}}),                    // no enter_on
        Json::object({{"id", "localize"}, {"enter_on", "phone.signal"}}),
        Json::object({{"id", "recovery"}, {"enter_on", "payload.dropped"}})
    });
}

// TEST_PACKAGE as a fleet package (de.package/2.2): op_hash + fleet
// {roles, phases, end}; `handlers` merge into the package (peer_lost)
static SvPackage loadFleetPackage (
    const Json& then = Json::object({{"*", "hold"}}),
    const Json& phases = Json::array(),
    const Json& end_on = Json::array({"payload.dropped"}),
    const Json& handlers = Json::object())
{
    Json j = Json::parse(TEST_PACKAGE);
    j["schema"] = "de.package/2.2";
    j["op_hash"] = "sha256:op-fleet";
    j["fleet"] = Json::object({{"roles", Json::object({{"solo", 1}})},
                               {"phases", phases}});
    if (!end_on.empty())
        j["fleet"]["end"] = Json::object({{"on", end_on}, {"then", then}});
    for (const auto& kv : handlers.items())
        j["handlers"][kv.key()] = kv.value();
    return svPackageFromJson(j);
}

// TEST_PACKAGE_STATIC (sensor-only) as a fleet package
static SvPackage loadFleetStaticPackage (const Json& then)
{
    Json j = Json::parse(TEST_PACKAGE_STATIC);
    j["schema"] = "de.package/2.2";
    j["op_hash"] = "sha256:op-static";
    j["fleet"] = Json::object({{"roles", Json::object({{"sdr_mast", 1}})},
        {"end", Json::object({{"on", Json::array({"payload.dropped"})},
                              {"then", then}})}});
    return svPackageFromJson(j);
}

// TEST_PACKAGE_HYBRID (flight + sensor) as a fleet package
static SvPackage loadFleetHybridPackage (const Json& then)
{
    Json j = Json::parse(TEST_PACKAGE_HYBRID);
    j["schema"] = "de.package/2.2";
    j["op_hash"] = "sha256:op-hybrid";
    j["fleet"] = Json::object({{"roles", Json::object({{"patrol", 1}})},
        {"end", Json::object({{"on", Json::array({"payload.dropped"})},
                              {"then", then}})}});
    return svPackageFromJson(j);
}

static bool cmdsEmitEvent (const std::vector<SvCommand>& cmds,
                           const std::string& name)
{
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::EMIT_EVENT && c.name == name) return true;
    return false;
}


// phases: start-phase selection, enter_on transitions, backwards
// warning, the local sys.phase_entered emit, once-per-phase entry
static bool test_p4a11_phases ()
{
    std::cout << "Testing: P4A-11 operation phases..." << std::endl;

    // loader: typed phases + end out of the fleet object
    {
        SvPackage pkg = loadFleetPackage(Json::object({{"solo", "rtl"}}),
                                         fleetPhases());
        ASSERT_TRUE(pkg.has_fleet);
        ASSERT_EQ(pkg.phases.size(), 3u);
        ASSERT_EQ(pkg.phases[0].id, "staging");
        ASSERT_EQ(pkg.phases[0].enter_on, "");
        ASSERT_EQ(pkg.phases[1].enter_on, "phone.signal");
        ASSERT_EQ(pkg.op_end.ending_events.count("payload.dropped"), 1u);
        ASSERT_EQ(pkg.op_end.role_end_actions.at("solo"), "rtl");

        // copy keeps the typed fields (the core stores its own copy)
        SvPackage copy = pkg;
        ASSERT_EQ(copy.phases.size(), 3u);
        ASSERT_EQ(copy.phases[2].enter_on, "payload.dropped");
        ASSERT_EQ(copy.op_end.role_end_actions.at("solo"), "rtl");
    }

    // "end.on" accepts a single string too (P4A-02 allows both forms)
    {
        Json j = Json::parse(TEST_PACKAGE);
        j["schema"] = "de.package/2.2";
        j["op_hash"] = "sha256:x";
        j["fleet"] = Json::object({{"end", Json::object(
            {{"on", "ev.done"},
             {"then", Json::object({{"*", "hold"}})}})}});
        SvPackage pkg = svPackageFromJson(j);
        ASSERT_EQ(pkg.op_end.ending_events.count("ev.done"), 1u);
    }

    // START: the first phase without enter_on is current at once
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        ASSERT_EQ(sv.phaseId(), "staging");
        ASSERT_TRUE(hasJournalContaining(cmds, "PHASE staging"));
        ASSERT_TRUE(cmdsEmitEvent(cmds, "sys.phase_entered"));
        for (const SvCommand& c : cmds)
            if (c.kind == SvCmdKind::EMIT_EVENT &&
                c.name == "sys.phase_entered")
                ASSERT_EQ(c.payload.value("id", ""), "staging");
    }

    // no enter_on-free phase: the run starts with no phase
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), Json::array({
            Json::object({{"id", "p1"}, {"enter_on", "e.a"}}),
            Json::object({{"id", "p2"}, {"enter_on", "e.b"}})})));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        ASSERT_EQ(sv.phaseId(), "");
        ASSERT_FALSE(hasJournalContaining(cmds, "PHASE"));
    }

    // an event equal to a phase's enter_on enters it; a re-delivery of
    // the same event does not re-enter (once per run)
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        sv.onStart("run-1", 1000);
        ASSERT_EQ(sv.phaseId(), "staging");
        std::vector<SvCommand> cmds =
            sv.onEvent("phone.signal", Json::object(), "u1", 2000);
        ASSERT_EQ(sv.phaseId(), "localize");
        ASSERT_TRUE(hasJournalContaining(cmds, "PHASE localize"));
        ASSERT_TRUE(cmdsEmitEvent(cmds, "sys.phase_entered"));
        cmds = sv.onEvent("phone.signal", Json::object(), "u1", 3000);
        ASSERT_EQ(sv.phaseId(), "localize");
        ASSERT_FALSE(hasJournalContaining(cmds, "PHASE"));
        ASSERT_FALSE(cmdsEmitEvent(cmds, "sys.phase_entered"));
    }

    // display order only: entering a phase that is EARLIER in the array
    // is legal and journals a warning
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), Json::array({
            Json::object({{"id", "staging"}}),
            Json::object({{"id", "recovery"}, {"enter_on", "e.b"}}),
            Json::object({{"id", "localize"}, {"enter_on", "e.a"}})})));
        sv.onStart("run-1", 1000);
        std::vector<SvCommand> cmds =
            sv.onEvent("e.a", Json::object(), "u1", 2000);  // forward (idx 2)
        ASSERT_EQ(sv.phaseId(), "localize");
        ASSERT_FALSE(hasJournalContaining(cmds, "warning"));
        cmds = sv.onEvent("e.b", Json::object(), "u1", 3000); // backwards (idx 1)
        ASSERT_EQ(sv.phaseId(), "recovery");
        ASSERT_TRUE(hasJournalContaining(cmds, "PHASE recovery"));
        ASSERT_TRUE(hasJournalContaining(cmds, "warning"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// the operation end: then[role]/then["*"]/hold, the once rule, and the
// post-end suppression of triggers/gates while anchored emits still fire
static bool test_p4a11_op_end ()
{
    std::cout << "Testing: P4A-11 operation end..." << std::endl;

    // then[role] rtl: NavMode rtl, OP_END journal, local sys.op_end emit
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(
            Json::object({{"solo", "rtl"}}), fleetPhases()));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
        ASSERT_TRUE(go != nullptr);
        sv.onNavResult(go->nav_id, true, "", 1100);

        cmds = sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
        ASSERT_TRUE(sv.opEnded());
        ASSERT_TRUE(hasJournalContaining(cmds, "OP_END"));
        ASSERT_TRUE(cmdsEmitEvent(cmds, "sys.op_end"));
        const SvCommand* nm = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(nm != nullptr);
        ASSERT_EQ(nm->name, "rtl");
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING); // ends on disarm
        // the end event also entered its phase (both rules on one event)
        ASSERT_EQ(sv.phaseId(), "recovery");

        // once per run: a second end.on event re-fires nothing
        cmds = sv.onEvent("payload.dropped", Json::object(), "u1", 3000);
        ASSERT_FALSE(hasJournalContaining(cmds, "OP_END"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
    }

    // then["*"] fallback: our role unlisted -> land
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(
            Json::object({{"*", "land"}}), fleetPhases()));
        sv.onStart("run-1", 1000);
        std::vector<SvCommand> cmds =
            sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
        const SvCommand* nm = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(nm != nullptr);
        ASSERT_EQ(nm->name, "land");
    }

    // no matching then entry: hold - no FC command
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        sv.onStart("run-1", 1000);
        std::vector<SvCommand> cmds =
            sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
        ASSERT_TRUE(sv.opEnded());
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "hold"));
    }

    // MP-0521: after OP_END a declared event may still activate a
    // static mission (the post-end recovery lane) - here the lane is
    // still ACTIVATING from the cancelled start, so the trigger is
    // kept; an operator activate stays refused the same way
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        sv.onStart("run-1", 1000);
        sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
        std::vector<SvCommand> cmds =
            sv.onEvent("ev.alert", Json::object(), "u1", 3000);
        ASSERT_TRUE(hasJournalContaining(cmds,
                                       "post-end trigger ev.alert -> mission alert"));
        cmds = sv.onActivateMission("alert", 3100);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "op ended"));
    }

    // after OP_END: a held gate is not released by its event
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
        sv.onNavResult(go->nav_id, true, "", 1100);
        sv.onFcCurrent(1, 1200);
        sv.onFcCurrent(3, 1300);               // holding at gate drop.ready
        sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
        cmds = sv.onEvent("drop.ready", Json::object(), "u1", 3000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);   // not released
        cmds = sv.onTick(3500);                             // nor by a tick
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    }

    // after OP_END: anchored emit rows still fire (the ending mission
    // keeps reporting)
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
        sv.onNavResult(go->nav_id, true, "", 1100);
        sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
        cmds = sv.onFcReached(2, 3000);        // emit go.mark anchored at 2
        ASSERT_TRUE(cmdsEmitEvent(cmds, "go.mark"));
    }

    // flight-only package: a disarm after OP_END completes the run
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        sv.onStart("run-1", 1000);
        sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
        std::vector<SvCommand> cmds = sv.onVehicleDisarmed(3000);
        ASSERT_TRUE(sv.engineState() == SvEngineState::COMPLETED);
        ASSERT_TRUE(hasJournalContaining(cmds, "op ended"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0521: the post-end recovery lane - a declared event activates a
// static mission while the return leg (NavMode rtl) is still in
// progress; the reason is journaled, a still-active mission is
// abandoned rather than parked, templates stay suppressed, and the
// recovery mission's own end_state/disarm still completes the run
static bool test_mp0521_post_end_recovery ()
{
    std::cout << "test: MP-0521 post-end recovery lane ... " << std::flush;

    Json j = Json::parse(TEST_PACKAGE);
    j["schema"] = "de.package/2.2";
    j["op_hash"] = "sha256:recovery";
    j["fleet"] = Json::object({
        {"roles", Json::object({{"solo", 1}})},
        {"end", Json::object({{"on", Json::array({"payload.dropped"})},
                              {"then", Json::object({{"solo", "rtl"}})}})}});
    j["missions"]["safe_land"] = Json::object({
        {"trigger", Json::object({{"type", "event"},
                                  {"event", "deck.landing_failed"}})},
        {"priority", 90},
        {"segment", Json::object({{"start", 13}, {"end", 16}})},
        {"end_state", "land"},
        {"end_backstop", Json::object({{"timeout", 90}, {"then", "land"}})}});
    for (int i = 0; i < 4; ++i)
        j["fc_items"].push_back(j["fc_items"][8 + i]);   // mirror alert's tail
    j["manifest"].push_back(Json::object(
        {{"seq", 13}, {"mission", "safe_land"}, {"step", "w"}, {"kind", "nav.wp"}}));
    j["manifest"].push_back(Json::object(
        {{"seq", 14}, {"mission", "safe_land"}, {"step", "end"}, {"kind", "end.hold"}}));
    j["manifest"].push_back(Json::object(
        {{"seq", 15}, {"mission", "safe_land"}, {"step", "end"}, {"kind", "end.contingency"}}));
    j["manifest"].push_back(Json::object(
        {{"seq", 16}, {"mission", "safe_land"}, {"step", "end"}, {"kind", "end.guard"}}));
    j["events"]["deck.landing_failed"] = Json::object(
        {{"payload", Json::object({{"reason", "string"}, {"pos", "geo"}})}});
    const SvPackage pkg = svPackageFromJson(j);

    CSupervisorCore sv;
    sv.onPackageLoaded(pkg);
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(go != nullptr);
    sv.onNavResult(go->nav_id, true, "", 1100);
    sv.onFcMode("auto", true, true, 1150);
    sv.onFcCurrent(1, 1200);                    // main ACTIVE on seq 1

    // the drop ends the operation - the return lane is NavMode rtl
    cmds = sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
    ASSERT_TRUE(sv.opEnded());
    const SvCommand* nm = findCmd(cmds, SvCmdKind::NAV_MODE);
    ASSERT_TRUE(nm != nullptr);
    ASSERT_EQ(nm->name, "rtl");

    // the deck landing fails during the return - the fallback activates
    cmds = sv.onEvent("deck.landing_failed",
                      Json::object({{"reason", "lost_deck"}}), "u1", 3000);
    ASSERT_TRUE(hasJournalContaining(cmds,
        "post-end trigger deck.landing_failed -> mission safe_land reason=lost_deck"));
    ASSERT_TRUE(hasJournalContaining(cmds, "activating mission safe_land"));
    ASSERT_TRUE(hasJournalContaining(cmds, "preempt main post-end - not parked"));
    const SvCommand* fg = findCmd(cmds, SvCmdKind::NAV_GOTO);
    ASSERT_TRUE(fg != nullptr);
    ASSERT_EQ(fg->seq, 13);

    // fly the fallback to its end.hold: nothing parked -> its own
    // end_state land applies, then disarm completes the run
    sv.onNavResult(fg->nav_id, true, "", 3100);
    sv.onFcCurrent(13, 3200);
    cmds = sv.onFcCurrent(14, 3300);
    const SvCommand* lm = findCmd(cmds, SvCmdKind::NAV_MODE);
    ASSERT_TRUE(lm != nullptr);
    ASSERT_EQ(lm->name, "land");
    cmds = sv.onVehicleDisarmed(3400);
    ASSERT_TRUE(sv.engineState() == SvEngineState::COMPLETED);

    std::cout << "passed" << std::endl;
    return true;
}


// A2 completion: a static package completes on the lane drain; a hybrid
// waits for disarm - or completes at once when already disarmed
static bool test_p4a11_op_end_completion ()
{
    std::cout << "Testing: P4A-11 op-end completion (A2)..." << std::endl;

    // drain without an end is a no-op
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetStaticPackage(Json::object({{"*", "hold"}})));
        sv.onStart("run-s", 1000);
        std::vector<SvCommand> cmds = sv.onOpEndLaneDrained(2000);
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
        ASSERT_EQ(countKind(cmds, SvCmdKind::JOURNAL), 0);
    }

    // static package: the run completes as soon as the lane drained
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetStaticPackage(Json::object({{"*", "hold"}})));
        sv.onStart("run-s", 1000);
        std::vector<SvCommand> cmds =
            sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
        ASSERT_TRUE(sv.opEnded());
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);   // hold
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING); // waits the drain
        cmds = sv.onOpEndLaneDrained(2100);
        ASSERT_TRUE(sv.engineState() == SvEngineState::COMPLETED);
        ASSERT_TRUE(hasJournalContaining(cmds, "op ended"));
    }

    // hybrid package: the drain leaves the run RUNNING while the
    // vehicle is armed - the disarm completes it
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetHybridPackage(Json::object({{"patrol", "rtl"}})));
        sv.onFcMode("auto", true, true, 500);      // armed + flying
        std::vector<SvCommand> cmds = sv.onStart("run-h", 1000);
        const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
        ASSERT_TRUE(go != nullptr);
        sv.onNavResult(go->nav_id, true, "", 1100);
        cmds = sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
        ASSERT_TRUE(sv.opEnded());
        const SvCommand* nm = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(nm != nullptr && nm->name == "rtl");
        cmds = sv.onOpEndLaneDrained(2100);
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);   // still armed
        cmds = sv.onVehicleDisarmed(3000);
        ASSERT_TRUE(sv.engineState() == SvEngineState::COMPLETED);
        ASSERT_TRUE(hasJournalContaining(cmds, "op ended"));
    }

    // hybrid already disarmed (the S12 exception kept the run up):
    // the drain completes it at once - no second disarm needed
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetHybridPackage(Json::object({{"*", "hold"}})));
        sv.onFcMode("loiter", false, false, 500);   // known disarmed
        sv.onStart("run-h", 1000);                  // disarm lands pre-start
        std::vector<SvCommand> cmds =
            sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
        ASSERT_TRUE(sv.opEnded());
        cmds = sv.onOpEndLaneDrained(2100);
        ASSERT_TRUE(sv.engineState() == SvEngineState::COMPLETED);
        ASSERT_TRUE(hasJournalContaining(cmds, "already disarmed"));
    }

    // a disarm while the run is NOT ended still keeps a sensor package
    // alive (the S12 exception is unchanged before the end)
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetHybridPackage(Json::object({{"*", "hold"}})));
        sv.onStart("run-h", 1000);
        std::vector<SvCommand> cmds = sv.onVehicleDisarmed(2000);
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
        ASSERT_TRUE(hasJournalContaining(cmds, "sensor lane continues"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// the peer_lost handler: rtl/land -> NavMode + PAUSED handler:peer_lost,
// continue/hold_gates journal-only; once per run, only while RUNNING
static bool test_p4a11_peer_lost ()
{
    std::cout << "Testing: P4A-11 peer_lost handler..." << std::endl;

    // rtl: fires once on the local sys.peer_lost, pauses the run
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases(),
            Json::array({"payload.dropped"}),
            Json::object({{"peer_lost", "rtl"}})));
        sv.onStart("run-1", 1000);
        std::vector<SvCommand> cmds = sv.onEvent("sys.peer_lost",
            Json::object({{"party", "u3"}, {"role", "scout"}}), "self", 2000);
        ASSERT_TRUE(hasJournalContaining(cmds, "handler peer_lost fired"));
        const SvCommand* nm = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(nm != nullptr && nm->name == "rtl");
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        ASSERT_EQ(sv.pauseReason(), "handler:peer_lost");
        // a second lost peer does not re-fire (once per run; the run is
        // also PAUSED now - either way nothing happens)
        cmds = sv.onEvent("sys.peer_lost",
            Json::object({{"party", "u4"}}), "self", 3000);
        ASSERT_FALSE(hasJournalContaining(cmds, "handler peer_lost"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
    }

    // hold_gates / continue: journal only - no FC command, no pause;
    // once-per-run still applies while RUNNING
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases(),
            Json::array({"payload.dropped"}),
            Json::object({{"peer_lost", "hold_gates"}})));
        sv.onStart("run-1", 1000);
        std::vector<SvCommand> cmds = sv.onEvent("sys.peer_lost",
            Json::object({{"party", "u3"}}), "self", 2000);
        ASSERT_TRUE(hasJournalContaining(cmds, "handler peer_lost fired"));
        ASSERT_TRUE(hasJournalContaining(cmds, "hold_gates"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_MODE), 0);
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
        cmds = sv.onEvent("sys.peer_lost",
            Json::object({{"party", "u4"}}), "self", 3000);
        ASSERT_FALSE(hasJournalContaining(cmds, "handler peer_lost fired"));
    }

    // not fired while PAUSED: the handler stays armed and fires on the
    // next loss seen while RUNNING
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases(),
            Json::array({"payload.dropped"}),
            Json::object({{"peer_lost", "land"}})));
        sv.onFcMode("auto", true, true, 500);        // armed + flying
        sv.onStart("run-1", 1000);
        sv.onPause();                                 // operator pause
        std::vector<SvCommand> cmds = sv.onEvent("sys.peer_lost",
            Json::object({{"party", "u3"}}), "self", 2000);
        ASSERT_FALSE(hasJournalContaining(cmds, "handler peer_lost"));
        sv.onResume(2500);
        cmds = sv.onEvent("sys.peer_lost",
            Json::object({{"party", "u3"}}), "self", 3000);
        ASSERT_TRUE(hasJournalContaining(cmds, "handler peer_lost"));
        const SvCommand* nm = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(nm != nullptr && nm->name == "land");
        ASSERT_EQ(sv.pauseReason(), "handler:peer_lost");
    }

    // a package without the handler: nothing fires
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        sv.onStart("run-1", 1000);
        std::vector<SvCommand> cmds = sv.onEvent("sys.peer_lost",
            Json::object({{"party", "u3"}}), "self", 2000);
        ASSERT_TRUE(hasJournalContaining(cmds, "handler peer_lost fired"));
        ASSERT_TRUE(hasJournalContaining(cmds, "-> continue"));
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// fleet comm_lost: server down AND no bound peer heard for
// sv_comm_lost_s; a peer still heard means not isolated
static bool test_p4a11_fleet_comm_lost ()
{
    std::cout << "Testing: P4A-11 fleet comm_lost (server + peer silence)..." << std::endl;

    // a bound peer still heard -> not comm-lost even past the threshold
    {
        CSupervisorCore sv;
        sv.setCommLostS(20);
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases(),
            Json::array({"payload.dropped"}),
            Json::object({{"comm_lost", "rtl"}})));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 0);
        sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id,
                       true, "", 100);
        sv.onFcCurrent(1, 200);                      // activation confirmed
        sv.onCommLine(false, 500);                   // server link down
        sv.setPeerHeardMs(10000);                    // a bound peer heard
        cmds = sv.onTick(21000);
        // server down 20.5 s but the last roster is 11 s old -> not isolated
        ASSERT_FALSE(hasJournalContaining(cmds, "handler comm_lost"));
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
        // the peer goes silent past the same threshold -> fires, and the
        // journal says which condition held
        sv.setPeerHeardMs(20000);
        cmds = sv.onTick(41000);                     // server 40.5 s, peer 21 s
        ASSERT_TRUE(hasJournalContaining(cmds, "handler comm_lost"));
        ASSERT_TRUE(hasJournalContaining(cmds, "peer"));
        const SvCommand* nm = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(nm != nullptr && nm->name == "rtl");
    }

    // no bound peer ever heard: the server-down rule alone applies
    {
        CSupervisorCore sv;
        sv.setCommLostS(20);
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases(),
            Json::array({"payload.dropped"}),
            Json::object({{"comm_lost", "land"}})));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 0);
        sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id,
                       true, "", 100);
        sv.onFcCurrent(1, 200);
        sv.onCommLine(false, 500);                   // peers: none (-1)
        cmds = sv.onTick(21000);
        ASSERT_TRUE(hasJournalContaining(cmds, "handler comm_lost"));
        const SvCommand* nm = findCmd(cmds, SvCmdKind::NAV_MODE);
        ASSERT_TRUE(nm != nullptr && nm->name == "land");
    }

    // non-fleet package: unchanged - server down alone is comm_lost even
    // with a peer-heard stamp (the field is ignored off a fleet package)
    {
        CSupervisorCore sv;
        sv.setCommLostS(20);
        sv.onPackageLoaded(loadP210Package(Json::object({{"comm_lost", "rtl"}})));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 0);
        sv.onNavResult(findCmd(cmds, SvCmdKind::NAV_GOTO)->nav_id,
                       true, "", 100);
        sv.onFcCurrent(1, 200);
        sv.onCommLine(false, 500);
        sv.setPeerHeardMs(20999);                    // ignored on a solo pkg
        cmds = sv.onTick(21000);
        ASSERT_TRUE(hasJournalContaining(cmds, "handler comm_lost"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// phase + op-end persistence: ph / oend / phases ride the run file and
// an ended run keeps suppressing activations after a restore
static bool test_p4a11_persist ()
{
    std::cout << "Testing: P4A-11 phase/op-end persistence..." << std::endl;

    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        sv.onStart("run-1", 1000);
        sv.onEvent("phone.signal", Json::object(), "u1", 2000);
        sv.onEvent("payload.dropped", Json::object(), "u1", 3000);
        const Json_de j = sv.serializeRunState(nullptr, 1700000000, 60000);
        ASSERT_EQ(j.value("ph", ""), "recovery");
        ASSERT_TRUE(j.value("oend", false));
        ASSERT_TRUE(j.contains("phases") && j["phases"].is_array());
        ASSERT_EQ(j["phases"].size(), 3u);   // staging+localize+recovery

        // restore: phase and end state survive; nothing re-enters. MP-0521:
        // the post-end recovery lane survives the restore too - a declared
        // event still activates a static mission
        CSupervisorCore sv2;
        sv2.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        sv2.onRestoreRun(j, "auto", true, true, 1, "", 60000);
        ASSERT_EQ(sv2.phaseId(), "recovery");
        ASSERT_TRUE(sv2.opEnded());
        std::vector<SvCommand> cmds =
            sv2.onEvent("ev.alert", Json::object(), "u1", 61000);
        ASSERT_TRUE(hasJournalContaining(cmds,
                                       "post-end trigger ev.alert -> mission alert"));
        cmds = sv2.onEvent("phone.signal", Json::object(), "u1", 62000);
        ASSERT_FALSE(hasJournalContaining(cmds, "PHASE"));
        // and the restored ended run still completes on disarm
        cmds = sv2.onVehicleDisarmed(63000);
        ASSERT_TRUE(sv2.engineState() == SvEngineState::COMPLETED);
    }

    // a wrong-typed field aborts the restore into READY - no crash, no
    // unexpected transition
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        Json j = sv.serializeRunState(nullptr, 1700000000, 60000);
        j["oend"] = "yes";                      // wrong type
        sv.onStart("run-1", 1000);              // a live run exists for the file
        CSupervisorCore sv2;
        sv2.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        std::vector<SvCommand> cmds =
            sv2.onRestoreRun(j, "auto", true, true, 1, "", 60000);
        ASSERT_TRUE(sv2.engineState() == SvEngineState::READY);
        ASSERT_TRUE(hasJournalContaining(cmds, "restore aborted"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// D12 (MP-0439): the run file's seen[] rows carry 64-bit times - a fleet
// stamp above 2^31 ms must survive save + restore intact, not truncate
// through a 32-bit reader
static bool test_d12_restore_int64_times ()
{
    std::cout << "Testing: D12 restore - 64-bit seen times..." << std::endl;

    const int64_t big_at_ms    = 3000000000LL;   // > 2^31 mono ms
    const int64_t big_fleet_ms = 4000000000LL;   // > 2^31 fleet ms

    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        sv.onStart("run-1", 1000);
        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = big_fleet_ms;
        sv.onEvent("ev.alert", Json::object(), "u1", big_at_ms, meta);
        const Json_de j = sv.serializeRunState(nullptr, 1700000000, big_at_ms);
        ASSERT_TRUE(j.contains("seen") && j["seen"].is_array() &&
                    j["seen"].size() == 1u);
        ASSERT_EQ(j["seen"][0]["at"].get<int64_t>(), big_at_ms);
        ASSERT_EQ(j["seen"][0]["t"].get<int64_t>(),  big_fleet_ms);

        CSupervisorCore sv2;
        sv2.onPackageLoaded(loadFleetPackage(Json::object(), fleetPhases()));
        sv2.onRestoreRun(j, "auto", true, true, 1, "", big_at_ms + 1000);
        ASSERT_EQ(sv2.eventSeen().size(), 1u);
        ASSERT_EQ(sv2.eventSeen()[0].at_ms, big_at_ms);
        ASSERT_EQ(sv2.eventSeen()[0].fleet_time_ms, big_fleet_ms);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ P4B-04

// the fake ctx provider (world-model target + vehicle snapshot) the
// template's when/precheck/gen expressions consult
class FakeInstCtx final : public ISvInstCtx
{
    public:
        std::map<std::string, Json> targets;    // tid -> world-model entry
        Json self = Json::object();
        Json_de svInstTargetJson (const std::string& tid) const override
        {
            const auto it = targets.find(tid);
            return (it != targets.end()) ? it->second : Json_de(nullptr);
        }
        Json_de svInstSelfJson () const override { return self; }
};

// static op.start mission "main" + one event-triggered orbit template
// (when on the target class, once_per target)
static const char* TEST_PACKAGE_P4B04 = R"json(
{
  "schema": "de.package/2.3",
  "op": "dyn_op",
  "role": "scout",
  "vehicle": { "type": "copter" },
  "requires": [],
  "area": [[30.0, 31.0], [30.01, 31.0], [30.01, 31.01], [30.0, 31.01]],
  "params": { "survey": true },
  "fc_items": [
    { "c": 22, "ft": 3, "mv": [0,0,0,0,0,0,30] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,30.1,31.1,50] },
    { "c": 19, "ft": 3, "mv": [120,0,0,0,30.1,31.1,50] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,30.1,31.1,50] }
  ],
  "missions": {
    "main": {
      "trigger": { "type": "op.start" },
      "priority": 0,
      "segment": { "start": 1, "end": 4 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    }
  },
  "manifest": [
    { "seq": 1, "mission": "main", "step": "w",   "kind": "nav.wp" },
    { "seq": 2, "mission": "main", "step": "end", "kind": "end.hold" },
    { "seq": 3, "mission": "main", "step": "end", "kind": "end.contingency" },
    { "seq": 4, "mission": "main", "step": "end", "kind": "end.guard" }
  ],
  "templates": {
    "orbit_track": {
      "trigger": { "type": "event", "event": "sys.target_new",
                   "when": "${target.cls == 'person'}",
                   "once_per": "target" },
      "priority": 5,
      "precheck": [],
      "approval": "auto",
      "transit": false,
      "gen": { "type": "orbit",
               "params": { "center": "${target.pos}", "r": 30,
                           "turns": 2, "alt": 40 } },
      "each_point": { "actions": [] },
      "post_items": [
        { "c": 19, "ft": 3, "mv": [120,0,0,0,0,0,0] },
        { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
        { "c": 17, "ft": 3, "mv": [0,0,0,0,0,0,0] }
      ],
      "post_rows": [
        { "seq": 1, "mission": "orbit_track", "step": "end", "kind": "end.hold" },
        { "seq": 2, "mission": "orbit_track", "step": "end", "kind": "end.contingency" },
        { "seq": 3, "mission": "orbit_track", "step": "end", "kind": "end.guard" }
      ],
      "end_state": "hold",
      "end_backstop": { "timeout": 120, "then": "rtl" }
    }
  },
  "events": { "sys.target_new": {} },
  "handlers": {},
  "hash": "sha256:0000"
})json";


static SvPackage loadP4b04Package ()
{
    return svPackageFromJson(Json::parse(TEST_PACKAGE_P4B04));
}


// P4A-11: an allocation/takeover activation that resolves after OP_END
// is refused - the p4b10_b sweep saw an idle searcher on its op-end RTL
// take over a released sector and fly it in AUTO
bool test_p4a11_no_alloc_activation_after_op_end ()
{
    std::cout << "Testing: P4A-11 no alloc/takeover activation after OP_END..."
              << std::endl;
    FakeInstCtx ictx;
    ictx.self = Json::parse(R"({"pos":[30.0,31.0,42],"bat":80,"role":"scout","party":"u1","alt_layer":0})");
    ictx.targets["d1"] = Json::parse(
        R"({"tid":"d1","cls":"person","pos":[30.001,31.001],"unc_m":2.0,"conf":0.9,"st":"confirmed","members":["x"],"srcs":["u2"]})");

    Json j = Json::parse(TEST_PACKAGE_P4B04);
    j["op_hash"] = "sha256:op-p4a11";
    j["fleet"] = Json::object({
        {"roles", Json::object({{"scout", 1}})},
        {"end", Json::object({{"on", Json::array({"payload.dropped"})},
                              {"then", Json::object({{"*", "rtl"}})}})}});
    CSupervisorCore sv;
    sv.setInstCtx(&ictx);
    sv.onPackageLoaded(svPackageFromJson(j));
    sv.onStart("run-1", 1000);
    sv.onNavResult(sv.pendingNavId(), true, "", 1100);
    sv.onEvent("payload.dropped", Json::object(), "u1", 2000);
    ASSERT_TRUE(sv.opEnded());

    const Json event = {{"type", "takeover"}, {"id", "tko:a1:0:1"}};
    std::vector<SvCommand> cmds =
        sv.onAllocActivate("orbit_track", event, Json::object(), 3000);
    ASSERT_TRUE(hasJournalContaining(
        cmds, "alloc activation of orbit_track suppressed (op ended)"));
    ASSERT_FALSE(hasJournalContaining(cmds, "GEN orbit_track"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
    ASSERT_TRUE(sv.activeMissionId() != "orbit_track|tko:a1:0:1");

    std::cout << "passed" << std::endl;
    return true;
}


// D8: an allocated template on the event-less op.start trigger - the
// allocation id must differ between two runs of the same package.
static const char* TEST_PACKAGE_D8 = R"json(
{
  "schema": "de.package/2.3",
  "op": "alloc_op",
  "role": "scout",
  "vehicle": { "type": "copter" },
  "requires": [],
  "area": [[30.0, 31.0], [30.01, 31.0], [30.01, 31.01], [30.0, 31.01]],
  "params": {},
  "fc_items": [
    { "c": 22, "ft": 3, "mv": [0,0,0,0,0,0,30] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,30.1,31.1,50] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,30.1,31.1,50] }
  ],
  "missions": {
    "main": {
      "trigger": { "type": "manual" },
      "priority": 0,
      "segment": { "start": 1, "end": 4 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    }
  },
  "manifest": [
    { "seq": 1, "mission": "main", "step": "w",   "kind": "nav.wp" },
    { "seq": 2, "mission": "main", "step": "end", "kind": "end.hold" },
    { "seq": 3, "mission": "main", "step": "end", "kind": "end.contingency" },
    { "seq": 4, "mission": "main", "step": "end", "kind": "end.guard" }
  ],
  "templates": {
    "survey_zone": {
      "trigger": { "type": "op.start" },
      "priority": 5,
      "precheck": [],
      "approval": "auto",
      "allocate": { "policy": "partition", "split": "strips",
                    "region": "${op.area}", "max_n": 3,
                    "bid_window_s": 1 },
      "gen": { "type": "survey",
               "params": { "region": "${alloc.sector}", "alt": 40 } },
      "each_point": { "actions": [] },
      "post_items": [
        { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
        { "c": 17, "ft": 3, "mv": [0,0,0,0,0,0,0] }
      ],
      "post_rows": [
        { "seq": 1, "mission": "survey_zone", "step": "end", "kind": "end.hold" },
        { "seq": 2, "mission": "survey_zone", "step": "end", "kind": "end.contingency" },
        { "seq": 3, "mission": "survey_zone", "step": "end", "kind": "end.guard" }
      ],
      "end_state": "hold",
      "end_backstop": { "timeout": 120, "then": "rtl" }
    }
  },
  "events": {},
  "handlers": {},
  "hash": "sha256:0000"
})json";


// D8: two runs of the same package with a template that has no event id
// both bid and allocate. Before the fix the aid was "<mid>|<mid>|<eid|0>"
// in every run - the second run's begin found the first run's state with
// own_bid set and never bid again.
bool test_d8_alloc_aid_run_scoped ()
{
    std::cout << "Testing: D8 alloc aid carries the run id..." << std::endl;

    // stands in for the IO layer's m_alloc: the table is not reset
    // between runs, so a re-used aid hits the own_bid guard
    alloc::CSvAlloc table;
    std::vector<Json> published;
    std::vector<Json> activations;
    alloc::SvAllocHooks hooks;
    hooks.inst_ctx = [] (const Json&)
    {
        return Json{{"event", nullptr}, {"target", nullptr},
                    {"self", Json{{"pos", Json::array({30.0, 31.0, 42.0})},
                                  {"bat", 80}, {"party", "u1"}}},
                    {"op", Json{{"area", Json::array({Json::array({30.0, 31.0}),
                                                     Json::array({30.01, 31.0}),
                                                     Json::array({30.01, 31.01}),
                                                     Json::array({30.0, 31.01})})},
                                {"params", Json::object()}}}};
    };
    hooks.alt_layers = [] () { return Json{{"base", 40.0}, {"step", 20.0}}; };
    hooks.publish = [&published] (const std::string& n, const Json& p)
    {
        published.push_back(Json{{"n", n}, {"p", p}});
    };
    // the activated sector reports itself as the active mission so the
    // CLAIMED state's retry path does not fire a second activate
    std::string active_instance;
    hooks.active_mission = [&active_instance] () { return active_instance; };
    hooks.activate = [&activations, &active_instance] (
                         const std::string& mid, const Json& event,
                         const Json& alloc_ctx, const std::string&)
    {
        activations.push_back(Json{{"mid", mid}, {"alloc", alloc_ctx}});
        std::string eid = "0";
        if (event.is_object() && event.contains("id") &&
            event["id"].is_string())
            eid = event["id"].get<std::string>();
        active_instance = mid + "|" + eid;
        return std::vector<SvCommand>{};
    };
    hooks.self_party = [] () { return std::string("u1"); };
    hooks.flight_capable = [] () { return true; };
    table.bind(hooks);

    auto countPublished = [&published] (const std::string& n)
    {
        int c = 0;
        for (const Json& e : published) if (e["n"] == n) ++c;
        return c;
    };
    auto feedBegin = [&] (const Json& begin, const int64_t now_ms)
    {
        std::vector<SvCommand> acmds;
        table.onBegin(begin.value("aid", ""), "survey_zone", begin["event"],
                      begin["alloc"], begin.value("cur_prio", 0),
                      begin.value("idle", false), now_ms, acmds);
        // sole bidder: the coordinator publishes + accepts its own
        // assign at window (1 s) + coord delay (1 s)
        table.onTick(now_ms + 2000, acmds);
    };

    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_D8)));

    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    Json begin1(nullptr);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::ALLOC_BEGIN) begin1 = c.payload;
    ASSERT_TRUE(begin1.is_object());
    const std::string aid1 = begin1.value("aid", "");
    ASSERT_FALSE(aid1.empty());
    feedBegin(begin1, 1000);
    ASSERT_EQ(countPublished("sys.alloc.bid"), 1);
    ASSERT_EQ(activations.size(), 1u);

    sv.onStop();
    sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_D8)));
    cmds = sv.onStart("run-2", 5000);
    Json begin2(nullptr);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::ALLOC_BEGIN) begin2 = c.payload;
    ASSERT_TRUE(begin2.is_object());
    const std::string aid2 = begin2.value("aid", "");
    ASSERT_FALSE(aid2.empty());
    feedBegin(begin2, 5000);
    ASSERT_EQ(countPublished("sys.alloc.bid"), 2);   // run 2 bids again
    ASSERT_EQ(activations.size(), 2u);               // and allocates again
    ASSERT_TRUE(aid2 != aid1);                       // the aid is run-scoped

    std::cout << "passed" << std::endl;
    return true;
}


// D11a: two detections of the same event while PAUSED must replay their
// own envelopes on resume. Before the fix the queue kept names only, so
// each replay resolved newestEventSeen(name) - both detections played
// back the newest target and the first detection was lost.
bool test_d11a_paused_queue_envelopes ()
{
    std::cout << "Testing: D11a paused queue replays each envelope..."
              << std::endl;

    FakeInstCtx ictx;
    ictx.self = Json::parse(R"({"pos":[30.0,31.0,42],"bat":80,"role":"scout","party":"u1","alt_layer":0})");
    // both detections pass the template's person gate
    ictx.targets["d1"] = Json::parse(
        R"({"tid":"d1","cls":"person","pos":[30.001,31.001],"unc_m":2.0,"conf":0.9,"st":"confirmed","members":["x"],"srcs":["u2"]})");
    ictx.targets["d2"] = Json::parse(
        R"({"tid":"d2","cls":"person","pos":[30.002,31.002],"unc_m":2.0,"conf":0.9,"st":"confirmed","members":["x"],"srcs":["u2"]})");

    CSupervisorCore sv;
    sv.setInstCtx(&ictx);
    sv.onPackageLoaded(loadP4b04Package());
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    sv.onNavResult(sv.pendingNavId(), true, "", 1100);
    sv.onFcCurrent(1, 1200);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_EQ(sv.activeMissionId(), "main");

    sv.onPause();
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);

    {
        SvEventMeta meta; meta.id = "e-p1"; meta.fleet_time_ms = 5000;
        cmds = sv.onEvent("sys.target_new", Json::object({{"tid","d1"}}),
                          "u2", 2000, meta);
        ASSERT_TRUE(hasJournalContaining(cmds, "queued while paused"));
    }
    {
        SvEventMeta meta; meta.id = "e-p2"; meta.fleet_time_ms = 5001;
        cmds = sv.onEvent("sys.target_new", Json::object({{"tid","d2"}}),
                          "u2", 2100, meta);
        ASSERT_TRUE(hasJournalContaining(cmds, "queued while paused"));
    }

    sv.onFcMode("auto", true, true, 2900);
    cmds = sv.onResume(3000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    // the first-queued detection owns the lane: orbit_track instantiates
    // on envelope e-p1 / target d1, not on the newest detection d2
    ASSERT_TRUE(hasJournalContaining(cmds, "GEN orbit_track"));
    ASSERT_EQ(sv.activeMissionId(), "orbit_track|e-p1");
    ASSERT_TRUE(sv.onceKeys().count("orbit_track|target|d1") == 1);
    // the second replay resolves d2 but loses on equal priority - its
    // once key stays free
    ASSERT_TRUE(sv.onceKeys().count("orbit_track|target|d2") == 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p4b04_template_lifecycle ()
{
    std::cout << "Testing: P4B-04 template gate -> instantiate -> preempt "
                 "-> once + persist..." << std::endl;

    FakeInstCtx ictx;
    ictx.self = Json::parse(R"({"pos":[30.0,31.0,42],"bat":80,"role":"scout","party":"u1","alt_layer":0})");
    ictx.targets["d1"] = Json::parse(
        R"({"tid":"d1","cls":"person","pos":[30.001,31.001],"unc_m":2.0,"conf":0.9,"st":"confirmed","members":["x"],"srcs":["u2"]})");
    ictx.targets["d2"] = Json::parse(
        R"({"tid":"d2","cls":"car","pos":[30.002,31.002],"conf":0.7})");

    CSupervisorCore sv;
    sv.setInstCtx(&ictx);
    sv.onPackageLoaded(loadP4b04Package());
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    sv.onNavResult(sv.pendingNavId(), true, "", 1100);
    sv.onFcCurrent(1, 1200);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_EQ(sv.activeMissionId(), "main");

    // `when` false (target d2 is a car): silently filtered - no goto, no
    // journal, the static mission keeps running and the once key is NOT
    // consumed
    {
        SvEventMeta meta; meta.id = "e2"; meta.fleet_time_ms = 5000;
        cmds = sv.onEvent("sys.target_new", Json::object({{"tid","d2"}}),
                          "u2", 2000, meta);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        ASSERT_FALSE(hasJournalContaining(cmds, "GEN"));
        ASSERT_TRUE(sv.onceKeys().empty());
        ASSERT_EQ(sv.activeMissionId(), "main");
    }

    // `when` true: the template instantiates a dynamic segment and
    // preempts main (priority 5 > 0)
    {
        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        cmds = sv.onEvent("sys.target_new", Json::object({{"tid","d1"}}),
                          "u2", 3000, meta);
        ASSERT_TRUE(hasJournalContaining(cmds, "GEN orbit_track"));
        ASSERT_TRUE(hasJournalContaining(cmds,
                    "activating mission orbit_track|e1"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        const SvCommand* go = findCmd(cmds, SvCmdKind::NAV_GOTO);
        ASSERT_TRUE(go != nullptr);
        ASSERT_EQ(go->seq, 6);          // appended after the 5 static items
        ASSERT_EQ(sv.activeMissionId(), "orbit_track|e1");
        ASSERT_EQ(sv.dynamicSegments().size(), 1u);
        const SvDynamicSegment& seg = sv.dynamicSegments()[0];
        ASSERT_EQ(seg.instance_key, "orbit_track|e1");
        ASSERT_EQ(seg.seg_start, 6);
        ASSERT_TRUE(seg.hash.find("sha256:") == 0);
        ASSERT_TRUE(seg.trigger_event.is_object());   // ctx.event kept
        // the once key for the TARGET is consumed only on success
        ASSERT_TRUE(sv.onceKeys().count("orbit_track|target|d1") == 1);
        // main is preempted with its own resume point + trigger env
        ASSERT_EQ(sv.stack().size(), 1u);
        ASSERT_EQ(sv.stack()[0].mission, "main");
        // the injected mission is a synthetic dynamic record
        const auto dm = sv.package().missions.find("orbit_track|e1");
        ASSERT_TRUE(dm != sv.package().missions.end());
        ASSERT_TRUE(dm->second.is_dynamic);
        ASSERT_EQ(dm->second.dynamic_hash, seg.hash);
        ASSERT_EQ(dm->second.priority, 5);
        // the package rows/items were rebased into package space
        ASSERT_TRUE(sv.package().fc_items.size() > 5u);
        const SvRow* r = sv.package().rowBySeq(dm->second.seg_end);
        ASSERT_TRUE(r != nullptr);
        ASSERT_EQ(r->mission, "orbit_track|e1");
    }

    // a second event for the same target hits the consumed once key
    {
        SvEventMeta meta; meta.id = "e3"; meta.fleet_time_ms = 5002;
        cmds = sv.onEvent("sys.target_new", Json::object({{"tid","d1"}}),
                          "u2", 4000, meta);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        ASSERT_TRUE(hasJournalContaining(cmds,
                    "ONCE_SKIP orbit_track key=orbit_track|target|d1"));
    }

    // dynamic nav planning: never on the FC layout -> upload_start,
    // unless that exact instance is already loaded
    {
        const SvMission& dm = sv.package().missions.at("orbit_track|e1");
        SvLoadedSegment loaded;
        SvNavPlan plan = svNavPlanForSeqDynamic(dm, loaded, dm.seg_start);
        ASSERT_TRUE(plan.upload);
        ASSERT_EQ(plan.fc_seq, 1);
        loaded = svSegmentFor(dm);
        plan = svNavPlanForSeqDynamic(dm, loaded, dm.seg_start + 1);
        ASSERT_FALSE(plan.upload);
        ASSERT_EQ(plan.fc_seq, 2);
        // a different hash (stale segment on the FC) forces a re-upload
        loaded.hash = "sha256:deadbeef";
        plan = svNavPlanForSeqDynamic(dm, loaded, dm.seg_start + 1);
        ASSERT_TRUE(plan.upload);
    }

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p4b04_persist ()
{
    std::cout << "Testing: P4B-04 run file carries dyn/once/paged..." << std::endl;

    FakeInstCtx ictx;
    ictx.self = Json::parse(R"({"pos":[30.0,31.0,42],"bat":80,"role":"scout","party":"u1","alt_layer":0})");
    ictx.targets["d1"] = Json::parse(
        R"({"tid":"d1","cls":"person","pos":[30.001,31.001],"conf":0.9})");

    CSupervisorCore sv;
    sv.setInstCtx(&ictx);
    sv.onPackageLoaded(loadP4b04Package());
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    sv.onNavResult(sv.pendingNavId(), true, "", 1100);
    sv.onFcCurrent(1, 1200);
    SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
    cmds = sv.onEvent("sys.target_new", Json::object({{"tid","d1"}}),
                      "u2", 3000, meta);
    ASSERT_EQ(sv.dynamicSegments().size(), 1u);

    // the paged marker: the loaded segment is the dynamic instance
    const SvMission& dm = sv.package().missions.at("orbit_track|e1");
    const SvLoadedSegment paged = svSegmentFor(dm);
    const Json_de saved = sv.serializeRunState(&paged, 1700000000, 60000);
    ASSERT_TRUE(saved.contains("dyn") && saved["dyn"].is_array() &&
                saved["dyn"].size() == 1);
    ASSERT_EQ(saved["dyn"][0].value("ikey", ""), "orbit_track|e1");
    ASSERT_EQ(saved["dyn"][0].value("hash", ""), dm.dynamic_hash);
    ASSERT_TRUE(saved["dyn"][0].contains("items"));
    ASSERT_TRUE(saved.contains("once") && saved["once"].size() == 1);
    ASSERT_EQ(saved["once"][0].get<std::string>(), "orbit_track|target|d1");
    ASSERT_TRUE(saved["paged"].is_object());
    ASSERT_TRUE(saved["paged"].value("dyn", false));
    ASSERT_EQ(saved["paged"].value("key", ""), "orbit_track|e1");
    ASSERT_EQ(saved["paged"].value("hash", ""), dm.dynamic_hash);
    // the dynamic activation's trigger envelope is on the active entry
    ASSERT_TRUE(saved["active"].contains("trig"));

    // restore: a fresh core + package re-injects the segment BEFORE the
    // seq state is read (idempotent - bootResync + onRestoreRun both call)
    CSupervisorCore sv2;
    sv2.onPackageLoaded(loadP4b04Package());
    ASSERT_TRUE(sv2.dynamicSegments().empty());
    ASSERT_EQ(sv2.package().fc_items.size(), 5u);
    sv2.restoreDynamicSegments(saved);
    ASSERT_EQ(sv2.dynamicSegments().size(), 1u);
    ASSERT_EQ(sv2.dynamicSegments()[0].hash, dm.dynamic_hash);
    ASSERT_TRUE(sv2.package().missions.count("orbit_track|e1") == 1);
    ASSERT_EQ(sv2.package().fc_items.size(), sv.package().fc_items.size());
    sv2.restoreDynamicSegments(saved);          // idempotent
    ASSERT_EQ(sv2.dynamicSegments().size(), 1u);

    // corrupt entries are skipped, not fatal
    {
        Json_de bad = saved;
        bad["dyn"].push_back(Json_de{{"mis", ""}});   // no ikey/items
        CSupervisorCore sv3;
        sv3.onPackageLoaded(loadP4b04Package());
        sv3.restoreDynamicSegments(bad);
        ASSERT_EQ(sv3.dynamicSegments().size(), 1u);  // the good one only
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ P4B-09

// P4B-09 package: a start:"ground" + auto_launch role - the op.start
// mission main [1,6] holds an approval-gated drop action anchored on
// the nav.loiter seq 3, plus an approval:"operator" event template
static const char* TEST_PACKAGE_P4B09 = R"json(
{
  "schema": "de.package/2.3",
  "op": "drop_op",
  "role": "dropper",
  "role_start": "ground",
  "auto_launch": true,
  "vehicle": { "type": "copter" },
  "requires": [],
  "params": {},
  "fc_items": [
    { "c": 22, "ft": 3, "mv": [0,0,0,0,0,0,30] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,30.1,31.1,50] },
    { "c": 19, "ft": 3, "mv": [60,0,0,0,30.2,31.2,50] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,30.2,31.2,50] },
    { "c": 21, "ft": 3, "mv": [0,0,0,0,30.2,31.2,0] }
  ],
  "missions": {
    "main": {
      "trigger": { "type": "op.start" },
      "priority": 0,
      "segment": { "start": 1, "end": 6 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    }
  },
  "manifest": [
    { "seq": 1, "mission": "main", "step": "t",  "kind": "nav.takeoff" },
    { "seq": 2, "mission": "main", "step": "w1", "kind": "nav.wp" },
    { "seq": 3, "mission": "main", "step": "dh", "kind": "nav.loiter" },
    { "at_seq": 3, "on": "start", "mission": "main", "step": "dh",
      "kind": "action", "do": "payload.drop", "approval": "operator" },
    { "seq": 4, "mission": "main", "step": "end", "kind": "end.hold" },
    { "seq": 5, "mission": "main", "step": "end", "kind": "end.contingency" },
    { "seq": 6, "mission": "main", "step": "end", "kind": "end.guard" }
  ],
  "templates": {
    "drop_deliver": {
      "trigger": { "type": "event", "event": "ev.drop",
                   "once_per": "target" },
      "priority": 5,
      "precheck": [],
      "approval": "operator",
      "transit": false,
      "gen": { "type": "orbit",
               "params": { "center": "${target.pos}", "r": 30,
                           "turns": 1, "alt": 40 } },
      "each_point": { "actions": [] },
      "post_items": [
        { "c": 19, "ft": 3, "mv": [60,0,0,0,0,0,0] },
        { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
        { "c": 17, "ft": 3, "mv": [0,0,0,0,0,0,0] }
      ],
      "post_rows": [
        { "seq": 1, "mission": "drop_deliver", "step": "end", "kind": "end.hold" },
        { "seq": 2, "mission": "drop_deliver", "step": "end", "kind": "end.contingency" },
        { "seq": 3, "mission": "drop_deliver", "step": "end", "kind": "end.guard" }
      ],
      "end_state": "hold",
      "end_backstop": { "timeout": 120, "then": "rtl" }
    }
  },
  "events": { "ev.drop": {} },
  "handlers": {},
  "hash": "sha256:0000"
})json";


static SvPackage loadP4b09Package ()
{
    return svPackageFromJson(Json::parse(TEST_PACKAGE_P4B09));
}


// the disarmed launch gate: eligible role + site switch on -> an
// APPROVAL_REQ ("launch") replaces both the refusal and the goto; the
// grant emits NAV_LAUNCH; denial/abort keep the vehicle grounded
bool test_p4b09_launch_gate ()
{
    std::cout << "Testing: P4B-09 ground-start launch approval gate..." << std::endl;

    // eligible role, switch ON: no goto, a "launch" request instead
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(loadP4b09Package());
        sv.onFcMode("stabilize", false, false, 500);   // known disarmed

        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_LAUNCH), 0);
        const SvCommand* req = findCmd(cmds, SvCmdKind::APPROVAL_REQ);
        ASSERT_TRUE(req != nullptr);
        ASSERT_EQ(req->payload.value("kind", ""), "launch");
        ASSERT_EQ(req->payload.value("mission", ""), "main");
        ASSERT_EQ(req->payload.value("policy", ""), "operator");

        // the grant re-enters: NAV_LAUNCH (not NAV_GOTO) starts it
        cmds = sv.onActivationApproved("main", req->payload["ctx"],
                                       "launch", 1500);
        const SvCommand* nav = findCmd(cmds, SvCmdKind::NAV_LAUNCH);
        ASSERT_TRUE(nav != nullptr);
        ASSERT_EQ(nav->seq, 1);                      // segment start
        ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);

        // the final goto's ok resolves the activation normally
        cmds = sv.onNavResult(nav->nav_id, true, "", 2000);
        ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
        ASSERT_EQ(sv.activeMissionId(), "main");
        sv.onFcCurrent(1, 2100);
    }

    // denial: no nav command, the vehicle stays on the ground
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(loadP4b09Package());
        sv.onFcMode("stabilize", false, false, 500);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        ASSERT_TRUE(findCmd(cmds, SvCmdKind::APPROVAL_REQ) != nullptr);
        cmds = sv.onActivationDenied("main", "", 1500);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_LAUNCH), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "denied"));
        ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    }

    // the site switch OFF keeps the safe refusal (journaled, no request)
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadP4b09Package());      // default: false
        sv.onFcMode("stabilize", false, false, 500);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::APPROVAL_REQ), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_LAUNCH), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "auto-launch disabled"));
        ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    }

    // a role without the launch flags keeps the D7 refusal
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        Json j = Json::parse(TEST_PACKAGE_P4B09);
        j["role_start"] = "air";
        sv.onPackageLoaded(svPackageFromJson(j));
        sv.onFcMode("stabilize", false, false, 500);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::APPROVAL_REQ), 0);
        ASSERT_TRUE(hasJournalContaining(cmds,
                    "flight mission 'main' needs an armed vehicle"));
    }

    // a launch grant aborts softly while ACTIVATING (a refused step):
    // the run keeps running, no fault, a later trigger may retry
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(loadP4b09Package());
        sv.onFcMode("stabilize", false, false, 500);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        const SvCommand* req = findCmd(cmds, SvCmdKind::APPROVAL_REQ);
        ASSERT_TRUE(req != nullptr);
        cmds = sv.onActivationApproved("main", req->payload["ctx"],
                                       "launch", 1500);
        ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);
        cmds = sv.onActivationAborted("preflight: gps fix 1", 2000);
        ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
        ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
        ASSERT_TRUE(hasJournalContaining(cmds, "aborted"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// an approval-gated action anchored on a hold raises APPROVAL_REQ; the
// grant dispatches ONLY while the anchor item is still current
bool test_p4b09_action_gate ()
{
    std::cout << "Testing: P4B-09 hold-anchored action approval..." << std::endl;

    // grant while the hold is current -> DISPATCH_ACTION
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(loadP4b09Package());
        sv.onFcMode("auto", true, true, 100);        // armed + flying
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

        // arriving at the loiter raises the request instead of firing
        cmds = sv.onFcCurrent(3, 2000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        const SvCommand* req = findCmd(cmds, SvCmdKind::APPROVAL_REQ);
        ASSERT_TRUE(req != nullptr);
        ASSERT_EQ(req->payload.value("kind", ""), "action");
        ASSERT_EQ(req->payload.value("action", ""), "payload.drop");
        ASSERT_TRUE(hasJournalContaining(cmds, "awaits approval"));

        // the grant dispatches it (the hold is still current)
        cmds = sv.onActionApproved(req->payload["ctx"], 3000);
        const SvCommand* act = findCmd(cmds, SvCmdKind::DISPATCH_ACTION);
        ASSERT_TRUE(act != nullptr);
        ASSERT_TRUE(hasJournalContaining(cmds, "approved"));
    }

    // a grant after the hold expired drops the dispatch - fail-safe
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(loadP4b09Package());
        sv.onFcMode("auto", true, true, 100);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        cmds = sv.onFcCurrent(3, 2000);
        const SvCommand* req = findCmd(cmds, SvCmdKind::APPROVAL_REQ);
        ASSERT_TRUE(req != nullptr);
        sv.onFcCurrent(4, 2500);          // hold timed out, moved on
        cmds = sv.onActionApproved(req->payload["ctx"], 3000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "stale"));
    }

    // denial never dispatches
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(loadP4b09Package());
        sv.onFcMode("auto", true, true, 100);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        cmds = sv.onFcCurrent(3, 2000);
        ASSERT_TRUE(findCmd(cmds, SvCmdKind::APPROVAL_REQ) != nullptr);
        cmds = sv.onActionDenied("payload.drop",
                                 3);   // row index on this fixture
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "denied"));
    }

    // a gated action NOT anchored on a hold is refused outright
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        Json j = Json::parse(TEST_PACKAGE_P4B09);
        j["manifest"].push_back({{"at_seq", 2}, {"on", "start"},
                                 {"mission", "main"}, {"step", "w1"},
                                 {"kind", "action"}, {"do", "payload.bad"},
                                 {"approval", "operator"}});
        sv.onPackageLoaded(svPackageFromJson(j));
        sv.onFcMode("auto", true, true, 100);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        cmds = sv.onFcCurrent(2, 2000);      // seq 2 is nav.wp, no hold
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::APPROVAL_REQ), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "APPROVAL_REFUSED"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// a template's approval field gates the activation: the event raises an
// "activate" request; the grant instantiates (preempt path), denial
// consumes the once_per key so the trigger never re-raises
bool test_p4b09_template_approval ()
{
    std::cout << "Testing: P4B-09 template activation approval..." << std::endl;

    FakeInstCtx ictx;
    ictx.self = Json::parse(R"({"pos":[30.0,31.0,42],"bat":80,"role":"dropper","party":"u1","alt_layer":0})");
    ictx.targets["d1"] = Json::parse(
        R"({"tid":"d1","cls":"person","pos":[30.001,31.001],"conf":0.9})");

    // grant -> the template instantiates and preempts (prio 5 > 0)
    {
        CSupervisorCore sv;
        sv.setInstCtx(&ictx);
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(loadP4b09Package());
        sv.onFcMode("auto", true, true, 100);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        ASSERT_EQ(sv.activeMissionId(), "main");

        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        cmds = sv.onEvent("ev.drop", Json::object({{"tid","d1"}}),
                          "u2", 2000, meta);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 0);
        const SvCommand* req = findCmd(cmds, SvCmdKind::APPROVAL_REQ);
        ASSERT_TRUE(req != nullptr);
        ASSERT_EQ(req->payload.value("kind", ""), "activate");
        ASSERT_EQ(req->payload.value("mission", ""), "drop_deliver");
        ASSERT_TRUE(hasJournalContaining(cmds, "APPROVAL_REQUIRED"));

        // granted: the deferred ctx re-runs the whole gate and the
        // instance preempts
        cmds = sv.onActivationApproved("drop_deliver",
                                       req->payload["ctx"],
                                       "activate", 3000);
        ASSERT_TRUE(hasJournalContaining(cmds, "GEN drop_deliver"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
        ASSERT_EQ(sv.activeMissionId(), "drop_deliver|e1");
        ASSERT_EQ(sv.dynamicSegments().size(), 1u);
    }

    // denial consumes the once_per key - the same target never re-asks
    {
        CSupervisorCore sv;
        sv.setInstCtx(&ictx);
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(loadP4b09Package());
        sv.onFcMode("auto", true, true, 100);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);

        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        cmds = sv.onEvent("ev.drop", Json::object({{"tid","d1"}}),
                          "u2", 2000, meta);
        const SvCommand* req = findCmd(cmds, SvCmdKind::APPROVAL_REQ);
        ASSERT_TRUE(req != nullptr);
        cmds = sv.onActivationDenied("drop_deliver",
                        req->payload.value("once_key", ""), 2500);
        ASSERT_TRUE(hasJournalContaining(cmds, "denied"));
        ASSERT_TRUE(sv.onceKeys().count("drop_deliver|target|d1") == 1);
        ASSERT_EQ(sv.activeMissionId(), "main");

        // the same target's event hits the consumed key - no new request
        SvEventMeta meta2; meta2.id = "e9"; meta2.fleet_time_ms = 5002;
        cmds = sv.onEvent("ev.drop", Json::object({{"tid","d1"}}),
                          "u2", 4000, meta2);
        ASSERT_EQ(countKind(cmds, SvCmdKind::APPROVAL_REQ), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "ONCE_SKIP"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ MP-0518

// MP-0518 package: the P4B-09 ground-start layout, but the operation
// opts into automatic physical approval (params.allow_auto_physical)
// and the template's own approval is 'auto', gated by two prechecks
static const char* TEST_PACKAGE_MP0518 = R"json(
{
  "schema": "de.package/2.7",
  "op": "drop_op",
  "role": "dropper",
  "role_start": "ground",
  "auto_launch": true,
  "vehicle": { "type": "copter" },
  "requires": [],
  "params": { "allow_auto_physical": true },
  "fc_items": [
    { "c": 22, "ft": 3, "mv": [0,0,0,0,0,0,30] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,30.1,31.1,50] },
    { "c": 19, "ft": 3, "mv": [60,0,0,0,30.2,31.2,50] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,30.2,31.2,50] },
    { "c": 21, "ft": 3, "mv": [0,0,0,0,30.2,31.2,0] }
  ],
  "missions": {
    "main": {
      "trigger": { "type": "op.start" },
      "priority": 0,
      "segment": { "start": 1, "end": 6 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    }
  },
  "manifest": [
    { "seq": 1, "mission": "main", "step": "t",  "kind": "nav.takeoff" },
    { "seq": 2, "mission": "main", "step": "w1", "kind": "nav.wp" },
    { "seq": 3, "mission": "main", "step": "dh", "kind": "nav.loiter" },
    { "seq": 4, "mission": "main", "step": "end", "kind": "end.hold" },
    { "seq": 5, "mission": "main", "step": "end", "kind": "end.contingency" },
    { "seq": 6, "mission": "main", "step": "end", "kind": "end.guard" }
  ],
  "templates": {
    "drop_deliver": {
      "trigger": { "type": "event", "event": "ev.drop",
                   "once_per": "target" },
      "priority": 5,
      "precheck": ["${self.bat >= 50}", "${self.role == 'dropper'}"],
      "approval": "auto",
      "transit": false,
      "gen": { "type": "orbit",
               "params": { "center": "${target.pos}", "r": 30,
                           "turns": 1, "alt": 40 } },
      "each_point": { "actions": [] },
      "post_items": [
        { "c": 19, "ft": 3, "mv": [60,0,0,0,0,0,0] },
        { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
        { "c": 17, "ft": 3, "mv": [0,0,0,0,0,0,0] }
      ],
      "post_rows": [
        { "seq": 1, "mission": "drop_deliver", "step": "end", "kind": "end.hold" },
        { "seq": 2, "mission": "drop_deliver", "step": "end", "kind": "end.contingency" },
        { "seq": 3, "mission": "drop_deliver", "step": "end", "kind": "end.guard" }
      ],
      "end_state": "hold",
      "end_backstop": { "timeout": 120, "then": "rtl" }
    }
  },
  "events": { "ev.drop": {} },
  "handlers": {},
  "hash": "sha256:0000"
})json";


static SvPackage loadMp0518Package ()
{
    return svPackageFromJson(Json::parse(TEST_PACKAGE_MP0518));
}


// MP-0518: params.allow_auto_physical + template approval 'auto' is the
// deliberate signed-plan path - every precheck must evaluate true, the
// decision and its evidence journal, and the launch rides the normal
// NAV_LAUNCH stepper. A false/error precheck, a missing opt-in or the
// site switch off all keep the vehicle disarmed.
bool test_mp0518_auto_launch ()
{
    std::cout << "Testing: MP-0518 signed-plan auto launch..." << std::endl;

    FakeInstCtx ictx;
    ictx.self = Json::parse(R"({"pos":[30.0,31.0,42],"bat":80,"role":"dropper","party":"u1","alt_layer":0})");
    ictx.targets["d1"] = Json::parse(
        R"({"tid":"d1","cls":"person","pos":[30.001,31.001],"conf":0.9})");

    // all prechecks true -> LAUNCH_AUTO with evidence, NAV_LAUNCH, no
    // approval request; the granted goto resolves the activation
    {
        CSupervisorCore sv;
        sv.setInstCtx(&ictx);
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(loadMp0518Package());
        sv.onFcMode("stabilize", false, false, 500);   // known disarmed

        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        // the op.start mission is not a template - it keeps the
        // operator launch approval
        ASSERT_TRUE(findCmd(cmds, SvCmdKind::APPROVAL_REQ) != nullptr);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_LAUNCH), 0);

        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        cmds = sv.onEvent("ev.drop", Json::object({{"tid","d1"}}),
                          "u2", 2000, meta);
        ASSERT_TRUE(hasJournalContaining(cmds, "LAUNCH_AUTO drop_deliver"));
        ASSERT_TRUE(hasJournalContaining(cmds, "evidence="));
        ASSERT_EQ(countKind(cmds, SvCmdKind::APPROVAL_REQ), 0);
        const SvCommand* nav = findCmd(cmds, SvCmdKind::NAV_LAUNCH);
        ASSERT_TRUE(nav != nullptr);
        ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);

        cmds = sv.onNavResult(nav->nav_id, true, "", 2500);
        ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
        ASSERT_EQ(sv.activeMissionId(), "drop_deliver|e1");
        ASSERT_EQ(sv.dynamicSegments().size(), 1u);
    }

    // a false precheck refuses the launch - disarmed, no request
    {
        FakeInstCtx low;
        low.self = Json::parse(R"({"pos":[30.0,31.0,42],"bat":10,"role":"dropper","party":"u1","alt_layer":0})");
        low.targets["d1"] = ictx.targets["d1"];
        CSupervisorCore sv;
        sv.setInstCtx(&low);
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(loadMp0518Package());
        sv.onFcMode("stabilize", false, false, 500);
        sv.onStart("run-1", 1000);

        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        std::vector<SvCommand> cmds = sv.onEvent("ev.drop",
            Json::object({{"tid","d1"}}), "u2", 2000, meta);
        ASSERT_TRUE(hasJournalContaining(cmds, "LAUNCH_AUTO_REFUSED drop_deliver"));
        ASSERT_TRUE(hasJournalContaining(cmds, "precheck=0"));
        ASSERT_TRUE(hasJournalContaining(cmds, "result=false"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_LAUNCH), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::APPROVAL_REQ), 0);
        ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    }

    // an expression error refuses the same way (fail-closed)
    {
        Json j = Json::parse(TEST_PACKAGE_MP0518);
        j["templates"]["drop_deliver"]["precheck"][1] = "${no_such_fn(1)}";
        FakeInstCtx ictx2;
        ictx2.self = ictx.self;
        ictx2.targets["d1"] = ictx.targets["d1"];
        CSupervisorCore sv;
        sv.setInstCtx(&ictx2);
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(svPackageFromJson(j));
        sv.onFcMode("stabilize", false, false, 500);
        sv.onStart("run-1", 1000);

        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        std::vector<SvCommand> cmds = sv.onEvent("ev.drop",
            Json::object({{"tid","d1"}}), "u2", 2000, meta);
        ASSERT_TRUE(hasJournalContaining(cmds, "LAUNCH_AUTO_REFUSED drop_deliver"));
        ASSERT_TRUE(hasJournalContaining(cmds, "precheck=1"));
        ASSERT_TRUE(hasJournalContaining(cmds, "result=error:"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_LAUNCH), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::APPROVAL_REQ), 0);
        ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    }

    // no opt-in: the same 'auto' template degrades to the operator
    // launch approval exactly like before
    {
        Json j = Json::parse(TEST_PACKAGE_MP0518);
        j["params"] = Json::object();
        CSupervisorCore sv;
        sv.setInstCtx(&ictx);
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(svPackageFromJson(j));
        sv.onFcMode("stabilize", false, false, 500);
        sv.onStart("run-1", 1000);

        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        std::vector<SvCommand> cmds = sv.onEvent("ev.drop",
            Json::object({{"tid","d1"}}), "u2", 2000, meta);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_LAUNCH), 0);
        const SvCommand* req = findCmd(cmds, SvCmdKind::APPROVAL_REQ);
        ASSERT_TRUE(req != nullptr);
        ASSERT_EQ(req->payload.value("kind", ""), "launch");
        ASSERT_EQ(req->payload.value("mission", ""), "drop_deliver");
        ASSERT_EQ(req->payload.value("policy", ""), "operator");
    }

    // the site switch off keeps the safe refusal even with the opt-in
    {
        CSupervisorCore sv;
        sv.setInstCtx(&ictx);
        sv.onPackageLoaded(loadMp0518Package());      // allow_auto_launch false
        sv.onFcMode("stabilize", false, false, 500);
        sv.onStart("run-1", 1000);

        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        std::vector<SvCommand> cmds = sv.onEvent("ev.drop",
            Json::object({{"tid","d1"}}), "u2", 2000, meta);
        ASSERT_TRUE(hasJournalContaining(cmds, "auto-launch disabled"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_LAUNCH), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::APPROVAL_REQ), 0);
        ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ MP-0519

// MP-0519: generated action prechecks ride the instantiated rows and run
// at the action anchor. A pass journals ACTION_ALLOW with the activation
// cause + evidence; a false/error refuses only that action. An approval
// grant re-runs them against the live context immediately before dispatch.
bool test_mp0519_action_prechecks ()
{
    std::cout << "Testing: MP-0519 action-anchor prechecks..." << std::endl;

    // ungated payload.release: pass on the first generated anchor, then
    // the live battery drops and the next anchor refuses - no dispatch there
    {
        FakeInstCtx ictx;
        ictx.self = Json::parse(R"({"pos":[30.0,31.0,42],"bat":80,"role":"scout","party":"u1","alt_layer":0})");
        ictx.targets["d1"] = Json::parse(
            R"({"tid":"d1","cls":"person","pos":[30.001,31.001],"conf":0.9})");
        Json j = Json::parse(TEST_PACKAGE_P4B04);
        j["schema"] = "de.package/2.7";
        j["templates"]["orbit_track"]["each_point"]["actions"] =
            Json::array({Json::object({{"on", "start"},
                                       {"do", "payload.release"},
                                       {"approval", "auto"},
                                       {"precheck", Json::array({"${self.bat >= 50}"})}})});

        CSupervisorCore sv;
        sv.setInstCtx(&ictx);
        sv.onPackageLoaded(svPackageFromJson(j));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        cmds = sv.onEvent("sys.target_new", Json::object({{"tid","d1"}}),
                          "u2", 2000, meta);
        ASSERT_EQ(sv.activeMissionId(), "orbit_track|e1");
        ASSERT_EQ(sv.dynamicSegments().size(), 1u);
        bool row_carries_precheck = false;
        for (const SvRow& row : sv.dynamicSegments()[0].rows)
            if (row.kind == "action" && row.hasExtra("precheck") &&
                row.extra["precheck"].is_array() &&
                row.extra["precheck"].size() == 1u)
                row_carries_precheck = true;
        ASSERT_TRUE(row_carries_precheck);

        const int gs = sv.dynamicSegments()[0].seg_start;
        sv.onNavResult(sv.pendingNavId(), true, "", 3000);
        cmds = sv.onFcCurrent(gs, 4000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 1);
        ASSERT_TRUE(hasJournalContaining(cmds, "ACTION_ALLOW payload.release"));
        ASSERT_TRUE(hasJournalContaining(cmds, "cause=e1/u2"));
        ASSERT_TRUE(hasJournalContaining(cmds, "stage=anchor"));
        ASSERT_TRUE(hasJournalContaining(cmds, "\"self.bat\":80"));

        ictx.self["bat"] = 30;
        cmds = sv.onFcCurrent(gs + 1, 4100);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "ACTION_REFUSED payload.release"));
        ASSERT_TRUE(hasJournalContaining(cmds, "cause=e1/u2"));
        ASSERT_TRUE(hasJournalContaining(cmds, "result=false"));
        ASSERT_TRUE(hasJournalContaining(cmds, "\"self.bat\":30"));
    }

    // an expression error is a refusal too (fail closed, never a fault)
    {
        FakeInstCtx ictx;
        ictx.self = Json::parse(R"({"pos":[30.0,31.0,42],"bat":80,"role":"scout","party":"u1","alt_layer":0})");
        ictx.targets["d1"] = Json::parse(
            R"({"tid":"d1","cls":"person","pos":[30.001,31.001],"conf":0.9})");
        Json j = Json::parse(TEST_PACKAGE_P4B04);
        j["schema"] = "de.package/2.7";
        j["templates"]["orbit_track"]["each_point"]["actions"] =
            Json::array({Json::object({{"on", "start"},
                                       {"do", "payload.release"},
                                       {"approval", "auto"},
                                       {"precheck", Json::array({"${self.bat >}"})}})});

        CSupervisorCore sv;
        sv.setInstCtx(&ictx);
        sv.onPackageLoaded(svPackageFromJson(j));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        cmds = sv.onEvent("sys.target_new", Json::object({{"tid","d1"}}),
                          "u2", 2000, meta);
        const int gs = sv.dynamicSegments()[0].seg_start;
        sv.onNavResult(sv.pendingNavId(), true, "", 3000);
        cmds = sv.onFcCurrent(gs, 4000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "ACTION_REFUSED payload.release"));
        ASSERT_TRUE(hasJournalContaining(cmds, "result=error:syntax"));
        ASSERT_FALSE(hasJournalContaining(cmds, "FAULT"));
    }

    // approval-gated: the anchor pass raises the request; the target fact
    // then changes before the grant, so the immediate pre-dispatch re-check refuses it
    {
        FakeInstCtx ictx;
        ictx.self = Json::parse(R"({"pos":[30.0,31.0,42],"bat":80,"role":"scout","party":"u1","alt_layer":0})");
        ictx.targets["d1"] = Json::parse(
            R"({"tid":"d1","cls":"person","pos":[30.001,31.001],"conf":0.9})");
        Json j = Json::parse(TEST_PACKAGE_P4B04);
        j["schema"] = "de.package/2.7";
        j["templates"]["orbit_track"]["each_point"]["actions"] =
            Json::array({Json::object({{"on", "start"},
                                       {"do", "payload.release"},
                                       {"approval", "operator"},
                                       {"precheck", Json::array({"${self.bat >= 50}",
                                                                  "${target.conf >= 0.8}"})}})});

        CSupervisorCore sv;
        sv.setInstCtx(&ictx);
        sv.onPackageLoaded(svPackageFromJson(j));
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        cmds = sv.onEvent("sys.target_new", Json::object({{"tid","d1"}}),
                          "u2", 2000, meta);
        const int gs = sv.dynamicSegments()[0].seg_start;
        sv.onNavResult(sv.pendingNavId(), true, "", 3000);
        sv.onFcCurrent(gs, 3900);       // entry wp: not a hold, refused there
        cmds = sv.onFcCurrent(gs + 1, 4000);  // generated loiter hold
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        const SvCommand* req = findCmd(cmds, SvCmdKind::APPROVAL_REQ);
        ASSERT_TRUE(req != nullptr);
        ASSERT_TRUE(hasJournalContaining(cmds, "ACTION_ALLOW payload.release"));
        ASSERT_TRUE(hasJournalContaining(cmds, "stage=anchor"));

        ictx.targets["d1"]["conf"] = 0.2;   // live world fact changed
        cmds = sv.onActionApproved(req->payload["ctx"], 5000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "ACTION_REFUSED payload.release"));
        ASSERT_TRUE(hasJournalContaining(cmds, "stage=grant"));
        ASSERT_TRUE(hasJournalContaining(cmds, "cause=e1/u2"));
        ASSERT_TRUE(hasJournalContaining(cmds, "\"target.conf\":0.2"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ VG-04

// VG-04: a bare payload.* action row (no approval field) fails safe -
// the vehicle applies the documented schema default "operator" and the
// ordinary gated path runs: an approval request on a hold anchor, an
// APPROVAL_REFUSED otherwise. Non-payload rows and explicit "auto" are
// unchanged
bool test_vg04_approval_default ()
{
    std::cout << "Testing: VG-04 bare payload.* approval defaults to operator..." << std::endl;

    FakeInstCtx ictx;
    ictx.self = Json::parse(R"({"pos":[30.0,31.0,42],"bat":80,"role":"dropper","party":"u1","alt_layer":0})");
    ictx.targets["d1"] = Json::parse(
        R"({"tid":"d1","cls":"person","pos":[30.001,31.001],"conf":0.9})");

    // (a) bare payload.drop anchored on the nav.loiter hold (seq 3) ->
    // an approval request is raised, nothing dispatches, and the journal
    // shows the applied default
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        Json j = Json::parse(TEST_PACKAGE_P4B09);
        j["manifest"][3].erase("approval");     // bare payload.drop
        sv.onPackageLoaded(svPackageFromJson(j));
        sv.onFcMode("auto", true, true, 100);   // armed + flying
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

        cmds = sv.onFcCurrent(3, 2000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        const SvCommand* req = findCmd(cmds, SvCmdKind::APPROVAL_REQ);
        ASSERT_TRUE(req != nullptr);
        ASSERT_EQ(req->payload.value("action", ""), "payload.drop");
        ASSERT_TRUE(hasJournalContaining(cmds, "APPROVAL_DEFAULT"));
        ASSERT_TRUE(hasJournalContaining(cmds, "awaits approval"));
    }

    // (b) bare payload.drop anchored on a nav.wp (seq 2, not a hold) ->
    // APPROVAL_REFUSED, no dispatch, no request
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        Json j = Json::parse(TEST_PACKAGE_P4B09);
        j["manifest"][3].erase("approval");
        j["manifest"][3]["at_seq"] = 2;         // nav.wp - not a hold
        sv.onPackageLoaded(svPackageFromJson(j));
        sv.onFcMode("auto", true, true, 100);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        cmds = sv.onFcCurrent(2, 2000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::APPROVAL_REQ), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "APPROVAL_DEFAULT"));
        ASSERT_TRUE(hasJournalContaining(cmds, "APPROVAL_REFUSED"));
    }

    // (c) bare camera.capture (non-payload) on the same hold ->
    // dispatched, unchanged
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        Json j = Json::parse(TEST_PACKAGE_P4B09);
        j["manifest"][3].erase("approval");
        j["manifest"][3]["do"] = "camera.capture";
        sv.onPackageLoaded(svPackageFromJson(j));
        sv.onFcMode("auto", true, true, 100);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        cmds = sv.onFcCurrent(3, 2000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 1);
        ASSERT_EQ(countKind(cmds, SvCmdKind::APPROVAL_REQ), 0);
        ASSERT_FALSE(hasJournalContaining(cmds, "APPROVAL_DEFAULT"));
    }

    // (d) payload.drop with an explicit "auto" -> dispatched, unchanged
    {
        CSupervisorCore sv;
        sv.setAllowAutoLaunch(true);
        Json j = Json::parse(TEST_PACKAGE_P4B09);
        j["manifest"][3]["approval"] = "auto";
        sv.onPackageLoaded(svPackageFromJson(j));
        sv.onFcMode("auto", true, true, 100);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);
        cmds = sv.onFcCurrent(3, 2000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 1);
        ASSERT_EQ(countKind(cmds, SvCmdKind::APPROVAL_REQ), 0);
        ASSERT_FALSE(hasJournalContaining(cmds, "APPROVAL_DEFAULT"));
    }

    // (e) a template each_point action with a bare payload.release ->
    // the instantiated rows are gated: refused on the wp entry anchor,
    // an approval request on the gen.loiter anchor
    {
        CSupervisorCore sv;
        sv.setInstCtx(&ictx);
        sv.setAllowAutoLaunch(true);
        Json j = Json::parse(TEST_PACKAGE_P4B09);
        j["templates"]["drop_deliver"]["each_point"]["actions"] =
            Json::array({Json::object({{"on", "reached"},
                                       {"do", "payload.release"}})});
        sv.onPackageLoaded(svPackageFromJson(j));
        sv.onFcMode("auto", true, true, 100);
        std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
        sv.onNavResult(sv.pendingNavId(), true, "", 1100);
        sv.onFcCurrent(1, 1200);

        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        cmds = sv.onEvent("ev.drop", Json::object({{"tid","d1"}}),
                          "u2", 2000, meta);
        const SvCommand* req = findCmd(cmds, SvCmdKind::APPROVAL_REQ);
        ASSERT_TRUE(req != nullptr);
        cmds = sv.onActivationApproved("drop_deliver",
                                       req->payload["ctx"],
                                       "activate", 3000);
        ASSERT_EQ(sv.activeMissionId(), "drop_deliver|e1");
        ASSERT_EQ(sv.dynamicSegments().size(), 1u);
        const int gs = sv.dynamicSegments()[0].seg_start;
        sv.onNavResult(sv.pendingNavId(), true, "", 3500);

        // the gen.wp entry anchor is not a hold -> refused, no dispatch
        cmds = sv.onFcReached(gs, 4000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        ASSERT_TRUE(hasJournalContaining(cmds, "APPROVAL_DEFAULT"));
        ASSERT_TRUE(hasJournalContaining(cmds, "APPROVAL_REFUSED"));

        // the gen.loiter orbit anchor is a hold -> approval request
        cmds = sv.onFcReached(gs + 1, 4100);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        ASSERT_TRUE(findCmd(cmds, SvCmdKind::APPROVAL_REQ) != nullptr);
        ASSERT_TRUE(hasJournalContaining(cmds, "APPROVAL_DEFAULT"));
        ASSERT_TRUE(hasJournalContaining(cmds, "awaits approval"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ P4F-05

// P4F-05 package: the P4B-09 layout plus a "launch" block whose envelope
// area [30.00-30.05, 31.00-31.05] excludes the mission waypoints
// (30.1/31.1, 30.2/31.2) - a granted launch is refused by the route
// check before any upload
static const char* TEST_PACKAGE_P4F05 = R"json(
{
  "schema": "de.package/2.3",
  "op": "drop_op",
  "role": "dropper",
  "role_start": "ground",
  "auto_launch": true,
  "vehicle": { "type": "copter" },
  "requires": [],
  "params": {},
  "launch": {
    "envelope": {
      "sources": ["dropper","gcs"], "missions": ["main"],
      "area": [[30.0,31.0],[30.05,31.0],[30.05,31.05],[30.0,31.05]],
      "max_alt_m":120,"max_range_m":1500,"max_flight_s":600,
      "min_bat":60,"speed_mps":10,"valid_for_s":14400,"max_launches":2
    },
    "envelope_hash": "sha256:test"
  },
  "fc_items": [
    { "c": 22, "ft": 3, "mv": [0,0,0,0,0,0,30] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,30.1,31.1,50] },
    { "c": 19, "ft": 3, "mv": [60,0,0,0,30.2,31.2,50] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,30.2,31.2,50] },
    { "c": 21, "ft": 3, "mv": [0,0,0,0,30.2,31.2,0] }
  ],
  "missions": {
    "main": {
      "trigger": { "type": "op.start" },
      "priority": 0,
      "segment": { "start": 1, "end": 6 },
      "end_state": "hold",
      "end_backstop": { "timeout": 300, "then": "rtl" }
    }
  },
  "manifest": [
    { "seq": 1, "mission": "main", "step": "t",  "kind": "nav.takeoff" },
    { "seq": 2, "mission": "main", "step": "w1", "kind": "nav.wp" },
    { "seq": 3, "mission": "main", "step": "dh", "kind": "nav.loiter" },
    { "seq": 4, "mission": "main", "step": "end", "kind": "end.hold" },
    { "seq": 5, "mission": "main", "step": "end", "kind": "end.contingency" },
    { "seq": 6, "mission": "main", "step": "end", "kind": "end.guard" }
  ],
  "templates": {
    "noop": {
      "trigger": { "type": "event", "event": "ev.noop",
                   "once_per": "target" },
      "priority": 5,
      "precheck": [],
      "gen": { "type": "orbit",
               "params": { "center": "${target.pos}", "r": 30,
                           "turns": 1, "alt": 40 } },
      "each_point": { "actions": [] },
      "post_items": [
        { "c": 19, "ft": 3, "mv": [60,0,0,0,0,0,0] },
        { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
        { "c": 17, "ft": 3, "mv": [0,0,0,0,0,0,0] }
      ],
      "post_rows": [
        { "seq": 1, "mission": "noop", "step": "end", "kind": "end.hold" },
        { "seq": 2, "mission": "noop", "step": "end", "kind": "end.contingency" },
        { "seq": 3, "mission": "noop", "step": "end", "kind": "end.guard" }
      ],
      "end_state": "hold",
      "end_backstop": { "timeout": 120, "then": "rtl" }
    }
  },
  "events": { "ev.noop": {} },
  "handlers": {},
  "hash": "sha256:0000"
})json";


static SvPackage loadP4f05Package ()
{
    return svPackageFromJson(Json::parse(TEST_PACKAGE_P4F05));
}


// P4F-05: a grant-authorized launch whose route check refuses must
// journal LAUNCH_REFUSED AND emit LAUNCH_REFUSAL so the shell can mirror
// the reasons into the 1087 launch.last_refusal field - the p4f05
// outside_area/time asserts read it. Regression: the core's fallback
// journaled the refusal but never surfaced it to status
bool test_p4f05_launch_refusal_status ()
{
    std::cout << "Testing: P4F-05 route-check refusal surfaces last_refusal..."
              << std::endl;

    // the route check reads ctx.self.pos from the inst context - a home
    // fix inside the envelope with the segment waypoints outside it
    FakeInstCtx ictx;
    ictx.self = Json::parse(R"({"pos":[30.02,31.02,0],"bat":80,"role":"dropper","party":"u1","alt_layer":0})");

    CSupervisorCore sv;
    sv.setInstCtx(&ictx);
    sv.setAllowAutoLaunch(true);
    sv.onPackageLoaded(loadP4f05Package());
    sv.onFcMode("stabilize", false, false, 500);   // known disarmed

    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    const SvCommand* req = findCmd(cmds, SvCmdKind::APPROVAL_REQ);
    ASSERT_TRUE(req != nullptr);

    cmds = sv.onActivationApproved("main", req->payload.value("ctx", Json_de::object()),
                                   "launch_grant", 1500);

    ASSERT_TRUE(hasJournalContaining(cmds, "LAUNCH_REFUSED main"));
    ASSERT_TRUE(hasJournalContaining(cmds, "area seq"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_LAUNCH), 0);
    // the refusal reasons ride to the shell for launch.last_refusal
    const SvCommand* rf = findCmd(cmds, SvCmdKind::LAUNCH_REFUSAL);
    ASSERT_TRUE(rf != nullptr);
    ASSERT_TRUE(rf->text.find("area seq") != std::string::npos);
    // the live approval fallback still rides (D3)
    ASSERT_TRUE(findCmd(cmds, SvCmdKind::APPROVAL_REQ) != nullptr);

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ P6-07

// 1086 {a:"end_mission"}: the operator end rides the normal completion
// path - operator journal, mission end_state, stack resume, idle refusal
bool test_p607_end_mission_active ()
{
    std::cout << "Testing: P6-07 end_mission ends the active mission..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_EQ(sv.activeMissionId(), "main");

    std::vector<SvCommand> cmds = sv.onMissionEndedByOperator(300);
    // the operator line is distinct from the claim-loss withdrawal text
    ASSERT_TRUE(hasJournalContaining(cmds, "mission main ended by operator"));
    ASSERT_TRUE(hasJournalContaining(cmds, "mission main completed"));
    ASSERT_EQ(sv.activeMissionId(), "");
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_EQ(countKind(cmds, SvCmdKind::STATUS), 1);
    // end_state "hold" commands the adapter's hold mode (DE-0107)
    const SvCommand* hc = findCmd(cmds, SvCmdKind::NAV_MODE);
    ASSERT_TRUE(hc != nullptr);
    ASSERT_EQ(hc->name, "loiter");

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0518: a declared launch envelope still gates the auto launch - a
// target outside the envelope area refuses the route check and falls back
// to the live operator approval; an in-bounds target launches and the
// NAV_LAUNCH carries the envelope mark (preflight merges its min_bat)
bool test_mp0518_auto_launch_envelope ()
{
    std::cout << "Testing: MP-0518 auto launch with launch envelope..." << std::endl;

    // outside the envelope area: route check refuses, operator fallback
    {
        Json j = Json::parse(TEST_PACKAGE_P4F05);
        j["params"] = Json::object({{"allow_auto_physical", true}});
        j["templates"]["noop"]["approval"] = "auto";
        j["templates"]["noop"]["precheck"] =
            Json::array({"${self.bat >= 50}"});
        FakeInstCtx ictx;
        ictx.self = Json::parse(R"({"pos":[30.02,31.02,0],"bat":80,"role":"dropper","party":"u1","alt_layer":0})");
        ictx.targets["d1"] = Json::parse(
            R"({"tid":"d1","cls":"person","pos":[30.1,31.1],"conf":0.9})");
        CSupervisorCore sv;
        sv.setInstCtx(&ictx);
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(svPackageFromJson(j));
        sv.onFcMode("stabilize", false, false, 500);
        sv.onStart("run-1", 1000);

        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        std::vector<SvCommand> cmds = sv.onEvent("ev.noop",
            Json::object({{"tid","d1"}}), "u2", 2000, meta);
        ASSERT_TRUE(hasJournalContaining(cmds, "LAUNCH_AUTO noop"));
        ASSERT_TRUE(hasJournalContaining(cmds, "LAUNCH_REFUSED noop"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_LAUNCH), 0);
        // the live approval fallback still rides
        ASSERT_TRUE(findCmd(cmds, SvCmdKind::APPROVAL_REQ) != nullptr);
        ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    }

    // in-bounds target: auto launch proceeds with the envelope mark - the
    // main segment waypoints are pulled inside the envelope area first
    {
        Json j = Json::parse(TEST_PACKAGE_P4F05);
        j["params"] = Json::object({{"allow_auto_physical", true}});
        j["templates"]["noop"]["approval"] = "auto";
        j["templates"]["noop"]["precheck"] =
            Json::array({"${self.bat >= 50}"});
        for (Json& item : j["fc_items"])
        {
            Json& mv = item["mv"];
            if (mv.is_array() && mv.size() >= 6 &&
                (mv[4].get<double>() != 0.0 || mv[5].get<double>() != 0.0))
            {
                mv[4] = 30.02; mv[5] = 31.02;
            }
        }
        // drop the unbounded-loiter post item - the route check refuses it
        j["templates"]["noop"]["post_items"] =
            Json::array({j["templates"]["noop"]["post_items"][1]});
        FakeInstCtx ictx;
        ictx.self = Json::parse(R"({"pos":[30.02,31.02,0],"bat":80,"role":"dropper","party":"u1","alt_layer":0})");
        ictx.targets["d1"] = Json::parse(
            R"({"tid":"d1","cls":"person","pos":[30.02,31.02],"conf":0.9})");
        CSupervisorCore sv;
        sv.setInstCtx(&ictx);
        sv.setAllowAutoLaunch(true);
        sv.onPackageLoaded(svPackageFromJson(j));
        sv.onFcMode("stabilize", false, false, 500);
        sv.onStart("run-1", 1000);

        SvEventMeta meta; meta.id = "e1"; meta.fleet_time_ms = 5001;
        std::vector<SvCommand> cmds = sv.onEvent("ev.noop",
            Json::object({{"tid","d1"}}), "u2", 2000, meta);
        ASSERT_TRUE(hasJournalContaining(cmds, "LAUNCH_AUTO noop"));
        const SvCommand* nav = findCmd(cmds, SvCmdKind::NAV_LAUNCH);
        ASSERT_TRUE(nav != nullptr);
        ASSERT_TRUE(nav->payload.is_object() &&
                    nav->payload.value("envelope", false));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// a preempted mission on the stack resumes at its saved seq
bool test_p607_end_mission_resumes_stack ()
{
    std::cout << "Testing: P6-07 end_mission resumes the preempted mission..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);

    // hi (20) preempts main at seq 2
    std::vector<SvCommand> cmds = sv.onEvent("ev.hi", Json::object(), "", 300);
    ASSERT_EQ(sv.activeMissionId(), "hi");
    ASSERT_EQ(sv.stack().size(), 1u);
    ASSERT_EQ(sv.stack()[0].mission, "main");
    ASSERT_EQ(sv.stack()[0].resume_seq, 2);
    confirmGoto(sv, cmds, 11, 400);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    // the operator end completes hi and pops main back at seq 2
    cmds = sv.onMissionEndedByOperator(500);
    ASSERT_TRUE(hasJournalContaining(cmds, "mission hi ended by operator"));
    ASSERT_TRUE(hasJournalContaining(cmds, "mission hi completed"));
    ASSERT_TRUE(hasJournalContaining(cmds, "resume main at seq 2"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) ASSERT_EQ(c.seq, 2);
    ASSERT_TRUE(sv.stack().empty());
    ASSERT_EQ(sv.activeMissionId(), "main");
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);

    std::cout << "passed" << std::endl;
    return true;
}


// end_state "land"/"rtl" issues the NavMode when the stack is empty
bool test_p607_end_mission_end_state ()
{
    std::cout << "Testing: P6-07 end_mission applies the mission end_state..." << std::endl;

    Json j = Json::parse(TEST_PACKAGE_P207);
    j["missions"]["hi"]["end_state"] = "land";
    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(j));
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    int nav_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);

    // complete main naturally: release the drop gate, fly to end.hold
    sv.onFcCurrent(3, 300);
    sv.onFcCurrent(4, 400);
    sv.onFcCurrent(5, 500);                         // gate.hold arms
    cmds = sv.onEvent("drop.ready", Json::object(), "", 600);
    sv.onNavResult(sv.pendingNavId(), true, "", 700);
    sv.onFcCurrent(7, 800);
    cmds = sv.onFcCurrent(8, 900);                  // end.hold completes
    ASSERT_TRUE(hasJournalContaining(cmds, "mission main completed"));
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_TRUE(sv.stack().empty());

    // hi activates on the idle lane - nothing to preempt, empty stack
    cmds = sv.onEvent("ev.hi", Json::object(), "", 1000);
    ASSERT_EQ(sv.activeMissionId(), "hi");
    ASSERT_TRUE(sv.stack().empty());
    confirmGoto(sv, cmds, 11, 1100);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    // the operator end with an empty stack applies end_state "land"
    cmds = sv.onMissionEndedByOperator(1200);
    ASSERT_TRUE(hasJournalContaining(cmds, "mission hi ended by operator"));
    ASSERT_TRUE(hasJournalContaining(cmds, "end_state land -> NavMode"));
    const SvCommand* mode = findCmd(cmds, SvCmdKind::NAV_MODE);
    ASSERT_TRUE(mode != nullptr);
    ASSERT_EQ(mode->name, "land");
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_EQ(sv.activeMissionId(), "");

    std::cout << "passed" << std::endl;
    return true;
}


// no active/activating mission -> refused
bool test_p607_end_mission_idle_refused ()
{
    std::cout << "Testing: P6-07 end_mission refused while idle..." << std::endl;

    // no package at all
    {
        CSupervisorCore sv;
        const std::vector<SvCommand> cmds = sv.onMissionEndedByOperator(0);
        ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
        ASSERT_EQ(cmds[0].text.find("no active mission") != std::string::npos,
                  true);
    }

    // RUNNING but the nav lane is idle (mission already completed)
    {
        CSupervisorCore sv;
        const int nav_id = startP207RunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcCurrent(1, 100);
        sv.onFcCurrent(2, 200);
        std::vector<SvCommand> cmds = sv.onMissionEndedByOperator(300);
        ASSERT_EQ(sv.activeMissionId(), "");
        cmds = sv.onMissionEndedByOperator(400);
        ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
        for (const SvCommand& c : cmds)
            if (c.kind == SvCmdKind::ERROR_CMD)
                ASSERT_TRUE(c.text.find("no active mission") !=
                            std::string::npos);
        // a pure refusal mutates nothing -> no PERSIST
        ASSERT_EQ(countKind(cmds, SvCmdKind::PERSIST), 0);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ P4B-12

// onMissionWithdrawn: the default journal text is unchanged ("claim
// lost"); an explicit reason names itself ("takeover moot")
bool test_p4b12_withdraw_reason ()
{
    std::cout << "Testing: P4B-12 withdraw reason default + custom..." << std::endl;

    {
        CSupervisorCore sv;
        const int nav_id = startP207RunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcCurrent(1, 100);
        sv.onFcCurrent(2, 200);
        const std::vector<SvCommand> cmds = sv.onMissionWithdrawn("main", 300);
        ASSERT_TRUE(hasJournalContaining(cmds,
                        "mission main withdrawn (claim lost)"));
    }
    {
        CSupervisorCore sv;
        const int nav_id = startP207RunAndGetNavId(sv);
        sv.onNavResult(nav_id, true, "", 0);
        sv.onFcCurrent(1, 100);
        sv.onFcCurrent(2, 200);
        const std::vector<SvCommand> cmds =
            sv.onMissionWithdrawn("main", 300, "takeover moot");
        ASSERT_TRUE(hasJournalContaining(cmds,
                        "mission main withdrawn (takeover moot)"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ P4B-11

// e:"hold" state:"ended" why:"gcs"/"depilot" - another owner took the
// vehicle out of an owned mission hold: pause the run, keep the stack,
// and do NOT fault on the adapter's late ok:false "hold taken over"
// result for an in-flight activation
bool test_p4b11_hold_end_gcs_pauses ()
{
    std::cout << "Testing: P4B-11 hold ended (gcs) pauses..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);   // ACTIVATING, result pending
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);
    sv.onFcCurrent(2, 200);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    std::vector<SvCommand> cmds = sv.onHoldEnded("gcs", 300);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(sv.pauseReason(), "pilot:gcs");
    ASSERT_TRUE(hasJournalContaining(cmds, "hold ended (gcs)"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_p4b11_hold_end_depilot_pauses ()
{
    std::cout << "Testing: P4B-11 hold ended (depilot) pauses..." << std::endl;

    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    std::vector<SvCommand> cmds = sv.onHoldEnded("depilot", 300);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
    ASSERT_EQ(sv.pauseReason(), "pilot:depilot");
    ASSERT_TRUE(hasJournalContaining(cmds, "hold ended (depilot)"));

    std::cout << "passed" << std::endl;
    return true;
}


// GL-0420: a takeover of an operator-parked hold transfers the pause
// ownership to the pilot. "mode" uses the FC mode that the adapter
// reported before the hold-end event.
bool test_gl0420_operator_parked_hold_repauses_pilot ()
{
    std::cout << "Testing: GL-0420 operator-parked hold takeover repauses as pilot..." << std::endl;

    {
        CSupervisorCore sv;
        startP207RunAtSeq(sv, 2);
        std::vector<SvCommand> cmds = sv.onPause(true);
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        ASSERT_EQ(sv.pauseReason(), "operator");
        cmds = sv.onHoldEnded("gcs", 300);
        ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);
        ASSERT_EQ(sv.pauseReason(), "pilot:gcs");
        ASSERT_TRUE(hasJournalContaining(cmds, "paused (pilot:gcs)"));
    }
    {
        CSupervisorCore sv;
        startP207RunAtSeq(sv, 2);
        sv.onPause(true);
        std::vector<SvCommand> cmds = sv.onHoldEnded("depilot", 300);
        ASSERT_EQ(sv.pauseReason(), "pilot:depilot");
        ASSERT_TRUE(hasJournalContaining(cmds, "paused (pilot:depilot)"));
    }
    {
        CSupervisorCore sv;
        startP207RunAtSeq(sv, 2);
        sv.onPause(true);
        sv.onFcMode("loiter", true, true, 300);
        std::vector<SvCommand> cmds = sv.onHoldEnded("mode", 310);
        ASSERT_EQ(sv.pauseReason(), "pilot:loiter");
        ASSERT_TRUE(hasJournalContaining(cmds, "paused (pilot:loiter)"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// why:"mode"/"cmd" never touch the run - the mode report itself owns
// the pilot-mode path; an explicit adapter command is journal-only
bool test_p4b11_hold_end_mode_cmd_journal_only ()
{
    std::cout << "Testing: P4B-11 hold ended (mode/cmd) journals only..." << std::endl;

    CSupervisorCore sv;
    startP207RunAtSeq(sv, 2);
    std::vector<SvCommand> cmds = sv.onHoldEnded("mode", 300);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_TRUE(hasJournalContaining(cmds, "hold ended (mode)"));
    cmds = sv.onHoldEnded("cmd", 400);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_TRUE(hasJournalContaining(cmds, "hold ended (cmd)"));

    std::cout << "passed" << std::endl;
    return true;
}


// while PAUSED/IDLE a hold-end is a journal line only; and a takeover
// during an in-flight activation leaves the late ok:false result as a
// journal + parked mission instead of a FAULT
bool test_p4b11_hold_end_while_paused_no_fault ()
{
    std::cout << "Testing: P4B-11 hold ended while paused - late result no fault..." << std::endl;

    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);   // activation in flight
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVATING);

    // the takeover pauses the run before the upload result arrives
    std::vector<SvCommand> cmds = sv.onHoldEnded("gcs", 300);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);

    cmds = sv.onNavResult(nav_id, false, "hold taken over (gcs)", 400);
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);   // not FAULT
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 0);
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_TRUE(hasJournalContaining(cmds, "aborted while"));

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0266: the 1087 "mwp" helper - [current,count] over the active
// mission's nav rows (svIsNavKind: nav.* / gen.* / *.approach). DO,
// hold and end rows don't count; a DO row between navs keeps the
// previous nav index and 0 is reported before the first nav row
bool test_mp0266_nav_progress ()
{
    std::cout << "Testing: MP-0266 mission nav progress (mwp)..." << std::endl;

    // main's segment [1,10] nav rows: takeoff 1, wp 2, gate.approach 3,
    // wp 7 -> count 4
    CSupervisorCore sv;
    const int nav_id = startP207RunAndGetNavId(sv);

    // ACTIVATING, no FC report yet: 0/4 (before the first nav row)
    Json_de mwp = sv.missionNavProgress();
    ASSERT_TRUE(mwp.is_array());
    ASSERT_EQ(mwp.size(), 2u);
    ASSERT_EQ(mwp[0], 0);
    ASSERT_EQ(mwp[1], 4);

    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(1, 100);                        // takeoff
    ASSERT_EQ(sv.missionNavProgress()[0], 1);
    sv.onFcCurrent(2, 200);                        // wp
    ASSERT_EQ(sv.missionNavProgress()[0], 2);
    sv.onFcCurrent(3, 300);                        // gate.approach
    ASSERT_EQ(sv.missionNavProgress()[0], 3);
    sv.onFcCurrent(4, 400);                        // set.speed DO - keeps 3
    ASSERT_EQ(sv.missionNavProgress()[0], 3);
    sv.onFcCurrent(5, 500);                        // gate.hold - keeps 3
    ASSERT_EQ(sv.missionNavProgress()[0], 3);
    ASSERT_EQ(sv.missionNavProgress()[1], 4);

    sv.onEvent("drop.ready", Json::object(), "", 600);   // gate release -> wp 7
    sv.onFcCurrent(7, 700);
    ASSERT_EQ(sv.missionNavProgress()[0], 4);

    // end.hold completes the mission -> no active mission -> null
    sv.onFcCurrent(8, 800);
    ASSERT_TRUE(sv.missionNavProgress().is_null());

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0266: mwp is absent without a package, without an active mission,
// and while a "guided:" behaviour owns the FC
bool test_mp0266_nav_progress_absent ()
{
    std::cout << "Testing: MP-0266 mwp absent (no package/mission, guided)..." << std::endl;

    // no package
    {
        CSupervisorCore sv;
        ASSERT_TRUE(sv.missionNavProgress().is_null());
    }

    // package loaded but the run not started -> no active mission
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_P207)));
        ASSERT_TRUE(sv.missionNavProgress().is_null());
    }

    // a guided behaviour swaps mis to "guided:<k>" -> absent
    {
        CSupervisorCore sv;
        startP207RunAtSeq(sv, 2);
        ASSERT_TRUE(sv.missionNavProgress().is_array());
        std::vector<SvCommand> cmds = sv.onGuidedRequest(
            Json::parse(R"({"k":"goto","lat":30.0,"lng":31.0,"alt":50,
                            "max_s":60})"), "operator", 300);
        ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GUIDED), 1);
        ASSERT_EQ(sv.activeMissionId(), "guided:goto");
        ASSERT_TRUE(sv.missionNavProgress().is_null());
    }

    std::cout << "passed" << std::endl;
    return true;
}



// MP-0268: the recorded action refusal ({a,text,by,t}) survives refused
// actions and is retired by the next engine transition - the shell
// wires the recording; the core owns the set/clear rule
bool test_mp0268_action_error ()
{
    std::cout << "Testing: MP-0268 aerr set + cleared on transition..." << std::endl;
    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_P207)));

    sv.noteActionError("start", "arm the vehicle first", "gcs-1");
    ASSERT_TRUE(sv.hasActionError());
    ASSERT_EQ(sv.actionError().action, "start");
    ASSERT_EQ(sv.actionError().text, "arm the vehicle first");
    ASSERT_EQ(sv.actionError().by, "gcs-1");
    ASSERT_TRUE(sv.actionError().unix_s > 0);

    // a refused action (ERROR_CMD, no transition) leaves the record -
    // the shell re-records it with the new refusal text
    std::vector<SvCommand> cmds = sv.onPause(false);
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    ASSERT_TRUE(sv.hasActionError());
    sv.noteActionError("pause", "pause rejected: engine is READY", "gcs-2");
    ASSERT_EQ(sv.actionError().action, "pause");
    ASSERT_EQ(sv.actionError().by, "gcs-2");

    // package unload transitions -> retired
    cmds = sv.onPackageUnloaded();
    ASSERT_TRUE(!sv.hasActionError());

    // a run start clears it too
    sv.noteActionError("pause", "pause rejected: engine is PAUSED", "gcs-1");
    ASSERT_TRUE(sv.hasActionError());
    startP207RunAndGetNavId(sv);          // READY -> RUNNING transition
    ASSERT_TRUE(!sv.hasActionError());

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0268: the shell's refusal path (refuseAction / the action-batch
// scan) goes through these core helpers - the sender lands in `by`, so
// two stations are told apart; a FAULT is not a refusal; only mutating
// actions retire a pending refusal
bool test_mp0268_shell_refusal_by_sender ()
{
    std::cout << "Testing: MP-0268 shell refusal records sender as by..." << std::endl;
    CSupervisorCore sv;
    sv.onPackageLoaded(svPackageFromJson(Json::parse(TEST_PACKAGE_P207)));

    // shell refusal from station A
    std::string line = sv.recordActionRefusal("start", "arm the vehicle first", "GCS_A");
    ASSERT_TRUE(sv.hasActionError());
    ASSERT_EQ(sv.actionError().action, "start");
    ASSERT_EQ(sv.actionError().text, "arm the vehicle first");
    ASSERT_EQ(sv.actionError().by, "GCS_A");
    ASSERT_EQ(line, "REFUSED start: arm the vehicle first by GCS_A");

    // a later refusal from station B replaces it - by tells them apart
    line = sv.recordActionRefusal("pause", "pause rejected: engine is READY", "GCS_B");
    ASSERT_EQ(sv.actionError().action, "pause");
    ASSERT_EQ(sv.actionError().by, "GCS_B");
    ASSERT_EQ(line, "REFUSED pause: pause rejected: engine is READY by GCS_B");

    // no sender (internal / deferred path) -> "local"
    line = sv.recordActionRefusal("start", "start refused: FC mission check failed (x)", "");
    ASSERT_EQ(sv.actionError().by, "local");
    ASSERT_EQ(line, "REFUSED start: start refused: FC mission check failed (x) by local");

    // queries keep the refusal; a mutating action retires it once
    ASSERT_TRUE(!sv.retireActionErrorFor("status"));
    ASSERT_TRUE(!sv.retireActionErrorFor("plan"));
    ASSERT_TRUE(!sv.retireActionErrorFor("journal"));
    ASSERT_TRUE(sv.hasActionError());
    ASSERT_TRUE(sv.retireActionErrorFor("resume"));
    ASSERT_TRUE(!sv.hasActionError());
    ASSERT_TRUE(!sv.retireActionErrorFor("resume"));

    // action-batch scan: a core ERROR_CMD alone is a refusal from the
    // sender; an ERROR_CMD riding a STATUS (FAULT/transition) is not
    std::vector<SvCommand> cmds = sv.onPause(false);
    const SvCommand* err = CSupervisorCore::actionRefusalIn(cmds);
    ASSERT_TRUE(err != nullptr);
    sv.recordActionRefusal("pause", err->text, "GCS_B");
    ASSERT_EQ(sv.actionError().by, "GCS_B");
    ASSERT_EQ(sv.actionError().text, err->text);

    std::vector<SvCommand> fault = {SvCommand::error("engine fault"), SvCommand::status()};
    ASSERT_TRUE(CSupervisorCore::actionRefusalIn(fault) == nullptr);
    std::vector<SvCommand> fault2 = {SvCommand::status(), SvCommand::error("engine fault")};
    ASSERT_TRUE(CSupervisorCore::actionRefusalIn(fault2) == nullptr);
    std::vector<SvCommand> quiet = {SvCommand::journal("x")};
    ASSERT_TRUE(CSupervisorCore::actionRefusalIn(quiet) == nullptr);

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0492: a committed amend swaps the package under a RUNNING/PAUSED
// run - run state, the active mission and the FC layout count survive,
// the amended ids persist in the run file and route their activations
// through upload_start after a reboot
bool test_mp0492_amend_swap_preserves_run ()
{
    std::cout << "Testing: MP-0492 amend swaps the package under a live run..."
              << std::endl;

    // READY rejects the swap - an amend only lands on a live run
    {
        CSupervisorCore sv;
        sv.onPackageLoaded(loadTestPackage());
        const SvPackage amended = svPackageFromJson(amendedTestPackageJson());
        std::vector<SvCommand> cmds =
            sv.onPackageAmended(amended, {"alert"});
        ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
        ASSERT_EQ(sv.package().hash, loadTestPackage().hash);
    }

    CSupervisorCore sv;
    sv.onPackageLoaded(loadTestPackage());
    std::vector<SvCommand> cmds = sv.onStart("run-1", 1000);
    int nav_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
    sv.onNavResult(nav_id, true, "", 0);
    sv.onFcCurrent(2, 2000);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_EQ(sv.activeMissionId(), "main");

    // the commit: the merged package replaces the held one
    const SvPackage amended = svPackageFromJson(amendedTestPackageJson());
    cmds = sv.onPackageAmended(amended, {"alert"});

    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_EQ(sv.runId(), "run-1");
    ASSERT_EQ(sv.activeMissionId(), "main");
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);
    ASSERT_EQ(sv.currentSeq(), 2);
    ASSERT_EQ(sv.package().hash, amended.hash);
    ASSERT_EQ(sv.package().missions.at("alert").end_state, "rtl");
    ASSERT_EQ(sv.package().missions.at("alert").seg_start, 13);
    ASSERT_EQ(sv.package().missions.at("alert").seg_end, 16);
    ASSERT_EQ(sv.package().fc_items.size(), 16u);
    ASSERT_EQ(sv.package().rows.size(), 14u);
    ASSERT_TRUE(sv.isAmendedMission("alert"));
    ASSERT_FALSE(sv.isAmendedMission("main"));
    ASSERT_EQ(sv.amendedMissions().size(), 1u);
    // the FC layout never grew - the appended tail is not on the FC
    ASSERT_EQ(sv.fcLayoutCount(), 12);
    ASSERT_TRUE(hasJournalContaining(cmds, "package amended"));

    // a second amend unions the amended set; a body-only amend of main
    // appends nothing
    const SvPackage amended2 = svPackageFromJson(amendedMainPackageJson());
    sv.onPackageAmended(amended2, {"main"});
    ASSERT_EQ(sv.amendedMissions().size(), 2u);
    ASSERT_TRUE(sv.isAmendedMission("main"));
    ASSERT_EQ(sv.package().fc_items.size(), 16u);
    ASSERT_EQ(sv.fcLayoutCount(), 12);

    // the amended ids ride the run file; a reboot restores them so the
    // amended mission's next activation still rides upload_start
    const Json_de saved = sv.serializeRunState(nullptr, 1700000000);
    ASSERT_TRUE(saved.contains("amended"));
    ASSERT_EQ(saved["amended"].size(), 2u);

    CSupervisorCore sv2;
    sv2.onPackageLoaded(amended2);
    sv2.onRestoreRun(saved, "auto", true, true, 2, "", 400);
    ASSERT_TRUE(sv2.engineState() == SvEngineState::RUNNING);
    ASSERT_EQ(sv2.activeMissionId(), "main");
    ASSERT_TRUE(sv2.isAmendedMission("alert"));
    ASSERT_TRUE(sv2.isAmendedMission("main"));

    // activating the amended mission jumps to its appended segment start
    cmds = sv2.onEvent("ev.alert", Json::object(), "gcs", 500);
    ASSERT_TRUE(hasJournalContaining(cmds, "activating mission alert"));
    int goto_seq = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) goto_seq = c.seq;
    ASSERT_EQ(goto_seq, 13);
    ASSERT_EQ(sv2.activeMissionId(), "alert");
    ASSERT_EQ(sv2.stack()[0].mission, "main");

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0492: the amended mission's nav plan - its appended segment is
// never on the FC layout, so it rides upload_start unless that exact
// segment is already loaded (paged mode after the first activation)
bool test_mp0492_amended_nav_plan ()
{
    std::cout << "Testing: MP-0492 amended mission nav plan..." << std::endl;

    const SvPackage pkg = svPackageFromJson(amendedTestPackageJson());
    const SvMission& alert = pkg.missions.at("alert");
    ASSERT_EQ(alert.seg_start, 13);
    ASSERT_EQ(alert.seg_end, 16);

    // nothing loaded -> upload_start, fc seq is segment-relative
    SvNavPlan plan = svNavPlanForSeqAmended(alert, SvLoadedSegment(), 14);
    ASSERT_TRUE(plan.upload);
    ASSERT_EQ(plan.fc_seq, 2);
    ASSERT_EQ(plan.mission, &alert);

    // its own segment loaded (the run paged) -> plain goto
    const SvLoadedSegment loaded = svSegmentFor(alert);
    ASSERT_TRUE(loaded.valid);
    ASSERT_EQ(loaded.offset, 12);
    plan = svNavPlanForSeqAmended(alert, loaded, 14);
    ASSERT_FALSE(plan.upload);
    ASSERT_EQ(plan.fc_seq, 2);
    plan = svNavPlanForSeqAmended(alert, loaded, 16);
    ASSERT_FALSE(plan.upload);
    ASSERT_EQ(plan.fc_seq, 4);

    // a different mission's segment loaded -> still upload_start
    const SvLoadedSegment main_seg = svSegmentFor(pkg.missions.at("main"));
    plan = svNavPlanForSeqAmended(alert, main_seg, 14);
    ASSERT_TRUE(plan.upload);

    // a dynamic-loaded segment is not the amended one -> upload_start
    SvLoadedSegment dyn = loaded;
    dyn.dynamic = true;
    plan = svNavPlanForSeqAmended(alert, dyn, 14);
    ASSERT_TRUE(plan.upload);

    // a seq outside the segment maps to no FC seq
    plan = svNavPlanForSeqAmended(alert, loaded, 12);
    ASSERT_EQ(plan.fc_seq, -1);

    // svGuidedOnEnd routes an amended resume mission to the amended plan:
    // the appended segment is not loaded -> rtl backstop
    const std::set<std::string> amended_ids = {"alert"};
    std::string note;
    Json_de on_end = svGuidedOnEnd(pkg, false, SvLoadedSegment(),
                                   14, note, &amended_ids);
    ASSERT_TRUE(on_end.is_string());
    ASSERT_EQ(on_end.get<std::string>(), "rtl");
    // without the amended set the same seq would plan a plain goto
    on_end = svGuidedOnEnd(pkg, false, SvLoadedSegment(), 14, note,
                           nullptr);
    ASSERT_TRUE(on_end.is_object());
    ASSERT_EQ(on_end.value("seq", -1), 14);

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
    if (!test_segless_mission_frees_lane()) return 1;
    if (!test_segless_activation_clears_trigger_event()) return 1;
    if (!test_event_latch())               return 1;
    if (!test_p206_decide_hold())               return 1;
    if (!test_p206_gate_release())              return 1;
    if (!test_sg05_causality_ids())             return 1;
    if (!test_p206_gate_timeout_and_continue()) return 1;
    if (!test_p206_gate_release_retry())        return 1;
    if (!test_p206_gate_paused_never_releases()) return 1;
    if (!test_p206_branch_then())               return 1;
    if (!test_p206_branch_same_mission())       return 1;
    if (!test_p206_branch_else_standby())       return 1;
    if (!test_p206_branch_else_mission())       return 1;
    if (!test_p206_branch_rtl_contingency())    return 1;
    if (!test_preemption_stack())          return 1;
    if (!test_action_id_and_serialization()) return 1;
    if (!test_p205_step_tracking())              return 1;
    if (!test_p205_end_hold_and_out_of_segment()) return 1;
    if (!test_p205_activation_deadline())        return 1;
    if (!test_p205_activation_confirmed_by_current()) return 1;
    if (!test_p205_reactivation_refires_rows())  return 1;
    if (!test_p205_disarm_completes_run())       return 1;
    if (!test_su02_idle_nav_start())             return 1;
    if (!test_su02_disarm_with_sensors())        return 1;
    if (!test_su02_flight_activate_disarmed_refused()) return 1;
    if (!test_su02_restore_nav_idle())           return 1;
    if (!test_p207_resume_target())              return 1;
    if (!test_p207_trigger_priority_tiebreak())  return 1;
    if (!test_p207_preempt_resume())             return 1;
    if (!test_p207_stale_report_is_mission_scoped()) return 1;
    if (!test_p207_preempt_at_hold_resumes_approach()) return 1;
    if (!test_p207_pending_during_activation())  return 1;
    if (!test_d11b_kept_two_during_activating())   return 1;
    if (!test_d11b_lower_priority_runs_after_end()) return 1;
    if (!test_d11b_kept_queue_overflow())          return 1;
    if (!test_d11b_end_state_skipped_when_kept_wins()) return 1;
    if (!test_d11b_kept_dedup_same_envelope())     return 1;
    if (!test_mp0500_on_busy_drop())               return 1;
    if (!test_mp0500_on_busy_replace())            return 1;
    if (!test_p207_contingency_clears_stack())   return 1;
    if (!test_p207_stack_overflow())             return 1;
    if (!test_p207_paused_queue())               return 1;
    if (!test_d11a_paused_queue_envelopes())     return 1;
    if (!test_d11a_paused_queue_overflow())      return 1;
    if (!test_p440_paused_queue_persists())      return 1;
    if (!test_p207_manual_activate())            return 1;
    if (!test_p208_paging_helpers())             return 1;
    if (!test_p208_paged_activation_budget())    return 1;
    if (!test_p208_adapter_desync_fault())       return 1;
    if (!test_p208_package_copy_indexes())       return 1;
    if (!test_p209_guided_on_end_translation())   return 1;
    if (!test_p209_guided_request_pushes_stack()) return 1;
    if (!test_p209_guided_lease_renewal())        return 1;
    if (!test_p209_guided_end_resumes_stack())    return 1;
    if (!test_p209_guided_rejection_unwinds())    return 1;
    if (!test_p209_guided_mode_end_pauses())      return 1;
    if (!test_p209_guided_depilot_end_pauses())   return 1;
    if (!test_resume_at_same_seq_confirms())      return 1;
    if (!test_start_with_mission())               return 1;
    if (!test_p209_guided_events_queue())         return 1;
    if (!test_p209_guided_pause_then_end())       return 1;
    if (!test_p209_guided_rtl_fallback_parks())   return 1;

    if (!test_p210_expected_mode())               return 1;
    if (!test_p210_pilot_override())              return 1;
    if (!test_p210_fc_failsafe())                 return 1;
    if (!test_p210_pause_hold_mode())             return 1;
    if (!test_p210_paused_hold_upgrade())         return 1;
    if (!test_p210_battery_low())                 return 1;
    if (!test_p210_comm_lost())                   return 1;
    if (!test_p210_geofence())                    return 1;
    if (!test_p210_end_state())                   return 1;
    if (!test_de0107_end_state_hold_brake())      return 1;
    if (!test_p210_rtl_during_guided())           return 1;
    if (!test_p210_guided_mode_expected())        return 1;
    if (!test_p210_fault_no_fc_command())         return 1;

    if (!test_p211_decide_resync())               return 1;
    if (!test_p211_restore_running_no_repeat())   return 1;
    if (!test_p211_missed_rows_late_emit())       return 1;
    if (!test_p211_restore_paused_and_completed()) return 1;
    if (!test_p211_restore_stack_and_latches())   return 1;
    if (!test_p211_restore_guided_pops_frame())   return 1;
    if (!test_p211_atomic_writer())               return 1;

    if (!test_p4f02_sticky_fact_journal())        return 1;
    if (!test_sl0061_event_class_journaled())     return 1;
    if (!test_p4f02_gate_max_age())               return 1;
    if (!test_p4f02_gate_fact_before_arrival())   return 1;
    if (!test_p4f02_evidence_persist_restore())   return 1;

    if (!test_p4a10_cond_gates())                 return 1;

    if (!test_p4a11_phases())                     return 1;
    if (!test_p4a11_op_end())                     return 1;
    if (!test_mp0521_post_end_recovery())         return 1;
    if (!test_p4a11_no_alloc_activation_after_op_end()) return 1;
    if (!test_p4a11_op_end_completion())          return 1;
    if (!test_p4a11_peer_lost())                  return 1;
    if (!test_p4a11_fleet_comm_lost())            return 1;
    if (!test_p4a11_persist())                    return 1;
    if (!test_d12_restore_int64_times())          return 1;

    if (!test_p4b04_template_lifecycle())         return 1;
    if (!test_p4b04_persist())                    return 1;
    if (!test_d8_alloc_aid_run_scoped())          return 1;

    if (!test_p4b09_launch_gate())                return 1;
    if (!test_p4b09_action_gate())                return 1;
    if (!test_p4b09_template_approval())          return 1;
    if (!test_mp0518_auto_launch())               return 1;

    if (!test_mp0519_action_prechecks())          return 1;
    if (!test_vg04_approval_default())            return 1;

    if (!test_p4f05_launch_refusal_status())      return 1;
    if (!test_mp0518_auto_launch_envelope())       return 1;

    if (!test_p607_end_mission_active())          return 1;
    if (!test_p607_end_mission_resumes_stack())   return 1;
    if (!test_p607_end_mission_end_state())       return 1;
    if (!test_p607_end_mission_idle_refused())    return 1;
    if (!test_p4b12_withdraw_reason())            return 1;

    if (!test_p4b11_hold_end_gcs_pauses())          return 1;
    if (!test_p4b11_hold_end_depilot_pauses())      return 1;
    if (!test_gl0420_operator_parked_hold_repauses_pilot()) return 1;
    if (!test_p4b11_hold_end_mode_cmd_journal_only()) return 1;
    if (!test_p4b11_hold_end_while_paused_no_fault()) return 1;

    if (!test_mp0266_nav_progress())              return 1;
    if (!test_mp0266_nav_progress_absent())       return 1;

    if (!test_mp0268_action_error())              return 1;
    if (!test_mp0268_shell_refusal_by_sender())   return 1;
    if (!test_mp0492_amend_swap_preserves_run())  return 1;
    if (!test_mp0492_amended_nav_plan())          return 1;

    std::cout << "=== all tests passed ===" << std::endl;
    return 0;
}
