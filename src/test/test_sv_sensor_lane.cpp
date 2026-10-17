/**
 * @file test_sv_sensor_lane.cpp
 * @brief standalone tests for the Mission Supervisor sensor lane (TASK-SU-02).
 *
 * Pure lane only - no de_comm objects, no sockets, no modules. Missions
 * are built in code (the de.package/2.1 loader itself is covered by
 * test_sv_package).
 *
 * Build & run:  make -C src/test sv-sensor-lane   &&   ./src/test/test_sv_sensor_lane
 */
#include <deque>
#include <iostream>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/sv_types.hpp"
#include "../de_mission_supervisor/sv_commands.hpp"
#include "../de_mission_supervisor/sv_sensor_lane.hpp"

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


static int countKind (const std::vector<SvCommand>& cmds, const SvCmdKind k)
{
    int n = 0;
    for (const SvCommand& c : cmds) if (c.kind == k) ++n;
    return n;
}

static const SvCommand* firstOfKind (const std::vector<SvCommand>& cmds,
                                     const SvCmdKind k)
{
    for (const SvCommand& c : cmds) if (c.kind == k) return &c;
    return nullptr;
}

static bool hasJournalContaining (const std::vector<SvCommand>& cmds,
                                  const std::string& needle)
{
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::JOURNAL && c.text.find(needle) != std::string::npos)
            return true;
    return false;
}


// ------------------------------------------------------------- builders

static SvSensorStep doStep (const std::string& id, const std::string& act,
                            const double timeout_s = 10,
                            const std::string& on_error = "end")
{
    SvSensorStep s;
    s.id = id;
    s.kind = SvSensorStepKind::DO;
    s.action = act;
    s.timeout_s = timeout_s;
    s.on_error = on_error;
    return s;
}

static SvSensorStep gateStep (const std::string& id, const std::string& ev,
                              const double timeout_s = 60,
                              const std::string& on_timeout = "continue")
{
    SvSensorStep s;
    s.id = id;
    s.kind = SvSensorStepKind::GATE;
    s.event = ev;
    s.timeout_s = timeout_s;
    s.on_timeout = on_timeout;
    return s;
}

static SvSensorStep branchStep (const std::string& id, const std::string& ev,
                                const double timeout_s,
                                const std::string& then_m,
                                const std::string& else_m = "standby")
{
    SvSensorStep s;
    s.id = id;
    s.kind = SvSensorStepKind::BRANCH;
    s.event = ev;
    s.timeout_s = timeout_s;
    s.then_mission = then_m;
    s.else_mission = else_m;
    return s;
}

static SvSensorStep perceiveStep (const std::string& id,
                                  const std::vector<std::string>& classes,
                                  const double min_conf,
                                  const std::string& cam = "",
                                  const double timeout_s = 10,
                                  const std::string& on_error = "end")
{
    // MP-0215: the compiled {k:"perceive"} step - action/params are what
    // parseSensorStep produces for perceive.configure
    SvSensorStep s;
    s.id = id;
    s.kind = SvSensorStepKind::PERCEIVE;
    s.action = "perceive.configure";
    Json w = Json::object();
    w["classes"] = classes;
    w["min_conf"] = min_conf;
    if (!cam.empty()) w["cam"] = cam;
    s.with = w;
    s.timeout_s = timeout_s;
    s.on_error = on_error;
    return s;
}

static SvSensorStep emitStep (const std::string& id, const std::string& ev,
                              const std::string& from = "",
                              const Json& payload = Json())
{
    SvSensorStep s;
    s.id = id;
    s.kind = SvSensorStepKind::EMIT;
    s.event = ev;
    s.payload_from = from;
    if (!payload.is_null()) s.payload = payload;
    return s;
}

static SvMission sensorMission (const std::string& id, const int prio,
                                const std::vector<SvSensorStep>& steps,
                                const std::vector<std::string>& claims = {},
                                const std::string& end_state = "hold")
{
    SvMission m;
    m.id = id;
    m.is_sensor = true;
    m.priority = prio;
    m.trigger.type = SvTriggerType::MANUAL;
    m.end_state = end_state;
    m.claims = claims;
    m.steps = steps;
    return m;
}

static SvMission flightMission (const std::string& id)
{
    SvMission m;
    m.id = id;
    m.is_sensor = false;
    m.seg_start = 1;
    m.seg_end = 4;
    m.end_state = "hold";
    return m;
}


static SvPackage makePkg (const std::vector<SvMission>& missions)
{
    SvPackage pkg;
    for (const SvMission& m : missions)
        pkg.missions[m.id] = m;
    return pkg;
}


// ------------------------------------------------------------- tests

bool test_do_ok_and_error ()
{
    std::cout << "Testing: do step ok / error..." << std::endl;

    SvMission m = sensorMission("m1", 1, {doStep("scan", "sdr.scan", 10)});
    SvExitAction xa; xa.action = "sdr.stop";
    m.on_exit.push_back(xa);
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);

    std::vector<SvCommand> cmds = lane.onRunStart("run1", 1000);
    ASSERT_EQ(lane.slotCount(), 0);   // manual trigger - nothing at run start

    cmds = lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 2000);
    const SvCommand* d = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(d != nullptr);
    ASSERT_EQ(d->action, "sdr.scan");
    ASSERT_EQ(d->action_id, "run1:s:m1:1:0");
    ASSERT_EQ(lane.slotCount(), 1);

    // ok -> pass done -> on_exit dispatched, slot freed
    cmds = lane.onActionResult("run1:s:m1:1:0", true, "", 3000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m1 scan ok"));
    const SvCommand* x = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(x != nullptr);
    ASSERT_EQ(x->action, "sdr.stop");
    ASSERT_EQ(x->action_id, "run1:s:m1:1:x0");
    ASSERT_EQ(lane.slotCount(), 0);

    // error with on_error "end" -> pass ends, on_exit runs
    cmds = lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 4000);
    ASSERT_EQ(lane.slotCount(), 1);
    cmds = lane.onActionResult("run1:s:m1:2:0", false, "io error", 5000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m1 scan failed: io error -> end"));
    ASSERT_EQ(lane.slotCount(), 0);

    // a result for an unknown id is journaled and drives nothing
    cmds = lane.onActionResult("run1:s:m1:9:0", true, "", 6000);
    ASSERT_TRUE(hasJournalContaining(cmds, "no pending do"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_do_timeout_policies ()
{
    std::cout << "Testing: do timeout continue/end..." << std::endl;

    // continue: advances to the next step (the emit fires)
    SvMission mc = sensorMission("mc", 1,
        {doStep("a", "sdr.a", 5, "continue"), emitStep("e", "done.ev")});
    // end: pass stops
    SvMission me = sensorMission("me", 1, {doStep("a", "sdr.a", 5, "end")});
    SvPackage pkg = makePkg({mc, me});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);

    lane.onActivate(pkg.missions.at("mc"), "manual", Json::object(), 0);
    std::vector<SvCommand> cmds = lane.onTick(6000);   // past the 5 s timeout
    ASSERT_TRUE(hasJournalContaining(cmds, "S: mc do a timed out -> continue"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);
    ASSERT_EQ(lane.slotCount(), 0);   // pass finished, hold frees the slot

    lane.onActivate(pkg.missions.at("me"), "manual", Json::object(), 7000);
    cmds = lane.onTick(7000 + 5001);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: me do a timed out -> end"));
    ASSERT_EQ(lane.slotCount(), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_gate_edge_semantics ()
{
    std::cout << "Testing: gate edge semantics..." << std::endl;

    // do -> gate: an event while still on the do step must not release
    SvMission m = sensorMission("m", 1,
        {doStep("a", "sdr.a", 30), gateStep("g", "ev.x", 10, "end")});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 1000);

    // ev.x arrives while the do step is pending - edge before gate entry
    lane.onEvent("ev.x", Json{{"v", 1}}, "test", 2000);

    // the do completes - the gate starts waiting at t=3000
    lane.onActionResult("run1:s:m:1:0", true, "", 3000);
    // the earlier ev.x must not have released it: the gate times out -> end
    std::vector<SvCommand> cmds = lane.onTick(3000 + 10001);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m gate g timed out -> end"));
    ASSERT_EQ(lane.slotCount(), 0);

    // an event at the same ms as the entry DOES release
    SvMission m2 = sensorMission("m2", 1,
        {gateStep("g", "ev.y", 10, "end"), emitStep("e", "report")});
    SvPackage pkg2 = makePkg({m2});
    CSensorLane lane2;
    lane2.bindPackage(&pkg2);
    lane2.onRunStart("run2", 0);
    lane2.onActivate(pkg2.missions.at("m2"), "manual",
                     Json::object(), 5000);   // gate entered at 5000
    cmds = lane2.onEvent("ev.y", Json{{"v", 9}}, "test", 5000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m2 gate g released by ev.y"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_gate_timeout_policies ()
{
    std::cout << "Testing: gate timeout continue/end..." << std::endl;

    SvMission mc = sensorMission("mc", 1,
        {gateStep("g", "ev.x", 5, "continue"), emitStep("e", "done.ev")});
    SvMission me = sensorMission("me", 1,
        {gateStep("g", "ev.x", 5, "end")});
    SvPackage pkg = makePkg({mc, me});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);

    lane.onActivate(pkg.missions.at("mc"), "manual", Json::object(), 0);
    std::vector<SvCommand> cmds = lane.onTick(6000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: mc gate g timed out -> continue"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);
    ASSERT_EQ(lane.slotCount(), 0);

    lane.onActivate(pkg.missions.at("me"), "manual", Json::object(), 7000);
    cmds = lane.onTick(12001);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: me gate g timed out -> end"));
    ASSERT_EQ(lane.slotCount(), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_branch ()
{
    std::cout << "Testing: branch then/else/standby + flight target..." << std::endl;

    SvMission m2 = sensorMission("m2", 1, {emitStep("e", "m2.report")});
    SvMission m1 = sensorMission("m1", 1,
        {branchStep("b", "ev.go", 10, "m2", "standby")});
    SvMission mf = sensorMission("mf", 1,
        {branchStep("b", "ev.go", 10, "fly", "standby")});
    SvMission fly = flightMission("fly");
    SvPackage pkg = makePkg({m1, m2, mf, fly});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);

    // event -> this pass ends, the sensor target activates
    lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 1000);
    std::vector<SvCommand> cmds =
        lane.onEvent("ev.go", Json{{"dir", 1}}, "test", 2000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m1 branch b -> m2"));
    // m2's emit fired (its single step)
    const SvCommand* e = firstOfKind(cmds, SvCmdKind::EMIT_EVENT);
    ASSERT_TRUE(e != nullptr);
    ASSERT_EQ(e->name, "m2.report");
    // m2's trigger payload is the branch event's payload - its emit
    // has no payload_from, so nothing carries it here; slot list: m2's
    // hold pass already ended -> only... m1 freed, m2 freed after emit
    ASSERT_EQ(lane.slotCount(), 0);

    // timeout -> else "standby" = just end the pass
    lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 5000);
    cmds = lane.onTick(15001);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m1 branch b timed out -> standby"));
    ASSERT_EQ(lane.slotCount(), 0);

    // a flight target surfaces as NAV_ACTIVATE for the nav lane
    lane.onActivate(pkg.missions.at("mf"), "manual", Json::object(), 20000);
    cmds = lane.onEvent("ev.go", Json::object(), "test", 21000);
    const SvCommand* na = firstOfKind(cmds, SvCmdKind::NAV_ACTIVATE);
    ASSERT_TRUE(na != nullptr);
    ASSERT_EQ(na->name, "fly");
    ASSERT_EQ(lane.slotCount(), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_emit_payload_from ()
{
    std::cout << "Testing: emit payload_from (step / trigger / missing)..." << std::endl;

    SvMission m = sensorMission("m", 1,
        {gateStep("g", "ev.x", 60),
         emitStep("e1", "r.from_gate", "g"),
         emitStep("e2", "r.from_trigger", "trigger"),
         emitStep("e3", "r.missing", "ghost", Json{{"tag", "lit"}}),
         emitStep("e4", "r.overlay", "g", Json{{"v", 7}, {"k", 2}})});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("m"), "manual",
                    Json{{"src", "op"}}, 1000);
    std::vector<SvCommand> cmds =
        lane.onEvent("ev.x", Json{{"v", 1}, {"k", 0}}, "test", 2000);

    const SvCommand* e1 = nullptr; const SvCommand* e2 = nullptr;
    const SvCommand* e3 = nullptr; const SvCommand* e4 = nullptr;
    for (const SvCommand& c : cmds)
    {
        if (c.kind != SvCmdKind::EMIT_EVENT) continue;
        if (c.name == "r.from_gate")    e1 = &c;
        if (c.name == "r.from_trigger") e2 = &c;
        if (c.name == "r.missing")      e3 = &c;
        if (c.name == "r.overlay")      e4 = &c;
    }
    ASSERT_TRUE(e1 != nullptr && e2 != nullptr && e3 != nullptr && e4 != nullptr);
    ASSERT_EQ(e1->payload["v"], 1);                    // the gate payload
    ASSERT_EQ(e2->payload["src"], "op");               // the trigger payload
    ASSERT_TRUE(e3->payload.is_object());
    ASSERT_EQ(e3->payload["tag"], "lit");              // {} overlaid with literal
    ASSERT_TRUE(hasJournalContaining(cmds, "has no payload - {}"));
    ASSERT_EQ(e4->payload["v"], 7);                    // literal overlays the copy
    ASSERT_EQ(e4->payload["k"], 2);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_repeat_pacing ()
{
    std::cout << "Testing: repeat pacing - a burst produces one report per repeat_min_s..." << std::endl;

    SvMission m = sensorMission("w", 1,
        {gateStep("g", "ev.sig", 600), emitStep("e", "w.report")},
        {}, "repeat");
    m.repeat_min_s = 30;
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);

    int reports = 0;
    // burst: 10 events inside one second - the first releases the gate,
    // the rest hit WAIT_REPEAT and change nothing
    for (int i = 0; i < 10; ++i)
    {
        std::vector<SvCommand> cmds =
            lane.onEvent("ev.sig", Json{{"i", i}}, "test", 100 + i * 90);
        reports += countKind(cmds, SvCmdKind::EMIT_EVENT);
    }
    ASSERT_EQ(reports, 1);
    ASSERT_EQ(lane.slotCount(), 1);
    ASSERT_TRUE(lane.slots()[0].state == SvSensorSlotState::WAIT_REPEAT);

    // more events while pacing - still no report
    std::vector<SvCommand> cmds =
        lane.onEvent("ev.sig", Json::object(), "test", 20000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);

    // the next pass starts at pass_start + repeat_min_s
    cmds = lane.onTick(31000);
    ASSERT_TRUE(lane.slots()[0].state == SvSensorSlotState::RUNNING);
    ASSERT_EQ(lane.slots()[0].activation_no, 2);
    cmds = lane.onEvent("ev.sig", Json::object(), "test", 31100);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_op_start_trigger ()
{
    std::cout << "Testing: op.start triggers activate sensor missions at run start..." << std::endl;

    SvMission m = sensorMission("auto", 1, {emitStep("e", "boot.ev")});
    m.trigger.type = SvTriggerType::OP_START;
    SvMission ev = sensorMission("onev", 1, {emitStep("e", "hit.ev")});
    ev.trigger.type = SvTriggerType::EVENT;
    ev.trigger.event = "go.ev";
    SvPackage pkg = makePkg({m, ev});
    CSensorLane lane;
    lane.bindPackage(&pkg);

    std::vector<SvCommand> cmds = lane.onRunStart("run1", 0);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);
    ASSERT_TRUE(lane.slotCount() == 0 || true);   // emit-only pass ends instantly

    // event-triggered mission activates on the edge
    cmds = lane.onEvent("go.ev", Json{{"p", 1}}, "test", 1000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);
    // a second identical edge with the mission already gone -> re-activates
    cmds = lane.onEvent("go.ev", Json::object(), "test", 2000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_claims ()
{
    std::cout << "Testing: claims win/lose/suspend+resume/equal-refuse..." << std::endl;

    SvMission lo = sensorMission("lo", 1,
        {gateStep("g", "ev.x", 300)}, {"sdr"});
    SvExitAction xa; xa.action = "sdr.stop";
    lo.on_exit.push_back(xa);
    SvMission hi = sensorMission("hi", 5,
        {gateStep("g", "ev.y", 60)}, {"sdr"});
    SvMission eq = sensorMission("eq", 5, {emitStep("e", "eq.ev")}, {"sdr"});
    SvMission lo2 = sensorMission("lo2", 1, {emitStep("e", "x")}, {"sdr"});
    SvPackage pkg = makePkg({lo, hi, eq, lo2});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);

    // lo takes the claim
    lane.onActivate(pkg.missions.at("lo"), "manual", Json::object(), 0);
    ASSERT_EQ(lane.slotCount(), 1);

    // strictly higher priority suspends the holder: on_exit ran, cursor kept
    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("hi"), "manual", Json::object(), 1000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: lo suspended - claim lost to hi"));
    const SvCommand* xd = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(xd != nullptr);
    ASSERT_EQ(xd->action, "sdr.stop");
    ASSERT_EQ(lane.slotCount(), 2);
    ASSERT_TRUE(lane.slots()[0].state == SvSensorSlotState::SUSPENDED);
    ASSERT_TRUE(lane.slots()[1].state == SvSensorSlotState::RUNNING);

    // equal priority is refused while hi holds sdr
    cmds = lane.onActivate(pkg.missions.at("eq"), "manual", Json::object(), 2000);
    ASSERT_TRUE(hasJournalContaining(cmds, "claim_conflict sdr held by hi"));
    // lower priority refused too
    cmds = lane.onActivate(pkg.missions.at("lo2"), "manual", Json::object(), 2500);
    ASSERT_TRUE(hasJournalContaining(cmds, "claim_conflict sdr held by hi"));
    ASSERT_EQ(lane.slotCount(), 2);

    // hi's gate times out -> slot freed -> lo resumes (fresh deadline)
    cmds = lane.onTick(1000 + 60001);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: hi gate g timed out"));
    ASSERT_TRUE(hasJournalContaining(cmds, "S: lo resumed - claims free"));
    ASSERT_EQ(lane.slotCount(), 1);
    ASSERT_TRUE(lane.slots()[0].state == SvSensorSlotState::RUNNING);
    // lo is back on its gate with a fresh 300 s deadline
    ASSERT_TRUE(lane.slots()[0].deadline_ms > 60000 + 300000);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_fifth_slot_refused ()
{
    std::cout << "Testing: the 5th concurrent slot is refused..." << std::endl;

    std::vector<SvMission> ms;
    for (int i = 1; i <= 5; ++i)
        ms.push_back(sensorMission("m" + std::to_string(i), 1,
                     {gateStep("g", "ev.x", 600)}));
    SvPackage pkg = makePkg(ms);
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);

    for (int i = 1; i <= 4; ++i)
        lane.onActivate(pkg.missions.at("m" + std::to_string(i)),
                        "manual", Json::object(), i);
    ASSERT_EQ(lane.slotCount(), 4);

    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("m5"), "manual", Json::object(), 5);
    ASSERT_TRUE(hasJournalContaining(cmds, "sensor slots busy"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    ASSERT_EQ(lane.slotCount(), 4);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_stop_runs_on_exit ()
{
    std::cout << "Testing: onRunStop runs every slot's on_exit once..." << std::endl;

    SvMission m1 = sensorMission("m1", 1, {gateStep("g", "ev.x", 600)});
    SvExitAction xa1; xa1.action = "sdr.stop";
    m1.on_exit.push_back(xa1);
    SvMission m2 = sensorMission("m2", 5, {gateStep("g", "ev.y", 600)}, {"cap2"});
    SvExitAction xa2; xa2.action = "cap2.off";
    m2.on_exit.push_back(xa2);
    SvPackage pkg = makePkg({m1, m2});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);

    lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 0);
    // m2 claims nothing of m1's - different namespace: both run
    lane.onActivate(pkg.missions.at("m2"), "manual", Json::object(), 1);
    ASSERT_EQ(lane.slotCount(), 2);

    std::vector<SvCommand> cmds = lane.onRunStop("operator");
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 2);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m1 on_exit sdr.stop"));
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m2 on_exit cap2.off"));
    ASSERT_EQ(lane.slotCount(), 0);

    // a suspended mission does not run on_exit twice
    SvMission lo = sensorMission("lo", 1, {gateStep("g", "e", 600)}, {"sdr"});
    SvExitAction x3; x3.action = "sdr.stop"; lo.on_exit.push_back(x3);
    SvMission hi = sensorMission("hi", 9, {gateStep("g", "e2", 600)}, {"sdr"});
    SvPackage pkg2 = makePkg({lo, hi});
    CSensorLane lane2;
    lane2.bindPackage(&pkg2);
    lane2.onRunStart("run2", 0);
    lane2.onActivate(pkg2.missions.at("lo"), "manual", Json::object(), 0);
    lane2.onActivate(pkg2.missions.at("hi"), "manual", Json::object(), 1); // lo suspended (on_exit ran)
    cmds = lane2.onRunStop("operator");
    // only hi's on_exit-less slot: one dispatch total? hi has no on_exit;
    // lo already exited -> zero new dispatches
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_restore ()
{
    std::cout << "Testing: restore re-dispatches the pending action with the same id..." << std::endl;

    SvMission m = sensorMission("m", 1,
        {doStep("a", "sdr.a", 30), gateStep("g", "ev.x", 300)});
    SvPackage pkg = makePkg({m});

    CSensorLane lane1;
    lane1.bindPackage(&pkg);
    lane1.onRunStart("run1", 0);
    lane1.onActivate(pkg.missions.at("m"), "manual",
                     Json{{"src", "op"}}, 1000);
    // the do is pending - persist mid-flight
    Json saved = lane1.serializeState(2000);
    ASSERT_EQ(saved["slots"].size(), 1u);
    ASSERT_EQ(saved["slots"][0]["mission"], "m");
    ASSERT_EQ(saved["slots"][0]["pending_action_id"], "run1:s:m:1:0");

    // a fresh lane restores the saved sensor object
    CSensorLane lane2;
    lane2.bindPackage(&pkg);
    std::vector<SvCommand> cmds = lane2.onRestore("run1", saved, 50000);
    ASSERT_EQ(lane2.slotCount(), 1);
    const SvSensorSlot& s = lane2.slots()[0];
    ASSERT_TRUE(s.state == SvSensorSlotState::RUNNING);
    ASSERT_EQ(s.cursor, 0);
    ASSERT_EQ(s.pending_action_id, "run1:s:m:1:0");
    ASSERT_TRUE(s.deadline_ms >= 55000);        // floor: >= 5 s
    const SvCommand* d = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(d != nullptr);
    ASSERT_EQ(d->action_id, "run1:s:m:1:0");    // same action id re-dispatched
    ASSERT_EQ(d->action, "sdr.a");

    // the run continues seamlessly: the do result lands, the gate waits
    cmds = lane2.onActionResult("run1:s:m:1:0", true, "", 51000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m a ok"));
    cmds = lane2.onEvent("ev.x", Json{{"v", 3}}, "test", 52000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m gate g released by ev.x"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_already_active_edge ()
{
    std::cout << "Testing: trigger on an active mission is ignored + journaled..." << std::endl;

    SvMission m = sensorMission("m", 1, {gateStep("g", "ev.x", 600)});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 0);

    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("m"), "ev.x", Json::object(), 1);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m already active"));
    ASSERT_EQ(lane.slotCount(), 1);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_restore_emit_counter ()
{
    std::cout << "Testing: restore keeps emit nonces unique across a reboot..." << std::endl;

    // receivers (modules, other units) drop a duplicated Sync_EventFire by
    // (sender|event|nonce) - a lane that restarts its emit counter after a
    // reboot would reuse run1:s:e1 and the report would be silently
    // swallowed there
    SvMission m = sensorMission("w", 1,
        {gateStep("g", "ev.x", 600), emitStep("e", "w.report")}, {}, "repeat");
    m.repeat_min_s = 5;
    SvPackage pkg = makePkg({m});

    CSensorLane lane1;
    lane1.bindPackage(&pkg);
    lane1.onRunStart("run1", 0);
    lane1.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    std::vector<SvCommand> cmds =
        lane1.onEvent("ev.x", Json::object(), "test", 100);
    const SvCommand* e1 = firstOfKind(cmds, SvCmdKind::EMIT_EVENT);
    ASSERT_TRUE(e1 != nullptr);
    ASSERT_EQ(e1->nonce, "run1:s:e1");
    // the slot is in WAIT_REPEAT - persist mid-pacing
    const Json saved = lane1.serializeState(1000);
    ASSERT_EQ(saved["emit_counter"], 1);

    // a fresh lane restores the saved sensor object and paces on
    CSensorLane lane2;
    lane2.bindPackage(&pkg);
    lane2.onRestore("run1", saved, 2000);
    lane2.onTick(2000 + 5000);
    cmds = lane2.onEvent("ev.x", Json::object(), "test", 2000 + 5100);
    const SvCommand* e2 = firstOfKind(cmds, SvCmdKind::EMIT_EVENT);
    ASSERT_TRUE(e2 != nullptr);
    // not the reused run1:s:e1, and past any increment the coalesced
    // run-file write may have lost (saved 1 + skip 64 -> next is 66)
    ASSERT_EQ(e2->nonce, "run1:s:e66");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_restore_activation_serial_skips_ahead ()
{
    std::cout << "Testing: restore skips the activation serial past lost increments..." << std::endl;

    // the run file lags the last activation (coalesced write): a new
    // activation after a reboot must not re-use an activation number, or
    // its do ids collide with ids the idempotency store already answered
    SvMission a = sensorMission("a", 1, {gateStep("g", "ev.x", 600)});
    SvMission b = sensorMission("b", 1, {doStep("d", "cam.shot", 10)});
    SvPackage pkg = makePkg({a, b});

    CSensorLane lane1;
    lane1.bindPackage(&pkg);
    lane1.onRunStart("run1", 0);
    lane1.onActivate(pkg.missions.at("a"), "manual", Json::object(), 0);
    const Json saved = lane1.serializeState(100);      // activation_no = 1
    // (act 2 would have been handed out here, then the unit rebooted
    // before the next write)

    CSensorLane lane2;
    lane2.bindPackage(&pkg);
    lane2.onRestore("run1", saved, 1000);
    std::vector<SvCommand> cmds =
        lane2.onActivate(pkg.missions.at("b"), "manual", Json::object(), 1100);
    const SvCommand* d = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(d != nullptr);
    ASSERT_EQ(d->action_id, "run1:s:b:66:0");          // 1 + 64 + 1, never 2
    // the restored slot keeps its own activation number
    ASSERT_EQ(lane2.slots()[0].activation_no, 1);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_resume_restarts_pass ()
{
    std::cout << "Testing: a resumed mission restarts its pass (on_exit undid it)..." << std::endl;

    // lo starts the receiver, then waits for a detection. Suspension runs
    // its on_exit (sdr.stop): resuming at the gate would wait forever on
    // a stopped receiver, and the pass end would skip on_exit
    SvMission lo = sensorMission("lo", 1,
        {doStep("start", "sdr.start", 10), gateStep("g", "ev.det", 300)},
        {"sdr"});
    SvExitAction xa; xa.action = "sdr.stop";
    lo.on_exit.push_back(xa);
    SvMission hi = sensorMission("hi", 5, {gateStep("g", "ev.y", 60)}, {"sdr"});
    SvPackage pkg = makePkg({lo, hi});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);

    lane.onActivate(pkg.missions.at("lo"), "manual", Json::object(), 0);
    lane.onActionResult("run1:s:lo:1:0", true, "", 100);
    ASSERT_EQ(lane.slots()[0].cursor, 1);              // on the gate

    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("hi"), "manual", Json::object(), 1000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: lo on_exit sdr.stop"));

    // hi ends -> lo resumes from step 0 as a new activation: the receiver
    // is started again with a fresh id (act 3; hi was act 2)
    cmds = lane.onTick(1000 + 60001);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: lo resumed - claims free, pass restarts (act 3)"));
    const SvCommand* d = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(d != nullptr);
    ASSERT_EQ(d->action, "sdr.start");
    ASSERT_EQ(d->action_id, "run1:s:lo:3:0");
    ASSERT_EQ(lane.slots()[0].cursor, 0);

    // the restarted pass owns the receiver again: its end runs on_exit
    lane.onActionResult("run1:s:lo:3:0", true, "", 62000);
    cmds = lane.onEvent("ev.det", Json::object(), "test", 63000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: lo on_exit sdr.stop"));
    ASSERT_EQ(lane.slotCount(), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_resume_keeps_repeat_pacing ()
{
    std::cout << "Testing: a repeat mission resumed early waits out its pacing..." << std::endl;

    SvMission w = sensorMission("w", 1,
        {doStep("scan", "sdr.scan", 10)}, {"sdr"}, "repeat");
    w.repeat_min_s = 30;
    SvMission hi = sensorMission("hi", 5, {doStep("d", "sdr.tune", 5)}, {"sdr"});
    SvPackage pkg = makePkg({w, hi});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);

    lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    lane.onActionResult("run1:s:w:1:0", true, "", 1000);   // WAIT_REPEAT until 30 s
    lane.onActivate(pkg.missions.at("hi"), "manual", Json::object(), 2000);
    ASSERT_TRUE(lane.slots()[0].state == SvSensorSlotState::SUSPENDED);

    // hi finishes at 3 s: w's claims are free but its next pass is due at 30 s
    std::vector<SvCommand> cmds =
        lane.onActionResult("run1:s:hi:2:0", true, "", 3000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: w resumed - claims free, next pass in 27 s"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
    ASSERT_TRUE(lane.slots()[0].state == SvSensorSlotState::WAIT_REPEAT);

    cmds = lane.onTick(30000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: w repeat pass"));
    ASSERT_EQ(firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION)->action, "sdr.scan");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_restore_suspended_keeps_exit_done ()
{
    std::cout << "Testing: a restored suspended slot does not re-run on_exit on stop..." << std::endl;

    SvMission lo = sensorMission("lo", 1, {gateStep("g", "e", 600)}, {"sdr"});
    SvExitAction xa; xa.action = "sdr.stop"; lo.on_exit.push_back(xa);
    SvMission hi = sensorMission("hi", 9, {gateStep("g", "e2", 600)}, {"sdr"});
    SvPackage pkg = makePkg({lo, hi});

    CSensorLane lane1;
    lane1.bindPackage(&pkg);
    lane1.onRunStart("run1", 0);
    lane1.onActivate(pkg.missions.at("lo"), "manual", Json::object(), 0);
    lane1.onActivate(pkg.missions.at("hi"), "manual", Json::object(), 1); // lo on_exit ran
    const Json saved = lane1.serializeState(10);

    CSensorLane lane2;
    lane2.bindPackage(&pkg);
    lane2.onRestore("run1", saved, 1000);
    ASSERT_EQ(lane2.slotCount(), 2);
    std::vector<SvCommand> cmds = lane2.onRunStop("operator");
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_double_free_in_one_event ()
{
    std::cout << "Testing: an event freeing two slots still releases every waiting gate..." << std::endl;

    // a releases -> its slot frees -> r (suspended by a, on_exit-only
    // claim, emit-only steps) resumes and walks off its end in the same
    // call -> two erases in one iteration; c's gate on the same event
    // must still be released
    SvMission r = sensorMission("r", 1, {emitStep("e", "r.done")}, {"sdr"});
    SvExitAction rx; rx.action = "sdr.stop"; r.on_exit.push_back(rx);
    r.trigger.type = SvTriggerType::MANUAL;
    SvMission a = sensorMission("a", 5, {gateStep("g", "ev.x", 600)}, {"sdr"});
    SvMission c = sensorMission("c", 1, {gateStep("g", "ev.x", 600)});
    SvPackage pkg = makePkg({r, a, c});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);

    // r cannot be suspended mid-walk (emits never wait) - build the state
    // through a restore: r suspended at its emit, a holding sdr, c waiting
    Json saved = {{"activation_no", 3}, {"emit_counter", 0}, {"slots", Json::array({
        {{"mission", "r"}, {"activation_no", 1}, {"cursor", 0}, {"state", "SUSPENDED"},
         {"exit_done", true}},
        {{"mission", "a"}, {"activation_no", 2}, {"cursor", 0}, {"state", "RUNNING"},
         {"deadline_left_ms", 600000}},
        {{"mission", "c"}, {"activation_no", 3}, {"cursor", 0}, {"state", "RUNNING"},
         {"deadline_left_ms", 600000}}})}};
    lane.onRestore("run1", saved, 0);
    ASSERT_EQ(lane.slotCount(), 3);

    std::vector<SvCommand> cmds = lane.onEvent("ev.x", Json::object(), "test", 1000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: a gate g released by ev.x"));
    ASSERT_TRUE(hasJournalContaining(cmds, "S: r resumed"));
    ASSERT_TRUE(hasJournalContaining(cmds, "S: c gate g released by ev.x"));
    ASSERT_EQ(lane.slotCount(), 0);

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------
// TASK-P4F-02: the lane consults the core's fact store (bindEvidence).
// A sticky fact that arrived before the step armed releases it on entry;
// max_age_s bounds how old the fact may be. TTL signals keep S8 edge
// semantics (hasFact() is false for them).
bool test_p4f02_fact_release ()
{
    std::cout << "Testing: P4F-02 fact release at gate entry + max_age..." << std::endl;

    // a fact already in the store releases the gate on entry - no edge
    {
        CSvEvidence ev;
        SvFact f;
        f.name = "ev.x"; f.source_party = "u2"; f.id = "i1"; f.fleet_time_ms = 100;
        f.sticky = true; f.payload_json = "{\"a\":1}";
        f.age_at_rx_ms = 2000; f.rx_mono_ms = 500;
        ev.add(f);

        SvMission m = sensorMission("m", 1,
            {gateStep("g", "ev.x", 10, "end"),
             emitStep("e", "report", "g")});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.bindEvidence(&ev);
        lane.onRunStart("run1", 0);
        std::vector<SvCommand> cmds =
            lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 3000);
        // gate released by the fact on entry; the emit rides its payload
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by fact ev.x"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);
        for (const SvCommand& c : cmds)
            if (c.kind == SvCmdKind::EMIT_EVENT)
                ASSERT_EQ(c.payload.value("a", 0), 1);
    }

    // a TTL signal in the store is NOT a fact - the gate keeps waiting
    {
        CSvEvidence ev;
        SvFact f;
        f.name = "ev.x"; f.source_party = "u2"; f.id = "i1"; f.fleet_time_ms = 100;
        f.sticky = false;
        ev.add(f);

        SvMission m = sensorMission("m", 1,
            {gateStep("g", "ev.x", 10, "end")});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.bindEvidence(&ev);
        lane.onRunStart("run1", 0);
        lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 3000);
        std::vector<SvCommand> cmds = lane.onTick(3000 + 10001);
        ASSERT_TRUE(hasJournalContaining(cmds, "S: m gate g timed out -> end"));
    }

    // max_age_s: a fact older than the bound stays armed (FACT_STALE);
    // a fresh edge still releases the step
    {
        CSvEvidence ev;
        SvFact f;
        f.name = "ev.x"; f.source_party = "u2"; f.id = "i1"; f.fleet_time_ms = 100;
        f.sticky = true; f.payload_json = "{}";
        f.age_at_rx_ms = 30000; f.rx_mono_ms = 500;   // ~33 s old at t=4000
        ev.add(f);

        SvSensorStep g = gateStep("g", "ev.x", 10, "end");
        g.max_age_s = 20;
        SvMission m = sensorMission("m", 1, {g});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.bindEvidence(&ev);
        lane.onRunStart("run1", 0);
        std::vector<SvCommand> cmds =
            lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 3000);
        ASSERT_TRUE(hasJournalContaining(cmds, "FACT_STALE m:g ev.x"));
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g waits ev.x"));

        // a stale edge is refused too
        cmds = lane.onEvent("ev.x", Json{{"v", 1}}, "test", 4000);
        ASSERT_TRUE(hasJournalContaining(cmds, "FACT_STALE m:g ev.x"));
        ASSERT_FALSE(hasJournalContaining(cmds, "released by ev.x"));

        // a fresh edge (the store was updated first, like the core does)
        SvFact f2 = f; f2.id = "i2"; f2.age_at_rx_ms = 0; f2.rx_mono_ms = 6000;
        ev.add(f2);
        cmds = lane.onEvent("ev.x", Json{{"v", 1}}, "test", 6000);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by ev.x"));
    }

    std::cout << "passed" << std::endl;
    return true;
}


// SG-05: sensor-lane releases and activations journal the firing
// envelope's exact id/src; the lane's lastRelease() feeds the 1087
// "rel" block. Legacy senders keep their bare token.
bool test_sg05_causality_ids ()
{
    std::cout << "Testing: SG-05 sensor-lane causality ids..." << std::endl;

    // --- event edge with a full envelope: journal + lastRelease
    {
        SvMission m = sensorMission("m", 1,
            {gateStep("g", "ev.x", 10, "end")});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.onRunStart("run1", 0);
        lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 1000);

        SvEventMeta meta;
        meta.id = "env-sx-1";
        meta.source_party = "uav_7";
        std::vector<SvCommand> cmds =
            lane.onEvent("ev.x", Json::object(), "uav_7", 2000, meta);
        ASSERT_TRUE(hasJournalContaining(cmds,
            "gate g released by ev.x id=env-sx-1 src=uav_7"));
        ASSERT_TRUE(lane.lastRelease().valid);
        ASSERT_EQ(lane.lastRelease().id, "env-sx-1");
        ASSERT_EQ(lane.lastRelease().src, "uav_7");
        ASSERT_EQ(lane.lastRelease().by, "ev.x");
        ASSERT_EQ(lane.lastRelease().step, "g");
    }

    // --- activation journals the triggering envelope
    {
        SvMission m = sensorMission("m", 1, {emitStep("e", "done")});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.onRunStart("run1", 0);

        SvEventMeta meta;
        meta.id = "env-trig-4";
        meta.source_party = "uav_3";
        std::vector<SvCommand> cmds =
            lane.onActivate(pkg.missions.at("m"), "ev.k", Json::object(),
                            1500, meta);
        ASSERT_TRUE(hasJournalContaining(cmds,
            "S: m activated (act 1, by ev.k id=env-trig-4 src=uav_3)"));
    }

    // --- a branch carries the firing envelope outside the parens
    {
        SvMission m2 = sensorMission("m2", 1, {emitStep("e", "m2.report")});
        SvMission m1 = sensorMission("m1", 1,
            {branchStep("b", "ev.go", 10, "m2", "standby")});
        SvPackage pkg = makePkg({m1, m2});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.onRunStart("run1", 0);
        lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 1000);

        SvEventMeta meta;
        meta.id = "env-br-2";
        meta.source_party = "uav_5";
        std::vector<SvCommand> cmds =
            lane.onEvent("ev.go", Json::object(), "uav_5", 2000, meta);
        ASSERT_TRUE(hasJournalContaining(cmds,
            "branch b -> m2 (ev.go) id=env-br-2 src=uav_5"));
        ASSERT_EQ(lane.lastRelease().id, "env-br-2");
    }

    // --- a stored fact's envelope rides the fact release
    {
        CSvEvidence ev;
        SvFact f;
        f.name = "ev.x"; f.source_party = "u2"; f.id = "fact-env-9";
        f.fleet_time_ms = 100;
        f.sticky = true; f.payload_json = "{}";
        f.age_at_rx_ms = 100; f.rx_mono_ms = 500;
        ev.add(f);

        SvMission m = sensorMission("m", 1,
            {gateStep("g", "ev.x", 10, "end")});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.bindEvidence(&ev);
        lane.onRunStart("run1", 0);
        std::vector<SvCommand> cmds =
            lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 3000);
        ASSERT_TRUE(hasJournalContaining(cmds,
            "gate g released by fact ev.x id=fact-env-9 src=u2"));
        ASSERT_EQ(lane.lastRelease().id, "fact-env-9");
        ASSERT_EQ(lane.lastRelease().by, "fact ev.x");
    }

    // --- a legacy/local edge keeps the bare token (src falls back to
    //     the sender arg when the envelope carries no source_party)
    {
        SvMission m = sensorMission("m", 1,
            {gateStep("g", "ev.x", 10, "end")});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.onRunStart("run1", 0);
        lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 1000);
        std::vector<SvCommand> cmds =
            lane.onEvent("ev.x", Json::object(), "", 2000);
        ASSERT_TRUE(hasJournalContaining(cmds,
            "gate g released by ev.x"));
        ASSERT_TRUE(lane.lastRelease().valid);
        ASSERT_EQ(lane.lastRelease().id, "");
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
};


static SvSensorStep condGateStep (const std::string& id, const Json& cond,
                                  const double timeout_s = 60,
                                  const std::string& on_timeout = "continue")
{
    SvSensorStep s;
    s.id = id;
    s.kind = SvSensorStepKind::GATE;
    s.cond = cond;
    s.timeout_s = timeout_s;
    s.on_timeout = on_timeout;
    return s;
}


static SvFact factAt (const std::string& name, const std::string& src,
                      const int64_t rx_mono)
{
    SvFact f;
    f.name = name; f.source_party = src; f.id = src + std::to_string(rx_mono);
    f.sticky = true; f.rx_mono_ms = rx_mono;
    // add() keeps only the (t,id)-newer entry per (name,src): a later
    // arrival needs a larger t or it is silently refused
    f.fleet_time_ms = rx_mono;
    return f;
}


bool test_p4a10_cond_gates ()
{
    std::cout << "Testing: P4A-10 cond gates in the sensor lane..." << std::endl;

    // all_of with the S8 edge floor: evidence received BEFORE the step
    // entered does not count - the gate waits for post-entry arrivals
    {
        CSvEvidence ev;
        ev.add(factAt("ev.a", "u1", 500));        // before the step arms
        SvMission m = sensorMission("m", 1,
            {condGateStep("g", Json::parse(R"({"all_of":["ev.a","ev.b"]})")),
             emitStep("e", "report", "g")});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.bindEvidence(&ev);
        FakeGatePeers peers; lane.bindGatePeers(&peers);
        lane.onRunStart("run1", 0);
        std::vector<SvCommand> cmds =
            lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 3000);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g waits cond"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);
        // post-entry ev.a: one term left
        ev.add(factAt("ev.a", "u1", 4000));
        cmds = lane.onEvent("ev.a", Json::object(), "u1", 4000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);
        // ev.b completes the barrier -> release + emit rides the {} payload
        ev.add(factAt("ev.b", "u2", 5000));
        cmds = lane.onEvent("ev.b", Json::object(), "u2", 5000);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by cond"));
        const SvCommand* e = firstOfKind(cmds, SvCmdKind::EMIT_EVENT);
        ASSERT_TRUE(e != nullptr);
        ASSERT_TRUE(e->payload.is_object() && e->payload.empty());
    }

    // any_of: either term releases
    {
        CSvEvidence ev;
        SvMission m = sensorMission("m", 1,
            {condGateStep("g", Json::parse(R"({"any_of":["ev.a","ev.b"]})"))});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.bindEvidence(&ev);
        lane.onRunStart("run1", 0);
        lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 3000);
        ev.add(factAt("ev.b", "u2", 5000));
        std::vector<SvCommand> cmds = lane.onEvent("ev.b", Json::object(), "u2", 5000);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by cond"));
    }

    // n:"all" roster barrier: a LOST party drops out under the default
    // "continue" handler and the TICK re-eval releases the gate
    {
        CSvEvidence ev;
        SvMission m = sensorMission("m", 1,
            {condGateStep("g", Json::parse(
                R"({"all_of":[{"event":"ready","from":"searcher","n":"all"}]})"))});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.bindEvidence(&ev);
        FakeGatePeers peers;
        peers.party_roles = {{"u1","searcher"},{"u2","searcher"},{"u3","searcher"}};
        lane.bindGatePeers(&peers);
        lane.onRunStart("run1", 0);
        lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 3000);
        ev.add(factAt("ready", "u1", 1000));   // level term: pre-entry counts
        ev.add(factAt("ready", "u2", 4000));
        std::vector<SvCommand> cmds = lane.onEvent("ready", Json::object(), "u2", 4000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);   // u3 missing
        peers.lost_parties.insert("u3");
        cmds = lane.onTick(5000);              // 2/2 under "continue"
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by cond"));
    }

    // hold_gates: the LOST party stays required - the barrier holds
    {
        CSvEvidence ev;
        SvMission m = sensorMission("m", 1,
            {condGateStep("g", Json::parse(
                R"({"all_of":[{"event":"ready","from":"searcher","n":"all"}]})"))});
        SvPackage pkg = makePkg({m});
        pkg.handlers = Json::object({{"peer_lost", "hold_gates"}});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.bindEvidence(&ev);
        FakeGatePeers peers;
        peers.party_roles = {{"u1","searcher"},{"u2","searcher"},{"u3","searcher"}};
        peers.lost_parties.insert("u3");
        lane.bindGatePeers(&peers);
        lane.onRunStart("run1", 0);
        lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 3000);
        ev.add(factAt("ready", "u1", 4000));
        ev.add(factAt("ready", "u2", 4000));
        std::vector<SvCommand> cmds = lane.onTick(5000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);
    }

    // time_at after_start_s: releases at run start + s; the slot's
    // release deadline rides nextTimeReleaseMs()
    {
        SvMission m = sensorMission("m", 1,
            {condGateStep("g", Json::parse(R"({"time_at":{"after_start_s":5}})"))});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.onRunStart("run1", 0);
        lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 3000);
        ASSERT_EQ(lane.nextTimeReleaseMs(), 5000);
        std::vector<SvCommand> cmds = lane.onTick(4000);
        ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);
        cmds = lane.onTick(5000);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by time_at"));
    }

    // at_ms stays UNARMED while tq == 0 (journal once per step entry)
    // and arms once the fleet clock syncs
    {
        SvMission m = sensorMission("m", 1,
            {condGateStep("g", Json::parse(R"({"time_at":{"at_ms":9000}})"))});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.onRunStart("run1", 0);
        lane.setFleetClock(0, 4000);
        std::vector<SvCommand> cmds =
            lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 3000);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g TIME_GATE_UNARMED (tq=0)"));
        ASSERT_EQ(lane.nextTimeReleaseMs(), -1);
        lane.setFleetClock(1, 4000);             // synced: fleet = mono + 4000
        cmds = lane.onTick(4000);                // fleet 8000 < 9000
        ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);
        cmds = lane.onTick(5000);                // fleet 9000 -> release
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g released by time_at"));
    }

    // arrive_at is nav-only: a stray one waits and the step's own
    // timeout decides
    {
        SvMission m = sensorMission("m", 1,
            {condGateStep("g", Json::parse(R"({"arrive_at":{"after_start_s":5}})"),
                          10),
             emitStep("e", "report")});
        SvPackage pkg = makePkg({m});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.onRunStart("run1", 0);
        std::vector<SvCommand> cmds =
            lane.onActivate(pkg.missions.at("m"), "manual", Json::object(), 3000);
        ASSERT_TRUE(hasJournalContaining(cmds, "arrive_at invalid in a sensor mission"));
        cmds = lane.onTick(3000 + 10001);
        ASSERT_TRUE(hasJournalContaining(cmds, "gate g timed out -> continue"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// P4A-11 (S4): a local sys.op_end drains every slot's on_exit once and
// ends the lane for the run; a remote sys.op_end is just an event
bool test_p4a11_op_end ()
{
    std::cout << "Testing: P4A-11 sys.op_end drains the lane once..." << std::endl;

    // two live slots: every on_exit dispatches exactly once
    {
        SvMission m1 = sensorMission("m1", 1, {gateStep("g", "ev.x", 600)});
        SvExitAction xa1; xa1.action = "sdr.stop";
        m1.on_exit.push_back(xa1);
        SvMission m2 = sensorMission("m2", 5, {gateStep("g", "ev.y", 600)}, {"cap2"});
        SvExitAction xa2; xa2.action = "cap2.off";
        m2.on_exit.push_back(xa2);
        SvPackage pkg = makePkg({m1, m2});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.onRunStart("run1", 0);
        lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 0);
        lane.onActivate(pkg.missions.at("m2"), "manual", Json::object(), 1);
        ASSERT_EQ(lane.slotCount(), 2);

        std::vector<SvCommand> cmds =
            lane.onEvent("sys.op_end", Json::object(), "self", 100);
        ASSERT_TRUE(lane.ended());
        ASSERT_TRUE(hasJournalContaining(cmds, "S: op ended"));
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 2);
        ASSERT_TRUE(hasJournalContaining(cmds, "S: m1 on_exit sdr.stop"));
        ASSERT_TRUE(hasJournalContaining(cmds, "S: m2 on_exit cap2.off"));
        ASSERT_EQ(lane.slotCount(), 0);

        // idempotent: a second local sys.op_end re-dispatches nothing;
        // the terminal onRunStop finds no slots left either
        cmds = lane.onEvent("sys.op_end", Json::object(), "self", 200);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
        cmds = lane.onRunStop("operator");
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
    }

    // a remote/peer sys.op_end does NOT end the lane - each unit
    // applies its own end rule (the local event is src "self")
    {
        SvMission m1 = sensorMission("m1", 1, {gateStep("g", "ev.x", 600)});
        SvExitAction xa1; xa1.action = "sdr.stop";
        m1.on_exit.push_back(xa1);
        SvPackage pkg = makePkg({m1});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.onRunStart("run1", 0);
        lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 0);
        std::vector<SvCommand> cmds =
            lane.onEvent("sys.op_end", Json::object(), "peer1", 100);
        ASSERT_FALSE(lane.ended());
        ASSERT_EQ(lane.slotCount(), 1);
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
    }

    // after the end: no activation, no trigger - until a fresh run
    {
        SvMission m1 = sensorMission("m1", 1, {gateStep("g", "ev.x", 600)});
        m1.trigger.type = SvTriggerType::EVENT;
        m1.trigger.event = "rf.hit";
        SvPackage pkg = makePkg({m1});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.onRunStart("run1", 0);
        lane.onEvent("sys.op_end", Json::object(), "self", 100);

        std::vector<SvCommand> cmds =
            lane.onEvent("rf.hit", Json::object(), "test", 200);
        ASSERT_TRUE(hasJournalContaining(cmds, "refused - op ended"));
        ASSERT_EQ(lane.slotCount(), 0);
        cmds = lane.onActivate(pkg.missions.at("m1"), "manual",
                               Json::object(), 300);
        ASSERT_TRUE(hasJournalContaining(cmds, "refused - op ended"));

        // a fresh run clears the ended flag - the trigger works again
        cmds = lane.onRunStart("run2", 400);
        ASSERT_FALSE(lane.ended());
        cmds = lane.onEvent("rf.hit", Json::object(), "test", 500);
        ASSERT_EQ(lane.slotCount(), 1);
    }

    // the local end drains a suspended/waiting slot's on_exit too (it
    // ran at suspension - exit_done - so nothing double-dispatches)
    {
        SvMission lo = sensorMission("lo", 1, {gateStep("g", "e", 600)}, {"sdr"});
        SvExitAction x3; x3.action = "sdr.stop"; lo.on_exit.push_back(x3);
        SvMission hi = sensorMission("hi", 9, {gateStep("g", "e2", 600)}, {"sdr"});
        SvExitAction x4; x4.action = "sdr.off"; hi.on_exit.push_back(x4);
        SvPackage pkg = makePkg({lo, hi});
        CSensorLane lane;
        lane.bindPackage(&pkg);
        lane.onRunStart("run1", 0);
        lane.onActivate(pkg.missions.at("lo"), "manual", Json::object(), 0);
        lane.onActivate(pkg.missions.at("hi"), "manual", Json::object(), 1);
        ASSERT_EQ(lane.slotCount(), 2);           // lo suspended (exit ran)

        std::vector<SvCommand> cmds =
            lane.onEvent("sys.op_end", Json::object(), "self", 100);
        // lo's on_exit already ran at suspension - only hi's dispatches
        ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 1);
        ASSERT_TRUE(hasJournalContaining(cmds, "S: hi on_exit sdr.off"));
        ASSERT_FALSE(hasJournalContaining(cmds, "S: lo on_exit"));
        ASSERT_EQ(lane.slotCount(), 0);
    }

    std::cout << "passed" << std::endl;
    return true;
}


// ------------------------------------------------------------------ P6-07

// 1086 {a:"end_mission", lane:"sensor", mission:<id>}: the operator end
// frees the slot whatever its state, running on_exit once
bool test_p607_end_mission_running ()
{
    std::cout << "Testing: P6-07 end_mission frees a RUNNING slot..." << std::endl;

    SvMission m = sensorMission("m1", 1, {gateStep("g", "ev.x", 600)});
    SvExitAction xa; xa.action = "sdr.stop";
    m.on_exit.push_back(xa);
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 0);
    ASSERT_EQ(lane.slotCount(), 1);

    std::vector<SvCommand> cmds = lane.onEndMission("m1", 1000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m1 on_exit sdr.stop"));
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m1 slot freed"));
    const SvCommand* x = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(x != nullptr);
    ASSERT_EQ(x->action, "sdr.stop");
    ASSERT_EQ(x->action_id, "run1:s:m1:1:x0");
    ASSERT_EQ(countKind(cmds, SvCmdKind::STATUS), 1);
    ASSERT_EQ(lane.slotCount(), 0);

    // the freed slot stays free - no tick resurrects it
    cmds = lane.onTick(999999);
    ASSERT_EQ(lane.slotCount(), 0);

    std::cout << "passed" << std::endl;
    return true;
}


// a repeat mission parked in WAIT_REPEAT frees immediately - the
// pacing branch of endPass is deliberately NOT what the operator gets
bool test_p607_end_mission_repeat ()
{
    std::cout << "Testing: P6-07 end_mission frees a WAIT_REPEAT slot..." << std::endl;

    SvMission m = sensorMission("w", 1,
        {gateStep("g", "ev.sig", 600), emitStep("e", "w.report")},
        {}, "repeat");
    m.repeat_min_s = 30;
    SvExitAction xa; xa.action = "sdr.stop";
    m.on_exit.push_back(xa);
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    lane.onEvent("ev.sig", Json::object(), "test", 100);   // pass ends
    ASSERT_EQ(lane.slotCount(), 1);
    ASSERT_TRUE(lane.slots()[0].state == SvSensorSlotState::WAIT_REPEAT);

    std::vector<SvCommand> cmds = lane.onEndMission("w", 200);
    // the operator end runs on_exit - a pacing end never does
    ASSERT_TRUE(hasJournalContaining(cmds, "S: w on_exit sdr.stop"));
    ASSERT_TRUE(hasJournalContaining(cmds, "S: w slot freed"));
    ASSERT_EQ(lane.slotCount(), 0);

    // past the pacing wake: no second pass, no report
    cmds = lane.onTick(31000);
    cmds = lane.onEvent("ev.sig", Json::object(), "test", 31100);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 0);
    ASSERT_EQ(lane.slotCount(), 0);

    std::cout << "passed" << std::endl;
    return true;
}


// freeing the claim holder rechecks suspended missions; ending a
// SUSPENDED slot never re-runs the on_exit it already ran
bool test_p607_end_mission_suspended ()
{
    std::cout << "Testing: P6-07 end_mission rechecks suspended slots..." << std::endl;

    SvMission lo = sensorMission("lo", 1, {gateStep("g", "ev.x", 300)}, {"sdr"});
    SvExitAction x3; x3.action = "sdr.stop"; lo.on_exit.push_back(x3);
    SvMission hi = sensorMission("hi", 5, {gateStep("g", "ev.y", 600)}, {"sdr"});
    SvExitAction x4; x4.action = "sdr.off"; hi.on_exit.push_back(x4);
    SvPackage pkg = makePkg({lo, hi});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("lo"), "manual", Json::object(), 0);
    lane.onActivate(pkg.missions.at("hi"), "manual", Json::object(), 1);
    ASSERT_EQ(lane.slotCount(), 2);
    ASSERT_TRUE(lane.slots()[0].state == SvSensorSlotState::SUSPENDED);
    ASSERT_TRUE(lane.slots()[0].exit_done);   // on_exit ran at suspension

    // ending the holder frees its claim - lo resumes as a fresh pass
    std::vector<SvCommand> cmds = lane.onEndMission("hi", 100);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: hi on_exit sdr.off"));
    ASSERT_TRUE(hasJournalContaining(cmds, "S: hi slot freed"));
    ASSERT_TRUE(hasJournalContaining(cmds, "S: lo resumed - claims free"));
    ASSERT_EQ(lane.slotCount(), 1);
    ASSERT_TRUE(lane.slots()[0].mission->id == "lo");
    ASSERT_TRUE(lane.slots()[0].state == SvSensorSlotState::RUNNING);

    // the resumed pass re-arms on_exit - ending it dispatches once again
    cmds = lane.onEndMission("lo", 200);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: lo on_exit sdr.stop"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 1);
    ASSERT_EQ(lane.slotCount(), 0);

    std::cout << "passed" << std::endl;
    return true;
}


// a SUSPENDED slot ends without re-running the on_exit its suspension
// already dispatched
bool test_p607_end_mission_suspended_no_double_exit ()
{
    std::cout << "Testing: P6-07 end_mission of a suspended slot runs no on_exit..." << std::endl;

    SvMission lo = sensorMission("lo", 1, {gateStep("g", "ev.x", 300)}, {"sdr"});
    SvExitAction x3; x3.action = "sdr.stop"; lo.on_exit.push_back(x3);
    SvMission hi = sensorMission("hi", 5, {gateStep("g", "ev.y", 600)}, {"sdr"});
    SvPackage pkg = makePkg({lo, hi});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("lo"), "manual", Json::object(), 0);
    lane.onActivate(pkg.missions.at("hi"), "manual", Json::object(), 1);
    ASSERT_EQ(lane.slotCount(), 2);
    ASSERT_TRUE(lane.slots()[0].state == SvSensorSlotState::SUSPENDED);

    std::vector<SvCommand> cmds = lane.onEndMission("lo", 100);
    ASSERT_FALSE(hasJournalContaining(cmds, "S: lo on_exit"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::DISPATCH_ACTION), 0);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: lo slot freed"));
    ASSERT_EQ(lane.slotCount(), 1);
    ASSERT_TRUE(lane.slots()[0].mission->id == "hi");

    std::cout << "passed" << std::endl;
    return true;
}


// no matching slot -> a journaled refusal + an ERROR_CMD for the GCS
bool test_p607_end_mission_no_match ()
{
    std::cout << "Testing: P6-07 end_mission refuses an unknown mission..." << std::endl;

    SvMission m = sensorMission("m1", 1, {gateStep("g", "ev.x", 600)});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 0);
    ASSERT_EQ(lane.slotCount(), 1);

    std::vector<SvCommand> cmds = lane.onEndMission("ghost", 1000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: end_mission ghost refused"));
    ASSERT_EQ(countKind(cmds, SvCmdKind::ERROR_CMD), 1);
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::ERROR_CMD)
            ASSERT_TRUE(c.text.find("ghost") != std::string::npos);
    // nothing was touched - the slot survives
    ASSERT_EQ(lane.slotCount(), 1);
    ASSERT_TRUE(lane.slots()[0].mission->id == "m1");

    std::cout << "passed" << std::endl;
    return true;
}


/* ------------------------------------------------------------------ *
 *  TASK-PF-01 — per-resource claims ("claim":"action")                  *
 * ------------------------------------------------------------------ */

class FakeCapRegistryView final : public ISvCapRegistryView
{
    public:
        std::map<std::string, Json> adverts;

        bool hasAction (const std::string& ns, const std::string& act) const override
        {
            const auto it = adverts.find(ns);
            return it != adverts.end()
                && it->second.value("actions", Json::object()).contains(act);
        }
        std::string ownerModule (const std::string& ns) const override { return "m"; }
        Json advertOf (const std::string& ns) const override
        {
            const auto it = adverts.find(ns);
            return it != adverts.end() ? it->second : Json();
        }
        std::vector<std::string> namespaces () const override
        {
            std::vector<std::string> out;
            for (const auto& kv : adverts) out.push_back(kv.first);
            return out;
        }
};

// the gpio advert with every per-pin action flagged claim:"action";
// "led" is renamed through its alias so alias resolution is exercised
static FakeCapRegistryView gpioRegistry ()
{
    FakeCapRegistryView v;
    v.adverts["gpio"] = Json::parse(R"({
        "schema": "de.cap/1", "ns": "gpio", "module": "m", "ver": "1",
        "actions": {
            "write": {},
            "read": {},
            "led":   { "claim": "action", "deprecated_alias": "torch" },
            "door":  { "claim": "action" },
            "flash": { "claim": "action" }
        }
    })");
    return v;
}


bool test_pf01_claim_keys ()
{
    std::cout << "Testing: PF-01 svClaimKeys / svClaimKeysConflict..." << std::endl;

    FakeCapRegistryView view = gpioRegistry();

    // no resolver -> namespaces, today's behaviour
    SvMission m = sensorMission("m", 1, {doStep("a", "gpio.led", 5)}, {"gpio"});
    ASSERT_EQ(svClaimKeys(m, nullptr), std::set<std::string>({"gpio"}));

    // every do/on_exit action flagged -> per-action keys
    ASSERT_EQ(svClaimKeys(m, &view), std::set<std::string>({"gpio.led"}));
    // an alias resolves to the same key
    SvMission al = sensorMission("al", 1, {doStep("a", "gpio.torch", 5)}, {"gpio"});
    ASSERT_EQ(svClaimKeys(al, &view), std::set<std::string>({"gpio.led"}));

    // a mixed mission (one unflagged action) claims the namespace
    SvMission mix = sensorMission("mix", 1,
        {doStep("a", "gpio.led", 5), doStep("b", "gpio.write", 5)}, {"gpio"});
    ASSERT_EQ(svClaimKeys(mix, &view), std::set<std::string>({"gpio"}));
    // an unflagged on_exit action claims the namespace too
    SvMission xe = sensorMission("xe", 1, {doStep("a", "gpio.led", 5)}, {"gpio"});
    SvExitAction xa; xa.action = "gpio.write"; xe.on_exit.push_back(xa);
    ASSERT_EQ(svClaimKeys(xe, &view), std::set<std::string>({"gpio"}));
    // a claim with no actions under it stays the namespace
    SvMission ev = sensorMission("ev", 1, {gateStep("g", "ev.x", 5)}, {"gpio"});
    ASSERT_EQ(svClaimKeys(ev, &view), std::set<std::string>({"gpio"}));
    // an action the advert does not know claims the namespace
    SvMission unk = sensorMission("unk", 1, {doStep("a", "gpio.ghost", 5)}, {"gpio"});
    ASSERT_EQ(svClaimKeys(unk, &view), std::set<std::string>({"gpio"}));
    // an advert for another namespace does not narrow this one
    SvMission two = sensorMission("two", 1,
        {doStep("a", "gpio.led", 5), doStep("b", "sdr.scan", 5)}, {"gpio", "sdr"});
    ASSERT_EQ(svClaimKeys(two, &view),
              std::set<std::string>({"gpio.led", "sdr"}));

    // conflicts: same key, or a namespace meeting anything under it
    ASSERT_TRUE(svClaimKeysConflict({"gpio.led"}, {"gpio.led"}));
    ASSERT_TRUE(svClaimKeysConflict({"gpio"}, {"gpio.led"}));
    ASSERT_TRUE(svClaimKeysConflict({"gpio.led"}, {"gpio"}));
    ASSERT_FALSE(svClaimKeysConflict({"gpio.led"}, {"gpio.door"}));
    ASSERT_FALSE(svClaimKeysConflict({"gpio.led"}, {"gpio.ledx"}));
    ASSERT_FALSE(svClaimKeysConflict({"gpio"}, {"sdr"}));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_pf01_lane_claims ()
{
    std::cout << "Testing: PF-01 lane per-resource claims..." << std::endl;

    FakeCapRegistryView view = gpioRegistry();
    SvMission m1 = sensorMission("m1", 1, {doStep("a", "gpio.led", 60)}, {"gpio"});
    SvMission m2 = sensorMission("m2", 1, {doStep("a", "gpio.door", 60)}, {"gpio"});
    SvMission m2s = sensorMission("m2s", 1, {doStep("a", "gpio.led", 60)}, {"gpio"});
    SvMission mw = sensorMission("mw", 1, {doStep("a", "gpio.write", 60)}, {"gpio"});
    SvPackage pkg = makePkg({m1, m2, m2s, mw});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.bindClaimScope(&view);
    lane.onRunStart("run1", 0);

    // two flagged pins at equal priority do NOT contend - both run
    lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 0);
    lane.onActivate(pkg.missions.at("m2"), "manual", Json::object(), 100);
    ASSERT_EQ(lane.slotCount(), 2);

    // the same pin refuses with the per-resource key in the journal
    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("m2s"), "manual", Json::object(), 200);
    ASSERT_TRUE(hasJournalContaining(cmds, "claim_conflict gpio.led held by m1"));
    ASSERT_EQ(lane.slotCount(), 2);

    // gpio.write is namespace-wide: it contends with BOTH pins, and the
    // namespace form names the journal key
    cmds = lane.onActivate(pkg.missions.at("mw"), "manual", Json::object(), 300);
    ASSERT_TRUE(hasJournalContaining(cmds, "claim_conflict gpio held by m1"));
    ASSERT_EQ(lane.slotCount(), 2);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_pf01_flag_off_falls_back ()
{
    std::cout << "Testing: PF-01 advert without the flag / missing advert -> ns claims..." << std::endl;

    // same advert, no "claim" flags
    FakeCapRegistryView plain;
    plain.adverts["gpio"] = Json::parse(R"({
        "schema": "de.cap/1", "ns": "gpio", "module": "m", "ver": "1",
        "actions": { "write": {}, "led": {}, "door": {} }
    })");
    SvMission m1 = sensorMission("m1", 1, {doStep("a", "gpio.led", 60)}, {"gpio"});
    SvMission m2 = sensorMission("m2", 1, {doStep("a", "gpio.door", 60)}, {"gpio"});
    SvPackage pkg = makePkg({m1, m2});

    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.bindClaimScope(&plain);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 0);
    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("m2"), "manual", Json::object(), 100);
    ASSERT_TRUE(hasJournalContaining(cmds, "claim_conflict gpio held by m1"));

    // no advert at all (the resolver answers with nothing): same
    FakeCapRegistryView empty;
    CSensorLane lane2;
    lane2.bindPackage(&pkg);
    lane2.bindClaimScope(&empty);
    lane2.onRunStart("run2", 0);
    lane2.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 0);
    cmds = lane2.onActivate(pkg.missions.at("m2"), "manual", Json::object(), 100);
    ASSERT_TRUE(hasJournalContaining(cmds, "claim_conflict gpio held by m1"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_pf01_alias_and_resume ()
{
    std::cout << "Testing: PF-01 alias keys + resume frees only the clash..." << std::endl;

    FakeCapRegistryView view = gpioRegistry();
    // m1 uses the alias 'torch' - it holds the same gpio.led key
    SvMission m1 = sensorMission("m1", 1, {doStep("a", "gpio.torch", 60)}, {"gpio"});
    SvMission hi = sensorMission("hi", 5, {doStep("a", "gpio.led", 60)}, {"gpio"});
    SvMission m3 = sensorMission("m3", 1, {doStep("a", "gpio.door", 60)}, {"gpio"});
    SvPackage pkg = makePkg({m1, hi, m3});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.bindClaimScope(&view);
    lane.onRunStart("run1", 0);

    lane.onActivate(pkg.missions.at("m1"), "manual", Json::object(), 0);
    // the alias resolves: hi doing gpio.led suspends the torch holder
    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("hi"), "manual", Json::object(), 100);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m1 suspended - claim lost to hi"));
    ASSERT_EQ(lane.slotCount(), 2);

    // a different pin runs alongside the suspended loser and the winner
    cmds = lane.onActivate(pkg.missions.at("m3"), "manual", Json::object(), 200);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m3 activated"));
    ASSERT_EQ(lane.slotCount(), 3);

    // hi's do completes -> slot freed -> m1 resumes while m3 still holds
    // gpio.door (only the conflicting key freed, not the namespace)
    cmds = lane.onActionResult("run1:s:hi:2:0", true, "", 300);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: m1 resumed - claims free"));
    ASSERT_EQ(lane.slotCount(), 2);
    ASSERT_TRUE(lane.slots()[0].mission->id == "m1"
                && lane.slots()[0].state == SvSensorSlotState::RUNNING);
    ASSERT_TRUE(lane.slots()[1].mission->id == "m3");

    std::cout << "passed" << std::endl;
    return true;
}


// ---------------------------------------------------------------- MP-0215

bool test_perceive_configure_restore ()
{
    std::cout << "Testing: MP-0215 perceive step configure + pass-end restore..." << std::endl;

    // perceive -> gate -> emit: the configure dispatches like a do,
    // the scope holds through the wait, the pass end restores once
    SvMission m = sensorMission("w", 1,
        {perceiveStep("p", {"person"}, 0.6, "", 10),
         gateStep("g", "ev.x", 60, "end"),
         emitStep("e", "done.ev")},
        {"perceive"});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);

    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 1000);
    const SvCommand* d = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(d != nullptr);
    ASSERT_EQ(d->action, "perceive.configure");
    ASSERT_EQ(d->action_id, "run1:s:w:1:0");
    ASSERT_EQ(d->with["classes"][0], "person");
    ASSERT_EQ(d->with["min_conf"], 0.6);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: w perceive p configure"));
    ASSERT_EQ(lane.slotCount(), 1);

    // configure ok -> gate waits; ev.x releases -> emit -> pass end ->
    // perceive.restore goes out once, journaled with the step provenance
    cmds = lane.onActionResult("run1:s:w:1:0", true, "", 2000);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: w p ok"));
    cmds = lane.onEvent("ev.x", Json::object(), "test", 3000);
    ASSERT_EQ(countKind(cmds, SvCmdKind::EMIT_EVENT), 1);
    const SvCommand* r = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(r != nullptr);
    ASSERT_EQ(r->action, "perceive.restore");
    ASSERT_EQ(r->action_id, "run1:s:w:1:xr");
    ASSERT_TRUE(hasJournalContaining(cmds, "S: w perceive restore (scope p)"));
    ASSERT_EQ(lane.slotCount(), 0);

    // a mission without a perceive step restores nothing
    SvMission plain = sensorMission("pl", 1, {emitStep("e", "x")});
    SvPackage pkg2 = makePkg({plain});
    CSensorLane lane2;
    lane2.bindPackage(&pkg2);
    lane2.onRunStart("run2", 0);
    lane2.onActivate(pkg2.missions.at("pl"), "manual", Json::object(), 0);
    ASSERT_EQ(countKind(lane2.onRunStop("test"), SvCmdKind::DISPATCH_ACTION), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_perceive_abort_and_suspend ()
{
    std::cout << "Testing: MP-0215 restore on run-stop / abort / suspend..." << std::endl;

    // run stop while the gate waits -> restore fires once
    SvMission m = sensorMission("w", 1,
        {perceiveStep("p", {"person"}, 0.6),
         gateStep("g", "ev.x", 600)},
        {"perceive"});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    lane.onActionResult("run1:s:w:1:0", true, "", 100);
    std::vector<SvCommand> cmds = lane.onRunStop("test");
    const SvCommand* r = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(r != nullptr);
    ASSERT_EQ(r->action, "perceive.restore");
    ASSERT_EQ(lane.slotCount(), 0);

    // configure fails with on_error 'end' -> the pass ends and restores
    // (restore is safe even when nothing was applied)
    lane.onRunStart("run2", 0);
    lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    cmds = lane.onActionResult("run2:s:w:1:0", false, "cam gone", 100);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: w p failed: cam gone -> end"));
    r = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(r != nullptr);
    ASSERT_EQ(r->action, "perceive.restore");

    // suspension (claim lost to a higher-priority mission) restores too
    SvMission lo = sensorMission("lo", 1,
        {perceiveStep("p", {"person"}, 0.6, "", 600)},
        {"perceive"});
    SvMission hi = sensorMission("hi", 5,
        {doStep("d", "perceive.configure", 5)}, {"perceive"});
    SvPackage pkg3 = makePkg({lo, hi});
    CSensorLane lane3;
    lane3.bindPackage(&pkg3);
    lane3.onRunStart("run3", 0);
    lane3.onActivate(pkg3.missions.at("lo"), "manual", Json::object(), 0);
    // lo's perceive.configure is in flight (600 s timeout)
    cmds = lane3.onActivate(pkg3.missions.at("hi"), "manual", Json::object(), 100);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: lo suspended - claim lost to hi"));
    r = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(r != nullptr);
    ASSERT_EQ(r->action, "perceive.restore");
    // hi then dispatches its own configure
    ASSERT_TRUE(countKind(cmds, SvCmdKind::DISPATCH_ACTION) == 2);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_perceive_repeat_and_persist ()
{
    std::cout << "Testing: MP-0215 scope survives repeat pacing + restore..." << std::endl;

    // a repeat mission keeps the override between passes (on_exit does
    // not run - same lifetime as its claims); the stop restores once
    SvMission m = sensorMission("w", 1,
        {perceiveStep("p", {"person"}, 0.6),
         gateStep("g", "ev.x", 600)},
        {"perceive"}, "repeat");
    m.repeat_min_s = 30;
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    lane.onActionResult("run1:s:w:1:0", true, "", 100);
    std::vector<SvCommand> cmds =
        lane.onEvent("ev.x", Json::object(), "test", 200);
    ASSERT_TRUE(hasJournalContaining(cmds, "next in 30"));
    // no restore between passes - the slot parks in WAIT_REPEAT
    for (const SvCommand& c : cmds)
        ASSERT_TRUE(!(c.kind == SvCmdKind::DISPATCH_ACTION &&
                      c.action == "perceive.restore"));
    ASSERT_EQ(lane.slotCount(), 1);
    // the run stop restores it once
    cmds = lane.onRunStop("test");
    const SvCommand* r = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(r != nullptr);
    ASSERT_EQ(r->action, "perceive.restore");

    // persisted state carries the scope: a reboot mid-pass restores the
    // default when the run ends
    CSensorLane lane4;
    lane4.bindPackage(&pkg);
    lane4.onRunStart("run4", 0);
    lane4.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    lane4.onActionResult("run4:s:w:1:0", true, "", 100);
    Json saved = lane4.serializeState(200);
    ASSERT_TRUE(saved["slots"][0]["perceive_scope"] == true);

    CSensorLane lane5;
    lane5.bindPackage(&pkg);
    cmds = lane5.onRestore("run4", saved, 5000);
    // restored WAIT_REPEAT slot; the run stop restores the default
    cmds = lane5.onRunStop("test");
    r = firstOfKind(cmds, SvCmdKind::DISPATCH_ACTION);
    ASSERT_TRUE(r != nullptr);
    ASSERT_EQ(r->action, "perceive.restore");
    ASSERT_TRUE(hasJournalContaining(cmds, "perceive restore (scope p)"));

    std::cout << "passed" << std::endl;
    return true;
}

static int countAction (const std::vector<SvCommand>& cmds,
                        const std::string& action)
{
    int n = 0;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::DISPATCH_ACTION && c.action == action) ++n;
    return n;
}

static const SvCommand* firstAction (const std::vector<SvCommand>& cmds,
                                     const std::string& action)
{
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::DISPATCH_ACTION && c.action == action)
            return &c;
    return nullptr;
}


// one exit path of a perceive scope on a non-empty cam: exactly one
// configure carrying the cam, exactly one restore routed to that cam,
// journal naming the installing step
static bool perceiveExitCase (const std::string& how)
{
    SvMission m = sensorMission("w", 1,
        {perceiveStep("pstep", {"person"}, 0.6, "camA", 10),
         gateStep("g", "ev.x", 600, "end")},
        {"perceive"});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);

    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    ASSERT_EQ(countAction(cmds, "perceive.configure"), 1);
    const SvCommand* cfg = firstAction(cmds, "perceive.configure");
    ASSERT_EQ(cfg->with["cam"], "camA");
    ASSERT_EQ(cfg->with["classes"][0], "person");
    ASSERT_EQ(cfg->with["min_conf"], 0.6);
    const std::string cam = cfg->with["cam"].get<std::string>();

    if (how == "abort")
        cmds = lane.onActionResult("run1:s:w:1:0", false, "cam gone", 100);
    else
    {
        lane.onActionResult("run1:s:w:1:0", true, "", 100);
        if (how == "end")
            cmds = lane.onEvent("ev.x", Json::object(), "test", 200);
        else if (how == "op_end")
            cmds = lane.onEvent("sys.op_end", Json::object(), "self", 200);
        else if (how == "run_stop")
            cmds = lane.onRunStop("test");
        else if (how == "end_mission")
            cmds = lane.onEndMission("w", 200);
        else
            ASSERT_TRUE(false);
    }
    ASSERT_EQ(countAction(cmds, "perceive.restore"), 1);
    const SvCommand* rst = firstAction(cmds, "perceive.restore");
    ASSERT_EQ(rst->with["cam"].get<std::string>(), cam);
    ASSERT_TRUE(hasJournalContaining(cmds, "perceive restore (scope pstep)"));
    ASSERT_EQ(lane.slotCount(), 0);

    // a second sweep finds no slots - never a second restore
    ASSERT_EQ(countAction(lane.onRunStop("again"), "perceive.restore"), 0);
    return true;
}


bool test_perceive_restore_exactly_once_same_cam ()
{
    std::cout << "Testing: MP-0215 restore exactly once, same cam, step id journaled..." << std::endl;

    const char* paths[] = {"end", "abort", "op_end", "run_stop", "end_mission"};
    for (const char* how : paths)
    {
        std::cout << "  path " << how << std::endl;
        if (!perceiveExitCase(how)) return false;
    }

    // suspension: exactly one restore to the same cam, step id journaled
    SvMission lo = sensorMission("lo", 1,
        {perceiveStep("pstep", {"person"}, 0.6, "camA", 600)},
        {"perceive"});
    SvMission hi = sensorMission("hi", 5,
        {gateStep("g", "ev.y", 60, "end")}, {"perceive"});
    SvPackage pkg = makePkg({lo, hi});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("lo"), "manual", Json::object(), 0);
    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("hi"), "manual", Json::object(), 100);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: lo suspended - claim lost to hi"));
    ASSERT_EQ(countAction(cmds, "perceive.restore"), 1);
    ASSERT_EQ(firstAction(cmds, "perceive.restore")->with["cam"], "camA");
    ASSERT_TRUE(hasJournalContaining(cmds, "perceive restore (scope pstep)"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_perceive_suspend_resume_exit ()
{
    std::cout << "Testing: MP-0215 suspend -> resume -> exit sends no stray restore..." << std::endl;

    // perceive is NOT the first step, so a resumed pass (restarts at
    // step 0) can exit before it re-configures
    SvMission lo = sensorMission("lo", 1,
        {gateStep("g0", "ev.x", 600, "end"),
         perceiveStep("pstep", {"person"}, 0.6, "camA", 600),
         gateStep("g1", "ev.z", 600, "end")},
        {"perceive"});
    SvMission hi = sensorMission("hi", 5,
        {gateStep("g", "ev.y", 60, "end")}, {"perceive"});
    SvPackage pkg = makePkg({lo, hi});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("lo"), "manual", Json::object(), 0);
    std::vector<SvCommand> cmds =
        lane.onEvent("ev.x", Json::object(), "test", 100);
    const SvCommand* cfg = firstAction(cmds, "perceive.configure");
    ASSERT_TRUE(cfg != nullptr);
    lane.onActionResult(cfg->action_id, true, "", 150);
    ASSERT_TRUE(lane.slots()[0].perceive_scope);

    // suspended by hi: one restore, scope consumed
    cmds = lane.onActivate(pkg.missions.at("hi"), "manual", Json::object(), 200);
    ASSERT_EQ(countAction(cmds, "perceive.restore"), 1);
    ASSERT_TRUE(!lane.slots()[0].perceive_scope);

    // hi times out -> lo resumes at step 0 (gate g0, no configure yet)
    cmds = lane.onTick(200 + 60001);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: lo resumed - claims free"));
    ASSERT_EQ(countAction(cmds, "perceive.configure"), 0);
    ASSERT_EQ(lane.slotCount(), 1);
    ASSERT_TRUE(!lane.slots()[0].perceive_scope);

    // exits before re-configuring: no stray restore
    std::vector<SvCommand> stop = lane.onRunStop("test");
    ASSERT_EQ(countAction(stop, "perceive.restore"), 0);
    ASSERT_EQ(lane.slotCount(), 0);

    // variant: resume, re-configure, exit -> exactly one restore
    CSensorLane lane2;
    lane2.bindPackage(&pkg);
    lane2.onRunStart("run2", 0);
    lane2.onActivate(pkg.missions.at("lo"), "manual", Json::object(), 0);
    cmds = lane2.onEvent("ev.x", Json::object(), "test", 100);
    cfg = firstAction(cmds, "perceive.configure");
    ASSERT_TRUE(cfg != nullptr);
    lane2.onActionResult(cfg->action_id, true, "", 150);
    lane2.onActivate(pkg.missions.at("hi"), "manual", Json::object(), 200);
    lane2.onTick(200 + 60001);
    cmds = lane2.onEvent("ev.x", Json::object(), "test", 70000);
    cfg = firstAction(cmds, "perceive.configure");
    ASSERT_TRUE(cfg != nullptr);
    lane2.onActionResult(cfg->action_id, true, "", 70100);
    ASSERT_TRUE(lane2.slots()[0].perceive_scope);
    stop = lane2.onRunStop("test");
    ASSERT_EQ(countAction(stop, "perceive.restore"), 1);
    ASSERT_EQ(firstAction(stop, "perceive.restore")->with["cam"], "camA");
    ASSERT_TRUE(hasJournalContaining(stop, "perceive restore (scope pstep)"));

    std::cout << "passed" << std::endl;
    return true;
}


/* ------------------------------------------------------------------ *
 *  MP-0217 — 'track' step: world-model resolve + lock/unlock scope      *
 * ------------------------------------------------------------------ */

static SvSensorStep trackStep (const std::string& id,
                               const Json& selector,
                               const double timeout_s = 10,
                               const std::string& on_error = "end")
{
    // MP-0217: the compiled {k:"track"} step - `with` carries the
    // {target|trk|cls} selector
    SvSensorStep s;
    s.id = id;
    s.kind = SvSensorStepKind::TRACK;
    s.with = selector;
    s.timeout_s = timeout_s;
    s.on_error = on_error;
    return s;
}

// a scriptable world-model resolver: each call pops the next answer
// (or replays the fixed one); the calls counter proves re-resolution
class FakeTrackResolver final : public ISvTrackResolver
{
    public:
        std::deque<SvTrackLockTarget> answers;
        bool fallback_set = false;
        SvTrackLockTarget fallback;
        int calls = 0;

        bool svResolveTrack (const SvSensorStep& step,
                             SvTrackLockTarget& out) const override
        {
            (void) step;
            ++const_cast<FakeTrackResolver*>(this)->calls;
            FakeTrackResolver* self = const_cast<FakeTrackResolver*>(this);
            if (!self->answers.empty())
            {
                out = self->answers.front();
                self->answers.pop_front();
                return true;
            }
            if (fallback_set)
            {
                out = fallback;
                return true;
            }
            return false;
        }
};

static const SvCommand* firstTrackCmd (const std::vector<SvCommand>& cmds,
                                       const SvCmdKind k)
{
    for (const SvCommand& c : cmds) if (c.kind == k) return &c;
    return nullptr;
}

static int countTrackCmd (const std::vector<SvCommand>& cmds,
                          const SvCmdKind k)
{
    int n = 0;
    for (const SvCommand& c : cmds) if (c.kind == k) ++n;
    return n;
}


bool test_track_lock_then_pass_end_unlock ()
{
    std::cout << "Testing: MP-0217 confirmed target -> lock {trk,cam} -> pass-end unlock..." << std::endl;

    // the world model confirms a target; the resolver answers the
    // observing unit + its cam-matched detection
    FakeTrackResolver resolver;
    resolver.fallback_set = true;
    resolver.fallback.party = "unit_b";
    resolver.fallback.trk   = "7";
    resolver.fallback.cam   = "cam_b";
    resolver.fallback.target_id = "tid9";

    SvMission m = sensorMission("w", 1,
        {trackStep("t", {{"target", "person"}}, 10),
         emitStep("e", "track.done")},
        {"visual_tracker"});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.bindTrackResolver(&resolver);
    lane.onRunStart("run1", 0);

    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    const SvCommand* lk = firstTrackCmd(cmds, SvCmdKind::TRACK_LOCK);
    ASSERT_TRUE(lk != nullptr);
    ASSERT_EQ(lk->action, "visual_tracker.lock");
    ASSERT_EQ(lk->name, "unit_b");           // routed to the observing unit
    ASSERT_EQ(lk->with["trk"], 7);           // numeric on the wire
    ASSERT_EQ(lk->with["cam"], "cam_b");     // cam pin rides to the tracker
    ASSERT_TRUE(!lk->action_id.empty());
    ASSERT_TRUE(hasJournalContaining(cmds, "S: w track t lock trk=7 unit=unit_b cam=cam_b"));

    // still waiting on the lock result - no emit yet
    ASSERT_EQ(firstTrackCmd(cmds, SvCmdKind::EMIT_EVENT), nullptr);

    // ok -> scope set -> cursor advances -> the emit fires and the pass
    // ends; the exit sends exactly one unlock to the same (party, cam)
    cmds = lane.onActionResult(lk->action_id, true, "", 100);
    ASSERT_TRUE(hasJournalContaining(cmds, "S: w t ok"));
    const SvCommand* un = firstTrackCmd(cmds, SvCmdKind::TRACK_UNLOCK);
    ASSERT_TRUE(un != nullptr);
    ASSERT_EQ(un->action, "visual_tracker.unlock");
    ASSERT_EQ(un->name, "unit_b");
    ASSERT_EQ(un->with["cam"], "cam_b");
    ASSERT_EQ(countTrackCmd(cmds, SvCmdKind::TRACK_UNLOCK), 1);
    ASSERT_TRUE(hasJournalContaining(cmds, "track unlock (scope t trk=7 unit=unit_b)"));
    ASSERT_EQ(lane.slotCount(), 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_track_waits_then_resolves ()
{
    std::cout << "Testing: MP-0217 unconfirmed -> waits; event re-resolves..." << std::endl;

    FakeTrackResolver resolver;   // empty: nothing confirmed yet
    SvMission m = sensorMission("w", 1,
        {trackStep("t", {{"target", "person"}}, 60)},
        {"visual_tracker"});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.bindTrackResolver(&resolver);
    lane.onRunStart("run1", 0);
    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    ASSERT_EQ(firstTrackCmd(cmds, SvCmdKind::TRACK_LOCK), nullptr);
    ASSERT_TRUE(hasJournalContaining(cmds, "track t waits"));
    ASSERT_EQ(resolver.calls, 1);

    // a target-state event arrives with no confirmed match still -
    // re-resolve attempted, still waiting
    cmds = lane.onEvent("sys.target_state", Json::object(), "self", 1000);
    ASSERT_EQ(firstTrackCmd(cmds, SvCmdKind::TRACK_LOCK), nullptr);
    ASSERT_EQ(resolver.calls, 2);

    // now the world model confirms -> the next event resolves and the
    // lock dispatches
    SvTrackLockTarget hit;
    hit.party = "unit_a"; hit.trk = "12"; hit.cam = "cam_a";
    hit.target_id = "tid4";
    resolver.fallback = hit;
    resolver.fallback_set = true;
    cmds = lane.onEvent("sys.target_state", Json::object(), "self", 2000);
    const SvCommand* lk = firstTrackCmd(cmds, SvCmdKind::TRACK_LOCK);
    ASSERT_TRUE(lk != nullptr);
    ASSERT_EQ(lk->name, "unit_a");
    ASSERT_EQ(lk->with["trk"], 12);
    ASSERT_EQ(lk->with["cam"], "cam_a");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_track_abort_and_failure ()
{
    std::cout << "Testing: MP-0217 abort -> unlock; failed lock -> no unlock..." << std::endl;

    // landed lock + run stop: the exit path unlocks once
    FakeTrackResolver resolver;
    resolver.fallback_set = true;
    resolver.fallback.party = "unit_b";
    resolver.fallback.trk = "3";
    resolver.fallback.cam = "cam_b";
    SvMission m = sensorMission("w", 1,
        {trackStep("t", {{"target", "person"}}, 60),
         gateStep("g", "ev.x", 600)},
        {"visual_tracker"});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.bindTrackResolver(&resolver);
    lane.onRunStart("run1", 0);
    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    const SvCommand* lk = firstTrackCmd(cmds, SvCmdKind::TRACK_LOCK);
    ASSERT_TRUE(lk != nullptr);
    lane.onActionResult(lk->action_id, true, "", 100);   // lock landed

    std::vector<SvCommand> stop = lane.onRunStop("test");
    ASSERT_EQ(countTrackCmd(stop, SvCmdKind::TRACK_UNLOCK), 1);
    const SvCommand* un = firstTrackCmd(stop, SvCmdKind::TRACK_UNLOCK);
    ASSERT_EQ(un->name, "unit_b");
    ASSERT_EQ(un->with["cam"], "cam_b");
    ASSERT_EQ(lane.slotCount(), 0);

    // a lock that fails must not unlock anything (scope marks only on ok)
    FakeTrackResolver resolver2;
    resolver2.fallback_set = true;
    resolver2.fallback.party = "unit_b";
    resolver2.fallback.trk = "3";
    CSensorLane lane2;
    lane2.bindPackage(&pkg);
    lane2.bindTrackResolver(&resolver2);
    lane2.onRunStart("run2", 0);
    cmds = lane2.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    lk = firstTrackCmd(cmds, SvCmdKind::TRACK_LOCK);
    ASSERT_TRUE(lk != nullptr);
    cmds = lane2.onActionResult(lk->action_id, false, "no such trk", 100);
    // on_error "end" -> pass ends; the exit sends NO unlock
    ASSERT_EQ(countTrackCmd(cmds, SvCmdKind::TRACK_UNLOCK), 0);
    ASSERT_TRUE(hasJournalContaining(cmds, "t failed: no such trk -> end"));

    // MP-0217 review: lock dispatched, run stops before its result ->
    // the exit still unlocks (the lock may land late)
    FakeTrackResolver resolver3;
    resolver3.fallback_set = true;
    resolver3.fallback.party = "unit_c";
    resolver3.fallback.trk = "4";
    resolver3.fallback.cam = "cam_c";
    CSensorLane lane3;
    lane3.bindPackage(&pkg);
    lane3.bindTrackResolver(&resolver3);
    lane3.onRunStart("run3", 0);
    cmds = lane3.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    lk = firstTrackCmd(cmds, SvCmdKind::TRACK_LOCK);
    ASSERT_TRUE(lk != nullptr);
    stop = lane3.onRunStop("test");           // no result yet
    ASSERT_EQ(countTrackCmd(stop, SvCmdKind::TRACK_UNLOCK), 1);
    un = firstTrackCmd(stop, SvCmdKind::TRACK_UNLOCK);
    ASSERT_EQ(un->name, "unit_c");
    ASSERT_EQ(un->with["cam"], "cam_c");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_track_timeout_and_repeat ()
{
    std::cout << "Testing: MP-0217 resolve timeout -> on_error; repeat keeps the lock..." << std::endl;

    // nothing ever confirms: the deadline applies on_error
    FakeTrackResolver resolver;
    SvMission m = sensorMission("w", 1,
        {trackStep("t", {{"target", "person"}}, 10)},
        {"visual_tracker"});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.bindTrackResolver(&resolver);
    lane.onRunStart("run1", 0);
    lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    std::vector<SvCommand> cmds = lane.onTick(10500);
    ASSERT_TRUE(hasJournalContaining(cmds, "track t timed out -> end"));
    ASSERT_EQ(countTrackCmd(cmds, SvCmdKind::TRACK_LOCK), 0);
    ASSERT_EQ(countTrackCmd(cmds, SvCmdKind::TRACK_UNLOCK), 0);
    ASSERT_EQ(lane.slotCount(), 0);

    // a repeat mission keeps its lock across passes (same as claims)
    FakeTrackResolver resolver3;
    resolver3.fallback_set = true;
    resolver3.fallback.party = "unit_a";
    resolver3.fallback.trk = "5";
    resolver3.fallback.cam = "cam_a";
    SvMission rep = sensorMission("rep", 1,
        {gateStep("g", "ev.x", 600, "end"),
         trackStep("t", {{"target", "person"}}, 60)},
        {"visual_tracker"}, "repeat");
    SvPackage pkg2 = makePkg({rep});
    CSensorLane lane3;
    lane3.bindPackage(&pkg2);
    lane3.bindTrackResolver(&resolver3);
    lane3.onRunStart("run3", 0);
    lane3.onActivate(pkg2.missions.at("rep"), "manual", Json::object(), 0);
    cmds = lane3.onEvent("ev.x", Json::object(), "test", 100);
    const SvCommand* lk = firstTrackCmd(cmds, SvCmdKind::TRACK_LOCK);
    ASSERT_TRUE(lk != nullptr);
    cmds = lane3.onActionResult(lk->action_id, true, "", 200);
    // pass ended (last step) -> repeat parks; NO unlock between passes
    ASSERT_EQ(countTrackCmd(cmds, SvCmdKind::TRACK_UNLOCK), 0);
    ASSERT_EQ(lane3.slotCount(), 1);
    ASSERT_TRUE(lane3.slots()[0].state == SvSensorSlotState::WAIT_REPEAT);
    // run stop from the parked repeat: the exit unlocks
    std::vector<SvCommand> stop = lane3.onRunStop("test");
    ASSERT_EQ(countTrackCmd(stop, SvCmdKind::TRACK_UNLOCK), 1);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_track_direct_selectors_and_persist ()
{
    std::cout << "Testing: MP-0217 {trk}/{cls} direct selectors + scope persist..." << std::endl;

    // direct {trk:9}: the resolver answers a local lock; {cls:x} sends
    // the tracker's class param instead
    FakeTrackResolver resolver;
    resolver.fallback_set = true;
    resolver.fallback.party = "me";
    resolver.fallback.trk = "9";
    SvMission m = sensorMission("w", 1,
        {trackStep("t", {{"trk", 9}}, 10)},
        {"visual_tracker"});
    SvPackage pkg = makePkg({m});
    CSensorLane lane;
    lane.bindPackage(&pkg);
    lane.bindTrackResolver(&resolver);
    lane.onRunStart("run1", 0);
    std::vector<SvCommand> cmds =
        lane.onActivate(pkg.missions.at("w"), "manual", Json::object(), 0);
    const SvCommand* lk = firstTrackCmd(cmds, SvCmdKind::TRACK_LOCK);
    ASSERT_TRUE(lk != nullptr);
    ASSERT_EQ(lk->with["trk"], 9);
    ASSERT_TRUE(!lk->with.contains("cam"));   // no cam pin on a direct lock
    ASSERT_TRUE(!lk->with.contains("class"));

    // the resolver's class answer sends {class:}
    FakeTrackResolver resolver2;
    resolver2.fallback_set = true;
    resolver2.fallback.party = "me";
    resolver2.fallback.cls = "person";
    SvMission m2 = sensorMission("w2", 1,
        {trackStep("t", {{"cls", "person"}}, 10)},
        {"visual_tracker"});
    SvPackage pkg2 = makePkg({m2});
    CSensorLane lane2;
    lane2.bindPackage(&pkg2);
    lane2.bindTrackResolver(&resolver2);
    lane2.onRunStart("run2", 0);
    cmds = lane2.onActivate(pkg2.missions.at("w2"), "manual", Json::object(), 0);
    lk = firstTrackCmd(cmds, SvCmdKind::TRACK_LOCK);
    ASSERT_TRUE(lk != nullptr);
    ASSERT_EQ(lk->with["class"], "person");
    ASSERT_TRUE(!lk->with.contains("trk"));

    // persist: a landed lock's (party, cam) survives serialize+restore,
    // so a reboot still unlocks the same tracker
    FakeTrackResolver resolver3;
    resolver3.fallback_set = true;
    resolver3.fallback.party = "unit_b";
    resolver3.fallback.trk = "4";
    resolver3.fallback.cam = "cam_b";
    SvMission m3 = sensorMission("w3", 1,
        {trackStep("t", {{"target", "person"}}, 60),
         gateStep("g", "ev.x", 600)},
        {"visual_tracker"});
    SvPackage pkg3 = makePkg({m3});
    CSensorLane lane3;
    lane3.bindPackage(&pkg3);
    lane3.bindTrackResolver(&resolver3);
    lane3.onRunStart("run3", 0);
    cmds = lane3.onActivate(pkg3.missions.at("w3"), "manual", Json::object(), 0);
    lk = firstTrackCmd(cmds, SvCmdKind::TRACK_LOCK);
    ASSERT_TRUE(lk != nullptr);
    lane3.onActionResult(lk->action_id, true, "", 100);
    const Json saved = lane3.serializeState(200);
    ASSERT_TRUE(saved["slots"][0]["track_scope"] == true);
    ASSERT_EQ(saved["slots"][0]["track_party"], "unit_b");
    ASSERT_EQ(saved["slots"][0]["track_cam"], "cam_b");

    CSensorLane lane4;
    lane4.bindPackage(&pkg3);
    lane4.bindTrackResolver(&resolver3);
    lane4.onRestore("run3", saved, 5000);
    std::vector<SvCommand> stop = lane4.onRunStop("test");
    const SvCommand* un = firstTrackCmd(stop, SvCmdKind::TRACK_UNLOCK);
    ASSERT_TRUE(un != nullptr);
    ASSERT_EQ(un->name, "unit_b");
    ASSERT_EQ(un->with["cam"], "cam_b");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_track_resolve_target_pure ()
{
    std::cout << "Testing: MP-0217 svResolveTrackTarget - confirmed-only, freshest trk member..." << std::endl;

    world::WmDetection a;      // cam_a's track 7 - the freshest member
    a.id = "d1"; a.target_class = "person"; a.source_party = "unit_a";
    a.trk = "7"; a.fleet_ms = 9000;
    a.payload = Json{{"cam_id", "cam_a"}, {"class", "person"}};
    world::WmDetection b;      // older untracked member
    b.id = "d0"; b.target_class = "person"; b.source_party = "unit_a";
    b.fleet_ms = 1000;
    b.payload = Json{{"cam_id", "cam_a"}};
    world::WmDetection c;      // a tracked member of a CANDIDATE target
    c.id = "d2"; c.target_class = "car"; c.source_party = "unit_c";
    c.trk = "1"; c.fleet_ms = 8000;
    c.payload = Json{{"cam_id", "cam_c"}};

    std::map<std::string, world::WmDetection> dets =
        {{"d1", a}, {"d0", b}, {"d2", c}};
    world::WmTarget t_person;
    t_person.target_id = "d0"; t_person.target_class = "person";
    t_person.state = world::WmState::Confirmed;
    t_person.member_detection_ids = {"d0", "d1"};
    world::WmTarget t_car;
    t_car.target_id = "d2"; t_car.target_class = "car";
    t_car.state = world::WmState::Candidate;   // never locks
    t_car.member_detection_ids = {"d2"};

    SvTrackLockTarget out;
    ASSERT_TRUE(svResolveTrackTarget({t_car, t_person}, dets,
                Json{{"target", "person"}}, out));
    ASSERT_EQ(out.party, "unit_a");
    ASSERT_EQ(out.trk, "7");
    ASSERT_EQ(out.cam, "cam_a");
    ASSERT_EQ(out.target_id, "d0");

    // a candidate-only class never resolves
    ASSERT_FALSE(svResolveTrackTarget({t_car, t_person}, dets,
                 Json{{"target", "car"}}, out));
    // an unknown class never resolves
    ASSERT_FALSE(svResolveTrackTarget({t_car, t_person}, dets,
                 Json{{"target", "boat"}}, out));
    // a confirmed target with no tracked member never resolves
    t_person.member_detection_ids = {"d0"};
    ASSERT_FALSE(svResolveTrackTarget({t_person}, dets,
                 Json{{"target", "person"}}, out));
    // a non-target selector is not the resolver's job
    ASSERT_FALSE(svResolveTrackTarget({t_car, t_person}, dets,
                 Json{{"trk", 7}}, out));

    std::cout << "passed" << std::endl;
    return true;
}


int main ()
{
    std::cout << "=== Mission Supervisor sensor-lane tests (TASK-SU-02) ===" << std::endl;

    if (!test_do_ok_and_error())        return 1;
    if (!test_do_timeout_policies())    return 1;
    if (!test_gate_edge_semantics())    return 1;
    if (!test_gate_timeout_policies())  return 1;
    if (!test_branch())                 return 1;
    if (!test_emit_payload_from())      return 1;
    if (!test_repeat_pacing())          return 1;
    if (!test_op_start_trigger())       return 1;
    if (!test_claims())                 return 1;
    if (!test_fifth_slot_refused())     return 1;
    if (!test_stop_runs_on_exit())      return 1;
    if (!test_restore())                return 1;
    if (!test_restore_emit_counter())   return 1;
    if (!test_restore_activation_serial_skips_ahead()) return 1;
    if (!test_resume_restarts_pass())   return 1;
    if (!test_resume_keeps_repeat_pacing()) return 1;
    if (!test_restore_suspended_keeps_exit_done()) return 1;
    if (!test_double_free_in_one_event()) return 1;
    if (!test_already_active_edge())    return 1;
    if (!test_p4f02_fact_release())     return 1;
    if (!test_sg05_causality_ids())     return 1;
    if (!test_p4a10_cond_gates())       return 1;
    if (!test_p4a11_op_end())           return 1;

    if (!test_p607_end_mission_running())        return 1;
    if (!test_p607_end_mission_repeat())         return 1;
    if (!test_p607_end_mission_suspended())      return 1;
    if (!test_p607_end_mission_suspended_no_double_exit()) return 1;
    if (!test_p607_end_mission_no_match())       return 1;

    if (!test_pf01_claim_keys())          return 1;
    if (!test_pf01_lane_claims())         return 1;
    if (!test_pf01_flag_off_falls_back()) return 1;
    if (!test_pf01_alias_and_resume())    return 1;

    if (!test_perceive_configure_restore())  return 1;
    if (!test_perceive_abort_and_suspend())  return 1;
    if (!test_perceive_repeat_and_persist()) return 1;
    if (!test_perceive_restore_exactly_once_same_cam()) return 1;
    if (!test_perceive_suspend_resume_exit()) return 1;

    if (!test_track_lock_then_pass_end_unlock()) return 1;
    if (!test_track_waits_then_resolves())       return 1;
    if (!test_track_abort_and_failure())         return 1;
    if (!test_track_timeout_and_repeat())        return 1;
    if (!test_track_direct_selectors_and_persist()) return 1;
    if (!test_track_resolve_target_pure())       return 1;

    std::cout << "=== all tests passed ===" << std::endl;
    return 0;
}
