/**
 * @file test_sv_package.cpp
 * @brief standalone tests for the supervisor package IO helpers (P2-03)
 *        and the legacy action bridge (P2-05).
 *
 * Build & run:  make -C src/test sv-package   &&   ./src/test/test_sv_package
 */
#include <algorithm>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../de_mission_supervisor/sv_types.hpp"
#include "../de_mission_supervisor/sv_package_io.hpp"
#include "../de_mission_supervisor/sv_package_model.hpp"
#include "../de_mission_supervisor/sv_action_bridge.hpp"
#include "../de_mission_supervisor/launch/sv_launch_decide.hpp"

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


// Phase-1 golden-package shape, shrunk
static const char* TEST_PKG = R"json(
{
  "schema": "de.package/2", "op": "op1", "role": "solo",
  "vehicle": {"type": "copter"}, "requires": [],
  "fc_items": [{"c": 22, "ft": 3, "mv": [0,0,0,0,0,0,30]}],
  "missions": {"m": {"trigger": {"type": "op.start"}, "segment": {"start": 1, "end": 1}, "end_state": "hold"}},
  "manifest": [{"seq": 1, "mission": "m", "step": "t", "kind": "nav.takeoff"}],
  "events": {}, "handlers": {}
})json";


bool test_sha256 ()
{
    std::cout << "Testing: svSha256Hex format + sensitivity..." << std::endl;

    const std::string h1 = svSha256Hex(TEST_PKG);
    ASSERT_TRUE(h1.rfind("sha256:", 0) == 0);
    ASSERT_EQ(h1.size(), (size_t)(7 + 64));

    // same bytes -> same hash
    ASSERT_EQ(h1, svSha256Hex(std::string(TEST_PKG)));

    // one byte changed -> mismatch
    std::string tampered = TEST_PKG;
    tampered[40] = 'X';
    ASSERT_TRUE(svSha256Hex(tampered) != h1);

    // known vector: sha256("") = e3b0c4...
    ASSERT_EQ(svSha256Hex(""),
              std::string("sha256:e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_vehicle_class_map ()
{
    std::cout << "Testing: ANDRUAV vehicle type -> package class..." << std::endl;

    ASSERT_EQ(svVehicleClassName(1), "copter");   // TRI
    ASSERT_EQ(svVehicleClassName(2), "copter");   // QUAD
    ASSERT_EQ(svVehicleClassName(5), "copter");   // HELI
    ASSERT_EQ(svVehicleClassName(3), "plane");    // PLANE
    ASSERT_EQ(svVehicleClassName(4), "rover");    // ROVER
    ASSERT_EQ(svVehicleClassName(6), "rover");    // BOAT
    ASSERT_EQ(svVehicleClassName(0), "");         // UNKNOWN
    ASSERT_EQ(svVehicleClassName(999), "");       // GCS

    std::cout << "passed" << std::endl;
    return true;
}


bool test_capability_map ()
{
    std::cout << "Testing: requires -> module-class map..." << std::endl;

    ASSERT_EQ(svModuleClassesForCapability("camera"),  (std::vector<std::string>{"camera"}));
    ASSERT_EQ(svModuleClassesForCapability("gpio"),    (std::vector<std::string>{"gpio"}));
    ASSERT_EQ(svModuleClassesForCapability("payload"), (std::vector<std::string>{"gpio", "fcb"}));
    ASSERT_EQ(svModuleClassesForCapability("telemetry"), (std::vector<std::string>{"fcb"}));
    ASSERT_EQ(svModuleClassesForCapability("comm"),    (std::vector<std::string>{"comm"}));
    ASSERT_EQ(svModuleClassesForCapability("swarm"),   (std::vector<std::string>{"fcb"}));
    ASSERT_EQ(svModuleClassesForCapability("p2p"),     (std::vector<std::string>{"p2p", "fcb"}));
    ASSERT_EQ(svModuleClassesForCapability("sdr"),     (std::vector<std::string>{"sdr"}));
    ASSERT_EQ(svModuleClassesForCapability("sound"),   (std::vector<std::string>{"snd"}));
    ASSERT_EQ(svModuleClassesForCapability("visual_tracker"), (std::vector<std::string>{"trk"}));
    // MP-0215: de_perceive (ai_rec) or an IR perceiver (ir) owns 'perceive'
    ASSERT_EQ(svModuleClassesForCapability("perceive"), (std::vector<std::string>{"ai_rec", "ir"}));
    ASSERT_TRUE(svModuleClassesForCapability("unknown_ns").empty());

    std::cout << "passed" << std::endl;
    return true;
}


bool test_event_name_mapping ()
{
    std::cout << "Testing: v1.<int> wire mapping both ways..." << std::endl;

    ASSERT_EQ(svEventWireName("v1.7"), "7");
    ASSERT_EQ(svEventWireName("go.mark"), "go.mark");
    ASSERT_EQ(svEventWireName("v1.abc"), "v1.abc");   // not a number: unchanged
    ASSERT_EQ(svEventWireName("v1."), "v1.");

    ASSERT_EQ(svEventLatchName("7"), "v1.7");
    ASSERT_EQ(svEventLatchName("go.mark"), "go.mark");
    ASSERT_EQ(svEventLatchName("v1.7"), "v1.7");      // already latched form

    std::cout << "passed" << std::endl;
    return true;
}


bool test_bridge_actions ()
{
    std::cout << "Testing: legacy action bridge builders..." << std::endl;

    SvRow row;
    row.seq = -1; row.at_seq = 2; row.anchor_on = "start"; row.mission = "m"; row.step = "w";

    // camera.capture
    row.extra = {{"do", "camera.capture"}};
    SvActionDispatch d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::OK);
    ASSERT_EQ(d.msg_type, TYPE_AndruavMessage_Ctrl_Cameras);
    ASSERT_EQ(d.cmd["a"], "");
    ASSERT_EQ(d.cmd["b"], 1);
    ASSERT_EQ(d.cmd["c"], 0);

    // camera.record on:true -> RemoteExecute RECORDVIDEO
    row.extra = {{"do", "camera.record"}, {"with", {{"on", true}}}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::OK);
    ASSERT_EQ(d.msg_type, TYPE_AndruavMessage_RemoteExecute);
    ASSERT_EQ(d.cmd["C"], 111);
    ASSERT_EQ(d.cmd["Act"], true);

    // camera.record missing 'on' -> BAD_ARGS
    row.extra = {{"do", "camera.record"}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::BAD_ARGS);

    // gpio.write pin number
    row.extra = {{"do", "gpio.write"}, {"with", {{"pin", 7}, {"value", 1}, {"pwm", 512}}}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::OK);
    ASSERT_EQ(d.msg_type, TYPE_AndruavMessage_GPIO_ACTION);
    ASSERT_EQ(d.cmd["a"], 2);
    ASSERT_EQ(d.cmd["p"], 7);
    ASSERT_EQ(d.cmd["v"], 1);
    ASSERT_EQ(d.cmd["d"], 512);

    // gpio.write pin name + no pwm
    row.extra = {{"do", "gpio.write"}, {"with", {{"pin", "buzzer"}, {"value", 0}}}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::OK);
    ASSERT_EQ(d.cmd["n"], "buzzer");
    ASSERT_FALSE(d.cmd.contains("p"));
    ASSERT_FALSE(d.cmd.contains("d"));

    // sound.say
    row.extra = {{"do", "sound.say"}, {"with", {{"text", "one"}}}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::OK);
    ASSERT_EQ(d.msg_type, TYPE_AndruavMessage_SOUND_TEXT_TO_SPEECH);
    ASSERT_EQ(d.cmd["t"], "one");

    // telemetry.pause / telemetry.resume -> RemoteExecute TELEMETRYCTRL
    row.extra = {{"do", "telemetry.pause"}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::OK);
    ASSERT_EQ(d.msg_type, TYPE_AndruavMessage_RemoteExecute);
    ASSERT_EQ(d.cmd["C"], (unsigned int) RemoteCommand_TELEMETRYCTRL);
    ASSERT_EQ(d.cmd["Act"], (unsigned int) CONST_TELEMETRY_REQUEST_PAUSE);

    row.extra = {{"do", "telemetry.resume"}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::OK);
    ASSERT_EQ(d.cmd["Act"], (unsigned int) CONST_TELEMETRY_REQUEST_RESUME);

    // legacy p2p.* aliases resolve to the same wire command; the first
    // alias use logs one deprecation line and later alias uses stay quiet
    std::ostringstream first_alias_log;
    std::streambuf* previous_cout = std::cout.rdbuf(first_alias_log.rdbuf());
    row.extra = {{"do", "p2p.pause_telemetry"}};
    d = svBuildActionCommand(row);
    std::cout.rdbuf(previous_cout);
    ASSERT_TRUE(d.result == SvBridgeResult::OK);
    ASSERT_EQ(d.msg_type, TYPE_AndruavMessage_RemoteExecute);
    ASSERT_EQ(d.cmd["Act"], (unsigned int) CONST_TELEMETRY_REQUEST_PAUSE);
    const std::string first_alias_text = first_alias_log.str();
    ASSERT_TRUE(first_alias_text.find("Deprecated mission actions p2p.pause_telemetry") != std::string::npos);
    ASSERT_EQ(std::count(first_alias_text.begin(), first_alias_text.end(), '\n'), 1);

    std::ostringstream second_alias_log;
    previous_cout = std::cout.rdbuf(second_alias_log.rdbuf());
    row.extra = {{"do", "p2p.resume_telemetry"}};
    d = svBuildActionCommand(row);
    std::cout.rdbuf(previous_cout);
    ASSERT_TRUE(d.result == SvBridgeResult::OK);
    ASSERT_EQ(d.msg_type, TYPE_AndruavMessage_RemoteExecute);
    ASSERT_EQ(d.cmd["Act"], (unsigned int) CONST_TELEMETRY_REQUEST_RESUME);
    ASSERT_TRUE(second_alias_log.str().empty());

    // comm.set -> Communication_Line_Set (de_comm's own parser)
    row.extra = {{"do", "comm.set"}, {"with", {{"ws", false}, {"wsd", 60}}}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::OK);
    ASSERT_EQ(d.msg_type, TYPE_AndruavMessage_Communication_Line_Set);
    ASSERT_EQ(d.cmd["ws"], false);
    ASSERT_EQ(d.cmd["wsd"], 60u);
    ASSERT_FALSE(d.cmd.contains("w2"));

    row.extra = {{"do", "comm.set"}, {"with", {{"w2", true}, {"wd2", 30}}}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::OK);
    ASSERT_EQ(d.cmd["w2"], true);
    ASSERT_EQ(d.cmd["wd2"], 30u);
    ASSERT_FALSE(d.cmd.contains("ws"));

    // comm.set without ws/w2 -> BAD_ARGS
    row.extra = {{"do", "comm.set"}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::BAD_ARGS);

    // swarm.make / swarm.follow are NOT bridged since DE-0147 - de_mavlink
    // >=7.5.11 advertises the real de.cap/1 "swarm" namespace, so the
    // bridge falls through to unsupported
    row.extra = {{"do", "swarm.make"}, {"with", {{"a", 1}, {"b", "leader1"}, {"h", 10}, {"v", 5}}}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::UNSUPPORTED);

    row.extra = {{"do", "swarm.follow"}, {"with", {{"a", 0}, {"b", "leader1"}, {"c", "drone1"}, {"f", 1}}}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::UNSUPPORTED);

    // payload.release / sdr.scan / visual_tracker.* / unknown p2p.* -> unsupported Phase 3
    for (const char* act : {"payload.release", "sdr.scan", "visual_tracker.track", "p2p.connect"})
    {
        row.extra = {{"do", act}};
        d = svBuildActionCommand(row);
        ASSERT_TRUE(d.result == SvBridgeResult::UNSUPPORTED);
        ASSERT_TRUE(d.note.find("Phase 3") != std::string::npos);
    }

    // unknown -> unsupported
    row.extra = {{"do", "warp.engage"}};
    d = svBuildActionCommand(row);
    ASSERT_TRUE(d.result == SvBridgeResult::UNSUPPORTED);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_intermodule_only_types ()
{
    std::cout << "Testing: intermodule-only message block (P3-01, E7)..." << std::endl;

    // nav-adapter pair (Phase 2) + the Phase-3 capability block are
    // intermodule-only: blocked when they arrive from the server
    for (const int t : {TYPE_AndruavMessage_NAV_ADAPTER_ACTION,
                        TYPE_AndruavMessage_NAV_ADAPTER_STATUS,
                        TYPE_AndruavMessage_MODULE_CAPABILITIES,
                        TYPE_AndruavMessage_CAPABILITY_INVOKE,
                        TYPE_AndruavMessage_CAPABILITY_RESULT,
                        TYPE_AndruavMessage_MODULE_STATE,
                        TYPE_AndruavMessage_MODULE_CPU_STATUS,
                        6546 /* obs */})
        ASSERT_TRUE(svIsIntermoduleOnlyMessageType(t));

    // 1089 stays unblocked: it is the read-only GCS request (E7) and, like
    // the status requests, needs no permission-map entry
    ASSERT_FALSE(svIsIntermoduleOnlyMessageType(TYPE_AndruavMessage_UNIT_CAPABILITIES));

    // unrelated traffic untouched
    ASSERT_FALSE(svIsIntermoduleOnlyMessageType(TYPE_AndruavMessage_GPIO_ACTION));
    ASSERT_FALSE(svIsIntermoduleOnlyMessageType(TYPE_AndruavMessage_RemoteExecute));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_server_blocked_types ()
{
    std::cout << "Testing: server-blocked message types (GF-01)..." << std::endl;

    // Sync_EventFire is dropped when it arrives from the comm server...
    ASSERT_TRUE(svIsServerBlockedMessageType(TYPE_AndruavMessage_Sync_EventFire));

    // ...but stays OFF the intermodule-only list: that list is also
    // checked inside processIncommingServerMessage for empty module keys,
    // and the Supervisor's emit leg (forwardCommandsToModules) goes
    // through it - a 1061 there would break gpio_emit_and_notify
    ASSERT_FALSE(svIsIntermoduleOnlyMessageType(TYPE_AndruavMessage_Sync_EventFire));

    // every intermodule-only type is server-blocked too
    for (const int t : {TYPE_AndruavMessage_NAV_ADAPTER_ACTION,
                        TYPE_AndruavMessage_NAV_ADAPTER_STATUS,
                        TYPE_AndruavMessage_MODULE_CAPABILITIES,
                        TYPE_AndruavMessage_CAPABILITY_INVOKE,
                        TYPE_AndruavMessage_CAPABILITY_RESULT,
                        TYPE_AndruavMessage_MODULE_STATE,
                        6546 /* obs */})
        ASSERT_TRUE(svIsServerBlockedMessageType(t));

    // normal server traffic still passes: legacy GPIO + RemoteExecute and
    // the permission-gated supervisor action the GCS fire now rides on
    ASSERT_FALSE(svIsServerBlockedMessageType(TYPE_AndruavMessage_GPIO_ACTION));
    ASSERT_FALSE(svIsServerBlockedMessageType(TYPE_AndruavMessage_RemoteExecute));
    ASSERT_FALSE(svIsServerBlockedMessageType(TYPE_AndruavMessage_DE_Supervisor_Action));

    std::cout << "passed" << std::endl;
    return true;
}


// SU-02: de.package/2.1 - a static SDR-mast package (no fc_items, sensor steps)
static const char* TEST_PKG_SENSOR = R"json(
{
  "schema": "de.package/2.1", "op": "rf_watch", "role": "sdr_mast",
  "vehicle": {"type": "static"}, "requires": ["sdr"],
  "fc_items": [],
  "missions": {
    "watch_rf": {
      "trigger": {"type": "op.start"}, "priority": 0, "sensor": true,
      "end_state": "repeat", "repeat_min_s": 30,
      "claims": ["sdr"],
      "on_exit": [{"do": "sdr.stop"}],
      "steps": [
        {"id": "scan",   "k": "do",   "do": "sdr.scan",
         "with": {"f_start": 868000000, "f_end": 870000000},
         "timeout": 10, "on_error": "end"},
        {"id": "listen", "k": "gate", "event": "sdr.signal",
         "timeout": 600, "on_timeout": "end"},
        {"id": "route",  "k": "branch", "event": "sdr.confirm",
         "timeout": 30, "then": "report", "else": "standby"},
        {"id": "report", "k": "emit", "event": "phone.signal",
         "payload_from": "listen"}
      ]
    },
    "report": {
      "trigger": {"type": "manual"}, "sensor": true,
      "end_state": "hold", "claims": [], "on_exit": [],
      "steps": [
        {"id": "tell", "k": "emit", "event": "watch.report",
         "payload_from": "trigger"}
      ]
    }
  },
  "manifest": [], "events": {}, "handlers": {},
  "hash": "sha256:0000"
})json";


static bool sensorPkgParseFails (const std::string& mutate_what)
{
    // helper: mutate the sensor package and expect the loader to throw
    try
    {
        Json j = Json::parse(TEST_PKG_SENSOR);
        if (mutate_what == "dup_step_id")
            j["missions"]["watch_rf"]["steps"][1]["id"] = "scan";
        else if (mutate_what == "payload_from_later")
            j["missions"]["watch_rf"]["steps"][0] =
                {{"id", "e0"}, {"k", "emit"}, {"event", "x"},
                 {"payload_from", "listen"}};
        else if (mutate_what == "payload_from_nonstep")
            j["missions"]["watch_rf"]["steps"][3]["payload_from"] = "scan";
        else if (mutate_what == "branch_unknown")
            j["missions"]["watch_rf"]["steps"][2]["then"] = "ghost";
        else if (mutate_what == "repeat_no_gate")
        {
            j["missions"]["report"]["end_state"] = "repeat";
            j["missions"]["report"]["repeat_min_s"] = 5;
        }
        else if (mutate_what == "sensor_segment")
            j["missions"]["watch_rf"]["segment"] = {{"start", 1}, {"end", 1}};
        else if (mutate_what == "sensor_backstop")
            j["missions"]["watch_rf"]["end_backstop"] = {{"timeout", 30}, {"then", "rtl"}};
        else if (mutate_what == "sensor_end_rtl")
            j["missions"]["watch_rf"]["end_state"] = "rtl";
        else if (mutate_what == "flight_end_repeat")
        {
            Json f = Json::parse(TEST_PKG);
            f["missions"]["m"]["end_state"] = "repeat";
            svPackageFromJson(f);
            return false;    // did not throw
        }
        else if (mutate_what == "bad_schema")
            j["schema"] = "de.package/3";
        else if (mutate_what == "bad_step_kind")
            j["missions"]["watch_rf"]["steps"][0]["k"] = "nav";
        else
            return false;
        svPackageFromJson(j);
        return false;        // did not throw
    }
    catch (const std::invalid_argument&)
    {
        return true;
    }
}


bool test_sensor_package ()
{
    std::cout << "Testing: de.package/2.1 sensor missions load..." << std::endl;

    SvPackage pkg = svPackageFromJson(Json::parse(TEST_PKG_SENSOR));
    ASSERT_EQ(pkg.operation_name, "rf_watch");
    ASSERT_EQ(pkg.vehicle_type, "static");
    ASSERT_EQ(pkg.fc_items.size(), 0u);
    ASSERT_EQ(pkg.missions.size(), 2u);
    ASSERT_TRUE(pkg.hasSensorMissions());
    ASSERT_FALSE(pkg.hasFlightMissions());

    const SvMission& w = pkg.missions.at("watch_rf");
    ASSERT_TRUE(w.is_sensor);
    ASSERT_EQ(w.end_state, "repeat");
    ASSERT_EQ(w.repeat_min_s, 30);
    ASSERT_EQ(w.claims.size(), 1u);
    ASSERT_EQ(w.claims[0], "sdr");
    ASSERT_EQ(w.on_exit.size(), 1u);
    ASSERT_EQ(w.on_exit[0].action, "sdr.stop");
    ASSERT_EQ(w.steps.size(), 4u);
    ASSERT_TRUE(w.steps[0].kind == SvSensorStepKind::DO);
    ASSERT_EQ(w.steps[0].action, "sdr.scan");
    ASSERT_EQ(w.steps[0].timeout_s, 10);
    ASSERT_EQ(w.steps[0].on_error, "end");
    ASSERT_TRUE(w.steps[1].kind == SvSensorStepKind::GATE);
    ASSERT_EQ(w.steps[1].event, "sdr.signal");
    ASSERT_EQ(w.steps[1].on_timeout, "end");
    ASSERT_TRUE(w.steps[2].kind == SvSensorStepKind::BRANCH);
    ASSERT_EQ(w.steps[2].then_mission, "report");
    ASSERT_EQ(w.steps[2].else_mission, "standby");
    ASSERT_TRUE(w.steps[3].kind == SvSensorStepKind::EMIT);
    ASSERT_EQ(w.steps[3].payload_from, "listen");

    const SvMission& r = pkg.missions.at("report");
    ASSERT_TRUE(r.is_sensor);
    ASSERT_EQ(r.trigger.type, SvTriggerType::MANUAL);
    ASSERT_EQ(r.steps[0].payload_from, "trigger");

    // a 2.1 flight package still parses like 2.0
    SvPackage fp = svPackageFromJson(Json::parse(TEST_PKG));
    ASSERT_FALSE(fp.hasSensorMissions());
    ASSERT_TRUE(fp.hasFlightMissions());
    ASSERT_FALSE(fp.missions.at("m").is_sensor);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_sensor_package_rejects ()
{
    std::cout << "Testing: sensor package validation errors..." << std::endl;

    for (const char* m : {"dup_step_id", "payload_from_later",
                          "payload_from_nonstep", "branch_unknown",
                          "repeat_no_gate", "sensor_segment",
                          "sensor_backstop", "sensor_end_rtl",
                          "flight_end_repeat", "bad_schema", "bad_step_kind"})
        ASSERT_TRUE(sensorPkgParseFails(m));

    std::cout << "passed" << std::endl;
    return true;
}


// B4-02: de.package/2.4 - fleet.event_target_classes. No templates (a
// classes-only op emits none) - the schema exists for the label lists.
static const char* TEST_PKG_CLASSES = R"json(
{
  "schema": "de.package/2.4", "op": "perimeter", "role": "watcher",
  "op_hash": "oh_abc", "vehicle": {"type": "copter"}, "requires": ["camera"],
  "fc_items": [{"c": 22, "ft": 3, "mv": [0,0,0,0,0,0,30]}],
  "missions": {"m": {"trigger": {"type": "op.start"}, "segment": {"start": 1, "end": 1}, "end_state": "hold"}},
  "manifest": [{"seq": 1, "mission": "m", "step": "t", "kind": "nav.takeoff"}],
  "events": {"detect.detected": {"target": "person"}},
  "handlers": {},
  "fleet": {
    "event_targets": {"detect.detected": "person"},
    "event_target_classes": {"detect.detected": ["human", "pedestrian"]}
  }
})json";


bool test_classes_package ()
{
    std::cout << "Testing: de.package/2.4 + 2.6 accepted, 2.8 refused..." << std::endl;

    SvPackage pkg = svPackageFromJson(Json::parse(TEST_PKG_CLASSES));
    ASSERT_TRUE(pkg.has_fleet);
    ASSERT_EQ(pkg.operation_hash, "oh_abc");
    ASSERT_TRUE(pkg.fleet.contains("event_target_classes"));
    ASSERT_EQ(pkg.fleet["event_target_classes"]["detect.detected"][0],
              "human");

    // MP-0217: 2.6 (sensor 'track' steps) is inside the accepted range
    {
        Json j = Json::parse(TEST_PKG_CLASSES);
        j["schema"] = "de.package/2.6";
        SvPackage pkg26 = svPackageFromJson(j);
        ASSERT_TRUE(pkg26.has_fleet);
        ASSERT_EQ(pkg26.operation_hash, "oh_abc");
    }

    // 2.8 is above the supported range - refused with a clear schema error
    // (2.7 joined the accepted range with MP-0519)
    try
    {
        Json j = Json::parse(TEST_PKG_CLASSES);
        j["schema"] = "de.package/2.8";
        svPackageFromJson(j);
        ASSERT_TRUE(false);            // did not throw
    }
    catch (const std::invalid_argument&) {}

    // fleet metadata stays required on 2.4 (event_target_classes rides it)
    try
    {
        Json j = Json::parse(TEST_PKG_CLASSES);
        j.erase("op_hash");
        svPackageFromJson(j);
        ASSERT_TRUE(false);            // did not throw
    }
    catch (const std::invalid_argument&) {}

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0510: svPackageFromJson accepts every schema in the exported
// accepted-schema constant (the same list the 1089 report publishes as
// comm.pkg_schemas) and refuses a schema outside it
bool test_accepted_schemas ()
{
    std::cout << "Testing: every SV_ACCEPTED_PACKAGE_SCHEMAS entry parses, others refused..." << std::endl;

    ASSERT_FALSE(SV_ACCEPTED_PACKAGE_SCHEMAS.empty());
    for (const std::string& schema : SV_ACCEPTED_PACKAGE_SCHEMAS)
    {
        Json j = Json::parse(TEST_PKG_CLASSES);
        j["schema"] = schema;
        // a bare 2.3 package must carry templates - give it the minimal
        // valid one so the schema (not the template rule) is what parses
        if (schema == "de.package/2.3")
        {
            j["templates"] = {{"t1", {
                {"trigger", {{"type", "event"}, {"event", "ev.t"}}},
                {"gen", {{"type", "orbit"}, {"params", Json::object()}}}
            }}};
        }
        SvPackage pkg = svPackageFromJson(j);   // must not throw
        ASSERT_EQ(pkg.operation_name, "perimeter");
    }

    for (const char* bad : {"de.package/9", "de.package/2.8", "de.package/2.10"})
    {
        Json j = Json::parse(TEST_PKG_CLASSES);
        j["schema"] = bad;
        try
        {
            svPackageFromJson(j);
            ASSERT_TRUE(false);            // did not throw
        }
        catch (const std::invalid_argument&) {}
    }

    std::cout << "passed" << std::endl;
    return true;
}


bool test_persisted_shape ()
{
    std::cout << "Testing: persisted {pkg,hash} round-trips the loader..." << std::endl;

    const std::string pkg_text = TEST_PKG;
    const std::string hash = svSha256Hex(pkg_text);
    const Json stored = {{"pkg", pkg_text}, {"hash", hash}};

    // simulate the boot reload path
    const Json s = Json::parse(stored.dump());
    ASSERT_EQ(s["hash"].get<std::string>(), svSha256Hex(s["pkg"].get<std::string>()));
    SvPackage pkg = svPackageFromJson(Json::parse(s["pkg"].get<std::string>()));
    ASSERT_EQ(pkg.operation_name, "op1");
    ASSERT_EQ(pkg.fc_items.size(), 1u);

    std::cout << "passed" << std::endl;
    return true;
}


// P4F-04/P4F-05 contract: the webclient golden package's launch block
// parses on the vehicle side (fixture synced from the webclient goldens)
bool test_launch_envelope_fixture ()
{
    std::cout << "Testing: the launch-envelope golden package parses..." << std::endl;

    std::ifstream f("fixtures/launch_envelope.pkg.json");
    ASSERT_TRUE(f.is_open());
    const std::string text((std::istreambuf_iterator<char>(f)),
                           std::istreambuf_iterator<char>());
    SvPackage pkg = svPackageFromJson(Json::parse(text));
    ASSERT_TRUE(pkg.launch.is_object());
    ASSERT_EQ(pkg.launch.value("envelope_hash", std::string()),
              "sha256:abc59b346b4b5b2f83ae39d03a67a010809b7628f9be22023afa57529149f118");

    SvLaunchEnvelope env;
    ASSERT_TRUE(svLaunchEnvelopeFromJson(pkg.launch["envelope"], env));
    ASSERT_TRUE(env.sources.count("gcs") == 1);
    ASSERT_TRUE(env.sources.count("searcher") == 1);
    ASSERT_TRUE(env.missions.count("deliver_med") == 1);
    ASSERT_EQ(env.area.size(), 4u);
    ASSERT_EQ(env.max_alt_m, 80.0);
    ASSERT_EQ(env.max_range_m, 3000.0);
    ASSERT_EQ(env.max_flight_s, 900.0);
    ASSERT_EQ(env.min_bat, 70.0);
    ASSERT_EQ(env.valid_for_s, 14400);
    ASSERT_EQ(env.max_launches, 1);
    ASSERT_EQ(env.speed_mps, 7.0);

    // a package without the block leaves `launch` null (the grant
    // store's no_envelope reject covers it)
    SvPackage plain = svPackageFromJson(Json::parse(TEST_PKG));
    ASSERT_FALSE(plain.launch.is_object());

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0215: de.package/2.5 - a sensor mission carrying a 'perceive' step
// (step-scoped detector configuration: classes + min_conf + optional cam)
static const char* TEST_PKG_PERCEIVE = R"json(
{
  "schema": "de.package/2.5", "op": "sar_perceive", "role": "scout",
  "op_hash": "oh_pc", "vehicle": {"type": "copter"}, "requires": ["perceive"],
  "fc_items": [],
  "missions": {
    "watch": {
      "trigger": {"type": "manual"}, "sensor": true,
      "end_state": "hold", "claims": ["perceive"], "on_exit": [],
      "steps": [
        {"id": "p", "k": "perceive",
         "classes": ["person"], "min_conf": 0.6, "cam": "front",
         "timeout": 12, "on_error": "continue"},
        {"id": "g", "k": "gate", "event": "detect.detected",
         "timeout": 300, "on_timeout": "end"}
      ]
    }
  },
  "manifest": [], "events": {}, "handlers": {},
  "hash": "sha256:0000"
})json";


bool test_perceive_package ()
{
    std::cout << "Testing: de.package/2.5 perceive step parses..." << std::endl;

    SvPackage pkg = svPackageFromJson(Json::parse(TEST_PKG_PERCEIVE));
    ASSERT_TRUE(pkg.has_fleet);            // op_hash present -> fleet meta
    ASSERT_TRUE(pkg.hasSensorMissions());
    const SvMission& w = pkg.missions.at("watch");
    ASSERT_EQ(w.steps.size(), 2u);
    const SvSensorStep& p = w.steps[0];
    ASSERT_TRUE(p.kind == SvSensorStepKind::PERCEIVE);
    ASSERT_EQ(p.action, "perceive.configure");
    ASSERT_EQ(p.with["classes"][0], "person");
    ASSERT_EQ(p.with["min_conf"], 0.6);
    ASSERT_EQ(p.with["cam"], "front");
    ASSERT_EQ(p.timeout_s, 12);
    ASSERT_EQ(p.on_error, "continue");
    ASSERT_EQ(w.claims[0], "perceive");
    // sensor claims joined the package requirements
    ASSERT_TRUE(std::find(pkg.required_caps.begin(), pkg.required_caps.end(),
                          "perceive") != pkg.required_caps.end());

    // a 2.5 package without fleet keys still parses (single-role op)
    Json bare = Json::parse(TEST_PKG_PERCEIVE);
    bare.erase("op_hash");
    bare.erase("fleet");
    SvPackage bp = svPackageFromJson(bare);
    ASSERT_FALSE(bp.has_fleet);

    // a missing/empty classes array is a load error
    for (const char* mut : {"empty_classes", "bad_min_conf"})
    {
        try
        {
            Json j = Json::parse(TEST_PKG_PERCEIVE);
            if (std::string(mut) == "empty_classes")
                j["missions"]["watch"]["steps"][0]["classes"] =
                    Json::array();
            else
                j["missions"]["watch"]["steps"][0]["min_conf"] = 1.5;
            svPackageFromJson(j);
            ASSERT_TRUE(false);          // did not throw
        }
        catch (const std::invalid_argument&) {}
    }

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0500: the optional mission/template on_busy field - absent is
// 'queue', the three known values parse, anything else fails with the
// mission path
bool test_on_busy_package ()
{
    std::cout << "Testing: on_busy parses on missions and templates..."
              << std::endl;

    // absent -> QUEUE (today's behaviour, packages unchanged)
    SvPackage pkg = svPackageFromJson(Json::parse(TEST_PKG));
    ASSERT_TRUE(pkg.missions.at("m").on_busy == SvOnBusy::QUEUE);

    for (const char* v : {"queue", "drop", "replace"})
    {
        Json j = Json::parse(TEST_PKG);
        j["missions"]["m"]["on_busy"] = v;
        SvPackage p = svPackageFromJson(j);
        const SvOnBusy want = std::string(v) == "drop"    ? SvOnBusy::DROP
                           : std::string(v) == "replace" ? SvOnBusy::REPLACE
                                                        : SvOnBusy::QUEUE;
        ASSERT_TRUE(p.missions.at("m").on_busy == want);
    }

    // a template carries the same field (2.4 allows a templates object)
    {
        Json j = Json::parse(TEST_PKG_CLASSES);
        j["templates"] = {{"t1", {
            {"trigger", {{"type", "event"}, {"event", "ev.t"}}},
            {"on_busy", "replace"},
            {"gen", {{"type", "orbit"}, {"params", Json::object()}}}
        }}};
        SvPackage p = svPackageFromJson(j);
        ASSERT_TRUE(p.templates.at("t1").on_busy == SvOnBusy::REPLACE);
    }

    // an unknown value fails the parse naming the mission path
    for (const char* mut : {"bad_value", "not_string"})
    {
        try
        {
            Json j = Json::parse(TEST_PKG);
            if (std::string(mut) == "bad_value")
                j["missions"]["m"]["on_busy"] = "shout";
            else
                j["missions"]["m"]["on_busy"] = 7;
            svPackageFromJson(j);
            ASSERT_TRUE(false);          // did not throw
        }
        catch (const std::invalid_argument& e)
        {
            ASSERT_TRUE(std::string(e.what()).find("missions.m")
                        != std::string::npos);
        }
    }

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0508: the autopilot gate helpers behind the package-load refusal
bool test_autopilot_gate ()
{
    std::cout << "Testing: flying classes + autopilot v2 support..." << std::endl;

    ASSERT_TRUE(svVehicleClassIsFlying("copter"));
    ASSERT_TRUE(svVehicleClassIsFlying("plane"));
    ASSERT_TRUE(svVehicleClassIsFlying("rover"));
    ASSERT_TRUE(svVehicleClassIsFlying("vtol"));
    ASSERT_FALSE(svVehicleClassIsFlying("static"));
    ASSERT_FALSE(svVehicleClassIsFlying(""));

    // GENERIC (0) stays - de_mavlink treats it as ArduPilot; PX4 (12)
    // and every other autopilot is refused
    ASSERT_TRUE(svAutopilotSupportsMissionV2(0));
    ASSERT_TRUE(svAutopilotSupportsMissionV2(3));
    ASSERT_FALSE(svAutopilotSupportsMissionV2(12));
    ASSERT_FALSE(svAutopilotSupportsMissionV2(1));

    ASSERT_EQ(svAutopilotName(12), "PX4");
    ASSERT_EQ(svAutopilotName(3), "ArduPilot");
    ASSERT_EQ(svAutopilotName(0), "generic");
    ASSERT_EQ(svAutopilotName(26), "id 26");

    std::cout << "passed" << std::endl;
    return true;
}


// MP-0521: a declared event whose payload schema carries pos:"geo"
// gets the unit's position stamped when the producer omits it; a
// target detection is never stamped (its pos is the target's)
bool test_stamp_event_pos ()
{
    std::cout << "Testing: MP-0521 stampEventPos ... " << std::endl;

    Json j = Json::parse(TEST_PKG);
    j["events"]["deck.landing_failed"] = Json::object(
        {{"payload", Json::object({{"reason", "string"}, {"pos", "geo"}})}});
    j["events"]["plain"] = Json::object();
    j["events"]["person.seen"] = Json::object(
        {{"target", "person"},
         {"payload", Json::object({{"pos", "geo"}})}});
    const SvPackage pkg = svPackageFromJson(j);
    const Json pos = {30.1, 31.2, 50.0};

    // declared pos:"geo" + missing pos -> stamped
    Json out = pkg.stampEventPos("deck.landing_failed",
                                 Json::object({{"reason", "lost"}}), pos);
    ASSERT_TRUE(out.contains("pos"));
    ASSERT_EQ(out["pos"][0].get<double>(), 30.1);
    ASSERT_EQ(out["pos"][2].get<double>(), 50.0);
    ASSERT_EQ(out["reason"].get<std::string>(), "lost");

    // already set -> untouched
    out = pkg.stampEventPos("deck.landing_failed",
                            Json::object({{"pos", Json::array({1.0, 2.0})}}), pos);
    ASSERT_EQ(out["pos"][0].get<double>(), 1.0);

    // explicit null counts as missing -> stamped
    out = pkg.stampEventPos("deck.landing_failed",
                            Json::object({{"pos", nullptr}}), pos);
    ASSERT_EQ(out["pos"][0].get<double>(), 30.1);

    // no pos:"geo" in the schema -> untouched
    out = pkg.stampEventPos("plain", Json::object(), pos);
    ASSERT_FALSE(out.contains("pos"));

    // undeclared event -> untouched
    out = pkg.stampEventPos("mystery", Json::object(), pos);
    ASSERT_FALSE(out.contains("pos"));

    // target detection -> never stamped even with a geo schema
    out = pkg.stampEventPos("person.seen", Json::object(), pos);
    ASSERT_FALSE(out.contains("pos"));

    // invalid fix -> untouched
    out = pkg.stampEventPos("deck.landing_failed", Json::object(),
                            Json::array({30.1}));
    ASSERT_FALSE(out.contains("pos"));

    // non-object payload -> returned as-is
    out = pkg.stampEventPos("deck.landing_failed", Json::array({1}), pos);
    ASSERT_TRUE(out.is_array());

    std::cout << "passed" << std::endl;
    return true;
}


int main ()
{
    std::cout << "=== Supervisor package IO + bridge tests (P2-03/P2-05) ===" << std::endl;

    if (!test_sha256())             return 1;
    if (!test_vehicle_class_map())  return 1;
    if (!test_autopilot_gate())     return 1;
    if (!test_capability_map())     return 1;
    if (!test_event_name_mapping()) return 1;
    if (!test_bridge_actions())     return 1;
    if (!test_intermodule_only_types()) return 1;
    if (!test_server_blocked_types())   return 1;
    if (!test_sensor_package())     return 1;
    if (!test_sensor_package_rejects()) return 1;
    if (!test_classes_package())    return 1;
    if (!test_accepted_schemas())   return 1;
    if (!test_perceive_package())   return 1;
    if (!test_on_busy_package())    return 1;
    if (!test_persisted_shape())    return 1;
    if (!test_launch_envelope_fixture()) return 1;
    if (!test_stamp_event_pos())       return 1;

    std::cout << "=== all tests passed ===" << std::endl;
    return 0;
}
