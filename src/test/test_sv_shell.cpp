/**
 * @file test_sv_shell.cpp
 * @brief MP-0447: the CSupervisor IO shell driven end to end by fakes.
 *
 *        The binary links the real supervisor TUs; the module bus, the
 *        comm servers, the unit registry, the config file and the
 *        capability registry are the recording fakes in fakes/fake_sv_env.
 *        Five cases: package load to READY, START to RUNNING, a gate
 *        release on an injected event, crash-resume from the run file,
 *        and STOP. Crash-resume execs the binary again (SV_SHELL_PHASE=2)
 *        so the restore path runs in a process that never saw the run.
 *        MP-0508 phase 3 covers the autopilot gate; MP-0496 phases 4/5
 *        cover the 1094 rebind on a bound unit and the replacement
 *        unit's late-join PREPARE+START; MP-0492 phases 6/7 cover the
 *        two-phase live amend (amend stages, commit swaps) and the
 *        post-commit reboot restore.
 *
 * Build & run:  make -C src/test run-sv-shell
 */

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unistd.h>

#include "../de_mission_supervisor/sv_supervisor.hpp"
#include "../de_mission_supervisor/sv_package_io.hpp"
#include "../de_mission_supervisor/expr/de_expr.hpp"
#include "../comm_server/andruav_unit.hpp"
#include "fakes/fake_sv_env.hpp"

using namespace de::mission_supervisor;
using Json = nlohmann::json;

static int g_failed = 0;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            ++g_failed; \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)


// A sensor-only package (no fc_items): the shell goes READY without a
// nav adapter, START runs without an armed check, and the "do" steps
// land on the fake bus where the test can see them.
static const std::string PKG_TEXT = R"json({
  "schema": "de.package/2.1", "op": "shell_t", "role": "solo",
  "vehicle": {"type": "copter"}, "requires": [],
  "fc_items": [],
  "missions": {
    "m1": {
      "trigger": {"type": "op.start"}, "sensor": true,
      "end_state": "hold", "claims": [], "on_exit": [],
      "steps": [
        {"id": "scan",   "k": "do",   "do": "sdr.scan",
         "with": {"f": 868000000}, "timeout": 10, "on_error": "end"},
        {"id": "wait",   "k": "gate", "event": "sdr.signal",
         "timeout": 600, "on_timeout": "end"},
        {"id": "report", "k": "do",   "do": "sdr.report",
         "timeout": 10, "on_error": "end"}
      ]
    }
  },
  "manifest": [], "events": {}, "handlers": {}
})json";


// MP-0508: a fleet package (2.2 + op_hash) so a 1094 PREPARE reaches the
// shared load tail; sensor-only so no nav adapter is needed
static const std::string PKG_FLEET_TEXT = R"json({
  "schema": "de.package/2.2", "op": "shell_fleet", "role": "solo",
  "op_hash": "oh_shell", "fleet": {},
  "vehicle": {"type": "copter"}, "requires": [],
  "fc_items": [],
  "missions": {
    "m1": {
      "trigger": {"type": "op.start"}, "sensor": true,
      "end_state": "hold", "claims": [], "on_exit": [],
      "steps": [
        {"id": "scan",   "k": "do",   "do": "sdr.scan",
         "with": {"f": 868000000}, "timeout": 10, "on_error": "end"}
      ]
    }
  },
  "manifest": [], "events": {}, "handlers": {}
})json";


// MP-0508: a static-unit package - no FC, so the autopilot gate skips it
static const std::string PKG_STATIC_TEXT = R"json({
  "schema": "de.package/2.1", "op": "shell_static", "role": "mast",
  "vehicle": {"type": "static"}, "requires": [],
  "fc_items": [],
  "missions": {
    "m1": {
      "trigger": {"type": "op.start"}, "sensor": true,
      "end_state": "hold", "claims": [], "on_exit": [],
      "steps": [
        {"id": "scan",   "k": "do",   "do": "sdr.scan",
         "with": {"f": 868000000}, "timeout": 10, "on_error": "end"}
      ]
    }
  },
  "manifest": [], "events": {}, "handlers": {}
})json";


// MP-0496: the replacement unit's package - same op, the "cam" role the
// rebind swaps in (a unit's bound role must equal its package role)
static const std::string PKG_FLEET_CAM_TEXT = R"json({
  "schema": "de.package/2.2", "op": "shell_fleet", "role": "cam",
  "op_hash": "oh_shell", "fleet": {},
  "vehicle": {"type": "copter"}, "requires": [],
  "fc_items": [],
  "missions": {
    "m1": {
      "trigger": {"type": "op.start"}, "sensor": true,
      "end_state": "hold", "claims": [], "on_exit": [],
      "steps": [
        {"id": "scan",   "k": "do",   "do": "sdr.scan",
         "with": {"f": 868000000}, "timeout": 10, "on_error": "end"}
      ]
    }
  },
  "manifest": [], "events": {}, "handlers": {}
})json";


// MP-0492 phase 6: a fleet package whose second mission "m2" is a
// dormant manual sensor lane - amendable while m1 runs (the active
// mission is the only off-limits one). The candidate differs only in
// m2's steps, the amend-mutable body.
static const std::string PKG_AMEND_BASE = R"json({
  "schema": "de.package/2.2", "op": "shell_amend", "role": "solo",
  "op_hash": "oh_shell", "fleet": {},
  "vehicle": {"type": "copter"}, "requires": [],
  "fc_items": [],
  "missions": {
    "m1": {
      "trigger": {"type": "op.start"}, "sensor": true,
      "end_state": "hold", "claims": [], "on_exit": [],
      "steps": [
        {"id": "scan",   "k": "do",   "do": "sdr.scan",
         "with": {"f": 868000000}, "timeout": 10, "on_error": "end"},
        {"id": "wait",   "k": "gate", "event": "sdr.signal",
         "timeout": 600, "on_timeout": "end"},
        {"id": "report", "k": "do",   "do": "sdr.report",
         "timeout": 10, "on_error": "end"}
      ]
    },
    "m2": {
      "trigger": {"type": "manual"}, "sensor": true,
      "end_state": "hold", "claims": [], "on_exit": [],
      "steps": [
        {"id": "scan2",  "k": "do",   "do": "sdr.scan",
         "with": {"f": 868000000}, "timeout": 10, "on_error": "end"}
      ]
    }
  },
  "manifest": [], "events": {}, "handlers": {}
})json";


static const std::string PKG_AMEND_CAND = R"json({
  "schema": "de.package/2.2", "op": "shell_amend", "role": "solo",
  "op_hash": "oh_shell", "fleet": {},
  "vehicle": {"type": "copter"}, "requires": [],
  "fc_items": [],
  "missions": {
    "m1": {
      "trigger": {"type": "op.start"}, "sensor": true,
      "end_state": "hold", "claims": [], "on_exit": [],
      "steps": [
        {"id": "scan",   "k": "do",   "do": "sdr.scan",
         "with": {"f": 868000000}, "timeout": 10, "on_error": "end"},
        {"id": "wait",   "k": "gate", "event": "sdr.signal",
         "timeout": 600, "on_timeout": "end"},
        {"id": "report", "k": "do",   "do": "sdr.report",
         "timeout": 10, "on_error": "end"}
      ]
    },
    "m2": {
      "trigger": {"type": "manual"}, "sensor": true,
      "end_state": "hold", "claims": [], "on_exit": [],
      "steps": [
        {"id": "scan2",  "k": "do",   "do": "sdr.scan",
         "with": {"f": 915000000}, "timeout": 10, "on_error": "end"}
      ]
    }
  },
  "manifest": [], "events": {}, "handlers": {}
})json";


// MP-0492 phase 8: a flight package (fc_items + manifest, de.package/2.2
// so a 1094 PREPARE binds) - "main" is the op.start mission, "alert"
// preempts it on a manual activate (priority 5 > 0) and parks "main" on
// the preemption stack, "parked" stays dormant and amendable
static const std::string PKG_AMEND_FLIGHT = R"json({
  "schema": "de.package/2.2", "op": "shell_flight", "role": "solo",
  "op_hash": "oh_flight", "fleet": {},
  "vehicle": {"type": "copter"}, "requires": [],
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
    { "c": 17, "ft": 3, "mv": [0,0,0,0,40.1,41.1,0] },
    { "c": 16, "ft": 3, "mv": [0,5,0,0,30.4,31.4,50] },
    { "c": 21, "ft": 3, "mv": [0,0,0,0,40.4,41.4,0] },
    { "c": 20, "ft": 2, "mv": [0,0,0,0,0,0,0] },
    { "c": 17, "ft": 3, "mv": [0,0,0,0,40.4,41.4,0] }
  ],
  "missions": {
    "main": {
      "trigger": {"type": "op.start"}, "priority": 0,
      "segment": {"start": 1, "end": 8},
      "end_state": "hold",
      "end_backstop": {"timeout": 300, "then": "rtl"}
    },
    "alert": {
      "trigger": {"type": "event", "event": "ev.alert"}, "priority": 5,
      "segment": {"start": 9, "end": 12},
      "end_state": "hold",
      "end_backstop": {"timeout": 300, "then": "rtl"}
    },
    "parked": {
      "trigger": {"type": "event", "event": "ev.park"}, "priority": 1,
      "segment": {"start": 13, "end": 16},
      "end_state": "hold",
      "end_backstop": {"timeout": 300, "then": "rtl"}
    }
  },
  "manifest": [
    { "seq": 1, "mission": "main", "step": "t",  "kind": "nav.takeoff" },
    { "seq": 2, "mission": "main", "step": "w1", "kind": "nav.wp" },
    { "seq": 5, "mission": "main", "step": "w2", "kind": "nav.wp" },
    { "seq": 6, "mission": "main", "step": "end", "kind": "end.hold" },
    { "seq": 7, "mission": "main", "step": "end", "kind": "end.contingency" },
    { "seq": 8, "mission": "main", "step": "end", "kind": "end.guard" },
    { "seq": 9,  "mission": "alert", "step": "w",   "kind": "nav.wp" },
    { "seq": 10, "mission": "alert", "step": "end", "kind": "end.hold" },
    { "seq": 11, "mission": "alert", "step": "end", "kind": "end.contingency" },
    { "seq": 12, "mission": "alert", "step": "end", "kind": "end.guard" },
    { "seq": 13, "mission": "parked", "step": "w",   "kind": "nav.wp" },
    { "seq": 14, "mission": "parked", "step": "end", "kind": "end.hold" },
    { "seq": 15, "mission": "parked", "step": "end", "kind": "end.contingency" },
    { "seq": 16, "mission": "parked", "step": "end", "kind": "end.guard" }
  ],
  "events": {"ev.alert": {}, "ev.park": {}},
  "handlers": {}
})json";


// MP-0522: a 2.4 package (params parse without templates) whose
// params.surfaces carries a named polygon - the instantiation ctx must
// expose it as self.world.surfaces.<name> for surface_contains
static const std::string PKG_SURFACE_TEXT = R"json({
  "schema": "de.package/2.4", "op": "shell_surface", "role": "solo",
  "op_hash": "oh_surface", "fleet": {},
  "vehicle": {"type": "copter"}, "requires": [],
  "params": { "surfaces": { "island_land": [[30.0, 31.0], [30.0, 31.001],
                                           [30.001, 31.001], [30.001, 31.0]] } },
  "fc_items": [],
  "missions": {
    "m1": {
      "trigger": {"type": "op.start"}, "sensor": true,
      "end_state": "hold", "claims": [], "on_exit": [],
      "steps": [
        {"id": "scan",   "k": "do",   "do": "sdr.scan",
         "with": {"f": 868000000}, "timeout": 10, "on_error": "end"}
      ]
    }
  },
  "manifest": [], "events": {}, "handlers": {}
})json";


static const std::string AP_REFUSAL =
    "autopilot PX4 is not supported by mission v2 (ArduPilot only)";


static bool poll (const std::function<bool()>& cond, const int timeout_ms)
{
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline)
    {
        if (cond()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return cond();
}


/// the last invoke the shell sent for <ns>.<act> - a copy taken under
/// the fake lock, so the tick thread can keep pushing safely
static std::optional<sv_fake::RecordedSend> findInvoke (const std::string& act)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    for (auto it = sv_fake::module_sends.rbegin();
         it != sv_fake::module_sends.rend(); ++it)
        if (it->cmd.is_object() && it->cmd.value("act", "") == act)
            return *it;
    return std::nullopt;
}


static std::filesystem::path g_dir;


/// the last 1094 reply of verb <a> the shell sent - same locking rule
/// as findInvoke (the tick thread keeps pushing while we poll)
static std::optional<Json_de> findOpReply (const std::string& a)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    for (auto it = sv_fake::server_sends.rbegin();
         it != sv_fake::server_sends.rend(); ++it)
        if (it->message_type == TYPE_AndruavMessage_DE_OP_CONTROL &&
            it->cmd.is_object() && it->cmd.value("a", "") == a)
            return it->cmd;
    return std::nullopt;
}


/// the last nav-adapter action the shell sent for <a> ("load", "check",
/// "goto", ...) - a copy under the fake lock; nav actions ride the
/// module bus (processIncommingServerMessage -> bus_sends), newest first
static std::optional<sv_fake::RecordedSend> findNavAction (const std::string& a)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    for (auto it = sv_fake::bus_sends.rbegin();
         it != sv_fake::bus_sends.rend(); ++it)
        if (it->cmd.is_object() && it->cmd.value("a", "") == a)
            return *it;
    return std::nullopt;
}


/// the "bind" map persistOpBinding wrote into de_package.json - the
/// observable half of the roster swap (X out, Y in)
static Json_de packageBind ()
{
    std::ifstream f(g_dir / "de_package.json", std::ios::binary);
    if (!f) return Json_de();
    try { return Json_de::parse(std::string(
        (std::istreambuf_iterator<char>(f)),
        std::istreambuf_iterator<char>())); }
    catch (...) { return Json_de(); }
}


static bool fileContains (const std::filesystem::path& p, const std::string& needle)
{
    std::ifstream f(p, std::ios::binary);
    if (!f) return false;
    const std::string text((std::istreambuf_iterator<char>(f)),
                           std::istreambuf_iterator<char>());
    return text.find(needle) != std::string::npos;
}


static std::size_t errorCount ()
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    return sv_fake::errors.size();
}


static bool lastErrorIs (const std::string& needle)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    for (auto it = sv_fake::errors.rbegin(); it != sv_fake::errors.rend(); ++it)
        if (it->find(needle) != std::string::npos) return true;
    return false;
}


static bool statusIs (const std::string& st)
{
    const std::optional<Json_de> s = sv_fake::lastStatus();
    return s.has_value() && s->value("st", "") == st;
}


// T0 (AN-0229): no package loaded - a GCS greeting still gets a 1087
// status, so the deploy wizard sees the supervisor and can bind the unit
bool test_idle_greeting_status ()
{
    std::cout << "Testing: idle unit answers a GCS greeting with 1087..." << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    ASSERT_TRUE(!sv.isV2());
    {
        std::lock_guard<std::mutex> lock(sv_fake::g_lock);
        sv_fake::server_sends.clear();
    }
    sv.onGcsSeen();
    ASSERT_TRUE(poll([]() { return sv_fake::lastStatus().has_value(); }, 2000));
    {
        std::lock_guard<std::mutex> lock(sv_fake::g_lock);
        bool found = false;
        for (const auto& r : sv_fake::server_sends)
            if (r.message_type == TYPE_AndruavMessage_DE_Supervisor_Status &&
                r.cmd.is_object() && r.cmd.contains("st"))
            {
                found = true;
                ASSERT_TRUE(r.cmd.value("eng", "") != "v2");
                ASSERT_TRUE(!r.cmd.contains("pkg_hash"));
            }
        ASSERT_TRUE(found);
    }
    return true;
}


// T1: package upload -> READY; the file persists before any FC contact
bool test_package_load_ready ()
{
    std::cout << "Testing: package load to READY..." << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    sv.onPackageUpload(Json::object({
        {"pkg", PKG_TEXT}, {"hash", svSha256Hex(PKG_TEXT)}}));
    ASSERT_TRUE(poll([&sv]() { return sv.isV2(); }, 2000));
    ASSERT_TRUE(!sv.isV2Running());
    {
        std::lock_guard<std::mutex> lock(sv_fake::g_lock);
        ASSERT_TRUE(sv_fake::errors.empty());
    }
    ASSERT_TRUE(std::filesystem::exists(g_dir / "de_package.json"));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> st = sv_fake::lastStatus();
        return st.has_value() && st->value("st", "") == "READY";
    }, 2000));
    return true;
}


// T2: START -> RUNNING; the first "do" becomes a capability INVOKE and
// its result reply advances the lane onto the event gate
bool test_start_running ()
{
    std::cout << "Testing: START to RUNNING..." << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    sv.onSupervisorAction("gcs1", Json::object({{"a", "start"}}));
    ASSERT_TRUE(poll([&sv]() { return sv.isV2Running(); }, 2000));
    ASSERT_TRUE(poll([]() { return findInvoke("scan").has_value(); }, 2000));
    sv.onCapabilityResult("de_sdr",
        Json::object({{"id", findInvoke("scan")->cmd.value("id", "")},
                      {"ok", true}}));
    return true;
}


// T3 (phase 2): the re-exec'd process restores the run - the live
// de_run.json + de_package.json bring the engine back to RUNNING
bool test_crash_resume ()
{
    std::cout << "Testing: crash-resume from the run file..." << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    // boot load went READY, then bootResync restored the run
    ASSERT_TRUE(sv.isV2());
    ASSERT_TRUE(poll([&sv]() { return sv.isV2Running(); }, 2000));
    return true;
}


// T4: the restored gate releases on the injected event - the next
// step's invoke shows up on the bus
bool test_gate_release ()
{
    std::cout << "Testing: gate release on sdr.signal..." << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    sv.onExternalEvent("sdr.signal", Json::object(), "sdr");
    ASSERT_TRUE(poll([]() { return findInvoke("report").has_value(); }, 3000));
    CSupervisor::getInstance().onCapabilityResult("de_sdr",
        Json::object({{"id", findInvoke("report")->cmd.value("id", "")},
                      {"ok", true}}));
    return true;
}


// T5: STOP -> the run ends
bool test_stop ()
{
    std::cout << "Testing: STOP..." << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    sv.onSupervisorAction("gcs1", Json::object({{"a", "stop"}}));
    ASSERT_TRUE(poll([&sv]() { return !sv.isV2Running(); }, 2000));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> st = sv_fake::lastStatus();
        return st.has_value() && st->value("st", "") == "STOPPED";
    }, 2000));
    return true;
}


// ---- MP-0508 phase 3: the autopilot gate (PX4 refused, AP allowed)

// a copter package on a PX4 unit is refused - the 1085 upload gets the
// autopilot error text and nothing loads
bool test_px4_package_refused ()
{
    std::cout << "Testing: PX4 autopilot refuses a copter package..." << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    de::CAndruavUnitMe::getInstance().getUnitInfo().autopilot = 12;  // PX4
    sv.onPackageUpload(Json::object({
        {"pkg", PKG_TEXT}, {"hash", svSha256Hex(PKG_TEXT)}}));
    ASSERT_TRUE(lastErrorIs(AP_REFUSAL));
    ASSERT_TRUE(!sv.isV2());
    ASSERT_TRUE(!std::filesystem::exists(g_dir / "de_package.json"));
    return true;
}


// the same refusal rides a 1094 PREPARE as {a:"fail", why:<text>}
bool test_prepare_px4_refused ()
{
    std::cout << "Testing: PREPARE on PX4 answers fail..." << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    {
        std::lock_guard<std::mutex> lock(sv_fake::g_lock);
        sv_fake::server_sends.clear();
    }
    sv.onOpControl("gcs1", Json::object({
        {"a", "prepare"}, {"op", "shell_fleet"}, {"oh", "oh_shell"},
        {"run", "r_px4"},
        {"bind", Json::object({{"U_TEST", "solo"}})},
        {"pkg", PKG_FLEET_TEXT}, {"hash", svSha256Hex(PKG_FLEET_TEXT)}}));
    ASSERT_TRUE(poll([]()
    {
        std::lock_guard<std::mutex> lock(sv_fake::g_lock);
        for (const auto& r : sv_fake::server_sends)
            if (r.message_type == TYPE_AndruavMessage_DE_OP_CONTROL &&
                r.cmd.is_object() && r.cmd.value("a", "") == "fail")
                return r.cmd.value("why", "") == AP_REFUSAL;
        return false;
    }, 2000));
    ASSERT_TRUE(!sv.isV2());
    return true;
}


// MAV_AUTOPILOT_ARDUPILOTMEGA (3) and MAV_AUTOPILOT_GENERIC (0) still
// load a copter package - the second upload replaces the first while
// READY, so both values are exercised on the same unit
bool test_ardupilot_autopilots_load ()
{
    std::cout << "Testing: autopilot 3 and 0 load as before..." << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    for (const int autopilot : {3, 0})
    {
        de::CAndruavUnitMe::getInstance().getUnitInfo().autopilot = autopilot;
        const std::size_t errs_before = errorCount();
        sv.onPackageUpload(Json::object({
            {"pkg", PKG_TEXT}, {"hash", svSha256Hex(PKG_TEXT)}}));
        ASSERT_TRUE(sv.isV2());
        ASSERT_TRUE(errorCount() == errs_before);
        ASSERT_TRUE(poll([]() { return statusIs("READY"); }, 2000));
    }
    return true;
}


// a static unit has no FC - the autopilot value is never consulted
bool test_static_skips_autopilot ()
{
    std::cout << "Testing: static unit loads with autopilot 12..." << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    auto& info = de::CAndruavUnitMe::getInstance().getUnitInfo();
    info.vehicle_type = 15;    // GIMBAL -> package class "static"
    info.autopilot = 12;       // PX4 - irrelevant without an FC
    const std::size_t errs_before = errorCount();
    sv.onPackageUpload(Json::object({
        {"pkg", PKG_STATIC_TEXT}, {"hash", svSha256Hex(PKG_STATIC_TEXT)}}));
    ASSERT_TRUE(sv.isV2());
    ASSERT_TRUE(errorCount() == errs_before);
    ASSERT_TRUE(poll([]() { return statusIs("READY"); }, 2000));
    return true;
}


// ---- MP-0496 phase 4: 1094 rebind inside a RUNNING operation

// PREPARE binds this unit (U_TEST, role solo) next to U_X (cam), START
// fires immediately, then {a:"rebind"} swaps U_X for U_Y - the engine
// stays RUNNING, the reply is {a:"rebound"} and the persisted binding
// holds U_Y, not U_X
bool test_rebind_swaps_binding ()
{
    std::cout << "Testing: rebind swaps a bound party while RUNNING..."
              << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    {
        std::lock_guard<std::mutex> lock(sv_fake::g_lock);
        sv_fake::server_sends.clear();
    }
    sv.onOpControl("gcs1", Json::object({
        {"a", "prepare"}, {"op", "shell_fleet"}, {"oh", "oh_shell"},
        {"run", "r_rebind"},
        {"bind", Json::object({{"U_TEST", "solo"}, {"U_X", "cam"}})},
        {"pkg", PKG_FLEET_TEXT}, {"hash", svSha256Hex(PKG_FLEET_TEXT)}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("ready");
        return r.has_value() && r->value("run", "") == "r_rebind";
    }, 3000));

    // late-join shape on the already-bound unit too: start_in_ms 0
    sv.onOpControl("gcs1", Json::object({
        {"a", "start"}, {"run", "r_rebind"}, {"start_in_ms", 0}}));
    ASSERT_TRUE(poll([&sv]() { return sv.isV2Running(); }, 3000));

    sv.onOpControl("gcs1", Json::object({
        {"a", "rebind"}, {"run", "r_rebind"}, {"role", "cam"},
        {"from", "U_X"}, {"to", "U_Y"}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("rebound");
        return r.has_value() && r->value("run", "") == "r_rebind" &&
               r->value("from", "") == "U_X" &&
               r->value("to", "") == "U_Y";
    }, 3000));
    // the run never aborts for a rebind
    ASSERT_TRUE(sv.isV2Running());
    // the binding swap is on disk - survives a de_comm restart
    ASSERT_TRUE(poll([]()
    {
        const Json_de b = packageBind();
        return b.is_object() && b.contains("bind") &&
               b["bind"].is_object() &&
               b["bind"].value("U_Y", "") == "cam" &&
               !b["bind"].contains("U_X");
    }, 2000));
    return true;
}


// a refused rebind changes nothing: wrong run, unknown role, unbound
// party, same party - and a retried rebind still answers accept
bool test_rebind_refusals_and_retry ()
{
    std::cout << "Testing: rebind refusals leave the binding alone..."
              << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    const auto send = [&](const Json_de& extra)
    {
        Json_de cmd = Json::object({
            {"a", "rebind"}, {"run", "r_rebind"}, {"role", "cam"},
            {"from", "U_X"}, {"to", "U_Y"}});
        cmd.update(extra);
        sv.onOpControl("gcs1", cmd);
    };
    send(Json::object({{"run", "r_other"}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("fail");
        return r.has_value() && r->value("why", "") == "wrong run";
    }, 2000));
    send(Json::object({{"role", "ghost"}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("fail");
        return r.has_value() && r->value("why", "") == "unknown role";
    }, 2000));
    send(Json::object({{"from", "U_Z"}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("fail");
        return r.has_value() && r->value("why", "") == "party not bound";
    }, 2000));
    send(Json::object({{"to", "U_X"}}));    // from == to -> "same party"
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("fail");
        return r.has_value() && r->value("why", "") == "same party";
    }, 2000));
    // the binding still holds the swapped map
    const Json_de b = packageBind();
    ASSERT_TRUE(b.is_object() && b.contains("bind") &&
                b["bind"].value("U_Y", "") == "cam" &&
                !b["bind"].contains("U_X"));
    ASSERT_TRUE(sv.isV2Running());
    // idempotent: the same rebind again still answers accept
    {
        std::lock_guard<std::mutex> lock(sv_fake::g_lock);
        sv_fake::server_sends.clear();
    }
    send(Json::object());
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("rebound");
        return r.has_value() && r->value("run", "") == "r_rebind";
    }, 2000));
    return true;
}


// ---- MP-0496 phase 5: the replacement unit late-joins the run

// unit U_Y PREPAREs the same run id while the fleet run is live
// elsewhere, then takes the late-join START (start_in_ms 0) straight to
// RUNNING - no schedule wait, no all-unit gate
bool test_late_join_unit ()
{
    std::cout << "Testing: replacement unit PREPAREs + late-join STARTs..."
              << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    {
        std::lock_guard<std::mutex> lock(sv_fake::g_lock);
        sv_fake::server_sends.clear();
    }
    sv.onOpControl("gcs1", Json::object({
        {"a", "prepare"}, {"op", "shell_fleet"}, {"oh", "oh_shell"},
        {"run", "r_rebind"},
        {"bind", Json::object({{"U_TEST", "solo"}, {"U_Y", "cam"}})},
        {"pkg", PKG_FLEET_CAM_TEXT},
        {"hash", svSha256Hex(PKG_FLEET_CAM_TEXT)}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("ready");
        return r.has_value() && r->value("run", "") == "r_rebind";
    }, 3000));
    sv.onOpControl("gcs1", Json::object({
        {"a", "start"}, {"run", "r_rebind"}, {"start_in_ms", 0},
        {"start", Json::object({{"cam", "m1"}})}}));
    ASSERT_TRUE(poll([&sv]() { return sv.isV2Running(); }, 3000));
    return true;
}


// ---- MP-0492 phase 6: two-phase live amend on a RUNNING run

// PREPARE + START the amend package, then {a:"amend"} stages the merge
// of the dormant m2 and {a:"commit"} swaps it in - the run never leaves
// RUNNING, a wrong commit hash refuses, and the persisted package file
// carries the amended body afterwards
bool test_amend_stage_and_commit ()
{
    std::cout << "Testing: amend stages, commit swaps a live run..."
              << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    {
        std::lock_guard<std::mutex> lock(sv_fake::g_lock);
        sv_fake::server_sends.clear();
    }
    sv.onOpControl("gcs1", Json::object({
        {"a", "prepare"}, {"op", "shell_amend"}, {"oh", "oh_shell"},
        {"run", "r_amend"},
        {"bind", Json::object({{"U_TEST", "solo"}})},
        {"pkg", PKG_AMEND_BASE},
        {"hash", svSha256Hex(PKG_AMEND_BASE)}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("ready");
        return r.has_value() && r->value("run", "") == "r_amend";
    }, 3000));
    sv.onOpControl("gcs1", Json::object({
        {"a", "start"}, {"run", "r_amend"}, {"start_in_ms", 0}}));
    ASSERT_TRUE(poll([&sv]() { return sv.isV2Running(); }, 3000));
    ASSERT_TRUE(poll([]() { return findInvoke("scan").has_value(); }, 3000));

    // refusal arms: a wrong run id and pkg bytes that do not match the
    // declared hash both fail before anything stages
    sv.onOpControl("gcs1", Json::object({
        {"a", "amend"}, {"run", "r_other"}, {"oh", "oh_shell"},
        {"base", svSha256Hex(PKG_AMEND_BASE)},
        {"pkg", PKG_AMEND_CAND},
        {"hash", svSha256Hex(PKG_AMEND_CAND)}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("fail");
        return r.has_value() && r->value("why", "") == "wrong run";
    }, 3000));
    sv.onOpControl("gcs1", Json::object({
        {"a", "amend"}, {"run", "r_amend"}, {"oh", "oh_shell"},
        {"base", svSha256Hex(PKG_AMEND_BASE)},
        {"pkg", PKG_AMEND_CAND}, {"hash", "sha256:deadbeef"}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("fail");
        return r.has_value() &&
               r->value("why", "") == "package hash mismatch";
    }, 3000));
    ASSERT_TRUE(sv.isV2Running());

    // amend: the candidate passes every check and stages the merge
    sv.onOpControl("gcs1", Json::object({
        {"a", "amend"}, {"run", "r_amend"}, {"oh", "oh_shell"},
        {"base", svSha256Hex(PKG_AMEND_BASE)},
        {"pkg", PKG_AMEND_CAND},
        {"hash", svSha256Hex(PKG_AMEND_CAND)}}));
    std::string staged_hash;
    ASSERT_TRUE(poll([&]()
    {
        const std::optional<Json_de> r = findOpReply("amended");
        if (!r.has_value() || r->value("run", "") != "r_amend")
            return false;
        staged_hash = r->value("hash", "");
        return !staged_hash.empty();
    }, 3000));
    // staging changed nothing - still RUNNING on the base package
    ASSERT_TRUE(sv.isV2Running());
    ASSERT_TRUE(!fileContains(g_dir / "de_package.json", "915000000"));

    // a commit with a foreign hash refuses; the run is untouched
    sv.onOpControl("gcs1", Json::object({
        {"a", "commit"}, {"run", "r_amend"}, {"hash", "sha256:bad"}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("fail");
        return r.has_value() && r->value("why", "") == "stale amend hash";
    }, 3000));
    ASSERT_TRUE(sv.isV2Running());

    // the matching commit lands the swap
    sv.onOpControl("gcs1", Json::object({
        {"a", "commit"}, {"run", "r_amend"}, {"hash", staged_hash}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("committed");
        return r.has_value() && r->value("run", "") == "r_amend";
    }, 3000));
    ASSERT_TRUE(sv.isV2Running());
    // the persisted package is the merged doc - m2 carries the new freq
    ASSERT_TRUE(poll([]()
    {
        return fileContains(g_dir / "de_package.json", "915000000");
    }, 3000));

    // the package hash moved - a replay of the same amend now fails the
    // base check, proving the swap (not just the reply) landed
    sv.onOpControl("gcs1", Json::object({
        {"a", "amend"}, {"run", "r_amend"}, {"oh", "oh_shell"},
        {"base", svSha256Hex(PKG_AMEND_BASE)},
        {"pkg", PKG_AMEND_CAND},
        {"hash", svSha256Hex(PKG_AMEND_CAND)}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("fail");
        return r.has_value() &&
               r->value("why", "") == "base hash mismatch";
    }, 3000));
    ASSERT_TRUE(sv.isV2Running());
    return true;
}


// amending the ACTIVE mission refuses at the eligibility check - m1 is
// running, so a candidate that touches it fails and stages nothing
bool test_amend_active_mission_refused ()
{
    std::cout << "Testing: amend of the active mission refuses..."
              << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    {
        std::lock_guard<std::mutex> lock(sv_fake::g_lock);
        sv_fake::server_sends.clear();
    }
    // ask STATUS for the live package hash - the commit moved it to the
    // merged doc's hash, which is not any wire hash we sent
    sv.onOpControl("gcs1", Json::object({{"a", "status"}}));
    std::string cur_hash;
    ASSERT_TRUE(poll([&]()
    {
        const std::optional<Json_de> r = findOpReply("status");
        if (!r.has_value() || r->value("run", "") != "r_amend")
            return false;
        cur_hash = r->value("hash", "");
        return !cur_hash.empty() && cur_hash != svSha256Hex(PKG_AMEND_BASE);
    }, 3000));
    // m1's scan step timeout 10 -> 20: the diff touches the active lane
    std::string cand = PKG_AMEND_CAND;
    const std::size_t p = cand.find("\"id\": \"scan\"");
    ASSERT_TRUE(p != std::string::npos);
    const std::size_t t = cand.find("\"timeout\": 10", p);
    ASSERT_TRUE(t != std::string::npos);
    cand.replace(t, 13, "\"timeout\": 20");
    sv.onOpControl("gcs1", Json::object({
        {"a", "amend"}, {"run", "r_amend"}, {"oh", "oh_shell"},
        {"base", cur_hash},
        {"pkg", cand}, {"hash", svSha256Hex(cand)}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("fail");
        return r.has_value() &&
               r->value("why", "").find("active or on the stack") !=
                   std::string::npos;
    }, 3000));
    ASSERT_TRUE(sv.isV2Running());
    return true;
}


// ---- MP-0492 phase 8: amend refusals on a flight run

// PREPARE + START the flight package through the fake nav adapter,
// preempt "main" with "alert" so main sits on the preemption stack,
// then prove: an amend touching the stacked mission refuses, a dormant
// "parked" amend stages, and the staged commit dies with the abort
bool test_flight_amend_stack_and_stale_commit ()
{
    std::cout << "Testing: flight amend - stacked mission refuses, "
                 "staged amend dies on abort..." << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    {
        std::lock_guard<std::mutex> lock(sv_fake::g_lock);
        sv_fake::server_sends.clear();
        sv_fake::module_sends.clear();
        sv_fake::bus_sends.clear();
    }
    // a flight package needs the nav adapter hello + an ArduPilot FC
    de::CAndruavUnitMe::getInstance().getUnitInfo().autopilot = 3;
    sv.onNavStatus(Json::object({{"e", "hello"}, {"v2", true}}));

    sv.onOpControl("gcs1", Json::object({
        {"a", "prepare"}, {"op", "shell_flight"}, {"oh", "oh_flight"},
        {"run", "r_flight"},
        {"bind", Json::object({{"U_TEST", "solo"}})},
        {"pkg", PKG_AMEND_FLIGHT},
        {"hash", svSha256Hex(PKG_AMEND_FLIGHT)}}));
    ASSERT_TRUE(poll([]()
    {
        const auto m = findNavAction("load");
        return m.has_value() && m->cmd.contains("id");
    }, 3000));
    {
        const auto m = findNavAction("load");
        sv.onNavStatus(Json::object({{"e", "result"},
                                     {"id", m->cmd["id"]}, {"ok", true}}));
    }
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("ready");
        return r.has_value() && r->value("run", "") == "r_flight";
    }, 3000));

    // the FC must report armed before a flight START
    sv.onNavStatus(Json::object({{"e", "mode"}, {"armed", true},
                                 {"flying", false}, {"mode", 4}}));
    sv.onOpControl("gcs1", Json::object({
        {"a", "start"}, {"run", "r_flight"}, {"start_in_ms", 0}}));
    // the pre-start FC check, then the activation goto + current report
    ASSERT_TRUE(poll([]()
    {
        const auto m = findNavAction("check");
        return m.has_value() && m->cmd.contains("id");
    }, 3000));
    {
        const auto m = findNavAction("check");
        sv.onNavStatus(Json::object({{"e", "result"},
                                     {"id", m->cmd["id"]}, {"ok", true}}));
    }
    ASSERT_TRUE(poll([]()
    {
        const auto m = findNavAction("goto");
        return m.has_value() && m->cmd.contains("id");
    }, 3000));
    {
        const auto m = findNavAction("goto");
        sv.onNavStatus(Json::object({{"e", "result"},
                                     {"id", m->cmd["id"]}, {"ok", true}}));
        sv.onNavStatus(Json::object({{"e", "current"}, {"seq", 2}}));
    }
    ASSERT_TRUE(poll([&sv]() { return sv.isV2Running(); }, 3000));

    // "alert" (priority 5) preempts "main" - main parks on the stack
    sv.onSupervisorAction("gcs1", Json::object(
        {{"a", "activate"}, {"mission", "alert"}}));
    ASSERT_TRUE(poll([]()
    {
        // alert's goto is the latest one (package seq 9)
        const auto m = findNavAction("goto");
        return m.has_value() && m->cmd.value("seq", -1) == 9;
    }, 3000));
    {
        const auto m = findNavAction("goto");
        sv.onNavStatus(Json::object({{"e", "result"},
                                     {"id", m->cmd["id"]}, {"ok", true}}));
    }

    // an amend touching the STACKED mission refuses - "main" sits on
    // the preemption stack under alert (its end_state is the first
    // "hold" in the doc)
    const std::string hold = "\"end_state\": \"hold\"";
    std::string cand_main = PKG_AMEND_FLIGHT;
    const std::size_t mp = cand_main.find(hold);
    ASSERT_TRUE(mp != std::string::npos);
    cand_main.replace(mp, hold.size(), "\"end_state\": \"rtl\"");
    sv.onOpControl("gcs1", Json::object({
        {"a", "amend"}, {"run", "r_flight"}, {"oh", "oh_flight"},
        {"base", svSha256Hex(PKG_AMEND_FLIGHT)},
        {"pkg", cand_main}, {"hash", svSha256Hex(cand_main)}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("fail");
        return r.has_value() &&
               r->value("why", "").find("active or on the stack") !=
                   std::string::npos;
    }, 3000));

    // the dormant "parked" mission amends fine - stage it, then abort:
    // the staged commit must die with the run (its last "hold" is
    // parked's end_state)
    std::string cand_parked = PKG_AMEND_FLIGHT;
    const std::size_t pp = cand_parked.rfind(hold);
    ASSERT_TRUE(pp != std::string::npos);
    cand_parked.replace(pp, hold.size(), "\"end_state\": \"rtl\"");
    sv.onOpControl("gcs1", Json::object({
        {"a", "amend"}, {"run", "r_flight"}, {"oh", "oh_flight"},
        {"base", svSha256Hex(PKG_AMEND_FLIGHT)},
        {"pkg", cand_parked}, {"hash", svSha256Hex(cand_parked)}}));
    std::string staged_hash;
    ASSERT_TRUE(poll([&]()
    {
        const std::optional<Json_de> r = findOpReply("amended");
        if (!r.has_value() || r->value("run", "") != "r_flight")
            return false;
        staged_hash = r->value("hash", "");
        return !staged_hash.empty();
    }, 3000));

    sv.onOpControl("gcs1", Json::object(
        {{"a", "abort"}, {"run", "r_flight"}, {"why", "test"}}));
    ASSERT_TRUE(poll([&sv]() { return !sv.isV2Running(); }, 3000));

    // the staged amend died with the run - the commit refuses
    sv.onOpControl("gcs1", Json::object({
        {"a", "commit"}, {"run", "r_flight"}, {"hash", staged_hash}}));
    ASSERT_TRUE(poll([]()
    {
        const std::optional<Json_de> r = findOpReply("fail");
        return r.has_value() &&
               r->value("why", "") == "no staged amend";
    }, 3000));
    return true;
}


// MP-0522: params.surfaces rides the package into the instantiation
// ctx - self.world.surfaces.<name> carries the polygon verbatim and
// surface_contains resolves it through the real builtin
bool test_surface_params_reach_world ()
{
    std::cout << "Testing: params.surfaces reaches self.world.surfaces..."
              << std::endl;
    CSupervisor& sv = CSupervisor::getInstance();
    sv.onPackageUpload(Json::object({
        {"pkg", PKG_SURFACE_TEXT}, {"hash", svSha256Hex(PKG_SURFACE_TEXT)}}));
    ASSERT_TRUE(poll([&sv]() { return sv.isV2(); }, 2000));

    CSvInstCtx inst_ctx;
    inst_ctx.owner = &sv;
    const Json_de self = inst_ctx.svInstSelfJson();
    ASSERT_TRUE(self.is_object());
    const Json_de surfaces = self["world"]["surfaces"];
    ASSERT_TRUE(surfaces.is_object());
    ASSERT_TRUE(surfaces.contains("island_land"));
    ASSERT_TRUE(surfaces["island_land"].is_array());
    ASSERT_TRUE(surfaces["island_land"].size() == 4);

    Json_de ctx = Json_de::object();
    ctx["self"] = self;
    const de::expr::ExprParseResult pr_in = de::expr::parse(
        "surface_contains('island_land', [30.0005, 31.0005])");
    ASSERT_TRUE(pr_in.ok);
    const de::expr::ExprResult inside = de::expr::eval(pr_in.ast, ctx);
    ASSERT_TRUE(inside.ok && inside.value.is_boolean() &&
                inside.value.get<bool>());
    const de::expr::ExprParseResult pr_out = de::expr::parse(
        "surface_contains('island_land', [30.01, 31.01])");
    ASSERT_TRUE(pr_out.ok);
    const de::expr::ExprResult outside = de::expr::eval(pr_out.ast, ctx);
    ASSERT_TRUE(outside.ok && outside.value.is_boolean() &&
                !outside.value.get<bool>());
    const de::expr::ExprParseResult pr_missing = de::expr::parse(
        "surface_contains('no_such', [30.0005, 31.0005])");
    ASSERT_TRUE(pr_missing.ok);
    const de::expr::ExprResult missing = de::expr::eval(pr_missing.ast, ctx);
    ASSERT_TRUE(missing.ok && missing.value.is_null());
    return true;
}


static void setupEnv ()
{
    sv_fake::reset();
    sv_fake::config = Json::object({
        {"de_package_file", (g_dir / "de_package.json").string()},
        {"de_run_file",     (g_dir / "de_run.json").string()},
        {"de_journal_dir",  (g_dir / "journal").string() + "/"}});

    // a copter unit - matches the package's vehicle.type
    de::CAndruavUnitMe::getInstance().getUnitInfo().vehicle_type = 2;
    de::CAndruavUnitMe::getInstance().getUnitInfo().party_id = "U_TEST";

    // the sdr module advertises scan + report so do-steps dispatch as
    // capability INVOKEs to module de_sdr
    sv_fake::cap_owner["sdr"] = "de_sdr";
    sv_fake::cap_adverts["sdr"] = Json::object(
        {{"actions", Json::object({{"scan",   Json::object({{"timeout_s", 10}})},
                                   {"report", Json::object()}})}});
}


int main (int argc, char** argv)
{
    const char* dir_env = std::getenv("SV_SHELL_DIR");
    g_dir = (dir_env != nullptr && dir_env[0] != '\0')
          ? std::filesystem::path(dir_env)
          : std::filesystem::temp_directory_path() /
                ("sv_shell_run_" + std::to_string(::getpid()));
    const char* phase_env = std::getenv("SV_SHELL_PHASE");
    const std::string phase = phase_env != nullptr ? phase_env : "1";

    if (phase == "1")
    {
        std::error_code ec;
        std::filesystem::remove_all(g_dir, ec);
        std::filesystem::create_directories(g_dir);
        setupEnv();
        CSupervisor::getInstance().init();

        test_idle_greeting_status();
        test_package_load_ready();
        test_start_running();
        // let the tick persist the run mid-gate, then die like a crash:
        // no uninit, no cleanup - phase 2 resumes from the files
        if (!poll([]() { return fileContains(g_dir / "de_run.json",
                                             "RUNNING"); }, 3000))
        {
            ++g_failed;
            std::cerr << "ASSERTION FAILED: de_run.json not written"
                      << std::endl;
        }
        if (g_failed != 0)
        {
            std::cout << "sv-shell: phase 1 failed" << std::endl;
            CSupervisor::getInstance().uninit();
            return 1;
        }
        std::cout << "sv-shell: phase 1 done - re-exec for resume"
                  << std::endl;
        ::setenv("SV_SHELL_DIR", g_dir.string().c_str(), 1);
        ::setenv("SV_SHELL_PHASE", "2", 1);
        ::execv("/proc/self/exe", argv);
        std::cerr << "exec failed" << std::endl;
        return 1;
    }

    // phase 3 - MP-0508 autopilot gate in a fresh process and dir, so no
    // run file from phase 2 restores a package before the tests
    if (phase == "3")
    {
        g_dir = std::filesystem::temp_directory_path() /
                ("sv_shell_ap_" + std::to_string(::getpid()));
        std::error_code ec;
        std::filesystem::remove_all(g_dir, ec);
        std::filesystem::create_directories(g_dir);
        setupEnv();
        CSupervisor::getInstance().init();

        test_px4_package_refused();
        test_prepare_px4_refused();
        test_ardupilot_autopilots_load();
        test_static_skips_autopilot();

        CSupervisor::getInstance().uninit();
        std::filesystem::remove_all(g_dir, ec);

        std::cout << "sv-shell phase3: "
                  << (g_failed == 0 ? "all passed" : "FAILURES")
                  << " (" << g_failed << " failed)" << std::endl;
        if (g_failed != 0) return 1;
        // MP-0496 phase 4 - the 1094 rebind on a bound unit
        ::setenv("SV_SHELL_PHASE", "4", 1);
        ::execv("/proc/self/exe", argv);
        std::cerr << "exec failed" << std::endl;
        return 1;
    }

    // phase 4 - MP-0496: a 1094 rebind inside a RUNNING operation, in a
    // fresh process and dir (same shape as phase 3)
    if (phase == "4")
    {
        g_dir = std::filesystem::temp_directory_path() /
                ("sv_shell_rebind_" + std::to_string(::getpid()));
        std::error_code ec;
        std::filesystem::remove_all(g_dir, ec);
        std::filesystem::create_directories(g_dir);
        setupEnv();
        CSupervisor::getInstance().init();

        test_rebind_swaps_binding();
        test_rebind_refusals_and_retry();

        CSupervisor::getInstance().uninit();
        std::filesystem::remove_all(g_dir, ec);

        std::cout << "sv-shell phase4: "
                  << (g_failed == 0 ? "all passed" : "FAILURES")
                  << " (" << g_failed << " failed)" << std::endl;
        if (g_failed != 0) return 1;
        // MP-0496 phase 5 - the replacement unit late-joins the run
        ::setenv("SV_SHELL_PHASE", "5", 1);
        ::execv("/proc/self/exe", argv);
        std::cerr << "exec failed" << std::endl;
        return 1;
    }

    // phase 5 - MP-0496: the new unit PREPAREs the live run id, then the
    // late-join START (start_in_ms 0) takes it straight to RUNNING
    if (phase == "5")
    {
        g_dir = std::filesystem::temp_directory_path() /
                ("sv_shell_join_" + std::to_string(::getpid()));
        std::error_code ec;
        std::filesystem::remove_all(g_dir, ec);
        std::filesystem::create_directories(g_dir);
        setupEnv();
        // this process is unit U_Y - the party the phase-4 rebind
        // swapped in for U_X
        de::CAndruavUnitMe::getInstance().getUnitInfo().party_id = "U_Y";
        CSupervisor::getInstance().init();

        test_late_join_unit();

        CSupervisor::getInstance().uninit();
        std::filesystem::remove_all(g_dir, ec);

        std::cout << "sv-shell phase5: "
                  << (g_failed == 0 ? "all passed" : "FAILURES")
                  << " (" << g_failed << " failed)" << std::endl;
        if (g_failed != 0) return 1;
        // MP-0492 phase 6 - the two-phase live amend on a RUNNING run
        ::setenv("SV_SHELL_PHASE", "6", 1);
        ::execv("/proc/self/exe", argv);
        std::cerr << "exec failed" << std::endl;
        return 1;
    }

    // phase 6 - MP-0492: amend stages the merge, commit swaps the
    // package under a live run, refusals leave everything untouched
    if (phase == "6")
    {
        g_dir = std::filesystem::temp_directory_path() /
                ("sv_shell_amend_" + std::to_string(::getpid()));
        std::error_code ec;
        std::filesystem::remove_all(g_dir, ec);
        std::filesystem::create_directories(g_dir);
        setupEnv();
        CSupervisor::getInstance().init();

        test_amend_stage_and_commit();
        test_amend_active_mission_refused();

        CSupervisor::getInstance().uninit();

        std::cout << "sv-shell phase6: "
                  << (g_failed == 0 ? "all passed" : "FAILURES")
                  << " (" << g_failed << " failed)" << std::endl;
        if (g_failed != 0)
        {
            std::filesystem::remove_all(g_dir, ec);
            return 1;
        }
        // phase 7 - a de_comm restart restores the AMENDED package and
        // the still-running run (the run file's pkg_hash must match the
        // committed package hash or readRunFile refuses it)
        ::setenv("SV_SHELL_DIR", g_dir.string().c_str(), 1);
        ::setenv("SV_SHELL_PHASE", "7", 1);
        ::execv("/proc/self/exe", argv);
        std::cerr << "exec failed" << std::endl;
        return 1;
    }

    // phase 7 - MP-0492: boot restore after the amend commit
    if (phase == "7")
    {
        setupEnv();
        CSupervisor::getInstance().init();

        CSupervisor& sv = CSupervisor::getInstance();
        ASSERT_TRUE(sv.isV2());
        ASSERT_TRUE(poll([&sv]() { return sv.isV2Running(); }, 3000));
        // the persisted package is the merged doc - the amended m2 body
        // survived the restart, and the run file matched its hash
        ASSERT_TRUE(fileContains(g_dir / "de_package.json", "915000000"));
        {
            std::lock_guard<std::mutex> lock(sv_fake::g_lock);
            ASSERT_TRUE(sv_fake::errors.empty());
        }

        CSupervisor::getInstance().uninit();
        std::error_code ec;
        std::filesystem::remove_all(g_dir, ec);

        std::cout << "sv-shell phase7: "
                  << (g_failed == 0 ? "all passed" : "FAILURES")
                  << " (" << g_failed << " failed)" << std::endl;
        if (g_failed != 0) return 1;
        // phase 8 - MP-0492: amend refusals on a flight run
        ::setenv("SV_SHELL_PHASE", "8", 1);
        ::execv("/proc/self/exe", argv);
        std::cerr << "exec failed" << std::endl;
        return 1;
    }

    // phase 8 - MP-0492: amend refusals on a flight run (stacked
    // mission refused, dormant amend staged, commit dies on abort)
    if (phase == "8")
    {
        g_dir = std::filesystem::temp_directory_path() /
                ("sv_shell_amend_flight_" + std::to_string(::getpid()));
        std::error_code ec;
        std::filesystem::remove_all(g_dir, ec);
        std::filesystem::create_directories(g_dir);
        setupEnv();
        CSupervisor::getInstance().init();

        test_flight_amend_stack_and_stale_commit();

        CSupervisor::getInstance().uninit();
        std::filesystem::remove_all(g_dir, ec);

        std::cout << "sv-shell phase8: "
                  << (g_failed == 0 ? "all passed" : "FAILURES")
                  << " (" << g_failed << " failed)" << std::endl;
        if (g_failed != 0) return 1;
        // phase 9 - MP-0522: params.surfaces into self.world.surfaces
        ::setenv("SV_SHELL_PHASE", "9", 1);
        ::execv("/proc/self/exe", argv);
        std::cerr << "exec failed" << std::endl;
        return 1;
    }

    // phase 9 - MP-0522: a package's params.surfaces reaches the
    // instantiation ctx and surface_contains resolves it
    if (phase == "9")
    {
        g_dir = std::filesystem::temp_directory_path() /
                ("sv_shell_surface_" + std::to_string(::getpid()));
        std::error_code ec;
        std::filesystem::remove_all(g_dir, ec);
        std::filesystem::create_directories(g_dir);
        setupEnv();
        CSupervisor::getInstance().init();

        test_surface_params_reach_world();

        CSupervisor::getInstance().uninit();
        std::filesystem::remove_all(g_dir, ec);

        std::cout << "sv-shell phase9: "
                  << (g_failed == 0 ? "all passed" : "FAILURES")
                  << " (" << g_failed << " failed)" << std::endl;
        return g_failed == 0 ? 0 : 1;
    }

    // phase 2 - fresh process: the package + run files are on disk
    setupEnv();
    CSupervisor::getInstance().init();

    test_crash_resume();
    test_gate_release();
    test_stop();

    if (g_failed != 0)
    {
        CSupervisor::getInstance().uninit();
        std::error_code ec;
        std::filesystem::remove_all(g_dir, ec);
        std::cout << "sv-shell: FAILURES (" << g_failed << " failed)"
                  << std::endl;
        return 1;
    }
    // phase 3 - the MP-0508 autopilot gate
    ::setenv("SV_SHELL_PHASE", "3", 1);
    ::execv("/proc/self/exe", argv);
    std::cerr << "exec failed" << std::endl;
    return 1;
}
