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


static bool fileContains (const std::filesystem::path& p, const std::string& needle)
{
    std::ifstream f(p, std::ios::binary);
    if (!f) return false;
    const std::string text((std::istreambuf_iterator<char>(f)),
                           std::istreambuf_iterator<char>());
    return text.find(needle) != std::string::npos;
}


static std::filesystem::path g_dir;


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

    // phase 2 - fresh process: the package + run files are on disk
    setupEnv();
    CSupervisor::getInstance().init();

    test_crash_resume();
    test_gate_release();
    test_stop();

    CSupervisor::getInstance().uninit();
    std::error_code ec;
    std::filesystem::remove_all(g_dir, ec);

    std::cout << "sv-shell: " << (g_failed == 0 ? "all passed" : "FAILURES")
              << " (" << g_failed << " failed)" << std::endl;
    return g_failed == 0 ? 0 : 1;
}
