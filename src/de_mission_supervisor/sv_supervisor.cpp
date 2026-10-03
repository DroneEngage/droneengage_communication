/**
 * @file sv_supervisor.cpp
 * @brief CSupervisor - mission-supervisor IO shell (TASK-P2-03/05).
 */

#include <cmath>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <random>
#include <tuple>

#include <plog/Log.h>

#include "sv_supervisor.hpp"
#include "sv_package_io.hpp"
#include "sv_package_model.hpp"
#include "sv_action_bridge.hpp"
#include "sv_action_dispatch.hpp"
#include "sv_op_control.hpp"

#include "../de_broker/de_capability_registry.hpp"

#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_databus/sync_fire_events.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../de_common/helpers/colors.hpp"
#include "../de_broker/de_modules_manager.hpp"
#include "../comm_server/andruav_facade.hpp"
#include "../comm_server/andruav_comm_server_manager.hpp"
#include "../comm_server/andruav_parser.hpp"
#include "../comm_server/andruav_unit.hpp"

#include <fcntl.h>
#include <unistd.h>
#include "../de_general_mission_planner/mission_file.hpp"
#include "../de_general_mission_planner/mission_manager_base.hpp"

using namespace de::mission_supervisor;


// nav adapter load deadline (P2-03 step 8)
constexpr int64_t SV_LOAD_TIMEOUT_MS = 30000;
// journal page cap for 1088 (~4 KB of lines)
constexpr std::size_t SV_JOURNAL_PAGE_BYTES = 4000;
constexpr std::size_t SV_JOURNAL_MAX_LINES = 4096;

// sender module key the supervisor stamps on its intermodule messages -
// no real module registers under it, so it never suppresses forwarding.
constexpr const char* SV_MODULE_KEY = "de_comm_sv";

// P2-11: re-sync stage deadlines + run-file write pacing
constexpr int64_t SV_RESYNC_HELLO_MS = 30000;   // de_mavlink hello wait
constexpr int64_t SV_RESYNC_CHECK_MS = 35000;   // adapter check deadline (30) + slack
constexpr int64_t SV_RESYNC_FC_MS    = 10000;   // mode/current collection
constexpr int64_t SV_PERSIST_MIN_MS  = 200;     // max 5 run-file writes/s

// P2-12: journal file rotation, fsync pacing, page throttle, status pacing
constexpr std::size_t SV_JOURNAL_KEEP_FILES = 20;
constexpr int64_t     SV_JOURNAL_FSYNC_MS = 1000;
constexpr int64_t     SV_JOURNAL_REQ_MIN_MS = 200;
constexpr int64_t     SV_STATUS_MIN_MS = 200;      // max 5 status/s
constexpr int64_t     SV_STATUS_HEARTBEAT_MS = 5000;

// P4A-07 (CLOCK.md T2): a 3-ping burst right after the server connects
// and every 2 min keeps the fleet offset fresh; inside a burst the
// pings are spaced so their pongs land within the same tick window
constexpr int64_t     SV_PING_BURST_MS     = 120000;
constexpr int64_t     SV_PING_BURST_GAP_MS = 250;
constexpr int         SV_PING_BURST_N      = 3;
// P4A-07: roster change-sends are capped at 5/s (the periodic send runs
// at sv_roster_hz); the CLOCK line is journaled every 60 s while running
constexpr int64_t     SV_ROSTER_CHANGE_MS  = 200;
constexpr int64_t     SV_CLOCK_LOG_MS      = 60000;
// P4A-08 W8: the world-model append log is compacted once it holds more
// than twice the live records (and at least this many lines)
constexpr size_t      SV_WM_LOG_COMPACT_MIN = 4096;

// P4A-04: format bus journal fields as "k=v k=v" (compact single line)
static std::string svBusFieldsLine (const Json_de& f)
{
    std::string out;
    for (auto it = f.begin(); it != f.end(); ++it)
    {
        if (!out.empty()) out += ' ';
        out += it.key() + "=";
        if (it.value().is_string())
            out += it.value().get<std::string>();
        else
            out += it.value().dump();
    }
    return out;
}


// P4A-05: the kernel boot id (read once - it never changes within a
// boot) - the bus persists it with the pending table so a de_comm
// restart resumes retries while a reboot drops them as UNDELIVERED
static std::string svBootId ()
{
    static const std::string cached = [] ()
    {
        // P4F-03 harness hook: a test points DE_BOOT_ID_FILE at a file it
        // rewrites to simulate a reboot without rebooting the machine
        const char* path = ::getenv("DE_BOOT_ID_FILE");
        std::ifstream f((path != nullptr && path[0] != '\0')
                        ? path : "/proc/sys/kernel/random/boot_id");
        std::string id;
        std::getline(f, id);
        return id;
    }();
    return cached;
}


// P2-12: classify a journal line into the spec's KIND vocabulary
static const char* svJournalKind (const std::string& l)
{
    const auto has = [&l](const char* s) { return l.find(s) != std::string::npos; };
    const auto pre = [&l](const char* s) { return l.rfind(s, 0) == 0; };
    // P4A-04/05: the 1090 bus writes its own KINDs verbatim
    if (pre("BUS_OUT"))     return "BUS_OUT";
    if (pre("BUS_IN"))      return "BUS_IN";
    if (pre("BUS_DROP"))    return "BUS_DROP";
    if (pre("BUS_GAP"))     return "BUS_GAP";
    if (pre("BUS_RETRY"))   return "BUS_RETRY";
    if (pre("BUS_ERR"))     return "BUS_ERR";
    if (pre("BUS_BLOCKED")) return "BUS_BLOCKED";
    if (pre("DELIVERED"))   return "DELIVERED";
    if (pre("UNDELIVERED")) return "UNDELIVERED";
    if (pre("NO_RECIPIENTS")) return "NO_RECIPIENTS";
    // P4A-07: clock quality + roster peer-state lines (CLOCK.md T4, X5)
    if (pre("CLOCK"))                                     return "CLOCK";
    if (pre("ROSTER"))                                    return "ROSTER";
    // P4A-11: the phase tracker + operation end
    if (pre("PHASE"))                                     return "PHASE";
    if (pre("OP_END"))                                    return "OP_END";
    if (pre("FAULT"))                                     return "FAULT";
    if (pre("action ") || pre("ACTION") || has(" action_id=")) return "ACTION";
    if (pre("emit "))                                     return "EMIT";
    if (has("gate") && has("timed out"))                  return "GATE_TIMEOUT";
    if (has("gate") && has("released"))                   return "GATE_RELEASE";
    if (pre("handler "))                                  return "HANDLER";
    if (pre("guided"))                                    return "GUIDED";
    if (pre("resync") || has(" restored as ") || has("resync:")) return "RESYNC";
    if (pre("paused"))                                    return "PAUSE";
    if (pre("resumed") || pre("resume ") || pre("resuming ")) return "RESUME";
    if (has("preempt"))                                   return "PREEMPT";
    if (pre("trigger"))                                   return "TRIGGER";
    if (has("suppress"))                                  return "SUPPRESS";
    if (pre("branch"))                                    return "BRANCH";
    if (has(" mode ") && (has("unexpected") || has("fc "))) return "MODE";
    if (pre("activating mission") || pre("activation") ||
        (pre("mission ") && has(" active (")))            return "ACTIVATE";
    if (pre("missed rows"))                               return "RESYNC";
    if (pre("run ") || has(" completed") || has(" started")
        || has(" stopped"))                               return "RUN";
    if (pre("event "))                                    return "EVENT_IN";
    if (pre("error") || pre("BUG") || has(" rejected")
        || has(" failed"))                                return "ERROR";
    return "NOTE";
}


namespace
{
// P3-03: the dispatch planner's registry view over the de_comm registry
// singleton - CSupervisor is the only file that knows both types, so the
// registry and the dispatch layer stay decoupled (and the dispatch unit
// test substitutes its own fake)
class SvCapRegistryView final : public ISvCapRegistryView
{
    public:
        bool hasAction (const std::string& ns, const std::string& act) const override
        { return de::comm::CCapabilityRegistry::getInstance().hasAction(ns, act); }
        std::string ownerModule (const std::string& ns) const override
        { return de::comm::CCapabilityRegistry::getInstance().ownerModule(ns); }
        Json_de advertOf (const std::string& ns) const override
        { return de::comm::CCapabilityRegistry::getInstance().advertOf(ns); }
};
} // namespace


std::vector<std::string> CSvGatePeers::partiesOfRole (
    const std::string& role) const
{
    std::set<std::string> out;
    if (party_roles != nullptr && !party_roles->empty())
    {
        // the deploy binding: a bound-but-never-heard peer still counts
        for (const auto& kv : *party_roles)
            if (kv.second == role) out.insert(kv.first);
    }
    else
    {
        // no binding: the roster's known peers (any state) + this unit
        if (roster != nullptr)
            for (const std::string& p : roster->parties(role))
                out.insert(p);
        const std::string self_role =
            (core != nullptr && core->hasPackage())
            ? core->package().role : "";
        if (!self_party_id.empty() && self_role == role)
            out.insert(self_party_id);
    }
    return std::vector<std::string>(out.begin(), out.end());
}


// ---------------------------------------------------------------- init

void CSupervisor::init ()
{
    const Json_de& jsonConfig = de::CConfigFile::getInstance().GetConfigJSON();
    if (validateField(jsonConfig, "de_package_file", Json_de::value_t::string))
    {
        m_package_file_path = jsonConfig["de_package_file"].get<std::string>();
        m_package_file_guard.setPath(m_package_file_path);
    }
    else
    {
        // default: de_package.json next to the de_plan_file
        const std::filesystem::path plan_path =
            std::filesystem::absolute(de::mission::CMissionFile::getInstance().getMissionFilePath());
        m_package_file_path = (plan_path.parent_path() / "de_package.json").string();
    }

    std::cout << _INFO_CONSOLE_TEXT << "Package file: " << _LOG_CONSOLE_BOLD_TEXT
              << m_package_file_path << _NORMAL_CONSOLE_TEXT_ << std::endl;

    // P2-11: the run-state file sits next to the package file by default
    if (validateField(jsonConfig, "de_run_file", Json_de::value_t::string))
    {
        m_run_file_path = jsonConfig["de_run_file"].get<std::string>();
    }
    else
    {
        m_run_file_path = (std::filesystem::path(m_package_file_path)
                                     .parent_path() / "de_run.json").string();
    }
    std::cout << _INFO_CONSOLE_TEXT << "Run file: " << _LOG_CONSOLE_BOLD_TEXT
              << m_run_file_path << _NORMAL_CONSOLE_TEXT_ << std::endl;

    // P2-12: the append-only run journal lands one file per run here
    if (validateField(jsonConfig, "de_journal_dir", Json_de::value_t::string))
        m_journal_dir = jsonConfig["de_journal_dir"].get<std::string>();
    else
        m_journal_dir = "./journal/";
    {
        std::error_code ec;
        std::filesystem::create_directories(m_journal_dir, ec);
    }
    std::cout << _INFO_CONSOLE_TEXT << "Journal dir: " << _LOG_CONSOLE_BOLD_TEXT
              << m_journal_dir << _NORMAL_CONSOLE_TEXT_ << std::endl;

    // P4A-04: event bus hooks. The bus knows no de_comm types - every
    // side effect crosses these callbacks (context/journal run under
    // m_lock via the callbacks themselves; deliver() only queues -
    // drainBus() feeds the lanes after the caller's lock is released)
    m_bus.send_msg = [this] (const Json_de& msg)
    {
        // P4A-05: bus traffic rides its own sender thread (acks first,
        // then events) so a stalled socket never blocks the caller; the
        // rest of de_comm keeps the direct path. If global TASK-07
        // lands, this becomes a "critical" enqueue there instead.
        m_bus_send_queue.push(msg.value("mt", 0) ==
                             TYPE_AndruavMessage_DE_EVENT_ACK
                         ? bus::EvSendPrio::ACK : bus::EvSendPrio::EVENT,
                         msg);
    };
    m_bus.notify = [this] (const std::string& text)
    {
        errorToGcs(text, NOTIFICATION_TYPE_WARNING);
    };
    m_bus.boot_id = [] () { return svBootId(); };
    // P4F-02: the fact store stamps the same id - a restored evidence
    // block with a different boot marks its facts age_unknown
    m_core.setBootId(svBootId());
    m_bus.deliver = [this] (const bus::SvEvEnvelope& e)
    {
        m_bus_pending.push(e);
    };
    m_bus.journal = [this] (const std::string& kind, const Json_de& f)
    {
        journalAppend(kind + " " + svBusFieldsLine(f));
    };
    m_bus.context = [this] ()
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        return busContextLocked();
    };
    // F5: the seq is on disk before the envelope leaves (publish runs
    // with m_lock held; persistRunFileNow re-locks recursively)
    m_bus.persist_seq = [this] ()
    {
        persistRunFileNow();
    };
    // P4A-07: the envelope "t" is fleet ms while synced (tq >= 1), 0
    // otherwise (CLOCK.md T4); publish runs under m_lock like context()
    m_bus.now_fleet_ms = [this] ()
    {
        const int64_t n = nowMs();
        return m_clock.clockQuality(n) >= 1 ? m_clock.nowFleet(n) : 0;
    };
    // P4F-03: sticky dedupe consults the held-fact index (and the
    // world-model detection store - a capped-away id stays a duplicate
    // through its tombstone) instead of only the 30-min id cache
    m_bus.fact_known = [this] (const std::string& id)
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        return m_facts.known(id) || m_world_model.hasDetection(id);
    };
    // P4A-07: the roster is a recipients source - it contributes the
    // non-lost peers it knows and keeps LOST parties out of pending
    // sets until they are back
    m_bus.addRecipients(&m_roster);

    // P4A-10: the gate-peers view both cond evaluators share (deploy
    // binding + roster + self) and the arrive_at accel allowance
    m_gate_peers.party_roles   = &m_op_party_roles;
    m_gate_peers.roster = &m_roster;
    m_gate_peers.core   = &m_core;
    m_core.setGatePeers(&m_gate_peers);
    if (jsonConfig.contains("sv_accel_s") &&
        jsonConfig["sv_accel_s"].is_number())
        m_core.setAccelS(jsonConfig["sv_accel_s"].get<double>());

    // P2-08: always run paged (per-segment FC uploads on activate)
    m_force_paged = jsonConfig.contains("sv_force_paged") &&
                    jsonConfig["sv_force_paged"].is_boolean() &&
                    jsonConfig["sv_force_paged"].get<bool>();
    if (m_force_paged)
        std::cout << _INFO_CONSOLE_TEXT << "Supervisor: sv_force_paged - "
                  << "paged mission mode" << _NORMAL_CONSOLE_TEXT_ << std::endl;

    // P2-10: handler thresholds - comm_lost needs sv_comm_lost_s seconds
    // offline; battery_low needs sv_battery_low_pct percent for 5 s
    if (jsonConfig.contains("sv_comm_lost_s") &&
        jsonConfig["sv_comm_lost_s"].is_number())
        m_core.setCommLostS(jsonConfig["sv_comm_lost_s"].get<int>());
    if (jsonConfig.contains("sv_battery_low_pct") &&
        jsonConfig["sv_battery_low_pct"].is_number())
        m_core.setBatteryLowPct(jsonConfig["sv_battery_low_pct"].get<int>());

    // P4A-07: roster rate (drives the send period AND the 3/hz stale
    // threshold) + the lost timeout
    if (jsonConfig.contains("sv_roster_hz") &&
        jsonConfig["sv_roster_hz"].is_number())
        m_cfg_roster_rate_hz = jsonConfig["sv_roster_hz"].get<double>();
    if (jsonConfig.contains("sv_peer_lost_s") &&
        jsonConfig["sv_peer_lost_s"].is_number())
        m_cfg_peer_lost_ms =
            (int64_t) (jsonConfig["sv_peer_lost_s"].get<double>() * 1000);
    m_roster.setRates(m_cfg_roster_rate_hz, m_cfg_peer_lost_ms);
    // the bus's "heard again after silence" fallback must outlast a
    // roster period with margin (4 periods), never below its 12 s default
    if (m_cfg_roster_rate_hz > 0.0)
        m_bus.setBackSilenceMs(std::max<int64_t>(
            bus::CEvDelivery::EV_BACK_SILENCE_MS,
            (int64_t) (4000.0 / m_cfg_roster_rate_hz)));
    // first sync burst right away (a 9007 ts push also kicks one);
    // when the server is offline the pings simply never leave
    m_ping_next_burst = nowMs();

    loadPackageFileAtBoot();

    // P4A-05: the bus sender thread - drains the priority queue into
    // API_sendCMD; exits only once the queue is stopped AND empty
    m_bus_send_queue.reset();                // unlatch a previous stop()
    m_bus_send_thread = std::thread([this] ()
    {
        Json_de msg;
        while (m_bus_send_queue.pop(msg))
        {
            // the age is stamped as the copy leaves (same steady clock
            // as the bus); an event that expired while queued is dropped
            if (!bus::evStampAge(msg, nowMs())) continue;
            de::andruav_servers::CAndruavCommServerManager::getInstance()
                .API_sendCMD(
                    msg.value("tg", std::string(ANDRUAV_PROTOCOL_SENDER_ALL)),
                    msg.value("mt", 0),
                    msg.contains("ms") ? msg["ms"] : Json_de::object());
        }
    });

    m_tick_exit = false;
    m_tick_thread = std::thread([this]()
    {
        while (!m_tick_exit.load())
        {
            // P4A-10: an armed time gate wakes the tick at ~20 ms inside
            // its last 1.5 s so the release lands near the deadline
            int sleep_ms = 100;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                const int64_t n = nowMs();
                int64_t rel = m_core.holdReleaseMonoMs();
                const int64_t srel = m_sensor_lane.nextTimeReleaseMs();
                if (srel >= 0 && (rel < 0 || srel < rel)) rel = srel;
                if (rel >= 0 && rel - n <= 1500) sleep_ms = 20;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
            onTick();
        }
    });
    m_initialized = true;
}


void CSupervisor::uninit ()
{
    m_tick_exit = true;
    if (m_tick_thread.joinable()) m_tick_thread.join();
    // discard what is left: a stalled socket must not hang shutdown; the
    // run file's pending table resumes the retries after a restart
    m_bus_send_queue.stop(true);
    if (m_bus_send_thread.joinable()) m_bus_send_thread.join();
    m_initialized = false;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (m_journal_fd >= 0)
        {
            ::fsync(m_journal_fd);
            ::close(m_journal_fd);
            m_journal_fd = -1;
            m_journal_path.clear();
        }
    }
}


void CSupervisor::loadPackageFileAtBoot ()
{
    std::ifstream f(m_package_file_path);
    if (!f.is_open()) return;

    std::string text((std::istreambuf_iterator<char>(f)),
                     std::istreambuf_iterator<char>());
    f.close();

    auto move_aside = [&](const char* why)
    {
        PLOG(plog::error) << "CSupervisor: bad package file " << m_package_file_path
                          << " (" << why << ")";
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "CSupervisor: bad package file "
                  << m_package_file_path << " (" << why << ")" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        std::error_code ec;
        std::filesystem::rename(m_package_file_path, m_package_file_path + ".bad", ec);
    };

    try
    {
        const Json_de stored = Json_de::parse(text);
        const std::string pkg_text = stored.value("pkg", "");
        const std::string hash = stored.value("hash", "");
        if (pkg_text.empty() || hash != svSha256Hex(pkg_text))
        {
            move_aside("hash mismatch");
            return;
        }
        SvPackage pkg = svPackageFromJson(Json_de::parse(pkg_text));
        pkg.hash = hash;

        // P2-11: read the run file BEFORE the READY transition's persist
        // wipes it - a live run file arms the re-sync state machine below
        Json_de saved_run;
        std::string run_why;
        const bool have_run = readRunFile(hash, saved_run, run_why);

        // READY without NavLoad - the FC keeps its mission across reboots
        // (the run file re-syncs through check + FC state next). Paged:
        // the loaded segment is unknown after a reboot - stay paged with
        // no segment so the next activation goes through upload_start.
        std::vector<SvCommand> cmds;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            if (m_force_paged)
            {
                m_paged = true;
                m_loaded_segment = SvLoadedSegment();
                m_core.setPagedUploads(true);
            }
            cmds = m_core.onPackageLoaded(pkg);
            bindSensorLane();
            // P4A-04: fresh bus for the package; a live run file's
            // bus_seq survives so a reboot never reuses sequence numbers
            m_bus.resetAll();
            m_roster.clear();           // P4A-07: peers die with it
            wmResetLocked();            // P4A-08: the model (+ its log) too
            factsResetLocked();         // P4F-03: coverage + sync too
            // P4A-09: a PREPARE binding persisted with the package file
            // restores too - the unit is READY-for-run again and a GCS
            // restart's STATUS sees it
            if (stored.contains("bind") && stored["bind"].is_object())
            {
                for (auto it = stored["bind"].begin();
                     it != stored["bind"].end(); ++it)
                    if (it.value().is_string())
                        m_op_party_roles[it.key()] = it.value().get<std::string>();
                m_op_run_id   = stored.value("op_run", "");
                m_op_bound = !m_op_party_roles.empty() && !m_op_run_id.empty();
                if (m_op_bound)
                {
                    std::set<std::string> parties;
                    for (const auto& kv : m_op_party_roles) parties.insert(kv.first);
                    parties.insert(
                        de::CAndruavUnitMe::getInstance()
                            .getUnitInfo().party_id);
                    m_roster.setBinding(parties);
                }
            }
            if (have_run && saved_run.is_object())
            {
                m_bus.setBusSeq(saved_run.value("bus_seq", (int64_t) 0));
                // receiver side: per-source ordering + recent ids
                if (saved_run.contains("bus"))
                    m_bus.restoreState(saved_run["bus"]);
                // P4A-08: the detection/decision sets survive a reboot -
                // the recomputed table converges to the same digest. A
                // finalized/older run file may carry a "wm" snapshot; the
                // live sets ride the append log next to the run file.
                if (saved_run.contains("wm"))
                    m_world_model.restoreJson(saved_run["wm"]);
                wmReplayLogLocked(saved_run.value("run", std::string()));
                // P4F-03: the fact coverage + non-detection replay copies
                // survive; detection envelopes rebuild from the restored
                // world-model records after onRestoreRun (below)
                if (saved_run.contains("facts") &&
                    saved_run["facts"].is_object())
                    m_facts.restoreState(saved_run["facts"]);
            }
        }
        journalAppend(std::string("boot: v2 package restored - READY (no FC upload)") +
                      (m_paged ? " [paged: no segment]" : ""));
        execCommands(cmds);

        if (!have_run)
        {
            journalAppend("no run to restore: " + run_why);
        }
        else if (saved_run.value("st", "") == "FAULT")
        {
            // a FAULTed run restores without any FC contact - the table
            // resolves FAULTED before looking at the FC state
            std::vector<SvCommand> rc;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                rc = m_core.onRestoreRun(saved_run, "", false, false, -1,
                                         "", nowMs());
            }
            execCommands(rc);
            restoreSensorLane(saved_run);   // its on_exit runs on FAULT
        }
        else
        {
            bootResync(saved_run);
        }
    }
    catch (const std::exception& e)
    {
        move_aside(e.what());
    }
}


// ---------------------------------------------------------------- engine

bool CSupervisor::isV2 () const
{
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    return m_core.hasPackage() || m_load_pending.active;
}

bool CSupervisor::isV2Running () const
{
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    return m_core.engineState() == SvEngineState::RUNNING ||
           m_core.engineState() == SvEngineState::PAUSED;
}

bool CSupervisor::isV2Loading () const
{
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    return m_load_pending.active;
}


// ---------------------------------------------------------------- inputs

void CSupervisor::onPackageUpload (const Json_de& cmd)
{
    // field + hash checks
    if (!validateField(cmd, "pkg", Json_de::value_t::string) ||
        !validateField(cmd, "hash", Json_de::value_t::string) ||
        cmd["hash"].get<std::string>().rfind("sha256:", 0) != 0)
    {
        errorToGcs("bad DE_Package_Upload: 'pkg' and 'hash' (sha256:<hex>) are required");
        return;
    }
    const std::string pkg_text = cmd["pkg"].get<std::string>();
    const std::string hash = cmd["hash"].get<std::string>();

    if (svSha256Hex(pkg_text) != hash)
    {
        errorToGcs("package hash mismatch");
        return;
    }

    // parse into the P2-02 model
    SvPackage pkg;
    try
    {
        pkg = svPackageFromJson(Json_de::parse(pkg_text));
    }
    catch (const std::exception& e)
    {
        errorToGcs(std::string("bad package: ") + e.what());
        return;
    }
    pkg.hash = hash;

    // vehicle-class check
    const std::string cls = vehicleClassNow();
    if (cls.empty())
    {
        errorToGcs("vehicle type not known yet, retry");
        return;
    }
    if (cls != pkg.vehicle_type)
    {
        errorToGcs("package is for " + pkg.vehicle_type + ", this unit is " + cls);
        return;
    }

    // P4A-09: a plain upload is not an operation deploy - drop any
    // leftover 1094 binding so it cannot outlive the package it named
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        opResetLocked();
    }
    loadPackageValidated(pkg, pkg_text, hash);
}


std::string CSupervisor::vehicleClassNow () const
{
    const int vt = de::CAndruavUnitMe::getInstance().getUnitInfo().vehicle_type;
    std::string cls = svVehicleClassName(vt);
    // SU-02: UNKNOWN (or a de_comm-only "control_unit" before de_mavlink
    // reports the real VT) maps to "static" only while no de_mavlink is
    // registered - on a real drone it may simply not be up yet
    if (cls.empty() && (vt == 0 /*VEHICLE_TYPE_UNKNOWN*/ ||
            vt == de::ANDRUAV_UNIT_TYPE::CONTROL_UNIT) &&
        !de::comm::CUavosModulesManager::getInstance()
                .hasAliveModuleOfClass(MODULE_CLASS_FCB))
        cls = "static";
    return cls;
}


void CSupervisor::packageLoadFail (const std::string& text)
{
    std::string sender, run;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (m_op_prepare.active)
        {
            sender = m_op_prepare.sender;
            run    = m_op_prepare.run_id;
            m_op_prepare = decltype(m_op_prepare){};
        }
    }
    if (!sender.empty())
        opReply(sender, svOpReplyFail(run, text));
    errorToGcs(text);
}


void CSupervisor::loadPackageValidated (SvPackage& pkg, const std::string& pkg_text,
                                        const std::string& hash)
{
    // SU-02: a package with FC segments needs the nav adapter; a
    // sensor-only one never sends an FC command
    const bool needs_fcb = pkg.hasFlightMissions();

    // nav adapter support (de_mavlink e:"hello") - flight missions only;
    // a sensor-only package loads without de_mavlink entirely
    if (needs_fcb && !m_nav_hello_seen)
    {
        packageLoadFail("de_mavlink does not support v2 packages (update de_mavlink)");
        return;
    }

    // engine gate: no upload while a run or a previous load is in flight
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const SvEngineState st = m_core.engineState();
        if (st == SvEngineState::RUNNING || st == SvEngineState::PAUSED)
        {
            packageLoadFail("stop the current run first");
            return;
        }
        if (m_load_pending.active)
        {
            packageLoadFail("a v2 package load is already in progress");
            return;
        }
    }

    // requirements: warning only at upload time (modules can connect later);
    // "start" re-checks and refuses.
    for (const std::string& ns : missingCapabilities(pkg))
    {
        journalAppend("warning: missing capability: " + ns);
        errorToGcs("missing capability: " + ns, NOTIFICATION_TYPE_WARNING);
    }

    // persist atomically before the FC write. A failed load puts back the
    // previous package's file (the core keeps that package READY) or
    // deletes it when there was none.
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_package_file_guard.begin(m_core.hasPackage());
    }
    persistPackage(pkg_text, hash);
    {
        // P2-11: a new package replaces the run context - an armed boot
        // re-sync is stale now
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_resync.active = false;
    }

    // P2-08: sv_force_paged skips the full-layout attempt entirely -
    // the start mission's segment goes up rebased to FC seq 1
    if (m_force_paged)
    {
        const SvMission* start_m = svPagedStartMission(pkg);
        if (start_m == nullptr)
        {
            rollbackPackageFile();
            packageLoadFail("sv_force_paged: package has no FC segments");
            return;
        }
        journalAppend("sv_force_paged - paged load of mission " + start_m->id);
        sendSegmentLoad(pkg, *start_m, pkg_text, hash);
        return;
    }

    // SU-02: no FC segments - never contact the nav adapter: READY
    // without a load result, without de_mavlink
    if (!needs_fcb)
    {
        std::vector<SvCommand> cmds;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            cmds = m_core.onPackageLoaded(pkg);
            m_package_file_guard.commit();
            bindSensorLane();
            m_bus.resetAll();       // P4A-04: fresh bus for a new package
            m_roster.clear();           // P4A-07: peers die with it
            wmResetLocked();            // P4A-08: the model (+ its log) too
            factsResetLocked();         // P4F-03: coverage + sync too
        }
        // engine switched to v2: v1 event/servo commands can never fire
        de::mission::CMissionManagerBase::getInstance().clearModuleMissionItems();
        journalAppend("package READY - engine v2 (static: no FC upload)");
        execCommands(cmds);
        opPrepareDone(true, "");        // P4A-09: READY replies now
        return;
    }

    // NavLoad -> de_mavlink nav adapter (full layout; an ack:4 result =
    // MAV_MISSION_NO_SPACE retries paged, P2-08)
    const int nav_id = ++m_io_nav_counter;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_load_pending = {true, nav_id, nowMs() + SV_LOAD_TIMEOUT_MS,
                          pkg, pkg_text, hash, false, SvLoadedSegment()};
    }

    sendNavAction({{"a", "load"}, {"id", nav_id}, {"hash", hash},
                   {"items", fcItemsJson(pkg, 1, (int) pkg.fc_items.size())}});
    journalAppend("package upload accepted - nav load id=" + std::to_string(nav_id) +
                  " hash=" + hash);
}


void CSupervisor::sendSegmentLoad (const SvPackage& pkg, const SvMission& mission,
                                   const std::string& pkg_text, const std::string& hash)
{
    const int nav_id = ++m_io_nav_counter;
    const SvLoadedSegment seg = svSegmentFor(mission);
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_load_pending = {true, nav_id, nowMs() + SV_LOAD_TIMEOUT_MS,
                          pkg, pkg_text, hash, true, seg};
    }
    sendNavAction({{"a", "load"}, {"id", nav_id}, {"hash", hash},
                   {"items", fcItemsJson(pkg, mission.seg_start, mission.seg_end)}});
    journalAppend("package upload accepted - nav load id=" + std::to_string(nav_id) +
                  " hash=" + hash + " paged segment " + mission.id +
                  " seqs " + std::to_string(mission.seg_start) + "-" +
                  std::to_string(mission.seg_end));
}


Json_de CSupervisor::fcItemsJson (const SvPackage& pkg, const int first_seq,
                                  const int last_seq) const
{
    Json_de items = Json_de::array();
    for (int s = first_seq; s <= last_seq && s <= (int) pkg.fc_items.size(); ++s)
    {
        const SvFcItem& it = pkg.fc_items[s - 1];
        items.push_back({{"c", it.command},
                         {"ft", it.frame},
                         {"mv", Json_de::array({it.params[0], it.params[1], it.params[2], it.params[3],
                                                it.params[4], it.params[5], it.params[6]})}});
    }
    return items;
}


void CSupervisor::onSupervisorAction (const std::string& sender, const Json_de& cmd)
{
    const std::string a = cmd.value("a", "");
    const int64_t now = nowMs();
    std::vector<SvCommand> cmds;

    // P2-12: a GCS that just connected gets a status push with its first
    // action so the panel populates without waiting for the heartbeat
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!sender.empty() && m_gcs_seen.insert(sender).second)
            m_status_dirty = true;
    }

    if (a == "start")
    {
        if (!isV2())
        {
            errorToGcs("no v2 package loaded");
            return;
        }
        // P4A-09: a fleet (de.package/2.2) package binds and starts only
        // through DE_OP_CONTROL - a plain 1086 start has no run binding,
        // no coordinated t_start and no READY gating, so it is refused
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            if (m_core.hasPackage() && m_core.package().has_fleet)
            {
                errorToGcs("fleet package: start via DE_OP_CONTROL (1094)");
                return;
            }
        }
        // optional: begin the run with this mission instead of op.start
        const std::string first_mission =
            (cmd.contains("mission") && cmd["mission"].is_string())
                ? cmd["mission"].get<std::string>() : std::string();
        // P4A-04/09: a fleet operation's run id is chosen by the GCS and
        // broadcast with START so every unit shares it (a local start
        // without "run" still generates one)
        const std::string run_id =
            (cmd.contains("run") && cmd["run"].is_string())
                ? cmd["run"].get<std::string>() : std::string();
        if (!first_mission.empty())
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            if (m_core.package().missions.count(first_mission) == 0)
            {
                errorToGcs("start rejected: unknown mission '" + first_mission + "'");
                return;
            }
        }
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            const SvEngineState st = m_core.engineState();
            if (st != SvEngineState::READY &&
                st != SvEngineState::COMPLETED &&
                st != SvEngineState::STOPPED)
            {
                errorToGcs("start rejected: engine is " +
                           std::string(svEngineStateName(st)));
                return;
            }
            if (m_load_pending.active)
            {
                errorToGcs("a v2 package load is in progress");
                return;
            }
            // P2-11: a boot re-sync owns the restored run until it decides;
            // a fresh start now would fork a second run over it
            if (m_resync.active)
            {
                errorToGcs("start rejected: run re-sync in progress");
                return;
            }
        }
        {
            std::vector<std::string> missing;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                missing = missingCapabilities(m_core.package());
            }
            if (!missing.empty())
            {
                errorToGcs("missing capability: " + missing.front());
                return;
            }
        }
        // D7: the supervisor never arms; it refuses to start unarmed.
        // SU-02: the arming gate and the FC read-back apply to flight
        // missions only - a sensor-only run has no FC at all, and an
        // explicit sensor first mission arms nothing either (a later
        // flight trigger re-checks armed in the core)
        bool needs_fcb = false;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            const SvPackage& pkg = m_core.package();
            needs_fcb = pkg.hasFlightMissions();
            if (needs_fcb && !first_mission.empty())
            {
                const auto it = pkg.missions.find(first_mission);
                if (it != pkg.missions.end() && it->second.is_sensor)
                    needs_fcb = false;
            }
            if (needs_fcb && !m_last_armed)
            {
                errorToGcs("arm the vehicle first");
                return;
            }
            if (m_start_check.active)
            {
                errorToGcs("start already in progress (checking the FC mission)");
                return;
            }
        }
        if (!needs_fcb)
        {
            startRunNow(sender, first_mission, run_id);
            return;
        }
        // the FC must still hold the package: read it back first. Paged
        // with no known segment (boot restore) - the first activation
        // uploads its segment anyway, nothing to compare.
        Json_de items;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            const SvPackage& pkg = m_core.package();
            if (!m_paged)
                items = fcItemsJson(pkg, 1, (int) pkg.fc_items.size());
            else if (m_loaded_segment.valid)
                items = fcItemsJson(pkg, m_loaded_segment.start, m_loaded_segment.end);
        }
        if (items.is_null())
        {
            startRunNow(sender, first_mission, run_id);
            return;
        }
        const int nav_id = ++m_io_nav_counter;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            m_start_check = {true, nav_id, now + SV_RESYNC_CHECK_MS, sender,
                             first_mission, run_id};
        }
        journalAppend("start: checking the FC mission against the package (nav id=" +
                      std::to_string(nav_id) + ")");
        sendNavAction({{"a", "check"}, {"id", nav_id},
                       {"hash", m_core.package().hash}, {"items", items}});
        return;
    }
    else if (a == "stop")
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        cmds = m_core.onStop();
    }
    else if (a == "pause")
    {
        // P2-10: {a:"pause", hold:true} also sends NavMode LOITER -
        // the only path that ever asks the FC to hold on a pause
        const bool hold = cmd.contains("hold") && cmd["hold"].is_boolean() &&
                          cmd["hold"].get<bool>();
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        cmds = m_core.onPause(hold);
    }
    else if (a == "resume")
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        cmds = m_core.onResume(now);
    }
    else if (a == "activate")
    {
        if (!cmd.contains("mission") || !cmd["mission"].is_string())
        {
            errorToGcs("activate needs 'mission'");
            return;
        }
        const std::string act_mid = cmd["mission"].get<std::string>();
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (m_resync.active)
        {
            errorToGcs("activate rejected: run re-sync in progress");
            return;
        }
        // SU-02: a sensor activate bypasses the nav engine gate - the
        // lane keeps running through a navigation pause
        bool routed = false;
        if (m_core.hasPackage() &&
            (m_core.engineState() == SvEngineState::RUNNING ||
             m_core.engineState() == SvEngineState::PAUSED))
        {
            const auto it = m_core.package().missions.find(act_mid);
            if (it != m_core.package().missions.end() && it->second.is_sensor)
            {
                cmds = m_sensor_lane.onActivate(it->second, "manual",
                                                Json_de::object(), now);
                if (!cmds.empty()) m_persist_dirty = true;
                routed = true;
            }
        }
        if (!routed)
            cmds = m_core.onActivateMission(act_mid, now);
    }
    else if (a == "fire")
    {
        if (!cmd.contains("event") || !cmd["event"].is_string())
        {
            errorToGcs("fire needs 'event'");
            return;
        }
        const Json_de payload = (cmd.contains("payload") && cmd["payload"].is_object())
                              ? cmd["payload"] : Json_de::object();
        onExternalEvent(cmd["event"].get<std::string>(), payload, "gcs");
        return;
    }
    else if (a == "guided")
    {
        // P2-09: {a:"guided", k, lat, lng, alt, r, max_s}
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        cmds = m_core.onGuidedRequest(cmd, "operator", now);
    }
    else if (a == "guided_end")
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        cmds = m_core.onGuidedEndRequest();
    }
    else if (a == "clear")
    {
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            cmds = m_core.onPackageUnloaded();
            resetSensorLane();
            m_bus.resetAll();           // P4A-04: fleet state dies with it
            m_roster.clear();           // P4A-07: peers die with it
            wmResetLocked();            // P4A-08: the model (+ its log) too
            factsResetLocked();         // P4F-03: coverage + sync too
            opResetLocked();            // P4A-09: the binding/sched too
        }
        // don't drop the persisted package if the unload was rejected -
        // a RUNNING engine still owns it and expects it back after reboot.
        const bool rejected = std::any_of(cmds.begin(), cmds.end(),
            [](const SvCommand& c) { return c.kind == SvCmdKind::ERROR_CMD; });
        if (!rejected)
        {
            deletePackageFile();
            deleteRunFile();          // P2-11: clear kills the run too
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            m_resync.active = false;
        }
    }
    else if (a == "status")
    {
        sendStatus();
        return;
    }
    else if (a == "plan")
    {
        sendPlan(sender, cmd.value("mission", ""));
        return;
    }
    else if (a == "journal")
    {
        // P2-12: at most one journal page per 200 ms so 1088 traffic
        // never starves telemetry - later requests are deferred to
        // the tick, not dropped
        const int64_t from =
            cmd.contains("from") && cmd["from"].is_number()
                ? cmd["from"].get<int64_t>() : 0;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            const int64_t gap = now - m_journal_last_send_ms;
            if (gap < SV_JOURNAL_REQ_MIN_MS)
            {
                m_journal_req.pending = true;
                m_journal_req.target = sender;
                m_journal_req.from = from;
                m_journal_req.due_ms = now + (SV_JOURNAL_REQ_MIN_MS - gap);
                return;
            }
            m_journal_last_send_ms = now;
        }
        sendJournalPage(sender, from);
        return;
    }
    else
    {
        errorToGcs("unknown supervisor action '" + a + "'");
        return;
    }

    execCommands(cmds);
}


void CSupervisor::startRunNow (const std::string& sender, const std::string& mission,
                               const std::string& run_id)
{
    (void) sender;
    std::vector<SvCommand> cmds;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        // the world may have moved while the check ran
        const SvEngineState st = m_core.engineState();
        if (!m_core.hasPackage() ||
            (st != SvEngineState::READY && st != SvEngineState::COMPLETED &&
             st != SvEngineState::STOPPED))
        {
            errorToGcs("start rejected: engine is " + std::string(svEngineStateName(st)));
            return;
        }
        if (m_core.package().hasFlightMissions() && !m_last_armed)
        {
            errorToGcs("arm the vehicle first");
            return;
        }
        // P4A-04: a fleet run id is single-use - peers keep per-(src,
        // run) ordering, so restarting the same run would replay seq
        // numbers they already consumed
        if (!bus::evStartRunIdOk(m_core.package().has_fleet, run_id,
                                 m_core.runId()))
        {
            errorToGcs("start rejected: run id " + run_id +
                       " was already used - start a new run");
            return;
        }
        cmds = m_core.onStart(run_id.empty() ? makeRunId() : run_id,
                              nowMs(), mission);
        // SU-02: wake the sensor lane on the new run - it activates its
        // op.start missions; an explicit sensor first-mission surfaces
        // as a SENSOR_ACTIVATE command in the same batch
        if (m_core.engineState() == SvEngineState::RUNNING)
        {
            m_sensor_stopped = false;
            std::vector<SvCommand> sc =
                m_sensor_lane.onRunStart(m_core.runId(), nowMs());
            if (!sc.empty())
            {
                cmds.insert(cmds.end(), sc.begin(), sc.end());
                m_persist_dirty = true;
            }
            // P4A-04: a fresh run restarts this unit's per-run sequence
            // at 1 (receivers reset their src ordering on a run change);
            // then the pre-START buffer flushes - matching-run events
            // re-enter the full pipeline, the rest die as "other run"
            if (m_core.hasPackage() && m_core.package().has_fleet)
            {
                m_bus.setBusSeq(0);
                m_bus.syncContext();
                m_bus.onStart();
                // P4A-08: a new run id is a new world - the buffered
                // pre-START events re-enter below and seed it fresh
                wmResetLocked();
                factsResetLocked();         // P4F-03 too
                m_world_model_diverge_since.clear();
                m_world_model_diverged.clear();
                m_persist_dirty = true; // bus_seq in the next run write
            }
        }
    }
    execCommands(cmds);
    drainBus();     // buffered events the START released deliver here
}


// ---------------------------------------------------------- P4A-09
// DE_OP_CONTROL (1094) - the two-phase fleet deploy


void CSupervisor::onOpControl (const std::string& sender, const Json_de& cmd)
{
    if (!cmd.is_object()) return;
    const std::string a = cmd.value("a", "");
    if (a == "prepare")      opPrepare(sender, cmd);
    else if (a == "start")   opStart(sender, cmd);
    else if (a == "abort")   opAbort(sender, cmd);
    else if (a == "status")  opStatus(sender);
    else
        errorToGcs("unknown op-control action '" + a + "'");
}


void CSupervisor::opReply (const std::string& target, const Json_de& ms)
{
    de::andruav_servers::CAndruavCommServerManager::getInstance().API_sendCMD(
        target.empty() ? std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS) : target,
        TYPE_AndruavMessage_DE_OP_CONTROL, ms);
}


void CSupervisor::opResetLocked ()
{
    // caller holds m_lock - the deploy state belongs to the loaded
    // package; both die together (unload paths all pass here)
    m_op_prepare = decltype(m_op_prepare){};
    m_op_sched   = decltype(m_op_sched){};
    m_op_bound   = false;
    m_op_run_id.clear();
    m_op_party_roles.clear();
    m_roster.setBinding({});
}


void CSupervisor::opPrepareDone (const bool ok, const std::string& why)
{
    std::string sender, run, hash;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!m_op_prepare.active) return;
        sender = m_op_prepare.sender;
        run    = m_op_prepare.run_id;
        if (ok)
        {
            // P4F-03: parties dropped by the new binding owe their
            // pending events no more (captured before m_op_party_roles moves)
            const std::set<std::string> prev_bound =
                busContextLocked().bound_parties;
            m_op_bound = true;
            m_op_run_id   = run;
            m_op_party_roles  = m_op_prepare.party_roles;
            // P4A-09: scope the roster to the bound fleet - the set
            // includes ourselves so our own beacons stay counted
            std::set<std::string> parties;
            for (const auto& kv : m_op_party_roles) parties.insert(kv.first);
            parties.insert(
                de::CAndruavUnitMe::getInstance().getUnitInfo().party_id);
            m_roster.setBinding(parties);
            for (const std::string& p : prev_bound)
                if (!parties.count(p))
                {
                    m_bus.onPartyRemoved(p);
                    m_fact_sync.dropPeer(p);
                }
            hash = m_core.hasPackage() ? m_core.package().hash : "";
            m_status_dirty = true;
            journalAppend("PREPARE " + run + " - bound as " +
                          m_core.package().role + " (" +
                          std::to_string(m_op_party_roles.size()) +
                          " units), READY");
        }
        else
        {
            journalAppend("PREPARE " + run + " failed: " + why);
        }
        m_op_prepare = decltype(m_op_prepare){};
    }
    if (!sender.empty())
        opReply(sender, ok ? svOpReplyReady(run, hash)
                           : svOpReplyFail(run, why));
}


void CSupervisor::opPrepare (const std::string& sender, const Json_de& cmd)
{
    const SvOpPrepare p = svOpParsePrepare(cmd);
    if (!p.ok)
    {
        opReply(sender, svOpReplyFail("", p.why));
        return;
    }
    if (svSha256Hex(p.package_json) != p.package_hash)
    {
        opReply(sender, svOpReplyFail(p.run_id, "package hash mismatch"));
        return;
    }
    SvPackage pkg;
    try
    {
        pkg = svPackageFromJson(Json_de::parse(p.package_json));
    }
    catch (const std::exception& e)
    {
        // the deploy dialog renders exactly "bad package" as the
        // "unit software too old" hint - keep the wire reason short
        journalAppend(std::string("PREPARE ") + p.run_id +
                      " bad package: " + e.what());
        opReply(sender, svOpReplyFail(p.run_id, "bad package"));
        return;
    }
    pkg.hash = p.package_hash;

    const std::string our =
        de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;
    std::string why =
        svOpCheckPrepare(p, our, pkg.role, pkg.operation_hash, pkg.has_fleet);
    if (!why.empty())
    {
        opReply(sender, svOpReplyFail(p.run_id, why));
        return;
    }
    const std::string cls = vehicleClassNow();
    if (cls.empty())
    {
        opReply(sender, svOpReplyFail(p.run_id, "vehicle type not known yet, retry"));
        return;
    }
    if (cls != pkg.vehicle_type)
    {
        opReply(sender, svOpReplyFail(p.run_id,
            "package is for " + pkg.vehicle_type + ", this unit is " + cls));
        return;
    }

    // a fresh PREPARE supersedes whatever binding/schedule we held
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        opResetLocked();
        m_op_prepare.active = true;
        m_op_prepare.sender = sender;
        m_op_prepare.run_id    = p.run_id;
        m_op_prepare.party_roles   = p.party_roles;
    }
    journalAppend("PREPARE " + p.run_id + " op=" + p.operation_name + " role=" +
                  pkg.role + " - loading package");
    loadPackageValidated(pkg, p.package_json, p.package_hash);   // answers via opPrepareDone
}


void CSupervisor::opStart (const std::string& sender, const Json_de& cmd)
{
    const SvOpStart s = svOpParseStart(cmd);
    if (!s.ok)
    {
        opReply(sender, svOpReplyFail(s.run_id, s.why));
        return;
    }

    const int64_t now = nowMs();
    std::string mission;
    bool fire_now = false;
    Json_de check_ms;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!m_op_bound || !m_core.hasPackage() ||
            !m_core.package().has_fleet)
        {
            opReply(sender, svOpReplyFail(s.run_id, "not prepared"));
            return;
        }
        if (s.run_id != m_op_run_id)
        {
            opReply(sender, svOpReplyFail(s.run_id, "wrong run"));
            return;
        }
        const SvPackage& pkg = m_core.package();
        const SvEngineState st = m_core.engineState();
        if (st != SvEngineState::READY)
        {
            opReply(sender, svOpReplyFail(s.run_id,
                "engine is " + std::string(svEngineStateName(st))));
            return;
        }
        // A6: this role's mission from the START map; absent = the
        // package's op.start default
        mission = svOpStartMission(s, pkg.role);
        if (!mission.empty() && pkg.missions.count(mission) == 0)
        {
            opReply(sender, svOpReplyFail(s.run_id,
                "unknown mission '" + mission + "'"));
            return;
        }
        const std::vector<std::string> missing = missingCapabilities(pkg);
        if (!missing.empty())
        {
            opReply(sender, svOpReplyFail(s.run_id,
                "missing capability: " + missing.front()));
            return;
        }
        // SU-02: the arming gate applies to flight missions only - a
        // sensor-only run (or a sensor start mission) arms nothing
        bool needs_fcb = pkg.hasFlightMissions();
        if (needs_fcb && !mission.empty())
        {
            const auto it = pkg.missions.find(mission);
            if (it != pkg.missions.end() && it->second.is_sensor)
                needs_fcb = false;
        }
        if (needs_fcb && !m_last_armed)
        {
            opReply(sender, svOpReplyFail(s.run_id, "not armed"));
            return;
        }
        if (m_start_check.active || m_load_pending.active)
        {
            opReply(sender, svOpReplyFail(s.run_id, "busy"));
            return;
        }

        const SvOpStartDecision d =
            svOpScheduleStart(m_clock.clockQuality(now), m_clock.nowFleet(now), s);
        if (d.kind == SvOpStartKind::FAIL)
        {
            opReply(sender, svOpReplyFail(s.run_id, d.why));
            return;
        }
        const int64_t fire_fleet = (d.kind == SvOpStartKind::LATER &&
                                    s.has_start_fleet_ms && m_clock.clockQuality(now) >= 1)
                                   ? s.start_fleet_ms : 0;
        const int64_t fire_mono  = (fire_fleet == 0)
                                   ? now + d.wait_ms : 0;
        if (!d.why.empty())
            journalAppend("START " + s.run_id + ": " + d.why);

        if (needs_fcb)
        {
            // the FC must still hold the package before the schedule is
            // armed - the read-back runs now, the run fires at t_start.
            // Paged with no known segment (boot restore) uploads on
            // activation - nothing to compare, schedule at once.
            Json_de items;
            if (!m_paged)
                items = fcItemsJson(pkg, 1, (int) pkg.fc_items.size());
            else if (m_loaded_segment.valid)
                items = fcItemsJson(pkg, m_loaded_segment.start, m_loaded_segment.end);
            if (!items.is_null())
            {
                const int nav_id = ++m_io_nav_counter;
                m_start_check = {true, nav_id, now + SV_RESYNC_CHECK_MS,
                                 sender, mission, s.run_id,
                                 true, fire_fleet, fire_mono};
                journalAppend("fleet START " + s.run_id +
                              ": checking the FC mission against the package (nav id=" +
                              std::to_string(nav_id) + ")");
                check_ms = {{"a", "check"}, {"id", nav_id},
                            {"hash", pkg.hash}, {"items", items}};
            }
        }
        if (check_ms.is_null() && d.wait_ms <= 0) fire_now = true;
        else if (check_ms.is_null())
        {
            m_op_sched = {true, fire_fleet == 0, fire_fleet, fire_mono,
                          s.run_id, mission, sender};
            journalAppend("fleet START " + s.run_id + " scheduled" +
                          (fire_fleet > 0
                           ? " at fleet " + std::to_string(fire_fleet)
                           : " in " + std::to_string(d.wait_ms) + " ms"));
        }
    }
    if (!check_ms.is_null())
    {
        sendNavAction(check_ms);    // the module bus, never under m_lock
        return;
    }
    if (fire_now)
    {
        startRunNow(sender, mission, s.run_id);
        bool running = false;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            running = m_core.engineState() == SvEngineState::RUNNING;
        }
        opReply(sender, running ? svOpReplyStarted(s.run_id)
                                : svOpReplyFail(s.run_id, "start refused"));
    }
}


void CSupervisor::opAbort (const std::string& sender, const Json_de& cmd)
{
    const std::string run = cmd.value("run", "");
    const std::string why = cmd.value("why", "operator");
    std::vector<SvCommand> cmds;
    bool matched = false;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const std::string cur =
            !m_op_run_id.empty() ? m_op_run_id :
            (m_op_prepare.active ? m_op_prepare.run_id : m_op_sched.run_id);
        matched = (!m_op_bound && !m_op_prepare.active &&
                   !m_op_sched.active) ? false
                  : (run.empty() || run == cur ||
                     run == m_core.runId());
        if (matched)
        {
            journalAppend("ABORT " + cur + " (" + why + ")");
            // a pending PREPARE load / scheduled START die with the
            // abort; the engine state decides the rest
            m_op_prepare = decltype(m_op_prepare){};
            m_op_sched   = decltype(m_op_sched){};
            const SvEngineState st = m_core.engineState();
            if (st == SvEngineState::RUNNING || st == SvEngineState::PAUSED)
            {
                // the supervisor stops driving; the FC keeps its mission
                cmds = m_core.onStop();
            }
            // READY-or-idle: back to the loaded/no-run state
            m_op_bound = false;
            m_op_run_id.clear();
            m_op_party_roles.clear();
            m_roster.setBinding({});
            m_persist_dirty = true;
            m_status_dirty = true;
        }
    }
    if (matched)
        execCommands(cmds);
    // ABORT is idempotent: answer even when the run is already gone
    opReply(sender, Json_de{{"a", "aborted"}, {"run", run}, {"why", why}});
}


void CSupervisor::opStatus (const std::string& sender)
{
    Json_de r;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        // the live run id first (a started op), else the prepared one;
        // "" when this unit is in neither
        const std::string run = !m_core.runId().empty() ? m_core.runId()
                                : (m_op_bound ? m_op_run_id : std::string());
        r = svOpReplyStatus(run,
                svEngineStateName(m_core.engineState()),
                m_core.hasPackage() ? m_core.package().role : "",
                m_core.hasPackage() ? m_core.package().hash : "",
                m_last_armed);
    }
    opReply(sender, r);
}


void CSupervisor::onFcMissionChanged (const Json_de& ms)
{
    const std::string src = ms.value("src", "?");
    std::vector<SvCommand> cmds;
    bool unloaded = false;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (m_core.hasPackage())
        {
            const SvEngineState st = m_core.engineState();
            if (st == SvEngineState::RUNNING || st == SvEngineState::PAUSED)
            {
                // the FC flies a mission the package does not describe -
                // stop following it; FAULT sends no FC command (P2-10)
                cmds = m_core.onAdapterFault(
                    "FC mission replaced by another GCS (" + src +
                    ") - run stopped, the FC flies its new mission");
            }
            else
            {
                cmds = m_core.onPackageUnloaded();
                resetSensorLane();
                m_bus.resetAll();       // P4A-04: fleet state dies with it
                m_roster.clear();           // P4A-07: peers die with it
                wmResetLocked();            // P4A-08: the model (+ its log) too
            factsResetLocked();         // P4F-03: coverage + sync too
                opResetLocked();            // P4A-09: binding/sched too
                m_resync.active = false;
                unloaded = true;
            }
        }
        m_start_check.active = false;
    }
    if (unloaded)
    {
        deletePackageFile();
        deleteRunFile();
        journalAppend("FC mission replaced by another GCS (" + src +
                      ") - v2 package unloaded, engine v1");
    }
    // a v1 DE plan (module items tied to FC seqs) is stale as well
    if (ms.value("v1", false))
    {
        de::mission::CMissionManagerBase::getInstance().clearModuleMissionItems();
        journalAppend("FC mission replaced by another GCS - v1 module plan dropped");
    }
    execCommands(cmds);
}


void CSupervisor::onNavStatus (const Json_de& ms)
{
    const std::string e = ms.value("e", "");
    const int64_t now = nowMs();

    if (e == "fc_mission_changed")
    {
        onFcMissionChanged(ms);
        return;
    }

    if (e == "hello")
    {
        if (!m_nav_hello_seen)
        {
            m_nav_hello_seen = true;
            journalAppend("nav adapter hello (de_mavlink supports v2 packages)");
        }
        // P4A-10: the vehicle's default nav speed for arrive_at legs
        // whose leg_speed is null; null/absent = unknown (the row's
        // accel_s fallback applies)
        if (ms.contains("spd"))
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            m_core.setDefaultNavSpeed(ms["spd"].is_number()
                                      ? ms["spd"].get<double>() : 0.0);
        }
        resyncOnHello();   // P2-11: a waiting re-sync sends its check now
        return;
    }

    if (e == "result")
    {
        const int nav_id = ms.value("id", -1);
        const bool ok = ms.value("ok", false);
        const std::string err = ms.value("err", "");

        // pre-start FC mission check
        {
            bool hit = false;
            bool op_reply = false;
            int64_t sched_fleet = 0, sched_fire = 0;
            std::string who, first_mission, run_id;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                if (m_start_check.active && nav_id == m_start_check.nav_id)
                {
                    hit = true;
                    who = m_start_check.sender;
                    first_mission = m_start_check.mission;
                    run_id = m_start_check.run_id;
                    op_reply = m_start_check.op_reply;
                    sched_fleet = m_start_check.scheduled_fleet_ms;
                    sched_fire  = m_start_check.scheduled_fire_ms;
                    m_start_check.active = false;
                }
            }
            if (hit)
            {
                if (ok)
                {
                    journalAppend("start: FC mission matches the package");
                    if (sched_fleet > 0 || sched_fire > 0)
                    {
                        // P4A-09: the FC provably holds the package - arm
                        // the coordinated START; the tick fires it
                        {
                            std::lock_guard<std::recursive_mutex> lock(m_lock);
                            m_op_sched = {true, sched_fleet == 0,
                                          sched_fleet, sched_fire,
                                          run_id, first_mission, who};
                        }
                        journalAppend("fleet START " + run_id + " scheduled" +
                                      (sched_fleet > 0
                                       ? " at fleet " + std::to_string(sched_fleet)
                                       : " in " + std::to_string(
                                             sched_fire - now) + " ms"));
                    }
                    else
                    {
                        startRunNow(who, first_mission, run_id);
                    }
                }
                else if (err.find("mismatch") != std::string::npos)
                {
                    // the FC holds another mission (Mission Planner, ...)
                    errorToGcs("start refused: the FC mission is not the v2 package (" +
                               err + ") - package unloaded");
                    if (op_reply)
                        opReply(who, svOpReplyFail(run_id,
                            "FC mission is not the package"));
                    onFcMissionChanged({{"src", "start-check"}});
                }
                else
                {
                    errorToGcs("start refused: FC mission check failed (" + err + ")");
                    if (op_reply)
                        opReply(who, svOpReplyFail(run_id,
                            "FC mission check failed: " + err));
                }
                return;
            }
        }

        // P2-11: a resync check result owns its nav id before anything
        // else looks at it
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            if (m_resync.active && m_resync.stage == 2 &&
                nav_id == m_resync.check_nav_id)
            {
                resyncOnCheckResult(ok, err);   // re-locks internally
                return;
            }
        }

        // a pending package load owns its nav id range
        bool pending_hit = false;
        bool pending_paged = false;
        SvPackage pkg;
        std::string pkg_text, hash;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            pending_hit = m_load_pending.active && nav_id == m_load_pending.nav_id;
            if (pending_hit)
            {
                pkg = m_load_pending.package;
                pkg_text = m_load_pending.package_text;
                hash = m_load_pending.hash;
                pending_paged = m_load_pending.paged;
                if (ok && pending_paged)
                {
                    m_paged = true;
                    m_loaded_segment = m_load_pending.segment;
                    m_core.setPagedUploads(true);
                }
                else if (ok)
                {
                    m_paged = false;
                    m_loaded_segment = SvLoadedSegment();
                    m_core.setPagedUploads(false);
                }
                m_load_pending.active = false;
                // a load result re-establishes what the FC holds (verified
                // readback on ok, untouched FC on fail) - a leftover
                // upload_start pending flag from a lost result is dead
                m_upload_pending.active = false;
            }
        }
        if (pending_hit)
        {
            if (ok)
            {
                std::vector<SvCommand> cmds;
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    cmds = m_core.onPackageLoaded(pkg);
                    m_package_file_guard.commit();
                    bindSensorLane();
                    m_bus.resetAll();   // P4A-04: fresh bus for a new package
                    m_roster.clear();           // P4A-07: peers die with it
                    wmResetLocked();            // P4A-08: the model (+ its log) too
            factsResetLocked();         // P4F-03: coverage + sync too
                }
                // engine switched to v2: v1 event/servo commands can never fire
                de::mission::CMissionManagerBase::getInstance().clearModuleMissionItems();
                journalAppend(std::string("package READY - engine v2") +
                              (m_paged ? " (paged: loaded segment " +
                                         m_loaded_segment.mission + ")" : ""));
                execCommands(cmds);
                opPrepareDone(true, "");    // P4A-09: READY answers 1094
            }
            else if (!pending_paged && err.rfind("ack:4", 0) == 0)
            {
                // MAV_MISSION_NO_SPACE - the whole layout does not fit:
                // retry paged with the start mission's segment (P2-08)
                const SvMission* start_m = svPagedStartMission(pkg);
                if (start_m == nullptr)
                {
                    rollbackPackageFile();
                    journalAppend("nav load failed: ack:4 and package has no FC segments");
                    errorToGcs("FC mission load failed: " + err);
                    opPrepareDone(false, "FC mission load failed: " + err);
                    return;
                }
                journalAppend("full layout rejected (" + err +
                              ") - paged load of mission " + start_m->id);
                sendSegmentLoad(pkg, *start_m, pkg_text, hash);
            }
            else
            {
                rollbackPackageFile();
                journalAppend("nav load failed: " + err);
                errorToGcs("FC mission load failed: " + err);
                opPrepareDone(false, "FC mission load failed: " + err);
            }
            return;
        }

        // P2-08: an in-flight paged segment upload owns its nav id. On
        // success the new segment becomes m_loaded_segment; the core then gets the
        // result plus a synthetic current == activation target (the real
        // FC report may already have passed while the old segment offset
        // was still in force).
        bool upload_hit = false;
        int  upload_target = -1;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            if (m_upload_pending.active && nav_id == m_upload_pending.nav_id)
            {
                upload_hit = true;
                upload_target = m_upload_pending.target_package_seq;
                if (ok)
                {
                    m_loaded_segment = m_upload_pending.segment;
                    std::string t;
                    if (ms.contains("hold_ms"))   t += " hold_ms=" + ms["hold_ms"].dump();
                    if (ms.contains("upload_ms")) t += " upload_ms=" + ms["upload_ms"].dump();
                    if (ms.contains("start_ms"))  t += " start_ms=" + ms["start_ms"].dump();
                    journalAppend("segment " + m_loaded_segment.mission + " uploaded, seqs " +
                                  std::to_string(m_loaded_segment.start) + "-" +
                                  std::to_string(m_loaded_segment.end) + " (paged)" + t);
                }
                m_upload_pending.active = false;
            }
        }
        if (upload_hit)
        {
            std::vector<SvCommand> cmds;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                cmds = m_core.onNavResult(nav_id, ok, err, now);
                if (ok && upload_target >= 1)
                {
                    std::vector<SvCommand> c2 =
                        m_core.onFcCurrent(upload_target, now);
                    cmds.insert(cmds.end(), c2.begin(), c2.end());
                }
            }
            execCommands(cmds);
            return;
        }

        // P2-09: lease/guided_end results share the guided action's nav
        // id - only failures are journaled, ok results would spam. The
        // guided start result itself has no "a" tag and must reach the
        // core (it is the pending nav result).
        const std::string res_a = ms.value("a", "");
        if (res_a == "lease" || res_a == "guided_end")
        {
            bool guided_hit = false;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                guided_hit = m_core.guidedActive() &&
                             nav_id == m_core.guidedNavId();
            }
            if (guided_hit)
            {
                if (!ok)
                    journalAppend("guided nav id=" + std::to_string(nav_id) +
                                  " failed: " + err);
                return;
            }
        }

        std::vector<SvCommand> cmds;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            cmds = m_core.onNavResult(nav_id, ok, err, now);
        }
        execCommands(cmds);
        return;
    }

    if (e == "guided")
    {
        // P2-09: the lease-guarded behaviour's lifecycle event
        const std::string state = ms.value("state", "");
        if (ms.contains("note") && ms["note"].is_string())
            journalAppend("guided note: " + ms["note"].get<std::string>());
        if (state == "ended")
        {
            std::vector<SvCommand> cmds;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                cmds = m_core.onGuidedEnded(ms.value("why", "?"), now);
            }
            execCommands(cmds);
        }
        else if (state == "active")
        {
            journalAppend("guided behaviour active on the FC");
        }
        return;
    }

    if (e == "current" || e == "reached")
    {
        if (!ms.contains("seq") || !ms["seq"].is_number()) return;
        int seq = ms["seq"].get<int>();
        std::vector<SvCommand> cmds;
        bool drop = false;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            if (m_upload_pending.active)
            {
                // mid-upload the FC reports seqs of a mission whose
                // rebasing is unknown - drop; the result commit injects
                // the activation target (P2-08)
                drop = true;
            }
            else if (m_paged && m_loaded_segment.valid && seq > 0)
            {
                const int pkg_seq = svFcSeqToPkgSeq(seq, m_loaded_segment);
                if (pkg_seq < 0)
                {
                    // an FC seq outside the loaded segment is a desync bug
                    journalAppend("fc " + std::string(e == "current" ? "current" : "reached") +
                                  " seq " + std::to_string(seq) +
                                  " outside loaded segment " + m_loaded_segment.mission);
                    if (m_core.engineState() == SvEngineState::RUNNING ||
                        m_core.engineState() == SvEngineState::PAUSED)
                    {
                        cmds = m_core.onAdapterFault(
                            "fc seq " + std::to_string(seq) +
                            " outside loaded segment " + m_loaded_segment.mission);
                    }
                    drop = true;
                }
                else seq = pkg_seq;
            }
            if (!drop)
            {
                // P2-11: a waiting re-sync collects the FC position once
                // the check passed (stage 3) - only then is the paged
                // rebase armed, so the seq lands on the right package row
                if (m_resync.active && m_resync.stage == 3 && e == "current")
                {
                    m_resync.have_current_seq = true;
                    m_resync.current_seq = seq;
                }
                if (e == "current")
                    cmds = m_core.onFcCurrent(seq, now);
                else
                    cmds = m_core.onFcReached(seq, now);
            }
        }
        execCommands(cmds);
        resyncMaybeDecide();
        return;
    }

    if (e == "mode")
    {
        const bool armed = ms.value("armed", false);
        const bool flying = ms.value("flying", false);
        const int mode = ms.value("mode", -1);
        std::vector<SvCommand> cmds;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            m_last_mode = mode;
            m_last_flying = flying;
            // DE-Pilot ownership ("dp"; absent from an older de_mavlink)
            m_core.setDePilotActive(ms.value("dp", false));
            const bool was_armed = m_last_armed;
            m_last_armed = armed;
            // P2-11: a waiting re-sync collects the FC mode/arm/flying
            if (m_resync.active)
            {
                m_resync.have_fc_mode = true;
                m_resync.fc_mode = svModeName(mode);
                m_resync.armed = armed;
                m_resync.flying = flying;
            }
            // P2-10: mode policy - an unexpected mode pauses the run
            // (pilot override) or lands it in contingency (fc failsafe)
            std::vector<SvCommand> mc =
                m_core.onFcMode(svModeName(mode), armed, flying, now);
            cmds.insert(cmds.end(), mc.begin(), mc.end());
            if (was_armed && !armed)
            {
                std::vector<SvCommand> dc = m_core.onVehicleDisarmed(now);
                cmds.insert(cmds.end(), dc.begin(), dc.end());
            }
        }
        execCommands(cmds);
        resyncMaybeDecide();   // P2-11: mode + cur collected -> decide
        return;
    }

    if (e == "health")
    {
        // P2-10: {e:"health", bat:<pct|-1>, gps:<fix>} - the battery_low
        // handler arms after sv_battery_low_pct holds for 5 s.
        // P4A-07: the roster's "bat" and the CLOCK line's gps_ms reuse
        // the same frame; "tg" is the FC's unix ms (comparison only,
        // never a clock source - CLOCK.md T3)
        std::vector<SvCommand> cmds;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            m_health_battery_pct    = ms.value("bat", -1);
            m_health_gps_ms = ms.value("tg", (int64_t) 0);
            cmds = m_core.onHealth(ms.value("bat", -1), ms.value("gps", -1), now);
            // P4A-10: "spd" refreshes the arrive_at default speed (a
            // param change mid-flight lands on the next 1 Hz frame)
            if (ms.contains("spd"))
                m_core.setDefaultNavSpeed(ms["spd"].is_number()
                                          ? ms["spd"].get<double>() : 0.0);
        }
        execCommands(cmds);
        return;
    }
}


void CSupervisor::onCapabilityResult (const std::string& module_id,
                                      const Json_de& ms)
{
    const std::string id = ms.value("id", "");
    if (id.empty()) return;

    const bool        ok  = ms.value("ok", false);
    const std::string err = ms.value("err", "");

    std::string label;
    bool found = false;
    bool late_after_timeout = false;
    bool duplicate = false;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const SvPendingInvoke* p = m_invokes.find(id);
        if (p != nullptr) label = p->label;
        found = (m_invokes.onResult(id) == SvInvokeResult::FOUND);
        late_after_timeout = !found && (m_timed_out_ids.count(id) != 0);
        duplicate = !found && !late_after_timeout && (m_done_ids.count(id) != 0);
        if (found)
        {
            m_done_ids.insert(id);
            m_done_order.push_back(id);
            while (m_done_order.size() > 256)
            {
                m_done_ids.erase(m_done_order.front());
                m_done_order.pop_front();
            }
        }

        // P3-03: last-100 result store (the GCS surface lands in P3-04)
        SvActionResult res;
        res.id = id; res.ok = ok; res.err = err;
        if (ms.contains("data")) res.data = ms["data"];
        m_action_results.push_back(res);
        while (m_action_results.size() > 100) m_action_results.pop_front();
    }

    if (found)
    {
        journalAppend("ACTION_RESULT " + id + (ok ? " ok" : " err: " + err) +
                      (label.empty() ? "" : " (" + label + ")"));
        if (!ok)
            errorToGcs("action " + (label.empty() ? id : label) +
                       " failed: " + err, NOTIFICATION_TYPE_WARNING);
        // SU-02: ":s:" ids belong to a sensor-lane do step - feed the
        // lane so the waiting step advances or ends on its policy
        if (id.find(":s:") != std::string::npos)
        {
            std::vector<SvCommand> sc;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                sc = m_sensor_lane.onActionResult(id, ok, err, nowMs());
                if (!sc.empty()) m_persist_dirty = true;
            }
            execCommands(sc);
        }
    }
    else if (duplicate)
    {
        // the reply to our same-id resend, after the first reply already
        // arrived - normal when the result was just slow; nothing to do
        journalAppend("ACTION_RESULT " + id + " duplicate - already handled");
    }
    else if (late_after_timeout)
    {
        // result arrived past the retry window - journaled, no other effect
        journalAppend("ACTION_RESULT " + id + " late - already timed out");
    }
    else
    {
        // a 6544 for an invoke this process never sent (pre-restart) -
        // never resend it, just record it
        journalAppend("ACTION_RESULT " + id + " unknown (restart)");
    }
    (void) module_id;
}


void CSupervisor::onModuleState (const std::string& module_id,
                                 const Json_de& ms)
{
    const std::string ns = ms.value("ns", "");
    if (ns.empty() || !ms.contains("s") || !ms["s"].is_object()) return;

    const int64_t now = nowMs();
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!m_core.hasPackage()) return;
        const SvPackage& pkg = m_core.package();
        // P3-03: journal only the namespaces the package declares it needs
        if (std::find(pkg.required_caps.begin(), pkg.required_caps.end(), ns)
            == pkg.required_caps.end())
            return;
        for (auto it = ms["s"].begin(); it != ms["s"].end(); ++it)
        {
            const std::string key = ns + "." + it.key();
            auto seen = m_module_state_seen.find(key);
            if (seen != m_module_state_seen.end() && seen->second == it.value())
                continue;   // unchanged
            m_module_state_seen[key] = it.value();
            // at most one journal line per second per key
            const int64_t last = m_module_state_journal_ms[key];
            if (now - last < 1000) continue;
            m_module_state_journal_ms[key] = now;
            journalAppend("state " + key + " = " + it.value().dump());
        }
    }
    (void) module_id;
}


void CSupervisor::onExternalEvent (const std::string& d, const Json_de& payload,
                                   const std::string& src)
{
    if (!isV2()) return;

    // P2-10: comm-line status feeds the comm_lost handler (and still
    // latches through onEvent so a package can trigger on it)
    if (d == DRONE_COMM_LINE_ONLINE ||
        d == DRONE_COMM_LINE_OFFLINE_REQUEST ||
        d == DRONE_COMM_LINE_OFFLINE_ERROR)
    {
        std::vector<SvCommand> cc;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            cc = m_core.onCommLine(d == DRONE_COMM_LINE_ONLINE, nowMs());
        }
        execCommands(cc);
    }

    const std::string name = svEventLatchName(d);
    std::vector<SvCommand> cmds;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        SvEventMeta meta;
        meta.source_party = src;
        cmds = m_core.onEvent(name, payload, src, nowMs(), meta);
        // SU-02: the same edge feeds the sensor lane - event-triggered
        // missions activate, waiting gates/branches release
        {
            std::vector<SvCommand> sc =
                m_sensor_lane.onEvent(name, payload, src, nowMs(), meta);
            if (!sc.empty())
            {
                cmds.insert(cmds.end(), sc.begin(), sc.end());
                m_persist_dirty = true;
            }
        }
    }
    execCommands(cmds);
}


// ---------------------------------------------------------- P4A-04 bus

bus::EvBusContext CSupervisor::busContextLocked () const
{
    // caller holds m_lock
    bus::EvBusContext ctx;
    if (!m_core.hasPackage()) return ctx;
    const SvPackage& pkg = m_core.package();
    ctx.fleet_active  = pkg.has_fleet;
    ctx.operation_name = pkg.operation_name;
    // a 2.2 package without op_hash falls back to the package hash so
    // hand-written packages still form a consistent (if weak) scope
    ctx.operation_hash = !pkg.operation_hash.empty() ? pkg.operation_hash : pkg.hash;
    ctx.run_id     = m_core.runId();
    ctx.self_party_id     = de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;
    ctx.role    = pkg.role;
    const SvEngineState st = m_core.engineState();
    ctx.run_started = (st == SvEngineState::RUNNING ||
                   st == SvEngineState::PAUSED);
    // P4A-07: while the roster broadcasts (READY/RUNNING/PAUSED) it
    // covers presence - the bus's slow 1092 beacon stays silent
    ctx.presence_covered = ctx.fleet_active &&
        (st == SvEngineState::READY || st == SvEngineState::RUNNING ||
         st == SvEngineState::PAUSED);
    if (pkg.fleet.is_object() && pkg.fleet.contains("event_ttl") &&
        pkg.fleet["event_ttl"].is_object())
        for (auto it = pkg.fleet["event_ttl"].begin();
             it != pkg.fleet["event_ttl"].end(); ++it)
            if (it.value().is_number())
                ctx.event_ttl_s[it.key()] = it.value().get<int64_t>();
    // P4F-03: the sticky list the RECEIVER trusts - the declared set
    // plus every target event (a detection is implicitly a fact, X1)
    if (pkg.fleet.is_object())
    {
        if (pkg.fleet.contains("event_sticky") &&
            pkg.fleet["event_sticky"].is_array())
            for (const Json_de& n : pkg.fleet["event_sticky"])
                if (n.is_string())
                    ctx.sticky_events.insert(n.get<std::string>());
        if (pkg.fleet.contains("event_targets") &&
            pkg.fleet["event_targets"].is_object())
            for (auto it = pkg.fleet["event_targets"].begin();
                 it != pkg.fleet["event_targets"].end(); ++it)
                ctx.sticky_events.insert(it.key());
    }
    // P4A-09: the bound parties (incl. self) - the relay rule's "src is
    // a bound party of this run"
    if (m_op_bound)
    {
        for (const auto& kv : m_op_party_roles) ctx.bound_parties.insert(kv.first);
        ctx.bound_parties.insert(ctx.self_party_id);
    }
    return ctx;
}


void CSupervisor::deliverBusEvent (const bus::SvEvEnvelope& e)
{
    // P4F-03: the fact-sync messages are never latched, never facts and
    // never enter the lanes - the sync engine handles them here
    if (e.n == "sys.facts.req" || e.n == "sys.facts.done")
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const int64_t now = nowMs();
        if (e.n == "sys.facts.req")
            factServeRequestLocked(e, now);
        else
            m_fact_sync.noteDone(e.src,
                             (e.p.is_object() ? e.p.value("sent", (int64_t) 0)
                                              : (int64_t) 0), now);
        return;
    }

    // an accepted 1090 event enters the same event path a legacy
    // Sync_EventFire takes - both lanes, one lock
    const std::string name = svEventLatchName(e.n);
    SvEventMeta meta;
    meta.source_party    = e.src;
    meta.role   = e.role;
    meta.fleet_time_ms      = e.t;
    meta.target_id    = e.tgt;
    meta.id     = e.id;      // P4F-02: fact ordering key
    meta.age_ms = e.age;     // P4F-02: freshness at receipt
    meta.fact_sequence     = e.fq;      // P4F-03: the author's fact sequence
    std::vector<SvCommand> cmds;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const int64_t now = nowMs();
        // P4F-03: every held fact (own publishes ride this path too)
        // joins the replay index + coverage BEFORE the lanes see it -
        // a fact the core later drops stays covered deliberately
        if (e.st == 1 && m_facts.note(e))
            m_persist_dirty = true;      // the fact index rides the run file
        cmds = m_core.onEvent(name, e.p, e.src, now, meta);
        std::vector<SvCommand> sc =
            m_sensor_lane.onEvent(name, e.p, e.src, now, meta);
        if (!sc.empty())
        {
            cmds.insert(cmds.end(), sc.begin(), sc.end());
            m_persist_dirty = true;
        }
        // P4A-08: a target-declared event is also a world-model
        // detection seed (same table on every node)
        wmIngestLocked(e, now, cmds);
    }
    execCommands(cmds);
}


void CSupervisor::drainBus ()
{
    // one drainer at a time (CEvDrainQueue): the queue is in per-source
    // order and two threads delivering concurrently could swap
    // neighbours. A nested/concurrent call returns; the active drainer
    // loops until everything queued meanwhile is delivered too.
    m_bus_pending.drain([this] (const bus::SvEvEnvelope& e)
    {
        deliverBusEvent(e);     // takes m_lock per event
    });
}


void CSupervisor::onFleetEvent (const Json_de& ms, const std::string& sd)
{
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        // a fleet envelope means nothing to a legacy package - drop it
        // before the validator so Phase-2/2.1 peers see no change
        if (!m_core.hasPackage() || !m_core.package().has_fleet) return;
        m_bus.onWire(Json_de{{"ms", ms}, {"sd", sd}}, "srv");
        m_status_dirty = true;          // bus counters moved
    }
    drainBus();
}


void CSupervisor::onFleetEventAck (const Json_de& ms, const std::string& sd)
{
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        // same gate as the envelopes: acks mean nothing to non-fleet
        // packages (they are dropped before the validator)
        if (!m_core.hasPackage() || !m_core.package().has_fleet) return;
        m_bus.onAck(ms, sd, "srv");
        m_status_dirty = true;
    }
    drainBus();
}


void CSupervisor::onFleetRoster (const Json_de& ms, const std::string& sd)
{
    std::vector<SvCommand> cmds;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!m_core.hasPackage() || !m_core.package().has_fleet) return;
        // P4A-07: the roster table first (a LOST peer turns back before
        // the learned-recipient check would refuse it), then the bus
        rosterNoteLocked(ms, sd, nowMs(), cmds);
        m_bus.onRoster(ms, sd);
        m_status_dirty = true;
    }
    execCommands(cmds);
}


// -------------------------------------------- P4A-08 world model

void CSupervisor::wmIngestLocked (const bus::SvEvEnvelope& e,
                                  const int64_t now,
                                  std::vector<SvCommand>& cmds)
{
    if (!m_core.hasPackage()) return;
    const SvPackage& pkg = m_core.package();
    if (!pkg.has_fleet || !pkg.events.is_object()) return;
    // only the live run feeds the model: pre-START arrivals carry a
    // foreign (or empty) run - the bus buffers matching ones and they
    // deliver here again after START
    if (e.run.empty() || e.run != m_core.runId()) return;

    // the class map rides fleet.event_targets (op-wide - a vehicle must
    // classify a peer's detection even when its own role never uses that
    // event name); pkg.events (role-scoped) is the fallback
    std::string cls;
    if (pkg.fleet.is_object() && pkg.fleet.contains("event_targets") &&
        pkg.fleet["event_targets"].is_object())
    {
        const auto et = pkg.fleet["event_targets"].find(e.n);
        if (et != pkg.fleet["event_targets"].end() && et->is_string())
            cls = et->get<std::string>();
    }
    if (cls.empty())
    {
        const auto decl_it = pkg.events.find(e.n);
        if (decl_it == pkg.events.end() || !decl_it->is_object()) return;
        const Json_de& decl = *decl_it;
        if (!decl.contains("target") || !decl["target"].is_string()) return;
        cls = decl["target"].get<std::string>();
    }

    // config keys live with the rest of the fleet tuning
    world::WmConfig cfg;
    if (pkg.fleet.is_object())
    {
        cfg.merge_min_m = pkg.fleet.value("wm_merge_min_m", world::WM_MERGE_MIN_M);
        cfg.min_unc_m   = pkg.fleet.value("wm_min_unc_m", world::WM_MIN_UNC_M);
    }
    m_world_model.configure(cfg);

    world::WmDetection d;
    if (!world::wmDetectionFromEvent(e.p, e.id, e.src, (double) e.t,
                                   cls, d))
        return;
    d.fact_sequence = e.fq;                 // P4F-03: replay metadata
    d.event_name    = e.n;
    if (!m_world_model.noteDetection(d)) return;         // dedupe by envelope id
    (void) now; (void) cmds;
    // W8: one append-log line (not a full run-file rewrite), and the
    // recompute is batched to the next tick (a catch-up burst of
    // detections costs one recompute, not hundreds)
    Json_de rec = world::CWorldModel::detectionJson(d);
    rec["k"] = "d";
    wmLogLocked(rec);
    m_world_model_dirty = true;
}


void CSupervisor::wmRecomputeLocked (const int64_t now,
                                     std::vector<SvCommand>& cmds)
{
    std::vector<std::string> dropped;
    const world::WmDiff diff = m_world_model.recompute(&dropped);
    for (const std::string& id : dropped)
    {
        journalAppend("WM_CAP " + id + " dropped");
        wmLogLocked(Json_de{{"k", "x"}, {"id", id}});
    }

    const auto tpayload = [] (const world::WmTarget& t)
    {
        return Json_de{{"tid", t.target_id}, {"cls", t.target_class},
                       {"pos", {t.lat, t.lng}},
                       {"unc_m", t.uncertainty_m},
                       {"conf", t.confidence},
                       {"st", world::wmStateName(t.state)},
                       {"n", t.member_detection_ids.size()},
                       {"srcs", t.member_sources}};
    };

    for (const world::WmTarget& t : diff.added)
    {
        journalAppend("WM_NEW " + t.target_id + " cls=" + t.target_class +
                      " pos=" + std::to_string(t.lat) + "," +
                      std::to_string(t.lng));
        std::vector<SvCommand> tc =
            onLocalEvent("sys.target_new", tpayload(t), now);
        cmds.insert(cmds.end(), tc.begin(), tc.end());
    }
    for (const world::WmTarget& t : diff.updated)
    {
        // a re-key (a late detection with an earlier (t, id)) or a merge
        // continues existing targets under another tid: always reported
        // (not rate-limited) with the old tids, so whatever keyed on them
        // - missions, the event tgt, the GCS selection - can follow
        const auto pv = diff.previous_target_ids.find(t.target_id);
        const bool rekey = pv != diff.previous_target_ids.end();
        if (!m_world_model.updateEmitDue(t.target_id, now) && !rekey)
        {
            // 1/s per target: held, not dropped - the tick sends the
            // latest state once the window passes (the last change of a
            // burst must reach the missions)
            m_world_model_update_held.insert(t.target_id);
            continue;
        }
        m_world_model_update_held.erase(t.target_id);
        Json_de p = tpayload(t);
        std::string prev_line;
        if (rekey)
        {
            p["prev"] = pv->second;
            for (const std::string& old : pv->second)
                prev_line += (prev_line.empty() ? " prev=" : ",") + old;
        }
        journalAppend("WM_UPDATE " + t.target_id + " pos=" +
                      std::to_string(t.lat) + "," + std::to_string(t.lng) +
                      " n=" + std::to_string(t.member_detection_ids.size()) +
                      prev_line);
        std::vector<SvCommand> tc =
            onLocalEvent("sys.target_update", p, now);
        cmds.insert(cmds.end(), tc.begin(), tc.end());
    }
    for (const world::WmDiff::StateChange& sc : diff.stateChanged)
    {
        journalAppend(std::string("WM_STATE ") + sc.target.target_id + " " +
                      world::wmStateName(sc.to) + " by operator");
        Json_de p = tpayload(sc.target);
        p["from"] = world::wmStateName(sc.from);
        std::vector<SvCommand> tc =
            onLocalEvent("sys.target_state", p, now);
        cmds.insert(cmds.end(), tc.begin(), tc.end());
    }
}


void CSupervisor::onWorldDecision (const Json_de& ms, const std::string& sd)
{
    std::vector<SvCommand> cmds;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!m_core.hasPackage() || !m_core.package().has_fleet) return;
        if (!ms.is_object() || ms.value("v", 0) != 1 ||
            !ms.contains("ops") || !ms["ops"].is_array())
        {
            journalAppend("WM_DROP bad 1093 from " + sd);
            return;
        }
        // a decision is scoped to the live run - a stale/foreign run's
        // table must not move
        const std::string run = ms.value("run", "");
        if (run.empty() || run != m_core.runId())
        {
            journalAppend("WM_DROP 1093 run mismatch from " + sd);
            return;
        }
        bool changed = false;
        for (const Json_de& op : ms["ops"])
        {
            if (!op.is_object() || op.value("o", "") != "state") continue;
            const std::string tid = op.value("tid", "");
            const std::string sts = op.value("st", "");
            world::WmState st;
            if (tid.empty() || !world::wmStateParse(sts, st)) continue;
            world::WmDecision d;
            d.target_ref = tid;
            d.state    = st;
            d.fleet_ms = op.value("t", 0.0);
            // "by" = the author, kept when another GCS resends it (the
            // permission gate is the trust boundary); q its sequence
            d.author_party = op.value("by", sd);
            d.author_sequence = (op.contains("q") && op["q"].is_number())
                              ? op["q"].get<int64_t>() : 0;
            if (!m_world_model.noteDecision(d)) continue;    // dedupes resends
            Json_de rec = world::CWorldModel::decisionJson(d);
            rec["k"] = "o";
            wmLogLocked(rec);
            changed = true;
        }
        if (changed) m_world_model_dirty = true;         // recompute on the tick
    }
    execCommands(cmds);
}


void CSupervisor::wmHeldUpdatesLocked (const int64_t now,
                                       std::vector<SvCommand>& cmds)
{
    // rate-limited sys.target_update: emit the target's CURRENT state
    // once its 1/s window has passed (a merged-away tid just drops out)
    for (auto it = m_world_model_update_held.begin(); it != m_world_model_update_held.end(); )
    {
        const world::WmTarget* t = nullptr;
        for (const world::WmTarget& x : m_world_model.targets())
            if (x.target_id == *it) { t = &x; break; }
        if (t == nullptr) { it = m_world_model_update_held.erase(it); continue; }
        if (!m_world_model.updateEmitDue(t->target_id, now)) { ++it; continue; }
        journalAppend("WM_UPDATE " + t->target_id + " pos=" +
                      std::to_string(t->lat) + "," +
                      std::to_string(t->lng) +
                      " n=" + std::to_string(t->member_detection_ids.size()));
        const Json_de p = {{"tid", t->target_id}, {"cls", t->target_class},
                           {"pos", {t->lat, t->lng}},
                           {"unc_m", t->uncertainty_m},
                           {"conf", t->confidence},
                           {"st", world::wmStateName(t->state)},
                           {"n", t->member_detection_ids.size()},
                           {"srcs", t->member_sources}};
        std::vector<SvCommand> tc = onLocalEvent("sys.target_update", p, now);
        cmds.insert(cmds.end(), tc.begin(), tc.end());
        it = m_world_model_update_held.erase(it);
    }
}


void CSupervisor::wmDivergenceLocked (const int64_t now)
{
    const std::string own = wmDigestLocked();
    const std::vector<std::string> peers = m_roster.alive();
    std::set<std::string> seen;
    for (const std::string& party : peers)
    {
        const Json_de* e = m_roster.entry(party);
        const std::string peer_wm =
            (e && e->is_object() && e->contains("wm") &&
             (*e)["wm"].is_string()) ? (*e)["wm"].get<std::string>() : "";
        if (peer_wm.empty()) continue;          // a pre-P4A-08 peer
        seen.insert(party);
        if (peer_wm == own)
        {
            if (m_world_model_diverged.erase(party))
                journalAppend("WM_DIVERGE " + party + " cleared");
            m_world_model_diverge_since.erase(party);
            continue;
        }
        const int64_t since =
            m_world_model_diverge_since.emplace(party, now).first->second;
        if (now - since >= 10000 && m_world_model_diverged.insert(party).second)
            journalAppend("WM_DIVERGE " + party);
    }
    // a peer that left the roster (lost) restarts its 10 s window when it
    // is back; a peer already reported diverged STAYS diverged until its
    // digest matches again - so the journal shows "WM_DIVERGE x cleared"
    // after the catch-up that fixed it (P4A-08 scenario 4)
    for (auto it = m_world_model_diverge_since.begin(); it != m_world_model_diverge_since.end(); )
    {
        if (!seen.count(it->first)) it = m_world_model_diverge_since.erase(it);
        else ++it;
    }
}


void CSupervisor::phaseDivergenceLocked (const int64_t now,
                                         const bus::EvBusContext& ctx)
{
    // P4A-11: majority "ph" over the alive peers. A pre-P4A-11 peer
    // sends none and does not vote; no votes = no majority = nothing to
    // diverge from. Ties resolve deterministically (the smallest id -
    // the diagnostic only needs stability, not fairness).
    std::map<std::string, int> votes;
    for (const std::string& party : m_roster.alive())
    {
        const Json_de* e = m_roster.entry(party);
        if (e == nullptr || !e->is_object() ||
            !e->contains("ph") || !(*e)["ph"].is_string())
            continue;
        ++votes[(*e)["ph"].get<std::string>()];
    }
    std::string majority;
    int best = 0;
    for (const auto& kv : votes)
        if (kv.second > best) { best = kv.second; majority = kv.first; }

    if (best == 0 || majority == m_core.phaseId())
    {
        // matching (or nobody reports a phase): the episode is over -
        // a later mismatch starts a fresh 10 s window
        m_phase_diverge_since = -1;
        m_phase_diverged = false;
        m_phase_diverge_majority.clear();
        return;
    }
    if (majority != m_phase_diverge_majority)
    {
        // the majority itself moved (a peer entered a phase or left the
        // considered set): restart the window on the new value
        m_phase_diverge_majority = majority;
        m_phase_diverge_since = now;
        m_phase_diverged = false;
    }
    if (m_phase_diverge_since < 0) m_phase_diverge_since = now;
    if (now - m_phase_diverge_since >= 10000 && !m_phase_diverged)
    {
        m_phase_diverged = true;
        journalAppend("PHASE_DIVERGE " + ctx.self_party_id);
    }
}


// -------------------------------------------- P4F-03: fact sync + serve

const std::string& CSupervisor::factDigestLocked ()
{
    // same convention as the "wm" digest: 16 hex of the SHA-256 over
    // the canonical coverage text (svSha256Hex returns "sha256:..." -
    // substr(7) drops the prefix)
    if (m_fact_digest_generation != m_facts.cover().generation() || m_fact_digest.empty())
    {
        m_fact_digest = svSha256Hex(m_facts.cover().encode()).substr(7, 16);
        m_fact_digest_generation    = m_facts.cover().generation();
    }
    return m_fact_digest;
}


void CSupervisor::factDivergenceLocked (const int64_t now)
{
    const std::string own = factDigestLocked();
    const std::vector<std::string> peers = m_roster.alive();
    std::set<std::string> seen;
    for (const std::string& party : peers)
    {
        const Json_de* e = m_roster.entry(party);
        const std::string peer_fx =
            (e && e->is_object() && e->contains("fx") &&
             (*e)["fx"].is_string()) ? (*e)["fx"].get<std::string>() : "";
        if (peer_fx.empty()) continue;          // a pre-P4F peer
        seen.insert(party);
        if (peer_fx == own)
        {
            if (m_fact_diverged.erase(party))
                journalAppend("FACT_DIVERGE " + party + " cleared");
            m_fact_diverge_since.erase(party);
            continue;
        }
        const int64_t since =
            m_fact_diverge_since.emplace(party, now).first->second;
        if (now - since >= 10000 && m_fact_diverged.insert(party).second)
            journalAppend("FACT_DIVERGE " + party);
    }
    for (auto it = m_fact_diverge_since.begin();
         it != m_fact_diverge_since.end(); )
    {
        if (!seen.count(it->first)) it = m_fact_diverge_since.erase(it);
        else ++it;
    }
}


std::vector<bus::EvFactPeer> CSupervisor::factPeersLocked (
    const bus::EvBusContext& ctx) const
{
    std::vector<bus::EvFactPeer> out;
    std::set<std::string> listed;
    for (const std::string& party : m_roster.alive())
    {
        const Json_de* e = m_roster.entry(party);
        bus::EvFactPeer p;
        p.party_id = party;
        if (e && e->is_object())
        {
            if (e->contains("fx") && (*e)["fx"].is_string())
                p.fact_digest = (*e)["fx"].get<std::string>();
            if (e->contains("fn") && (*e)["fn"].is_number())
                p.fact_count = (*e)["fn"].get<int64_t>();
        }
        listed.insert(party);
        out.push_back(std::move(p));
    }
    // known GCS parties: bound to the run but never roster-live (the GCS
    // does not send rosters) - asked after every vehicle
    for (const std::string& party : ctx.bound_parties)
        if (!listed.count(party) && party != ctx.self_party_id)
        {
            bus::EvFactPeer p;
            p.party_id = party;
            p.is_ground_station = true;
            out.push_back(std::move(p));
        }
    return out;
}


void CSupervisor::factSyncTickLocked (const int64_t now,
                                      const bus::EvBusContext& ctx)
{
    if (!ctx.fleet_active || ctx.self_party_id.empty()) return;

    // responder side first: the paced replay queue (10/s per requester)
    // drains here; a queue that empties ends with sys.facts.done
    {
        std::string party;
        bus::SvEvEnvelope env;
        while (m_fact_sync.pollServe(now, party, env))
            m_bus.sendFactReplay(env, party);
    }
    for (const std::string& party : m_fact_sync.serveParties())
    {
        const int64_t sent = m_fact_sync.serveDone(party);
        if (sent >= 0)
        {
            m_bus.sendSys("sys.facts.done",
                          Json_de{{"sent", sent}}, party);
            journalAppend("FACT_SERVE " + party + " sent=" +
                          std::to_string(sent));
        }
    }

    // requester side: only while the run is up (READY/RUNNING/PAUSED);
    // FAULT/STOPPED neither asks nor serves
    const SvEngineState st = m_core.engineState();
    if (st != SvEngineState::READY && st != SvEngineState::RUNNING &&
        st != SvEngineState::PAUSED)
        return;
    const std::string my_fx = m_facts.cover().count() > 0
                              ? factDigestLocked() : "";
    const std::vector<bus::EvFactPeer> peers = factPeersLocked(ctx);
    const std::string resp = m_fact_sync.nextResponder(peers, my_fx, now);
    if (resp.empty()) return;
    std::string resp_fx;
    for (const bus::EvFactPeer& p : peers)
        if (p.party_id == resp) { resp_fx = p.fact_digest; break; }
    m_bus.sendSys("sys.facts.req",
                  Json_de{{"have", m_facts.haveJson()}}, resp);
    m_fact_sync.noteRequested(resp, resp_fx, now);
    journalAppend("FACT_REQ " + resp);
}


void CSupervisor::factServeRequestLocked (const bus::SvEvEnvelope& e,
                                          const int64_t now)
{
    // a unit never serves while its own run is FAULT/STOPPED
    const SvEngineState st = m_core.engineState();
    if (st == SvEngineState::FAULT || st == SvEngineState::STOPPED)
        return;
    // at most one request per requester per 3 s
    if (m_fact_sync.requestSpam(e.src, now))
    {
        journalAppend("BUS_DROP rate sys.facts.req from " + e.src);
        return;
    }
    bus::EvCoverMap have;
    const Json_de hv = (e.p.is_object() && e.p.contains("have"))
                       ? e.p["have"] : Json_de{};
    if (!hv.is_object() || !bus::CEvCover::parseHave(hv, have))
    {
        journalAppend("BUS_DROP parse sys.facts.req from " + e.src);
        return;
    }
    // resolve each missing key: non-detection replays live in the fact
    // index; detection payloads belong to the world-model store (live
    // detections + tombstones both serve)
    std::vector<bus::SvEvEnvelope> envs;
    const bus::EvBusContext ctx = busContextLocked();
    for (const auto& key : m_facts.missingFor(have))
    {
        const bus::SvEvEnvelope* env = m_facts.envOf(key.first, key.second);
        if (env != nullptr)
        {
            envs.push_back(*env);
            continue;
        }
        const std::string* did = m_facts.detIdOf(key.first, key.second);
        if (did == nullptr) continue;         // deliberately forgotten
        const world::WmDetection* d = wmDetection(*did);
        if (d != nullptr) envs.push_back(factEnvelopeFor(*d, ctx));
    }
    m_fact_sync.queueServe(e.src, std::move(envs));
}


const world::WmDetection* CSupervisor::wmDetection (const std::string& id) const
{
    const auto it = m_world_model.detections().find(id);
    if (it != m_world_model.detections().end()) return &it->second;
    const auto tt = m_world_model.tombstones().find(id);
    return tt == m_world_model.tombstones().end() ? nullptr : &tt->second;
}


bus::SvEvEnvelope CSupervisor::factEnvelopeFor (const world::WmDetection& d,
    const bus::EvBusContext& ctx) const
{
    bus::SvEvEnvelope e;
    e.v     = 1;
    e.op    = ctx.operation_name;
    e.oh    = ctx.operation_hash;
    e.run   = ctx.run_id;
    e.id    = d.id;
    e.src   = d.source_party;
    e.seq   = d.fact_sequence > 0 ? d.fact_sequence : 1; // replayed seq is
                                                       // not consumed
    e.t     = (int64_t) d.fleet_ms;
    e.age   = 0;
    e.ttl_s = 86400;
    e.n     = d.event_name;
    e.p     = d.payload.is_object() ? d.payload : Json_de::object();
    e.tgt   = d.target_class;
    e.st    = 1;
    e.fq    = d.fact_sequence;
    e.ack   = true;
    return e;
}


bus::SvEvEnvelope CSupervisor::factEnvelopeFor (const SvFact& f,
    const bus::EvBusContext& ctx) const
{
    bus::SvEvEnvelope e;
    e.v     = 1;
    e.op    = ctx.operation_name;
    e.oh    = ctx.operation_hash;
    e.run   = ctx.run_id;
    e.id    = f.id.empty() ? bus::evMakeUuid4() : f.id;
    e.src   = f.source_party;
    e.role  = f.role;
    e.seq   = f.fact_sequence > 0 ? f.fact_sequence : 1;
    e.t     = f.fleet_time_ms;
    e.age   = 0;
    e.ttl_s = 86400;
    e.n     = f.name;
    if (!f.payload_json.empty())
    {
        const Json_de p = Json_de::parse(f.payload_json, nullptr, false);
        e.p = p.is_object() ? p : Json_de::object();
    }
    else
        e.p = Json_de::object();
    e.st    = 1;
    e.fq    = f.fact_sequence;
    e.ack   = true;
    return e;
}


void CSupervisor::factsRebuildLocked ()
{
    // after a run-state restore: coverage came back from the persisted
    // "have"; rebuild the replay copies - non-detection facts from the
    // evidence store, detections from the world model (its store owns
    // detection payloads)
    const bus::EvBusContext ctx = busContextLocked();
    for (const SvFact& f : m_core.evidence().stickyFacts())
        m_facts.note(factEnvelopeFor(f, ctx));
    for (const auto& kv : m_world_model.detections())
        m_facts.note(factEnvelopeFor(kv.second, ctx));
    m_fact_digest.clear();                // the cover may have grown
}


void CSupervisor::factsResetLocked ()
{
    m_facts.clear();
    m_fact_sync.clear();
    m_fact_diverge_since.clear();
    m_fact_diverged.clear();
    m_fact_digest.clear();
    m_fact_digest_generation = 0;
}


// -------------------------------------------- P4A-08 W8: digest + log

std::string CSupervisor::wmLogPath () const
{
    return m_run_file_path + ".wm";
}


const std::string& CSupervisor::wmDigestLocked ()
{
    // the table changes far less often than the roster/status read it
    if (m_world_model_digest_generation != m_world_model.generation() || m_world_model_digest.empty())
    {
        m_world_model_digest     = svSha256Hex(m_world_model.digestInput()).substr(7, 16);
        m_world_model_digest_generation = m_world_model.generation();
    }
    return m_world_model_digest;
}


void CSupervisor::wmResetLocked ()
{
    m_world_model.reset();
    m_world_model_dirty = false;
    m_world_model_update_held.clear();
    m_world_model_log_pending.clear();
    m_world_model_log_reset = true;          // next flush starts a fresh log
    m_world_model_log_lines = 0;
}


void CSupervisor::wmLogLocked (const Json_de& rec)
{
    m_world_model_log_pending.push_back(rec.dump());
}


CSupervisor::WmLogFlush CSupervisor::wmTakeLogLocked ()
{
    WmLogFlush f;
    const std::string run = m_core.hasPackage() ? m_core.runId() : "";
    if (m_world_model_log_reset)
    {
        // a new world: truncate to the header (or drop the file when
        // there is no run to log)
        m_world_model_log_reset = false;
        f.mode  = run.empty() ? WmLogFlush::REMOVE : WmLogFlush::REWRITE;
        f.lines.push_back(Json_de{{"k", "h"}, {"v", 1}, {"run", run}}.dump());
        m_world_model_log_lines = 1;
    }
    else if (m_world_model_log_lines > SV_WM_LOG_COMPACT_MIN &&
             m_world_model_log_lines + m_world_model_log_pending.size() >
                 2 * (m_world_model.detectionCount() + m_world_model.tombstoneCount() +
                      m_world_model.decisionCount()) + 1)
    {
        // compaction: the log grew past twice the live state - rewrite
        // it as one snapshot (atomic tmp + rename)
        f.mode = WmLogFlush::REWRITE;
        f.lines.push_back(Json_de{{"k", "h"}, {"v", 1}, {"run", run}}.dump());
        for (const Json_de& r : m_world_model.logRecords()) f.lines.push_back(r.dump());
        m_world_model_log_pending.clear();
        m_world_model_log_lines = f.lines.size();
        return f;
    }
    if (f.mode == WmLogFlush::REMOVE) { m_world_model_log_pending.clear(); return f; }
    if (m_world_model_log_pending.empty()) return f;
    if (f.mode == WmLogFlush::NONE) f.mode = WmLogFlush::APPEND;
    m_world_model_log_lines += m_world_model_log_pending.size();
    for (std::string& l : m_world_model_log_pending) f.lines.push_back(std::move(l));
    m_world_model_log_pending.clear();
    return f;
}


void CSupervisor::wmWriteLog (const WmLogFlush& f)
{
    // tick thread only (the single writer) - runs WITHOUT m_lock
    const std::string path = wmLogPath();
    std::error_code ec;
    switch (f.mode)
    {
        case WmLogFlush::NONE:
            return;
        case WmLogFlush::REMOVE:
            std::filesystem::remove(path, ec);
            return;
        case WmLogFlush::REWRITE:
        {
            std::string body;
            for (const std::string& l : f.lines) { body += l; body += '\n'; }
            if (!svAtomicWriteFile(path, body))
            {
                PLOG(plog::error) << "CSupervisor: cannot write " << path;
            }
            return;
        }
        case WmLogFlush::APPEND:
        {
            std::ofstream out(path, std::ios::app);
            for (const std::string& l : f.lines) out << l << '\n';
            if (!out)
            {
                PLOG(plog::error) << "CSupervisor: cannot append " << path;
            }
            return;
        }
    }
}


void CSupervisor::wmReplayLogLocked (const std::string& run)
{
    // boot: the log belongs to the restored run when its header says so;
    // anything else (no file, another run, junk) starts a fresh log
    std::ifstream in(wmLogPath());
    std::string line;
    size_t lines = 0;
    bool ok = !run.empty() && in && std::getline(in, line);
    if (ok)
    {
        const Json_de h = Json_de::parse(line, nullptr, false);
        ok = h.is_object() && h.value("k", "") == "h" &&
             h.value("run", "") == run;
        lines = 1;
    }
    if (!ok)
    {
        m_world_model_log_reset = true;
        m_world_model_log_lines = 0;
        // a snapshot restored from the run file (older format) must land
        // in the fresh log, or the next reboot would lose it
        for (const Json_de& r : m_world_model.logRecords()) wmLogLocked(r);
        return;
    }
    while (std::getline(in, line))
    {
        ++lines;
        const Json_de r = Json_de::parse(line, nullptr, false);
        if (!r.is_object()) continue;          // a torn last line
        const std::string k = r.value("k", "");
        world::WmDetection d;
        world::WmDecision o;
        if (k == "d" && world::CWorldModel::detectionFromJson(r, d))
            m_world_model.noteDetection(d);
        else if (k == "t" && world::CWorldModel::detectionFromJson(r, d))
            m_world_model.restoreTombstone(d);
        else if (k == "x")
            m_world_model.noteTombstone(r.value("id", ""));
        else if (k == "o" && world::CWorldModel::decisionFromJson(r, o))
            m_world_model.noteDecision(o);
    }
    m_world_model.recompute();               // the restored table: no events
    m_world_model_log_reset = false;
    m_world_model_log_lines = lines;
}


void CSupervisor::onServerTimePush (const int64_t ts_ms)
{
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const int64_t now = nowMs();
        // CLOCK.md T2.1: coarse sync, then a 3-ping burst refines it
        m_clock.onConnectPush(ts_ms, now);
        ++m_ping_burst_id;
        m_ping_burst_left = SV_PING_BURST_N;
        m_ping_burst_next = now;
        const int clock_quality = m_clock.clockQuality(now);
        if (clock_quality != m_clock_quality_last)
        {
            m_clock_quality_last = clock_quality;
            clockJournalLocked(now);
        }
    }
}


void CSupervisor::onServerPong (const int64_t tx_mono_ms,
                                const int64_t ts_ms,
                                const int64_t burst_id)
{
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const int64_t now = nowMs();
        m_clock.onPong(tx_mono_ms, now, ts_ms, burst_id);
        const int clock_quality = m_clock.clockQuality(now);
        if (clock_quality != m_clock_quality_last)
        {
            m_clock_quality_last = clock_quality;
            clockJournalLocked(now);
        }
    }
}


// --------------------------------------------------- P4A-07 roster

std::vector<SvCommand> CSupervisor::onLocalEvent (const std::string& name,
                                                  const Json_de& payload,
                                                  const int64_t now_ms)
{
    // caller holds m_lock: a local sys.* event (peer_lost/peer_back)
    // enters the same path a delivered envelope takes - both lanes,
    // src "self" (the unit decided; the peer sent nothing). These are
    // LOCAL events - never republished as 1090 (each vehicle decides
    // for itself).
    SvEventMeta meta;
    meta.source_party = "self";
    std::vector<SvCommand> cmds =
        m_core.onEvent(name, payload, "self", now_ms, meta);
    std::vector<SvCommand> sc =
        m_sensor_lane.onEvent(name, payload, "self", now_ms, meta);
    if (!sc.empty())
    {
        cmds.insert(cmds.end(), sc.begin(), sc.end());
        m_persist_dirty = true;
    }
    return cmds;
}


void CSupervisor::rosterNoteLocked (const Json_de& ms,
                                    const std::string& sd,
                                    const int64_t now,
                                    std::vector<SvCommand>& cmds)
{
    const bus::EvBusContext ctx = busContextLocked();
    m_roster.setScope(ctx.fleet_active ? ctx.operation_hash : "", ctx.run_id, ctx.self_party_id,
                      m_core.engineState() == SvEngineState::READY);
    const std::vector<bus::EvRosterTransition> transitions =
        m_roster.note(ms, sd, now);
    // P4A-11: an accepted roster frame is proof a bound peer is still
    // reachable - the fleet comm_lost gate needs it (server down AND
    // peers silent); note() rejects anything out of scope/binding
    if (m_roster.entry(sd) != nullptr) m_core.setPeerHeardMs(now);
    for (const bus::EvRosterTransition& tr : transitions)
    {
        // note() emits -> ALIVE only: from STALE a plain recovery (journal
        // line, no event), from LOST a "back" (catch-up + sys.peer_back)
        if (tr.from != bus::EvPeerState::LOST)
        {
            journalAppend("ROSTER " + tr.party_id + " alive" +
                          (tr.role.empty() ? "" : " role=" + tr.role));
            continue;
        }
        journalAppend("ROSTER " + tr.party_id + " back" +
                      (tr.role.empty() ? "" : " role=" + tr.role));
        m_bus.onPartyBack(tr.party_id);        // P4A-05 catch-up resends
        std::vector<SvCommand> pc = onLocalEvent("sys.peer_back",
            {{"party", tr.party_id}, {"role", tr.role}}, now);
        cmds.insert(cmds.end(), pc.begin(), pc.end());
    }
}


void CSupervisor::rosterTickLocked (const int64_t now,
                                    std::vector<SvCommand>& cmds)
{
    const bus::EvBusContext ctx = busContextLocked();
    const SvEngineState st = m_core.engineState();
    const bool ready = (st == SvEngineState::READY);
    // the peer table is scoped to the operation (oh): a new run keeps
    // the peers so one that vanished before START still turns LOST
    m_roster.setScope(ctx.fleet_active ? ctx.operation_hash : "", ctx.run_id, ctx.self_party_id,
                      ready);

    // peer state sweep: ROSTER journal lines + the local sys.peer_*
    // events on the lost/back edges
    for (const bus::EvRosterTransition& tr : m_roster.tick(now))
    {
        journalAppend("ROSTER " + tr.party_id + " " +
                      (tr.to == bus::EvPeerState::LOST ? "lost" :
                       tr.to == bus::EvPeerState::STALE ? "stale" :
                       tr.from == bus::EvPeerState::LOST ? "back" :
                       "alive") +
                      (tr.role.empty() ? "" : " role=" + tr.role));
        if (tr.to == bus::EvPeerState::LOST)
        {
            std::vector<SvCommand> pc = onLocalEvent("sys.peer_lost",
                {{"party", tr.party_id}, {"role", tr.role}}, now);
            cmds.insert(cmds.end(), pc.begin(), pc.end());
        }
        else if (tr.to == bus::EvPeerState::ALIVE &&
                 tr.from == bus::EvPeerState::LOST)
        {
            m_bus.onPartyBack(tr.party_id);    // P4A-05 catch-up resends
            std::vector<SvCommand> pc = onLocalEvent("sys.peer_back",
                {{"party", tr.party_id}, {"role", tr.role}}, now);
            cmds.insert(cmds.end(), pc.begin(), pc.end());
        }
    }

    // send side: while READY/RUNNING/PAUSED (a paused unit still
    // announces itself or its peers mark it lost); never before the
    // package or after COMPLETED/STOPPED
    const bool rostering = ctx.fleet_active &&
        (ready || st == SvEngineState::RUNNING ||
         st == SvEngineState::PAUSED);
    if (!rostering)
    {
        m_roster_signature.clear();
        m_world_model_diverge_since.clear();
        m_world_model_diverged.clear();
        m_fact_diverge_since.clear();
        m_fact_diverged.clear();
        m_phase_diverge_since = -1;   // P4A-11: no rostering = no majority
        m_phase_diverged = false;
        m_phase_diverge_majority.clear();
        return;
    }
    // P4A-08: digest mismatch watch - only in a live run (READY carries
    // the previous run's table and accepts peers of any run)
    if (st == SvEngineState::RUNNING || st == SvEngineState::PAUSED)
    {
        wmDivergenceLocked(now);
        // P4A-11: our phase vs the alive-peers majority (diagnostic)
        phaseDivergenceLocked(now, ctx);
    }
    else
    {
        m_world_model_diverge_since.clear();
        m_world_model_diverged.clear();
        m_phase_diverge_since = -1;
        m_phase_diverged = false;
        m_phase_diverge_majority.clear();
    }
    // P4F-03: the fact watch runs in READY too - a late unit starts
    // catching up on peer facts before START commits
    factDivergenceLocked(now);
    factSyncTickLocked(now, ctx);
    // P4A-11: the phase + op-end ride the signature - entering a phase
    // or ending the op sends a change-burst roster at once
    const std::string sig = std::string(svEngineStateName(st)) + "|" +
                            m_core.activeMissionId() + "|" +
                            svMissionStateName(m_core.missionState()) +
                            "|" + m_core.phaseId() +
                            (m_core.opEnded() ? "|e" : "");
    const bool changed = sig != m_roster_signature;
    m_roster_signature = sig;
    const int64_t period = (int64_t) (1000.0 / m_cfg_roster_rate_hz);
    if (changed && now - m_roster_burst_ms >= SV_ROSTER_CHANGE_MS)
    {
        m_roster_burst_ms = now;
        m_roster_next_ms  = now + period;
        rosterSendLocked(now, ctx);
    }
    else if (changed)
    {
        // throttled (5/s): the change still goes out at the end of the
        // window instead of waiting a whole roster period
        m_roster_next_ms = std::min(m_roster_next_ms,
                                    m_roster_burst_ms + SV_ROSTER_CHANGE_MS);
    }
    else if (now >= m_roster_next_ms)
    {
        m_roster_next_ms = now + period;
        rosterSendLocked(now, ctx);
    }
}


void CSupervisor::rosterSendLocked (const int64_t now,
                                    const bus::EvBusContext& ctx)
{
    de::CAndruavUnitMe& me = de::CAndruavUnitMe::getInstance();
    const ANDRUAV_UNIT_INFO&     ui  = me.getUnitInfo();
    const ANDRUAV_UNIT_LOCATION& loc = me.getUnitLocationInfo();

    const int clock_quality = m_clock.clockQuality(now);
    // compact on purpose (a heartbeat every 5 s to every peer): the op
    // hash travels short, values are rounded, and fields at their default
    // are left out - receivers read a missing bat as -1, fly/arm as
    // false, mis/mst as none, hz as 0.2, t/terr as "no fleet time"
    Json_de ms = {{"v", 1}, {"op", ctx.operation_name},
                  {"oh", bus::evOhShort(ctx.operation_hash)},
                  {"run", ctx.run_id}, {"src", ctx.self_party_id}, {"role", ctx.role},
                  {"st",  svEngineStateName(m_core.engineState())},
                  {"tq",  clock_quality}};
    const std::string mis = m_core.activeMissionId();
    if (!mis.empty())
    {
        ms["mis"] = mis;
        ms["mst"] = svMissionStateName(m_core.missionState());
    }
    // P4A-11: the operation phase + end ride the roster - peers compare
    // progress (PHASE_DIVERGE) and the GCS shows the phase banner
    if (!m_core.phaseId().empty()) ms["ph"] = m_core.phaseId();
    if (m_core.opEnded()) ms["oend"] = true;
    if (m_health_battery_pct >= 0) ms["bat"] = m_health_battery_pct;
    if (ui.is_flying) ms["fly"] = true;
    if ((ui.armed_status & 0x02) != 0) ms["arm"] = true;
    // our send rate: receivers derive stale/lost from it
    if (m_cfg_roster_rate_hz != bus::CEvRoster::EV_ROSTER_HZ_DEFAULT)
        ms["hz"] = m_cfg_roster_rate_hz;
    if (clock_quality >= 1)
    {
        ms["t"]    = m_clock.nowFleet(now);
        ms["terr"] = m_clock.errMs(now);
    }
    // pos [lat,lng,alt_rel_m] - static units report the configured
    // "baselocation" through the same field (SU-03); 1e-7 deg (the wire
    // resolution), 0.1 m, whole degrees
    if (loc.is_valid)
    {
        ms["pos"] = {loc.latitude / 1e7, loc.longitude / 1e7,
                     loc.altitude_relative == INT32_MIN ? 0.0
                          : std::round(loc.altitude_relative * 0.01) / 10.0};
        if (loc.yaw != 65535) ms["hdg"] = (int) std::lround(loc.yaw * 0.01);
    }
    // cap: 16-hex of the sha256 over this unit's sorted namespaces
    {
        std::vector<std::string> ns =
            de::comm::CCapabilityRegistry::getInstance().namespaces();
        std::sort(ns.begin(), ns.end());
        std::string joined;
        for (const std::string& n : ns) { joined += n; joined += '|'; }
        ms["cap"] = svSha256Hex(joined).substr(7, 16);
    }
    // P4A-08: the world-model digest - 16-hex of sha256 over the sorted
    // tid:state:member_count lines; peers journal WM_DIVERGE on a
    // sustained mismatch
    ms["wm"] = wmDigestLocked();
    // P4F-03: fact coverage - fx = 16-hex sha256 over the canonical
    // "src:lo-hi,..." text, fn = facts held. Both omitted when fn == 0
    // (compact form; + <= 40 B otherwise)
    {
        const int64_t fn = m_facts.cover().count();
        if (fn > 0)
        {
            ms["fx"] = factDigestLocked();
            ms["fn"] = fn;
        }
    }
    // SU: the active sensor-lane missions ride the roster as "sensors"
    {
        const Json_de sensors = m_sensor_lane.statusSensors(now);
        if (sensors.is_array() && !sensors.empty())
        {
            Json_de missions = Json_de::array();
            for (const Json_de& s : sensors)
                if (s.contains("m")) missions.push_back(s["m"]);
            if (!missions.empty()) ms["sensors"] = missions;
        }
    }
    m_bus_send_queue.push(bus::EvSendPrio::EVENT,
                     Json_de{{"mt", TYPE_AndruavMessage_DE_ROSTER},
                             {"tg", ANDRUAV_PROTOCOL_SENDER_ALL},
                             {"ms", std::move(ms)}});
}


// -------------------------------------------- P4A-07 clock (T2-T4)

void CSupervisor::clockJournalLocked (const int64_t now)
{
    // CLOCK.md T4: "CLOCK tq=<n> err_ms=<e> fleet_minus_unix_ms=<d>
    // [gps_ms=<g>]" - gps_ms is the FC's SYSTEM_TIME unix ms, carried
    // for comparison only (GPS is never a clock source)
    const int64_t fleet = m_clock.nowFleet(now);
    const int64_t unix_ms = (int64_t) std::chrono::duration_cast<
        std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
    std::string line = "CLOCK tq=" + std::to_string(m_clock.clockQuality(now)) +
        " err_ms=" + std::to_string(m_clock.errMs(now)) +
        " fleet_minus_unix_ms=" + std::to_string(fleet - unix_ms);
    if (m_health_gps_ms > 0)
        line += " gps_ms=" + std::to_string(m_health_gps_ms);
    journalAppend(line);
}


void CSupervisor::clockTickLocked (const int64_t now)
{
    const int clock_quality = m_clock.clockQuality(now);
    if (clock_quality != m_clock_quality_last)
    {
        m_clock_quality_last = clock_quality;
        clockJournalLocked(now);            // every tq change (T4)
        m_clock_log_ms = now;
        return;
    }
    // every 60 s while running (RUNNING/PAUSED = a live run)
    const SvEngineState st = m_core.engineState();
    if ((st == SvEngineState::RUNNING || st == SvEngineState::PAUSED) &&
        now - m_clock_log_ms >= SV_CLOCK_LOG_MS)
    {
        m_clock_log_ms = now;
        clockJournalLocked(now);
    }
}


bool CSupervisor::pingTickLocked (const int64_t now)
{
    // CLOCK.md T2.2: a burst of 3 pings on connect + every 2 min; the
    // burst id groups the samples so the clock keeps the min round trip
    if (m_ping_burst_left <= 0)
    {
        if (now < m_ping_next_burst) return false;
        ++m_ping_burst_id;
        m_ping_burst_left = SV_PING_BURST_N;
        m_ping_burst_next = now;
        m_ping_next_burst = now + SV_PING_BURST_MS;
    }
    if (now < m_ping_burst_next) return false;
    --m_ping_burst_left;
    m_ping_burst_next = now + SV_PING_BURST_GAP_MS;
    return true;                            // send one burst ping
}


bool CSupervisor::onModuleEvent (const std::string& d, const Json_de& payload,
                                 const std::string& sender,
                                 const bool allow_fleet)
{
    if (!isV2()) return false;

    // P4A-04: a package-declared local module event republishes as a
    // fleet 1090 envelope sourced to this unit (publish() delivers it
    // locally once); an undeclared one stays on the local path. Only
    // inside a run (outside one there is no run id to scope it to), and
    // never for an intermodule-only message (the module kept it local).
    const std::string name = svEventLatchName(d);
    bool republish = false;
    std::string op;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const SvEngineState st = m_core.engineState();
        republish = bus::evShouldRepublish(
            allow_fleet, m_bus.isActive(),
            st == SvEngineState::RUNNING || st == SvEngineState::PAUSED,
            m_core.package().declaresEvent(name));
        op = m_core.package().operation_name;
    }
    if (!republish)
    {
        onExternalEvent(d, payload, sender);
        return false;
    }
    std::string eid;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const Json_de wire = m_bus.publish(name, payload);
        if (wire.contains("ms")) eid = wire["ms"].value("id", std::string());
    }
    drainBus();
    // a v1-named event must still reach v1 units as Sync_EventFire; we
    // send that twin ourselves (tagged so fleet peers skip it) instead of
    // letting the caller rebroadcast the module's untagged original
    const std::string wire_name = svEventWireName(name);
    if (bus::evRepublishNeedsTwin(name, wire_name))
        sendLegacyEventTwin(wire_name, eid, op, payload, eid);
    return true;
}


bool CSupervisor::isFleetTwin (const Json_de& cmd) const
{
    // a Sync_EventFire carrying "eid" is the legacy twin of a 1090
    // envelope: a fleet unit gets the envelope itself (validated,
    // deduped) and must not deliver the event a second time
    if (!cmd.is_object() || !cmd.contains("eid")) return false;
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    return bus::evIsFleetTwin(m_core.hasPackage() &&
                              m_core.package().has_fleet, cmd);
}


void CSupervisor::sendLegacyEventTwin (const std::string& wire_name,
                                       const std::string& nonce,
                                       const std::string& op,
                                       const Json_de& payload,
                                       const std::string& eid)
{
    Json_de ms = {{"d", wire_name}, {"n", nonce}, {"sc", op},
                  {"ed", payload}};
    if (!eid.empty()) ms["eid"] = eid;
    de::andruav_servers::CAndruavCommServerManager::getInstance().API_sendCMD(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL_AGENTS),
        TYPE_AndruavMessage_Sync_EventFire, ms);
}


void CSupervisor::onGeofenceHit ()
{
    if (!isV2()) return;
    std::vector<SvCommand> cmds;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        cmds = m_core.onGeofenceHit(nowMs());
    }
    execCommands(cmds);
}


void CSupervisor::onGcsSeen ()
{
    if (!isV2()) return;
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    m_status_dirty = true;
}


bool CSupervisor::shouldBlockServerMessage (const int message_type,
                                            const std::string& sender,
                                            const Json_de& message)
{
    // nav-adapter + Phase-3 capability messages are intermodule-only -
    // never from the server (the same list is checked again in
    // CUavosModulesManager::processIncommingServerMessage for module-bound
    // traffic). A server-side CAPABILITY_INVOKE would bypass
    // the permission map and the Supervisor entirely (README E7).
    if (svIsIntermoduleOnlyMessageType(message_type))
    {
        return true;
    }

    // C-WP (RemoteExecute CLEAR_WAY_POINTS) rewrites the FC mission just
    // like a W-WP upload - same rules
    const bool is_clear =
        (message_type == TYPE_AndruavMessage_RemoteExecute) &&
        message.is_object() && message.contains(ANDRUAV_PROTOCOL_MESSAGE_CMD) &&
        message[ANDRUAV_PROTOCOL_MESSAGE_CMD].is_object() &&
        message[ANDRUAV_PROTOCOL_MESSAGE_CMD].value("C", -1) == RemoteCommand_CLEAR_WAY_POINTS;

    if (message_type != TYPE_AndruavMessage_UploadWayPoints &&
        message_type != TYPE_AndruavMessage_Upload_DE_Mission &&
        !is_clear)
    {
        return false;
    }

    if (!isV2()) return false;

    const bool from_server = (sender == ANDRUAV_PROTOCOL_SENDER_COMM_SERVER);

    if (isV2Loading())
    {
        journalAppend("mission upload rejected: v2 package load in progress");
        if (!from_server)
            errorToGcs("v2 package load in progress - mission upload rejected");
        return true;
    }

    if (isV2Running())
    {
        if (from_server)
        {
            journalAppend("saved cloud mission ignored: v2 package loaded (running)");
            errorToGcs("saved cloud mission ignored: v2 package loaded",
                       NOTIFICATION_TYPE_WARNING);
        }
        else
        {
            journalAppend(std::string("mission ") + (is_clear ? "clear" : "upload") +
                          " rejected: v2 run active");
            errorToGcs(std::string("v2 run active - stop the run first (mission ") +
                       (is_clear ? "clear" : "upload") + " rejected)");
        }
        return true;
    }

    if (from_server)
    {
        // a replayed saved-task must never unload v2 (P1F-03, README D10)
        journalAppend("saved cloud mission ignored: v2 package loaded");
        errorToGcs("saved cloud mission ignored: v2 package loaded",
                   NOTIFICATION_TYPE_WARNING);
        return true;
    }

    // v2 loaded but idle and a real GCS uploaded a v1 mission: hand the FC
    // mission back to v1 BEFORE the upload is forwarded to de_mavlink.
    std::vector<SvCommand> cmds;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        cmds = m_core.onPackageUnloaded();
        resetSensorLane();
        m_bus.resetAll();           // P4A-04: fleet state dies with it
        m_roster.clear();           // P4A-07: peers die with it
        wmResetLocked();            // P4A-08: the model (+ its log) too
        factsResetLocked();         // P4F-03: coverage + sync too
        opResetLocked();            // P4A-09: binding/sched die with it
        m_resync.active = false;    // P2-11
    }
    deletePackageFile();
    deleteRunFile();
    journalAppend(std::string(is_clear ? "FC mission clear" : "v1 upload") +
                  " received - v2 package unloaded, engine v1");
    execCommands(cmds);   // NavUnload reaches de_mavlink before the upload
    return false;
}


void CSupervisor::onTick ()
{
    if (!m_initialized) return;

    const int64_t now = nowMs();
    std::vector<SvCommand> cmds;
    bool load_timed_out = false;
    bool persist_now = false;
    bool probe_hello = false;
    bool status_now = false;
    bool ping_now = false;          // P4A-07: a burst ping is due
    WmLogFlush wm_flush;            // P4A-08: log lines to write
    int64_t ping_bid = 0;
    std::string journal_target;
    int64_t journal_from = 0;
    std::string op_fire_run, op_fire_mission, op_fire_sender; // P4A-09
    Json_de resync_saved;                       // SU-02: restore the lane on abort
    // P3-03: {id, module_id, invoke_ms} needing a same-id resend this tick
    std::vector<std::tuple<std::string, std::string, Json_de>> invoke_resends;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        // P4A-10: fresh cond inputs - the fleet clock snapshot both
        // lanes evaluate time_at/at_ms against, and our party id for
        // the peers view's no-binding fallback
        m_gate_peers.self_party_id = de::CAndruavUnitMe::getInstance()
                                    .getUnitInfo().party_id;
        m_core.setFleetClock(m_clock.clockQuality(now), m_clock.offset());
        m_sensor_lane.setFleetClock(m_clock.clockQuality(now), m_clock.offset());
        // P4A-11: fleet comm_lost = server down AND silent peers - the
        // core's tick reads the roster's freshest rx stamp
        m_core.setPeerHeardMs(m_roster.lastHeardMs());
        cmds = m_core.onTick(now);
        // SU-02: the sensor lane ticks with the engine - step deadlines,
        // repeat pacing, suspended-slot rechecks. Runs in PAUSED too:
        // a nav pause never touches the sensor lane
        {
            std::vector<SvCommand> sc = m_sensor_lane.onTick(now);
            if (!sc.empty())
            {
                cmds.insert(cmds.end(), sc.begin(), sc.end());
                m_persist_dirty = true;
            }
        }
        if (m_load_pending.active && now > m_load_pending.deadline_ms)
        {
            m_load_pending.active = false;
            load_timed_out = true;
            cmds.push_back(SvCommand::journal("nav load timed out"));
        }

        // P2-08: an upload_start whose result never arrives (the adapter
        // itself bounds the action at 20 s, so past the deadline the
        // result was lost) must not leave the seq-report drop gate stuck
        // forever - release it so the FC's reports flow again. m_loaded_segment
        // may be stale now; the desync check on the next report decides.
        if (m_upload_pending.active && now > m_upload_pending.deadline_ms)
        {
            m_upload_pending.active = false;
            cmds.push_back(SvCommand::journal(
                "upload_start result lost - dropping pending upload flag"));
        }

        // P2-11: while waiting for de_mavlink's hello, probe the adapter
        // once a second - an unknown action answers with sendHello, so a
        // de_comm restart re-discovers the module even when no fresh
        // registration ack is due
        if (m_resync.active && m_resync.stage == 1 &&
            now - m_resync.last_probe_ms >= 1000)
        {
            m_resync.last_probe_ms = now;
            probe_hello = true;
        }

        // P2-11: the boot re-sync stalls get bounded here - hello,
        // check result and FC-state waits each own a deadline
        if (m_resync.active && now > m_resync.deadline_ms)
        {
            if (m_resync.stage == 1)
            {
                std::vector<SvCommand> fc = m_core.onAdapterFault(
                    "de_mavlink not available (no nav-adapter hello in 30 s)");
                cmds.insert(cmds.end(), fc.begin(), fc.end());
            }
            else
            {
                // stage 2 (no check result) or 3 (no usable FC state) -
                // park the restored run for the operator
                const std::string why = (m_resync.stage == 2)
                                      ? "resync:no_check_result"
                                      : "resync:no_fc_report";
                std::vector<SvCommand> rc = m_core.onRestoreRun(
                    m_resync.saved, m_resync.fc_mode, m_resync.armed,
                    m_resync.flying, m_resync.current_seq, why, now);
                cmds.insert(cmds.end(), rc.begin(), rc.end());
            }
            resync_saved = m_resync.saved;
            m_resync.active = false;
        }

        // pre-start FC mission check never answered
        if (m_start_check.active && now > m_start_check.deadline_ms)
        {
            const bool op_reply = m_start_check.op_reply;
            const std::string who = m_start_check.sender;
            const std::string run = m_start_check.run_id;
            m_start_check.active = false;
            if (op_reply)
                opReply(who, svOpReplyFail(run, "FC mission check timed out"));
            cmds.push_back(SvCommand::error("start refused: FC mission check timed out"));
        }

        // P4A-09: a scheduled fleet START fires on the fleet clock (or
        // on the local clock for the start_in_ms fallback, tq 0)
        if (m_op_sched.active)
        {
            const bool due = m_op_sched.relative
                ? (now >= m_op_sched.fire_at_mono_ms)
                : (m_clock.nowFleet(now) >= m_op_sched.start_fleet_ms);
            if (due)
            {
                op_fire_run     = m_op_sched.run_id;
                op_fire_mission = m_op_sched.mission;
                op_fire_sender  = m_op_sched.sender;
                m_op_sched.active = false;
            }
        }

        // P3-03: pending capability invokes - one resend at dl+2 s, then
        // ACTION_TIMEOUT. The sends happen after the lock is released.
        {
            std::vector<std::string> resend, timed_out;
            m_invokes.tick(now, resend, timed_out);
            for (const std::string& id : resend)
            {
                const SvPendingInvoke* p = m_invokes.find(id);
                if (p == nullptr) continue;
                invoke_resends.push_back({id, p->module_id, p->invoke_ms});
                cmds.push_back(SvCommand::journal("ACTION_RETRY " + id));
            }
            for (const std::string& id : timed_out)
            {
                m_timed_out_ids.insert(id);
                while (m_timed_out_ids.size() > 256)
                    m_timed_out_ids.erase(m_timed_out_ids.begin());
                cmds.push_back(SvCommand::journal("ACTION_TIMEOUT " + id));
                // SU-02: a sensor do's invoke timed out - the step's
                // on_error policy runs now, not at its own deadline
                if (id.find(":s:") != std::string::npos)
                {
                    std::vector<SvCommand> sc =
                        m_sensor_lane.onActionResult(id, false,
                                                     "invoke timed out", now);
                    cmds.insert(cmds.end(), sc.begin(), sc.end());
                }
            }
        }

        // P3-03: capability dispatch state is package-scoped - drop it
        // lazily once the package goes away (unload paths all lead here)
        if (!m_core.hasPackage() &&
            (!m_invokes.empty() || !m_module_state_seen.empty()))
        {
            m_invokes.clear();
            m_module_state_seen.clear();
            m_module_state_journal_ms.clear();
        }

        // P4A-04: bus housekeeping - flush held events past the 2 s gap
        // window (a lost seq range journals BUS_GAP), expire pre-START
        // arrivals, and coalesce the seq counter into run-state writes
        m_bus.onTick();
        if (m_bus.consumeDirty()) m_persist_dirty = true;

        // P4A-08 W8: one recompute per tick for whatever arrived since
        if (m_world_model_dirty)
        {
            m_world_model_dirty = false;
            wmRecomputeLocked(now, cmds);
        }
        wmHeldUpdatesLocked(now, cmds);
        wm_flush = wmTakeLogLocked();

        // P4A-07: the roster (peer stale/lost sweep + the sv_roster_hz
        // send), the fleet clock journal, and the ping-burst schedule
        // all ride the same heartbeat
        rosterTickLocked(now, cmds);
        clockTickLocked(now);
        if (pingTickLocked(now))
        {
            ping_now = true;
            ping_bid = m_ping_burst_id;
        }

        // P2-11: coalesced run-state write - at most 5/s, latest wins
        if (m_persist_dirty && now - m_persist_last_ms >= SV_PERSIST_MIN_MS)
        {
            m_persist_dirty = false;
            m_persist_last_ms = now;
            persist_now = true;
        }

        // P2-12: status pacing - change bursts coalesce to <= 5/s; a
        // heartbeat keeps a live run's panel fresh every 5 s
        const SvEngineState st = m_core.engineState();
        const bool live = (st == SvEngineState::RUNNING ||
                           st == SvEngineState::PAUSED);
        if ((m_status_dirty || (live &&
                now - m_status_last_ms >= SV_STATUS_HEARTBEAT_MS)) &&
            now - m_status_last_ms >= SV_STATUS_MIN_MS)
        {
            m_status_dirty = false;
            m_status_last_ms = now;
            status_now = true;
        }

        // P2-12: a deferred journal page request (1 msg per 200 ms)
        if (m_journal_req.pending && now >= m_journal_req.due_ms)
        {
            m_journal_req.pending = false;
            m_journal_last_send_ms = now;
            journal_target = m_journal_req.target;
            journal_from = m_journal_req.from;
        }

        // P2-12: background journal fsync, at most once a second
        journalFileFlush(now);
    }

    if (!op_fire_run.empty())
    {
        // P4A-09: the coordinated START fires - startRunNow re-checks
        // engine/armed once more; the answer rides 1094
        startRunNow(op_fire_sender, op_fire_mission, op_fire_run);
        bool running = false;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            running = m_core.engineState() == SvEngineState::RUNNING;
        }
        opReply(op_fire_sender, running ? svOpReplyStarted(op_fire_run)
                                        : svOpReplyFail(op_fire_run,
                                                        "start refused"));
    }
    if (status_now) sendStatus();
    if (ping_now)
    {
        // main OR local link - never both (main.cpp strict policy);
        // each API_pingServer no-ops unless its socket is REGISTERED
        de::andruav_servers::CAndruavCommServer::getInstance()
            .API_pingServer(ping_bid);
        de::andruav_servers::CAndruavCommServerLocal::getInstance()
            .API_pingServer(ping_bid);
    }
    if (!journal_target.empty())
        sendJournalPage(journal_target, journal_from);
    if (persist_now) persistRunFileNow();
    wmWriteLog(wm_flush);               // P4A-08: append-log I/O, no lock
    drainBus();                         // P4A-04: due events deliver here
    if (probe_hello) sendNavAction({{"a", "hello"}});
    if (load_timed_out)
    {
        rollbackPackageFile();
        errorToGcs("FC mission load timed out - package not loaded");
        opPrepareDone(false, "nav load timed out");   // P4A-09
    }
    execCommands(cmds);
    if (resync_saved.is_object()) restoreSensorLane(resync_saved);

    // P3-03: resend timed-out invokes verbatim (same id - the module
    // dedupes a duplicate delivery); a dead owner just drops out, the
    // pending entry still hits its second deadline -> ACTION_TIMEOUT
    for (const auto& r : invoke_resends)
    {
        de::comm::CUavosModulesManager::getInstance().sendIntermoduleToModule(
            std::get<1>(r), TYPE_AndruavMessage_CAPABILITY_INVOKE,
            std::get<2>(r));
    }
}


// ---------------------------------------------------------- commands

void CSupervisor::execCommands (const std::vector<SvCommand>& cmds)
{
    for (const SvCommand& c : cmds)
    {
        switch (c.kind)
        {
            case SvCmdKind::NAV_LOAD:
            {
                Json_de items = Json_de::array();
                for (const SvFcItem& it : c.items)
                    items.push_back({{"c", it.command},
                                     {"ft", it.frame},
                                     {"mv", Json_de::array({it.params[0], it.params[1], it.params[2],
                                                            it.params[3], it.params[4], it.params[5],
                                                            it.params[6]})}});
                sendNavAction({{"a", "load"}, {"id", c.nav_id},
                               {"hash", c.hash}, {"items", items}});
            }
            break;

            case SvCmdKind::NAV_GOTO:
            {
                // P2-08: the core speaks package seqs; in paged mode a
                // target inside the loaded segment is a rebased "goto",
                // outside it is an "upload_start" of the target mission's
                // segment. A target outside every segment is a desync
                // bug -> FAULT with no FC command.
                Json_de ms;
                std::vector<SvCommand> fault_cmds;
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    const SvNavPlan plan = svNavPlanForSeq(
                        m_core.package(), m_paged, m_loaded_segment, c.seq);
                    if (plan.upload)
                    {
                        m_upload_pending = {true, c.nav_id,
                                            svSegmentFor(*plan.mission), c.seq,
                                            nowMs() + SV_LOAD_TIMEOUT_MS};
                        // P2-10: the adapter holds LOITER/BRAKE during the
                        // upload - those mode reports are expected
                        m_core.noteUploadStartInFlight();
                        journalAppend("paged upload_start: mission " +
                                      plan.mission->id + " seqs " +
                                      std::to_string(plan.mission->seg_start) + "-" +
                                      std::to_string(plan.mission->seg_end) +
                                      " start fc " + std::to_string(plan.fc_seq));
                        ms = {{"a", "upload_start"}, {"id", c.nav_id},
                              {"items", fcItemsJson(m_core.package(),
                                                    plan.mission->seg_start,
                                                    plan.mission->seg_end)},
                              {"start", plan.fc_seq}, {"fail", "rtl"}};
                    }
                    else if (plan.fc_seq >= 1)
                    {
                        ms = {{"a", "goto"}, {"id", c.nav_id},
                              {"seq", plan.fc_seq}, {"auto", c.auto_mode}};
                    }
                    else
                    {
                        fault_cmds = m_core.onAdapterFault(
                            "nav target pkg seq " + std::to_string(c.seq) +
                            " outside every segment");
                    }
                }
                if (!fault_cmds.empty())
                {
                    execCommands(fault_cmds);
                    break;
                }
                if (ms.is_null()) break;
                sendNavAction(ms);
            }
            break;

            case SvCmdKind::NAV_MODE:
                // P2-10: explicit mode command - {a:"mode", m:"rtl"|"land"|
                // "loiter"}; the adapter acks once the mode is reported
                sendNavAction({{"a", "mode"}, {"id", c.nav_id},
                               {"m", c.name}});
                break;

            case SvCmdKind::NAV_HOLD:
                sendNavAction({{"a", "hold"}, {"id", c.nav_id}});
                break;

            case SvCmdKind::NAV_UNLOAD:
            {
                bool needs_fcb = true;
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    m_paged = false;
                    m_loaded_segment = SvLoadedSegment();
                    m_upload_pending.active = false;
                    m_core.setPagedUploads(false);
                    needs_fcb = m_package_needs_fc;
                }
                // SU-02: a static package has no nav adapter to unload
                if (needs_fcb)
                    sendNavAction({{"a", "unload"}, {"id", c.nav_id}});
            }
            break;

            case SvCmdKind::NAV_UPLOAD_START:
                // unreachable: the core emits NAV_GOTO for every activation
                // target; paged translation happens in the NAV_GOTO branch
                journalAppend("BUG: NAV_UPLOAD_START emitted directly");
                break;

            case SvCmdKind::NAV_GUIDED:
            {
                // P2-09: c.payload carries {k,lat,lng,alt,r,max_s,lease_s};
                // c.on_end_seq is the resume target as a PACKAGE seq -
                // translate to an FC seq (paged mode may fall back to
                // "rtl" when the resumed segment is not loaded)
                Json_de ms = c.payload;
                ms["a"] = "guided";
                ms["id"] = c.nav_id;
                if (!ms.contains("lease_s")) ms["lease_s"] = 3;
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    std::string note;
                    Json_de on_end = svGuidedOnEnd(m_core.package(), m_paged,
                                                   m_loaded_segment, c.on_end_seq, note);
                    if (!note.empty())
                        journalAppend("guided on_end: " + note);
                    if (!on_end.is_object())
                        // rtl/hold resolved - the FC will not be in AUTO
                        // at a resume seq; the core parks on guided-end
                        m_core.noteGuidedOnEndResolved(
                            on_end.is_string() ? on_end.get<std::string>()
                                               : "rtl");
                    ms["on_end"] = on_end;
                }
                sendNavAction(ms);
            }
            break;

            case SvCmdKind::NAV_GUIDED_LEASE:
                sendNavAction({{"a", "lease"}, {"id", c.nav_id}});
                break;

            case SvCmdKind::NAV_GUIDED_END:
                sendNavAction({{"a", "guided_end"}, {"id", c.nav_id}});
                break;

            case SvCmdKind::DISPATCH_ACTION:
                // SU-02: row_index<0 marks a sensor do/on_exit - the
                // action name rides in c.action, no manifest row
                if (c.row_index < 0)
                    dispatchSensorAction(c);
                else
                    dispatchActionRow(c);
                break;

            case SvCmdKind::SENSOR_ACTIVATE:
            {
                // SU-02: a sensor mission activation (op.start pick,
                // nav branch, operator activate) routes to the lane
                std::vector<SvCommand> sc;
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    if (m_core.hasPackage())
                    {
                        const auto it = m_core.package().missions.find(c.name);
                        if (it != m_core.package().missions.end() &&
                            it->second.is_sensor)
                        {
                            m_sensor_stopped = false;
                            sc = m_sensor_lane.onActivate(it->second,
                                c.text,
                                c.payload.is_object() ? c.payload
                                                      : Json_de::object(),
                                nowMs());
                            if (!sc.empty()) m_persist_dirty = true;
                        }
                    }
                }
                execCommands(sc);
            }
            break;

            case SvCmdKind::NAV_ACTIVATE:
            {
                // SU-02: a sensor branch into a flight mission - the nav
                // core applies the usual trigger rules (priority, armed)
                std::vector<SvCommand> nc;
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    nc = m_core.onActivateMission(c.name, nowMs());
                }
                execCommands(nc);
            }
            break;

            case SvCmdKind::EMIT_EVENT:
                emitEvent(c);
                break;

            case SvCmdKind::JOURNAL:
                journalAppend(c.text);
                break;

            case SvCmdKind::STATUS:
                // P2-12: coalesced to <= 5/s on the tick - state bursts
                // (activation -> confirm -> first seq) collapse into one
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    m_status_dirty = true;
                }
                break;

            case SvCmdKind::ERROR_CMD:
                journalAppend("error: " + c.text);
                errorToGcs(c.text);
                break;

            case SvCmdKind::PERSIST:
                // P2-11: the core changed run state - coalesced atomic
                // rewrite of de_run_file (or the terminal/clear path)
                onPersistRequest();
                break;
        }
    }

    // SU-02: a batch may have left the engine terminal (stop, fault,
    // completed, unload) - the sensor lane runs its on_exit once
    sensorStopIfTerminal();
}


void CSupervisor::sendNavAction (const Json_de& ms)
{
    // intermodule envelope: de_mavlink only accepts NAV_ADAPTER_ACTION when
    // ty == "uv" and a module key is present (P2-04).
    Json_de msg = {
        {INTERMODULE_ROUTING_TYPE, CMD_TYPE_INTERMODULE},
        {INTERMODULE_MODULE_KEY, SV_MODULE_KEY},
        {ANDRUAV_PROTOCOL_MESSAGE_TYPE, TYPE_AndruavMessage_NAV_ADAPTER_ACTION},
        {ANDRUAV_PROTOCOL_MESSAGE_CMD, ms}
    };
    const std::string text = msg.dump();
    de::comm::CUavosModulesManager::getInstance().processIncommingServerMessage(
        std::string(), TYPE_AndruavMessage_NAV_ADAPTER_ACTION,
        text.c_str(), text.length(), SV_MODULE_KEY);
}


void CSupervisor::dispatchActionRow (const SvCommand& c)
{
    const SvRow* row;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        row = m_core.package().rowAt(c.row_index);
    }
    if (row == nullptr)
    {
        journalAppend("action row " + std::to_string(c.row_index) + " vanished");
        return;
    }

    // P3-03 dispatch order: a registry advert for <ns>.<act> wins a 6543
    // invoke to the owning module; else the Phase-2 legacy bridge; else
    // the action is unavailable - journal, warn the GCS, mission continues
    const SvDispatchPlan plan = svPlanActionDispatch(*row, c.action_id,
                                                     SvCapRegistryView());
    execDispatchPlan(*row, plan, c.action_id);
}


void CSupervisor::dispatchSensorAction (const SvCommand& c)
{
    // SU-02: a sensor do/on_exit has no manifest row - a synthetic row
    // carries do/with into the same INVOKE/BRIDGE planning (P3-03)
    SvRow row;
    row.kind = "action";
    row.step = "sensor";
    row.extra = {{"do", c.action},
                 {"with", c.with.is_object() ? c.with : Json_de::object()}};

    const SvDispatchPlan plan = svPlanActionDispatch(row, c.action_id,
                                                     SvCapRegistryView());
    execDispatchPlan(row, plan, c.action_id);
}


void CSupervisor::execDispatchPlan (const SvRow& row, const SvDispatchPlan& plan,
                                    const std::string& action_id)
{
    if (plan.kind == SvDispatchPlanKind::INVOKE)
    {
        // track BEFORE the send - a result can never arrive "unknown" for
        // an invoke this process sent
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            m_invokes.add(action_id, plan.module_id,
                          row.extraString("do"), plan.invoke_ms,
                          plan.timeout_s, nowMs());
        }
        journalAppend("ACTION " + action_id + " " + row.extraString("do") +
                      " -> invoke on " + plan.module_id);
        if (!de::comm::CUavosModulesManager::getInstance()
                .sendIntermoduleToModule(plan.module_id,
                    TYPE_AndruavMessage_CAPABILITY_INVOKE, plan.invoke_ms))
        {
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                m_invokes.onResult(action_id);   // drop the pending entry
            }
            journalAppend("ACTION " + action_id + " failed: module " +
                          plan.module_id + " gone");
            errorToGcs("action " + row.extraString("do") + ": module " +
                       plan.module_id + " gone", NOTIFICATION_TYPE_WARNING);
            // SU-02: a sensor do fails fast - no waiting out the deadline
            if (action_id.find(":s:") != std::string::npos)
            {
                std::vector<SvCommand> sc;
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    sc = m_sensor_lane.onActionResult(action_id, false,
                            "module " + plan.module_id + " gone", nowMs());
                }
                execCommands(sc);
            }
        }
        return;
    }

    if (plan.kind == SvDispatchPlanKind::BRIDGE)
    {
        journalAppend("ACTION " + action_id + " via legacy bridge");
        dispatchLegacyAction(row, plan.bridge, action_id);
        // SU-02: the legacy bridge is fire-and-forget - a waiting sensor
        // do completes on dispatch, not on its step deadline
        if (action_id.find(":s:") != std::string::npos)
        {
            std::vector<SvCommand> sc;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                sc = m_sensor_lane.onActionResult(action_id, true, "", nowMs());
            }
            execCommands(sc);
        }
        return;
    }

    // UNAVAILABLE
    journalAppend("action " + row.extraString("do") + " unavailable: " +
                  plan.note);
    errorToGcs("action " + row.extraString("do") + " unavailable: " +
               plan.note, NOTIFICATION_TYPE_WARNING);
    if (action_id.find(":s:") != std::string::npos)
    {
        std::vector<SvCommand> sc;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            sc = m_sensor_lane.onActionResult(action_id, false,
                                              "unavailable: " + plan.note,
                                              nowMs());
        }
        execCommands(sc);
    }
}


void CSupervisor::dispatchLegacyAction (const SvRow& row, const SvActionDispatch& d,
                                        const std::string& action_id)
{
    // dispatch exactly like a v1 module command: parser first (local
    // handlers), then module forwarding, sender = self. ty:"uv" marks the
    // payload intermodule so receiving modules bypass the GCS permission
    // check - v1 injected the same tag at plan upload (extractPlanModule).
    Json_de msg = {{ANDRUAV_PROTOCOL_MESSAGE_TYPE, d.msg_type},
                   {ANDRUAV_PROTOCOL_MESSAGE_CMD, d.cmd},
                   {INTERMODULE_ROUTING_TYPE, CMD_TYPE_INTERMODULE}};
    const std::string sender = de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;

    std::cout << _LOG_CONSOLE_TEXT << "sv action " << row.extraString("do")
              << " id=" << action_id << " -> " << msg.dump() << _NORMAL_CONSOLE_TEXT_ << std::endl;

    if (d.msg_type == TYPE_AndruavMessage_RemoteExecute)
        de::andruav_servers::CAndruavParser::getInstance().parseRemoteExecuteCommand(sender, msg);
    else
        de::andruav_servers::CAndruavParser::getInstance().parseCommand(sender, d.msg_type, msg);

    const std::string text = msg.dump();
    de::comm::CUavosModulesManager::getInstance().processIncommingServerMessage(
        sender, d.msg_type, text.c_str(), text.length(), std::string());
}


void CSupervisor::emitEvent (const SvCommand& c)
{
    // P4A-11: reserved sys.* emits (sys.phase_entered, sys.op_end) are
    // LOCAL signals - they feed both lanes like a delivered envelope but
    // never ride a wire (each vehicle computes its own; the roster's
    // "ph"/"oend" carry the state to peers instead)
    if (c.name.rfind("sys.", 0) == 0)
    {
        std::vector<SvCommand> cmds;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            cmds = onLocalEvent(c.name, c.payload, nowMs());
            if (c.name == "sys.op_end")
            {
                // the lane just ran its on_exit drain (onLocalEvent);
                // A2 completion may now apply: a static package ends
                // here, a hybrid already disarmed ends here too
                m_sensor_stopped = true;
                std::vector<SvCommand> dc =
                    m_core.onOpEndLaneDrained(nowMs());
                cmds.insert(cmds.end(), dc.begin(), dc.end());
            }
        }
        execCommands(cmds);
        return;
    }

    const std::string wire_name = svEventWireName(c.name);
    const bool v1_wire = (wire_name != c.name);   // "v1.<int>" -> "<int>"

    bool fleet = false;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        fleet = m_core.hasPackage() && m_core.package().has_fleet;
    }

    std::string eid;
    if (fleet)
    {
        // P4A-04: the emit goes out as a 1090 envelope to _GD_ (units +
        // GCS event log) and is delivered locally exactly once through
        // the bus drain - the same path a remote event takes
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            const Json_de wire = m_bus.publish(c.name, c.payload);
            if (wire.contains("ms"))
                eid = wire["ms"].value("id", std::string());
        }
        drainBus();
    }
    else
    {
        // 1. local: feed the emit back into both lanes so a mission can
        //    trigger on it (a sensor emit may release a sensor gate too)
        std::vector<SvCommand> cmds;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            cmds = m_core.onEvent(c.name, c.payload, "self", nowMs());
            std::vector<SvCommand> sc =
                m_sensor_lane.onEvent(c.name, c.payload, "self", nowMs());
            if (!sc.empty())
            {
                cmds.insert(cmds.end(), sc.begin(), sc.end());
                m_persist_dirty = true;
            }
        }
        execCommands(cmds);
    }

    std::string op;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        op = m_core.package().operation_name;
    }
    Json_de ms = {{"d", wire_name}, {"n", c.nonce}, {"sc", op}, {"ed", c.payload}};

    const bus::EvEmitLegs legs = bus::evEmitLegs(fleet, v1_wire);

    // 2. own modules (needs the fixed forwardCommandsToModules) - on
    //    fleet packages too: the bus replaces only the inter-unit leg
    if (legs.to_modules)
        de::comm::CUavosModulesManager::getInstance().forwardCommandsToModules(
            TYPE_AndruavMessage_Sync_EventFire, ms);

    // 3. other units: Sync_EventFire without a fleet package; with one,
    //    only a v1-named emit also rides it (pre-P4A peers' FC gates),
    //    tagged with the envelope id so fleet peers skip the twin
    if (legs.to_units)
        sendLegacyEventTwin(wire_name, c.nonce, op, c.payload,
                            legs.tag_event_id ? eid : std::string());
}


void CSupervisor::sendStatus ()
{
    Json_de j;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const SvPackage& pkg = m_core.package();
        j["eng"] = isV2() ? "v2" : "v1";
        j["st"] = svEngineStateName(m_core.engineState());
        if (m_core.hasPackage())
        {
            j["pkg_hash"] = pkg.hash;
            j["op"] = pkg.operation_name;
            j["role"] = pkg.role;
            // the activate-able mission ids - the GCS dropdown must not
            // depend on a locally loaded op doc (home page vs planning)
            Json_de missions = Json_de::array();
            for (const auto& kv : pkg.missions)
                missions.push_back(kv.first);
            j["missions"] = missions;
            // P3-03: every "requires" namespace satisfied (registry or
            // legacy module class) - the GCS shows a badge when false
            j["caps_ok"] = missingCapabilities(pkg).empty();
            // P4A-04: the 1090 bus counters (fleet packages only - a
            // 2/2.1 package leaves the field absent so old clients see
            // an unchanged payload)
            if (pkg.has_fleet)
            {
                Json_de via = Json_de::object();
                for (const auto& kv : m_bus.m_received_via) via[kv.first] = kv.second;
                j["bus"] = {{"out", m_bus.m_events_out}, {"in", m_bus.m_events_in},
                            {"dup", m_bus.m_duplicates}, {"drop", m_bus.m_drops},
                            {"gap", m_bus.m_gaps}, {"via", via},
                            // P4A-05: delivery tracking; "sq" documents
                            // the active send path (private queue until
                            // global TASK-07 lands)
                            {"pending", m_bus.pendingEvents()},
                            {"undelivered", m_bus.undeliveredTotal()},
                            {"undel", m_bus.undeliveredJson()},
                            {"avg_delivery_ms", m_bus.avgDeliveryMs()},
                            {"sq", "bus"},
                            {"sq_len", (int64_t) m_bus_send_queue.size()},
                            {"sq_drop", m_bus_send_queue.dropped()}};
                // P4A-08 W9: the world model as this vehicle sees it -
                // the GCS warns on a vehicle-vs-vehicle divergence
                Json_de div = Json_de::array();
                for (const std::string& p : m_world_model_diverged) div.push_back(p);
                j["wm"] = {{"n", (int64_t) m_world_model.targets().size()},
                           {"det", (int64_t) m_world_model.detectionCount()},
                           {"dg", wmDigestLocked()},
                           {"div", div}};
                // P4F-02: the sticky evidence this unit holds
                j["facts"] = {{"n", (int64_t) m_core.evidence().stickyCount()},
                              {"bytes", (int64_t) m_core.evidence().stickyBytes()}};
            }
        }
        // P2-08: paged mode - the FC holds only one mission segment
        if (m_paged) j["paged"] = true;
        j["run"] = m_core.runId();
        // P4A-09: a bound-but-not-started unit still reports its
        // prepared run so a second deploy marks it busy
        if (j["run"].get<std::string>().empty() && m_op_bound)
            j["run"] = m_op_run_id;
        j["mis"] = m_core.activeMissionId();
        j["mst"] = svMissionStateName(m_core.missionState());
        // P4A-11: the operation phase, the ended flag and the majority
        // comparison for the fleet banner (compact: absent at default)
        if (!m_core.phaseId().empty()) j["ph"] = m_core.phaseId();
        if (m_core.opEnded()) j["oend"] = true;
        if (m_phase_diverged)
            j["ph_div"] = {{"maj", m_phase_diverge_majority}};
        j["step"] = m_core.currentStep();
        j["seq"] = m_core.currentSeq();
        // SU-02: sensor-lane slots for the GCS - absent on a flight-only
        // package so old clients see an unchanged payload
        if (m_core.hasPackage() && pkg.hasSensorMissions())
            j["sensors"] = m_sensor_lane.statusSensors(nowMs());
        Json_de stack = Json_de::array();
        for (const SvFrame& f : m_core.stack())
            stack.push_back({{"mis", f.mission}, {"seq", f.resume_seq}});
        j["stack"] = stack;
        j["err"] = m_core.lastError();
        // P2-10/P2-12: pause reason, last FC mode report, generic reason
        const std::string& pause = m_core.pauseReason();
        if (!pause.empty())
        {
            j["pause"] = pause;
            j["reason"] = pause;
        }
        if (m_resync.active && pause.empty())
            j["reason"] = "resync";      // P2-11: restored run not decided yet
        const std::string& fcm = m_core.fcMode();
        if (!fcm.empty()) j["fcmode"] = fcm;
        // P2-06: what the vehicle is waiting on while holding at a
        // gate/branch ({"step","event","since"}); absent otherwise
        const Json_de wait = m_core.waitStatus(nowMs());
        if (!wait.is_null()) j["wait"] = wait;
        j["t"] = (int64_t) std::time(nullptr);
        // P2-12: request replies (a:"status", GCS greeting) pace against
        // the coalesced change sends too - a send is a send
        m_status_last_ms = nowMs();
    }

    de::andruav_servers::CAndruavCommServerManager::getInstance().API_sendCMD(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
        TYPE_AndruavMessage_DE_Supervisor_Status, j);
}


void CSupervisor::sendPlan (const std::string& target, const std::string& mission)
{
    Json_de plan;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!m_core.hasPackage())
        {
            errorToGcs("plan: no v2 package loaded");
            return;
        }
        const SvPackage& pkg = m_core.package();
        // pick: the asked mission, else the active one, else op.start, else
        // the first in the package
        std::string id = mission;
        if (id.empty() || pkg.missions.find(id) == pkg.missions.end())
        {
            id = m_core.activeMissionId();
            if (id.rfind("guided:", 0) == 0 && !m_core.stack().empty())
                id = m_core.stack().back().mission;
        }
        if (id.empty() || pkg.missions.find(id) == pkg.missions.end())
        {
            id.clear();
            for (const auto& kv : pkg.missions)
                if (kv.second.trigger.type == SvTriggerType::OP_START) id = kv.first;
            if (id.empty() && !pkg.missions.empty()) id = pkg.missions.begin()->first;
        }
        const auto mit = pkg.missions.find(id);
        if (mit == pkg.missions.end())
        {
            errorToGcs("plan: package has no missions");
            return;
        }
        const SvMission& m = mit->second;
        Json_de items = Json_de::array();
        for (int seq = m.seg_start; seq >= 1 && seq <= m.seg_end &&
                                    seq <= (int) pkg.fc_items.size(); ++seq)
        {
            const SvFcItem& it = pkg.fc_items[seq - 1];
            const SvRow* row = pkg.rowBySeq(seq);
            items.push_back({{"s", seq}, {"c", it.command}, {"ft", it.frame},
                             {"mv", Json_de::array({it.params[0], it.params[1], it.params[2], it.params[3],
                                                    it.params[4], it.params[5], it.params[6]})},
                             {"k", row != nullptr ? row->kind : std::string()},
                             {"st", row != nullptr ? row->step : std::string()}});
        }
        std::string trig = "manual";
        if (m.trigger.type == SvTriggerType::OP_START) trig = "op.start";
        else if (m.trigger.type == SvTriggerType::EVENT) trig = "event:" + m.trigger.event;
        plan = {{"pkg_hash", pkg.hash}, {"mission", id}, {"trigger", trig},
                {"priority", m.priority},
                {"active", id == m_core.activeMissionId()},
                {"items", items}};
    }
    de::andruav_servers::CAndruavCommServerManager::getInstance().API_sendCMD(
        target.empty() ? std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS) : target,
        TYPE_AndruavMessage_DE_Supervisor_Status, Json_de{{"plan", plan}});
}


void CSupervisor::sendJournalPage (const std::string& target, const int64_t from)
{
    Json_de j;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const int64_t oldest = m_journal_total - (int64_t) m_journal.size();
        int64_t first = from;
        if (first < oldest) first = oldest;   // dropped lines are gone
        if (first > m_journal_total) first = m_journal_total;

        Json_de lines = Json_de::array();
        std::size_t bytes = 0;
        bool more = false;
        for (int64_t i = first; i < m_journal_total; ++i)
        {
            const std::string& line = m_journal[(std::size_t)(i - oldest)];
            if (bytes + line.size() + 4 > SV_JOURNAL_PAGE_BYTES)
            {
                more = true;
                break;
            }
            lines.push_back(line);
            bytes += line.size() + 4;
        }
        j["run"] = m_core.runId();
        j["from"] = first;
        j["lines"] = lines;
        j["more"] = more;
    }

    de::andruav_servers::CAndruavCommServerManager::getInstance().API_sendCMD(
        target.empty() ? std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS) : target,
        TYPE_AndruavMessage_DE_Supervisor_Journal, j);
}


// ---------------------------------------------------------- helpers

void CSupervisor::journalAppend (const std::string& line)
{
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    // P2-12 journal line format:
    //   <unix_ms> <engine_state> <mission|-> <seq|-> <KIND> <message>
    const int64_t unix_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    const std::string mis = m_core.activeMissionId();
    const int seq = m_core.currentSeq();
    const std::string formatted =
        std::to_string(unix_ms) + " " +
        svEngineStateName(m_core.engineState()) + " " +
        (mis.empty() ? "-" : mis) + " " +
        (seq > 0 ? std::to_string(seq) : "-") + " " +
        svJournalKind(line) + " " + line;
    if (m_journal.size() >= SV_JOURNAL_MAX_LINES) m_journal.pop_front();
    m_journal.push_back(formatted);
    ++m_journal_total;
    journalFileWrite(formatted);
    PLOG(plog::info) << "sv: " << line;
    std::cout << _LOG_CONSOLE_TEXT << "sv: " << line << _NORMAL_CONSOLE_TEXT_ << std::endl;
}


void CSupervisor::journalFileWrite (const std::string& formatted)
{
    // resolves the sink lazily - a live run writes <run_id>.log, an idle
    // engine writes <pkg-hash-prefix>.pre.log so boot/upload decisions
    // before the first run are still journaled
    const std::string run = m_core.runId();
    std::string path = m_journal_dir;
    if (!path.empty() && path.back() != '/') path.push_back('/');
    if (!run.empty())
        path += run + ".log";
    else
    {
        std::string h = m_core.hasPackage() ? m_core.package().hash : "none";
        if (h.rfind("sha256:", 0) == 0) h = h.substr(7);
        path += h.substr(0, 12) + ".pre.log";
    }
    if (path != m_journal_path)
    {
        if (m_journal_fd >= 0) { ::fsync(m_journal_fd); ::close(m_journal_fd); }
        m_journal_path = path;
        m_journal_fd = ::open(path.c_str(),
                              O_WRONLY | O_CREAT | O_APPEND, 0644);
        if (m_journal_fd < 0)
        {
            PLOG(plog::error) << "CSupervisor: cannot open journal " << path;
        }
        else
        {
            journalFileRotate();
        }
    }
    if (m_journal_fd < 0) return;
    const std::string out = formatted + "\n";
    if (::write(m_journal_fd, out.data(), out.size()) >= 0)
        m_journal_fsync_pending = true;
}


void CSupervisor::journalFileFlush (const int64_t now)
{
    // background fsync, at most once a second - a line is never split
    if (!m_journal_fsync_pending || m_journal_fd < 0) return;
    if (now - m_journal_fsync_ms < SV_JOURNAL_FSYNC_MS) return;
    m_journal_fsync_ms = now;
    m_journal_fsync_pending = false;
    ::fsync(m_journal_fd);
}


void CSupervisor::journalFileRotate ()
{
    // keep the newest SV_JOURNAL_KEEP_FILES *.log files in de_journal_dir
    std::error_code ec;
    std::vector<std::filesystem::directory_entry> logs;
    for (const auto& e : std::filesystem::directory_iterator(m_journal_dir, ec))
        if (e.path().extension() == ".log") logs.push_back(e);
    if ((int) logs.size() <= (int) SV_JOURNAL_KEEP_FILES) return;
    std::sort(logs.begin(), logs.end(),
        [](const auto& a, const auto& b)
        { return a.last_write_time() > b.last_write_time(); });
    for (std::size_t i = SV_JOURNAL_KEEP_FILES; i < logs.size(); ++i)
        std::filesystem::remove(logs[i].path(), ec);
}


void CSupervisor::errorToGcs (const std::string& text, const int notification_type)
{
    de::andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0, ERROR_3DR,
        notification_type, text);
}


std::vector<std::string> CSupervisor::missingCapabilities (const SvPackage& pkg) const
{
    std::vector<std::string> missing;
    const de::comm::CCapabilityRegistry& reg =
        de::comm::CCapabilityRegistry::getInstance();
    const SvCapRegistryView view;
    for (const std::string& ns : pkg.required_caps)
    {
        // P3-03: registry first; the legacy fallback counts only
        // non-advertising (pre-Phase-3) modules of a mapped class - a
        // Phase-3 module that registered `ch` but did not advertise this
        // namespace does NOT satisfy it
        const bool satisfied = svCapabilitySatisfied(ns, view,
            svModuleClassesForCapability(ns),
            [&reg](const std::string& cls)
            {
                // de_comm serves "comm" itself (Comm_Line_Set handler) and
                // is not in its own module list
                if (cls == MODULE_CLASS_COMM) return true;
                for (const std::string& mid :
                     de::comm::CUavosModulesManager::getInstance().aliveModuleIdsOfClass(cls))
                {
                    if (!reg.moduleAdvertised(mid)) return true;
                }
                return false;
            },
            // bridge-only namespaces (telemetry/swarm -> fcb, comm, p2p):
            // any live module of the class, advertising or not
            [](const std::string& cls)
            {
                if (cls == MODULE_CLASS_COMM) return true;
                return de::comm::CUavosModulesManager::getInstance().hasAliveModuleOfClass(cls);
            });
        if (!satisfied) missing.push_back(ns);
    }
    return missing;
}


void CSupervisor::persistPackage (const std::string& pkg_text, const std::string& hash)
{
    Json_de stored = {{"pkg", pkg_text}, {"hash", hash}};
    {
        // P4A-09: the fleet binding rides the package file - a reboot
        // mid-deploy restores it so a GCS STATUS rebuilds its matrix
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (m_op_prepare.active && !m_op_prepare.party_roles.empty())
        {
            stored["bind"]   = m_op_prepare.party_roles;
            stored["op_run"] = m_op_prepare.run_id;
        }
        else if (m_op_bound)
        {
            stored["bind"]   = m_op_party_roles;
            stored["op_run"] = m_op_run_id;
        }
    }
    const std::string tmp = m_package_file_path + ".tmp";
    {
        std::ofstream f(tmp, std::ios::trunc);
        f << stored.dump();
    }
    std::error_code ec;
    std::filesystem::rename(tmp, m_package_file_path, ec);
    if (ec)
    {
        PLOG(plog::error) << "CSupervisor: cannot persist " << m_package_file_path
                          << ": " << ec.message();
    }
}


void CSupervisor::deletePackageFile ()
{
    std::error_code ec;
    std::filesystem::remove(m_package_file_path, ec);
    // the package is unloaded: a pending load that fails later must not
    // bring it back
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    m_package_file_guard.forgetPrevious();
}


/**
 * @brief a new package load failed: the core still holds the previous
 * package (if any), so its file comes back instead of being deleted.
 */
void CSupervisor::rollbackPackageFile ()
{
    bool restored;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        restored = m_package_file_guard.rollback();
    }
    if (restored)
        journalAppend("previous package file restored");
}


// ---------------------------------------------------------- P2-11
// run persistence + boot re-sync


bool CSupervisor::readRunFile (const std::string& pkg_hash, Json_de& saved,
                                 std::string& reason)
{
    std::ifstream f(m_run_file_path);
    if (!f.is_open())
    {
        reason = "no run file";
        return false;
    }
    const std::string text((std::istreambuf_iterator<char>(f)),
                           std::istreambuf_iterator<char>());
    try
    {
        saved = Json_de::parse(text);
        // .value() on a wrong-typed field throws too - a corrupt run file
        // is unreadable, never a reason to touch the package file
        if (!saved.is_object() ||
            saved.value("pkg_hash", "") != pkg_hash)
        {
            reason = "pkg_hash mismatch";
            return false;
        }
        const std::string st = saved.value("st", "");
        if (st != "RUNNING" && st != "PAUSED" && st != "FAULT")
        {
            reason = "st=" + st;
            return false;
        }
        return true;
    }
    catch (...)
    {
        reason = "unreadable run file";
        saved = Json_de();
        return false;
    }
}


void CSupervisor::bootResync (const Json_de& saved)
{
    // SU-02: no FC segments - restore without the de_mavlink hello; the
    // nav lane comes back idle and the sensor lane restores its slots
    // straight away
    bool is_static = false;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        is_static = m_core.hasPackage() &&
                    !m_core.package().hasFlightMissions();
    }
    if (is_static)
    {
        std::vector<SvCommand> cmds;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            cmds = m_core.onRestoreRun(saved, "", false, false, -1,
                                       "", nowMs());
        }
        journalAppend("run " + saved.value("run", "") +
                      " restored without FC contact (static package)");
        execCommands(cmds);
        restoreSensorLane(saved);
        return;
    }
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_resync = decltype(m_resync){};
        m_resync.active = true;
        m_resync.stage = 1;
        m_resync.deadline_ms = nowMs() + SV_RESYNC_HELLO_MS;
        m_resync.saved = saved;
        // a saved paged marker means the FC check verifies only that
        // mission's segment, not the whole package
        const Json_de pg = saved.value("paged", Json_de());
        if (pg.is_object())
        {
            const std::string mis = pg.value("mis", "");
            const auto it = m_core.package().missions.find(mis);
            if (it != m_core.package().missions.end())
            {
                m_resync.paged = true;
                m_resync.segment = svSegmentFor(it->second);
            }
        }
    }
    journalAppend("run " + saved.value("run", "") +
                  " saved mid-flight - waiting for de_mavlink hello to resync" +
                  (m_resync.paged ? " [paged: " + m_resync.segment.mission + "]" : ""));
}


void CSupervisor::resyncOnHello ()
{
    Json_de items;
    int nav_id = 0;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!m_resync.active || m_resync.stage != 1) return;
        m_resync.stage = 2;
        m_resync.deadline_ms = nowMs() + SV_RESYNC_CHECK_MS;
        nav_id = ++m_io_nav_counter;
        m_resync.check_nav_id = nav_id;
        const SvPackage& pkg = m_core.package();
        items = m_resync.paged
              ? fcItemsJson(pkg, m_resync.segment.start, m_resync.segment.end)
              : fcItemsJson(pkg, 1, (int) pkg.fc_items.size());
    }
    sendNavAction({{"a", "check"}, {"id", nav_id}, {"items", items}});
    journalAppend("resync: checking FC mission (" +
                  std::string(items.size() ? "items sent" : "no items") + ")");
}


void CSupervisor::resyncOnCheckResult (const bool ok, const std::string& err)
{
    std::vector<SvCommand> cmds;
    Json_de saved;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!m_resync.active || m_resync.stage != 2) return;
        if (ok)
        {
            // the FC still holds the saved mission (page) - collect the
            // mode + current seq reports that now start flowing
            if (m_resync.paged)
            {
                m_paged = true;
                m_loaded_segment = m_resync.segment;
                m_core.setPagedUploads(true);
            }
            m_resync.stage = 3;
            m_resync.deadline_ms = nowMs() + SV_RESYNC_FC_MS;
            journalAppend("resync: FC mission verified - reading FC state");
        }
        else
        {
            journalAppend("resync: FC mission mismatch (" + err + ")");
            cmds = m_core.onRestoreRun(m_resync.saved, m_resync.fc_mode,
                                       m_resync.armed, m_resync.flying,
                                       m_resync.current_seq,
                                       "resync:fc_mission_mismatch", nowMs());
            saved = m_resync.saved;
            m_resync.active = false;
        }
    }
    execCommands(cmds);
    if (!ok) restoreSensorLane(saved);
}


void CSupervisor::resyncMaybeDecide ()
{
    std::vector<SvCommand> cmds;
    Json_de saved;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!m_resync.active || m_resync.stage != 3) return;
        if (!m_resync.have_fc_mode) return;
        // a disarmed vehicle completes on the mode report alone - no
        // current seq is needed (it may never arrive on the ground)
        if (m_resync.armed && !m_resync.have_current_seq) return;
        cmds = m_core.onRestoreRun(m_resync.saved, m_resync.fc_mode,
                                   m_resync.armed, m_resync.flying,
                                   m_resync.current_seq, "", nowMs());
        saved = m_resync.saved;
        m_resync.active = false;
    }
    execCommands(cmds);
    if (!saved.is_null()) restoreSensorLane(saved);
}


void CSupervisor::onPersistRequest ()
{
    SvEngineState st;
    bool has_run;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        st = m_core.engineState();
        has_run = !m_core.runId().empty();
    }
    if (st == SvEngineState::NO_PACKAGE ||
        (st == SvEngineState::READY && !has_run))
    {
        deleteRunFile();                // clear / fresh package
        return;
    }
    if (st == SvEngineState::COMPLETED || st == SvEngineState::STOPPED)
    {
        finalizeRunFile();              // terminal - keep a *.last.json
        return;
    }
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    m_run_finalized = false;            // a live run may write again
    m_persist_dirty = true;             // coalesced write on the 10 Hz tick
}


void CSupervisor::persistRunFileNow ()
{
    Json_de j;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        // a finalized run keeps only de_run.last.json - a write racing the
        // terminal rename (atomic tmp+rename on the tick thread) must not
        // recreate the live file
        if (m_run_finalized) return;
        const SvLoadedSegment* pg =
            (m_paged && m_loaded_segment.valid) ? &m_loaded_segment : nullptr;
        j = m_core.serializeRunState(pg, (int64_t) std::time(nullptr),
                                     nowMs());
        // SU-02: the "sensor" object persists the lane's slots - restored
        // next boot without any FC contact (deadline >= 5 s, pending do
        // re-dispatched with the same action id)
        if (m_core.hasPackage() &&
            m_core.package().hasSensorMissions())
            j["sensor"] = m_sensor_lane.serializeState(nowMs());
        // P4A-04: the per-run event sequence survives a restart (F5)
        if (m_core.hasPackage() && m_core.package().has_fleet)
        {
            j["bus_seq"] = m_bus.busSeq();
            j["bus"] = m_bus.stateJson();   // receiver ordering + ids
            // P4F-03: fact coverage + non-detection replay copies
            // (detection envelopes rebuild from the wm sets)
            j["facts"] = m_facts.stateJson();
            // P4A-08: the live world-model sets ride the append log
            // (de_run.json.wm); only the terminal snapshot embeds them
            if (m_persist_world_model_snapshot) j["wm"] = m_world_model.toJson();
        }
    }
    if (!svAtomicWriteFile(m_run_file_path, j.dump()))
    {
        PLOG(plog::error) << "CSupervisor: cannot write run file "
                          << m_run_file_path;
    }
}


void CSupervisor::deleteRunFile ()
{
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_persist_dirty = false;    // a stale flush must not recreate it
        m_run_finalized = false;
    }
    std::error_code ec;
    std::filesystem::remove(m_run_file_path, ec);
    std::filesystem::remove(m_run_file_path + ".tmp", ec);
    std::filesystem::remove(wmLogPath(), ec);
    std::filesystem::remove(wmLogPath() + ".tmp", ec);
}


void CSupervisor::finalizeRunFile ()
{
    // keep the terminal snapshot for debugging: de_run.json ->
    // de_run.last.json (write the latest state first, then move it)
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (m_run_finalized) return;      // terminal rotate already done
    }
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_persist_world_model_snapshot = true;     // de_run.last.json keeps the table
    }
    persistRunFileNow();
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_persist_world_model_snapshot = false;
        m_run_finalized = true;
    }
    std::string last = m_run_file_path;
    const auto dot = last.rfind(".json");
    last = (dot != std::string::npos ? last.substr(0, dot) : last) +
           ".last.json";
    std::error_code ec;
    std::filesystem::rename(m_run_file_path, last, ec);
    if (ec)
    {
        PLOG(plog::error) << "CSupervisor: cannot rename run file to " << last
                          << ": " << ec.message();
    }
    std::filesystem::remove(wmLogPath(), ec);   // the snapshot superseded it
}


// ---------------------------------------------------------- SU-02 lane

void CSupervisor::bindSensorLane ()
{
    // caller holds the lock; m_core's package must already be set - the
    // lane's slot mission pointers index into it for the package's life
    m_sensor_lane = CSensorLane();
    m_sensor_lane.bindPackage(&m_core.package());
    m_sensor_lane.bindEvidence(&m_core.evidence());
    m_sensor_lane.bindGatePeers(&m_gate_peers);   // P4A-10
    m_package_needs_fc = m_core.package().hasFlightMissions();
    m_sensor_stopped = true;
    m_sensor_restored = false;
}


void CSupervisor::resetSensorLane ()
{
    // caller holds the lock; the package just went away and the lane's
    // mission pointers index into it - drop everything, unbound
    m_sensor_lane = CSensorLane();
    m_sensor_lane.bindEvidence(&m_core.evidence());
    m_sensor_lane.bindGatePeers(&m_gate_peers);   // P4A-10
    m_sensor_stopped = true;
    m_sensor_restored = false;
    m_package_needs_fc = true;
}


void CSupervisor::sensorStopIfTerminal ()
{
    std::vector<SvCommand> sc;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (m_sensor_stopped) return;
        const SvEngineState st = m_core.engineState();
        if (st != SvEngineState::STOPPED && st != SvEngineState::COMPLETED &&
            st != SvEngineState::FAULT && st != SvEngineState::NO_PACKAGE)
            return;
        m_sensor_stopped = true;
        const char* why = st == SvEngineState::FAULT ? "fault"
                        : st == SvEngineState::STOPPED ? "operator stop"
                                                     : "end";
        sc = m_sensor_lane.onRunStop(why);
        if (!sc.empty()) m_persist_dirty = true;
    }
    execCommands(sc);   // recursion is safe: the flag is already set
}


void CSupervisor::restoreSensorLane (const Json_de& saved)
{
    std::vector<SvCommand> sc;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        // P4F-03: every restore path funnels here right after the core's
        // onRestoreRun - rebuild the replay index from the restored
        // evidence store + world model (idempotent)
        factsRebuildLocked();
        if (m_sensor_restored) return;
        m_sensor_restored = true;
        const Json_de sensor = saved.value("sensor", Json_de());
        const std::string run_id = saved.value("run", "");
        // SU-02: slots come back RUNNING at their cursor; a pending do
        // re-dispatches with its saved action id (the module dedupes)
        // P4A-10: the lane's after_start_s base is the core's restored
        // run start (the downtime counted as elapsed there)
        m_sensor_lane.setRunStartMs(m_core.runStartMs());
        sc = m_sensor_lane.onRestore(run_id, sensor, nowMs());
        if (!sc.empty())
        {
            m_sensor_stopped = false;   // a live run restored its lane
            m_persist_dirty = true;
        }
        // P4A-11 (A2): the restored run already ended - the run file may
        // predate the drain, so restored slots still owe their on_exit;
        // sys.op_end drains them, then the core applies the post-drain
        // completion rules (static -> COMPLETED, disarmed hybrid too)
        if (m_core.opEnded())
        {
            std::vector<SvCommand> oc =
                m_sensor_lane.onEvent("sys.op_end", Json_de::object(),
                                      "self", nowMs(), SvEventMeta());
            sc.insert(sc.end(), oc.begin(), oc.end());
            m_sensor_stopped = true;
            std::vector<SvCommand> dc = m_core.onOpEndLaneDrained(nowMs());
            sc.insert(sc.end(), dc.begin(), dc.end());
        }
    }
    execCommands(sc);
}


int64_t CSupervisor::nowMs () const
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}


std::string CSupervisor::makeRunId ()
{
    static std::mt19937_64 rng(std::random_device{}());
    const uint64_t hi = rng();
    const uint64_t lo = rng();
    char buf[37];
    std::snprintf(buf, sizeof(buf),
                  "%08x-%04x-%04x-%04x-%04x%08x",
                  (unsigned)(hi >> 32),
                  (unsigned)((hi >> 16) & 0xffff),
                  (unsigned)((hi & 0x0fff) | 0x4000),       // v4
                  (unsigned)(((lo >> 48) & 0x3fff) | 0x8000), // variant 1
                  (unsigned)((lo >> 32) & 0xffff),          // node: 48 bits
                  (unsigned)(lo & 0xffffffff));
    return std::string(buf);
}
