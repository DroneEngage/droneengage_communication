/**
 * @file sv_supervisor.cpp
 * @brief CSupervisor - init, inputs, tick, command execution.
 */

#include "sv_supervisor_parts/sv_supervisor_internal.hpp"
#include "../de_broker/de_static_location_policy.hpp"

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
        std::vector<std::string> namespaces () const override
        { return de::comm::CCapabilityRegistry::getInstance().namespaces(); }
};

// TASK-PF-01: the view is stateless (a live read of the registry
// singleton), so one file-static instance can back the lane's claim
// scope for the process's life
static const SvCapRegistryView sv_cap_registry_view;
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
        // default: de_package.json in the process cwd
        m_package_file_path = std::filesystem::absolute("de_package.json").string();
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

    // TASK-SG-10: de_journal_keep (optional, default SV_JOURNAL_KEEP_FILES)
    // - how many journal files the rotation retains in de_journal_dir
    if (jsonConfig.contains("de_journal_keep") &&
        jsonConfig["de_journal_keep"].is_number())
        m_cfg_journal_keep =
            (std::size_t) std::max<int64_t>(1,
                jsonConfig["de_journal_keep"].get<int64_t>());

    // P4A-04: event bus hooks. The bus knows no de_comm types - every
    // side effect crosses these callbacks (context/journal run under
    // m_lock via the callbacks themselves; deliver() only queues -
    // drainBus() feeds the lanes after the caller's lock is released)
    m_bus.send_msg = [this] (const Json_de& msg)
    {
        // TASK-07: bus traffic rides the session's critical lane with a
        // producer key (KEEP_FIRST dedupe for events/acks, REPLACE for
        // the roster) and a deferred build - the wire string is stamped
        // (age + TTL) and generated on the io thread right before the
        // write, so a 1090's age includes the queue sojourn and an
        // expired event never leaves. The old private CEvSendQueue +
        // sender thread are gone.
        const int mt = msg.value("mt", 0);
        de::andruav_servers::COutMeta meta;
        meta.cls = (int) de::andruav_servers::DeOutClass::CRITICAL;
        meta.key = bus::evSendKey(msg);
        meta.mode = mt == TYPE_AndruavMessage_DE_ROSTER
            ? de::andruav_servers::DeOutKeyMode::REPLACE
            : de::andruav_servers::DeOutKeyMode::KEEP_FIRST;
        meta.deferred = msg;
        de::andruav_servers::CAndruavCommServerManager::getInstance()
            .API_sendCMD(msg.value("tg", std::string(ANDRUAV_PROTOCOL_SENDER_ALL)),
                         mt,
                         msg.contains("ms") ? msg["ms"] : Json_de::object(),
                         meta);
    };
    m_bus.notify = [this] (const std::string& text)
    {
        errorToGcs(text, NOTIFICATION_TYPE_WARNING);
    };
    m_bus.boot_id = [] () { return svBootId(); };
    // P4F-02: the fact store stamps the same id - a restored evidence
    // block with a different boot marks its facts age_unknown
    m_core.setBootId(svBootId());
    // TASK-07.1: the comm-server congestion level drives the roster
    // rate - the listener fires on the manager's 1 Hz main-thread tick
    de::andruav_servers::CAndruavCommServerManager::getInstance()
        .addCongestionListener([this] (const int lvl)
        {
            onCongestionLevel(lvl);
        });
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
    // P4B-04/X3: the instantiation ctx - the same provider feeds the
    // nav core and (at package bind) the sensor lane
    m_inst_ctx.owner = this;
    m_core.setInstCtx(&m_inst_ctx);
    // MP-0217: the TRACK resolver reads the world model under m_lock
    m_track_resolver.owner = this;
    // P4B-05: the allocation state machine - hooks reference live
    // members (core/bus/clock/roster), bound once
    allocBindHooks();
    takeoverBindHooks();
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

    // P4B-09: the site switch for controlled ground launches - default
    // OFF. A start:"ground"+auto_launch role still needs a granted
    // launch approval; this only admits the launch path at all
    m_cfg_allow_auto_launch =
        jsonConfig.contains("sv_allow_auto_launch") &&
        jsonConfig["sv_allow_auto_launch"].is_boolean() &&
        jsonConfig["sv_allow_auto_launch"].get<bool>();
    m_core.setAllowAutoLaunch(m_cfg_allow_auto_launch);
    if (m_cfg_allow_auto_launch)
        std::cout << _INFO_CONSOLE_TEXT << "Supervisor: "
                  << "sv_allow_auto_launch - controlled ground launches "
                  << "enabled (approval still required)"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;

    // P4F-05: the standby preflight cadence (sv_standby_preflight_s,
    // default 60, 0 = off) - while a launch grant is valid and the unit
    // sits disarmed the supervisor re-checks the preflight so the GCS
    // sees a live ready/reasons surface
    if (jsonConfig.contains("sv_standby_preflight_s") &&
        jsonConfig["sv_standby_preflight_s"].is_number())
        m_cfg_standby_preflight_s =
            jsonConfig["sv_standby_preflight_s"].get<int64_t>();
    if (m_cfg_standby_preflight_s < 0) m_cfg_standby_preflight_s = 0;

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
    // TASK-07.1: the per-level send-rate scale (P4A rule 7) - a bad
    // value keeps the default [1,1,0.5,0.5] with a console error
    if (!svParseRosterCongestionScale(jsonConfig, m_cfg_roster_scale))
        std::cout << _ERROR_CONSOLE_TEXT_ << "Supervisor: "
                  << "sv_roster_congestion_scale needs 4 numbers in (0,1] "
                  << "- using [1,1,0.5,0.5]" << _NORMAL_CONSOLE_TEXT_
                  << std::endl;
    m_roster_effective_hz = svRosterEffectiveHz(m_cfg_roster_rate_hz,
                                              m_cfg_roster_scale, 0);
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
            de::clock::sleepSimUsec(static_cast<uint64_t>(sleep_ms) * 1000);
            onTick();
        }
    });
    m_initialized = true;
}


void CSupervisor::uninit ()
{
    m_tick_exit = true;
    if (m_tick_thread.joinable()) m_tick_thread.join();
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
    // D3: the stored doc must parse and carry a verified package hash; a
    // missing, empty, truncated or corrupt current file falls back to
    // the previous durable generation (.prev)
    const auto acceptable = [](const std::string& s) -> bool
    {
        try
        {
            const Json_de stored = Json_de::parse(s);
            const std::string pkg_text = stored.value("pkg", "");
            const std::string hash = stored.value("hash", "");
            return !pkg_text.empty() && hash == svSha256Hex(pkg_text);
        }
        catch (...)
        {
            return false;
        }
    };

    std::string text;
    if (!svReadFileWithFallback(m_package_file_path, text, acceptable))
    {
        // DE-0185: neither generation answered. A corrupt current file
        // still sits in place - move it aside so a later persistPackage
        // never rotates it into .prev.
        if (svMoveUnacceptableFileAside(m_package_file_path, acceptable))
        {
            PLOG(plog::error) << "CSupervisor: bad package file " << m_package_file_path
                              << " (unreadable - no usable generation)";
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "CSupervisor: bad package file "
                      << m_package_file_path << " (unreadable - no usable generation)"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
        return;
    }

    auto move_aside = [&](const char* why)
    {
        PLOG(plog::error) << "CSupervisor: bad package file " << m_package_file_path
                          << " (" << why << ")";
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "CSupervisor: bad package file "
                  << m_package_file_path << " (" << why << ")" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        std::error_code ec;
        std::filesystem::rename(m_package_file_path, m_package_file_path + ".bad", ec);
    };

    // when .prev answered, the rejected current file still sits in place:
    // move it aside so a later persistPackage never rotates it back into
    // .prev (and a load rollback never restores it). A missing current
    // file needs no cleanup.
    if (svMoveUnacceptableFileAside(m_package_file_path, acceptable))
        move_aside("unreadable - resumed from .prev");

    try
    {
        const Json_de stored = Json_de::parse(text);
        const std::string pkg_text = stored.value("pkg", "");
        const std::string hash = stored.value("hash", "");
        // acceptable() already verified the hash and non-empty pkg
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
            // MP-0492: the persisted doc is the amend merge's "old"
            // side; fc_base bounds whole-layout checks to the FC-held
            // prefix (an amended package is larger than what the FC has)
            m_package_doc_text = pkg_text;
            if (stored.contains("fc_base") && stored["fc_base"].is_number())
                m_core.setFcLayoutCount(stored["fc_base"].get<int>());
            bindSensorLane();
            // P4A-04: fresh bus for the package; a live run file's
            // bus_seq survives so a reboot never reuses sequence numbers
            m_bus.resetAll();
            m_alloc.reset();            // P4B-05: allocation states too
            m_takeover.reset();         // P4B-06: sector progress + takeover
            m_roster.clear();           // P4A-07: peers die with it
            sepResetLocked();           // P4B-07: monitor state too
            wmResetLocked();            // P4A-08: the model (+ its log) too
            factsResetLocked();         // P4F-03: coverage + sync too
            approvalResetLocked();      // P4B-09 pending approvals die with it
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
            // P4F-05: the launch grant restores last - after the package
            // (envelope/hash) and the binding are in place. Same boot ->
            // remaining time; a different boot -> new_boot, a hash drift
            // -> package_changed; the operator re-authorizes either way.
            restoreLaunchGrant(nowMs());
            // MP-0440 (D13): an accepted-but-scheduled fleet START rides
            // the package file's "sched" key - re-arm it so a restart
            // between the accept and t_start still fires the run
            restoreSchedState(stored, nowMs());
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
            restoreIoRunState(saved_run);   // MP-0440 (D13): alloc + approvals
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
    // P4A-12: "e" - erase the unit's DE fences before the package's are
    // installed (the same meaning the 1075 "e" has)
    const bool erase_fences =
        cmd.contains("e") && cmd["e"].is_boolean() && cmd["e"].get<bool>();
    // P5-01: "ack" - the verifier warnings the GCS operator acknowledged
    // (["<rule>@<path>", ...]); journaled for the audit trail, otherwise
    // ignored - the same line the fleet archive's meta.ack preserves
    if (cmd.contains("ack") && cmd["ack"].is_array())
    {
        journalAppend("VERIFY ack=" + std::to_string(cmd["ack"].size()));
    }
    loadPackageValidated(pkg, pkg_text, hash, erase_fences);
}


std::string CSupervisor::vehicleClassNow () const
{
    const int vt = de::CAndruavUnitMe::getInstance().getUnitInfo().vehicle_type;
    const std::string cls = svVehicleClassName(vt);
    // TASK-SU-06 / AN-0229: "static" needs a declared static unit or no
    // FC vehicle type ever - a drone whose FC or de_mavlink dies stays its
    // real class, and a phone running de_mavlink with no FC is static
    de::comm::CUavosModulesManager& modules_manager =
        de::comm::CUavosModulesManager::getInstance();
    const bool declared_static = de::comm::svParseStaticLocation(
        de::CConfigFile::getInstance().GetConfigJSON()).declared_static;
    return de::comm::svStaticClass(vt, declared_static,
            modules_manager.fcTypeEverKnown(),
            modules_manager.hasAliveModuleOfClass(MODULE_CLASS_FCB), cls);
}


void CSupervisor::journalUnit (const std::string& line)
{
    journalAppend(line);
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
                                        const std::string& hash,
                                        const bool erase_fences)
{
    // MP-0508: the v2 nav path speaks ArduPilot only - a flying-class
    // package on any other autopilot (PX4, ...) is refused before any
    // state changes, so the 1085 upload gets the error text and a 1094
    // PREPARE gets {a:"fail"} with it. A static unit has no FC and skips
    // the check; GENERIC (0) stays - de_mavlink treats it as ArduPilot.
    if (svVehicleClassIsFlying(pkg.vehicle_type))
    {
        const int autopilot =
            de::CAndruavUnitMe::getInstance().getUnitInfo().autopilot;
        if (!svAutopilotSupportsMissionV2(autopilot))
        {
            packageLoadFail("autopilot " + svAutopilotName(autopilot) +
                " is not supported by mission v2 (ArduPilot only)");
            return;
        }
    }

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
    persistPackage(pkg_text, hash, (int) pkg.fc_items.size());
    {
        // P2-11: a new package replaces the run context - an armed boot
        // re-sync is stale now (a pending restart re-check is too)
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_resync.active = false;
        m_nav_recheck.active = false;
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
        sendSegmentLoad(pkg, *start_m, pkg_text, hash, erase_fences);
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
            m_package_doc_text = pkg_text;      // MP-0492
            m_package_file_guard.commit();
            bindSensorLane();
            m_bus.resetAll();       // P4A-04: fresh bus for a new package
            m_alloc.reset();            // P4B-05: allocation states too
            m_takeover.reset();         // P4B-06: sector progress + takeover
            m_roster.clear();           // P4A-07: peers die with it
            sepResetLocked();           // P4B-07: monitor state too
            wmResetLocked();            // P4A-08: the model (+ its log) too
            factsResetLocked();         // P4F-03: coverage + sync too
            approvalResetLocked();      // P4B-09 pending approvals die with it
        }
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
                          pkg, pkg_text, hash, false, SvLoadedSegment(),
                          erase_fences};
    }

    sendNavAction({{"a", "load"}, {"id", nav_id}, {"hash", hash},
                   {"items", fcItemsJson(pkg, 1, (int) pkg.fc_items.size())}});
    journalAppend("package upload accepted - nav load id=" + std::to_string(nav_id) +
                  " hash=" + hash);
}


void CSupervisor::sendSegmentLoad (const SvPackage& pkg, const SvMission& mission,
                                   const std::string& pkg_text, const std::string& hash,
                                   const bool erase_fences)
{
    const int nav_id = ++m_io_nav_counter;
    const SvLoadedSegment seg = svSegmentFor(mission);
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_load_pending = {true, nav_id, nowMs() + SV_LOAD_TIMEOUT_MS,
                          pkg, pkg_text, hash, true, seg, erase_fences};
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


int CSupervisor::fcLayoutLastSeq () const
{
    // MP-0492: the FC holds only the prefix a full "load" wrote -
    // appended amend items (and dynamic segments) sit past it. A
    // whole-layout "check" must not compare them.
    const int n = (int) m_core.package().fc_items.size();
    const int l = m_core.fcLayoutCount();
    return (l > 0 && l < n) ? l : n;
}


void CSupervisor::recordActionRefusal (const std::string& a,
                                       const std::string& text,
                                       const std::string& sender)
{
    std::string line;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        line = m_core.recordActionRefusal(a, text, sender);
        m_status_dirty = true;
    }
    journalAppend(line);
}


void CSupervisor::refuseAction (const std::string& a, const std::string& text,
                                const std::string& sender)
{
    recordActionRefusal(a, text, sender);
    errorToGcs(text);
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

    // MP-0268: a new mutating action retires the previous refusal - a
    // fresh refusal re-records it below; pure queries neither set nor
    // clear
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (m_core.retireActionErrorFor(a))
            m_status_dirty = true;
    }

    // P6-07 (U5): every mutating operator input is audited here, before
    // any refusal path can return early - an attempt the engine rejects
    // is still on record. The pure queries (status/plan/journal) are not
    // journaled; "end_mission" journals its resolved target in-branch.
    if (a == "start" || a == "stop" || a == "pause" || a == "resume" ||
        a == "activate" || a == "fire" || a == "guided" ||
        a == "guided_end" || a == "clear")
        journalAppend("OPERATOR " + a + " by " +
                      (sender.empty() ? std::string("local") : sender));

    if (a == "start")
    {
        if (!isV2())
        {
            refuseAction(a, "no v2 package loaded", sender);
            return;
        }
        // P4A-09: a fleet (de.package/2.2) package binds and starts only
        // through DE_OP_CONTROL - a plain 1086 start has no run binding,
        // no coordinated t_start and no READY gating, so it is refused
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            if (m_core.hasPackage() && m_core.package().has_fleet)
            {
                refuseAction(a, "fleet package: start via DE_OP_CONTROL (1094)", sender);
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
                refuseAction(a, "start rejected: unknown mission '" + first_mission + "'", sender);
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
                refuseAction(a, "start rejected: engine is " +
                           std::string(svEngineStateName(st)), sender);
                return;
            }
            if (m_load_pending.active)
            {
                refuseAction(a, "a v2 package load is in progress", sender);
                return;
            }
            // P2-11: a boot re-sync owns the restored run until it decides;
            // a fresh start now would fork a second run over it
            if (m_resync.active)
            {
                refuseAction(a, "start rejected: run re-sync in progress", sender);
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
                refuseAction(a, "missing capability: " + missing.front(), sender);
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
                // P4B-09: a start:"ground"+auto_launch role is exempt
                // while sv_allow_auto_launch is on - it goes RUNNING
                // disarmed and the controlled launch arms it after the
                // launch approval is granted
                if (!(m_cfg_allow_auto_launch &&
                      pkg.role_start == "ground" && pkg.auto_launch))
                {
                    refuseAction("start", "arm the vehicle first", sender);
                    return;
                }
            }
            if (m_start_check.active)
            {
                refuseAction(a, "start already in progress (checking the FC mission)", sender);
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
                items = fcItemsJson(pkg, 1, fcLayoutLastSeq());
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
            refuseAction(a, "activate needs 'mission'", sender);
            return;
        }
        const std::string act_mid = cmd["mission"].get<std::string>();
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (m_resync.active)
        {
            refuseAction(a, "activate rejected: run re-sync in progress", sender);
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
            refuseAction(a, "fire needs 'event'", sender);
            return;
        }
        const Json_de payload = (cmd.contains("payload") && cmd["payload"].is_object())
                              ? cmd["payload"] : Json_de::object();
        const std::string event_name = cmd["event"].get<std::string>();
        // MP-0215: journal operator perception overrides with provenance
        // (the mission-side journal entries name the step; this names
        // the operator)
        if (event_name == "perceive.configure" || event_name == "perceive.restore"
            || event_name.compare(0, 9, "perceive_") == 0)
        {
            journalAppend("OP " + event_name + " " + payload.dump());
        }
        // GE-06: the module leg runs before the supervisor delivery and
        // with or without a v2 package - the namespace owner gets the
        // fire itself.
        de::comm::CUavosModulesManager::getInstance().forwardOperatorEventToOwner(
            event_name, payload);
        onExternalEvent(event_name, payload, "gcs");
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
            m_alloc.reset();            // P4B-05: allocation states too
            m_takeover.reset();         // P4B-06: sector progress + takeover
            m_roster.clear();           // P4A-07: peers die with it
            sepResetLocked();           // P4B-07: monitor state too
            wmResetLocked();            // P4A-08: the model (+ its log) too
            factsResetLocked();         // P4F-03: coverage + sync too
            approvalResetLocked();      // P4B-09 pending approvals die with it
            opResetLocked();            // P4A-09: the binding/sched too
            m_package_doc_text.clear(); // MP-0492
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
            m_nav_recheck.active = false;
        }
    }
    else if (a == "end_mission")
    {
        // P6-07: {a:"end_mission"} ends the nav lane's active mission
        // through the normal completion path (end_state applies, the
        // preemption stack resumes); {a:"end_mission", lane:"sensor",
        // mission:<id>} ends that sensor slot - its on_exit runs once
        // and the slot frees even when parked on a "repeat" pacing.
        // A refusal rides an ERROR_CMD to the GCS.
        if (cmd.value("lane", "") == "sensor")
        {
            const std::string mid = cmd.value("mission", "");
            journalAppend("OPERATOR end_mission " +
                          (mid.empty() ? std::string("?") : mid) +
                          " by " +
                          (sender.empty() ? std::string("local") : sender));
            if (mid.empty())
            {
                refuseAction(a, "end_mission needs 'mission' for lane 'sensor'", sender);
                return;
            }
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            cmds = m_sensor_lane.onEndMission(mid, now);
            if (!cmds.empty()) m_persist_dirty = true;
        }
        else
        {
            std::string cur_id;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                cur_id = m_core.activeMissionId();
            }
            journalAppend("OPERATOR end_mission " +
                          (cur_id.empty() ? std::string("-") : cur_id) +
                          " by " +
                          (sender.empty() ? std::string("local") : sender));
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            cmds = m_core.onMissionEndedByOperator(now);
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
        // TASK-SG-10: optional "run" pages that run's retained file;
        // absent = the live in-memory buffer (old clients unchanged)
        const std::string run =
            (cmd.contains("run") && cmd["run"].is_string())
                ? cmd["run"].get<std::string>() : std::string();
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            const int64_t gap = now - m_journal_last_send_ms;
            if (gap < SV_JOURNAL_REQ_MIN_MS)
            {
                m_journal_req.pending = true;
                m_journal_req.target = sender;
                m_journal_req.run = run;
                m_journal_req.from = from;
                m_journal_req.due_ms = now + (SV_JOURNAL_REQ_MIN_MS - gap);
                return;
            }
            m_journal_last_send_ms = now;
        }
        sendJournalPage(sender, run, from);
        return;
    }
    else if (a == "journals")
    {
        // TASK-SG-10: the retained-run listing ({run,size,t0,t1})
        sendJournalList(sender);
        return;
    }
    else
    {
        refuseAction(a, "unknown supervisor action '" + a + "'", sender);
        return;
    }

    // MP-0268: a refused action returns ERROR_CMD without an engine
    // transition (a FAULT's ERROR_CMD rides a STATUS cmd and is a fault,
    // not a refusal) - record it for the 1087 "aerr"; execCommands
    // journals + broadcasts the error text itself
    if (const SvCommand* err = CSupervisorCore::actionRefusalIn(cmds))
        recordActionRefusal(a, err->text, sender);

    execCommands(cmds);
}


void CSupervisor::startRunNow (const std::string& sender, const std::string& mission,
                               const std::string& run_id)
{
    std::vector<SvCommand> cmds;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        // the world may have moved while the check ran
        const SvEngineState st = m_core.engineState();
        if (!m_core.hasPackage() ||
            (st != SvEngineState::READY && st != SvEngineState::COMPLETED &&
             st != SvEngineState::STOPPED))
        {
            refuseAction("start", "start rejected: engine is " +
                         std::string(svEngineStateName(st)), sender);
            return;
        }
        if (m_core.package().hasFlightMissions() && !m_last_armed)
        {
            // P4B-09: same ground-start exemption as the pre-check -
            // the role goes RUNNING disarmed while sv_allow_auto_launch
            // is on; the launch approval arms it later
            const SvPackage& pkg = m_core.package();
            if (!(m_cfg_allow_auto_launch &&
                  pkg.role_start == "ground" && pkg.auto_launch))
            {
                refuseAction("start", "arm the vehicle first", sender);
                return;
            }
        }
        // P4A-04: a fleet run id is single-use - peers keep per-(src,
        // run) ordering, so restarting the same run would replay seq
        // numbers they already consumed
        if (!bus::evStartRunIdOk(m_core.package().has_fleet, run_id,
                                 m_core.runId()))
        {
            refuseAction("start", "start rejected: run id " + run_id +
                         " was already used - start a new run", sender);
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
            // P4B-05 (D7b): the alloc table is run-scoped - the aid
            // embeds the run id, so every row a previous run left is
            // stale; reset on every new run, not only on fleet packages
            // (beginAllocation is not has_fleet-gated)
            m_alloc.reset();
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
                approvalResetLocked();      // P4B-09 pending approvals die with it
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
                m_alloc.reset();            // P4B-05: allocation states too
                m_takeover.reset();         // P4B-06: sector progress + takeover
                m_roster.clear();           // P4A-07: peers die with it
                sepResetLocked();           // P4B-07: monitor state too
                wmResetLocked();            // P4A-08: the model (+ its log) too
            factsResetLocked();         // P4F-03: coverage + sync too
            approvalResetLocked();      // P4B-09 pending approvals die with it
                opResetLocked();            // P4A-09: binding/sched too
                m_package_doc_text.clear(); // MP-0492
                m_resync.active = false;
                m_nav_recheck.active = false;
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
                      ") - v2 package unloaded, the FC flies its own mission");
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
        // D4/DE-0193: the FC failsafe report - READY/STATUS surface it
        // so the GCS can flag a disabled FS_GCS_ENABLE before an
        // upload. With fs present warn is authoritative: de_mavlink
        // omits it when empty, so an absent warn clears the list.
        if (ms.contains("fs") || (ms.contains("warn") && ms["warn"].is_array()))
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            svNavFsFold(ms, m_nav_fs, m_nav_fs_warn);
        }
        resyncOnHello();   // P2-11: a waiting re-sync sends its check now
        navRestartRecheck(ms);   // MP-0212: module restart re-check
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
                        persistSchedState();    // MP-0440 (D13)
                    }
                    else
                    {
                        startRunNow(who, first_mission, run_id);
                    }
                }
                else if (err.find("mismatch") != std::string::npos)
                {
                    // the FC holds another mission (Mission Planner, ...)
                    refuseAction("start", "start refused: the FC mission is not the v2 package (" +
                               err + ") - package unloaded", who);
                    if (op_reply)
                        opReply(who, svOpReplyFail(run_id,
                            "FC mission is not the package"));
                    onFcMissionChanged({{"src", "start-check"}});
                }
                else
                {
                    refuseAction("start", "start refused: FC mission check failed (" + err + ")", who);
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

        // MP-0212: the restart re-check owns its nav id too. A match
        // re-armed the adapter's v2 reporting; a mismatch means the FC
        // mission really was replaced and takes the standard path.
        {
            bool hit_recheck = false;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                if (m_nav_recheck.active &&
                    nav_id == m_nav_recheck.nav_id)
                {
                    m_nav_recheck.active = false;
                    hit_recheck = true;
                }
            }
            if (hit_recheck)
            {
                if (ok)
                    journalAppend("resync: FC mission verified - "
                                  "v2 progress resumes");
                else if (err.find("mismatch") != std::string::npos)
                    onFcMissionChanged({{"src", "restart-check"}});
                else
                    journalAppend("resync: restart check failed (" + err +
                                  ")");
                return;
            }
        }

        // a pending package load owns its nav id range
        bool pending_hit = false;
        bool pending_paged = false;
        bool pending_erase_fences = false;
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
                pending_erase_fences = m_load_pending.erase_fences;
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
                    m_package_doc_text = pkg_text;  // MP-0492
                    m_package_file_guard.commit();
                    bindSensorLane();
                    m_bus.resetAll();   // P4A-04: fresh bus for a new package
                    m_alloc.reset();            // P4B-05: allocation states too
                    m_takeover.reset();         // P4B-06: sector progress + takeover
                    m_roster.clear();           // P4A-07: peers die with it
                    sepResetLocked();           // P4B-07: monitor state too
                    wmResetLocked();            // P4A-08: the model (+ its log) too
            factsResetLocked();         // P4F-03: coverage + sync too
            approvalResetLocked();      // P4B-09 pending approvals die with it
                }
                journalAppend(std::string("package READY - engine v2") +
                              (m_paged ? " (paged: loaded segment " +
                                         m_loaded_segment.mission + ")" : ""));
                execCommands(cmds);
                installPackageFences(pkg, pending_erase_fences);  // P4A-12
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
                sendSegmentLoad(pkg, *start_m, pkg_text, hash,
                                pending_erase_fences);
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

        // P4B-09: a controlled-launch step owns its nav id. Stages 1-3
        // (load-only upload / preflight / non-forced arm) advance the
        // stepper or abort the activation softly - never a fault; the
        // stage-4 goto carries the core's pending nav id and resolves
        // the ACTIVATING wait through onNavResult inside
        // launchResultLocked.
        {
            std::vector<SvCommand> cmds;
            Json_de send;
            bool launch_hit = false;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                launch_hit = launchResultLocked(nav_id, ok, err, now,
                                                cmds, send);
            }
            if (launch_hit)
            {
                if (send.is_object()) sendNavAction(send);
                execCommands(cmds);
                return;
            }
        }

        // P4F-05: a standby preflight result owns its shell nav id -
        // it updates the launch block's ready/reasons/age_s and is never
        // forwarded to the core's pending-nav table
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            if (standbyPreflightResult(nav_id, ok, ms, now)) return;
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

    if (e == "hold")
    {
        // P4B-11: de_mavlink's owned mission hold (DE-Pilot op 5) -
        // only state:"ended" mutates run state; "gcs"/"depilot" pause,
        // "mode" is owned by the e:"mode" path, "cmd" is journal-only
        const std::string state = ms.value("state", "");
        if (state == "ended")
        {
            std::vector<SvCommand> cmds;
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                cmds = m_core.onHoldEnded(ms.value("why", "?"), now);
            }
            execCommands(cmds);
        }
        else if (state == "active" || state == "refused")
        {
            journalAppend("mission hold " + state + " on the adapter");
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
                {
                    cmds = m_core.onFcReached(seq, now);
                    // P4B-06: a gen: lane endpoint feeds sector progress
                    m_takeover.onReached(seq, (uint64_t) now);
                    takeoverRunLocked(cmds);
                }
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
            const std::string pause_before = m_core.pauseReason();
            const std::string fcmode_before = m_core.fcMode();
            std::vector<SvCommand> mc =
                m_core.onFcMode(svModeName(mode), armed, flying, now);
            cmds.insert(cmds.end(), mc.begin(), mc.end());
            // the 1087 "fcmode" is a snapshot of the stored mode - dirty
            // when it moves so a READY/idle unit's panel refreshes (the
            // heartbeat only runs while RUNNING/PAUSED)
            if (m_core.fcMode() != fcmode_before)
                m_status_dirty = true;
            // P4F-05: the unattended window ends on a disarm (LAUNCH_DONE)
            // or a pilot takeover (the core's pilot:<mode> pause) - the
            // grant keeps its remaining uses either way
            if (m_unattended.active)
            {
                if (was_armed && !armed)
                {
                    journalAppend("LAUNCH_DONE");
                    m_unattended.active = false;
                }
                else if (m_core.pauseReason().rfind("pilot:", 0) == 0 &&
                         m_core.pauseReason() != pause_before)
                {
                    journalAppend("LAUNCH_PILOT_TAKEOVER");
                    m_unattended.active = false;
                }
            }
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
        // DE-0023: a result that carries data journals it too - the line
        // shows {"text":"hi"} for test_echo.echo instead of bare "ok"
        const Json_de* data = ms.contains("data") ? &ms["data"] : nullptr;
        journalAppend(svActionResultLine(id, ok, err, label, data));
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


Json_de CSupervisor::eventPayloadWithSelfPos (const std::string& name,
                                              const Json_de& payload)
{
    if (!m_core.hasPackage()) return payload;
    const ANDRUAV_UNIT_LOCATION& loc =
        de::CAndruavUnitMe::getInstance().getUnitLocationInfo();
    if (!loc.is_valid) return payload;
    // the same [lat,lng,alt_rel_m] encoding svInstSelfJson reports
    const Json_de pos = {loc.latitude / 1e7, loc.longitude / 1e7,
        loc.altitude_relative == INT32_MIN ? 0.0
            : std::round(loc.altitude_relative * 0.01) / 10.0};
    return m_core.package().stampEventPos(name, payload, pos);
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
            // P4B-12: a real offline -> online edge while a run is live
            // re-publishes our sector progress - the core's own journal
            // condition detects the edge, we do not re-detect it
            if (d == DRONE_COMM_LINE_ONLINE && !m_core.runId().empty())
                for (const SvCommand& c : cc)
                    if (c.kind == SvCmdKind::JOURNAL &&
                        c.text == "comm line online")
                    {
                        m_takeover.onSelfOnline((uint64_t) nowMs());
                        takeoverRunLocked(cc);
                        break;
                    }
        }
        execCommands(cc);
    }

    const std::string name = svEventLatchName(d);
    std::vector<SvCommand> cmds;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        SvEventMeta meta;
        meta.source_party = src;
        // P4F-05: transport marker for the launch-grant provenance -
        // "gcs" (1086 fire), "local" (in-process self) or "legacy" (a
        // module's 1061 Sync_EventFire that did not republish)
        meta.via = (src == "gcs") ? "gcs"
                 : (src == "self") ? "local" : "legacy";
        // MP-0521: a declared pos:"geo" event the producer left
        // positionless gets this unit's fix before it latches
        const Json_de p = eventPayloadWithSelfPos(name, payload);
        cmds = m_core.onEvent(name, p, src, nowMs(), meta);
        // SU-02: the same edge feeds the sensor lane - event-triggered
        // missions activate, waiting gates/branches release
        {
            std::vector<SvCommand> sc =
                m_sensor_lane.onEvent(name, p, src, nowMs(), meta);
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
    // AN-0229: no isV2() gate - an idle unit with no package must still
    // announce its supervisor, or the GCS deploy wizard never binds it
    // (no deploy without a visible supervisor, none visible without one)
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
    // GF-01: Sync_EventFire is blocked here too - it is unit-local and
    // events cross units only on the 1090 fleet bus. It stays OFF the
    // intermodule-only list so the Supervisor's own emit leg
    // (forwardCommandsToModules -> processIncommingServerMessage with an
    // empty module key) still reaches local modules.
    if (svIsServerBlockedMessageType(message_type))
    {
        if (message_type == TYPE_AndruavMessage_Sync_EventFire)
        {
            // debug log only (never the journal): a busy fleet may still
            // carry many legacy twins during the transition - no spam
            std::string event_id;
            if (message.is_object()
                && message.contains(ANDRUAV_PROTOCOL_MESSAGE_CMD)
                && message[ANDRUAV_PROTOCOL_MESSAGE_CMD].is_object()
                && message[ANDRUAV_PROTOCOL_MESSAGE_CMD].contains("d"))
            {
                const Json_de& d_field = message[ANDRUAV_PROTOCOL_MESSAGE_CMD]["d"];
                event_id = d_field.is_string() ? d_field.get<std::string>()
                                               : d_field.dump();
            }
            PLOG(plog::debug) << "server Sync_EventFire dropped d=" << event_id
                              << " sender=" << sender;
        }
        return true;
    }

    // C-WP (RemoteExecute CLEAR_WAY_POINTS) rewrites the FC mission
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

    const bool from_server = (sender == ANDRUAV_PROTOCOL_SENDER_COMM_SERVER);

    // DE has two mission modes only: a de.package/2 run, or a mission that
    // a tool outside DE writes to the FC over MAVLink. DE does not sync
    // that mission. The 1046/1075 upload path does not exist any more.
    if (!is_clear)
    {
        if (from_server)
        {
            journalAppend("saved cloud mission ignored: v1 missions removed");
            errorToGcs("saved cloud mission ignored: use a v2 package",
                       NOTIFICATION_TYPE_WARNING);
        }
        else
        {
            journalAppend("v1 mission upload rejected: v1 missions removed");
            errorToGcs("v1 missions removed: use a v2 package");
        }
        return true;
    }

    if (!isV2()) return false;

    if (isV2Loading())
    {
        journalAppend("mission clear rejected: v2 package load in progress");
        if (!from_server)
            errorToGcs("v2 package load in progress - mission clear rejected");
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
            journalAppend("mission clear rejected: v2 run active");
            errorToGcs("v2 run active - stop the run first (mission clear rejected)");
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

    // v2 loaded but idle and a real GCS cleared the FC mission: unload the
    // package BEFORE the clear is forwarded to de_mavlink.
    std::vector<SvCommand> cmds;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        cmds = m_core.onPackageUnloaded();
        resetSensorLane();
        m_bus.resetAll();           // P4A-04: fleet state dies with it
        m_alloc.reset();            // P4B-05: allocation states too
        m_takeover.reset();         // P4B-06: sector progress + takeover
        m_roster.clear();           // P4A-07: peers die with it
        sepResetLocked();           // P4B-07: monitor state too
        wmResetLocked();            // P4A-08: the model (+ its log) too
        factsResetLocked();         // P4F-03: coverage + sync too
        approvalResetLocked();      // P4B-09 pending approvals die with it
        opResetLocked();            // P4A-09: binding/sched die with it
        m_package_doc_text.clear(); // MP-0492
        m_resync.active = false;    // P2-11
        m_nav_recheck.active = false;
    }
    deletePackageFile();
    deleteRunFile();
    journalAppend("FC mission clear received - v2 package unloaded");
    execCommands(cmds);   // NavUnload reaches de_mavlink before the clear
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
    std::string journal_run;
    int64_t journal_from = 0;
    std::string op_fire_run, op_fire_mission, op_fire_sender; // P4A-09
    Json_de resync_saved;                       // SU-02: restore the lane on abort
    Json_de standby_send;                       // P4F-05: standby preflight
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

        // MP-0212: a lost restart re-check result must not wedge the
        // gate - clear it so a later adapter hello can retry
        if (m_nav_recheck.active && now > m_nav_recheck.deadline_ms)
        {
            m_nav_recheck.active = false;
            cmds.push_back(SvCommand::journal(
                "resync: restart check result lost - gate reopened"));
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
                persistSchedState();        // MP-0440 (D13): the fired
            }                               // schedule leaves the file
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

        // P4B-05: allocation deadlines ride the same heartbeat - the
        // coordinator publish at window+1 s, the deterministic fallback
        // at window+6 s, activation retries while CLAIMED
        allocTickLocked(cmds);

        // P4B-09: approval deadlines - auto_with_veto grants and
        // operator timeouts resolve here; outcomes journal
        // APPROVAL_OK/DENIED/TIMEOUT and re-enter the core
        approvalTickLocked(now, cmds);
        // a launch step's result that never arrived aborts the launch
        // softly - never the activation fault path (the vehicle is
        // still on the ground)
        if (m_launch.active && m_launch.deadline_ms >= 0 &&
            now > m_launch.deadline_ms)
        {
            launchAbortLocked("launch step " +
                              std::to_string(m_launch.stage) +
                              " result lost", now, cmds);
        }

        // P4F-05: the launch grant's tick work - expiry, the
        // run_end/fault voids, the unattended max_flight_s backstop and
        // the standby preflight cadence (its preflight send goes out
        // after the lock)
        launchTickLocked(now, cmds, standby_send);

        // P4A-08 W8: one recompute per tick for whatever arrived since.
        // P4B-08: an auto_with_veto candidate moves on time alone - the
        // veto window is re-evaluated every tick until it resolves
        if (m_world_model_dirty || m_world_model.vetoPending())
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
        // P4B-07: the separation monitor - one decision a second over
        // the fresh roster positions; journals SEP_ALERT, feeds the
        // 1087 "sep" field and the block_new gate (never an FC command)
        sepTickLocked(now);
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
        // P4A-04: any latch path (bus, local sys.* emits) grows the
        // "seen" log - push its delta without waiting for the heartbeat
        if (m_core.seenTotal() != m_seen_sent ||
            m_core.seenEpoch() != m_seen_epoch_sent)
            m_status_dirty = true;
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
            journal_run = m_journal_req.run;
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
        sendJournalPage(journal_target, journal_run, journal_from);
    if (persist_now) persistRunFileNow();
    wmWriteLog(wm_flush);               // P4A-08: append-log I/O, no lock
    drainBus();                         // P4A-04: due events deliver here
    if (probe_hello) sendNavAction({{"a", "hello"}});
    if (standby_send.is_object()) sendNavAction(standby_send);  // P4F-05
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
                    // P4B-04: a dynamic mission never lives on the FC
                    // layout - it rides upload_start unless that exact
                    // instance is already loaded. MP-0492: an amended
                    // mission's appended segment is off the FC layout
                    // the same way.
                    const SvMission* tgt_m =
                        m_core.package().missionOfSeq(c.seq);
                    const bool tgt_dynamic =
                        (tgt_m != nullptr && tgt_m->is_dynamic);
                    const bool tgt_amended =
                        (tgt_m != nullptr && !tgt_dynamic &&
                         m_core.isAmendedMission(tgt_m->id));
                    const SvNavPlan plan =
                        tgt_dynamic
                      ? svNavPlanForSeqDynamic(*tgt_m, m_loaded_segment, c.seq)
                      : tgt_amended
                      ? svNavPlanForSeqAmended(*tgt_m, m_loaded_segment, c.seq)
                      : svNavPlanForSeq(m_core.package(), m_paged,
                                        m_loaded_segment, c.seq);
                    if (plan.upload)
                    {
                        m_upload_pending = {true, c.nav_id,
                                            svSegmentFor(*plan.mission), c.seq,
                                            nowMs() + SV_LOAD_TIMEOUT_MS};
                        // P4B-04 §5: the first dynamic segment flips the
                        // run to paged mode - every later activation
                        // (static or dynamic) rides upload_start too.
                        // MP-0492: the first amended activation does the
                        // same - the FC then holds only that segment.
                        if ((plan.mission->is_dynamic || tgt_amended) &&
                            !m_paged)
                        {
                            m_paged = true;
                            m_core.setPagedUploads(true);
                            journalAppend(std::string(
                                plan.mission->is_dynamic ? "first dynamic"
                                : "first amended") +
                                " segment - run is now paged");
                        }
                        // P2-10: the adapter holds LOITER/BRAKE during the
                        // upload - those mode reports are expected
                        m_core.noteUploadStartInFlight();
                        journalAppend(std::string(plan.mission->is_dynamic
                                                  ? "dynamic"
                                                  : tgt_amended ? "amended"
                                                  : "paged") +
                                      " upload_start: mission " +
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
                                                   m_loaded_segment, c.on_end_seq, note,
                                                   &m_core.amendedMissions());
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

            case SvCmdKind::NAV_LAUNCH:
                // P4B-09: controlled launch - granted approval + armed
                // gate already passed in the core; the stepper runs
                // upload(load-only) -> preflight -> arm -> goto
                launchStart(c);
                break;

            case SvCmdKind::APPROVAL_REQ:
            {
                // P4B-09: raise a pending request on the approval table
                // (deduped by its trigger key); status 1087 exposes it
                std::vector<SvCommand> ac;
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    approvalRaiseLocked(c, ac);
                }
                execCommands(ac);
            }
            break;

            case SvCmdKind::DISPATCH_ACTION:
                // SU-02: row_index<0 marks a sensor do/on_exit - the
                // action name rides in c.action, no manifest row
                if (c.row_index < 0)
                    dispatchSensorAction(c);
                else
                    dispatchActionRow(c);
                break;

            case SvCmdKind::TRACK_LOCK:
            case SvCmdKind::TRACK_UNLOCK:
                // MP-0217: lock-on only - never a flight command. The
                // command's party picks local invoke vs remote envelope
                dispatchTrackCommand(c);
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

            case SvCmdKind::LAUNCH_REFUSAL:
                // P4F-05: a route-check refusal surfaced by the core -
                // mirror it into the 1087 launch block like the shell's
                // own decision refusals do (launch.last_refusal)
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    m_launch_last_refusal = c.text;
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

            case SvCmdKind::ALLOC_BEGIN:
            {
                // P4B-05: the template bids; whatever comes back through
                // the bus (or the local fallback) drives the rest
                std::vector<SvCommand> ac;
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    allocBeginLocked(c, ac);
                }
                execCommands(ac);
            }
            break;
        }
    }

    // SU-02: a batch may have left the engine terminal (stop, fault,
    // completed, unload) - the sensor lane runs its on_exit once
    sensorStopIfTerminal();
}


void CSupervisor::sendNavAction (const Json_de& ms)
{
    sendModuleAction(TYPE_AndruavMessage_NAV_ADAPTER_ACTION, ms);
}


void CSupervisor::sendModuleAction (const int message_type, const Json_de& ms)
{
    // intermodule envelope: de_mavlink only accepts NAV_ADAPTER_ACTION when
    // ty == "uv" and a module key is present (P2-04); the same envelope
    // marks the P4A-12 fence messages intermodule for the receiving
    // module (a RemoteExecute loses its GCS-permission check on it)
    Json_de msg = {
        {INTERMODULE_ROUTING_TYPE, CMD_TYPE_INTERMODULE},
        {INTERMODULE_MODULE_KEY, SV_MODULE_KEY},
        {ANDRUAV_PROTOCOL_MESSAGE_TYPE, message_type},
        {ANDRUAV_PROTOCOL_MESSAGE_CMD, ms}
    };
    const std::string text = msg.dump();
    de::comm::CUavosModulesManager::getInstance().processIncommingServerMessage(
        std::string(), message_type,
        text.c_str(), text.length(), SV_MODULE_KEY);
}


void CSupervisor::installPackageFences (const SvPackage& pkg, const bool erase_fences)
{
    // P4A-12: erase then install through the same intermodule messages
    // the v1 plan path uses - the fences physically persist across
    // ABORT/unload (a flying vehicle must not lose them to an operator
    // abort), so nothing clears them on the way out
    const SvFencePlan plan = svPlanFenceInstall(erase_fences, pkg.fences);
    if (plan.messages.empty()) return;

    // a static unit (or one whose de_mavlink is gone) has no fence
    // manager - nothing to erase into or install into
    if (!de::comm::CUavosModulesManager::getInstance()
            .hasAliveModuleOfClass(MODULE_CLASS_FCB))
    {
        journalAppend("FENCES skip - no fence manager");
        return;
    }

    for (const SvFenceMessage& m : plan.messages)
        sendModuleAction(m.msg_type, m.ms);
    if (plan.do_erase) journalAppend("FENCES erase");
    if (plan.fence_count > 0)
        journalAppend("FENCES " + std::to_string(plan.fence_count) + " installed");
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_fence_count = plan.fence_count;
        m_status_dirty = true;
    }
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


void CSupervisor::dispatchTrackCommand (const SvCommand& c)
{
    const bool is_lock = (c.kind == SvCmdKind::TRACK_LOCK);
    const std::string self =
        de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;

    if (!c.name.empty() && c.name != self)
    {
        // remote observing unit: a unicast sys.track.* envelope on the
        // fleet bus - the receiver's supervisor dispatches the same
        // cam-pinned invoke locally (deliverBusEvent)
        const std::string ev =
            is_lock ? "sys.track.lock" : "sys.track.unlock";
        Json_de p = c.with.is_object() ? c.with : Json_de::object();
        if (is_lock && !c.action_id.empty()) p["aid"] = c.action_id;
        Json_de wire;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            wire = m_bus.sendSys(ev, p, c.name);
        }
        if (wire.is_object() && !wire.empty())
        {
            journalAppend(std::string("TRACK ") + (is_lock ? "lock" : "unlock") +
                          " -> " + c.name +
                          (is_lock ? " id=" + c.action_id : ""));
            if (is_lock)
            {
                // fire-and-forget like the legacy bridge: the send is
                // the result - the pass exit still owes the unlock
                std::vector<SvCommand> sc;
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    sc = m_sensor_lane.onActionResult(c.action_id, true, "",
                                                      nowMs());
                    if (!sc.empty()) m_persist_dirty = true;
                }
                execCommands(sc);
            }
        }
        else
        {
            journalAppend(std::string("TRACK ") + (is_lock ? "lock" : "unlock") +
                          " failed: no fleet route to " + c.name);
            if (is_lock)
            {
                std::vector<SvCommand> sc;
                {
                    std::lock_guard<std::recursive_mutex> lock(m_lock);
                    sc = m_sensor_lane.onActionResult(c.action_id, false,
                            "no fleet route to " + c.name, nowMs());
                }
                execCommands(sc);
            }
        }
        return;
    }

    // local: the cam pin resolves the visual_tracker_<cam_id> member
    // through the same advert registry every invoke uses
    SvRow row;
    row.kind = "action";
    row.step = "sensor";
    row.extra = {{"do", is_lock ? "visual_tracker.lock"
                               : "visual_tracker.unlock"},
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

    // MP-0521: same pos:"geo" stamp as the module-event path - a mission
    // emit that declares the schema but leaves pos empty gets this
    // unit's fix
    Json_de stamped;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        stamped = eventPayloadWithSelfPos(c.name, c.payload);
    }

    bool fleet = false;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        fleet = m_core.hasPackage() && m_core.package().has_fleet;
    }

    if (fleet)
    {
        // P4A-04: the emit goes out as a 1090 envelope to _GD_ (units +
        // GCS event log) and is delivered locally exactly once through
        // the bus drain - the same path a remote event takes
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            m_bus.publish(c.name, stamped);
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
            cmds = m_core.onEvent(c.name, stamped, "self", nowMs());
            std::vector<SvCommand> sc =
                m_sensor_lane.onEvent(c.name, stamped, "self", nowMs());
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
    Json_de ms = {{"d", wire_name}, {"n", c.nonce}, {"sc", op}, {"ed", stamped}};

    // 2. own modules (needs the fixed forwardCommandsToModules) - the
    //    only leg left after GF-02: events cross units on the 1090
    //    fleet bus, never on Sync_EventFire
    if (bus::evEmitLegs().to_modules)
        de::comm::CUavosModulesManager::getInstance().forwardCommandsToModules(
            TYPE_AndruavMessage_Sync_EventFire, ms);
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


void CSupervisor::bindSensorLane ()
{
    // caller holds the lock; m_core's package must already be set - the
    // lane's slot mission pointers index into it for the package's life
    m_sensor_lane = CSensorLane();
    m_sensor_lane.bindPackage(&m_core.package());
    m_sensor_lane.bindEvidence(&m_core.evidence());
    m_sensor_lane.bindGatePeers(&m_gate_peers);   // P4A-10
    // P4B-04/X3, X4: the same inst ctx + the same once table the nav
    // core owns, so once_per survives lane switches and restarts
    m_sensor_lane.bindInstCtx(&m_inst_ctx);
    m_sensor_lane.bindOnceKeys(&m_core.onceKeys());
    // TASK-PF-01: per-resource claim keys resolve through the bound
    // unit's advert registry (unflagged adverts keep namespace claims)
    m_sensor_lane.bindClaimScope(&sv_cap_registry_view);
    // MP-0217: TRACK steps resolve against this supervisor's world model
    m_sensor_lane.bindTrackResolver(&m_track_resolver);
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
    // MP-0217: the resolver outlives the package (the world model does)
    m_sensor_lane.bindTrackResolver(&m_track_resolver);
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
        // P4B-06: our sector comes back with its progress bookkeeping -
        // a claim observed while we were down stands us down instead of
        // resuming a sector another vehicle has adopted
        m_takeover.onSelfReturn(saved.value("tko", Json_de()),
                                (uint64_t) nowMs());
        takeoverRunLocked(sc);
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
    // GL-0192: the sim clock seam - all mission timing rides simNowUsec.
    return static_cast<int64_t>(de::clock::simNowUsec() / 1000);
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
