/**
 * @file sv_supervisor_gcs.cpp
 * @brief CSupervisor - GCS status, plan, journal.
 */

#include "sv_supervisor_internal.hpp"

void CSupervisor::sendStatus ()
{
    Json_de j;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const SvPackage& pkg = m_core.package();
        j["eng"] = isV2() ? "v2" : "none";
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
            // P4A-12: the last fence-install count (-1 = none yet, the
            // field stays absent); fences outlive the package on the unit
            if (m_fence_count >= 0) j["fences"] = m_fence_count;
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
                            // TASK-07: bus traffic rides the session's
                            // critical lane now - sq_len is the max
                            // critical-lane size across sessions,
                            // sq_drop their summed critical drops and
                            // cg the manager's congestion level
                            {"pending", m_bus.pendingEvents()},
                            {"undelivered", m_bus.undeliveredTotal()},
                            {"undel", m_bus.undeliveredJson()},
                            {"avg_delivery_ms", m_bus.avgDeliveryMs()},
                            {"sq", "comm"},
                            {"sq_len",
                             (int64_t) de::andruav_servers::CAndruavCommServerManager::getInstance().queueStats().critical_len},
                            {"sq_drop",
                             de::andruav_servers::CAndruavCommServerManager::getInstance().queueStats().critical_dropped},
                            {"cg",
                             de::andruav_servers::CAndruavCommServerManager::getInstance().getCongestionLevel()},
                            // TASK-07.1: the roster's effective send
                            // rate (sv_roster_hz x congestion scale)
                            {"rhz", m_roster_effective_hz}};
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
                // P4B-07: the separation monitor's live hits
                // [{party,h,v}] - absent while clear (compact)
                if (m_sep_active.is_array() && !m_sep_active.empty())
                    j["sep"] = m_sep_active;
            }
        }
        // P4A-04: the latch log's fresh rows ride the status as a delta -
        // the live feed's reception proof (the GCS folds each into its
        // run graph's deliveries); compact: absent while nothing new
        // latched, whole log after a restore pushed the count back
        {
            const uint64_t total = m_core.seenTotal();
            const bool new_log = m_core.seenEpoch() != m_seen_epoch_sent;
            if (new_log || total != m_seen_sent)
            {
                const auto& log = m_core.eventSeen();
                int64_t fresh = (new_log == false && total >= m_seen_sent)
                    ? (int64_t) (total - m_seen_sent)
                    : (int64_t) log.size();
                if (fresh > (int64_t) log.size()) fresh = (int64_t) log.size();
                Json_de seen = Json_de::array();
                for (auto it = log.end() - (ptrdiff_t) fresh;
                     it != log.end(); ++it)
                    seen.push_back(svEventSeenJson(*it));
                j["seen"] = seen;
                m_seen_sent = total;
                m_seen_epoch_sent = m_core.seenEpoch();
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
        // MP-0266: mission-relative nav progress [current,count] for the
        // WP tile - absent without a package/active mission or while a
        // guided behaviour owns the FC (old clients ignore the field)
        const Json_de mwp = m_core.missionNavProgress();
        if (mwp.is_array()) j["mwp"] = mwp;
        // SU-02: sensor-lane slots for the GCS - absent on a flight-only
        // package so old clients see an unchanged payload
        if (m_core.hasPackage() && pkg.hasSensorMissions())
            j["sensors"] = m_sensor_lane.statusSensors(nowMs());
        Json_de stack = Json_de::array();
        for (const SvFrame& f : m_core.stack())
            stack.push_back({{"mis", f.mission}, {"seq", f.resume_seq}});
        j["stack"] = stack;
        // P4B-09: the pending approval queue - the GCS panel shows
        // vehicle, kind, summary, target link and the countdown as
        // `left_s` (it never computes its own); absent while empty
        const Json_de approvals = m_approval.pendingJson(nowMs());
        if (approvals.is_array() && !approvals.empty())
            j["approvals"] = approvals;
        // P4F-05: the launch block (grant state + standby preflight
        // surface + last refusal) - additive, absent for a role without
        // a launch envelope so old clients see an unchanged payload
        const Json_de launch = launchStatusBlock(nowMs());
        if (launch.is_object()) j["launch"] = launch;
        j["err"] = m_core.lastError();
        // MP-0268: the last refused operator action {a,text,by,t} - the
        // panel shows it where the action was taken; absent while none
        // is pending (cleared on the next accepted action and on any
        // engine transition)
        if (m_core.hasActionError())
        {
            const SvActionError& ae = m_core.actionError();
            j["aerr"] = {{"a", ae.action}, {"text", ae.text},
                         {"by", ae.by}, {"t", ae.unix_s}};
        }
        // P2-10/P2-12: pause reason, last FC mode report, generic reason
        const std::string& pause = m_core.pauseReason();
        if (!pause.empty())
        {
            j["pause"] = pause;
            j["reason"] = pause;
        }
        // MP-0265: the pause's vehicle hold is believed in force - the
        // GCS keeps its Hold pressed while set; absent otherwise
        if (m_core.pauseHoldSent()) j["hold"] = true;
        if (m_resync.active && pause.empty())
            j["reason"] = "resync";      // P2-11: restored run not decided yet
        const std::string& fcm = m_core.fcMode();
        if (!fcm.empty()) j["fcmode"] = fcm;
        // P2-06: what the vehicle is waiting on while holding at a
        // gate/branch ({"step","event","since"}); absent otherwise
        const Json_de wait = m_core.waitStatus(nowMs());
        if (!wait.is_null()) j["wait"] = wait;
        // SG-05: the last gate/branch release's exact cause
        // {st,by,id,src,t} - whichever lane released most recently;
        // absent until the first release (compact: field stays off)
        {
            const SvReleaseCause& rc = m_core.lastRelease();
            const SvReleaseCause& rs = m_sensor_lane.lastRelease();
            const SvReleaseCause& rel = (rs.mono_ms > rc.mono_ms) ? rs : rc;
            if (rel.valid) j["rel"] = svReleaseStatusJson(rel);
        }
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


void CSupervisor::sendJournalPage (const std::string& target,
                                   const std::string& run, const int64_t from)
{
    Json_de j;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        // TASK-SG-10: an explicit "run" pages that run's retained
        // <run>.log file - the file is the run's authoritative journal
        // (a de_comm restart's buffer forgets the pre-restart lines).
        // No file but the run is live: the buffer answers. Any other
        // missing file is a pruned/unknown run -> "not_retained".
        // No "run" at all keeps today's behaviour verbatim so an old
        // GCS sees an unchanged reply.
        SvJournalFilePage page;
        if (!run.empty())
            page = svJournalPageFile(m_journal_dir, run, from,
                                     SV_JOURNAL_PAGE_BYTES);
        if (page.found)
        {
            j["run"] = run;
            j["from"] = page.from;
            j["lines"] = page.lines;
            j["more"] = page.more;
        }
        else if (!run.empty() && run != m_core.runId())
        {
            j["run"] = run;
            j["err"] = "not_retained";
        }
        else
        {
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
    }

    de::andruav_servers::CAndruavCommServerManager::getInstance().API_sendCMD(
        target.empty() ? std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS) : target,
        TYPE_AndruavMessage_DE_Supervisor_Journal, j);
}


void CSupervisor::sendJournalList (const std::string& target)
{
    // TASK-SG-10: {a:"journals"} - the retained runs of de_journal_dir,
    // {run,size,t0,t1} per entry, newest first
    Json_de j;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        Json_de runs = Json_de::array();
        for (const SvJournalFile& f : svJournalList(m_journal_dir))
            runs.push_back({{"run", f.run}, {"size", f.size},
                            {"t0", f.t0}, {"t1", f.t1}});
        j["journals"] = runs;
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
    // wall-clock: journal line stamp per GL-0122 decision 7
    const int64_t unix_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();  // wall-clock: journal stamp per GL-0122 decision 7 - wall epoch, not sim time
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
    // keep the newest de_journal_keep *.log files in de_journal_dir
    // (SG-10: the count is configurable now; the prune itself is the
    // shared sv_journal_store helper)
    svJournalPrune(m_journal_dir, m_cfg_journal_keep);
}


void CSupervisor::errorToGcs (const std::string& text, const int notification_type)
{
    de::andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0, ERROR_3DR,
        notification_type, text);
}
