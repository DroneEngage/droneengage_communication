/**
 * @file sv_supervisor_persist.cpp
 * @brief CSupervisor - package/run file persistence and re-sync.
 */

#include <algorithm>
#include <ctime>

#include "sv_supervisor_internal.hpp"

void CSupervisor::persistPackage (const std::string& pkg_text, const std::string& hash,
                                  const int fc_layout)
{
    Json_de stored = {{"pkg", pkg_text}, {"hash", hash}};
    // MP-0492: appended amend items are never on the FC - fc_base keeps
    // the count of leading fc_items a whole-layout "load" put there, so
    // a boot restore bounds every full-layout check to the FC-held
    // prefix even though the persisted package is larger
    if (fc_layout >= 0) stored["fc_base"] = fc_layout;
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
    // D3: tmp write + fsync + rotate-to-.prev + rename + dir fsync - a
    // crash mid-write leaves the previous durable file, never a
    // truncated one (svAtomicWriteFile, same as the run file below)
    if (!svAtomicWriteFile(m_package_file_path, stored.dump()))
    {
        PLOG(plog::error) << "CSupervisor: cannot persist " << m_package_file_path;
    }
}


void CSupervisor::deletePackageFile ()
{
    std::error_code ec;
    std::filesystem::remove(m_package_file_path, ec);
    // D3: the .prev/.tmp generations go with it - a stale fallback must
    // not resurrect a deleted package at the next boot
    std::filesystem::remove(m_package_file_path + ".tmp", ec);
    std::filesystem::remove(m_package_file_path + ".prev", ec);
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
    // D3: a missing, empty or truncated current file falls back to the
    // previous durable generation (.prev). A file that parses is the
    // authority - a hash/state mismatch can never be cured by .prev
    std::string text;
    const bool got = svReadFileWithFallback(m_run_file_path, text,
        [](const std::string& s)
        {
            try { const Json_de j = Json_de::parse(s); (void) j; return true; }
            catch (...) { return false; }
        });
    if (!got)
    {
        reason = "no readable run file";
        return false;
    }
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
    // MP-0440 (D13): the alloc table + pending approvals restore up
    // front - every resync outcome below resumes from them
    restoreIoRunState(saved);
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
        // P4B-04: a saved paged marker for a DYNAMIC segment must find
        // its mission - re-inject the persisted segments now (idempotent;
        // onRestoreRun does it again inside the try block)
        if (saved.contains("dyn"))
            m_core.restoreDynamicSegments(saved);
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
                // a saved dynamic marker pins the instance - a different
                // hash means the file and the package disagree (the
                // item check catches a content drift; this catches the
                // bookkeeping one)
                if (pg.value("dyn", false) &&
                    m_resync.segment.hash != pg.value("hash", ""))
                {
                    journalAppend("resync: dynamic segment " + mis +
                                  " hash drift - pausing");
                    m_resync.paged = false;
                    m_resync.segment = SvLoadedSegment();
                }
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
              : fcItemsJson(pkg, 1, fcLayoutLastSeq());
    }
    sendNavAction({{"a", "check"}, {"id", nav_id}, {"items", items}});
    journalAppend("resync: checking FC mission (" +
                  std::string(items.size() ? "items sent" : "no items") + ")");
}


void CSupervisor::navRestartRecheck (const Json_de& hello)
{
    // MP-0212: a restarted de_mavlink reports v2:false on its hello -
    // seq/reached/health reporting is gated on the adapter's v2 arming,
    // so a live run goes blind until an {a:"check"} re-arms it. Unlike
    // the boot re-sync there is no saved run to restore: the run is
    // live in memory; only the adapter forgot it.
    Json_de items;
    int nav_id = 0;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!svHelloNeedsRecheck(hello, m_core.hasPackage(),
                                 m_core.engineState(),
                                 m_resync.active, m_nav_recheck.active))
            return;
        m_nav_recheck.active = true;
        nav_id = m_nav_recheck.nav_id = ++m_io_nav_counter;
        m_nav_recheck.deadline_ms = nowMs() + SV_RESYNC_CHECK_MS;
        const SvPackage& pkg = m_core.package();
        items = (m_paged && m_loaded_segment.valid)
              ? fcItemsJson(pkg, m_loaded_segment.start,
                            m_loaded_segment.end)
              : fcItemsJson(pkg, 1, fcLayoutLastSeq());
    }
    sendNavAction({{"a", "check"}, {"id", nav_id}, {"items", items}});
    journalAppend("resync: de_mavlink restarted - checking FC mission");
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
        // MP-0440 (D13): the pending-approval table - a restart while an
        // operator decision is open keeps the request waiting (mono
        // stamps persist as ages; the downtime counts toward the window)
        if (!m_approval.empty())
            j["appr"] = m_approval.stateJson(nowMs());
        // P4A-04: the per-run event sequence survives a restart (F5)
        if (m_core.hasPackage() && m_core.package().has_fleet)
        {
            // MP-0440 (D13): allocation states + claims ride the run
            // file - a reboot mid-allocation keeps the aid's phase,
            // bids, accepted assign and sector claims so the state
            // machine resumes instead of re-bidding a live sector
            j["alloc"] = m_alloc.stateJson((uint64_t) nowMs());
            j["bus_seq"] = m_bus.busSeq();
            j["bus"] = m_bus.stateJson();   // receiver ordering + ids
            // P4F-03: fact coverage + non-detection replay copies
            // (detection envelopes rebuild from the wm sets)
            j["facts"] = m_facts.stateJson();
            // P4A-08: the live world-model sets ride the append log
            // (de_run.json.wm); only the terminal snapshot embeds them
            if (m_persist_world_model_snapshot) j["wm"] = m_world_model.toJson();
            // P4B-06: our sector's progress bookkeeping + the merged
            // progress table - the restore's own-sector claim check
            // needs to know which sector (and lanes) were ours
            j["tko"] = m_takeover.stateJson();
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
    std::filesystem::remove(m_run_file_path + ".prev", ec); // D3: no stale fallback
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
    // D3: the finalized run left a .prev generation behind - it must not
    // resurrect as a live run at the next boot
    std::filesystem::remove(m_run_file_path + ".prev", ec);
    std::filesystem::remove(wmLogPath(), ec);   // the snapshot superseded it
}


// ---------------------------------------------------------- SU-02 lane


// ---------------------------------------------------------- MP-0440 (D13)
// IO-layer run state + the scheduled fleet START


/**
 * @brief the run file's IO-layer rows restore here - the alloc table
 *        and the pending approvals live on CSupervisor, so the core's
 *        onRestoreRun never sees them. Called once from bootResync
 *        (covers the static-package and the FC-resync paths) and once
 *        from the FAULT restore.
 */
void CSupervisor::restoreIoRunState (const Json_de& saved)
{
    const int64_t now = nowMs();
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    // DE-0195: the run file's own unix stamp ("t") dates the save - the
    // reboot downtime counts toward every restored timer, or a deadline
    // that passed while down gets the downtime extra
    const int64_t at = (saved.contains("t") && saved["t"].is_number())
                     ? saved["t"].get<int64_t>() : 0;
    // DE-0205: a board with no RTC can jump the wall clock after boot.
    // restoreDowntimeMs (sv_supervisor_internal.hpp) keeps it in
    // [0, SV_RESTORE_DOWNTIME_CAP_MS] so a jump cannot expire every
    // restored timer at once
    const int64_t down_ms = restoreDowntimeMs((int64_t) std::time(nullptr), at);
    if (saved.contains("alloc") && saved["alloc"].is_array())
        m_alloc.restoreState(saved["alloc"], (uint64_t) now,
                             (uint64_t) down_ms);
    if (saved.contains("appr") && saved["appr"].is_object())
        m_approval.restoreState(saved["appr"], now, down_ms);
}


/**
 * @brief an accepted-but-scheduled fleet START rides the package file
 *        (the {bind,op_run} precedent) - a de_comm restart between the
 *        START accept and t_start must still fire it. Read-modify-write
 *        keeps pkg/hash/bind untouched; a fired or cleared schedule
 *        removes the key. Called wherever m_op_sched changes.
 */
void CSupervisor::persistSchedState ()
{
    // the whole read-modify-write runs under m_lock: the package file's
    // other fields (bind, op_run) are written under the same lock, so a
    // re-armed schedule can never clobber a fresh binding
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    Json_de stored;
    {
        std::string text;
        if (!svReadFileWithFallback(m_package_file_path, text,
                [](const std::string& s)
                {
                    try { const Json_de j = Json_de::parse(s); (void) j; return true; }
                    catch (...) { return false; }
                }))
            return;
        try { stored = Json_de::parse(text); }
        catch (...) { return; }
    }
    bool dirty = false;
    {
        if (m_op_sched.active)
        {
            Json_de s = {
                {"run",    m_op_sched.run_id},
                {"mis",    m_op_sched.mission},
                {"sender", m_op_sched.sender},
                {"at",     (int64_t) std::time(nullptr)},
            };
            if (m_op_sched.relative)
            {
                const int64_t left =
                    std::max<int64_t>(0, m_op_sched.fire_at_mono_ms - nowMs());
                s["rel"]     = true;
                s["left_ms"] = left;
            }
            else
            {
                s["rel"]      = false;
                s["fleet_ms"] = m_op_sched.start_fleet_ms;
                // DE-0194: the synced fleet stamp bounds the restore -
                // fleet_now ~ fat + downtime lets restoreSchedState drop
                // a deadline that passed while de_comm was down
                if (m_clock.clockQuality(nowMs()) >= 1)
                    s["fat"] = m_clock.nowFleet(nowMs());
            }
            if (!stored.contains("sched") || stored["sched"] != s)
            {
                stored["sched"] = s;
                dirty = true;
            }
        }
        else if (stored.contains("sched"))
        {
            stored.erase("sched");
            dirty = true;
        }
    }
    if (!dirty) return;
    if (!svAtomicWriteFile(m_package_file_path, stored.dump()))
    {
        PLOG(plog::error) << "CSupervisor: cannot persist sched to "
                          << m_package_file_path;
    }
}


/**
 * @brief MP-0496: a 1094 rebind swaps one bound party for another inside
 *        a live run - the new party map must survive a de_comm restart
 *        exactly like a PREPARE binding does (the boot restore reads
 *        "bind"/"op_run" back into m_op_party_roles/m_op_run_id). Same
 *        read-modify-write as persistSchedState so pkg/hash/sched stay
 *        untouched. Caller holds m_lock.
 */
void CSupervisor::persistOpBinding ()
{
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    Json_de stored;
    {
        std::string text;
        if (!svReadFileWithFallback(m_package_file_path, text,
                [](const std::string& s)
                {
                    try { const Json_de j = Json_de::parse(s); (void) j; return true; }
                    catch (...) { return false; }
                }))
            return;
        try { stored = Json_de::parse(text); }
        catch (...) { return; }
    }
    if (!stored.is_object()) return;
    stored["bind"]   = m_op_party_roles;
    stored["op_run"] = m_op_run_id;
    if (!svAtomicWriteFile(m_package_file_path, stored.dump()))
    {
        PLOG(plog::error) << "CSupervisor: cannot persist binding to "
                          << m_package_file_path;
    }
}


/**
 * @brief the boot restore's half of persistSchedState - called with the
 *        parsed package file after the package and the binding are back.
 *        The absolute (fleet-ms) arm fires on the re-synced fleet clock;
 *        the relative fallback keeps its wall-clock deadline - left_ms
 *        minus the downtime. DE-0194: either arm whose deadline passed
 *        by more than SV_OP_START_MAX_PAST_MS during the downtime is
 *        dropped and journaled (a live START gets the same bound).
 */
void CSupervisor::restoreSchedState (const Json_de& stored,
                                     const int64_t now)
{
    if (!stored.contains("sched") || !stored["sched"].is_object()) return;
    const Json_de& s = stored["sched"];
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    if (m_op_sched.active) return;      // a live arm wins over the file
    if (!s.value("run", std::string()).empty())
    {
        m_op_sched.run_id  = s.value("run", "");
        m_op_sched.mission = s.value("mis", "");
        m_op_sched.sender  = s.value("sender", "");
        const int64_t at      = s.value("at", (int64_t) 0);
        const int64_t down_ms = (at > 0)
            ? std::max<int64_t>(0,
                    ((int64_t) std::time(nullptr) - at) * 1000)
            : 0;
        // DE-0194: a live START refuses a t_start more than
        // SV_OP_START_MAX_PAST_MS in the past - a restored one gets the
        // same bound across the downtime, or a long-dead schedule would
        // fire at once on boot
        const SvOpSchedRestore r =
            svOpRestoreSched(s.value("rel", false),
                             s.value("left_ms", (int64_t) 0),
                             s.value("fleet_ms", (int64_t) 0),
                             s.value("fat", (int64_t) 0),
                             down_ms);
        if (!r.keep)
        {
            journalAppend("fleet START " + m_op_sched.run_id +
                          " schedule dropped: " +
                          (r.why.empty() ? "no deadline" : r.why));
            m_op_sched = decltype(m_op_sched){};
            return;
        }
        if (r.relative)
        {
            m_op_sched.relative        = true;
            m_op_sched.start_fleet_ms  = 0;
            m_op_sched.fire_at_mono_ms = now + r.left_ms;
        }
        else
        {
            m_op_sched.relative        = false;
            m_op_sched.start_fleet_ms  = r.fleet_ms;
            m_op_sched.fire_at_mono_ms = 0;
        }
        m_op_sched.active = true;
        journalAppend("fleet START " + m_op_sched.run_id +
                      " schedule restored" +
                      (m_op_sched.relative
                       ? "" : " at fleet " +
                              std::to_string(m_op_sched.start_fleet_ms)));
    }
}
