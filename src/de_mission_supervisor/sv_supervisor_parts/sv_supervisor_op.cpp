/**
 * @file sv_supervisor_op.cpp
 * @brief CSupervisor - operation prepare/start/abort/status.
 */

#include "sv_supervisor_internal.hpp"

void CSupervisor::onOpControl (const std::string& sender, const Json_de& cmd)
{
    if (!cmd.is_object()) return;
    const std::string a = cmd.value("a", "");
    // P6-07 (U5): every mutating operator input is audited here, before
    // any refusal path returns - an attempt the engine rejects is still
    // on record. "status" is a pure query; "release" journals its
    // aid:index target inside opRelease. P4F-05: authorize/revoke_launch
    // join the audit line.
    if (a == "prepare" || a == "start" || a == "abort" ||
        a == "authorize" || a == "revoke_launch" || a == "rebind" ||
        a == "amend" || a == "commit")
        journalAppend("OPERATOR " + a + " by " +
                      (sender.empty() ? std::string("local") : sender));
    if (a == "prepare")            opPrepare(sender, cmd);
    else if (a == "start")         opStart(sender, cmd);
    else if (a == "abort")         opAbort(sender, cmd);
    else if (a == "release")       opRelease(sender, cmd);
    else if (a == "rebind")        opRebind(sender, cmd);      // MP-0496
    else if (a == "amend")         opAmend(sender, cmd);       // MP-0492
    else if (a == "commit")        opCommit(sender, cmd);      // MP-0492
    else if (a == "status")        opStatus(sender);
    else if (a == "authorize")     opAuthorize(sender, cmd);   // P4F-05
    else if (a == "revoke_launch") opRevokeLaunch(sender, cmd);// P4F-05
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
    persistSchedState();                    // MP-0440 (D13): the cleared
                                            // schedule leaves the file
    m_op_bound   = false;
    m_op_run_id.clear();
    m_op_party_roles.clear();
    m_op_last_rebind = Json_de();
    m_roster.setBinding({});
    // P4F-05: a re-PREPARE / unload voids the launch grant (the package
    // it was bound to is leaving)
    launchGrantApply(m_launch_grant.voidGrant("re_prepare"));
    m_unattended.active = false;
    m_launch_last_refusal.clear();
    // MP-0492: a staged amend belongs to the run it was validated
    // against - a new deploy/unload makes it inert
    m_amend_staged = decltype(m_amend_staged){};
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
    {
        // P4F-04 wire: ready carries the site switch + (for a launch
        // role) the envelope fingerprint the GCS binds its grant to
        Json_de launch = Json_de(nullptr);
        Json_de fs = Json_de(nullptr), warn = Json_de(nullptr);
        int site_auto_launch = -1;
        if (ok)
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            site_auto_launch = m_cfg_allow_auto_launch ? 1 : 0;
            if (m_core.hasPackage() && m_core.hasLaunchEnvelope())
                launch = {{"has_envelope", true},
                          {"envelope_hash", m_core.launchEnvelopeHash()}};
            fs = m_nav_fs; warn = m_nav_fs_warn;
        }
        opReply(sender, ok ? svOpReplyReady(run, hash,
                                          site_auto_launch, launch,
                                          fs, warn)
                           : svOpReplyFail(run, why));
    }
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
    // P4A-12: PREPARE always erases the unit's DE fences first
    loadPackageValidated(pkg, p.package_json, p.package_hash,
                         true /*erase_fences*/);   // answers via opPrepareDone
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
            // P4B-09: a start:"ground"+auto_launch role is exempt while
            // sv_allow_auto_launch is on - it goes RUNNING on the
            // ground; the launch approval + controlled launch arm it
            if (!(m_cfg_allow_auto_launch &&
                  pkg.role_start == "ground" && pkg.auto_launch))
            {
                if (pkg.role_start == "ground" && pkg.auto_launch)
                    journalAppend("START " + s.run_id +
                                  ": refused - auto-launch disabled by "
                                  "site config (not armed)");
                opReply(sender, svOpReplyFail(s.run_id, "not armed"));
                return;
            }
            journalAppend("START " + s.run_id +
                          ": ground-start role runs disarmed "
                          "(launch approval required)");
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
                items = fcItemsJson(pkg, 1, fcLayoutLastSeq());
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
            persistSchedState();            // MP-0440 (D13)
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
            persistSchedState();            // MP-0440 (D13)
            // MP-0492: a staged amend belongs to the run it was
            // validated against - an abort kills it with the run, so a
            // stale commit can never land under a different live run
            m_amend_staged = decltype(m_amend_staged){};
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
            // P4F-05: an operator abort voids the launch grant
            launchGrantApply(m_launch_grant.voidGrant("abort"));
            m_unattended.active = false;
            m_persist_dirty = true;
            m_status_dirty = true;
        }
    }
    if (matched)
        execCommands(cmds);
    // ABORT is idempotent: answer even when the run is already gone
    opReply(sender, Json_de{{"a", "aborted"}, {"run", run}, {"why", why}});
}


void CSupervisor::opRelease (const std::string& sender, const Json_de& cmd)
{
    // P6-07: {a:"release", run, aid, index} - the GCS-initiated sector
    // reassignment (P4B-06 review). On the sector owner this is exactly
    // a voluntary sys.alloc.release by the owner: the release envelope
    // goes out, the sector mission withdraws through its end_state and
    // the takeover runs. On every other receiving unit the same input
    // feeds the local takeover machinery with by_gcs - claim-table
    // divergence never leaves a stale owner.
    const std::string run = cmd.value("run", "");
    const std::string aid = cmd.value("aid", "");
    const int index = (cmd.contains("index") && cmd["index"].is_number())
                    ? cmd["index"].get<int>() : -1;
    journalAppend("OPERATOR release " + aid + ":" + std::to_string(index) +
                  " by " + (sender.empty() ? std::string("local") : sender));
    if (aid.empty() || index < 0)
    {
        opReply(sender, svOpReplyFail(run, "release needs aid and index"));
        return;
    }

    const int64_t now = nowMs();
    std::vector<SvCommand> cmds;
    std::string fail_why;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        // the same run validation opAbort applies: an empty run matches,
        // a mismatched one fails
        const std::string cur =
            !m_op_run_id.empty() ? m_op_run_id :
            (m_op_prepare.active ? m_op_prepare.run_id : m_op_sched.run_id);
        if (!run.empty() && run != cur && run != m_core.runId())
            fail_why = "wrong run";
        else if (!m_alloc.releaseSector(aid, index, (uint64_t) now, cmds))
        {
            // not the owner (or a stale table): feed the takeover machine
            // anyway - by_gcs orphans the sector without waiting for the
            // owner's envelope (alloc_progress.cpp: svAllocReleaseAccept)
            std::string owner;
            const auto it = m_alloc.states().find(aid);
            if (it != m_alloc.states().end())
            {
                const auto cl = it->second.claims.find(index);
                if (cl != it->second.claims.end() && cl->second.is_object())
                    owner = cl->second.value("party", "");
                // the claim envelope may never have arrived - the assign
                // still names the sector's owner (svAllocReleaseAccept
                // drops an empty party even under by_gcs)
                if (owner.empty() &&
                    it->second.assign.is_object() &&
                    it->second.assign.contains("sectors") &&
                    it->second.assign["sectors"].is_array())
                    for (const Json_de& s : it->second.assign["sectors"])
                        if (s.is_object() && s.value("index", -1) == index)
                        {
                            owner = s.value("party", "");
                            break;
                        }
            }
            const Json_de rel = {{"aid", aid}, {"index", index},
                                 {"party", owner},
                                 {"done", Json_de::array()},
                                 {"reason", "operator"}};
            m_takeover.noteRelease(rel, sender, /*by_gcs*/ true,
                                   (uint64_t) now);
            m_alloc.onEnvelope("sys.alloc.release", rel, (uint64_t) now, cmds);
            takeoverRunLocked(cmds);
        }
        else
        {
            m_persist_dirty = true;
            takeoverRunLocked(cmds);
        }
    }
    if (!fail_why.empty())
    {
        opReply(sender, svOpReplyFail(run, fail_why));
        return;
    }
    execCommands(cmds);
    opReply(sender, svOpReplyReleased(run, aid, index));
}


void CSupervisor::opRebind (const std::string& sender, const Json_de& cmd)
{
    // MP-0496 / LIVE-OPERATIONS.md section 6: {a:"rebind", run, role,
    // from, to} - the GCS swaps one bound party for another inside a
    // RUNNING (or PAUSED) run. Sent to every still-bound unit after the
    // replacement unit's PREPARE; idempotent so a retried rebind on a
    // unit that already applied it still answers accept. The run never
    // aborts for a rebind failure - a refused copy changes nothing.
    const SvOpRebind r = svOpParseRebind(cmd);
    if (!r.ok)
    {
        opReply(sender, svOpReplyFail(r.run_id, r.why));
        return;
    }

    const int64_t now = nowMs();
    std::vector<SvCommand> cmds;
    std::string why;
    bool rebound = false;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const SvEngineState st = m_core.engineState();
        if (!m_op_bound || r.run_id != m_op_run_id)
            why = "wrong run";
        else if (st != SvEngineState::RUNNING && st != SvEngineState::PAUSED)
            why = "engine is " + std::string(svEngineStateName(st));
        else
        {
            const auto from_it = m_op_party_roles.find(r.from_party);
            const auto to_it   = m_op_party_roles.find(r.to_party);
            // idempotent: only a retry of the rebind we already applied
            // (same run/role/from/to) answers accept again - any other
            // swap naming an unbound `from` or a bound `to` refuses
            const bool retry =
                m_op_last_rebind.is_object() &&
                m_op_last_rebind.value("run", "")  == r.run_id &&
                m_op_last_rebind.value("role", "") == r.role &&
                m_op_last_rebind.value("from", "") == r.from_party &&
                m_op_last_rebind.value("to", "")   == r.to_party;
            if (retry) rebound = true;
            else
            {
                bool role_known = false;
                for (const auto& kv : m_op_party_roles)
                    if (kv.second == r.role) { role_known = true; break; }
                if (r.from_party == r.to_party)                  why = "same party";
                else if (!role_known)                            why = "unknown role";
                else if (from_it == m_op_party_roles.end())      why = "party not bound";
                else if (from_it->second != r.role)              why = "wrong role";
                else if (to_it != m_op_party_roles.end())        why = "already bound";
                else
                {
                    // the binding swap opPrepareDone performs, minus the
                    // package reload: X's entry goes, Y -> role arrives
                    m_op_party_roles.erase(from_it);
                    m_op_party_roles[r.to_party] = r.role;
                    // P4A-09: the roster scopes to the bound fleet -
                    // the set includes ourselves so our own beacons
                    // stay counted; X's peer entry is evicted at once
                    std::set<std::string> parties;
                    for (const auto& kv : m_op_party_roles)
                        parties.insert(kv.first);
                    parties.insert(
                        de::CAndruavUnitMe::getInstance()
                            .getUnitInfo().party_id);
                    m_roster.setBinding(parties);
                    // X owes no more deliveries; its fact-sync state dies
                    m_bus.onPartyRemoved(r.from_party);
                    m_fact_sync.dropPeer(r.from_party);
                    // every sector X owned or claims orphans for the
                    // takeover with reason "replaced" - no LOST wait
                    m_takeover.onPartyReplaced(r.from_party,
                                               (uint64_t) now);
                    // ...and its claim rows leave the alloc table too
                    // (the opRelease feed) so no stale claim steers a
                    // later conflict resolution; an assign-declared
                    // sector the takeover never saw a claim for orphans
                    // through the same synthesized release
                    for (const auto& kv : m_alloc.states())
                    {
                        const alloc::SvAllocState& ast = kv.second;
                        std::set<int> indexes;
                        for (const auto& cl : ast.claims)
                            if (cl.second.is_object() &&
                                cl.second.value("party", "") == r.from_party)
                                indexes.insert(cl.first);
                        if (ast.assign.is_object() &&
                            ast.assign.contains("sectors") &&
                            ast.assign["sectors"].is_array())
                            for (const Json_de& s : ast.assign["sectors"])
                                if (s.is_object() &&
                                    s.value("party", "") == r.from_party &&
                                    s.contains("index") &&
                                    s["index"].is_number())
                                    indexes.insert(
                                        (int) s["index"].get<double>());
                        for (const int index : indexes)
                        {
                            const Json_de rel = {{"aid", ast.aid},
                                {"index", index}, {"party", r.from_party},
                                {"done", Json_de::array()},
                                {"reason", "replaced"}};
                            m_takeover.noteRelease(rel, sender,
                                                   /*by_gcs*/ true,
                                                   (uint64_t) now);
                            m_alloc.onEnvelope("sys.alloc.release", rel,
                                               (uint64_t) now, cmds);
                        }
                    }
                    takeoverRunLocked(cmds);
                    // a launch grant issued to the replaced party dies
                    // with it (grant.party is per unit)
                    const SvLaunchGrantRecord* g = m_launch_grant.current();
                    if (g != nullptr && g->party == r.from_party)
                        launchGrantApply(m_launch_grant.voidGrant("replaced"));
                    // the new binding must survive a de_comm restart -
                    // same read-modify-write persistSchedState uses
                    persistOpBinding();
                    m_persist_dirty = true;
                    m_status_dirty = true;
                    m_op_last_rebind = {{"run", r.run_id},
                                         {"role", r.role},
                                         {"from", r.from_party},
                                         {"to", r.to_party}};
                    journalAppend("REBIND " + r.run_id + " " + r.role +
                                  ": " + r.from_party + " -> " + r.to_party);
                    rebound = true;
                }
            }
        }
    }
    execCommands(cmds);
    if (!why.empty())
        opReply(sender, svOpReplyFail(r.run_id, why));
    else if (rebound)
        opReply(sender, svOpReplyRebound(r.run_id, r.role,
                                         r.from_party, r.to_party));
}


void CSupervisor::opAmend (const std::string& sender, const Json_de& cmd)
{
    // MP-0492 / LIVE-OPERATIONS.md sections 1+3+5: {a:"amend", run, oh,
    // base, pkg, hash} validates the candidate against the package the
    // unit holds and stages the MERGED result; nothing changes until a
    // matching {a:"commit"} lands. Every refusal leaves package, hash,
    // FC and run state untouched.
    const SvOpAmend a = svOpParseAmend(cmd);
    if (!a.ok)
    {
        opReply(sender, svOpReplyFail("", a.why));
        return;
    }

    std::string why;
    std::string staged_hash;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const SvEngineState st = m_core.engineState();
        if (st != SvEngineState::RUNNING && st != SvEngineState::PAUSED)
            why = "engine is " + std::string(svEngineStateName(st));
        else if (!m_core.hasPackage())
            why = "no package";
        else if (a.run_id != m_core.runId())
            why = "wrong run";
        else if (a.base_hash != m_core.package().hash)
            why = "base hash mismatch";
        else if (svSha256Hex(a.package_json) != a.package_hash)
            why = "package hash mismatch";

        Json_de new_doc;
        SvPackage new_pkg;
        if (why.empty())
        {
            try { new_doc = Json_de::parse(a.package_json); }
            catch (...) { why = "bad package"; }
        }
        if (why.empty())
        {
            try { new_pkg = svPackageFromJson(new_doc); }
            catch (...) { why = "bad package"; }
        }
        if (why.empty())
        {
            new_pkg.hash = a.package_hash;
            const SvPackage& cur = m_core.package();
            // check 5: package identity never moves under a live run
            if (new_pkg.role != cur.role)
                why = "role cannot be amended";
            else if (new_pkg.vehicle_type != cur.vehicle_type)
                why = "vehicle type cannot be amended";
            // oh restates the operation hash inside pkg (op_hash) -
            // same consistency PREPARE applies
            else if (!new_pkg.operation_hash.empty() &&
                     new_pkg.operation_hash != a.operation_hash)
                why = "operation hash mismatch";
        }

        SvAmendMerge merge;
        if (why.empty())
        {
            // check 6: the section-3 safe-subset merge - the unit has
            // both documents, so it can diff them itself
            Json_de old_doc;
            try { old_doc = Json_de::parse(m_package_doc_text); }
            catch (...) { old_doc = Json_de(); }
            merge = svAmendMergePackages(old_doc, new_doc);
            if (!merge.ok)
                why = merge.why;
            else
            {
                // section-3 eligibility: the active mission (any state,
                // ACTIVATING included) and every preemption-stack frame
                // are off-limits - a diff touching one refuses the amend
                std::set<std::string> blocked;
                if (!m_core.activeMissionId().empty())
                    blocked.insert(m_core.activeMissionId());
                for (const SvFrame& f : m_core.stack())
                    blocked.insert(f.mission);
                // a sensor mission mid-pass is live the same way - its
                // slot walks mission->steps by cursor, so a body swap
                // under it can strand the cursor
                for (const SvSensorSlot& s : m_sensor_lane.slots())
                    if (s.mission != nullptr) blocked.insert(s.mission->id);
                for (const std::string& id : merge.amended)
                    if (blocked.count(id) != 0)
                    {
                        why = "mission '" + id +
                              "' is active or on the stack";
                        break;
                    }
                // section 3/4: a live dynamic instance (active,
                // ACTIVATING, stacked or mid sensor pass) refuses the
                // amend outright - the merged doc carries no dynamic
                // content, so the commit would erase and re-inject it
                // under the run. Pending instances rebase harmlessly.
                if (why.empty())
                {
                    const std::string dyn = svAmendLiveDynamicId(
                        m_core.package().missions, blocked);
                    if (!dyn.empty())
                        why = "dynamic mission '" + dyn + "' is live";
                }
            }
        }

        if (why.empty())
        {
            // stage the merged package: canonical text + its hash + the
            // parsed model the commit will hand to the core
            const std::string mtext = merge.doc.dump();
            const std::string mhash = svSha256Hex(mtext);
            SvPackage mpkg;
            try { mpkg = svPackageFromJson(merge.doc); }
            catch (...) { why = "bad package"; }
            if (why.empty())
            {
                mpkg.hash = mhash;
                m_amend_staged = {true, sender, a.run_id, mtext, mhash,
                                  mpkg, merge.appended};
                staged_hash = mhash;
            }
        }
    }

    if (!why.empty())
    {
        journalAppend("AMEND " + a.run_id + " refused: " + why);
        opReply(sender, svOpReplyFail(a.run_id, why));
        return;
    }
    journalAppend("AMEND " + a.run_id + " staged hash " + staged_hash);
    opReply(sender, svOpReplyAmended(a.run_id, staged_hash));
}


void CSupervisor::opCommit (const std::string& sender, const Json_de& cmd)
{
    // MP-0492 / LIVE-OPERATIONS.md section 5: {a:"commit", run, hash} -
    // the GCS sends it once every bound unit answered "amended"; the
    // swap then lands atomically per unit. The hash pins the exact
    // staged merge - a stale or foreign commit refuses.
    const SvOpCommit c = svOpParseCommit(cmd);
    if (!c.ok)
    {
        opReply(sender, svOpReplyFail("", c.why));
        return;
    }

    std::string why;
    std::vector<SvCommand> cmds;
    std::string committed_hash;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        if (!m_amend_staged.active)
            why = "no staged amend";
        else if (c.run_id != m_amend_staged.run_id)
            why = "wrong run";
        else if (c.hash != m_amend_staged.hash)
            why = "stale amend hash";
        else
        {
            const SvEngineState st = m_core.engineState();
            if (st != SvEngineState::RUNNING && st != SvEngineState::PAUSED)
                why = "engine is " + std::string(svEngineStateName(st));
            // the staged run must still be the live one - an abort +
            // new START under a different run id leaves no commit path
            else if (c.run_id != m_core.runId())
                why = "wrong run";
            else
            {
                const std::string old_hash = m_core.package().hash;
                cmds = m_core.onPackageAmended(m_amend_staged.pkg,
                                               m_amend_staged.appended);
                m_package_doc_text = m_amend_staged.pkg_text;
                // package file and run file move together under the
                // fsync/.prev rule - readRunFile refuses a pkg_hash
                // mismatch, so the run file rewrites in the same step
                persistPackage(m_amend_staged.pkg_text, m_amend_staged.hash,
                               m_core.fcLayoutCount());
                m_amend_staged = decltype(m_amend_staged){};
                m_persist_dirty = true;
                persistRunFileNow();
                committed_hash = c.hash;
                journalAppend("AMEND " + c.run_id + " committed " +
                              old_hash + " -> " + c.hash);
            }
        }
    }
    execCommands(cmds);
    if (!why.empty())
    {
        journalAppend("AMEND commit " + c.run_id + " refused: " + why);
        opReply(sender, svOpReplyFail(c.run_id, why));
        return;
    }
    opReply(sender, svOpReplyCommitted(c.run_id, committed_hash));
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
                m_last_armed,
                launchStatusBlock(nowMs()));   // P4F-05 launch block
    }
    opReply(sender, r);
}
