/**
 * @file sv_supervisor_launch.cpp
 * @brief CSupervisor - P4F-05 the launch grant's IO shell.
 *
 * The pure pieces (CSvLaunchGrant store, provenance/decision/route
 * checks) live in launch/sv_launch_*.cpp; this file owns what they may
 * not touch:
 *   - the 1094 verbs `authorize` / `revoke_launch` (audit + the
 *     {a:"grant"} broadcast on every state change),
 *   - the pre-approval decision inside approvalRaiseLocked (trigger
 *     provenance from the request's continuation + binding + registry +
 *     the world model),
 *   - the grant's side effects on the launch stepper (min_bat merge,
 *     use-on-arm, the unattended max_flight_s window),
 *   - tick work: expiry, the engine-edge voids (run_end/fault), the
 *     backstop deadline and the standby preflight schedule,
 *   - de_launch_grant.json persistence (next to the run file).
 */

#include <sstream>

#include "sv_supervisor_internal.hpp"
#include "../inst/de_inst.hpp"


// ------------------------------------------------- shared side effects

/**
 * Every store transition funnels here: the result's journal lines go to
 * the run journal (a replace carries two: VOID replaced + GRANT), the
 * status goes dirty and the {a:"grant"} answer broadcasts to ALL_GCS,
 * then the grant file is rewritten. Lock held by the caller.
 */
void CSupervisor::launchGrantApply (const SvGrantResult& r)
{
    if (!r.changed) return;
    const int64_t now = nowMs();
    std::string line;
    std::istringstream lines(r.journal);
    while (std::getline(lines, line))
        if (!line.empty()) journalAppend(line);

    const SvLaunchGrantRecord* g = m_launch_grant.current();
    const bool valid = m_launch_grant.state() == SvGrantState::VALID;
    const Json_de ms = svOpReplyGrant(
        !m_core.runId().empty() ? m_core.runId() : m_op_run_id,
        g != nullptr ? g->id : std::string(),
        r.ok ? m_launch_grant.stateName() : "rejected",
        r.why,
        valid ? m_launch_grant.leftS(now) : -1,
        valid ? m_launch_grant.usesLeft() : -1);
    opReply("", ms);            // "" target = ANDRUAV_PROTOCOL_SENDER_ALL_GCS
    m_status_dirty = true;
    persistLaunchGrant(now);
}


/// the launch block shared by the 1094 status reply and the 1087 push:
/// {grant,id,left_s,uses_left,ready,reasons,age_s,last_refusal,why};
/// null while the loaded role has no launch envelope
Json_de CSupervisor::launchStatusBlock (const int64_t now) const
{
    if (!m_core.hasPackage() || !m_core.hasLaunchEnvelope())
        return Json_de(nullptr);
    Json_de j = {{"grant", m_launch_grant.stateName()}};
    if (m_launch_grant.current() != nullptr)
        j["id"] = m_launch_grant.id8();
    if (m_launch_grant.state() == SvGrantState::VALID)
    {
        j["left_s"]    = (double) m_launch_grant.leftS(now);
        j["uses_left"] = m_launch_grant.usesLeft();
    }
    if (m_launch_grant.state() == SvGrantState::VOID &&
        !m_launch_grant.voidWhy().empty())
        j["why"] = m_launch_grant.voidWhy();
    // the standby preflight surface (absent while the feature is off)
    if (m_cfg_standby_preflight_s > 0)
    {
        j["ready"] = m_standby_ready;
        j["reasons"] = m_standby_reasons;
        if (m_standby_sent_ms >= 0)
            j["age_s"] = (now - m_standby_sent_ms) / 1000;
    }
    if (!m_launch_last_refusal.empty())
        j["last_refusal"] = m_launch_last_refusal;
    // D4: the FC failsafe report (nav hello + preflight results);
    // absent until the adapter reports, warn absent when empty
    if (!m_nav_fs.is_null())
        j["fs"] = m_nav_fs;
    if (!m_nav_fs_warn.empty())
        j["warn"] = m_nav_fs_warn;
    return j;
}


// ------------------------------------------------------------ the verbs

void CSupervisor::opAuthorize (const std::string& sender, const Json_de& cmd)
{
    const SvOpAuthorize a = svOpParseAuthorize(cmd);
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    if (!a.ok)
    {
        opReply(sender, svOpReplyGrant(a.run_id, "", "rejected",
                                       "bad_grant"));
        return;
    }
    SvLaunchGrantRecord g = a.grant;
    // the authenticated 1094 sender is the decider of record - "by" is
    // display-only (the wire comment's rule)
    g.sender = sender;

    SvGrantCtx ctx;
    ctx.bound        = m_op_bound && a.run_id == m_op_run_id;
    ctx.run          = m_op_run_id;
    ctx.self_party   = de::CAndruavUnitMe::getInstance()
                       .getUnitInfo().party_id;
    ctx.allow_auto_launch = m_cfg_allow_auto_launch;
    if (m_core.hasPackage())
    {
        ctx.pkg_role          = m_core.package().role;
        ctx.has_envelope      = m_core.hasLaunchEnvelope();
        ctx.pkg_envelope_hash = m_core.launchEnvelopeHash();
        ctx.env_valid_for_s   = m_core.launchEnvelope().valid_for_s;
        ctx.env_max_launches  = m_core.launchEnvelope().max_launches;
    }
    launchGrantApply(m_launch_grant.accept(g, ctx, nowMs()));
}


void CSupervisor::opRevokeLaunch (const std::string& sender, const Json_de& cmd)
{
    const SvOpRevoke r = svOpParseRevoke(cmd);
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    // a revoke only speaks for the run we are bound to (the grant is
    // bound to it too) - a mismatched run is rejected, never applied
    const std::string cur = !m_core.runId().empty() ? m_core.runId()
                                                    : m_op_run_id;
    if (!r.ok ||
        (!r.run_id.empty() && !cur.empty() && r.run_id != cur))
    {
        opReply(sender, svOpReplyGrant(r.run_id, "", "rejected",
                                       !r.ok ? "unknown_grant" : "wrong_run"));
        return;
    }
    launchGrantApply(m_launch_grant.revoke(r.grant_id));
}


// ------------------------------------------------------ trigger provenance

bool CSupervisor::partyIsGcs (const std::string& party) const
{
    if (party.empty()) return false;
    return de::CAndruavUnits::getInstance().getUnitByName(party)
            ->getUnitInfo().is_gcs;
}


/**
 * Classify the trigger a launch approval's continuation names. The
 * continuation's event carries the P4F-05 `rl`/`via` markers stamped at
 * receipt; `manual:true` (operator activate) is its own class. WORLD
 * resolves the named target against the LOCAL world-model table (an
 * unknown tid leaves state_by "" -> the provenance refuses it).
 */
SvLaunchTrigger CSupervisor::launchTriggerFor (const Json_de& cont) const
{
    SvLaunchTrigger t;
    const Json_de ev =
        (cont.is_object() && cont.contains("event") && cont["event"].is_object())
        ? cont["event"] : Json_de(nullptr);
    if (cont.is_object() && cont.value("manual", false))
    {
        t.kind = SvTrigKind::MANUAL;
        return t;
    }
    if (ev.is_null())
    {
        // a continuation without an event is the manual path
        t.kind = SvTrigKind::MANUAL;
        return t;
    }
    t.src        = ev.value("src", std::string());
    t.rl         = ev.value("rl",  std::string());
    t.event_name = ev.value("n",   std::string());
    const std::string via = ev.value("via", std::string());

    if (via == "legacy")
    {
        t.kind = SvTrigKind::LEGACY;
        return t;
    }
    if (via == "gcs")
    {
        t.kind = SvTrigKind::GCS_FIRE;
        return t;
    }
    if (via == "local" || t.src == "self")
    {
        // an in-process event: world-model pattern events resolve their
        // target; anything else is our own state firing a `self` trigger
        if (t.event_name.rfind("sys.target_", 0) == 0)
        {
            t.kind = SvTrigKind::WORLD;
            const std::string tid = inst::svInstEventTid(ev);
            for (const world::WmTarget& wt : m_world_model.targets())
                if (wt.target_id == tid)
                {
                    t.wm_state_by       = wt.state_by;
                    t.wm_member_sources = wt.member_sources;
                    break;
                }
        }
        else
            t.kind = SvTrigKind::SELF;
        return t;
    }
    // via "bus" (or an event that predates the marker): registry +
    // binding classify it - a relay passes the src AND the rl rules
    t.src_is_gcs = partyIsGcs(t.src);
    t.rl_is_gcs  = !t.rl.empty() && partyIsGcs(t.rl);
    if (!t.rl.empty())
        t.kind = SvTrigKind::BUS_RELAY;
    else if (t.src_is_gcs && m_op_party_roles.count(t.src) == 0)
        t.kind = SvTrigKind::GCS_BUS;
    else
        t.kind = SvTrigKind::BUS;
    return t;
}


// ------------------------------------------------------------- persistence

void CSupervisor::persistLaunchGrant (const int64_t now)
{
    // caller holds m_lock - the file sits next to de_run.json
    const std::string path =
        (std::filesystem::path(m_run_file_path).parent_path() /
         "de_launch_grant.json").string();
    if (m_launch_grant.state() == SvGrantState::NONE ||
        !m_core.hasPackage())
    {
        // never leave a stale file claiming a live grant
        std::error_code ec;
        std::filesystem::remove(path, ec);
        return;
    }
    const Json_de j = m_launch_grant.serialize(
        now, svBootId(), m_core.package().hash,
        !m_core.runId().empty() ? m_core.runId() : m_op_run_id);
    m_grant_persist_ms = now;
    if (!svAtomicWriteFile(path, j.dump()))
    {
        PLOG(plog::error) << "CSupervisor: cannot write " << path;
    }
}


void CSupervisor::restoreLaunchGrant (const int64_t now)
{
    // caller holds m_lock - runs after the package + binding restore
    const std::string path =
        (std::filesystem::path(m_run_file_path).parent_path() /
         "de_launch_grant.json").string();
    std::ifstream f(path);
    if (!f.is_open()) return;
    const std::string text((std::istreambuf_iterator<char>(f)),
                           std::istreambuf_iterator<char>());
    Json_de j;
    try
    {
        j = Json_de::parse(text);
    }
    catch (...)
    {
        std::error_code ec;
        std::filesystem::remove(path, ec);   // unreadable -> drop it
        return;
    }
    launchGrantApply(m_launch_grant.restore(
        j, svBootId(),
        m_core.hasPackage() ? m_core.package().hash : std::string(),
        !m_core.runId().empty() ? m_core.runId() : m_op_run_id, now));
}


// ------------------------------------------------------------------ tick

void CSupervisor::launchTickLocked (const int64_t now,
                                    std::vector<SvCommand>& cmds,
                                    Json_de& send)
{
    send = Json_de(nullptr);

    // grant expiry (steady clock; the store owns the reason)
    launchGrantApply(m_launch_grant.tick(now));

    // the engine-edge voids: leaving RUNNING/PAUSED ends the run the
    // grant was bound to - FAULT gets its own reason
    const SvEngineState st = m_core.engineState();
    const bool live = (st == SvEngineState::RUNNING ||
                       st == SvEngineState::PAUSED);
    if (m_engine_was_live && !live)
        launchGrantApply(m_launch_grant.voidGrant(
            st == SvEngineState::FAULT ? "fault" : "run_end"));
    m_engine_was_live = live;

    // the max_flight_s backstop: an armed vehicle past the window goes
    // home through the same CONTINGENCY + NAV_MODE rtl path a package
    // handler takes. Firing spends the deadline only - the window
    // still ends on the disarm (LAUNCH_DONE) or a pilot takeover, so
    // the forced return leg journals its ending like any other
    if (m_unattended.active && m_last_armed &&
        m_unattended.deadline_ms >= 0 && now >= m_unattended.deadline_ms)
    {
        m_unattended.deadline_ms = -1;
        std::vector<SvCommand> lc = m_core.onLaunchTimeLimit(now);
        cmds.insert(cmds.end(), lc.begin(), lc.end());
    }

    // the periodic grant file refresh (the left_s the GCS shows stays
    // honest across a restart)
    if (m_launch_grant.state() == SvGrantState::VALID &&
        now - m_grant_persist_ms >= 60000)
        persistLaunchGrant(now);

    // standby preflight: while a grant is valid and the unit sits
    // disarmed + idle, re-check the preflight on the sv_standby_
    // preflight_s cadence (its result owns a shell nav id - it never
    // touches the launch stepper or the core's pending nav)
    if (m_cfg_standby_preflight_s > 0 && m_nav_hello_seen &&
        !m_last_armed && !m_launch.active &&
        m_launch_grant.state() == SvGrantState::VALID &&
        m_standby_nav_id < 0 &&
        m_core.hasPackage() && m_core.hasLaunchEnvelope() &&
        m_core.missionState() != SvMissionState::ACTIVE &&
        m_core.missionState() != SvMissionState::ACTIVATING &&
        now >= m_standby_next_ms)
    {
        m_standby_nav_id  = ++m_io_nav_counter;
        m_standby_sent_ms = now;
        m_standby_next_ms = now + m_cfg_standby_preflight_s * 1000;
        send = {{"a", "preflight"}, {"id", m_standby_nav_id}};
        // the battery floor is the launch one: max(params.launch_min_bat,
        // envelope.min_bat) - the same merge the grant launch applies
        double min_bat = 60;
        if (m_core.package().params.is_object())
        {
            const Json_de b =
                m_core.package().params.value("launch_min_bat", Json_de());
            if (b.is_number()) min_bat = b.get<double>();
        }
        min_bat = std::max(min_bat, m_core.launchEnvelope().min_bat);
        send["min_bat"] = min_bat;
    }
    else if (m_launch_grant.state() != SvGrantState::VALID &&
             (m_standby_ready || !m_standby_reasons.empty()))
    {
        // grant gone - the standby surface resets with it
        m_standby_ready   = false;
        m_standby_reasons = Json_de::array();
        m_standby_sent_ms = -1;
        m_standby_nav_id  = -1;
    }
}


/**
 * A standby preflight result owns its nav id. The adapter answers with
 * {ok:true} or {ok:false, reasons:[...]}; the surface keeps
 * ready/reasons/age_s and journals only on a change (STANDBY_READY /
 * STANDBY_NOT_READY <reasons>). Returns true when the id was ours.
 */
bool CSupervisor::standbyPreflightResult (const int nav_id, const bool ok,
                                          const Json_de& ms,
                                          const int64_t now)
{
    if (m_standby_nav_id < 0 || nav_id != m_standby_nav_id) return false;
    m_standby_nav_id = -1;
    (void) now;
    Json_de reasons = Json_de::array();
    if (!ok)
    {
        if (ms.contains("reasons") && ms["reasons"].is_array())
            for (const Json_de& w : ms["reasons"])
                if (w.is_string()) reasons.push_back(w.get<std::string>());
        if (reasons.empty())
            reasons.push_back(ms.value("err", std::string("preflight failed")));
    }
    if (ok && !m_standby_ready)
        journalAppend("STANDBY_READY");
    else if (!ok && (m_standby_ready || reasons != m_standby_reasons))
    {
        std::string joined;
        for (const Json_de& w : reasons)
        {
            if (!joined.empty()) joined += ",";
            joined += w.get<std::string>();
        }
        journalAppend("STANDBY_NOT_READY " + joined);
    }
    // D4: the preflight result also reports the FC failsafe params +
    // the degraded-but-not-refusing warnings
    if (ms.contains("fs"))
        m_nav_fs = ms["fs"];
    if (ms.contains("warn") && ms["warn"].is_array())
        m_nav_fs_warn = ms["warn"];
    m_standby_ready   = ok;
    m_standby_reasons = reasons;
    m_status_dirty    = true;   // ready/reasons/age_s/fs moved
    return true;
}
