/**
 * @file sv_supervisor_world.cpp
 * @brief CSupervisor - world-model shell and phase divergence.
 */

#include "sv_supervisor_internal.hpp"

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

    // P4B-08: a "serves" event (declaration carries "serves": "<cls>")
    // is a world-model mark, not a detection - its payload tid names
    // the target it served. The op-wide map rides fleet.event_serves
    // like event_targets; pkg.events is the fallback.
    std::string serves_cls;
    if (pkg.fleet.is_object() && pkg.fleet.contains("event_serves") &&
        pkg.fleet["event_serves"].is_object())
    {
        const auto es = pkg.fleet["event_serves"].find(e.n);
        if (es != pkg.fleet["event_serves"].end() && es->is_string())
            serves_cls = es->get<std::string>();
    }
    if (serves_cls.empty())
    {
        const auto decl_it = pkg.events.find(e.n);
        if (decl_it != pkg.events.end() && decl_it->is_object() &&
            decl_it->contains("serves") && (*decl_it)["serves"].is_string())
            serves_cls = (*decl_it)["serves"].get<std::string>();
    }
    if (!serves_cls.empty())
    {
        const std::string tid =
            (e.p.is_object() && e.p.contains("tid") &&
             e.p["tid"].is_string()) ? e.p["tid"].get<std::string>() : "";
        if (tid.empty()) return;             // no anchor - nothing to mark
        world::WmServesMark mark;
        mark.id = e.id;
        mark.target_ref = tid;
        mark.fleet_ms = (double) e.t;
        mark.source_party = e.src;
        mark.fact_sequence = e.fq;
        if (!m_world_model.noteServes(mark)) return;   // dedupe by envelope id
        Json_de rec = world::CWorldModel::servesJson(mark);
        rec["k"] = "sv";
        wmLogLocked(rec);
        m_world_model_dirty = true;
        return;
    }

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

    // B4-02: the accepted-label list rides fleet.event_target_classes
    // (op-wide like event_targets). Present and well-formed => a string
    // payload "class" must be a member; absent/malformed => the
    // equality-to-target test above stands. Role-scoped pkg.events
    // carries "classes" too, checked only when the fleet map has none.
    std::vector<std::string> accepted;
    const std::vector<std::string>* accepted_ptr = nullptr;
    if (pkg.fleet.is_object() && pkg.fleet.contains("event_target_classes") &&
        pkg.fleet["event_target_classes"].is_object())
    {
        const auto lc = pkg.fleet["event_target_classes"].find(e.n);
        if (lc != pkg.fleet["event_target_classes"].end() && lc->is_array())
        {
            for (const Json_de& s : *lc)
                if (s.is_string())
                    accepted.push_back(s.get<std::string>());
        }
    }
    if (accepted.empty())
    {
        const auto decl_it = pkg.events.find(e.n);
        if (decl_it != pkg.events.end() && decl_it->is_object() &&
            decl_it->contains("classes") && (*decl_it)["classes"].is_array())
        {
            for (const Json_de& s : (*decl_it)["classes"])
                if (s.is_string())
                    accepted.push_back(s.get<std::string>());
        }
    }
    if (!accepted.empty()) accepted_ptr = &accepted;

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
                                   cls, d, accepted_ptr))
        return;
    d.fact_sequence = e.fq;                 // P4F-03: replay metadata
    d.event_name    = e.n;
    // P4B-08: receiver-local origin instant - the auto_with_veto local
    // form measures its window from rx_mono - age (CLOCK.md)
    d.origin_ms = now - e.age;
    if (!m_world_model.noteDetection(d)) return;         // dedupe by envelope id
    (void) cmds;
    // W8: one append-log line (not a full run-file rewrite), and the
    // recompute is batched to the next tick (a catch-up burst of
    // detections costs one recompute, not hundreds)
    Json_de rec = world::CWorldModel::detectionJson(d);
    rec["k"] = "d";
    wmLogLocked(rec);
    m_world_model_dirty = true;
}


// -------------------------------------------- MP-0217 track resolve

bool CSvTrackResolver::svResolveTrack (const SvSensorStep& step,
                                       SvTrackLockTarget& out) const
{
    // caller holds the supervisor's m_lock (the lane calls this from
    // its locked paths); the direct selectors are a local lock - trk
    // ids and class labels are per-detector, never fleet-global
    const std::string self =
        de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;
    const Json_de& sel = step.with;
    if (!sel.is_object()) return false;

    if (sel.contains("trk") && sel["trk"].is_number_integer())
    {
        out.party = self;
        out.trk   = std::to_string(sel["trk"].get<int64_t>());
        return true;
    }
    if (sel.contains("cls") && sel["cls"].is_string() &&
        !sel["cls"].get<std::string>().empty())
    {
        out.party = self;
        out.cls   = sel["cls"].get<std::string>();
        return true;
    }
    if (owner == nullptr) return false;
    return svResolveTrackTarget(owner->m_world_model.targets(),
                                owner->m_world_model.detections(),
                                sel, out);
}


void CSupervisor::wmConfigurePoliciesLocked ()
{
    // the per-class confirmation policies ride pkg.confirm verbatim;
    // anything unreadable parses to operator_confirm (fail safe)
    std::map<std::string, world::WmPolicy> policies;
    if (m_core.hasPackage())
    {
        const Json_de& confirm = m_core.package().confirm;
        if (confirm.is_object())
            for (auto it = confirm.begin(); it != confirm.end(); ++it)
                policies[it.key()] = world::wmPolicyFromConfirm(it.value());
    }
    m_world_model.configurePolicies(policies);
}


void CSupervisor::wmRecomputeLocked (const int64_t now,
                                     std::vector<SvCommand>& cmds)
{
    wmConfigurePoliciesLocked();
    // the instants auto_with_veto evaluates against: the fleet form
    // when the clock is synced-or-holdover, the local form otherwise
    world::WmClock clock;
    clock.tq = m_clock.clockQuality(now);
    clock.now_fleet = clock.tq >= 1 ? (double) m_clock.nowFleet(now) : 0;
    clock.now_mono = (double) now;
    std::vector<std::string> dropped;
    const world::WmDiff diff = m_world_model.recompute(&clock, &dropped);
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
        // a born-confirmed target (e.g. k_sources_within with enough
        // sources in its first detection) has no continuing cluster, so
        // no stateChanged entry - the initial state still belongs in the
        // journal and on sys.target_state for gates keyed on it. A
        // born-candidate does transition (candidate -> confirmed), so
        // its state arrives through stateChanged - emitting here too
        // would double-fire sys.target_state missions.
        if (t.state != world::WmState::Candidate)
        {
            journalAppend(std::string("WM_STATE ") + t.target_id + " " +
                          world::wmStateName(t.state) + " by " +
                          t.state_by);
            Json_de p = tpayload(t);
            p["from"] = "-";
            tc = onLocalEvent("sys.target_state", p, now);
            cmds.insert(cmds.end(), tc.begin(), tc.end());
        }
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
                      world::wmStateName(sc.to) + " by " +
                      sc.target.state_by);
        Json_de p = tpayload(sc.target);
        p["from"] = world::wmStateName(sc.from);
        std::vector<SvCommand> tc =
            onLocalEvent("sys.target_state", p, now);
        cmds.insert(cmds.end(), tc.begin(), tc.end());
    }

    // P4B-08: the veto clock form a pending/confirmed auto_with_veto
    // target ran on - journaled once per (tid, form), so a peer falling
    // back to local time does not spam the log every tick
    for (const world::WmTarget& t : m_world_model.targets())
    {
        if (t.veto_clock.empty()) continue;
        const auto it = m_world_model_veto_clock_reported.find(t.target_id);
        if (it == m_world_model_veto_clock_reported.end() ||
            it->second != t.veto_clock)
        {
            journalAppend("VETO_CLOCK " + t.target_id + " " + t.veto_clock);
            m_world_model_veto_clock_reported[t.target_id] = t.veto_clock;
        }
    }
    for (auto it = m_world_model_veto_clock_reported.begin();
         it != m_world_model_veto_clock_reported.end(); )
    {
        // forget tids that left the table or the veto path - a later
        // veto window journals its form again
        const world::WmTarget* t = nullptr;
        for (const world::WmTarget& x : m_world_model.targets())
            if (x.target_id == it->first) { t = &x; break; }
        if (t == nullptr || t->veto_clock.empty())
            it = m_world_model_veto_clock_reported.erase(it);
        else ++it;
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
            // 'served' is never an operator decision - it comes only
            // from a serves-declared event (the GCS drops it too)
            if (tid.empty() || !world::wmStateParse(sts, st) ||
                st == world::WmState::Served) continue;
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
    m_world_model_veto_clock_reported.clear();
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
        world::WmServesMark mark;
        if (k == "d" && world::CWorldModel::detectionFromJson(r, d))
            m_world_model.noteDetection(d);
        else if (k == "t" && world::CWorldModel::detectionFromJson(r, d))
            m_world_model.restoreTombstone(d);
        else if (k == "x")
            m_world_model.noteTombstone(r.value("id", ""));
        else if (k == "o" && world::CWorldModel::decisionFromJson(r, o))
            m_world_model.noteDecision(o);
        else if (k == "sv" && world::CWorldModel::servesFromJson(r, mark))
            m_world_model.noteServes(mark);
    }
    m_world_model.recompute();               // the restored table: no events
    // P4B-08: the restore recompute ran without a clock - force one
    // clocked recompute on the first tick so a restored auto_with_veto
    // window picks its fleet/local form (and vetoPending() keeps it
    // ticking until the flip)
    m_world_model_dirty = true;
    m_world_model_log_reset = false;
    m_world_model_log_lines = lines;
}
