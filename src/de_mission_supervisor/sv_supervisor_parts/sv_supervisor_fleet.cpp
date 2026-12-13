/**
 * @file sv_supervisor_fleet.cpp
 * @brief CSupervisor - bus delivery, roster, clock, ping, twins.
 */

#include "sv_supervisor_internal.hpp"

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
        // P4B-08: a serves mark is a fact like a detection - late units
        // must replay it to converge on "served"
        if (pkg.fleet.contains("event_serves") &&
            pkg.fleet["event_serves"].is_object())
            for (auto it = pkg.fleet["event_serves"].begin();
                 it != pkg.fleet["event_serves"].end(); ++it)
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

    // P4B-09: an approval decision {req, decision, by} is never latched
    // and never enters the lanes - the approval table resolves it here
    // (addressing + req matching live in approvalEventLocked)
    if (e.n == "sys.approval")
    {
        std::vector<SvCommand> ac;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            approvalEventLocked(e, nowMs(), ac);
        }
        execCommands(ac);
        return;
    }

    // MP-0217: a remote unit's track step asks THIS unit (the observing
    // party the envelope was addressed to) to (un)lock its cam-matched
    // tracker - never latched, never a lane event; the local dispatch
    // path runs the cam-pinned invoke
    if (e.n == "sys.track.lock" || e.n == "sys.track.unlock")
    {
        const bool is_lock = (e.n == "sys.track.lock");
        std::vector<SvCommand> tc;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            SvCommand c;
            c.kind = is_lock ? SvCmdKind::TRACK_LOCK : SvCmdKind::TRACK_UNLOCK;
            c.action = is_lock ? "visual_tracker.lock"
                               : "visual_tracker.unlock";
            // the remote sender's action id rides the invoke for
            // traceability; the receiver generates one when absent
            c.action_id = e.p.is_object() ? e.p.value("aid", "") : "";
            if (c.action_id.empty())
                c.action_id = m_core.runId() + ":s:track:" + e.src +
                              ":" + std::to_string(e.seq);
            Json_de params = Json_de::object();
            if (e.p.is_object())
            {
                if (e.p.contains("trk"))      params["trk"]   = e.p["trk"];
                if (e.p.contains("class"))    params["class"] = e.p["class"];
                if (e.p.contains("cam"))      params["cam"]   = e.p["cam"];
            }
            c.with = params;
            tc.push_back(c);
            tc.push_back(SvCommand::journal("TRACK_RX " + e.n + " from " +
                    e.src + " id=" + c.action_id));
        }
        execCommands(tc);
        return;
    }

    // P4B-05: allocation traffic is never latched, never a fact and
    // never enters the event lanes - the alloc state machine handles
    // it here (bids/assigns/claims/releases; progress is reserved)
    if (e.n.rfind("sys.alloc.", 0) == 0)
    {
        std::vector<SvCommand> ac;
        {
            std::lock_guard<std::recursive_mutex> lock(m_lock);
            allocEventLocked(e, ac);
        }
        execCommands(ac);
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
    // P4F-05: relay + transport for the launch-grant provenance
    meta.rl   = e.rl;
    meta.via  = "bus";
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
        m_status_dirty = true;          // the latch grew the "seen" log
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
    meta.via = "local";     // P4F-05: in-process trigger (sys.peer_* etc.)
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
        // P4B-06: claims we missed while the peer was down re-check
        // our own sector - a returning owner never resumes an adopted one
        m_takeover.onPeerBack(tr.party_id, (uint64_t) now);
        takeoverRunLocked(cmds);
    }
}


/**
 * TASK-07.1: the manager's congestion level (0-3) changed - rescale
 * the roster send rate. A level change that moves the effective rate
 * forces one roster so peers re-derive stale/lost from the new "hz"
 * before the longer gap starts; signature-change bursts are untouched.
 * Runs on the manager's 1 Hz main-thread tick; the roster tick itself
 * runs under m_lock on the supervisor thread.
 */
void CSupervisor::onCongestionLevel (const int level)
{
    std::lock_guard<std::recursive_mutex> lock(m_lock);
    if (level == m_congestion_level) return;
    m_congestion_level = level;
    const double hz = svRosterEffectiveHz(m_cfg_roster_rate_hz,
                                          m_cfg_roster_scale, level);
    if (hz == m_roster_effective_hz) return;
    m_roster_effective_hz = hz;
    m_roster_rate_dirty = true;          // one roster at once (throttled)
    char buf[64];
    std::snprintf(buf, sizeof(buf), "ROSTER_RATE lvl=%d hz=%.3f",
                  level, hz);
    journalAppend(buf);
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
            // P4B-06: LOST (never STALE) orphans the party's sectors
            m_takeover.onPeerLost(tr.party_id, (uint64_t) now);
            takeoverRunLocked(cmds);
        }
        else if (tr.to == bus::EvPeerState::ALIVE &&
                 tr.from == bus::EvPeerState::LOST)
        {
            m_bus.onPartyBack(tr.party_id);    // P4A-05 catch-up resends
            std::vector<SvCommand> pc = onLocalEvent("sys.peer_back",
                {{"party", tr.party_id}, {"role", tr.role}}, now);
            cmds.insert(cmds.end(), pc.begin(), pc.end());
            m_takeover.onPeerBack(tr.party_id, (uint64_t) now);
            takeoverRunLocked(cmds);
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
    // TASK-07.1: a congestion-level rate change forces one roster on
    // the same throttled change path - the new "hz" reaches peers
    // before the longer gap, so nobody marks us stale
    const bool forced = m_roster_rate_dirty;
    m_roster_rate_dirty = false;
    const bool changed = forced || sig != m_roster_signature;
    m_roster_signature = sig;
    const int64_t period = (int64_t) (1000.0 / m_roster_effective_hz);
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
    // P4B-07: the current altitude layer - -2 on the ground, -1 on a
    // non-allocated (static) mission, the claimed layer while an
    // allocated sector mission flies; a role that reserved a layer
    // reports it while airborne. Static units never fly -> -2, and
    // they carry "stc" so peers skip them in separation checks.
    int alt_layer = -2;
    if (ui.is_flying)
    {
        alt_layer = m_alloc.activeLayer();
        if (alt_layer < 0 && m_core.hasPackage() &&
            m_core.package().role_layer >= 0)
            alt_layer = m_core.package().role_layer;
    }
    ms["al"] = alt_layer;
    if (vehicleClassNow() == "static") ms["stc"] = true;
    // our effective send rate (TASK-07.1: scaled by congestion):
    // receivers derive stale/lost from it
    if (m_roster_effective_hz != bus::CEvRoster::EV_ROSTER_HZ_DEFAULT)
        ms["hz"] = m_roster_effective_hz;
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
        // TASK-SU-06: "pa" = position age in seconds while the unit's
        // position source is stale (holding the last known fix); omitted
        // while the source is fresh. GCS renders it as a stale marker.
        const int64_t pos_age_s =
            de::comm::CUavosModulesManager::getInstance().positionAgeSeconds();
        if (pos_age_s >= 0) ms["pa"] = pos_age_s;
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
    // TASK-07: the roster rides the same send_msg path as events -
    // the hook keys it "roster" in REPLACE mode so a fresher state
    // swaps the queued copy in place
    if (m_bus.send_msg)
        m_bus.send_msg(Json_de{{"mt", TYPE_AndruavMessage_DE_ROSTER},
                               {"tg", ANDRUAV_PROTOCOL_SENDER_ALL},
                               {"ms", std::move(ms)}});
}


// -------------------------------------------- P4B-07 separation

Json_de CSupervisor::sepPeersJsonLocked (const int64_t now) const
{
    // [{party,pos,age_ms,is_static}] - the exact shape the pure
    // svSepPeers filter (and the inst ctx peers root) consumes
    Json_de peers = Json_de::array();
    for (const bus::EvRosterPeerView& v : m_roster.peerViews(now))
    {
        if (v.entry == nullptr || !v.entry->is_object()) continue;
        const Json_de& e = *v.entry;
        Json_de peer = {{"party",  e.value("src", "")},
                        {"age_ms", v.age_ms}};
        if (e.contains("pos")) peer["pos"] = e["pos"];
        if (e.value("stc", false)) peer["is_static"] = true;
        peers.push_back(std::move(peer));
    }
    return peers;
}


void CSupervisor::sepTickLocked (const int64_t now)
{
    // the monitor decides over a live run's roster; a static unit
    // cannot collide - it neither alerts nor counts (SU amendment)
    const SvEngineState st = m_core.engineState();
    const bool monitoring =
        m_core.hasPackage() && m_core.package().has_fleet &&
        (st == SvEngineState::RUNNING || st == SvEngineState::PAUSED) &&
        vehicleClassNow() != "static";
    if (!monitoring)
    {
        m_sep_active = Json_de::array();
        return;
    }
    if (now < m_sep_next_ms) return;
    m_sep_next_ms = now + 1000;      // spec: one decision per second

    Json_de last = Json_de::object();
    for (const auto& kv : m_sep_last_ms) last[kv.first] = kv.second;
    const Json_de self_json = m_inst_ctx.svInstSelfJson();
    const Json_de params = m_core.package().params.is_object()
                         ? m_core.package().params : Json_de::object();
    const Json_de r = sep::svSepCheck({
        {"now_ms",     now},
        {"self",       self_json},
        {"peers",      sepPeersJsonLocked(now)},
        {"min_hsep_m", params.value("min_hsep_m", Json_de())},
        {"min_vsep_m", params.value("min_vsep_m", Json_de())},
        {"sep_policy", params.value("sep_policy", Json_de())},
        {"last_ms",    last},
    });

    const Json_de next_sep = r.value("sep", Json_de::array());
    if (next_sep != m_sep_active)
    {
        m_sep_active = next_sep;      // hit appeared OR cleared - the
        m_status_dirty = true;        // 1087 "sep" field follows it
    }
    for (const Json_de& n : r.value("notify", Json_de::array()))
    {
        const std::string party = n.value("party", "");
        if (party.empty()) continue;
        m_sep_last_ms[party] = now;
        journalAppend("SEP_ALERT " + party +
                      " h=" + n.value("h", Json_de(0.0)).dump() +
                      " v=" + n.value("v", Json_de(0.0)).dump());
    }
    if (r.contains("block_until_ms") && r["block_until_ms"].is_number())
        m_core.setSepBlockUntil((int64_t) r["block_until_ms"].get<double>());
}


void CSupervisor::sepResetLocked ()
{
    m_sep_next_ms = 0;
    m_sep_last_ms.clear();
    m_sep_active = Json_de::array();
}


// -------------------------------------------- P4A-07 clock (T2-T4)

void CSupervisor::clockJournalLocked (const int64_t now)
{
    // CLOCK.md T4: "CLOCK tq=<n> err_ms=<e> fleet_minus_unix_ms=<d>
    // [gps_ms=<g>]" - gps_ms is the FC's SYSTEM_TIME unix ms, carried
    // for comparison only (GPS is never a clock source)
    const int64_t fleet = m_clock.nowFleet(now);
    // wall-clock: journal stamp per GL-0122 decision 7 - comparison vs unix ms
    const int64_t unix_ms = (int64_t) std::chrono::duration_cast<
        std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();  // wall-clock: journal stamp per GL-0122 decision 7 - wall epoch, not sim time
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


void CSupervisor::onModuleEvent (const std::string& d, const Json_de& payload,
                                 const std::string& sender,
                                 const bool allow_fleet)
{
    if (!isV2()) return;

    // P4A-04: a package-declared local module event republishes as a
    // fleet 1090 envelope sourced to this unit (publish() delivers it
    // locally once); an undeclared one stays on the local path. Only
    // inside a run (outside one there is no run id to scope it to), and
    // never for an intermodule-only message (the module kept it local).
    const std::string name = svEventLatchName(d);
    Json_de wire_payload = payload;
    bool republish = false;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        // MP-0521: stamp this unit's position into a declared pos:"geo"
        // event the producer left positionless - the stamped copy is
        // what latches locally AND what the 1090 envelope carries, so
        // every peer's fact sees the origin's fix
        wire_payload = eventPayloadWithSelfPos(name, payload);
        const SvEngineState st = m_core.engineState();
        republish = bus::evShouldRepublish(
            allow_fleet, m_bus.isActive(),
            st == SvEngineState::RUNNING || st == SvEngineState::PAUSED,
            m_core.package().declaresEvent(name));
    }
    if (!republish)
    {
        onExternalEvent(d, payload, sender);
        return;
    }
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        m_bus.publish(name, wire_payload);
    }
    drainBus();
    // GF-02: no Sync_EventFire twin to _AGN_ - the 1090 envelope is the
    // only copy that leaves the unit
}
