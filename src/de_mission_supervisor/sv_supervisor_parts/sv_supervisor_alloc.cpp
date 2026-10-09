/**
 * @file sv_supervisor_alloc.cpp
 * @brief CSupervisor - P4B-05 allocation wiring.
 *
 * The core decides WHEN an allocation begins (an allocated template won
 * its trigger -> ALLOC_BEGIN); CSvAlloc owns the per-aid state machine
 * (bids, coordinator publish, deterministic fallback, claims); this file
 * binds the two under m_lock. All bus traffic is a publish() to the
 * fleet binding - the bus handles dedupe/acks/catch-up (G2, G3); the
 * envelopes carry the reserved sys.alloc.* names so they never latch.
 */

#include "sv_supervisor_internal.hpp"

#include "../inst/de_inst.hpp"
#include "../geo/geo_generators.hpp"
#include "../alloc/alloc_progress.hpp"

using de::mission_supervisor::CSupervisor;
using de::mission_supervisor::SvCommand;
using de::mission_supervisor::alloc::SvAllocHooks;
using de::mission_supervisor::SvTakeoverHooks;
using de::mission_supervisor::SvTkoCommand;


// ------------------------------------------------------------- binding

void CSupervisor::allocBindHooks ()
{
    SvAllocHooks h;
    // the alloc spec expressions see exactly the inst ctx the
    // instantiation will see (event/target/self/op - never `alloc`)
    h.inst_ctx = [this] (const Json_de& event)
    {
        return m_core.buildInstCtx(event);
    };
    h.alt_layers = [this] ()
    {
        return (m_core.hasPackage() && m_core.package().alt_layers.is_object())
             ? m_core.package().alt_layers : Json_de::object();
    };
    // P4B-07: the op's reserved layers ride the package; the in-use
    // ones come from this unit's roster snapshot (non-LOST peers' al)
    h.reserved = [this] ()
    {
        return (m_core.hasPackage() &&
                m_core.package().reserved_layers.is_array())
             ? m_core.package().reserved_layers : Json_de::array();
    };
    h.al_used = [this] ()
    {
        Json_de layers = Json_de::array();
        for (const bus::EvRosterPeerView& v : m_roster.peerViews(nowMs()))
        {
            if (v.state == bus::EvPeerState::LOST || v.entry == nullptr)
                continue;
            const Json_de& al = v.entry->value("al", Json_de());
            if (al.is_number_integer() && al.get<int>() >= 0)
                layers.push_back(al.get<int>());
        }
        return layers;
    };
    h.now_fleet_ms = [this] ()
    {
        const int64_t n = nowMs();
        return m_clock.clockQuality(n) >= 1 ? m_clock.nowFleet(n) : 0;
    };
    // every alloc envelope rides the bus to the fleet binding: seq +
    // fleet ts + dedupe + ack tracking + late-peer catch-up. "" tgt -
    // the envelope names no world-model target.
    h.publish = [this] (const std::string& name, const Json_de& payload)
    {
        m_bus.publish(name, payload, "");
    };
    h.journal = [this] (const std::string& kind, const std::string& text)
    {
        journalAppend(kind + " " + text);
    };
    h.activate = [this] (const std::string& mission_id,
                         const Json_de& event, const Json_de& alloc_ctx,
                         const std::string& ak)
    {
        // P4F-05: ak carries the begin's approved kind (D7)
        return m_core.onAllocActivate(mission_id, event, alloc_ctx,
                                      nowMs(), ak);
    };
    h.withdraw = [this] (const std::string& instance_key)
    {
        return m_core.onMissionWithdrawn(instance_key, nowMs());
    };
    h.active_mission = [this] ()
    {
        return m_core.activeMissionId();
    };
    h.approval_pending = [this] (const std::string& mission_id)
    {
        return m_approval.hasPendingFor(mission_id);
    };
    h.self_party = [] ()
    {
        return de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;
    };
    h.flight_capable = [this] ()
    {
        return m_core.hasPackage() && m_core.package().hasFlightMissions();
    };
    // P4B-06: loseClaim's release carries the takeover layer's done
    // snapshot so the fleet inherits the real unfinished-work state
    h.sector_done = [this] (const std::string& aid, const int index)
    {
        return m_takeover.sectorDone(aid, index);
    };
    m_alloc.bind(h);
}


/* ================================================================== *
 *  P4B-06: sector progress + takeover wiring                          *
 * ================================================================== */

namespace
{

/// the alloc ctx the accepted assign recorded for `index` - the shape
/// CSvAlloc::acceptAssign mints; Json null when the sector is unknown
Json_de svAssignedSectorCtx (const alloc::SvAllocState& st, const int index)
{
    if (!st.assign.is_object() || !st.assign.contains("sectors") ||
        !st.assign["sectors"].is_array())
        return Json_de(nullptr);
    for (const Json_de& s : st.assign["sectors"])
    {
        if (!s.is_object() || !s.contains("index") ||
            !s["index"].is_number()) continue;
        if ((int) s["index"].get<double>() != index) continue;
        return Json_de{
            {"sector",    s.value("poly", Json_de())},
            {"index",     index},
            {"n",         (int) st.assign["sectors"].size()},
            {"layer",     s.value("layer", 0)},
            {"layer_alt", s.value("layer_alt", 0.0)},
        };
    }
    return Json_de(nullptr);
}

} // anonymous namespace


void CSupervisor::takeoverBindHooks ()
{
    SvTakeoverHooks h;
    h.self_party = [] ()
    {
        return de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;
    };
    h.flight_capable = [this] ()
    {
        return m_core.hasPackage() && m_core.package().hasFlightMissions();
    };
    // our own flight posture: what a candidate check needs (idle =
    // RUNNING with no active mission - an end.hold park reads the same)
    h.posture = [this] () -> Json_de
    {
        Json_de pos = Json_de(nullptr);
        const de::ANDRUAV_UNIT_LOCATION& loc =
            de::CAndruavUnitMe::getInstance().getUnitLocationInfo();
        if (loc.is_valid)
            pos = {loc.latitude / 1e7, loc.longitude / 1e7};
        Json_de stack = Json_de::array();
        for (const SvFrame& f : m_core.stack()) stack.push_back(f.mission);
        return {
            {"pos",     pos},
            {"role",    m_core.hasPackage() ? m_core.package().role : ""},
            {"engine",  svEngineStateName(m_core.engineState())},
            {"mission", svMissionStateName(m_core.missionState())},
            {"active",  m_core.activeMissionId()},
            {"pause",   m_core.pauseReason()},
            {"stack",   stack},
            {"op_ended", m_core.opEnded()},
        };
    };
    // the roster snapshot every vehicle ranks from - party order, the
    // peer's own reported activity ("mis" present = flying a mission)
    h.fleet = [this] () -> Json_de
    {
        Json_de peers = Json_de::array();
        for (const bus::EvRosterPeerView& v : m_roster.peerViews(nowMs()))
        {
            if (v.entry == nullptr) continue;
            const Json_de& e = *v.entry;
            const std::string mis = e.value("mis", "");
            const bool idle = e.value("st", "") == std::string("RUNNING") &&
                              mis.empty();
            Json_de pos = Json_de(nullptr);
            if (e.contains("pos") && e["pos"].is_array() &&
                e["pos"].size() >= 2)
                pos = {e["pos"][0], e["pos"][1]};
            peers.push_back({
                {"party", e.value("src", "")},
                {"role",  e.value("role", "")},
                {"act",   idle ? "IDLE" : "ACTIVE"},
                {"pos",   pos},
                {"stc",   e.value("stc", false)},
                {"lost",  v.state == bus::EvPeerState::LOST},
            });
        }
        return peers;
    };
    h.alloc_states = [this] () -> const std::map<std::string, alloc::SvAllocState>&
    {
        return m_alloc.states();
    };
    // the orphaned sector's template: its mission id rides the alloc
    // state (the aid's ALLOC_BEGIN carried it)
    h.template_info = [this] (const std::string& aid) -> Json_de
    {
        const auto it = m_alloc.states().find(aid);
        if (it == m_alloc.states().end() || !m_core.hasPackage())
            return Json_de(nullptr);
        const auto t = m_core.package().templates.find(it->second.mission_id);
        if (t == m_core.package().templates.end()) return Json_de(nullptr);
        Json_de precheck = Json_de::array();
        for (const std::string& e : t->second.precheck) precheck.push_back(e);
        return {
            {"id",         t->second.id},
            {"role",       m_core.package().role},
            {"precheck",   precheck},
            {"gen_type",   t->second.gen_type},
            {"gen_params", t->second.gen_params},
            {"alloc",      t->second.allocate},
            {"end_state",  t->second.end_state},
        };
    };
    // every geometric lane of the orphaned sector: the accepted
    // assign's poly through the template's gen params (skip_lanes
    // cleared) - the lane<k> ids the owner's progress reports use
    h.sector_lanes = [this] (const std::string& aid, const int index) -> Json_de
    {
        if (!m_core.hasPackage()) return Json_de::array();
        const auto it = m_alloc.states().find(aid);
        if (it == m_alloc.states().end()) return Json_de::array();
        const Json_de alloc_ctx = svAssignedSectorCtx(it->second, index);
        if (alloc_ctx.is_null()) return Json_de::array();
        const auto t = m_core.package().templates.find(it->second.mission_id);
        if (t == m_core.package().templates.end() ||
            t->second.gen_type.empty())
            return Json_de::array();

        Json_de ctx = m_core.buildInstCtx(it->second.event);
        ctx["alloc"] = alloc_ctx;
        Json_de params = Json_de::object();
        for (auto pit = t->second.gen_params.begin();
             pit != t->second.gen_params.end(); ++pit)
        {
            const Json_de& v = pit.value();
            if (v.is_string() && expr::isExpr(v))
            {
                const expr::ExprResult ev =
                    inst::svInstEvalTemplateExpr(v.get<std::string>(), ctx);
                if (!ev.ok) return Json_de::array();
                params[pit.key()] = ev.value;
            }
            else
                params[pit.key()] = v;
        }
        params.erase("skip_lanes");
        const geo::GeoGenResult res = geo::geoGenerate(t->second.gen_type, params);
        if (!res.ok || !res.result.contains("items")) return Json_de::array();

        // pair lane<k>_a/_b tags back into {id, a, b} rows
        std::map<int, Json_de> lanes;
        for (const Json_de& item : res.result["items"])
        {
            if (!item.is_object() || !item.contains("tag") ||
                !item.contains("pos") || !item["pos"].is_array() ||
                item["pos"].size() < 2)
                continue;
            const std::string tag = item["tag"].get<std::string>();
            const int id = alloc::svAllocLaneIdFromTag(tag);
            const char end = alloc::svAllocLaneEnd(tag);
            if (id < 0 || end == '\0') continue;
            lanes[id][end == 'a' ? "a" : "b"] =
                {item["pos"][0], item["pos"][1]};
        }
        Json_de out = Json_de::array();
        for (const auto& kv : lanes)
        {
            if (!kv.second.contains("a") || !kv.second.contains("b")) continue;
            out.push_back({{"id", kv.first},
                           {"a", kv.second["a"]},
                           {"b", kv.second["b"]}});
        }
        return out;
    };
    // the lane count inside OUR instantiated segment - distinct lane
    // ids on gen: rows of the mission's fc span
    h.lane_count = [this] (const std::string& ikey) -> int
    {
        if (!m_core.hasPackage()) return -1;
        const auto it = m_core.package().missions.find(ikey);
        if (it == m_core.package().missions.end() ||
            !it->second.hasSegment()) return -1;
        std::set<int> lanes;
        for (int seq = it->second.seg_start; seq <= it->second.seg_end; ++seq)
        {
            const SvRow* r = m_core.package().rowBySeq(seq);
            if (r == nullptr || r->step.rfind("gen:", 0) != 0) continue;
            const int id = alloc::svAllocLaneIdFromTag(r->step.substr(4));
            if (id >= 0) lanes.insert(id);
        }
        return lanes.empty() ? -1 : (int) lanes.size();
    };
    h.row_step = [this] (const int seq) -> std::string
    {
        if (!m_core.hasPackage()) return std::string();
        const SvRow* r = m_core.package().rowBySeq(seq);
        return r != nullptr ? r->step : std::string();
    };
    // the template precheck, all-exprs-true, on the same inst ctx the
    // original bid ran - a takeover candidate must pass what the
    // original claim required
    h.expr_check = [this] (const Json_de& exprs) -> bool
    {
        if (!exprs.is_array()) return true;
        const Json_de ctx = m_core.buildInstCtx(Json_de::object());
        for (const Json_de& e : exprs)
        {
            if (!e.is_string()) continue;
            const expr::ExprResult r =
                inst::svInstEvalTemplateExpr(e.get<std::string>(), ctx);
            if (!r.ok || !(r.value.is_boolean() && r.value.get<bool>()))
                return false;
        }
        return true;
    };
    h.active_mission = [this] ()
    {
        return m_core.activeMissionId();
    };
    h.publish = [this] (const std::string& name, const Json_de& payload)
    {
        m_bus.publish(name, payload, "");
    };
    h.self_online = [this] ()
    {
        return m_core.commLineOnline();
    };
    m_takeover.bind(h);
}


/// drain the takeover machine's deferred commands into core commands
void CSupervisor::takeoverRunLocked (std::vector<SvCommand>& out)
{
    const std::vector<SvTkoCommand> cmds = m_takeover.takeCommands();
    if (cmds.empty()) return;
    m_persist_dirty = true;
    for (const SvTkoCommand& c : cmds)
    {
        if (c.type == "publish")
            m_bus.publish(c.name, c.payload, "");
        else if (c.type == "journal")
            journalAppend(c.name + " " +
                          (c.payload.is_string() ? c.payload.get<std::string>()
                                                 : c.payload.dump()));
        else if (c.type == "activate")
        {
            std::vector<SvCommand> ac =
                m_core.onAllocActivate(c.name, c.event, c.payload, nowMs());
            out.insert(out.end(), ac.begin(), ac.end());
        }
        else if (c.type == "withdraw")
        {
            // P4B-12: the takeover layer names the withdraw reason
            // ("takeover moot"); empty keeps the "claim lost" default
            std::vector<SvCommand> wc =
                m_core.onMissionWithdrawn(c.instance_key, nowMs(), c.name);
            out.insert(out.end(), wc.begin(), wc.end());
        }
    }
}


// -------------------------------------------------------- locked lanes

/**
 * An ALLOC_BEGIN command: the template won its trigger; bid once per aid.
 * The command carries {aid,event,alloc,cur_prio,idle} - the spec rides
 * the payload so the state machine never re-reads the package.
 */
void CSupervisor::allocBeginLocked (const SvCommand& c,
                                    std::vector<SvCommand>& out)
{
    const Json_de& p = c.payload;
    if (!p.is_object() || !p.contains("aid")) return;
    const int64_t now = nowMs();
    m_alloc.onBegin(p.value("aid", ""), c.name,
                    p.contains("event") ? p["event"] : Json_de(nullptr),
                    p.contains("alloc") ? p["alloc"] : Json_de::object(),
                    (int) p.value("cur_prio", 0),
                    p.value("idle", false), (uint64_t) now, out,
                    p.value("ak", std::string()));    // P4F-05 (D7)
}


/**
 * A sys.alloc.* envelope delivered by the bus (deduped, ordered per
 * source, own publishes included).
 */
void CSupervisor::allocEventLocked (const bus::SvEvEnvelope& e,
                                    std::vector<SvCommand>& out)
{
    const int64_t now = nowMs();
    // P4B-06: the takeover layer sees claims/releases/progress first -
    // its orphan bookkeeping and stand-down never wait on the
    // assignment table's conflict handling
    if (e.n == "sys.alloc.claim")
        m_takeover.noteClaim(e.p, e.src);
    else if (e.n == "sys.alloc.release")
        m_takeover.noteRelease(e.p, e.src, false, (uint64_t) now);
    else if (e.n == "sys.alloc.progress")
        m_takeover.noteProgress(e.p, e.src, (uint64_t) now);
    m_alloc.onEnvelope(e.n, e.p, (uint64_t) now, out);
    takeoverRunLocked(out);
}


/// coordinator deadlines + the deterministic fallback + activation
/// retries, then the takeover sweep (orphan timers, own-sector end
/// detection, the throttled progress emit)
void CSupervisor::allocTickLocked (std::vector<SvCommand>& out)
{
    m_alloc.onTick((uint64_t) nowMs(), out);
    m_takeover.onTick((uint64_t) nowMs());
    takeoverRunLocked(out);
}
