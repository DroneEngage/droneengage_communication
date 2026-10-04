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

using de::mission_supervisor::CSupervisor;
using de::mission_supervisor::SvCommand;
using de::mission_supervisor::alloc::SvAllocHooks;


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
                         const Json_de& event, const Json_de& alloc_ctx)
    {
        return m_core.onAllocActivate(mission_id, event, alloc_ctx, nowMs());
    };
    h.withdraw = [this] (const std::string& instance_key)
    {
        return m_core.onMissionWithdrawn(instance_key, nowMs());
    };
    h.active_mission = [this] ()
    {
        return m_core.activeMissionId();
    };
    h.self_party = [] ()
    {
        return de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;
    };
    h.flight_capable = [this] ()
    {
        return m_core.hasPackage() && m_core.package().hasFlightMissions();
    };
    m_alloc.bind(h);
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
                    p.value("idle", false), (uint64_t) now, out);
}


/**
 * A sys.alloc.* envelope delivered by the bus (deduped, ordered per
 * source, own publishes included).
 */
void CSupervisor::allocEventLocked (const bus::SvEvEnvelope& e,
                                    std::vector<SvCommand>& out)
{
    m_alloc.onEnvelope(e.n, e.p, (uint64_t) nowMs(), out);
}


/// coordinator deadlines + the deterministic fallback + activation retries
void CSupervisor::allocTickLocked (std::vector<SvCommand>& out)
{
    m_alloc.onTick((uint64_t) nowMs(), out);
}
