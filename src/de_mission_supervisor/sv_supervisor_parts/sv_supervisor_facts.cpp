/**
 * @file sv_supervisor_facts.cpp
 * @brief CSupervisor - fact sync.
 */

#include "sv_supervisor_internal.hpp"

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
