/**
 * @file ev_roster.cpp
 * @brief P4A-07: CEvRoster - the fleet roster table + peer state machine.
 */

#include <algorithm>

#include "ev_roster.hpp"
#include "ev_routing.hpp"

using namespace de::mission_supervisor::bus;


void CEvRoster::setScope (const std::string& oh, const std::string& run,
                          const std::string& self, const bool ready)
{
    // only another operation empties the table. A new run (READY ->
    // START) keeps the peers and their liveness: a peer that vanished
    // just before START must still turn LOST (sys.peer_lost) in the
    // run, and the recipient set must not start empty. expected()
    // filters by each entry's own run, and a peer's rosters for the
    // new run refresh it as soon as it starts too.
    if (oh != m_operation_hash) m_peers.clear();
    m_operation_hash    = oh;
    m_run_id   = run;
    m_self_party_id  = self;
    m_engine_ready = ready;
}


void CEvRoster::setRates (const double roster_hz, const int64_t lost_ms)
{
    if (roster_hz > 0.0) m_own_roster_hz = roster_hz;
    // the configured floor; lostMsFor() lifts it to 2x stale per sender
    // rate (at 0.2 Hz stale is 15 s - a fixed 15 s lost would swallow
    // the stale state entirely)
    if (lost_ms > 0) m_lost_ms = lost_ms;
}


void CEvRoster::setBinding (const std::set<std::string>& parties)
{
    m_binding = parties;
    // a peer outside the new binding is dropped at once - its stale
    // age must not fire a late "lost" while we wait for a sweep
    for (auto it = m_peers.begin(); it != m_peers.end(); )
        it = (m_binding.empty() || m_binding.count(it->first))
             ? std::next(it) : m_peers.erase(it);
}


void CEvRoster::clear ()
{
    m_peers.clear();
}


std::vector<EvRosterTransition>
CEvRoster::note (const Json_de& ms, const std::string& sd,
                 const int64_t rx_mono)
{
    std::vector<EvRosterTransition> out;
    if (!ms.is_object() || ms.value("v", 0) != 1) return out;
    const auto str = [&ms] (const char* k)
    {
        return ms.contains(k) && ms[k].is_string()
             ? ms[k].get<std::string>() : std::string();
    };
    const std::string src = str("src");
    const std::string oh  = str("oh");
    const std::string run = str("run");
    if (src.empty()) return out;
    if (!sd.empty() && src != sd) return out;      // sender mismatch
    if (src == m_self_party_id) return out;                 // own echo
    if (!evOhMatches(oh, m_operation_hash)) return out;        // other operation
    if (!m_engine_ready && run != m_run_id) return out;      // other run
    if (!m_binding.empty() && !m_binding.count(src)) return out;

    Peer& p = m_peers[src];
    const bool known = p.entry.is_object();   // a peer can land at mono 0
    const EvPeerState was = p.state;
    // a minimal beacon (the bus's EV_BEACON_MS keepalive carries no "st")
    // is proof of life but not of an active sender: it refreshes liveness
    // so the peer never goes LOST while beaconing, yet a STALE peer stays
    // STALE - otherwise a stopped-but-beaconing peer would flap
    // stale->alive->stale and spam the journal every beacon period
    const bool beacon = !ms.contains("st");
    p.entry   = ms;
    p.rx_mono_ms = rx_mono;
    p.state   = (beacon && (was == EvPeerState::STALE || !known))
              ? EvPeerState::STALE : EvPeerState::ALIVE;
    // LOST -> ALIVE is "back"; STALE -> ALIVE is reported too so the
    // journal shows the recovery of every "stale" it showed
    if (known && was != EvPeerState::ALIVE && p.state == EvPeerState::ALIVE)
        out.push_back({src, p.entry.value("role", std::string()),
                       was, EvPeerState::ALIVE});
    return out;
}


std::vector<EvRosterTransition> CEvRoster::tick (const int64_t now_mono)
{
    std::vector<EvRosterTransition> out;
    for (auto& kv : m_peers)
    {
        Peer& p = kv.second;
        const int64_t age = now_mono - p.rx_mono_ms;
        const double hz = peerHz(p);
        if (p.state != EvPeerState::LOST && age >= lostMsFor(hz))
        {
            out.push_back({kv.first,
                           p.entry.value("role", std::string()),
                           p.state, EvPeerState::LOST});
            p.state = EvPeerState::LOST;
        }
        else if (p.state == EvPeerState::ALIVE && age >= staleMsFor(hz))
        {
            out.push_back({kv.first,
                           p.entry.value("role", std::string()),
                           p.state, EvPeerState::STALE});
            p.state = EvPeerState::STALE;
        }
    }
    return out;
}


double CEvRoster::peerHz (const Peer& p) const
{
    if (p.entry.contains("hz") && p.entry["hz"].is_number())
    {
        const double hz = p.entry["hz"].get<double>();
        if (hz > 0.0) return hz;
    }
    return m_own_roster_hz;
}


const Json_de* CEvRoster::entry (const std::string& party) const
{
    const auto it = m_peers.find(party);
    return it == m_peers.end() ? nullptr : &it->second.entry;
}


EvPeerState CEvRoster::state (const std::string& party) const
{
    const auto it = m_peers.find(party);
    return it == m_peers.end() ? EvPeerState::LOST : it->second.state;
}


int64_t CEvRoster::lastHeardMs () const
{
    int64_t out = -1;
    for (const auto& kv : m_peers)
        out = std::max(out, kv.second.rx_mono_ms);
    return out;
}


bool CEvRoster::inRun (const Peer& p) const
{
    // READY (or no run yet): every peer of the operation counts; in a
    // run only the peers that report it - one kept from before START
    // still ages to LOST but is not "alive in the run"
    return m_engine_ready || m_run_id.empty() ||
           p.entry.value("run", std::string()) == m_run_id;
}


std::vector<std::string> CEvRoster::alive (const std::string& role) const
{
    std::vector<std::string> out;
    for (const auto& kv : m_peers)
    {
        if (kv.second.state == EvPeerState::LOST) continue;
        if (!inRun(kv.second)) continue;
        if (!role.empty() &&
            kv.second.entry.value("role", std::string()) != role)
            continue;
        out.push_back(kv.first);
    }
    return out;
}


std::vector<std::string> CEvRoster::parties (const std::string& role) const
{
    std::vector<std::string> out;
    for (const auto& kv : m_peers)
    {
        // the live states need the run; a LOST peer counts whatever run
        // it last reported (same rule as count(LOST))
        if (kv.second.state != EvPeerState::LOST && !inRun(kv.second))
            continue;
        if (!role.empty() &&
            kv.second.entry.value("role", std::string()) != role)
            continue;
        out.push_back(kv.first);
    }
    return out;
}


size_t CEvRoster::count (const std::string& role,
                         const EvPeerState st) const
{
    size_t n = 0;
    for (const auto& kv : m_peers)
    {
        if (kv.second.state != st) continue;
        // a LOST peer counts whatever run it last reported (it may have
        // vanished before it could start); the live states need the run
        if (st != EvPeerState::LOST && !inRun(kv.second)) continue;
        if (!role.empty() &&
            kv.second.entry.value("role", std::string()) != role)
            continue;
        ++n;
    }
    return n;
}


void CEvRoster::expected (const std::string& run,
                          std::set<std::string>& out) const
{
    for (const auto& kv : m_peers)
    {
        if (kv.second.state == EvPeerState::LOST) continue;
        if (kv.second.entry.value("run", std::string()) != run) continue;
        out.insert(kv.first);
    }
}


bool CEvRoster::lost (const std::string& party) const
{
    const auto it = m_peers.find(party);
    return it != m_peers.end() && it->second.state == EvPeerState::LOST;
}


std::vector<EvRosterPeerView> CEvRoster::peerViews (const int64_t now) const
{
    // P4B-07: the raw views - the caller decides freshness (the
    // separation <3 s rule is far tighter than the stale/lost ladder)
    std::vector<EvRosterPeerView> out;
    out.reserve(m_peers.size());
    for (const auto& kv : m_peers)
        out.push_back({&kv.second.entry,
                       std::max((int64_t) 0, now - kv.second.rx_mono_ms),
                       kv.second.state});
    return out;
}
