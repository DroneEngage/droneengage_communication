/**
 * @file ev_dedupe.cpp
 * @brief P4A-04: 1090 duplicate suppression + per-source ordering (F3/F5).
 */

#include <algorithm>

#include "ev_dedupe.hpp"

using namespace de::mission_supervisor::bus;


void CEvDedupe::reset ()
{
    m_id_ring.clear();
    m_ids.clear();
    m_srcs.clear();
    m_held.clear();
    m_force.clear();
}


bool CEvDedupe::isDup (const std::string& id) const
{
    return m_ids.find(id) != m_ids.end();
}


void CEvDedupe::noteSeen (const std::string& id, const int64_t now_mono,
                          const int64_t keep_ms)
{
    const uint64_t serial = ++m_serial;
    m_ids[id] = {now_mono + std::max(EV_ID_TTL_MS, keep_ms), serial};
    m_id_ring.push_back({id, serial});
    evictIdCache(now_mono);
}


void CEvDedupe::evictIdCache (const int64_t now_mono)
{
    while (!m_id_ring.empty())
    {
        const RingEnt& front = m_id_ring.front();
        auto it = m_ids.find(front.id);
        if (it == m_ids.end() || it->second.serial != front.serial)
        {
            m_id_ring.pop_front();          // forgotten or re-noted
            continue;
        }
        // keep while either bound holds: fewer than EV_ID_CACHE ids, or
        // the id's window is still open. The hard cap bounds memory
        // against a flood of unique ids.
        const bool over_hard = m_id_ring.size() > EV_ID_HARD_MAX;
        const bool evictable = m_ids.size() > EV_ID_CACHE &&
                               now_mono >= it->second.expire_mono;
        if (!over_hard && !evictable) break;
        m_ids.erase(it);
        m_id_ring.pop_front();
    }
}


void CEvDedupe::markSeen (const std::string& id, const int64_t now_mono,
                          const int64_t keep_ms)
{
    noteSeen(id, now_mono, keep_ms);
}


void CEvDedupe::forget (const std::string& id)
{
    m_ids.erase(id);        // its ring entry is skipped on eviction
}


void CEvDedupe::noteSeq (const std::string& src, const int64_t seq)
{
    SrcState& st = m_srcs[src];
    if (seq >= st.next_seq) st.next_seq = seq + 1;
}


int64_t CEvDedupe::nextSeq (const std::string& src) const
{
    auto it = m_srcs.find(src);
    return it == m_srcs.end() ? 1 : it->second.next_seq;
}


size_t CEvDedupe::bufferedFor (const std::string& src) const
{
    auto it = m_held.find(src);
    return it == m_held.end() ? 0 : it->second.size();
}


EvDedupeVerdict CEvDedupe::ingest (const SvEvEnvelope& e,
                                 const int64_t now_mono)
{
    if (isDup(e.id)) return EvDedupeVerdict::DUPLICATE;
    noteSeen(e.id, now_mono, e.ttl_s * 1000);

    SrcState& st = m_srcs[e.src];
    if (st.run != e.run)
    {
        // a new run restarts the source's sequence at 1; any events held
        // for the previous run belong to a dead ordering
        st.run = e.run;
        st.next_seq = 1;
        m_held.erase(e.src);
        m_force.erase(e.src);
    }
    if (e.seq == st.next_seq)
    {
        st.next_seq = e.seq + 1;
        return EvDedupeVerdict::DELIVER;
    }
    if (e.seq > st.next_seq)
    {
        // a different event with a seq already held (a restarted sender
        // reused it) is kept too: both deliver, the second as late
        std::list<Held>& held = m_held[e.src];
        auto pos = std::upper_bound(held.begin(), held.end(), e.seq,
                                    [] (const int64_t s, const Held& h)
                                    { return s < h.env.seq; });
        held.insert(pos, {e, now_mono});
        // the hold limit is a delivery deadline, not a drop rule: one
        // event past it gives the gap up now
        if (held.size() > EV_SEQ_BUFFER) m_force.insert(e.src);
        return EvDedupeVerdict::BUFFERED;
    }
    // e.seq < st.next_seq, a new id: late/out-of-order arrival (reorder,
    // not a protocol violation). Deliver it; the bus journals it.
    if (on_late) on_late(e.src, e.seq);
    return EvDedupeVerdict::DELIVER;
}


void CEvDedupe::release (const std::string& src, std::vector<Due>& out,
                         const bool whole)
{
    auto hit = m_held.find(src);
    if (hit == m_held.end()) return;
    std::list<Held>& held = hit->second;
    SrcState& st = m_srcs[src];
    while (!held.empty())
    {
        const int64_t have = held.front().env.seq;
        if (have > st.next_seq)
        {
            if (!whole) break;          // still waiting for the gap
            // the gap never filled -> journal it, skip to `have`
            if (on_gap) on_gap(src, st.next_seq, have - 1);
            st.next_seq = have;
        }
        else if (have < st.next_seq)
        {
            // a reused seq held next to its twin
            if (on_late) on_late(src, have);
        }
        out.push_back({held.front().env, held.front().rx_mono});
        st.next_seq = std::max(st.next_seq, have + 1);
        held.pop_front();
    }
    if (held.empty())
    {
        m_held.erase(hit);
        m_force.erase(src);
    }
}


std::vector<CEvDedupe::Due>
CEvDedupe::popDue (const int64_t now_mono)
{
    std::vector<Due> out;
    std::vector<std::string> due_srcs;
    for (const auto& kv : m_held)
    {
        if (kv.second.empty()) continue;
        // no event waits longer than EV_GAP_TIMEOUT_MS: the clock runs
        // from the earliest arrival still held, not the lowest seq
        int64_t oldest = kv.second.front().rx_mono;
        for (const Held& h : kv.second) oldest = std::min(oldest, h.rx_mono);
        if (m_force.count(kv.first) ||
            now_mono - oldest >= EV_GAP_TIMEOUT_MS)
            due_srcs.push_back(kv.first);
    }
    // the gap is declared lost - flush the source's whole buffer in seq
    // order (one journal line per missing range)
    for (const std::string& src : due_srcs) release(src, out, true);
    return out;
}


std::vector<CEvDedupe::Due>
CEvDedupe::popContiguous (const std::string& src)
{
    std::vector<Due> out;
    release(src, out, false);
    return out;
}


Json_de CEvDedupe::stateJson (const size_t max_ids) const
{
    Json_de srcs = Json_de::object();
    for (const auto& kv : m_srcs)
        srcs[kv.first] = {{"run", kv.second.run},
                          {"next", kv.second.next_seq}};
    Json_de ids = Json_de::array();
    std::vector<const std::string*> newest;
    for (auto it = m_id_ring.rbegin();
         it != m_id_ring.rend() && newest.size() < max_ids; ++it)
    {
        auto m = m_ids.find(it->id);
        if (m != m_ids.end() && m->second.serial == it->serial)
            newest.push_back(&it->id);
    }
    for (auto it = newest.rbegin(); it != newest.rend(); ++it)
        ids.push_back(**it);
    return {{"srcs", srcs}, {"ids", ids}};
}


void CEvDedupe::restoreState (const Json_de& j, const int64_t now_mono)
{
    reset();
    if (!j.is_object()) return;
    if (j.contains("srcs") && j["srcs"].is_object())
        for (auto it = j["srcs"].begin(); it != j["srcs"].end(); ++it)
        {
            if (!it.value().is_object()) continue;
            SrcState st;
            st.run = it.value().value("run", std::string());
            st.next_seq = std::max<int64_t>(1,
                              it.value().value("next", (int64_t) 1));
            m_srcs[it.key()] = st;
        }
    if (j.contains("ids") && j["ids"].is_array())
        for (const Json_de& id : j["ids"])
            if (id.is_string()) noteSeen(id.get<std::string>(), now_mono, 0);
}
