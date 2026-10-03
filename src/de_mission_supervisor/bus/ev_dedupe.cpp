/**
 * @file ev_dedupe.cpp
 * @brief P4A-04: 1090 duplicate suppression + per-source ordering (F3/F5).
 */

#include <algorithm>

#include "ev_dedupe.hpp"

using namespace de::mission_supervisor::bus;


void CEvDedupe::reset ()
{
    m_id_cache_ring.clear();
    m_seen_ids.clear();
    m_source_states.clear();
    m_held_events.clear();
    m_forced_sources.clear();
}


bool CEvDedupe::isDup (const std::string& id) const
{
    return m_seen_ids.find(id) != m_seen_ids.end();
}


void CEvDedupe::noteSeen (const std::string& id, const int64_t now_mono,
                          const int64_t keep_ms)
{
    const uint64_t serial = ++m_cache_serial;
    m_seen_ids[id] = {now_mono + std::max(EV_ID_TTL_MS, keep_ms), serial};
    m_id_cache_ring.push_back({id, serial});
    evictIdCache(now_mono);
}


void CEvDedupe::evictIdCache (const int64_t now_mono)
{
    while (!m_id_cache_ring.empty())
    {
        const RingEnt& front = m_id_cache_ring.front();
        auto it = m_seen_ids.find(front.event_id);
        if (it == m_seen_ids.end() || it->second.cache_serial != front.cache_serial)
        {
            m_id_cache_ring.pop_front();    // forgotten or re-noted
            continue;
        }
        // keep while either bound holds: fewer than EV_ID_CACHE ids, or
        // the id's window is still open. The hard cap bounds memory
        // against a flood of unique ids.
        const bool over_hard = m_id_cache_ring.size() > EV_ID_HARD_MAX;
        const bool evictable = m_seen_ids.size() > EV_ID_CACHE &&
                               now_mono >= it->second.expiration_mono_ms;
        if (!over_hard && !evictable) break;
        m_seen_ids.erase(it);
        m_id_cache_ring.pop_front();
    }
}


void CEvDedupe::markSeen (const std::string& id, const int64_t now_mono,
                          const int64_t keep_ms)
{
    noteSeen(id, now_mono, keep_ms);
}


void CEvDedupe::forget (const std::string& id)
{
    m_seen_ids.erase(id);   // its ring entry is skipped on eviction
}


void CEvDedupe::noteSeq (const std::string& src, const int64_t seq)
{
    SrcState& st = m_source_states[src];
    if (seq >= st.next_sequence) st.next_sequence = seq + 1;
}


int64_t CEvDedupe::nextSeq (const std::string& src) const
{
    auto it = m_source_states.find(src);
    return it == m_source_states.end() ? 1 : it->second.next_sequence;
}


size_t CEvDedupe::bufferedFor (const std::string& src) const
{
    auto it = m_held_events.find(src);
    return it == m_held_events.end() ? 0 : it->second.size();
}


EvDedupeVerdict CEvDedupe::ingest (const SvEvEnvelope& e,
                                 const int64_t now_mono)
{
    if (isDup(e.id)) return EvDedupeVerdict::DUPLICATE;
    noteSeen(e.id, now_mono, e.ttl_s * 1000);

    SrcState& st = m_source_states[e.src];
    if (st.run_id != e.run)
    {
        // a new run restarts the source's sequence at 1; any events held
        // for the previous run belong to a dead ordering
        st.run_id = e.run;
        st.next_sequence = 1;
        m_held_events.erase(e.src);
        m_forced_sources.erase(e.src);
    }
    if (e.seq == st.next_sequence)
    {
        st.next_sequence = e.seq + 1;
        return EvDedupeVerdict::DELIVER;
    }
    if (e.seq > st.next_sequence)
    {
        // a different event with a seq already held (a restarted sender
        // reused it) is kept too: both deliver, the second as late
        std::list<Held>& held = m_held_events[e.src];
        auto pos = std::upper_bound(held.begin(), held.end(), e.seq,
                                    [] (const int64_t s, const Held& h)
                                    { return s < h.envelope.seq; });
        held.insert(pos, {e, now_mono});
        // the hold limit is a delivery deadline, not a drop rule: one
        // event past it gives the gap up now
        if (held.size() > EV_SEQ_BUFFER) m_forced_sources.insert(e.src);
        return EvDedupeVerdict::BUFFERED;
    }
    // e.seq < st.next_sequence, a new id: late/out-of-order arrival
    // (reorder, not a protocol violation). Deliver it; the bus journals
    // it.
    if (on_late) on_late(e.src, e.seq);
    return EvDedupeVerdict::DELIVER;
}


void CEvDedupe::release (const std::string& src, std::vector<Due>& out,
                         const bool whole)
{
    auto hit = m_held_events.find(src);
    if (hit == m_held_events.end()) return;
    std::list<Held>& held = hit->second;
    SrcState& st = m_source_states[src];
    while (!held.empty())
    {
        const int64_t have = held.front().envelope.seq;
        if (have > st.next_sequence)
        {
            if (!whole) break;          // still waiting for the gap
            // the gap never filled -> journal it, skip to `have`
            if (on_gap) on_gap(src, st.next_sequence, have - 1);
            st.next_sequence = have;
        }
        else if (have < st.next_sequence)
        {
            // a reused seq held next to its twin
            if (on_late) on_late(src, have);
        }
        out.push_back({held.front().envelope,
                       held.front().received_mono_ms});
        st.next_sequence = std::max(st.next_sequence, have + 1);
        held.pop_front();
    }
    if (held.empty())
    {
        m_held_events.erase(hit);
        m_forced_sources.erase(src);
    }
}


std::vector<CEvDedupe::Due>
CEvDedupe::popDue (const int64_t now_mono)
{
    std::vector<Due> out;
    std::vector<std::string> due_srcs;
    for (const auto& kv : m_held_events)
    {
        if (kv.second.empty()) continue;
        // no event waits longer than EV_GAP_TIMEOUT_MS: the clock runs
        // from the earliest arrival still held, not the lowest seq
        int64_t oldest = kv.second.front().received_mono_ms;
        for (const Held& h : kv.second)
            oldest = std::min(oldest, h.received_mono_ms);
        if (m_forced_sources.count(kv.first) ||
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
    for (const auto& kv : m_source_states)
        srcs[kv.first] = {{"run", kv.second.run_id},
                          {"next", kv.second.next_sequence}};
    Json_de ids = Json_de::array();
    std::vector<const std::string*> newest;
    for (auto it = m_id_cache_ring.rbegin();
         it != m_id_cache_ring.rend() && newest.size() < max_ids; ++it)
    {
        auto m = m_seen_ids.find(it->event_id);
        if (m != m_seen_ids.end() && m->second.cache_serial == it->cache_serial)
            newest.push_back(&it->event_id);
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
            st.run_id = it.value().value("run", std::string());
            st.next_sequence = std::max<int64_t>(1,
                              it.value().value("next", (int64_t) 1));
            m_source_states[it.key()] = st;
        }
    if (j.contains("ids") && j["ids"].is_array())
        for (const Json_de& id : j["ids"])
            if (id.is_string()) noteSeen(id.get<std::string>(), now_mono, 0);
}
