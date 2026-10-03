/**
 * @file ev_facts.cpp
 * @brief P4F-03: CEvFacts + CEvFactSync - the held-fact replay index and
 *  the fact-sync planner.
 */

#include <algorithm>

#include "ev_facts.hpp"

using namespace de::mission_supervisor::bus;


// ------------------------------------------------------------- CEvFacts

bool CEvFacts::note (const SvEvEnvelope& e)
{
    if (e.st != 1 || e.src.empty() || e.id.empty())
        return false;
    // fq < 1: a fact from a pre-P4F sender - dedupe by id holds, but
    // with no fact sequence it cannot join coverage or serve replays
    if (e.fq < 1)
    {
        if (m_fact_key_by_id.count(e.id)) return false;
        m_fact_key_by_id[e.id] = {e.src, 0};
        return false;                       // no coverage changed
    }
    const std::pair<std::string, int64_t> key {e.src, e.fq};
    const bool fresh = m_cover.add(e.src, e.fq);
    if (e.tgt.empty())
    {
        if (m_replay_by_src_fq.count(key)) return false;
        m_replay_by_src_fq.emplace(key, e);            // the replay copy
        ++m_nondetection_count;
    }
    else
    {
        // a detection's payload stays the world model's (P4A-08 store +
        // tombstones); here only the (src,fq) -> id key is kept so a
        // serve resolves it through wm
        if (m_detection_fact_ids.count(key)) return false;
        m_detection_fact_ids[key] = e.id;
        ++m_detection_count;
    }
    m_fact_key_by_id[e.id] = key;
    evictOverflow();
    return fresh;
}


bool CEvFacts::known (const std::string& id) const
{
    return m_fact_key_by_id.find(id) != m_fact_key_by_id.end();
}


bool CEvFacts::covered (const std::string& src, const int64_t fq) const
{
    return m_cover.contains(src, fq);
}


void CEvFacts::evictOverflow ()
{
    // oldest first by (t, id) inside each class - the same total order
    // the world-model cap uses, so every node forgets the same entries
    while (m_nondetection_count > EV_FACTS_MAX_NONDET)
    {
        auto oldest = m_replay_by_src_fq.end();
        for (auto it = m_replay_by_src_fq.begin(); it != m_replay_by_src_fq.end(); ++it)
        {
            const SvEvEnvelope& e = it->second;
            if (oldest == m_replay_by_src_fq.end() ||
                e.t < oldest->second.t ||
                (e.t == oldest->second.t && e.id < oldest->second.id))
                oldest = it;
        }
        if (oldest == m_replay_by_src_fq.end()) break;
        m_fact_key_by_id.erase(oldest->second.id);
        m_replay_by_src_fq.erase(oldest);
        --m_nondetection_count;
        // the cover keeps the range: a deliberately-forgotten fact
        // is never re-requested
    }
    // the wm store owns the detection cap itself; the key map here only
    // shrinks when a fact leaves coverage bookkeeping (never)
}


const SvEvEnvelope* CEvFacts::envOf (const std::string& src,
                                     const int64_t fq) const
{
    const auto it = m_replay_by_src_fq.find({src, fq});
    return it == m_replay_by_src_fq.end() ? nullptr : &it->second;
}


const std::string* CEvFacts::detIdOf (const std::string& src,
                                      const int64_t fq) const
{
    const auto it = m_detection_fact_ids.find({src, fq});
    return it == m_detection_fact_ids.end() ? nullptr : &it->second;
}


std::vector<std::pair<std::string, int64_t>> CEvFacts::missingFor (
    const EvCoverMap& have) const
{
    // every covered (src,fq) the requester's have lacks, in (src, fq)
    // order - detection keys included (the caller resolves them via wm)
    std::vector<std::pair<std::string, int64_t>> out;
    for (const auto& kv : m_cover.map())
        for (const EvRange& r : kv.second)
            for (int64_t fq = r.first; fq <= r.second; ++fq)
            {
                const auto hit = have.find(kv.first);
                if (hit != have.end())
                {
                    bool held = false;
                    for (const EvRange& hr : hit->second)
                    {
                        if (fq < hr.first) break;
                        if (fq <= hr.second) { held = true; break; }
                    }
                    if (held) continue;
                }
                out.push_back({kv.first, fq});
            }
    return out;
}


void CEvFacts::clear ()
{
    m_replay_by_src_fq.clear();
    m_detection_fact_ids.clear();
    m_fact_key_by_id.clear();
    m_cover.clear();
    m_nondetection_count = m_detection_count = 0;
}


Json_de CEvFacts::stateJson () const
{
    Json_de ev = Json_de::array();
    for (const auto& kv : m_replay_by_src_fq)
        if (kv.second.tgt.empty())        // detections ride the wm block
            ev.push_back(kv.second.toJson());
    return {{"v", 1}, {"have", m_cover.haveJson()}, {"ev", ev}};
}


void CEvFacts::restoreState (const Json_de& j)
{
    if (!j.is_object()) return;
    // coverage first: evicted/tombstoned facts stay covered
    if (j.contains("have"))
    {
        EvCoverMap have;
        if (CEvCover::parseHave(j["have"], have))
            for (const auto& kv : have)
                for (const EvRange& r : kv.second)
                    for (int64_t fq = r.first; fq <= r.second; ++fq)
                        m_cover.add(kv.first, fq);
    }
    if (j.contains("ev") && j["ev"].is_array())
        for (const Json_de& je : j["ev"])
        {
            SvEvEnvelope e;
            std::string why;
            if (evEnvelopeParse(je, e, why)) note(e);
        }
}


// ---------------------------------------------------------- CEvFactSync

std::string CEvFactSync::nextResponder (
    const std::vector<EvFactPeer>& peers, const std::string& my_fx,
    const int64_t now)
{
    // an in-flight request is already on the wire - nothing new to ask
    // until its answer (noteDone) or the timeout rotates it
    if (!m_current_responder.empty())
    {
        if (now - m_current_asked_at_ms < REQ_TIMEOUT_MS) return "";
        m_tried_this_round.insert(m_current_responder);              // unanswered this round
        m_current_responder.clear();
    }
    if (now < m_round_pause_until_ms) return "";

    // candidates: a live bound peer whose coverage differs (it may hold
    // facts we lack), fn descending, ties by party id; known GCS parties
    // come after every vehicle. A GCS never advertises fx - it joins the
    // round only while a vehicle's digest differs from ours (the spec's
    // "then known GCS parties"), and is asked directly.
    bool any_diverge = false;
    for (const EvFactPeer& p : peers)
        if (!p.is_ground_station && !p.fact_digest.empty() && p.fact_digest != my_fx)
            any_diverge = true;
    std::vector<EvFactPeer> cands;
    for (const EvFactPeer& p : peers)
    {
        if (p.party_id.empty()) continue;
        if (p.is_ground_station) { if (any_diverge) cands.push_back(p); continue; }
        if (!p.fact_digest.empty() && p.fact_digest != my_fx) cands.push_back(p);
    }
    std::stable_sort(cands.begin(), cands.end(),
        [] (const EvFactPeer& a, const EvFactPeer& b)
        {
            if (a.is_ground_station != b.is_ground_station) return !a.is_ground_station;
            if (a.fact_count != b.fact_count)   return a.fact_count > b.fact_count;
            return a.party_id < b.party_id;
        });

    bool any_pending = false;
    for (const EvFactPeer& p : cands)
    {
        // a responder that answered sent:0 for this exact coverage has
        // nothing new - skip until its digest changes
        const auto done = m_done_digest_by_responder.find(p.party_id);
        if (done != m_done_digest_by_responder.end() && done->second == p.fact_digest) continue;
        any_pending = true;
        if (m_tried_this_round.count(p.party_id)) continue;   // already asked this round
        const auto asked = m_asked_by_responder.find(p.party_id);
        if (asked != m_asked_by_responder.end() &&
            now - asked->second.asked_at_ms < REQ_LIMIT_MS)
            continue;                           // 1 request / 3 s
        return p.party_id;
    }
    if (!any_pending) return "";                // converged for now
    // every candidate was asked inside its rate window or tried this
    // round - pause, then wrap around while the digest still differs
    m_tried_this_round.clear();
    m_round_pause_until_ms = now + ROUND_PAUSE_MS;
    return "";
}


void CEvFactSync::noteRequested (const std::string& responder,
                                 const std::string& fx,
                                 const int64_t now)
{
    m_current_responder  = responder;
    m_current_asked_at_ms = now;
    m_asked_by_responder[responder] = {now, fx};
}


void CEvFactSync::noteDone (const std::string& responder,
                            const int64_t sent, const int64_t now)
{
    (void) now;
    if (m_current_responder == responder) m_current_responder.clear();
    auto it = m_asked_by_responder.find(responder);
    if (it != m_asked_by_responder.end())
    {
        // sent:0 pins the coverage it answered against; a fresh fx re-arms it
        if (sent == 0) m_done_digest_by_responder[responder] = it->second.fact_digest;
        else           m_done_digest_by_responder.erase(responder);
    }
}


bool CEvFactSync::requestDue (const std::string& responder,
                              const int64_t now) const
{
    const auto it = m_asked_by_responder.find(responder);
    return it == m_asked_by_responder.end() || now - it->second.asked_at_ms >= REQ_LIMIT_MS;
}


void CEvFactSync::dropPeer (const std::string& party)
{
    m_asked_by_responder.erase(party);
    m_done_digest_by_responder.erase(party);
    m_last_request_ms.erase(party);
    m_serve_by_requester.erase(party);
    if (m_current_responder == party) m_current_responder.clear();
}


bool CEvFactSync::requestSpam (const std::string& requester,
                               const int64_t now)
{
    int64_t& last = m_last_request_ms[requester];
    if (now - last < REQ_LIMIT_MS) return true;
    last = now;
    return false;
}


void CEvFactSync::queueServe (const std::string& requester,
                              std::vector<SvEvEnvelope>&& envs)
{
    Serve& s = m_serve_by_requester[requester];
    s.sent_count = 0;
    for (SvEvEnvelope& e : envs) s.replay_queue.push_back(std::move(e));
}


bool CEvFactSync::pollServe (const int64_t now, std::string& party,
                             SvEvEnvelope& out)
{
    for (auto& kv : m_serve_by_requester)
    {
        Serve& s = kv.second;
        if (s.replay_queue.empty()) continue;
        if (now - s.last_sent_ms < SERVE_GAP_MS) continue;
        out  = std::move(s.replay_queue.front());
        s.replay_queue.pop_front();
        s.last_sent_ms = now;
        ++s.sent_count;
        party = kv.first;
        return true;
    }
    return false;
}


int64_t CEvFactSync::serveDone (const std::string& party)
{
    auto it = m_serve_by_requester.find(party);
    if (it == m_serve_by_requester.end() ||
        !it->second.replay_queue.empty()) return -1;
    const int64_t sent = it->second.sent_count;
    m_serve_by_requester.erase(it);
    return sent;
}


std::vector<std::string> CEvFactSync::serveParties () const
{
    std::vector<std::string> out;
    for (const auto& kv : m_serve_by_requester) out.push_back(kv.first);
    return out;
}


bool CEvFactSync::serving () const
{
    for (const auto& kv : m_serve_by_requester)
        if (!kv.second.replay_queue.empty()) return true;
    return false;
}


void CEvFactSync::clear ()
{
    m_asked_by_responder.clear();
    m_done_digest_by_responder.clear();
    m_tried_this_round.clear();
    m_current_responder.clear();
    m_current_asked_at_ms   = 0;
    m_round_pause_until_ms = 0;
    m_serve_by_requester.clear();
    m_last_request_ms.clear();
}
