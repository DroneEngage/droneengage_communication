/**
 * @file ev_ack.cpp
 * @brief P4A-05: the 1091 DE_EVENT_ACK batching (receiver side) and the
 * inbound ack parse (sender side).
 */

#include "ev_ack.hpp"

using namespace de::mission_supervisor::bus;


bool de::mission_supervisor::bus::evAckParse (const Json_de& ms,
        SvEvAck& out, std::string& why)
{
    if (!ms.is_object())
    {
        why = "ms not an object";
        return false;
    }
    int64_t v = 0;
    if (!ms.contains("v") || !ms["v"].is_number() ||
        (v = ms["v"].get<int64_t>()) != 1)
    {
        why = "unsupported ack version";
        return false;
    }
    auto str = [&ms, &why] (const char* key, std::string& out_s) -> bool
    {
        if (!ms.contains(key) || !ms[key].is_string() ||
            (out_s = ms[key].get<std::string>()).empty())
        {
            why = std::string("bad '") + key + "'";
            return false;
        }
        return true;
    };
    if (!str("run", out.run)) return false;
    if (!str("from", out.from)) return false;
    if (!ms.contains("ids") || !ms["ids"].is_array() || ms["ids"].empty())
    {
        why = "bad 'ids'";
        return false;
    }
    out.ids.clear();
    for (const Json_de& id : ms["ids"])
    {
        if (!id.is_string()) { why = "bad 'ids'"; return false; }
        out.ids.push_back(id.get<std::string>());
    }
    return true;
}


void CEvAckOut::note (const std::string& to, const std::string& run,
                      const std::string& id, const int64_t now_mono)
{
    BatchState& b = m_open_batches[{to, run}];
    if (b.event_ids.empty()) b.first_event_mono_ms = now_mono;
    if (!b.deduplicated_ids.insert(id).second) return; // already queued
    // the backlog cap drops the OLDEST queued id - the newest copy is the
    // one the sender still needs (both name the same event anyway)
    if (b.event_ids.size() >= EV_ACK_BACKLOG)
    {
        b.deduplicated_ids.erase(b.event_ids.front());
        b.event_ids.pop_front();
    }
    b.event_ids.push_back(id);
}


std::vector<CEvAckOut::Batch> CEvAckOut::poll (const int64_t now_mono)
{
    std::vector<Batch> out;
    for (auto it = m_open_batches.begin(); it != m_open_batches.end(); )
    {
        BatchState& b = it->second;
        const bool due = b.event_ids.size() >= EV_ACK_MAX_IDS ||
                         now_mono - b.first_event_mono_ms >= EV_ACK_FLUSH_MS;
        if (!due)
        {
            ++it;
            continue;
        }
        Batch batch;
        batch.target_party = it->first.target_party;
        batch.run_id       = it->first.run_id;
        const size_t n = std::min(b.event_ids.size(), EV_ACK_MAX_IDS);
        for (size_t i = 0; i < n; ++i)
        {
            b.deduplicated_ids.erase(b.event_ids.front());
            batch.event_ids.push_back(std::move(b.event_ids.front()));
            b.event_ids.pop_front();
        }
        out.push_back(std::move(batch));
        if (b.event_ids.empty())
            it = m_open_batches.erase(it);
        else
        {
            b.first_event_mono_ms = now_mono;  // remainder waits again
            ++it;
        }
    }
    return out;
}


size_t CEvAckOut::size () const
{
    size_t n = 0;
    for (const auto& kv : m_open_batches) n += kv.second.event_ids.size();
    return n;
}


void CEvAckOut::reset ()
{
    m_open_batches.clear();
}
