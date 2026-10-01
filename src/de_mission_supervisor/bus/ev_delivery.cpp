/**
 * @file ev_delivery.cpp
 * @brief P4A-05: sender-side reliability for the 1090 bus - pending
 * recipient sets, backoff retries, age-based TTL, catch-up.
 */

#include <algorithm>

#include "ev_delivery.hpp"

using namespace de::mission_supervisor::bus;


// ------------------------------------------------------------- recipients

void CEvLearnedRecipients::note (const std::string& src,
                                 const std::string& oh,
                                 const std::string& run)
{
    m_peers[src] = {oh, run};
}


void CEvLearnedRecipients::expected (const std::string& run,
                                     std::set<std::string>& out) const
{
    for (const auto& kv : m_peers)
        if (kv.second.run == run) out.insert(kv.first);
}


// ------------------------------------------------------------- tracker

int64_t CEvDelivery::retryGap (const int idx) const
{
    if (idx < (int) (sizeof(EV_RETRY_SCHEDULE_MS) /
                     sizeof(EV_RETRY_SCHEDULE_MS[0])))
        return EV_RETRY_SCHEDULE_MS[idx];
    return EV_RETRY_TAIL_MS;
}


int64_t CEvDelivery::ageOf (const Tracked& t, const int64_t now_mono) const
{
    return now_mono - t.created_mono;
}


void CEvDelivery::report (Tracked& t, const bool delivered,
                          const char* why, const int64_t now_mono)
{
    if (t.report_done) return;
    t.report_done = true;
    EvDeliveryReport r;
    r.id = t.env.id;
    r.name = t.env.n;
    r.delivered = delivered;
    r.missing.assign(t.pending.begin(), t.pending.end());
    r.latency_ms = now_mono - t.created_mono;
    r.why = why;
    if (delivered)
    {
        ++m_delivered;
        m_latency_sum += r.latency_ms;
    }
    else
    {
        ++m_undelivered;
        m_undel_recent.push_back(r);
        while (m_undel_recent.size() > UNDEL_KEEP) m_undel_recent.pop_front();
    }
    if (on_report) on_report(r);
}


bool CEvDelivery::evictOne ()
{
    // delivered first, then reported-undelivered; a live event (pending,
    // still inside its TTL reporting window) is never forgotten
    for (int pass = 0; pass < 2; ++pass)
        for (const std::string& id : m_order)
        {
            auto it = m_by_id.find(id);
            if (it == m_by_id.end() || !it->second.report_done) continue;
            if (pass == 0 && !it->second.pending.empty()) continue;
            m_by_id.erase(it);
            return true;
        }
    return false;
}


void CEvDelivery::track (const SvEvEnvelope& e,
                         const std::set<std::string>& expected,
                         const int64_t now_mono)
{
    while (m_by_id.size() >= EV_TRACK_MAX)
        if (!evictOne())
        {
            // 256 live undelivered events: never drop one early - the
            // new event still publishes, it just is not retried
            if (on_table_full) on_table_full();
            return;
        }

    Tracked t;
    t.env          = e;
    t.created_mono = now_mono - e.age;   // age 0 is the publish instant
    t.pending      = expected;
    t.next_retry   = now_mono + retryGap(0);
    t.retry_idx    = 1;
    m_by_id[e.id]  = t;
    m_order.push_back(e.id);

    Tracked& stored = m_by_id[e.id];
    if (stored.pending.empty())
        report(stored, true, "", now_mono);        // nobody to wait for
}


void CEvDelivery::ack (const std::string& from,
                       const std::vector<std::string>& ids,
                       const int64_t now_mono)
{
    for (const std::string& id : ids)
    {
        auto it = m_by_id.find(id);
        if (it == m_by_id.end()) continue;         // unknown/forgotten
        Tracked& t = it->second;
        if (t.pending.erase(from) == 0) continue;  // not awaited / dup ack
        if (t.pending.empty())
            report(t, true, "", now_mono);
    }
}


std::vector<EvSend> CEvDelivery::poll (const int64_t now_mono)
{
    std::vector<EvSend> out;
    for (const std::string& id : m_order)
    {
        auto it = m_by_id.find(id);
        if (it == m_by_id.end()) continue;         // evicted
        Tracked& t = it->second;
        if (t.report_done || t.pending.empty()) continue;
        if (ageOf(t, now_mono) >= t.env.ttl_s * 1000)
        {
            report(t, false, "ttl", now_mono);
            continue;
        }
        if (now_mono < t.next_retry) continue;
        const int64_t age = ageOf(t, now_mono);
        for (const std::string& p : t.pending)
        {
            EvSend s;
            s.env = t.env;
            s.env.age = age;                       // CLOCK.md T1 refresh
            s.to  = p;
            out.push_back(std::move(s));
        }
        t.next_retry = now_mono + retryGap(t.retry_idx++);
    }

    // catch-up: one event per party per EV_CATCHUP_MS, oldest first
    for (auto& kv : m_catchup)
    {
        const std::string& party = kv.first;
        std::deque<std::string>& q = kv.second;
        int64_t& last = m_catchup_last[party];
        if (q.empty() || now_mono - last < EV_CATCHUP_MS) continue;
        while (!q.empty())
        {
            auto it = m_by_id.find(q.front());
            if (it == m_by_id.end() || it->second.report_done ||
                it->second.pending.count(party) == 0)
            {
                q.pop_front();                     // done for this party
                continue;
            }
            Tracked& t = it->second;
            if (ageOf(t, now_mono) >= t.env.ttl_s * 1000)
            {
                q.pop_front();                     // died while queued
                continue;
            }
            EvSend s;
            s.env = t.env;
            s.env.age = ageOf(t, now_mono);
            s.to  = party;
            out.push_back(std::move(s));
            q.pop_front();
            last = now_mono;
            break;                                 // 5/s per party
        }
    }
    return out;
}


void CEvDelivery::partyBack (const std::string& party,
                             const int64_t now_mono)
{
    std::deque<std::string>& q = m_catchup[party];
    for (const std::string& id : m_order)
    {
        auto it = m_by_id.find(id);
        if (it == m_by_id.end()) continue;
        const Tracked& t = it->second;
        if (t.report_done || t.pending.count(party) == 0) continue;
        if (ageOf(t, now_mono) >= t.env.ttl_s * 1000) continue;
        if (std::find(q.begin(), q.end(), id) != q.end()) continue;
        q.push_back(id);
    }
}


bool CEvDelivery::isPendingFor (const std::string& party) const
{
    for (const auto& kv : m_by_id)
        if (!kv.second.report_done && kv.second.pending.count(party))
            return true;
    return false;
}


std::set<std::string> CEvDelivery::pendingOf (const std::string& id) const
{
    auto it = m_by_id.find(id);
    return it == m_by_id.end() ? std::set<std::string>()
                               : it->second.pending;
}


void CEvDelivery::reset (const int64_t now_mono)
{
    for (const std::string& id : m_order)
    {
        auto it = m_by_id.find(id);
        if (it != m_by_id.end() && !it->second.report_done &&
            !it->second.pending.empty())
            report(it->second, false, "reset", now_mono);
    }
    m_by_id.clear();
    m_order.clear();
    m_catchup.clear();
    m_catchup_last.clear();
}


Json_de CEvDelivery::stateJson (const int64_t now_mono) const
{
    Json_de ev = Json_de::array();
    for (const std::string& id : m_order)
    {
        auto it = m_by_id.find(id);
        if (it == m_by_id.end()) continue;
        const Tracked& t = it->second;
        if (t.report_done || t.pending.empty()) continue;  // nothing resumes
        ev.push_back({{"ms", t.env.toJson()},
                      {"pend", t.pending},
                      {"age", ageOf(t, now_mono)}});
    }
    return {{"mono", now_mono}, {"ev", ev}};
}


void CEvDelivery::restoreState (const Json_de& dlv, const int64_t now_mono,
                                const bool same_boot)
{
    if (!dlv.is_object()) return;
    const int64_t saved_mono = dlv.value("mono", now_mono);
    const Json_de ev = dlv.contains("ev") && dlv["ev"].is_array()
                     ? dlv["ev"] : Json_de::array();
    int idx = 0;
    for (const Json_de& j : ev)
    {
        if (!j.is_object()) continue;
        SvEvEnvelope e;
        std::string why;
        if (!j.contains("ms") ||
            !evEnvelopeParse(j["ms"], e, why)) continue;
        const int64_t saved_age = j.value("age", (int64_t) 0);
        if (!same_boot)
        {
            // new boot: the elapsed time is unknown - never deliver an
            // event of unknown age
            Tracked t;
            t.env = e;
            t.created_mono = now_mono;
            t.pending = j.contains("pend") && j["pend"].is_array()
                      ? std::set<std::string>(j["pend"].begin(),
                                              j["pend"].end())
                      : std::set<std::string>{};
            report(t, false, "reboot", now_mono);
            continue;
        }
        const int64_t age_now = saved_age + (now_mono - saved_mono);
        if (age_now >= e.ttl_s * 1000)
        {
            Tracked t;
            t.env = e;
            t.created_mono = now_mono - age_now;
            t.pending = j.contains("pend") && j["pend"].is_array()
                      ? std::set<std::string>(j["pend"].begin(),
                                              j["pend"].end())
                      : std::set<std::string>{};
            report(t, false, "ttl", now_mono);
            continue;
        }
        Tracked t;
        t.env          = e;
        t.created_mono = now_mono - age_now;
        t.pending      = j.contains("pend") && j["pend"].is_array()
                       ? std::set<std::string>(j["pend"].begin(),
                                               j["pend"].end())
                       : std::set<std::string>{};
        // restart-throttled resend: one event per second, 10 s tail after
        t.next_retry   = now_mono + (++idx) * EV_RESTORE_DRIP_MS;
        t.retry_idx    = (int) (sizeof(EV_RETRY_SCHEDULE_MS) /
                                sizeof(EV_RETRY_SCHEDULE_MS[0]));
        while (m_by_id.size() >= EV_TRACK_MAX)
            if (!evictOne()) { if (on_table_full) on_table_full(); break; }
        auto res = m_by_id.emplace(e.id, t);
        if (!res.second) continue;               // duplicate saved entry
        m_order.push_back(e.id);
        if (res.first->second.pending.empty())
            report(res.first->second, true, "", now_mono);
    }
}


int64_t CEvDelivery::pendingEvents () const
{
    int64_t n = 0;
    for (const auto& kv : m_by_id)
        if (!kv.second.report_done && !kv.second.pending.empty()) ++n;
    return n;
}


int64_t CEvDelivery::avgDeliveryMs () const
{
    return m_delivered ? m_latency_sum / m_delivered : 0;
}


Json_de CEvDelivery::undeliveredJson () const
{
    Json_de out = Json_de::array();
    for (const EvDeliveryReport& r : m_undel_recent)
        out.push_back({{"id", r.id}, {"n", r.name},
                       {"miss", r.missing}});
    return out;
}
