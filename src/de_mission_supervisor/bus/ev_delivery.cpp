/**
 * @file ev_delivery.cpp
 * @brief P4A-05: sender-side reliability for the 1090 bus - pending
 * recipient sets, backoff retries, age-based TTL, catch-up.
 */

#include <algorithm>

#include "ev_delivery.hpp"

using namespace de::mission_supervisor::bus;


// ------------------------------------------------------------- recipients

bool CEvLearnedRecipients::note (const std::string& src,
                                 const std::string& oh,
                                 const std::string& run)
{
    auto it = m_peers.find(src);
    if (it != m_peers.end() && it->second.oh == oh && it->second.run == run)
        return false;
    m_peers[src] = {oh, run};
    return true;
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


int64_t CEvDelivery::retryGapFor (const Tracked& t,
                                  const int64_t now_mono) const
{
    // P4F-03: a fact left unanswered for 5 min slows to a 30 s tail
    if (t.sticky && now_mono - t.last_ack_mono >= EV_FACT_SLOW_MS)
        return EV_FACT_TAIL_MS;
    return retryGap(t.retry_idx);
}


int64_t CEvDelivery::ageOf (const Tracked& t, const int64_t now_mono) const
{
    return now_mono - t.created_mono;
}


bool CEvDelivery::expired (const Tracked& t, const int64_t now_mono) const
{
    // P4F-03: a sticky fact has no TTL expiry and is never UNDELIVERED ttl
    return !t.sticky && ageOf(t, now_mono) >= t.env.ttl_s * 1000;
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


void CEvDelivery::reportDrained (Tracked& t, const int64_t now_mono)
{
    // not final: the event stays live until its TTL so a party learned
    // later still joins it
    EvDeliveryReport r;
    r.id         = t.env.id;
    r.name       = t.env.n;
    r.delivered  = true;
    r.latency_ms = now_mono - t.created_mono;
    r.late       = t.delivered_reported;
    if (!t.delivered_reported)
    {
        t.delivered_reported = true;
        ++m_delivered;
        m_latency_sum += r.latency_ms;
    }
    if (on_report) on_report(r);
}


void CEvDelivery::finish (Tracked& t, const int64_t now_mono)
{
    if (t.report_done) return;
    if (!t.pending.empty())
    {
        report(t, false, "ttl", now_mono);
        return;
    }
    t.report_done = true;
    if (t.had_recipients) return;           // DELIVERED already reported
    EvDeliveryReport r;
    r.id            = t.env.id;
    r.name          = t.env.n;
    r.latency_ms    = now_mono - t.created_mono;
    r.no_recipients = true;
    if (on_report) on_report(r);
}


bool CEvDelivery::evictOne ()
{
    // fully-acked first, then finished (TTL/reset reported) or still
    // waiting for a first recipient; an event still owed by a party
    // inside its TTL is never forgotten
    for (int pass = 0; pass < 2; ++pass)
        for (auto oit = m_order.begin(); oit != m_order.end(); ++oit)
        {
            auto it = m_by_id.find(*oit);
            if (it == m_by_id.end()) continue;
            const Tracked& t = it->second;
            const bool evictable = pass == 0
                ? (t.pending.empty() && t.had_recipients)
                : (t.report_done || t.pending.empty());
            if (!evictable) continue;
            m_by_id.erase(it);
            m_order.erase(oit);
            return true;
        }
    return false;
}


void CEvDelivery::track (const SvEvEnvelope& e,
                         const std::set<std::string>& expected,
                         const int64_t now_mono)
{
    if (m_by_id.count(e.id)) return;            // already tracked

    while (m_by_id.size() >= EV_TRACK_MAX)
        if (!evictOne())
        {
            // 256 live undelivered events: never drop one early - the
            // new event still publishes, it just is not retried
            if (on_table_full) on_table_full();
            return;
        }

    Tracked t;
    t.env            = e;
    t.sticky         = e.st == 1;
    t.created_mono   = now_mono - e.age;   // age 0 is the publish instant
    t.pending        = expected;
    t.had_recipients = !expected.empty();
    t.next_retry     = now_mono + retryGap(0);
    t.retry_idx      = 1;
    t.last_send      = now_mono;
    t.last_ack_mono  = now_mono;
    m_by_id[e.id]    = t;
    m_order.push_back(e.id);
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
        t.acked.insert(from);                      // a late join skips it
        if (t.report_done) continue;               // final already
        if (t.pending.erase(from) == 0) continue;  // not awaited / dup ack
        t.last_ack_mono = now_mono;                // resets the fact tail
        if (t.pending.empty())
            reportDrained(t, now_mono);
    }
}


bool CEvDelivery::catchupWanted (const Tracked& t, const std::string& party,
                                 const int64_t now_mono) const
{
    return !t.report_done && t.pending.count(party) &&
           !expired(t, now_mono) &&
           // a copy that just left may have its ack still batched
           now_mono - t.last_send >= EV_ACK_GRACE_MS;
}


std::vector<EvSend> CEvDelivery::poll (const int64_t now_mono)
{
    std::vector<EvSend> out;
    for (const std::string& id : m_order)
    {
        auto it = m_by_id.find(id);
        if (it == m_by_id.end()) continue;
        Tracked& t = it->second;
        if (t.report_done) continue;
        if (expired(t, now_mono))
        {
            finish(t, now_mono);
            continue;
        }
        if (t.pending.empty() || now_mono < t.next_retry) continue;
        const int64_t age = ageOf(t, now_mono);
        for (const std::string& p : t.pending)
        {
            // P4F-03: a lost party owes a fact still - the copy just
            // waits for its back edge instead of burning a send
            if (t.sticky && is_lost && is_lost(p)) continue;
            EvSend s;
            s.env = t.env;
            s.env.age = age;                       // CLOCK.md T1 refresh
            s.to  = p;
            s.created_mono = t.created_mono;
            out.push_back(std::move(s));
        }
        t.last_send  = now_mono;
        t.next_retry = now_mono + retryGapFor(t, now_mono);
        ++t.retry_idx;
    }

    // catch-up: one event per party per EV_CATCHUP_MS, oldest first
    for (auto& kv : m_catchup)
    {
        const std::string& party = kv.first;
        std::deque<std::string>& q = kv.second;
        if (q.empty()) continue;
        auto last_it = m_catchup_last.find(party);
        if (last_it != m_catchup_last.end() &&
            now_mono - last_it->second < EV_CATCHUP_MS) continue;
        while (!q.empty())
        {
            auto it = m_by_id.find(q.front());
            q.pop_front();
            if (it == m_by_id.end()) continue;     // forgotten
            const Tracked& t = it->second;
            // acked / expired / just sent - the regular schedule owns it
            if (!catchupWanted(t, party, now_mono)) continue;
            EvSend s;
            s.env = t.env;
            s.env.age = ageOf(t, now_mono);
            s.to  = party;
            s.created_mono = t.created_mono;
            out.push_back(std::move(s));
            m_catchup_last[party] = now_mono;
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
        if (!catchupWanted(it->second, party, now_mono)) continue;
        if (std::find(q.begin(), q.end(), id) != q.end()) continue;
        q.push_back(id);
    }
}


size_t CEvDelivery::join (const std::string& party, const std::string& run,
                          const int64_t now_mono)
{
    size_t n = 0;
    for (const std::string& id : m_order)
    {
        auto it = m_by_id.find(id);
        if (it == m_by_id.end()) continue;
        Tracked& t = it->second;
        if (t.report_done || t.env.run != run || t.env.src == party ||
            t.acked.count(party) || t.pending.count(party) ||
            expired(t, now_mono))
            continue;
        t.pending.insert(party);
        t.had_recipients = true;
        // the joiner may already have the broadcast copy with its ack on
        // the way: the next retry (to every missing party) waits out the
        // grace window, then goes out at once instead of at the backoff
        // slot - a late joiner must not wait for the 10 s tail
        t.next_retry = now_mono + EV_ACK_GRACE_MS;
        ++n;
    }
    return n;
}


void CEvDelivery::removeParty (const std::string& party,
                               const int64_t now_mono)
{
    // P4F-03: out of the binding - it owes nothing any more; a pending
    // set that drains this way ends DELIVERED (the fact reached every
    // remaining expected party)
    auto cq = m_catchup.find(party);
    if (cq != m_catchup.end()) cq->second.clear();
    for (const std::string& id : m_order)
    {
        auto it = m_by_id.find(id);
        if (it == m_by_id.end()) continue;
        Tracked& t = it->second;
        if (t.report_done || t.pending.erase(party) == 0) continue;
        if (t.pending.empty())
            reportDrained(t, now_mono);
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
                      {"acked", t.acked},
                      {"age", ageOf(t, now_mono)}});
    }
    return {{"mono", now_mono}, {"ev", ev}};
}


static std::set<std::string> svStrSet (const Json_de& j, const char* key)
{
    std::set<std::string> out;
    if (!j.contains(key) || !j[key].is_array()) return out;
    for (const Json_de& v : j[key])
        if (v.is_string()) out.insert(v.get<std::string>());
    return out;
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
        if (m_by_id.count(e.id)) continue;       // duplicate saved entry
        const int64_t saved_age = j.value("age", (int64_t) 0);
        Tracked t;
        t.env            = e;
        t.sticky         = e.st == 1;
        t.pending        = svStrSet(j, "pend");
        t.acked          = svStrSet(j, "acked");
        t.had_recipients = !t.pending.empty();
        if (t.pending.empty()) continue;         // nothing owed
        if (!same_boot && !t.sticky)
        {
            // new boot: the elapsed time is unknown - never deliver an
            // event of unknown age. A fact is ageless: it keeps its
            // pending set and restarts the retry schedule (P4F-03).
            t.created_mono = now_mono;
            report(t, false, "reboot", now_mono);
            continue;
        }
        const int64_t age_now = t.sticky ? 0
                               : saved_age + (now_mono - saved_mono);
        t.created_mono = t.sticky ? now_mono : now_mono - age_now;
        if (age_now >= e.ttl_s * 1000)
        {
            report(t, false, "ttl", now_mono);
            continue;
        }
        t.last_ack_mono = now_mono;
        // restart-throttled resend: one event per second, 10 s tail after
        t.next_retry = now_mono + (++idx) * EV_RESTORE_DRIP_MS;
        t.retry_idx  = (int) (sizeof(EV_RETRY_SCHEDULE_MS) /
                              sizeof(EV_RETRY_SCHEDULE_MS[0]));
        t.last_send  = now_mono;
        bool full = false;
        while (m_by_id.size() >= EV_TRACK_MAX)
            if (!evictOne()) { full = true; break; }
        if (full)
        {
            if (on_table_full) on_table_full();
            continue;
        }
        m_by_id.emplace(e.id, t);
        m_order.push_back(e.id);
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
