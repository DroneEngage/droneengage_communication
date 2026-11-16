/**
 * @file sv_approval.cpp
 * @brief P4B-09 - approval state machine (see sv_approval.hpp).
 */

#include "sv_approval.hpp"

using namespace de::mission_supervisor;
using namespace de::mission_supervisor::approval;

/// cap for the recently-resolved set - the GCS resend loop never
/// exceeds a handful of outstanding duplicates
static constexpr size_t SV_RESOLVED_MAX = 64;


SvApprovalSpec de::mission_supervisor::approval::svParseApprovalSpec (
        const Json_de& approval)
{
    SvApprovalSpec s;
    if (approval.is_string())
    {
        const std::string v = approval.get<std::string>();
        if (v == "auto") { s.is_auto = true; return s; }
        // "operator" and any other string -> OPERATOR
        return s;
    }
    if (approval.is_object() && approval.contains("auto_with_veto") &&
        approval["auto_with_veto"].is_number())
    {
        const double v = approval["auto_with_veto"].get<double>();
        s.policy = SvApprovalPolicy::AUTO_VETO;
        s.veto_s = (v > 0.0) ? (int64_t) v : 0;
        return s;
    }
    // malformed - fail closed to OPERATOR (the validator rejects these
    // packages at compile time; a hand-built op still behaves safely)
    return s;
}


const SvApprovalRequest* CSvApproval::raise (const SvApprovalRequest& r,
                                             bool& is_new)
{
    // dedup: the same trigger re-firing (or an eval_queued replay)
    // re-raises the same logical request - reuse the pending row so the
    // GCS never sees a double and a decision answers both
    if (!r.dedup.empty())
    {
        for (const auto& kv : m_pending)
        {
            if (!kv.second.dedup.empty() && kv.second.dedup == r.dedup)
            {
                is_new = false;
                return &kv.second;
            }
        }
    }
    is_new = true;
    m_pending_order.push_back(r.req);
    return &m_pending.emplace(r.req, r).first->second;
}


bool CSvApproval::decide (const std::string& req,
                          const std::string& decision,
                          const std::string& by,
                          SvApprovalResolution& out)
{
    const auto it = m_pending.find(req);
    if (it == m_pending.end()) return false;
    const bool approve = (decision == "approve");
    const bool deny    = (decision == "deny");
    if (!approve && !deny) return false;

    out.req     = it->second;
    out.by      = by;
    out.outcome = approve ? SvApprovalOutcome::GRANTED
                          : SvApprovalOutcome::DENIED;
    // erase while preserving order bookkeeping
    for (auto dit = m_pending_order.begin(); dit != m_pending_order.end(); ++dit)
    {
        if (*dit == req) { m_pending_order.erase(dit); break; }
    }
    m_pending.erase(it);
    noteResolved(req);
    return true;
}


void CSvApproval::tick (const int64_t now_ms,
                        std::vector<SvApprovalResolution>& out)
{
    out.clear();
    // collect first - resolving mutates the tables
    std::vector<std::string> due;
    for (const auto& req_id : m_pending_order)
    {
        const SvApprovalRequest& r = m_pending.at(req_id);
        if (now_ms >= r.deadlineMs()) due.push_back(req_id);
    }
    for (const auto& req_id : due)
    {
        const auto it = m_pending.find(req_id);
        if (it == m_pending.end()) continue;
        SvApprovalResolution res;
        res.req = it->second;
        if (it->second.policy == SvApprovalPolicy::AUTO_VETO)
        {
            res.outcome = SvApprovalOutcome::GRANTED;
            res.by      = "auto_with_veto";
        }
        else
        {
            res.outcome = SvApprovalOutcome::TIMEOUT;
            res.by      = "timeout";
        }
        out.push_back(res);
        for (auto dit = m_pending_order.begin(); dit != m_pending_order.end(); ++dit)
        {
            if (*dit == req_id) { m_pending_order.erase(dit); break; }
        }
        m_pending.erase(it);
        noteResolved(req_id);
    }
}


Json_de CSvApproval::pendingJson (const int64_t now_ms) const
{
    Json_de arr = Json_de::array();
    for (const auto& req_id : m_pending_order)
    {
        const auto it = m_pending.find(req_id);
        if (it == m_pending.end()) continue;
        const SvApprovalRequest& r = it->second;
        Json_de row;
        row["req"]       = r.req;
        row["kind"]      = svApprovalKindName(r.kind);
        row["mission"]   = r.mission;
        if (!r.tid.empty())    row["tid"]    = r.tid;
        if (!r.action.empty()) row["action"] = r.action;
        row["summary"]   = r.summary;
        row["t_req"]     = r.t_req;
        row["left_s"]    = r.leftS(now_ms);
        row["timeout_s"] = (r.policy == SvApprovalPolicy::AUTO_VETO)
                           ? r.veto_s : r.timeout_s;
        row["policy"]    = r.policyName();
        arr.push_back(row);
    }
    return arr;
}


const SvApprovalRequest* CSvApproval::find (const std::string& req) const
{
    const auto it = m_pending.find(req);
    return (it == m_pending.end()) ? nullptr : &it->second;
}


// ------------------------------------------------- MP-0440 (D13) persist


Json_de CSvApproval::stateJson (const int64_t now_ms) const
{
    Json_de j;
    Json_de pend = Json_de::array();
    for (const auto& req_id : m_pending_order)
    {
        const auto it = m_pending.find(req_id);
        if (it == m_pending.end()) continue;
        const SvApprovalRequest& r = it->second;
        pend.push_back({
            {"req",      r.req},
            {"kind",     svApprovalKindName(r.kind)},
            {"mis",      r.mission},
            {"tid",      r.tid},
            {"act",      r.action},
            {"sum",      r.summary},
            {"t_req",    r.t_req},
            {"r_age",    (r.raised_ms >= now_ms) ? 0
                                                 : now_ms - r.raised_ms},
            {"timeout_s", r.timeout_s},
            {"veto_s",   r.veto_s},
            {"pol",      r.policyName()},
            {"ctx",      r.ctx},
            {"dedup",    r.dedup},
        });
    }
    j["pend"] = pend;
    Json_de res = Json_de::array();
    for (const std::string& req : m_resolved_order)
        if (m_resolved.count(req)) res.push_back(req);
    j["resolved"] = res;
    return j;
}


void CSvApproval::restoreState (const Json_de& saved, const int64_t now_ms,
                                const int64_t down_ms)
{
    clear();
    if (!saved.is_object()) return;
    // DE-0195: the reboot downtime folds into every stamp - a request
    // whose timeout or veto window passed while down is expired at boot
    const auto raised_from_age = [now_ms, down_ms](const Json_de& j) -> int64_t
    {
        const int64_t age =
            (j.contains("r_age") && j["r_age"].is_number())
          ? j["r_age"].get<int64_t>() : 0;
        const int64_t a = (age == 0) ? 0 : age + down_ms;
        return (a >= now_ms) ? 0 : now_ms - a;
    };
    if (saved.contains("pend") && saved["pend"].is_array())
        for (const Json_de& j : saved["pend"])
        {
            if (!j.is_object()) continue;
            SvApprovalRequest r;
            r.req       = j.value("req", "");
            if (r.req.empty()) continue;
            const std::string k = j.value("kind", "activate");
            r.kind = (k == "launch") ? SvApprovalKind::LAUNCH
                   : (k == "action") ? SvApprovalKind::ACTION
                                     : SvApprovalKind::ACTIVATE;
            r.mission   = j.value("mis", "");
            r.tid       = j.value("tid", "");
            r.action    = j.value("act", "");
            r.summary   = j.value("sum", "");
            r.t_req     = j.value("t_req", (int64_t) 0);
            r.raised_ms = raised_from_age(j);
            r.timeout_s = j.value("timeout_s", (int64_t) 120);
            r.veto_s    = j.value("veto_s", (int64_t) 0);
            r.policy    = (j.value("pol", "") == "auto_with_veto")
                        ? SvApprovalPolicy::AUTO_VETO
                        : SvApprovalPolicy::OPERATOR;
            r.ctx       = j.contains("ctx") ? j["ctx"] : Json_de();
            r.dedup     = j.value("dedup", "");
            m_pending[r.req] = r;
            m_pending_order.push_back(r.req);
        }
    if (saved.contains("resolved") && saved["resolved"].is_array())
        for (const Json_de& j : saved["resolved"])
            if (j.is_string()) noteResolved(j.get<std::string>());
}


void CSvApproval::noteResolved (const std::string& req)
{
    if (req.empty() || m_resolved.count(req)) return;
    m_resolved.insert(req);
    m_resolved_order.push_back(req);
    while (m_resolved_order.size() > SV_RESOLVED_MAX)
    {
        m_resolved.erase(m_resolved_order.front());
        m_resolved_order.pop_front();
    }
}
