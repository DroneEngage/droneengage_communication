#include "wm_model.hpp"

using namespace de::mission_supervisor::world;

constexpr int64_t WM_UPDATE_MIN_MS = 1000;   // sys.target_update: 1/s/tid


void CWorldModel::reset ()
{
    m_detections.clear();
    m_tombstones.clear();
    m_tomb_order.clear();
    m_decisions.clear();
    m_decision_keys.clear();
    m_targets.clear();
    m_update_emit_ms.clear();
}


bool CWorldModel::noteDetection (const WmDetection& d)
{
    if (d.id.empty() || m_tombstones.count(d.id)) return false;
    return m_detections.emplace(d.id, d).second;
}


void CWorldModel::addTombstone (const WmDetection& d)
{
    if (!m_tombstones.emplace(d.id, d).second) return;
    m_tomb_order.push_back(d.id);
    while (m_tomb_order.size() > WM_MAX_TOMBSTONES)
    {
        m_tombstones.erase(m_tomb_order.front());
        m_tomb_order.pop_front();
    }
}


bool CWorldModel::noteDecision (const WmDecision& d)
{
    if (d.tid_ref.empty()) return false;
    const std::string key = d.tid_ref + "|" + wmStateName(d.st) + "|" +
                            std::to_string((int64_t) d.t) + "|" + d.by;
    if (!m_decision_keys.insert(key).second) return false;
    m_decisions.push_back(d);
    return true;
}


WmDiff CWorldModel::recompute (std::vector<std::string>* dropped_ids)
{
    std::vector<WmDetection> dets;
    dets.reserve(m_detections.size());
    for (const auto& kv : m_detections) dets.push_back(kv.second);

    // the cap: oldest (t, id) out - a function of the set alone, so the
    // kept set (and the table) is the same on every node whatever the
    // arrival order. A dropped id becomes a tombstone: a late resend is
    // refused and a decision naming it still finds its cluster.
    if (dets.size() > m_cap)
    {
        const std::vector<std::string> drop = wmCapDropIds(dets, m_cap);
        for (const std::string& id : drop)
        {
            const auto it = m_detections.find(id);
            if (it == m_detections.end()) continue;
            addTombstone(it->second);
            m_detections.erase(it);
        }
        if (dropped_ids) *dropped_ids = drop;
        dets.clear();
        for (const auto& kv : m_detections) dets.push_back(kv.second);
    }
    std::vector<WmTarget> targets =
        wmCompute(dets, m_decisions, m_cfg, &m_tombstones);

    WmDiff diff = wmDiff(m_targets, targets);
    m_targets = std::move(targets);
    return diff;
}


bool CWorldModel::updateEmitDue (const std::string& tid, const int64_t now_mono)
{
    auto it = m_update_emit_ms.find(tid);
    if (it != m_update_emit_ms.end() &&
        now_mono - it->second < WM_UPDATE_MIN_MS)
        return false;
    m_update_emit_ms[tid] = now_mono;
    return true;
}


Json_de CWorldModel::toJson () const
{
    Json_de j = {{"v", 1}, {"d", Json_de::array()}, {"o", Json_de::array()},
                 {"x", Json_de::array()}};
    const auto det = [] (const WmDetection& d)
    {
        return Json_de{{"id", d.id}, {"cls", d.cls}, {"t", d.t},
                       {"pos", {d.lat, d.lng}}, {"u", d.unc_m},
                       {"c", d.conf}, {"s", d.src}};
    };
    for (const auto& kv : m_detections) j["d"].push_back(det(kv.second));
    for (const std::string& id : m_tomb_order)
    {
        const auto it = m_tombstones.find(id);
        if (it != m_tombstones.end()) j["x"].push_back(det(it->second));
    }
    for (const WmDecision& d : m_decisions)
        j["o"].push_back({{"r", d.tid_ref}, {"st", wmStateName(d.st)},
                          {"t", d.t}, {"b", d.by}});
    return j;
}


void CWorldModel::restoreJson (const Json_de& j)
{
    if (!j.is_object()) return;
    reset();
    const auto det = [] (const Json_de& jd, WmDetection& d) -> bool
    {
        if (!jd.is_object()) return false;
        const Json_de& pos = jd.contains("pos") ? jd["pos"] : Json_de{};
        if (!pos.is_array() || pos.size() < 2 ||
            !pos[0].is_number() || !pos[1].is_number()) return false;
        d.id  = jd.value("id", "");
        d.cls = jd.value("cls", "");
        d.t   = jd.value("t", 0.0);
        d.lat = pos[0].get<double>();
        d.lng = pos[1].get<double>();
        d.unc_m = jd.value("u", WM_DEFAULT_UNC_M);
        d.conf  = jd.value("c", WM_DEFAULT_CONF);
        d.src = jd.value("s", "");
        return !d.id.empty();
    };
    // tombstones first: a saved detection that was capped meanwhile
    // stays out
    if (j.contains("x") && j["x"].is_array())
        for (const Json_de& jd : j["x"])
        {
            WmDetection d;
            if (det(jd, d)) addTombstone(d);
        }
    if (j.contains("d") && j["d"].is_array())
        for (const Json_de& jd : j["d"])
        {
            WmDetection d;
            if (det(jd, d)) noteDetection(d);
        }
    if (j.contains("o") && j["o"].is_array())
        for (const Json_de& jo : j["o"])
        {
            if (!jo.is_object()) continue;
            WmDecision d;
            d.tid_ref = jo.value("r", "");
            wmStateParse(jo.value("st", ""), d.st);
            d.t  = jo.value("t", 0.0);
            d.by = jo.value("b", "");
            noteDecision(d);
        }
    recompute();    // the restored table diffs from empty
}
