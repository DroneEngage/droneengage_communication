#include "wm_model.hpp"

using namespace de::mission_supervisor::world;

constexpr int64_t WM_UPDATE_MIN_MS = 1000;   // sys.target_update: 1/s/tid


void CWorldModel::reset ()
{
    m_detections.clear();
    m_tombstones.clear();
    m_tombstone_order.clear();
    m_decisions.clear();
    m_decision_keys.clear();
    m_serves.clear();
    m_serves_keys.clear();
    m_targets.clear();
    m_update_emit_ms.clear();
    ++m_generation;
}


bool CWorldModel::noteDetection (const WmDetection& d)
{
    if (d.id.empty() || m_tombstones.count(d.id)) return false;
    return m_detections.emplace(d.id, d).second;
}


void CWorldModel::noteTombstone (const std::string& id)
{
    const auto it = m_detections.find(id);
    if (it == m_detections.end()) return;
    addTombstone(it->second);
    m_detections.erase(it);
}


void CWorldModel::addTombstone (const WmDetection& d)
{
    if (!m_tombstones.emplace(d.id, d).second) return;
    m_tombstone_order.push_back(d.id);
    while (m_tombstone_order.size() > WM_MAX_TOMBSTONES)
    {
        m_tombstones.erase(m_tombstone_order.front());
        m_tombstone_order.pop_front();
    }
}


bool CWorldModel::noteDecision (const WmDecision& d)
{
    if (d.target_ref.empty()) return false;
    const std::string key = d.target_ref + "|" + wmStateName(d.state) +
                            "|" + std::to_string((int64_t) d.fleet_ms) +
                            "|" + d.author_party +
                            "|" + std::to_string(d.author_sequence);
    if (!m_decision_keys.insert(key).second) return false;
    m_decisions.push_back(d);
    return true;
}


bool CWorldModel::noteServes (const WmServesMark& mark)
{
    if (mark.id.empty() || mark.target_ref.empty()) return false;
    if (!m_serves_keys.insert(mark.id).second) return false;
    m_serves.push_back(mark);
    return true;
}


bool CWorldModel::vetoPending () const
{
    for (const WmTarget& t : m_targets)
        if (t.state == WmState::Candidate && !t.veto_clock.empty())
            return true;
    return false;
}


WmDiff CWorldModel::recompute (const WmClock* clock,
                               std::vector<std::string>* dropped_ids)
{
    std::vector<WmDetection> dets;
    dets.reserve(m_detections.size());
    for (const auto& kv : m_detections) dets.push_back(kv.second);

    // the cap: oldest (t, id) out - a function of the set alone, so the
    // kept set (and the table) is the same on every node whatever the
    // arrival order. A dropped id becomes a tombstone: a late resend is
    // refused and a decision naming it still finds its cluster.
    if (dets.size() > m_detection_cap)
    {
        const std::vector<std::string> drop = wmCapDropIds(dets, m_detection_cap);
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
        wmCompute(dets, m_decisions, m_config, &m_tombstones,
                  &m_policies, clock, &m_serves);

    WmDiff diff = wmDiff(m_targets, targets);
    m_targets = std::move(targets);
    ++m_generation;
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


Json_de CWorldModel::detectionJson (const WmDetection& d)
{
    Json_de j = {{"id", d.id}, {"cls", d.target_class},
                 {"t", d.fleet_ms},
                 {"pos", {d.lat, d.lng}}, {"u", d.uncertainty_m},
                 {"c", d.confidence}, {"s", d.source_party}};
    // MP-0216: the (src, trk) cluster key survives a reboot
    if (!d.trk.empty()) j["tk"] = d.trk;
    // P4F-03: replay metadata (absent on pre-P4F run files / tombstones
    // written by older builds)
    if (d.fact_sequence > 0) j["fq"] = d.fact_sequence;
    if (!d.event_name.empty()) j["n"] = d.event_name;
    if (d.payload.is_object()) j["p"] = d.payload;
    // P4B-08: the local veto baseline survives a reboot (node-local -
    // it is never shared and never enters the digest)
    if (d.origin_ms > 0) j["o"] = d.origin_ms;
    return j;
}


bool CWorldModel::detectionFromJson (const Json_de& jd, WmDetection& d)
{
    if (!jd.is_object()) return false;
    const Json_de& pos = jd.contains("pos") ? jd["pos"] : Json_de{};
    if (!pos.is_array() || pos.size() < 2 ||
        !pos[0].is_number() || !pos[1].is_number()) return false;
    d.id  = jd.value("id", "");
    d.target_class = jd.value("cls", "");
    d.fleet_ms   = jd.value("t", 0.0);
    d.lat = pos[0].get<double>();
    d.lng = pos[1].get<double>();
    d.uncertainty_m = jd.value("u", WM_DEFAULT_UNC_M);
    d.confidence    = jd.value("c", WM_DEFAULT_CONF);
    d.source_party  = jd.value("s", "");
    d.trk           = jd.value("tk", "");
    // records written before "tk" still carry trk inside the payload
    // copy; a detection built without a payload only has "tk"
    if (d.trk.empty() && jd.contains("p") && jd["p"].is_object() &&
        jd["p"].contains("trk"))
    {
        const Json_de& pk = jd["p"]["trk"];
        if (pk.is_string()) d.trk = pk.get<std::string>();
        else if (pk.is_number_integer()) d.trk = std::to_string(pk.get<int64_t>());
    }
    d.fact_sequence = jd.value("fq", (int64_t) 0);
    d.event_name    = jd.value("n", "");
    d.payload = (jd.contains("p") && jd["p"].is_object()) ? jd["p"]
                                                        : Json_de::object();
    d.origin_ms = jd.value("o", (int64_t) 0);
    return !d.id.empty();
}


Json_de CWorldModel::decisionJson (const WmDecision& d)
{
    return Json_de{{"r", d.target_ref}, {"st", wmStateName(d.state)},
                   {"t", d.fleet_ms}, {"b", d.author_party},
                   {"q", d.author_sequence}};
}


bool CWorldModel::decisionFromJson (const Json_de& jo, WmDecision& d)
{
    if (!jo.is_object()) return false;
    d.target_ref = jo.value("r", "");
    if (!wmStateParse(jo.value("st", ""), d.state)) return false;
    d.fleet_ms   = jo.value("t", 0.0);
    d.author_party = jo.value("b", "");
    d.author_sequence = jo.value("q", (int64_t) 0);
    return !d.target_ref.empty();
}


Json_de CWorldModel::servesJson (const WmServesMark& mark)
{
    return Json_de{{"id", mark.id}, {"r", mark.target_ref},
                   {"t", mark.fleet_ms}, {"src", mark.source_party},
                   {"q", mark.fact_sequence}};
}


bool CWorldModel::servesFromJson (const Json_de& j, WmServesMark& mark)
{
    if (!j.is_object()) return false;
    mark.id = j.value("id", "");
    mark.target_ref = j.value("r", "");
    mark.fleet_ms = j.value("t", 0.0);
    mark.source_party = j.value("src", "");
    mark.fact_sequence = j.value("q", (int64_t) 0);
    return !mark.id.empty() && !mark.target_ref.empty();
}


Json_de CWorldModel::toJson () const
{
    Json_de j = {{"v", 1}, {"d", Json_de::array()}, {"o", Json_de::array()},
                 {"x", Json_de::array()}, {"sv", Json_de::array()}};
    for (const auto& kv : m_detections) j["d"].push_back(detectionJson(kv.second));
    for (const std::string& id : m_tombstone_order)
    {
        const auto it = m_tombstones.find(id);
        if (it != m_tombstones.end()) j["x"].push_back(detectionJson(it->second));
    }
    for (const WmDecision& d : m_decisions) j["o"].push_back(decisionJson(d));
    for (const WmServesMark& mark : m_serves) j["sv"].push_back(servesJson(mark));
    return j;
}


std::vector<Json_de> CWorldModel::logRecords () const
{
    // tombstones as full records first ("t" kind), then live detections,
    // then decisions - replaying them rebuilds this exact state
    std::vector<Json_de> out;
    out.reserve(m_tombstone_order.size() + m_detections.size() + m_decisions.size());
    for (const std::string& id : m_tombstone_order)
    {
        const auto it = m_tombstones.find(id);
        if (it == m_tombstones.end()) continue;
        Json_de r = detectionJson(it->second);
        r["k"] = "t";
        out.push_back(std::move(r));
    }
    for (const auto& kv : m_detections)
    {
        Json_de r = detectionJson(kv.second);
        r["k"] = "d";
        out.push_back(std::move(r));
    }
    for (const WmDecision& d : m_decisions)
    {
        Json_de r = decisionJson(d);
        r["k"] = "o";
        out.push_back(std::move(r));
    }
    for (const WmServesMark& mark : m_serves)
    {
        Json_de r = servesJson(mark);
        r["k"] = "sv";
        out.push_back(std::move(r));
    }
    return out;
}


void CWorldModel::restoreJson (const Json_de& j)
{
    if (!j.is_object()) return;
    reset();
    // tombstones first: a saved detection that was capped meanwhile
    // stays out
    if (j.contains("x") && j["x"].is_array())
        for (const Json_de& jd : j["x"])
        {
            WmDetection d;
            if (detectionFromJson(jd, d)) addTombstone(d);
        }
    if (j.contains("d") && j["d"].is_array())
        for (const Json_de& jd : j["d"])
        {
            WmDetection d;
            if (detectionFromJson(jd, d)) noteDetection(d);
        }
    if (j.contains("o") && j["o"].is_array())
        for (const Json_de& jo : j["o"])
        {
            WmDecision d;
            if (decisionFromJson(jo, d)) noteDecision(d);
        }
    if (j.contains("sv") && j["sv"].is_array())
        for (const Json_de& jv : j["sv"])
        {
            WmServesMark mark;
            if (servesFromJson(jv, mark)) noteServes(mark);
        }
    recompute();    // the restored table diffs from empty
}
