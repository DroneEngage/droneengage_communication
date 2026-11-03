#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <unordered_map>

#include "wm_core.hpp"

using namespace de::mission_supervisor::world;

// output rounding (README G3): positions 1e-7 deg, metres 0.01,
// conf 1e-6. floor(x + .5) matches JS Math.round incl. negatives.
static double wmRound (const double v, const double f)
{
    return std::floor(v * f + 0.5) / f;
}

static inline double deg2rad (const double d) { return d * M_PI / 180.0; }


const char* de::mission_supervisor::world::wmStateName (WmState st)
{
    switch (st)
    {
        case WmState::Confirmed: return "confirmed";
        case WmState::Dismissed: return "dismissed";
        case WmState::Served:    return "served";
        default:                 return "candidate";
    }
}

bool de::mission_supervisor::world::wmStateParse (const std::string& s,
                                                  WmState& out)
{
    if (s == "confirmed") { out = WmState::Confirmed; return true; }
    if (s == "dismissed") { out = WmState::Dismissed; return true; }
    if (s == "served")    { out = WmState::Served;    return true; }
    if (s == "candidate") { out = WmState::Candidate; return true; }
    return false;
}


const char* de::mission_supervisor::world::wmPolicyKindName (WmPolicyKind k)
{
    switch (k)
    {
        case WmPolicyKind::Auto:            return "auto";
        case WmPolicyKind::KSourcesWithin:  return "k_sources_within";
        case WmPolicyKind::AutoWithVeto:    return "auto_with_veto";
        default:                            return "operator_confirm";
    }
}


WmPolicy de::mission_supervisor::world::wmPolicyFromConfirm (
        const Json_de& entry)
{
    WmPolicy pol;
    if (!entry.is_object()) return pol;
    if (entry.contains("auto_with_veto") && entry["auto_with_veto"].is_number() &&
        entry["auto_with_veto"].get<double>() > 0)
    {
        pol.kind = WmPolicyKind::AutoWithVeto;
        pol.s = entry["auto_with_veto"].get<double>();
        return pol;
    }
    const std::string name = entry.value("policy", "");
    if (name == "auto")
    {
        pol.kind = WmPolicyKind::Auto;
        if (entry.contains("min_conf") && entry["min_conf"].is_number())
            pol.min_conf = std::min(1.0, std::max(0.0,
                                    entry["min_conf"].get<double>()));
        return pol;
    }
    if (name == "k_sources_within")
    {
        pol.kind = WmPolicyKind::KSourcesWithin;
        if (entry.contains("k") && entry["k"].is_number() &&
            entry["k"].get<double>() > 0)
            pol.k = (int64_t) std::floor(entry["k"].get<double>());
        if (entry.contains("d_m") && entry["d_m"].is_number() &&
            entry["d_m"].get<double>() > 0)
            pol.d_m = entry["d_m"].get<double>();
        return pol;
    }
    return pol;
}


double de::mission_supervisor::world::wmDistM (const double lat1, const double lng1,
                                               const double lat2, const double lng2)
{
    const double mid_lat = deg2rad((lat1 + lat2) * 0.5);
    const double dx = deg2rad(lng2 - lng1) * std::cos(mid_lat) * WM_EARTH_R_M;
    const double dy = deg2rad(lat2 - lat1) * WM_EARTH_R_M;
    return std::sqrt(dx * dx + dy * dy);
}


bool de::mission_supervisor::world::wmDetectionFromEvent (
        const Json_de& p, const std::string& id, const std::string& src,
        const double t, const std::string& cls, WmDetection& out,
        const std::vector<std::string>* accepted)
{
    if (!p.is_object()) return false;
    if (p.contains("class") && p["class"].is_string())
    {
        const std::string payload_cls = p["class"].get<std::string>();
        // B4-02: an accepted-label list replaces the equality test - the
        // target class itself does not auto-qualify unless listed
        if (accepted != nullptr)
        {
            if (std::find(accepted->begin(), accepted->end(), payload_cls)
                == accepted->end())
                return false;
        }
        else if (payload_cls != cls)
            return false;                   // another detector class
    }
    const auto& pos = p.contains("pos") ? p["pos"] : Json_de{};
    if (!pos.is_array() || pos.size() < 2 ||
        !pos[0].is_number() || !pos[1].is_number()) return false;
    const double lat = pos[0].get<double>();
    const double lng = pos[1].get<double>();
    if (!std::isfinite(lat) || !std::isfinite(lng)) return false;

    double unc = WM_DEFAULT_UNC_M;
    if (p.contains("unc_m") && p["unc_m"].is_number() &&
        p["unc_m"].get<double>() > 0)          unc = p["unc_m"].get<double>();
    else if (p.contains("radius_m") && p["radius_m"].is_number() &&
             p["radius_m"].get<double>() > 0)  unc = p["radius_m"].get<double>();

    double conf = WM_DEFAULT_CONF;
    if (p.contains("conf") && p["conf"].is_number())
        conf = std::min(1.0, std::max(0.0, p["conf"].get<double>()));

    out = WmDetection{};
    out.id = id; out.target_class = cls;
    out.fleet_ms = std::isfinite(t) ? t : 0.0;
    out.lat = lat; out.lng = lng;
    out.uncertainty_m = unc; out.confidence = conf;
    out.source_party = src;
    // MP-0216: detect.detected carries the detector's track id - a
    // string or an integer, normalised to the string form (the TS twin
    // does String(trk), so both agree on the key)
    if (p.contains("trk"))
    {
        if (p["trk"].is_string())
            out.trk = p["trk"].get<std::string>();
        else if (p["trk"].is_number_integer())
            out.trk = std::to_string(p["trk"].get<int64_t>());
    }
    out.payload = p;                // P4F-03: the replay payload copy
    return true;
}


// (t, id) ordering - the "earliest" member is a cluster's identity. A
// t of 0 means the sender had no fleet time: it sorts after every real
// time, so a detection from an unsynced unit never steals a target's id
static double detT (const WmDetection& d)
{
    return d.fleet_ms > 0 ? d.fleet_ms
                        : std::numeric_limits<double>::infinity();
}

bool de::mission_supervisor::world::wmDetLess (const WmDetection& a,
                                               const WmDetection& b)
{
    const double ta = detT(a), tb = detT(b);
    if (ta != tb) return ta < tb;
    return a.id < b.id;
}

static bool detLess (const WmDetection& a, const WmDetection& b)
{
    return wmDetLess(a, b);
}


// union-find over one class's detections
class WmUnion
{
public:
    explicit WmUnion (size_t n) : m_parent(n)
    {
        for (size_t i = 0; i < n; ++i) m_parent[i] = i;
    }
    size_t find (size_t i)
    {
        size_t r = i;
        while (m_parent[r] != r) r = m_parent[r];
        while (m_parent[i] != r) { const size_t n = m_parent[i]; m_parent[i] = r; i = n; }
        return r;
    }
    void join (size_t a, size_t b)
    {
        const size_t ra = find(a), rb = find(b);
        if (ra != rb) m_parent[ra] = rb;
    }
private:
    std::vector<size_t> m_parent;
};


static double wmReach (const WmDetection& a, const WmDetection& b,
                       const WmConfig& cfg)
{
    return std::max(cfg.merge_min_m,
                    a.uncertainty_m + b.uncertainty_m);
}


/*
 * Link every pair of one class within reach - the same edge set as the
 * all-pairs loop, found through a spatial grid.
 *
 * Pruning is conservative, so the components (and the table) are
 * identical to the brute force:
 *  - a pair (i, j) is searched from the member with the larger unc: its
 *    reach max(m, unc_i + unc_j) <= R_i = max(m, 2 * unc_i);
 *  - the grid projects with cos(lat_ref), lat_ref = the class's largest
 *    |lat|, so projected east-west spans never exceed the wmDistM ones
 *    (which use the pair's mid latitude) - a pair in reach is always in
 *    the searched square;
 *  - the final test is the exact wmDistM <= reach.
 */
static void linkClass (const std::vector<WmDetection>& dets,
                       const WmConfig& cfg, WmUnion& u)
{
    const size_t n = dets.size();
    if (n < 2) return;

    // MP-0216: one (src, trk) is one track - its detections fuse however
    // far it moved between frames ('\x1f' can never appear in a party id
    // or a track id)
    std::unordered_map<std::string, size_t> trackOf;
    for (size_t i = 0; i < n; ++i)
    {
        if (dets[i].trk.empty()) continue;
        const std::string key = dets[i].source_party + '\x1f' + dets[i].trk;
        const auto it = trackOf.emplace(key, i);
        if (!it.second) u.join(it.first->second, i);
    }

    double lat_ref = 0;
    for (const auto& d : dets) lat_ref = std::max(lat_ref, std::fabs(d.lat));
    const double cos_ref = std::cos(deg2rad(std::min(lat_ref, 89.9)));
    const double cell = std::max(cfg.merge_min_m, 50.0);

    std::vector<double> xs(n), ys(n);
    std::vector<int64_t> cx(n), cy(n);
    std::unordered_map<int64_t, std::vector<size_t>> grid;
    const auto key = [] (const int64_t a, const int64_t b)
    { return (a << 32) ^ (b & 0xffffffffLL); };
    for (size_t i = 0; i < n; ++i)
    {
        xs[i] = deg2rad(dets[i].lng) * cos_ref * WM_EARTH_R_M;
        ys[i] = deg2rad(dets[i].lat) * WM_EARTH_R_M;
        cx[i] = (int64_t) std::floor(xs[i] / cell);
        cy[i] = (int64_t) std::floor(ys[i] / cell);
        grid[key(cx[i], cy[i])].push_back(i);
    }

    const auto test = [&] (const size_t i, const size_t j)
    {
        // each pair from its larger-unc side (ties: both sides look)
        if (dets[j].uncertainty_m > dets[i].uncertainty_m) return;
        if (u.find(i) == u.find(j)) return;
        // MP-0216: two different tracks stay apart however close - once
        // (src, trk) keys a detection, distance alone no longer merges it
        // with another key (an untracked member still joins by reach)
        if (!dets[i].trk.empty() && !dets[j].trk.empty() &&
            (dets[i].trk != dets[j].trk ||
             dets[i].source_party != dets[j].source_party)) return;
        if (wmDistM(dets[i].lat, dets[i].lng, dets[j].lat, dets[j].lng) <=
            wmReach(dets[i], dets[j], cfg))
            u.join(i, j);
    };

    for (size_t i = 0; i < n; ++i)
    {
        const double r = std::max(cfg.merge_min_m,
                                  2.0 * dets[i].uncertainty_m);
        // floor + 1: a span of exactly r can straddle one extra boundary
        const int64_t span = (int64_t) std::floor(r / cell) + 1;
        const int64_t cells = (2 * span + 1) * (2 * span + 1);
        if (cells > (int64_t) grid.size())
        {
            // a huge reach: walking the occupied cells is cheaper
            for (const auto& kv : grid)
                for (const size_t j : kv.second)
                    if (j != i) test(i, j);
            continue;
        }
        for (int64_t gx = cx[i] - span; gx <= cx[i] + span; ++gx)
            for (int64_t gy = cy[i] - span; gy <= cy[i] + span; ++gy)
            {
                const auto it = grid.find(key(gx, gy));
                if (it == grid.end()) continue;
                for (const size_t j : it->second)
                    if (j != i) test(i, j);
            }
    }
}


struct WmCluster
{
    std::string target_class;
    std::vector<WmDetection> members;   // sorted by (t, id)
    double lat = 0, lng = 0;
    double uncertainty_m = 0, confidence = 0;
    bool coarse = false;
};

// fuse one cluster: ENU around the id member, weights 1/unc^2
static WmCluster fuseCluster (const std::string& cls,
                              std::vector<WmDetection> members,
                              const WmConfig& cfg)
{
    std::sort(members.begin(), members.end(), detLess);
    const WmDetection& idDet = members.front();
    const double lat0 = idDet.lat, lng0 = idDet.lng;
    const double cos0 = std::cos(deg2rad(lat0));
    double sw = 0, sx = 0, sy = 0, prod = 1;
    for (const auto& d : members)
    {
        const double w = 1.0 / (d.uncertainty_m * d.uncertainty_m);
        const double dx = deg2rad(d.lng - lng0) * cos0 * WM_EARTH_R_M;
        const double dy = deg2rad(d.lat - lat0) * WM_EARTH_R_M;
        sw += w; sx += w * dx; sy += w * dy;
        prod *= (1.0 - d.confidence);
    }
    const double fx = sx / sw, fy = sy / sw;
    WmCluster c;
    c.target_class = cls;
    c.uncertainty_m = wmRound(std::max(cfg.min_unc_m,
                                       std::sqrt(1.0 / sw)), 1e2);
    // DE-0006: converged = enough updates over enough fleet time. Until
    // then the fused centre can sit far off truth while the
    // inverse-variance unc already looks small, so the cluster is
    // marked coarse and its reported unc floored (0 disables the
    // floor). Members without fleet time give a 0 span - they can
    // never prove convergence on their own
    c.coarse = members.size() < cfg.converge_min_members;
    if (!c.coarse)
    {
        double t_lo = std::numeric_limits<double>::infinity(), t_hi = 0;
        for (const auto& m : members)
            if (m.fleet_ms > 0)
            {
                t_lo = std::min(t_lo, m.fleet_ms);
                t_hi = std::max(t_hi, m.fleet_ms);
            }
        c.coarse = (t_hi - t_lo) < cfg.converge_min_span_s * 1000.0;
    }
    if (c.coarse && cfg.coarse_unc_m > 0)
        c.uncertainty_m = std::max(c.uncertainty_m, cfg.coarse_unc_m);
    c.members = std::move(members);
    c.lat = wmRound(lat0 + (fy / WM_EARTH_R_M) * 180.0 / M_PI, 1e7);
    c.lng = wmRound(lng0 + (fx / (WM_EARTH_R_M * cos0)) * 180.0 / M_PI, 1e7);
    c.confidence = wmRound(std::min(WM_CONF_MAX, 1.0 - prod), 1e6);
    return c;
}


std::vector<WmTarget> de::mission_supervisor::world::wmCompute (
        const std::vector<WmDetection>& detections,
        const std::vector<WmDecision>& decisions,
        const WmConfig& cfg,
        const std::map<std::string, WmDetection>* tombstones,
        const std::map<std::string, WmPolicy>* policies,
        const WmClock* clock,
        const std::vector<WmServesMark>* serves)
{
    // 1. per-class connected components of the merge graph
    std::map<std::string, std::vector<WmDetection>> byClass;
    for (const auto& d : detections)
        byClass[d.target_class].push_back(d);

    std::vector<WmCluster> clusters;
    for (auto& [cls, dets] : byClass)
    {
        WmUnion u (dets.size());
        linkClass(dets, cfg, u);
        std::map<size_t, std::vector<WmDetection>> comp;
        for (size_t i = 0; i < dets.size(); ++i) comp[u.find(i)].push_back(dets[i]);
        for (auto& [root, members] : comp)
            clusters.push_back(fuseCluster(cls, std::move(members), cfg));
    }

    // member id -> cluster index (decision anchoring)
    std::unordered_map<std::string, size_t> clusterOf;
    for (size_t ci = 0; ci < clusters.size(); ++ci)
        for (const auto& m : clusters[ci].members) clusterOf[m.id] = ci;

    // a capped-away tid_ref: the cluster its tombstone would join - the
    // nearest member of its class in reach, ties by the cluster's tid
    const auto anchorTombstone = [&] (const WmDetection& tomb) -> long
    {
        long best = -1;
        double best_d = 0;
        for (size_t ci = 0; ci < clusters.size(); ++ci)
        {
            const WmCluster& c = clusters[ci];
            if (c.target_class != tomb.target_class) continue;
            for (const auto& m : c.members)
            {
                const double dist = wmDistM(tomb.lat, tomb.lng, m.lat, m.lng);
                if (dist > wmReach(tomb, m, cfg)) continue;
                if (best < 0 || dist < best_d ||
                    (dist == best_d &&
                     c.members.front().id < clusters[best].members.front().id))
                {
                    best = (long) ci;
                    best_d = dist;
                }
            }
        }
        return best;
    };

    // 2. decisions attach to the cluster holding tid_ref as a member;
    //    the latest (t, by, q, tid_ref) wins - q orders one author's
    //    decisions when t ties (e.g. t 0: that GCS had no fleet time)
    std::vector<WmDecision> sortedDec = decisions;
    std::stable_sort(sortedDec.begin(), sortedDec.end(),
        [] (const WmDecision& a, const WmDecision& b)
        {
            if (a.fleet_ms != b.fleet_ms) return a.fleet_ms < b.fleet_ms;
            if (a.author_party != b.author_party)
                return a.author_party < b.author_party;
            if (a.author_sequence != b.author_sequence)
                return a.author_sequence < b.author_sequence;
            if (a.target_ref != b.target_ref)
                return a.target_ref < b.target_ref;
            // st in the key: two same-(t,ref,by) decisions resolve the
            // same way on every node regardless of their arrival order
            return wmStateName(a.state) <
                   std::string(wmStateName(b.state));
        });
    std::map<size_t, WmDecision> decisionOf;
    for (const auto& dec : sortedDec)
    {
        long ci = -1;
        const auto it = clusterOf.find(dec.target_ref);
        if (it != clusterOf.end()) ci = (long) it->second;
        else if (tombstones)
        {
            const auto tb = tombstones->find(dec.target_ref);
            if (tb != tombstones->end()) ci = anchorTombstone(tb->second);
        }
        if (ci >= 0) decisionOf[(size_t) ci] = dec;      // sorted -> last wins
    }

    // serves marks anchor exactly like decisions (member id first, then
    // the tombstone's nearest reachable cluster); the latest by
    // (t, src, seq, id) is the cluster's serves stamp
    std::vector<WmServesMark> sortedServes = serves ? *serves
                                                  : std::vector<WmServesMark>{};
    std::stable_sort(sortedServes.begin(), sortedServes.end(),
        [] (const WmServesMark& a, const WmServesMark& b)
        {
            if (a.fleet_ms != b.fleet_ms) return a.fleet_ms < b.fleet_ms;
            if (a.source_party != b.source_party)
                return a.source_party < b.source_party;
            if (a.fact_sequence != b.fact_sequence)
                return a.fact_sequence < b.fact_sequence;
            return a.id < b.id;
        });
    std::map<size_t, WmServesMark> servesOf;
    for (const auto& mark : sortedServes)
    {
        long ci = -1;
        const auto it = clusterOf.find(mark.target_ref);
        if (it != clusterOf.end()) ci = (long) it->second;
        else if (tombstones)
        {
            const auto tb = tombstones->find(mark.target_ref);
            if (tb != tombstones->end()) ci = anchorTombstone(tb->second);
        }
        if (ci >= 0) servesOf[(size_t) ci] = mark;     // sorted -> last wins
    }

    // the class policy's automatic verdict - only consulted when no
    // decision and no serves mark touched the cluster
    const auto policyState = [&] (const WmCluster& c, WmState& st,
                                  std::string& veto_clock)
    {
        const WmPolicy* pol = nullptr;
        if (policies)
        {
            const auto it = policies->find(c.target_class);
            if (it != policies->end()) pol = &it->second;
        }
        veto_clock.clear();
        if (pol == nullptr || pol->kind == WmPolicyKind::OperatorConfirm)
        {
            st = WmState::Candidate;
            return;
        }
        if (pol->kind == WmPolicyKind::Auto)
        {
            st = c.confidence >= pol->min_conf ? WmState::Confirmed
                                               : WmState::Candidate;
            return;
        }
        if (pol->kind == WmPolicyKind::KSourcesWithin)
        {
            // >=k distinct src parties each with a member within d_m of
            // the FUSED position - statics count, their src is a party id
            std::set<std::string> seen;
            for (const auto& m : c.members)
            {
                if (seen.count(m.source_party)) continue;
                if (wmDistM(m.lat, m.lng, c.lat, c.lng) <= pol->d_m)
                    seen.insert(m.source_party);
            }
            st = (int64_t) seen.size() >= pol->k ? WmState::Confirmed
                                                 : WmState::Candidate;
            return;
        }
        // auto_with_veto: confirm once the veto window has passed since
        // the first detection. The FLEET form needs tq>=1 AND a real
        // fleet stamp on the id detection; anything else falls back to
        // the receiver-local origin instant (CLOCK.md).
        const double window_ms = pol->s * 1000.0;
        const WmDetection& idDet = c.members.front();
        if (clock != nullptr && clock->tq >= 1 && idDet.fleet_ms > 0)
        {
            st = clock->now_fleet >= idDet.fleet_ms + window_ms
                   ? WmState::Confirmed : WmState::Candidate;
            veto_clock = "fleet";
            return;
        }
        if (clock != nullptr && idDet.origin_ms > 0)
        {
            st = clock->now_mono >= (double) idDet.origin_ms + window_ms
                   ? WmState::Confirmed : WmState::Candidate;
            veto_clock = "local";
            return;
        }
        st = WmState::Candidate;
    };

    // 3. the table, sorted by tid
    std::vector<WmTarget> out;
    out.reserve(clusters.size());
    for (size_t ci = 0; ci < clusters.size(); ++ci)
    {
        const WmCluster& c = clusters[ci];
        WmTarget t;
        t.target_id = c.members.front().id;
        t.target_class = c.target_class;
        t.lat = c.lat; t.lng = c.lng;
        t.uncertainty_m = c.uncertainty_m; t.confidence = c.confidence;
        t.coarse = c.coarse;
        const auto decIt = decisionOf.find(ci);
        const auto serveIt = servesOf.find(ci);
        if (serveIt != servesOf.end() &&
            !(decIt != decisionOf.end() &&
              decIt->second.state == WmState::Dismissed &&
              decIt->second.fleet_ms > serveIt->second.fleet_ms))
        {
            // the payload already left the rail - 'served' overrides
            // 'confirmed'/'candidate' at any t; only a LATER dismiss wins
            t.state = WmState::Served;
            t.state_by = "serves";
        }
        else if (decIt != decisionOf.end())
        {
            t.state = decIt->second.state;
            t.state_by = "operator";
        }
        else
        {
            const WmPolicy* pol = nullptr;
            if (policies)
            {
                const auto pit = policies->find(c.target_class);
                if (pit != policies->end()) pol = &pit->second;
            }
            policyState(c, t.state, t.veto_clock);
            t.state_by = pol != nullptr ? wmPolicyKindName(pol->kind)
                                        : "operator_confirm";
        }
        t.member_detection_ids.reserve(c.members.size());
        std::set<std::string> srcs;
        for (const auto& m : c.members)
        {
            t.member_detection_ids.push_back(m.id);
            srcs.insert(m.source_party);
        }
        t.member_sources.assign(srcs.begin(), srcs.end());
        out.push_back(std::move(t));
    }
    std::sort(out.begin(), out.end(),
              [] (const WmTarget& a, const WmTarget& b)
              { return a.target_id < b.target_id; });
    return out;
}


WmDiff de::mission_supervisor::world::wmDiff (
        const std::vector<WmTarget>& prev,
        const std::vector<WmTarget>& next)
{
    std::map<std::string, const WmTarget*> prevByTid;
    std::unordered_map<std::string, const WmTarget*> prevOfMember;
    for (const auto& t : prev)
    {
        prevByTid[t.target_id] = &t;
        for (const auto& m : t.member_detection_ids) prevOfMember[m] = &t;
    }
    std::set<std::string> nextTids;
    for (const auto& t : next) nextTids.insert(t.target_id);

    WmDiff diff;
    for (const auto& t : next)
    {
        // the previous clusters this one continues = those sharing a member
        std::set<std::string> overlap;
        for (const auto& m : t.member_detection_ids)
        {
            const auto it = prevOfMember.find(m);
            if (it != prevOfMember.end())
                overlap.insert(it->second->target_id);
        }
        if (overlap.empty()) { diff.added.push_back(t); continue; }

        // the reference: the same tid if it survived, else the largest
        // continued cluster (ties: smallest tid)
        const WmTarget* p = nullptr;
        const auto same = prevByTid.find(t.target_id);
        if (same != prevByTid.end() && overlap.count(t.target_id))
            p = same->second;
        else
            for (const std::string& tid : overlap)
            {
                const WmTarget* c = prevByTid[tid];
                if (!p || c->member_detection_ids.size() >
                          p->member_detection_ids.size()) p = c;
            }

        std::vector<std::string> prevTids;
        for (const std::string& tid : overlap)
            if (tid != t.target_id) prevTids.push_back(tid);

        const bool moved = wmDistM(p->lat, p->lng, t.lat, t.lng) >
                           t.uncertainty_m * WM_UPDATE_FACTOR;
        const bool membersChanged = p->member_detection_ids !=
                                    t.member_detection_ids;
        // DE-0006: the reported unc moves on its own when the coarse
        // floor lifts (or drops) - consumers see it via an update
        const bool uncChanged = p->coarse != t.coarse ||
                                p->uncertainty_m != t.uncertainty_m;
        if (moved || membersChanged || !prevTids.empty() || uncChanged)
            diff.updated.push_back(t);
        if (!prevTids.empty())
            diff.previous_target_ids[t.target_id] = prevTids;
        if (p->state != t.state)
            diff.stateChanged.push_back({t, p->state, t.state});
    }
    for (const auto& t : prev)
        if (!nextTids.count(t.target_id))
            diff.removed.push_back(t.target_id);
    return diff;
}


std::string de::mission_supervisor::world::wmDigestInput (
        const std::vector<WmTarget>& targets)
{
    std::vector<std::string> lines;
    lines.reserve(targets.size());
    for (const auto& t : targets)
        lines.push_back(t.target_id + ":" + wmStateName(t.state) + ":" +
                        std::to_string(t.member_detection_ids.size()));
    std::sort(lines.begin(), lines.end());
    std::string out;
    for (const auto& l : lines) { if (!out.empty()) out += ';'; out += l; }
    return out;
}


std::vector<std::string> de::mission_supervisor::world::wmCapDropIds (
        const std::vector<WmDetection>& detections,
        const size_t max)
{
    if (detections.size() <= max) return {};
    const size_t excess = detections.size() - max;
    std::vector<const WmDetection*> byAge;
    byAge.reserve(detections.size());
    for (const auto& d : detections) byAge.push_back(&d);
    // only the `excess` oldest are needed
    std::partial_sort(byAge.begin(), byAge.begin() + excess, byAge.end(),
                      [] (const WmDetection* a, const WmDetection* b)
                      { return detLess(*a, *b); });
    std::vector<std::string> drop;
    drop.reserve(excess);
    for (size_t i = 0; i < excess; ++i) drop.push_back(byAge[i]->id);
    return drop;
}
