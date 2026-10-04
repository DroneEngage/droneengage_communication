/**
 * @file alloc_assign.cpp
 * @brief TASK-P4B-05 — see alloc_assign.hpp. Mirrors the TS twin
 *  src/js/core/mission/alloc/assign.ts line-for-line; both are pinned by
 *  __fixtures__/alloc_vectors.json.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <vector>

#include "alloc_assign.hpp"
#include "../geo/geo_core.hpp"
#include "../geo/geo_generators.hpp"
#include "../inst/de_inst.hpp"
#include "../sv_package_io.hpp"

namespace geo = de::mission_supervisor::geo;

namespace
{

/* ------------------------------------------------------------------ *
 *  deterministic constants (must match the TS twin)                    *
 * ------------------------------------------------------------------ */

/// cost of a bidder without a usable position: 1e7 m in centi-metres
constexpr int64_t C_POSLESS_COST_CM = 1000000000LL;
/// secondary tie-break weight: (i+1)*(j+1) <= n*n << C_TIE_DIVISOR
constexpr int64_t C_TIE_DIVISOR = 1000000LL;
/// bidset_hash = first 16 hex chars of the sha256
constexpr size_t  C_HASH_LEN = 16;

/// fn_num: non-finite / non-number values fall back (wire `bat`,
/// `cur_prio` may be absent, null or a non-number)
double numOr (const Json_de& v, const double fallback)
{
    if (!v.is_number()) return fallback;
    const double d = v.get<double>();
    return std::isfinite(d) ? d : fallback;
}

/// bidder rank for the selection pass — lower tuple wins:
///   idle first, lower current priority, higher battery (negated),
///   party id ascending
struct BidRank
{
    int         idle;   // 0 when idle
    double      prio;
    double      neg_bat;
    std::string party;
};

BidRank rankOf (const Json_de& bid)
{
    BidRank k;
    k.idle    = (bid.value("idle", Json_de(false)).is_boolean()
                 && bid["idle"].get<bool>()) ? 0 : 1;
    k.prio    = bid.contains("cur_prio") ? numOr(bid["cur_prio"], 0.0) : 0.0;
    k.neg_bat = -(bid.contains("bat") ? numOr(bid["bat"], -1.0) : -1.0);
    k.party   = bid.value("party", "");
    return k;
}

bool rankLess (const BidRank& a, const BidRank& b)
{
    if (a.idle != b.idle)       return a.idle < b.idle;
    if (a.prio != b.prio)       return a.prio < b.prio;
    if (a.neg_bat != b.neg_bat) return a.neg_bat < b.neg_bat;
    return a.party < b.party;
}

/// lat/lng polygon JSON -> GeoPolygon (null when malformed; callers only
/// reach this after the generator has validated the same input)
bool polyOf (const Json_de& v, geo::GeoPolygon& out)
{
    out.clear();
    if (!v.is_array() || v.size() < 3) return false;
    for (const Json_de& pt : v)
    {
        if (!pt.is_array() || pt.size() < 2 ||
            !pt[0].is_number() || !pt[1].is_number()) return false;
        out.push_back(geo::GeoLla{pt[0].get<double>(), pt[1].get<double>()});
    }
    return true;
}

Json_de polyJson (const geo::GeoPolygon& poly)
{
    Json_de out = Json_de::array();
    for (const geo::GeoLla& p : poly)
        out.push_back(Json_de::array({p[0], p[1]}));
    return out;
}

/// bidder position -> GeoLla or invalid flag (pos may be
/// [lat,lng] or [lat,lng,alt]; anything else costs C_POSLESS_COST_CM)
bool bidPos (const Json_de& bid, geo::GeoLla& pos)
{
    if (!bid.contains("pos")) return false;
    const Json_de& p = bid["pos"];
    if (!p.is_array() || p.size() < 2 ||
        !p[0].is_number() || !p[1].is_number()) return false;
    pos = geo::GeoLla{p[0].get<double>(), p[1].get<double>()};
    return true;
}

/// a valid layer index is an integer in 0..count-1 (fn_layerIndex)
int layerIndexOf (const Json_de& v, const int count)
{
    if (!v.is_number()) return -1;
    const double d = v.get<double>();
    if (std::trunc(d) != d || d < 0 || d >= count) return -1;
    return (int) d;
}

/**
 * P4B-07 — the ascending free-layer list: 0..count-1 minus the reserved
 * layers (`reserved` = the op roles' layer fields) minus every layer any
 * bid reports in use (`al_used` — the layers the bidder sees on other
 * alive vehicles, so every coordinator works on the same snapshot).
 * `bids` is the full party-sorted set — a layer is excluded even when its
 * holder never made the selection cut.
 */
std::vector<int> freeLayers (const int count, const Json_de& reserved,
                             const std::vector<Json_de>& bids)
{
    std::set<int> taken;
    if (reserved.is_array())
        for (const Json_de& v : reserved)
        {
            const int i = layerIndexOf(v, count);
            if (i >= 0) taken.insert(i);
        }
    for (const Json_de& bid : bids)
    {
        if (!bid.contains("al_used") || !bid["al_used"].is_array()) continue;
        for (const Json_de& v : bid["al_used"])
        {
            const int i = layerIndexOf(v, count);
            if (i >= 0) taken.insert(i);
        }
    }
    std::vector<int> free_;
    for (int i = 0; i < count; ++i)
        if (taken.count(i) == 0) free_.push_back(i);
    return free_;
}

/**
 * Hungarian (Munkres) minimum-cost matching on a square n x n integer
 * matrix. Returns sigma[i] = column assigned to row i. The classic
 * potentials implementation — deterministic because every comparison is
 * strict and all arithmetic is exact integer math.
 */
std::vector<int> munkres (const std::vector<std::vector<int64_t>>& cost)
{
    const int64_t INF = std::numeric_limits<int64_t>::max() / 4;
    const size_t n = cost.size();
    // 1-indexed potentials/matching (u rows, v cols, p col->row, way)
    std::vector<int64_t> u (n + 1, 0), v (n + 1, 0), minv (n + 1, 0);
    std::vector<int>     p (n + 1, 0), way (n + 1, 0);
    std::vector<char>    used (n + 1, 0);
    for (size_t i = 1; i <= n; ++i)
    {
        p[0] = (int) i;
        size_t j0 = 0;
        std::fill(minv.begin(), minv.end(), INF);
        std::fill(used.begin(), used.end(), 0);
        do
        {
            used[j0] = 1;
            const size_t i0 = (size_t) p[j0];
            int64_t delta = INF;
            size_t j1 = 0;
            for (size_t j = 1; j <= n; ++j)
            {
                if (used[j]) continue;
                const int64_t cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
                if (cur < minv[j]) { minv[j] = cur; way[j] = (int) j0; }
                if (minv[j] < delta) { delta = minv[j]; j1 = j; }
            }
            for (size_t j = 0; j <= n; ++j)
            {
                if (used[j]) { u[p[j]] += delta; v[j] -= delta; }
                else minv[j] -= delta;
            }
            j0 = j1;
        } while (p[j0] != 0);
        do
        {
            const size_t j1 = (size_t) way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0 != 0);
    }
    std::vector<int> sigma (n, 0);
    for (size_t j = 1; j <= n; ++j)
        if (p[j] != 0) sigma[p[j] - 1] = (int) j - 1;
    return sigma;
}

de::mission_supervisor::alloc::SvAllocResult allocError (const std::string& m)
{
    de::mission_supervisor::alloc::SvAllocResult r;
    r.error = m;
    return r;
}

}


de::mission_supervisor::alloc::SvAllocResult
de::mission_supervisor::alloc::svAllocAssign (const Json_de& input) noexcept
{
    try
    {
        const Json_de& bids_in = input.value("bids", Json_de::array());
        std::vector<Json_de> bids;
        if (bids_in.is_array())
            for (const Json_de& b : bids_in)
                if (b.is_object() && b.contains("party") &&
                    b["party"].is_string() && !b["party"].get<std::string>().empty())
                    bids.push_back(b);
        if (bids.empty()) return allocError("alloc: no bids");
        std::sort(bids.begin(), bids.end(),
            [] (const Json_de& a, const Json_de& b) {
                return a["party"].get<std::string>() < b["party"].get<std::string>();
            });

        const Json_de& max_n_j = input.value("max_n", Json_de(0));
        const double max_n_d = max_n_j.is_number() ? max_n_j.get<double>() : 0.0;
        if (std::trunc(max_n_d) != max_n_d || max_n_d < 1)
            return allocError("alloc: max_n must be a positive integer");
        const std::string split = input.value("split", "");
        if (split != "strips" && split != "grid")
            return allocError("alloc: split must be 'strips' or 'grid'");

        // P4B-07: with a declared layer count, only the free layers may
        // be handed out - n shrinks to the free count and the assign
        // carries layer_limit so the caller journals the reduction
        int count = 0;
        if (input.contains("alt_layers") && input["alt_layers"].is_object() &&
            input["alt_layers"].contains("count"))
        {
            const Json_de& cj = input["alt_layers"]["count"];
            if (cj.is_number())
            {
                const double d = cj.get<double>();
                if (std::trunc(d) == d && d > 0) count = (int) d;
            }
        }
        const std::vector<int> free_layers =
            (count > 0) ? freeLayers(count, input.value("reserved",
                                              Json_de::array()), bids)
                        : std::vector<int>();
        const size_t wanted = std::min((size_t) max_n_d, bids.size());
        const size_t n = (count > 0)
                       ? std::min(wanted, free_layers.size()) : wanted;
        if (n < 1) return allocError("alloc: no free altitude layers");

        // 1) select the n best bidders, then restore party order for the
        //    cost-matrix rows (the bidset order is part of the contract)
        std::vector<Json_de> ranked (bids.begin(), bids.end());
        std::sort(ranked.begin(), ranked.end(),
            [] (const Json_de& a, const Json_de& b) {
                return rankLess(rankOf(a), rankOf(b));
            });
        ranked.resize(n);
        std::sort(ranked.begin(), ranked.end(),
            [] (const Json_de& a, const Json_de& b) {
                return a["party"].get<std::string>() < b["party"].get<std::string>();
            });
        Json_de bidset = Json_de::array();
        for (const Json_de& b : ranked) bidset.push_back(b["party"]);

        // 2) split the effective region (the generator validates region,
        //    clip and k and returns its stable messages)
        Json_de gen_params = {
            {"region", input.value("region", Json_de::array())},
            {"k",      (int) n},
            {"method", split},
        };
        const bool has_clip = input.contains("clip") && !input["clip"].is_null();
        if (has_clip) gen_params["clip"] = input["clip"];
        const geo::GeoGenResult gen = geo::geoGenerate("sector_split", gen_params);
        if (!gen.ok) return allocError(gen.error);
        const Json_de& gen_sectors = gen.result["sectors"];

        Json_de region_out = input.value("region", Json_de::array());
        if (has_clip)
        {
            geo::GeoPolygon sub, clip;
            if (!polyOf(input["region"], sub) || !polyOf(input["clip"], clip))
                return allocError("sector_split: region must be a convex polygon");
            region_out = polyJson(geo::geoClipConvex(sub, clip));
        }

        // 3) cost matrix: packed = cost_cm * C_TIE_DIVISOR - (i+1)(j+1)
        std::vector<std::vector<int64_t>> cost (n, std::vector<int64_t> (n, 0));
        for (size_t i = 0; i < n; ++i)
        {
            geo::GeoLla pos {0, 0};
            const bool has_pos = bidPos(ranked[i], pos);
            for (size_t j = 0; j < n; ++j)
            {
                int64_t cm = C_POSLESS_COST_CM;
                if (has_pos)
                {
                    for (const Json_de& vertex : gen_sectors[j]["poly"])
                    {
                        const geo::GeoLla corner {
                            vertex[0].get<double>(), vertex[1].get<double>()};
                        const int64_t d_cm = (int64_t) std::llround(
                            geo::geoDist(pos, corner) * 100.0);
                        if (d_cm < cm) cm = d_cm;
                    }
                }
                cost[i][j] = cm * C_TIE_DIVISOR
                           - (int64_t) ((i + 1) * (j + 1));
            }
        }

        // 4) minimum-cost matching -> sector j gets bidder sigma^-1(j)
        const std::vector<int> sigma = munkres(cost);
        const Json_de& alt = input.value("alt_layers", Json_de::object());
        const double base = alt.is_object() && alt.contains("base")
                          ? numOr(alt["base"], 0.0) : 0.0;
        const double step = alt.is_object() && alt.contains("step")
                          ? numOr(alt["step"], 0.0) : 0.0;
        std::vector<int> owner (n, 0);
        for (size_t i = 0; i < n; ++i) owner[(size_t) sigma[i]] = (int) i;
        Json_de sectors = Json_de::array();
        for (size_t j = 0; j < n; ++j)
        {
            const int layer = (count > 0) ? free_layers[j] : (int) j;
            sectors.push_back({
                {"index",     (int) j},
                {"poly",      gen_sectors[j]["poly"]},
                {"party",     ranked[(size_t) owner[j]]["party"]},
                {"layer",     layer},
                {"layer_alt", base + (double) layer * step},
            });
        }

        SvAllocResult r;
        r.ok = true;
        r.assign = {
            {"bidset",      bidset},
            {"bidset_hash", svSha256Hex(inst::svCanonicalJson(Json_de{
                {"bidset",  bidset},
                {"region",  region_out},
                {"sectors", sectors},
            })).substr(7, C_HASH_LEN)},
            {"region",      region_out},
            {"sectors",     sectors},
        };
        if (count > 0 && n < wanted)
            r.assign["layer_limit"] = {{"wanted", (int64_t) wanted},
                                       {"free",   (int64_t) free_layers.size()}};
        return r;
    }
    catch (...)
    {
        return allocError("alloc: internal");
    }
}
