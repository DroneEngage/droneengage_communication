#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "geo_core.hpp"
#include "geo_generators.hpp"

using namespace de::mission_supervisor::geo;
namespace geo = de::mission_supervisor::geo;

static const double DEG = M_PI / 180.0;


/* ------------------------------------------------------------------ *
 *  Parameter readers - every error names the generator and the field  *
 * ------------------------------------------------------------------ */

static const Json_de& paramOrNull (const Json_de& params, const char* key)
{
    static const Json_de null_value;
    if (!params.is_object()) return null_value;
    const auto it = params.find(key);
    return it == params.end() ? null_value : *it;
}

static bool isFiniteNum (const Json_de& v)
{
    return v.is_number() && std::isfinite(v.get<double>());
}

static double reqNum (const std::string& gen, const Json_de& params,
                      const char* key)
{
    const Json_de& v = paramOrNull(params, key);
    if (!isFiniteNum(v))
        throw GeoError(gen + ": " + key + " must be a number");
    return v.get<double>();
}

static std::optional<double> optNum (const std::string& gen,
                                     const Json_de& params, const char* key)
{
    const Json_de& v = paramOrNull(params, key);
    if (v.is_null()) return std::nullopt;
    if (!isFiniteNum(v))
        throw GeoError(gen + ": " + key + " must be a number");
    return v.get<double>();
}

static bool isPos (const Json_de& v)
{
    return v.is_array() && v.size() == 2
        && isFiniteNum(v[0]) && isFiniteNum(v[1]);
}

static GeoLla reqPos (const std::string& gen, const Json_de& params,
                      const char* key)
{
    const Json_de& v = paramOrNull(params, key);
    if (!isPos(v))
        throw GeoError(gen + ": " + key + " must be a [lat, lng]");
    return {v[0].get<double>(), v[1].get<double>()};
}

static std::optional<GeoLla> optPos (const std::string& gen,
                                     const Json_de& params, const char* key)
{
    const Json_de& v = paramOrNull(params, key);
    if (v.is_null()) return std::nullopt;
    if (!isPos(v))
        throw GeoError(gen + ": " + key + " must be a [lat, lng]");
    return GeoLla{v[0].get<double>(), v[1].get<double>()};
}

static bool isPoly (const Json_de& v)
{
    if (!v.is_array() || v.empty()) return false;
    for (const auto& p : v) if (!isPos(p)) return false;
    return true;
}

static GeoPolygon toPoly (const Json_de& v)
{
    GeoPolygon out;
    out.reserve(v.size());
    for (const auto& p : v)
        out.push_back({p[0].get<double>(), p[1].get<double>()});
    return out;
}

static GeoPolygon reqPoly (const std::string& gen, const Json_de& params,
                           const char* key)
{
    const Json_de& v = paramOrNull(params, key);
    if (!isPoly(v) || v.size() < 3)
        throw GeoError(gen + ": " + key +
                       " must be a polygon of >= 3 [lat, lng] points");
    return toPoly(v);
}

static std::optional<GeoPolygon> optPoly (const std::string& gen,
                                          const Json_de& params,
                                          const char* key)
{
    const Json_de& v = paramOrNull(params, key);
    if (v.is_null()) return std::nullopt;
    if (!isPoly(v) || v.size() < 3)
        throw GeoError(gen + ": " + key +
                       " must be a polygon of >= 3 [lat, lng] points");
    return toPoly(v);
}

static std::vector<double> numList (const std::string& gen,
                                    const Json_de& params, const char* key)
{
    const Json_de& v = paramOrNull(params, key);
    if (v.is_null()) return {};
    if (!v.is_array())
        throw GeoError(gen + ": " + key + " must be a list of numbers");
    std::vector<double> out;
    out.reserve(v.size());
    for (const auto& n : v)
    {
        if (!isFiniteNum(n))
            throw GeoError(gen + ": " + key + " must be a list of numbers");
        out.push_back(n.get<double>());
    }
    return out;
}

static std::string reqStr (const std::string& gen, const Json_de& params,
                           const char* key)
{
    const Json_de& v = paramOrNull(params, key);
    if (!v.is_string())
        throw GeoError(gen + ": " + key + " must be a string");
    return v.get<std::string>();
}

static Json_de emptyResult ()
{
    return Json_de{
        {"items",    Json_de::array()},
        {"sectors",  Json_de::array()},
        {"value",    Json_de(nullptr)},
        {"method",   Json_de(nullptr)},
        {"note",     Json_de(nullptr)},
        {"warnings", Json_de::array()},
    };
}

/// max pairwise distance of an ENU ring (region size limit)
static double spanM (const GeoXyList& pts)
{
    double span = 0;
    for (size_t i = 0; i < pts.size(); ++i)
        for (size_t j = i + 1; j < pts.size(); ++j)
        {
            const double d = std::hypot(pts[i][0] - pts[j][0],
                                        pts[i][1] - pts[j][1]);
            if (d > span) span = d;
        }
    return span;
}

static double normHeading (const double deg)
{
    return std::fmod(std::fmod(deg, 360.0) + 360.0, 360.0);
}

static bool isInteger (const double v)
{
    return std::isfinite(v) && std::floor(v) == v;
}

static Json_de llaJson (const GeoLla& p)
{
    return Json_de::array({p[0], p[1]});
}


/* ------------------------------------------------------------------ *
 *  lawnmower                                                          *
 * ------------------------------------------------------------------ */

struct GeoLane
{
    /// geometric id: k-th lane counted from the reference-edge side
    int    id = 0;
    /// lane line offset (v coordinate of the lane)
    double v = 0;
    /// clip interval along the lane, u_min..u_max
    double u1 = 0;
    double u2 = 0;
};

static Json_de genLawnmower (const Json_de& params)
{
    const std::string G = "lawnmower";
    const GeoPolygon area = reqPoly(G, params, "area");
    const double spacing = reqNum(G, params, "spacing");
    const double alt = reqNum(G, params, "alt");
    const std::optional<GeoLla> from = optPos(G, params, "from");
    const std::optional<double> heading = optNum(G, params, "heading");
    const double accept = optNum(G, params, "accept").value_or(GEO_DEFAULT_ACCEPT_M);
    const std::vector<double> skip = numList(G, params, "skip_lanes");

    if (!geoIsConvex(area))
        throw GeoError("lawnmower: area must be a convex polygon");
    if (!(spacing >= GEO_MIN_SPACING_M))
        throw GeoError("lawnmower: spacing must be >= 2");
    if (!(accept > 0))
        throw GeoError("lawnmower: accept must be > 0");
    const GeoPolyEnu pe = geoPolyToEnu(area);
    if (spanM(pe.pts) > GEO_MAX_REGION_M)
        throw GeoError("lawnmower: region larger than 20 km");

    const GeoEdgeInfo edge = geoLongestEdge(pe.pts);
    const double heading_deg =
        heading.has_value() ? normHeading(*heading) : edge.dir_deg;
    const GeoUvFrame frame = geoRotateToUv(pe.pts, heading_deg);
    const GeoXyList& uv = frame.uv;
    const double ref_v = edge.mid[0] * frame.v_hat[0]
                       + edge.mid[1] * frame.v_hat[1];

    double v_min = std::numeric_limits<double>::infinity();
    double v_max = -std::numeric_limits<double>::infinity();
    for (const auto& p : uv)
    {
        if (p[1] < v_min) v_min = p[1];
        if (p[1] > v_max) v_max = p[1];
    }
    const double span = v_max - v_min;
    const int lane_count = std::max(1, (int) std::ceil(span / spacing - 1e-9));
    const double v0 = v_min + (span - (lane_count - 1) * spacing) / 2;
    const bool ids_from_low = ref_v <= (v_min + v_max) / 2;

    std::vector<GeoLane> lanes;
    Json_de warnings = Json_de::array();
    for (int j = 0; j < lane_count; ++j)
    {
        const double v = v0 + j * spacing;
        const int id = ids_from_low ? j : lane_count - 1 - j;
        const std::vector<GeoXy> intervals = geoLaneIntervals(uv, v);
        if (intervals.empty()) continue;
        const double u1 = intervals[0][0];
        const double u2 = intervals[0][1];
        if (u2 - u1 < 2 * accept)
        {
            warnings.push_back("lane" + std::to_string(id) +
                               " dropped: shorter than 2*accept");
            continue;
        }
        lanes.push_back({id, v, u1, u2});
    }

    // lanes are v-ascending; geometric ids are fixed before skip_lanes
    std::vector<GeoLane> fly_lanes;
    for (const auto& l : lanes)
        if (std::find(skip.begin(), skip.end(), (double) l.id) == skip.end())
            fly_lanes.push_back(l);
    Json_de res = emptyResult();
    res["warnings"] = warnings;
    if (fly_lanes.empty()) return res;

    // 4 start options: bit1 = start on the high-v side, bit0 = first lane
    // flown from its u-max ('b') end. Closest to `from` wins, ties -> lowest.
    const bool has_from = from.has_value();
    const GeoXy from_xy = has_from ? pe.proj.toEnu(*from) : GeoXy{0, 0};
    int best = 0;
    double best_d = std::numeric_limits<double>::infinity();
    for (int opt = 0; opt < 4; ++opt)
    {
        const GeoLane& first_lane =
            (opt & 2) != 0 ? fly_lanes.back() : fly_lanes.front();
        const double start_u = (opt & 1) != 0 ? first_lane.u2 : first_lane.u1;
        const GeoXy start_xy =
            geoUvToEnu({start_u, first_lane.v}, frame.u_hat, frame.v_hat);
        const double d = !has_from ? 0
            : std::hypot(start_xy[0] - from_xy[0], start_xy[1] - from_xy[1]);
        if (d < best_d)
        {
            best_d = d;
            best = opt;
        }
    }
    if ((best & 2) != 0) std::reverse(fly_lanes.begin(), fly_lanes.end());
    bool a_first = (best & 1) == 0;

    const auto uv_to_lla = [&] (const double u, const double v)
    { return pe.proj.toLla(geoUvToEnu({u, v}, frame.u_hat, frame.v_hat)); };
    const auto lane_end = [&] (const GeoLane& lane, const char* end)
    {
        return Json_de{
            {"k",   "wp"},
            {"pos", llaJson(uv_to_lla(end[0] == 'a' ? lane.u1 : lane.u2,
                                      lane.v))},
            {"alt", geoRoundM(alt)},
            {"p",   Json_de{{"accept", geoRoundM(accept)}}},
            {"tag", "lane" + std::to_string(lane.id) + "_" + end},
        };
    };
    for (const auto& lane : fly_lanes)
    {
        res["items"].push_back(lane_end(lane, a_first ? "a" : "b"));
        res["items"].push_back(lane_end(lane, a_first ? "b" : "a"));
        a_first = !a_first;
    }
    if (res["items"].size() > (size_t) GEO_MAX_ITEMS)
        throw GeoError("lawnmower: more than 400 items");
    return res;
}


/* ------------------------------------------------------------------ *
 *  expanding_square                                                   *
 * ------------------------------------------------------------------ */

static Json_de genExpandingSquare (const Json_de& params)
{
    const std::string G = "expanding_square";
    const GeoLla center = reqPos(G, params, "center");
    const double step = reqNum(G, params, "step");
    const double max_r = reqNum(G, params, "max_r");
    const double alt = reqNum(G, params, "alt");
    const double heading = reqNum(G, params, "heading");

    if (!(step > 0)) throw GeoError("expanding_square: step must be > 0");
    if (!(max_r >= 0)) throw GeoError("expanding_square: max_r must be >= 0");

    const GeoProjection proj = geoProject(center);
    const double h0 = normHeading(heading);
    Json_de res = emptyResult();
    double x = 0;
    double y = 0;
    // legs 1,1,2,2,3,3.. x step, turning +90 deg each leg; the waypoint that
    // first exceeds max_r is emitted, then the pattern stops
    for (int i = 0;; ++i)
    {
        const double len = (i / 2 + 1) * step;
        const double dir = (h0 + 90 * (i % 4)) * DEG;
        x += len * std::sin(dir);
        y += len * std::cos(dir);
        const double r = std::hypot(x, y);
        res["items"].push_back(Json_de{
            {"k",   "wp"},
            {"pos", llaJson(proj.toLla({x, y}))},
            {"alt", geoRoundM(alt)},
            {"tag", "leg" + std::to_string(i + 1)},
        });
        if (r > max_r) break;
        if (res["items"].size() >= (size_t) GEO_MAX_ITEMS)
            throw GeoError("expanding_square: more than 400 items");
    }
    return res;
}


/* ------------------------------------------------------------------ *
 *  orbit / transit / deliver                                          *
 * ------------------------------------------------------------------ */

static Json_de genOrbit (const Json_de& params)
{
    const std::string G = "orbit";
    const GeoLla center = reqPos(G, params, "center");
    const double r = reqNum(G, params, "r");
    const double turns = reqNum(G, params, "turns");
    const double alt = reqNum(G, params, "alt");

    if (!(r > 0)) throw GeoError("orbit: r must be > 0");
    if (!isInteger(turns) || turns < 1 || turns > 20)
        throw GeoError("orbit: turns must be an integer in 1..20");

    Json_de res = emptyResult();
    const GeoProjection proj = geoProject(center);
    // entry = the point on the circle due north of the centre (no `from`
    // param, so the entry point is fixed geometrically)
    res["items"] = Json_de::array({
        Json_de{{"k", "wp"}, {"pos", llaJson(proj.toLla({0, r}))},
                {"alt", geoRoundM(alt)}, {"tag", "entry"}},
        Json_de{{"k", "loiter_turns"}, {"pos", llaJson(center)},
                {"alt", geoRoundM(alt)},
                {"p", Json_de{{"turns", turns}, {"radius", geoRoundM(r)}}},
                {"tag", "orbit"}},
    });
    return res;
}

static Json_de transitItems (const GeoLla& to, const double alt)
{
    return Json_de::array({
        Json_de{{"k", "wp"}, {"pos", "here"},
                {"alt", geoRoundM(alt)}, {"tag", "climb_first"}},
        Json_de{{"k", "wp"}, {"pos", llaJson(to)},
                {"alt", geoRoundM(alt)}, {"tag", "dest"}},
    });
}

static Json_de genTransit (const Json_de& params)
{
    const GeoLla to = reqPos("transit", params, "to");
    const double alt = reqNum("transit", params, "alt");
    Json_de res = emptyResult();
    res["items"] = transitItems(to, alt);
    return res;
}

static Json_de genDeliver (const Json_de& params)
{
    const std::string G = "deliver";
    const GeoLla to = reqPos(G, params, "to");
    const double transit_alt = reqNum(G, params, "transit_alt");
    const double drop_alt = reqNum(G, params, "drop_alt");
    const double hover_s = reqNum(G, params, "hover_s");

    Json_de res = emptyResult();
    res["items"] = transitItems(to, transit_alt);
    res["items"].push_back(Json_de{{"k", "wp"}, {"pos", llaJson(to)},
                                   {"alt", geoRoundM(drop_alt)},
                                   {"tag", "drop"}});
    res["items"].push_back(Json_de{{"k", "loiter_time"}, {"pos", llaJson(to)},
                                   {"alt", geoRoundM(drop_alt)},
                                   {"p", Json_de{{"time", geoRoundM(hover_s)}}},
                                   {"tag", "drop_hold"}});
    res["items"].push_back(Json_de{{"k", "wp"}, {"pos", llaJson(to)},
                                   {"alt", geoRoundM(transit_alt)},
                                   {"tag", "climb"}});
    return res;
}


/* ------------------------------------------------------------------ *
 *  sector_split                                                       *
 * ------------------------------------------------------------------ */

static std::array<double, 2> uvBounds (const GeoXyList& poly_uv, const int axis)
{
    const size_t ax = (size_t) axis;
    double lo = std::numeric_limits<double>::infinity();
    double hi = -std::numeric_limits<double>::infinity();
    for (const auto& p : poly_uv)
    {
        if (p[ax] < lo) lo = p[ax];
        if (p[ax] > hi) hi = p[ax];
    }
    return {lo, hi};
}

/// bands-1 cut offsets splitting a UV ring into `bands` bands of equal
/// area along `axis`. Each cut is found by an independent fixed
/// 40-iteration binary search on [lo, hi] for area(axis <= cut) =
/// i*total/bands - no early exit, so both twins walk the identical
/// search path.
static std::vector<double> equalAreaCuts (const GeoXyList& poly_uv,
                                        const int axis, const int bands)
{
    const double total = geoAreaM2Xy(poly_uv);
    const std::array<double, 2> bounds = uvBounds(poly_uv, axis);
    const double lo0 = bounds[0];
    const double hi0 = bounds[1];
    std::vector<double> cuts;
    for (int i = 1; i < bands; ++i)
    {
        const double target = (total * i) / bands;
        double lo = lo0;
        double hi = hi0;
        for (int it = 0; it < GEO_STRIP_ITERATIONS; ++it)
        {
            const double mid = (lo + hi) / 2;
            const double a =
                geoAreaM2Xy(geoClipHalfPlaneUv(poly_uv, axis, mid, true));
            if (a < target)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }
        cuts.push_back((lo + hi) / 2);
    }
    return cuts;
}

/// split a UV ring into bands between the sorted cuts on `axis`
static std::vector<GeoXyList> bandsUv (const GeoXyList& poly_uv, const int axis,
                                       const std::vector<double>& cuts)
{
    std::vector<GeoXyList> out;
    for (size_t i = 0; i <= cuts.size(); ++i)
    {
        GeoXyList band = poly_uv;
        if (i < cuts.size())
            band = geoClipHalfPlaneUv(band, axis, cuts[i], true);
        if (i > 0)
            band = geoClipHalfPlaneUv(band, axis, cuts[i - 1], false);
        out.push_back(band);
    }
    return out;
}

struct GeoSectorUv
{
    GeoXyList poly_uv;
    double    c_u = 0;
    double    c_v = 0;
    /// band index along the split axis (v-ascending by construction)
    int       o1 = 0;
    /// cell index inside its band (u-ascending; 0 for strips)
    int       o2 = 0;
};

static Json_de genSectorSplit (const Json_de& params)
{
    const std::string G = "sector_split";
    const GeoPolygon region = reqPoly(G, params, "region");
    const double k_num = reqNum(G, params, "k");
    const std::string method = reqStr(G, params, "method");
    const std::optional<GeoPolygon> clip = optPoly(G, params, "clip");

    if (!geoIsConvex(region))
        throw GeoError("sector_split: region must be a convex polygon");
    if (method != "strips" && method != "grid")
        throw GeoError("sector_split: method must be 'strips' or 'grid'");
    if (!isInteger(k_num) || k_num < 1 || k_num > GEO_MAX_ITEMS)
        throw GeoError("sector_split: k must be an integer in 1..400");
    const int k = (int) k_num;
    const GeoPolyEnu pe = geoPolyToEnu(region);
    if (spanM(pe.pts) > GEO_MAX_REGION_M)
        throw GeoError("sector_split: region larger than 20 km");

    GeoXyList poly = pe.pts;
    if (clip.has_value())
    {
        if (!geoIsConvex(*clip))
            throw GeoError("sector_split: clip must be a convex polygon");
        GeoXyList clip_xy;
        clip_xy.reserve(clip->size());
        for (const auto& p : *clip) clip_xy.push_back(pe.proj.toEnu(p));
        poly = geoClipXy(pe.pts, clip_xy);
        if (poly.size() < 3)
            throw GeoError("sector_split: empty region/clip intersection");
    }
    if (!(geoAreaM2Xy(poly) > 0))
        throw GeoError("sector_split: region has zero area");

    // the split frame: u along the longest edge, v across it
    const GeoEdgeInfo edge = geoLongestEdge(poly);
    const GeoUvFrame frame = geoRotateToUv(poly, edge.dir_deg);
    const GeoXyList& uv = frame.uv;

    std::string method_eff = method;
    Json_de note = Json_de(nullptr);
    int rows = 1;
    int cols = k;
    if (method == "grid" && k > 1)
    {
        rows = (int) std::floor(std::sqrt((double) k));
        while (rows > 1 && k % rows != 0) --rows;
        cols = k / rows;
        if (rows == 1)
        {
            method_eff = "strips";
            note = "k is prime -> strips";
        }
    }

    std::vector<GeoSectorUv> cells_uv;
    if (method_eff == "strips")
    {
        int row = 0;
        for (const auto& band : bandsUv(uv, 1, equalAreaCuts(uv, 1, k)))
        {
            const GeoXy c = geoCentroidXy(band);
            cells_uv.push_back({band, c[0], c[1], row, 0});
            ++row;
        }
    }
    else
    {
        int row = 0;
        for (const auto& band : bandsUv(uv, 1, equalAreaCuts(uv, 1, rows)))
        {
            int col = 0;
            for (const auto& cell : bandsUv(band, 0, equalAreaCuts(band, 0, cols)))
            {
                const GeoXy c = geoCentroidXy(cell);
                cells_uv.push_back({cell, c[0], c[1], row, col});
                ++col;
            }
            ++row;
        }
    }

    // sectors ordered by the centroid projected on the split axis (v)
    // ascending: band v-ranges are disjoint and ascending by construction,
    // so (o1, o2) is that order without float-tie fragility in grid rows
    std::sort(cells_uv.begin(), cells_uv.end(),
              [] (const GeoSectorUv& a, const GeoSectorUv& b)
              { return a.o1 != b.o1 ? a.o1 < b.o1 : a.o2 < b.o2; });

    Json_de res = emptyResult();
    res["method"] = method_eff;
    res["note"] = note;
    const auto uv_to_lla = [&] (const GeoXy& p)
    { return llaJson(pe.proj.toLla(geoUvToEnu(p, frame.u_hat, frame.v_hat))); };
    int index = 0;
    for (const auto& cell : cells_uv)
    {
        Json_de poly_json = Json_de::array();
        for (const auto& p : cell.poly_uv) poly_json.push_back(uv_to_lla(p));
        res["sectors"].push_back(Json_de{
            {"index",    index},
            {"area_m2",  geoRoundM(geoAreaM2Xy(cell.poly_uv))},
            {"centroid", uv_to_lla({cell.c_u, cell.c_v})},
            {"poly",     poly_json},
        });
        ++index;
    }
    return res;
}


/* ------------------------------------------------------------------ *
 *  dispatch                                                           *
 * ------------------------------------------------------------------ */

static Json_de generateImpl (const std::string& type, const Json_de& params)
{
    if (type == "lawnmower")        return genLawnmower(params);
    if (type == "expanding_square") return genExpandingSquare(params);
    if (type == "orbit")            return genOrbit(params);
    if (type == "transit")          return genTransit(params);
    if (type == "deliver")          return genDeliver(params);
    if (type == "sector_split")     return genSectorSplit(params);
    if (type == "footprint_spacing")
    {
        Json_de res = emptyResult();
        res["value"] = geoFootprintSpacing(
            reqNum("footprint_spacing", params, "alt"),
            reqNum("footprint_spacing", params, "hfov_deg"),
            reqNum("footprint_spacing", params, "overlap"));
        return res;
    }
    throw GeoError("unknown generator '" + type + "'");
}

GeoGenResult geo::geoGenerate (const std::string& type,
                               const Json_de& params) noexcept
{
    GeoGenResult out;
    try
    {
        out.result = generateImpl(type, params);
        out.ok = true;
    }
    catch (const GeoError& e)
    {
        out.error = e.what();
    }
    catch (...)
    {
        out.error = "internal error";
    }
    return out;
}
