#include <cmath>
#include <map>
#include <vector>

#include "de_expr_geo.hpp"
#include "../geo/geo_core.hpp"

using namespace de::expr;
namespace geo = de::mission_supervisor::geo;

/// P4B-03: the geo builtins call the mission geo core
/// (src/de_mission_supervisor/geo/). A `geo` argument is a [lat,lng] or
/// [lat,lng,alt] array of finite numbers; a polygon is an array of geo -
/// anything else is a `type` error. `domain` covers out-of-range numbers
/// (footprint_spacing overlap), same rule as sqrt/clamp.

static ExprResult geoFail (const ExprError code, const size_t pos)
{
    ExprResult r;
    r.error = exprErrorName(code);
    r.path = "src:" + std::to_string(pos);
    return r;
}

static ExprResult geoOk (const Json_de& v)
{
    ExprResult r;
    r.ok = true;
    r.value = v;
    return r;
}

static bool argPos (const Json_de& v, geo::GeoLla& out)
{
    if (!v.is_array()) return false;
    if (v.size() != 2 && v.size() != 3) return false;
    for (const auto& e : v)
        if (!e.is_number() || !std::isfinite(e.get<double>())) return false;
    out = {v[0].get<double>(), v[1].get<double>()};
    return true;
}

static bool argPoly (const Json_de& v, geo::GeoPolygon& out)
{
    if (!v.is_array()) return false;
    out.clear();
    for (const auto& e : v)
    {
        geo::GeoLla p;
        if (!argPos(e, p)) return false;
        out.push_back(p);
    }
    return true;
}

static bool argNum (const Json_de& v, double& out)
{
    if (!v.is_number()) return false;
    const double d = v.get<double>();
    if (!std::isfinite(d)) return false;
    out = d;
    return true;
}

static Json_de llaJson (const geo::GeoLla& p)
{
    return Json_de::array({p[0], p[1]});
}

static Json_de polyJson (const geo::GeoPolygon& poly)
{
    Json_de out = Json_de::array();
    for (const auto& p : poly) out.push_back(llaJson(p));
    return out;
}

static ExprResult geoDistCall (const std::vector<Json_de>& args, size_t pos)
{
    geo::GeoLla a, b;
    if (!argPos(args[0], a) || !argPos(args[1], b))
        return geoFail(ExprError::Type, pos);
    return geoOk(geo::geoDist(a, b));
}

static ExprResult geoBearingCall (const std::vector<Json_de>& args, size_t pos)
{
    geo::GeoLla a, b;
    if (!argPos(args[0], a) || !argPos(args[1], b))
        return geoFail(ExprError::Type, pos);
    return geoOk(geo::geoBearing(a, b));
}

static ExprResult geoOffsetCall (const std::vector<Json_de>& args, size_t pos)
{
    geo::GeoLla p;
    double brg, d;
    if (!argPos(args[0], p) || !argNum(args[1], brg) || !argNum(args[2], d))
        return geoFail(ExprError::Type, pos);
    return geoOk(llaJson(geo::geoOffset(p, brg, d)));
}

static ExprResult geoSquareAroundCall (const std::vector<Json_de>& args, size_t pos)
{
    geo::GeoLla p;
    double side;
    if (!argPos(args[0], p) || !argNum(args[1], side))
        return geoFail(ExprError::Type, pos);
    return geoOk(polyJson(geo::geoSquareAround(p, side)));
}

static ExprResult geoCirclePolyCall (const std::vector<Json_de>& args, size_t pos)
{
    geo::GeoLla p;
    double r, n;
    if (!argPos(args[0], p) || !argNum(args[1], r) || !argNum(args[2], n))
        return geoFail(ExprError::Type, pos);
    return geoOk(polyJson(geo::geoCirclePoly(p, r, n)));
}

static ExprResult geoAreaM2Call (const std::vector<Json_de>& args, size_t pos)
{
    geo::GeoPolygon poly;
    if (!argPoly(args[0], poly))
        return geoFail(ExprError::Type, pos);
    return geoOk(geo::geoAreaM2(poly));
}

static ExprResult geoCentroidCall (const std::vector<Json_de>& args, size_t pos)
{
    geo::GeoPolygon poly;
    if (!argPoly(args[0], poly))
        return geoFail(ExprError::Type, pos);
    return geoOk(llaJson(geo::geoCentroid(poly)));
}

static ExprResult geoContainsCall (const std::vector<Json_de>& args, size_t pos)
{
    geo::GeoPolygon poly;
    geo::GeoLla p;
    if (!argPoly(args[0], poly) || !argPos(args[1], p))
        return geoFail(ExprError::Type, pos);
    return geoOk(geo::geoContains(poly, p));
}

static ExprResult geoFootprintSpacingCall (const std::vector<Json_de>& args, size_t pos)
{
    double alt, hfov, overlap;
    if (!argNum(args[0], alt) || !argNum(args[1], hfov) || !argNum(args[2], overlap))
        return geoFail(ExprError::Type, pos);
    if (!(overlap >= 0 && overlap <= 0.9))
        return geoFail(ExprError::Domain, pos);
    return geoOk(geo::geoFootprintSpacing(alt, hfov, overlap));
}

bool de::expr::geoBuiltinDef (const std::string& name, ExprBuiltinDef& def)
{
    static const std::map<std::string, ExprBuiltinDef> table = {
        {"dist",              {2, 2, &geoDistCall}},
        {"bearing",           {2, 2, &geoBearingCall}},
        {"offset",            {3, 3, &geoOffsetCall}},
        {"square_around",     {2, 2, &geoSquareAroundCall}},
        {"circle_poly",       {3, 3, &geoCirclePolyCall}},
        {"area_m2",           {1, 1, &geoAreaM2Call}},
        {"centroid",          {1, 1, &geoCentroidCall}},
        {"contains",          {2, 2, &geoContainsCall}},
        {"footprint_spacing", {3, 3, &geoFootprintSpacingCall}},
    };
    const auto it = table.find(name);
    if (it == table.end()) return false;
    def = it->second;
    return true;
}
