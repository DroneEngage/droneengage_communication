#include <algorithm>
#include <cmath>

#include "geo_core.hpp"

using namespace de::mission_supervisor::geo;
namespace geo = de::mission_supervisor::geo;

static const double DEG = M_PI / 180.0;

// JS Math.round ties toward +inf; std::round ties away from zero.
// floor(v + .5) matches Math.round for every input these outputs see
// (same pattern as wm_core.cpp's wmRound).
static double jsRound (const double v)
{
    return std::floor(v + 0.5);
}

double geo::geoRoundDeg (const double v)
{
    return jsRound(v * 1e7) / 1e7 + 0.0;
}

double geo::geoRoundM (const double v)
{
    return jsRound(v * 100.0) / 100.0 + 0.0;
}

/// longitude wrapped to (-180, 180]
static double wrapLng (const double lng)
{
    const double w = std::fmod(lng + 180.0, 360.0);
    return (w <= 0.0 ? w + 360.0 : w) - 180.0;
}


/* ------------------------------------------------------------------ *
 *  Local ENU projection                                               *
 * ------------------------------------------------------------------ */

GeoXy geo::GeoProjection::toEnu (const GeoLla& p) const
{
    return {
        GEO_EARTH_RADIUS_M * (p[1] - ref[1]) * DEG * cos_lat0,
        GEO_EARTH_RADIUS_M * (p[0] - ref[0]) * DEG
    };
}

GeoLla geo::GeoProjection::toLla (const GeoXy& xy) const
{
    return {
        geoRoundDeg(ref[0] + xy[1] / (GEO_EARTH_RADIUS_M * DEG)),
        geoRoundDeg(wrapLng(ref[1] + xy[0] / (GEO_EARTH_RADIUS_M * DEG * cos_lat0)))
    };
}

GeoProjection geo::geoProject (const GeoLla& ref)
{
    GeoProjection proj;
    proj.ref = ref;
    proj.cos_lat0 = std::cos(ref[0] * DEG);
    return proj;
}

GeoXy geo::geoToEnu (const GeoLla& p, const GeoLla& ref)
{
    const GeoXy xy = geoProject(ref).toEnu(p);
    return {geoRoundM(xy[0]), geoRoundM(xy[1])};
}

GeoLla geo::geoToLla (const double x, const double y, const GeoLla& ref)
{
    return geoProject(ref).toLla({x, y});
}


/* ------------------------------------------------------------------ *
 *  Spherical helpers                                                  *
 * ------------------------------------------------------------------ */

double geo::geoDist (const GeoLla& a, const GeoLla& b)
{
    const double lat1 = a[0] * DEG;
    const double lat2 = b[0] * DEG;
    const double d_lat = lat2 - lat1;
    const double d_lng = (b[1] - a[1]) * DEG;
    const double s = std::sin(d_lat / 2) * std::sin(d_lat / 2)
        + std::cos(lat1) * std::cos(lat2) * std::sin(d_lng / 2) * std::sin(d_lng / 2);
    return geoRoundM(2 * GEO_EARTH_RADIUS_M * std::asin(std::min(1.0, std::sqrt(s))));
}

double geo::geoBearing (const GeoLla& a, const GeoLla& b)
{
    const double lat1 = a[0] * DEG;
    const double lat2 = b[0] * DEG;
    const double d_lng = (b[1] - a[1]) * DEG;
    const double y = std::sin(d_lng) * std::cos(lat2);
    const double x = std::cos(lat1) * std::sin(lat2)
        - std::sin(lat1) * std::cos(lat2) * std::cos(d_lng);
    return geoRoundDeg(std::fmod(std::atan2(y, x) / DEG + 360.0, 360.0));
}

GeoLla geo::geoOffset (const GeoLla& p, const double brg_deg, const double d)
{
    const double delta = d / GEO_EARTH_RADIUS_M;
    const double theta = brg_deg * DEG;
    const double lat1 = p[0] * DEG;
    const double lng1 = p[1] * DEG;
    const double lat2 = std::asin(std::sin(lat1) * std::cos(delta)
        + std::cos(lat1) * std::sin(delta) * std::cos(theta));
    const double lng2 = lng1 + std::atan2(
        std::sin(theta) * std::sin(delta) * std::cos(lat1),
        std::cos(delta) - std::sin(lat1) * std::sin(lat2));
    return {geoRoundDeg(lat2 / DEG), geoRoundDeg(wrapLng(lng2 / DEG))};
}


/* ------------------------------------------------------------------ *
 *  Polygon helpers (convex only in Phase 4B - callers validate)       *
 * ------------------------------------------------------------------ */

/// projection anchor for a ring: the plain lat/lng mean of its vertices
static GeoLla ringOrigin (const GeoPolygon& poly)
{
    double lat = 0;
    double lng = 0;
    for (const auto& p : poly) { lat += p[0]; lng += p[1]; }
    return {lat / poly.size(), lng / poly.size()};
}

GeoPolyEnu geo::geoPolyToEnu (const GeoPolygon& poly)
{
    GeoPolyEnu out;
    out.proj = geoProject(ringOrigin(poly));
    out.pts.reserve(poly.size());
    for (const auto& p : poly) out.pts.push_back(out.proj.toEnu(p));
    return out;
}

double geo::geoSignedAreaXy (const GeoXyList& pts)
{
    double s = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const GeoXy& a = pts[i];
        const GeoXy& b = pts[(i + 1) % pts.size()];
        s += a[0] * b[1] - b[0] * a[1];
    }
    return s / 2;
}

double geo::geoAreaM2Xy (const GeoXyList& pts)
{
    return std::fabs(geoSignedAreaXy(pts));
}

double geo::geoAreaM2 (const GeoPolygon& poly)
{
    if (poly.size() < 3) return 0;
    return geoRoundM(geoAreaM2Xy(geoPolyToEnu(poly).pts));
}

GeoXy geo::geoCentroidXy (const GeoXyList& pts)
{
    double cross = 0;
    double cx = 0;
    double cy = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const GeoXy& a = pts[i];
        const GeoXy& b = pts[(i + 1) % pts.size()];
        const double cr = a[0] * b[1] - b[0] * a[1];
        cross += cr;
        cx += (a[0] + b[0]) * cr;
        cy += (a[1] + b[1]) * cr;
    }
    if (std::fabs(cross) < 1e-9)
    {
        double mx = 0;
        double my = 0;
        for (const auto& p : pts) { mx += p[0]; my += p[1]; }
        return {mx / pts.size(), my / pts.size()};
    }
    return {cx / (3 * cross), cy / (3 * cross)};
}

GeoLla geo::geoCentroid (const GeoPolygon& poly)
{
    if (poly.empty()) return {0, 0};
    const GeoPolyEnu pe = geoPolyToEnu(poly);
    return pe.proj.toLla(geoCentroidXy(pe.pts));
}

bool geo::geoContainsXy (const GeoXyList& pts, const GeoXy& p)
{
    if (pts.size() < 3) return false;
    const double orient = geoSignedAreaXy(pts) >= 0 ? 1 : -1;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const GeoXy& a = pts[i];
        const GeoXy& b = pts[(i + 1) % pts.size()];
        const double c = (b[0] - a[0]) * (p[1] - a[1])
            - (b[1] - a[1]) * (p[0] - a[0]);
        if (c * orient < 0) return false;
    }
    return true;
}

bool geo::geoContains (const GeoPolygon& poly, const GeoLla& p)
{
    const GeoPolyEnu pe = geoPolyToEnu(poly);
    return geoContainsXy(pe.pts, pe.proj.toEnu(p));
}

/// edge cross product of clip edge a -> b at point p (oriented)
static double edgeCross (const GeoXy& a, const GeoXy& b, const GeoXy& p)
{
    return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
}

GeoXyList geo::geoClipXy (const GeoXyList& subject, const GeoXyList& clip)
{
    const double orient = geoSignedAreaXy(clip) >= 0 ? 1 : -1;
    const auto inside = [&orient] (const GeoXy& p, const GeoXy& a, const GeoXy& b)
    { return edgeCross(a, b, p) * orient >= 0; };
    GeoXyList out = subject;
    for (size_t i = 0; i < clip.size(); ++i)
    {
        const GeoXy& a = clip[i];
        const GeoXy& b = clip[(i + 1) % clip.size()];
        const GeoXyList inp = out;
        out.clear();
        if (inp.empty()) break;
        GeoXy s = inp.back();
        for (const auto& e : inp)
        {
            const bool e_in = inside(e, a, b);
            const bool s_in = inside(s, a, b);
            if (e_in)
            {
                if (!s_in)
                {
                    const double cs = edgeCross(a, b, s);
                    const double ce = edgeCross(a, b, e);
                    const double t = cs / (cs - ce);
                    out.push_back({s[0] + (e[0] - s[0]) * t,
                                   s[1] + (e[1] - s[1]) * t});
                }
                out.push_back(e);
            }
            else if (s_in)
            {
                const double cs = edgeCross(a, b, s);
                const double ce = edgeCross(a, b, e);
                const double t = cs / (cs - ce);
                out.push_back({s[0] + (e[0] - s[0]) * t,
                               s[1] + (e[1] - s[1]) * t});
            }
            s = e;
        }
    }
    return out;
}

GeoPolygon geo::geoClipConvex (const GeoPolygon& subject, const GeoPolygon& clip)
{
    const GeoProjection proj = geoProject(ringOrigin(subject));
    GeoXyList sub;
    GeoXyList cl;
    sub.reserve(subject.size());
    cl.reserve(clip.size());
    for (const auto& p : subject) sub.push_back(proj.toEnu(p));
    for (const auto& p : clip)    cl.push_back(proj.toEnu(p));
    const GeoXyList clipped = geoClipXy(sub, cl);
    GeoPolygon out;
    out.reserve(clipped.size());
    for (const auto& p : clipped) out.push_back(proj.toLla(p));
    return out;
}

bool geo::geoIsConvexXy (const GeoXyList& pts)
{
    if (pts.size() < 3) return false;
    int sign = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const GeoXy& a = pts[i];
        const GeoXy& b = pts[(i + 1) % pts.size()];
        const GeoXy& c = pts[(i + 2) % pts.size()];
        const double cr = (b[0] - a[0]) * (c[1] - b[1])
            - (b[1] - a[1]) * (c[0] - b[0]);
        if (cr != 0)
        {
            if (sign == 0)
            {
                sign = cr > 0 ? 1 : -1;
            }
            else if ((cr > 0 ? 1 : -1) != sign)
            {
                return false;
            }
        }
    }
    return sign != 0;
}

bool geo::geoIsConvex (const GeoPolygon& poly)
{
    return poly.size() >= 3 && geoIsConvexXy(geoPolyToEnu(poly).pts);
}


/* ------------------------------------------------------------------ *
 *  Lane / sector geometry                                            *
 * ------------------------------------------------------------------ */

GeoEdgeInfo geo::geoLongestEdge (const GeoXyList& pts)
{
    GeoEdgeInfo edge;
    double dx = 0;
    double dy = 1;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const GeoXy& a = pts[i];
        const GeoXy& b = pts[(i + 1) % pts.size()];
        const double ex = b[0] - a[0];
        const double ey = b[1] - a[1];
        const double len = std::hypot(ex, ey);
        if (len > edge.len_m)
        {
            edge.len_m = len;
            edge.index = (int) i;
            dx = ex;
            dy = ey;
            edge.mid = {(a[0] + b[0]) / 2, (a[1] + b[1]) / 2};
        }
    }
    edge.dir_deg = std::fmod(
        std::fmod(std::atan2(dx, dy) / DEG, 180.0) + 180.0, 180.0);
    return edge;
}

GeoUvFrame geo::geoRotateToUv (const GeoXyList& pts, const double heading_deg)
{
    const double th = heading_deg * DEG;
    GeoUvFrame frame;
    frame.u_hat = {std::sin(th), std::cos(th)};
    frame.v_hat = {std::cos(th), -std::sin(th)};
    frame.uv.reserve(pts.size());
    for (const auto& p : pts)
        frame.uv.push_back({p[0] * frame.u_hat[0] + p[1] * frame.u_hat[1],
                            p[0] * frame.v_hat[0] + p[1] * frame.v_hat[1]});
    return frame;
}

GeoXy geo::geoUvToEnu (const GeoXy& uv, const GeoXy& u_hat, const GeoXy& v_hat)
{
    return {uv[0] * u_hat[0] + uv[1] * v_hat[0],
            uv[0] * u_hat[1] + uv[1] * v_hat[1]};
}

std::vector<GeoXy> geo::geoLaneIntervals (const GeoXyList& poly_uv, const double lane_v)
{
    std::vector<double> cross;
    for (size_t i = 0; i < poly_uv.size(); ++i)
    {
        const GeoXy& a = poly_uv[i];
        const GeoXy& b = poly_uv[(i + 1) % poly_uv.size()];
        if ((a[1] <= lane_v && lane_v < b[1]) || (b[1] <= lane_v && lane_v < a[1]))
            cross.push_back(a[0] + (lane_v - a[1]) * (b[0] - a[0]) / (b[1] - a[1]));
    }
    std::sort(cross.begin(), cross.end());
    std::vector<GeoXy> out;
    for (size_t i = 0; i + 1 < cross.size(); i += 2)
        out.push_back({cross[i], cross[i + 1]});
    return out;
}

GeoXyList geo::geoClipHalfPlaneUv (const GeoXyList& poly_uv, const int axis,
                                   const double cut, const bool keep_below)
{
    const size_t ax = (size_t) axis;
    const auto inside = [ax, cut, keep_below] (const GeoXy& p)
    { return keep_below ? p[ax] <= cut : p[ax] >= cut; };
    GeoXyList out;
    if (poly_uv.empty()) return out;
    GeoXy s = poly_uv.back();
    for (const auto& e : poly_uv)
    {
        const bool e_in = inside(e);
        const bool s_in = inside(s);
        if (e_in)
        {
            if (!s_in)
            {
                const double t = (cut - s[ax]) / (e[ax] - s[ax]);
                out.push_back({s[0] + (e[0] - s[0]) * t,
                               s[1] + (e[1] - s[1]) * t});
            }
            out.push_back(e);
        }
        else if (s_in)
        {
            const double t = (cut - s[ax]) / (e[ax] - s[ax]);
            out.push_back({s[0] + (e[0] - s[0]) * t,
                           s[1] + (e[1] - s[1]) * t});
        }
        s = e;
    }
    return out;
}


/* ------------------------------------------------------------------ *
 *  Shape builders + camera footprint                                  *
 * ------------------------------------------------------------------ */

GeoPolygon geo::geoSquareAround (const GeoLla& p, const double side_m)
{
    const GeoProjection proj = geoProject(p);
    const double h = side_m / 2;
    const GeoXyList ring {{-h, -h}, {h, -h}, {h, h}, {-h, h}};
    GeoPolygon out;
    out.reserve(4);
    for (const auto& xy : ring) out.push_back(proj.toLla(xy));
    return out;
}

GeoPolygon geo::geoCirclePoly (const GeoLla& p, const double r_m, const double n)
{
    const GeoProjection proj = geoProject(p);
    GeoPolygon out;
    for (int i = 0; i < n; ++i)
    {
        const double a = (2 * M_PI * i) / n;
        out.push_back(proj.toLla({r_m * std::sin(a), r_m * std::cos(a)}));
    }
    return out;
}

double geo::geoFootprintSpacing (const double alt_m, const double hfov_deg,
                                 const double overlap)
{
    if (!(overlap >= 0 && overlap <= 0.9))
        throw GeoError("footprint_spacing: overlap must be in [0, 0.9]");
    return geoRoundM(2 * alt_m * std::tan((hfov_deg * DEG) / 2) * (1 - overlap));
}
