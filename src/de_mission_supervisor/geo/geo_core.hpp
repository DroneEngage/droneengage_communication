#ifndef GEO_CORE_H_
#define GEO_CORE_H_

/**
 * @file geo_core.hpp
 * @brief TASK-P4B-03 — geo core: local ENU projection, spherical helpers
 * and convex-polygon utilities shared by every Phase 4B generator and by
 * the P4B-02 expression language geo built-ins (de_expr_geo.cpp).
 *
 * TS twin: droneengage_webclient_react src/js/core/mission/geo/geoCore.ts
 * Both are pinned by the shared conformance vectors
 *   src/js/core/mission/test/__fixtures__/geo_vectors.json
 * (synced here to src/test/fixtures/ by sync_fixtures.sh). The two must
 * agree line-for-line: same formulas (R = 6 371 008.8 m, equirectangular
 * ENU, haversine dist, spherical offset), same output rounding (lat/lng
 * 1e-7 deg, metres 0.01 at the output boundary), same -0 normalization.
 *
 * Coordinates are {lat, lng} degrees; ENU points are {x, y} metres east /
 * north; UV points are {u, v} metres along / across a lane direction.
 *
 * Pure helpers - no sockets, no globals. Validation failures raise
 * GeoError (caught at the geoGenerate / expr-builtin boundaries - no
 * exceptions escape the module's entry points).
 */

#include <array>
#include <stdexcept>
#include <string>
#include <vector>

namespace de
{
namespace mission_supervisor
{
namespace geo
{

/// validation failure with a stable, conformance-pinned message
struct GeoError : public std::runtime_error
{
    explicit GeoError (const std::string& m) : std::runtime_error(m) {}
};

/// {x, y} metres east/north; reused for {u, v} metres along/across lanes
typedef std::array<double, 2> GeoXy;
/// {lat, lng} degrees
typedef std::array<double, 2> GeoLla;
typedef std::vector<GeoXy>  GeoXyList;
typedef std::vector<GeoLla> GeoPolygon;

/// IUGG mean Earth radius (NOT the 6378137 of the v1 survey tool)
constexpr double GEO_EARTH_RADIUS_M = 6371008.8;

/// deg -> 1e-7 grid; the `+ 0` folds -0 into +0 so output is canonical
double geoRoundDeg (double v);
/// metres -> 0.01 grid; also used for m^2 and degrees-bearing output
double geoRoundM (double v);

/// equirectangular projection around ref: x = R·dlng·cos(lat0),
/// y = R·dlat. Valid for regions < 20 km (generators enforce the limit).
struct GeoProjection
{
    GeoLla ref {0, 0};
    double cos_lat0 = 1;

    /// lat/lng -> ENU metres (unrounded; internal math keeps full precision)
    GeoXy  toEnu (const GeoLla& p) const;
    /// ENU metres -> lat/lng rounded to 1e-7 (the output boundary)
    GeoLla toLla (const GeoXy& xy) const;
};

GeoProjection geoProject (const GeoLla& ref);

/// public rounded projection of a single point (conformance vectors)
GeoXy  geoToEnu (const GeoLla& p, const GeoLla& ref);
GeoLla geoToLla (double x, double y, const GeoLla& ref);

/// haversine distance in metres
double geoDist (const GeoLla& a, const GeoLla& b);
/// initial bearing a -> b, degrees clockwise from north in [0, 360)
double geoBearing (const GeoLla& a, const GeoLla& b);
/// the point d metres from p on bearing brg_deg (spherical)
GeoLla geoOffset (const GeoLla& p, double brg_deg, double d);

/// project a ring into ENU around its lat/lng mean
struct GeoPolyEnu
{
    GeoProjection proj;
    GeoXyList     pts;
};
GeoPolyEnu geoPolyToEnu (const GeoPolygon& poly);

/// signed shoelace area in m^2 (sign encodes winding)
double geoSignedAreaXy (const GeoXyList& pts);
double geoAreaM2Xy (const GeoXyList& pts);
double geoAreaM2 (const GeoPolygon& poly);

/// polygon (area) centroid in ENU; degenerate rings fall back to the
/// vertex mean
GeoXy  geoCentroidXy (const GeoXyList& pts);
GeoLla geoCentroid (const GeoPolygon& poly);

/// ENU point-in-polygon for a CONVEX ring: inside = on the inner side of
/// every edge (boundary counts as inside). Works for either winding.
bool   geoContainsXy (const GeoXyList& pts, const GeoXy& p);
bool   geoContains (const GeoPolygon& poly, const GeoLla& p);

/// Sutherland–Hodgman clip of subject by the half-planes of clip
/// (convex). Boundary points are kept on both sides. Either winding
/// works; the clip ring's own signed area supplies the inside
/// orientation.
GeoXyList  geoClipXy (const GeoXyList& subject, const GeoXyList& clip);
/// clip subject (lat/lng) by clip (lat/lng, convex) -> rounded ring
GeoPolygon geoClipConvex (const GeoPolygon& subject, const GeoPolygon& clip);

/// true when every interior cross product has one sign (convex, >= 3 pts)
bool geoIsConvexXy (const GeoXyList& pts);
bool geoIsConvex (const GeoPolygon& poly);

/// the longest edge of an ENU ring; ties resolve to the lowest vertex
struct GeoEdgeInfo
{
    int    index = 0;       // index of the edge's first vertex
    double len_m = -1;      // edge length, metres
    double dir_deg = 0;     // edge direction, degrees in [0, 180)
    GeoXy  mid {0, 0};      // edge midpoint, ENU
};
GeoEdgeInfo geoLongestEdge (const GeoXyList& pts);

/// rotate an ENU ring into (u, v): u runs along a lane direction given
/// as a heading in degrees (0 = north, clockwise), v runs +90 deg right
struct GeoUvFrame
{
    GeoXyList uv;
    GeoXy     u_hat {0, 0};
    GeoXy     v_hat {0, 0};
};
GeoUvFrame geoRotateToUv (const GeoXyList& pts, double heading_deg);
GeoXy      geoUvToEnu (const GeoXy& uv, const GeoXy& u_hat, const GeoXy& v_hat);

/// the u-intervals where the line v = lane_v crosses a UV ring. Requires
/// a LANE-MONOTONE ring (each lane line crosses it in at most one
/// interval — convex rings qualify). Half-open edge test so a vertex
/// exactly on the line counts once. Returns sorted {uIn, uOut} pairs.
std::vector<GeoXy> geoLaneIntervals (const GeoXyList& poly_uv, double lane_v);

/// clip a UV ring against the half-plane axis <= cut (keep_below) or
/// axis >= cut. axis: 0 = u, 1 = v. Boundary points stay.
GeoXyList geoClipHalfPlaneUv (const GeoXyList& poly_uv, int axis,
                              double cut, bool keep_below);

/// axis-aligned square (N/E) of side_m metres centred on p. CCW from SW.
GeoPolygon geoSquareAround (const GeoLla& p, double side_m);
/// regular n-gon of radius r_m around p; starts due north, steps in
/// bearing order
GeoPolygon geoCirclePoly (const GeoLla& p, double r_m, double n);

/// camera footprint spacing: 2·alt·tan(hfov/2)·(1 - overlap),
/// overlap must be in [0, 0.9] (GeoError otherwise)
double geoFootprintSpacing (double alt_m, double hfov_deg, double overlap);

}
}
}
#endif
