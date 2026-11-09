# geo/ — geo core + mission generators (P4B-03)

Local ENU projection, spherical helpers and convex-polygon utilities
shared by every generator and by the expression-language geo built-ins
([../expr/](../expr/README.md)). Coordinates are `{lat, lng}` degrees;
ENU points `{x, y}` metres east/north; UV points `{u, v}` metres
along/across a lane direction.

Pure — no sockets, no globals. Validation failures raise `GeoError`,
caught at the `geoGenerate`/expr-builtin boundaries (no exceptions
escape). TS twins: `geoCore.ts` + `generators.ts` in the webclient,
pinned by `src/test/fixtures/geo_vectors.json` — same formulas
(R = 6 371 008.8 m, equirectangular ENU, haversine), same output
rounding (1e-7 deg, 0.01 m), same -0 normalization, same stable error
strings. Namespace: `de::mission_supervisor::geo`.

## geo_core.hpp / geo_core.cpp

Types/constants: `GeoError`; `GeoXy`/`GeoLla`/`GeoXyList`/`GeoPolygon`;
`GEO_EARTH_RADIUS_M` (IUGG mean — not the v1 survey tool's 6378137).

Projection:

- `geoRoundDeg` / `geoRoundM` — output-boundary rounding (1e-7 deg /
  0.01 m; `+0` folds -0).
- `GeoProjection` / `geoProject(ref)` — equirectangular ENU around ref
  (valid < 20 km); `toEnu` / `toLla`.
- `geoToEnu` / `geoToLla` — public rounded single-point projection.

Spherical:

- `geoDist` — haversine metres.
- `geoBearing` — initial bearing degrees [0,360).
- `geoOffset` — the point d metres from p on a bearing.

Polygon:

- `GeoPolyEnu` / `geoPolyToEnu` — a ring projected around its mean.
- `geoSignedAreaXy` / `geoAreaM2Xy` / `geoAreaM2` — shoelace area.
- `geoCentroidXy` / `geoCentroid` — area centroid (degenerate rings
  fall back to the vertex mean).
- `geoContainsXy` / `geoContains` — point in a CONVEX ring (boundary
  counts; either winding).
- `geoClipXy` / `geoClipConvex` — Sutherland–Hodgman clip by a convex
  ring.
- `geoIsConvexXy` / `geoIsConvex` — every interior cross product has
  one sign.
- `GeoEdgeInfo` / `geoLongestEdge` — longest edge (index, len_m,
  dir_deg, mid; ties → lowest vertex).

Lane frames:

- `GeoUvFrame` / `geoRotateToUv(pts, heading_deg)` — rotate a ring into
  (u,v): u along a lane heading, v 90° right; `geoUvToEnu` back.
- `geoLaneIntervals(poly_uv, lane_v)` — the u-intervals where a lane
  line crosses a lane-monotone ring (sorted {uIn,uOut} pairs).
- `geoClipHalfPlaneUv(poly_uv, axis, cut, keep_below)` — half-plane
  clip in UV.

Convenience:

- `geoSquareAround(p, side_m)` — axis-aligned square, CCW from SW.
- `geoCirclePoly(p, r_m, n)` — regular n-gon, starts due north.
- `geoFootprintSpacing(alt_m, hfov_deg, overlap)` — camera footprint
  spacing; overlap must be in [0, 0.9].

## geo_generators.hpp / geo_generators.cpp

`geoGenerate(type, params)` → `GeoGenResult` {ok, error, result} —
never throws; unknown type or bad params yield a stable error message.

Closed generator list: `lawnmower`, `expanding_square`, `orbit`,
`transit`, `deliver`, `sector_split`, `footprint_spacing`.

A result is `{items, sectors, value, method, note, warnings}`:

- item: `{k: takeoff|wp|loiter_turns|loiter_time|land, pos:[lat,lng]|
  "here", alt, p?:{turns?|radius?|time?|accept?}, tag}` — tags like
  `lane3_a`/`lane3_b` mark lane endpoints (the takeover layer reads
  them for progress).
- sector: `{index, area_m2, centroid, poly}` (sector_split).

Limits: `GEO_MAX_ITEMS` 400, `GEO_MAX_REGION_M` 20000,
`GEO_MIN_SPACING_M` 2, `GEO_DEFAULT_ACCEPT_M` 5,
`GEO_STRIP_ITERATIONS` 40 (the equal-area cut search). Lanes shorter
than 2×accept are dropped and reported in `warnings`.
