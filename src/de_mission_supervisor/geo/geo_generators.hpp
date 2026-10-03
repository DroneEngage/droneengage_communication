#ifndef GEO_GENERATORS_H_
#define GEO_GENERATORS_H_

/**
 * @file geo_generators.hpp
 * @brief TASK-P4B-03 — mission generators: parameter sets -> generated
 * items.
 *
 * Closed generator list (unknown type -> error): lawnmower,
 * expanding_square, orbit, transit, deliver, sector_split,
 * footprint_spacing.
 *
 * TS twin: droneengage_webclient_react src/js/core/mission/geo/generators.ts
 * Both are pinned by the shared conformance vectors
 *   src/js/core/mission/test/__fixtures__/geo_vectors.json
 * (synced here to src/test/fixtures/ by sync_fixtures.sh). The two must
 * agree exactly: every position leaves rounded to 1e-7 deg and every
 * metre value to 0.01 (see geo_core.hpp), and the error strings are
 * stable.
 *
 * Limits: at most GEO_MAX_ITEMS generated items per call (error above);
 * regions up to GEO_MAX_REGION_M across; lanes shorter than 2*accept are
 * dropped and reported in `warnings`.
 *
 * Params and results are JSON: a generated result is
 *   {items, sectors, value, method, note, warnings}
 * where an item is
 *   {k: 'takeoff'|'wp'|'loiter_turns'|'loiter_time'|'land',
 *    pos: [lat,lng] | 'here', alt, p?: {turns?|radius?|time?|accept?},
 *    tag: string}
 * and a sector is {index, area_m2, centroid, poly}.
 */

#include <string>

#include "../../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{
namespace geo
{

constexpr int    GEO_MAX_ITEMS = 400;
constexpr double GEO_MAX_REGION_M = 20000;
constexpr double GEO_MIN_SPACING_M = 2;
constexpr double GEO_DEFAULT_ACCEPT_M = 5;
/// fixed-iteration equal-area cut search (40 iters, ~1e-3 m^2 tolerance)
constexpr int    GEO_STRIP_ITERATIONS = 40;

struct GeoGenResult
{
    bool        ok = false;
    /// the stable, conformance-pinned message when !ok
    std::string error;
    /// {items, sectors, value, method, note, warnings} when ok
    Json_de     result;
};

/// run a generator by name on a JSON parameter object; never throws -
/// bad params/limits surface as {ok:false, error:<stable message>}
GeoGenResult geoGenerate (const std::string& type, const Json_de& params) noexcept;

}
}
}
#endif
