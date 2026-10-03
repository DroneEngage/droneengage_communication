#ifndef DE_EXPR_GEO_H_
#define DE_EXPR_GEO_H_

/**
 * @file de_expr_geo.hpp
 * @brief P4B-03 — DE-EXPR/1 geo built-ins, wired to the mission geo core.
 *
 * The geo calls (dist / bearing / offset / square_around / circle_poly /
 * area_m2 / centroid / contains / footprint_spacing) evaluate their
 * arguments, are arity-checked against the closed signatures, and call
 * the P4B-03 geo core (src/de_mission_supervisor/geo/) - outputs rounded
 * to 1e-7 deg and 0.01 m. A `geo` argument is a [lat,lng] or
 * [lat,lng,alt] array; a polygon is an array of geo. Bad shapes ->
 * 'type'; out-of-range numbers -> 'domain'. (TS twin: exprGeo.ts.)
 */

#include "de_expr.hpp"

namespace de
{
namespace expr
{

/// fills `def` with the geo builtin's signature + stub when `name` is
/// a geo builtin; returns false for non-geo names
bool geoBuiltinDef (const std::string& name, ExprBuiltinDef& def);

}
}

#endif
