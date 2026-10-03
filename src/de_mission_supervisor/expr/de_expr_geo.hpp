#ifndef DE_EXPR_GEO_H_
#define DE_EXPR_GEO_H_

/**
 * @file de_expr_geo.hpp
 * @brief P4B-02 — DE-EXPR/1 geo built-ins: STUB layer.
 *
 * P4B-03 lands the real geo core (dist / bearing / offset /
 * square_around / circle_poly / area_m2 / centroid / contains /
 * footprint_spacing - outputs rounded to 1e-7 deg and 0.01 m) in both
 * languages. Until then every geo call evaluates its arguments, is
 * arity-checked against the closed signatures, and returns
 * "not_implemented".
 *
 * Wiring the real core later is a ONE-FILE change: replace the
 * definitions in de_expr_geo.cpp - the evaluator dispatch and the
 * conformance vectors need no other edit. (TS twin: exprGeo.ts.)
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
