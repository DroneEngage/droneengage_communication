#include <map>

#include "de_expr_geo.hpp"

using namespace de::expr;

/// P4B-03 replaces this body with the real geo core call; until then
/// every geo builtin reports "not_implemented" (arity is still checked
/// by the evaluator dispatch, so signatures below are the contract)
static ExprResult geoStub (const std::vector<Json_de>& args, size_t pos)
{
    (void) args;
    ExprResult r;
    r.error = "not_implemented";
    r.path = "src:" + std::to_string(pos);
    return r;
}

bool de::expr::geoBuiltinDef (const std::string& name, ExprBuiltinDef& def)
{
    static const std::map<std::string, ExprBuiltinDef> table = {
        {"dist",              {2, 2, &geoStub}},
        {"bearing",           {2, 2, &geoStub}},
        {"offset",            {3, 3, &geoStub}},
        {"square_around",     {2, 2, &geoStub}},
        {"circle_poly",       {3, 3, &geoStub}},
        {"area_m2",           {1, 1, &geoStub}},
        {"centroid",          {1, 1, &geoStub}},
        {"contains",          {2, 2, &geoStub}},
        {"footprint_spacing", {3, 3, &geoStub}},
    };
    const auto it = table.find(name);
    if (it == table.end()) return false;
    def = it->second;
    return true;
}
