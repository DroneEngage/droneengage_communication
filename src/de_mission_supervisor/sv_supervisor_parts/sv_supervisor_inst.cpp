/**
 * @file sv_supervisor_inst.cpp
 * @brief CSupervisor - P4B-04 instantiation context provider (X3).
 *
 * CSvInstCtx answers the two ctx roots the core cannot own: ctx.target
 * (the world-model entry the triggering envelope names) and ctx.self
 * (the vehicle snapshot). Both lanes call it under m_lock.
 */

#include "sv_supervisor_internal.hpp"

using de::mission_supervisor::CSvInstCtx;


/// the compact target shape the conformance vectors pin. ctx.target is
/// one row; ctx.self.world.targets is the whole table the MP-0520
/// nearest_target_dist builtin reads.
static Json_de svWorldTargetJson (const world::WmTarget& t)
{
    return Json_de{{"tid", t.target_id}, {"cls", t.target_class},
                   {"pos", {t.lat, t.lng}},
                   {"unc_m", t.uncertainty_m},
                   // GL-0102 (DE-0006): region expressions can read
                   // target.coarse to size the search by the floor
                   {"coarse", t.coarse},
                   {"conf", t.confidence},
                   {"st", world::wmStateName(t.state)},
                   {"members", t.member_detection_ids},
                   {"srcs", t.member_sources}};
}


Json_de CSvInstCtx::svInstTargetJson (const std::string& tid) const
{
    if (owner == nullptr || tid.empty()) return Json_de(nullptr);
    for (const world::WmTarget& t : owner->m_world_model.targets())
        if (t.target_id == tid) return svWorldTargetJson(t);
    return Json_de(nullptr);
}


Json_de CSvInstCtx::svInstSelfJson () const
{
    if (owner == nullptr) return Json_de(nullptr);

    // pos [lat,lng,alt_rel_m] - the same numbers the roster reports;
    // null when the FC never gave a fix (de_inst encodes 'here' as
    // lat/lng 0 then, the "current position" encoding)
    Json_de pos = Json_de(nullptr);
    const ANDRUAV_UNIT_LOCATION& loc =
        de::CAndruavUnitMe::getInstance().getUnitLocationInfo();
    if (loc.is_valid)
        pos = {loc.latitude / 1e7, loc.longitude / 1e7,
               loc.altitude_relative == INT32_MIN ? 0.0
                    : std::round(loc.altitude_relative * 0.01) / 10.0};

    Json_de self;
    self["pos"] = pos;
    // -1 = no 9121 heard yet (SITUATION_UPDATE absent) -> null, so
    // `self.bat < 20` can't trip on the sentinel
    self["bat"] = owner->m_health_battery_pct >= 0
                ? Json_de(owner->m_health_battery_pct) : Json_de(nullptr);
    self["role"] = owner->m_core.hasPackage()
                 ? owner->m_core.package().role : "";
    self["party"] = de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;
    // alt_layer: the package's role layer index (P4B-07 binds it; -1
    // = none). Null, not -1: expressions compare it against numbers.
    const bool has_pkg = owner->m_core.hasPackage();
    const int layer = (has_pkg && owner->m_core.package().role_layer >= 0)
                    ? owner->m_core.package().role_layer : -1;
    self["alt_layer"] = layer >= 0 ? Json_de(layer) : Json_de(nullptr);
    // P4B-09: the launch fields - start:'ground' + auto_launch prepend a
    // takeoff item at instantiation; layer_alt is the role's resolved
    // reserved-layer altitude (alt_layers.base + alt_layer*step)
    self["start"] = has_pkg ? owner->m_core.package().role_start : "";
    self["auto_launch"] = has_pkg && owner->m_core.package().auto_launch;
    Json_de layer_alt = Json_de(nullptr);
    if (has_pkg && layer >= 0)
    {
        const Json_de& al = owner->m_core.package().alt_layers;
        if (al.is_object() && al.contains("base") && al["base"].is_number() &&
            al.contains("step") && al["step"].is_number())
            layer_alt = al["base"].get<double>() +
                        layer * al["step"].get<double>();
    }
    self["layer_alt"] = layer_alt;
    // MP-0520: expose the unit's converged world-model table to the
    // expression evaluator. It already lives in this unit's memory; the
    // builtin reads it as ctx data and never crosses the ctx boundary.
    Json_de world_targets = Json_de::array();
    for (const world::WmTarget& t : owner->m_world_model.targets())
        world_targets.push_back(svWorldTargetJson(t));
    // MP-0522: named polygon surfaces authored in op.params.surfaces
    // ride the package verbatim (pkg.params) — surface_contains
    // resolves them from self.world.surfaces.<name>. A malformed entry
    // passes through untouched: the builtin fails closed on it.
    Json_de world_surfaces = Json_de::object();
    if (has_pkg)
    {
        const Json_de& pkg_params = owner->m_core.package().params;
        if (pkg_params.is_object())
        {
            const auto sit = pkg_params.find("surfaces");
            if (sit != pkg_params.end() && sit->is_object())
                world_surfaces = *sit;
        }
    }
    self["world"] = Json_de{{"targets", world_targets},
                            {"surfaces", world_surfaces}};
    return self;
}


Json_de CSvInstCtx::svInstPeersJson () const
{
    // P4B-07: the same roster snapshot the separation monitor ticks on -
    // the climb-first transit's near check filters it (fresh <3 s,
    // non-static, positioned)
    if (owner == nullptr) return Json_de(nullptr);
    return owner->sepPeersJsonLocked(owner->nowMs());
}
