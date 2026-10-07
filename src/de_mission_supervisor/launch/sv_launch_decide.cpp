#include <cmath>

#include "sv_launch_decide.hpp"

using namespace de::mission_supervisor;
using Json = Json_de;

// MAVLink command ids the route check reasons about
static constexpr int MAV_NAV_WAYPOINT     = 16;
static constexpr int MAV_NAV_LOITER_UNLIM = 17;
static constexpr int MAV_NAV_LOITER_TURNS = 18;
static constexpr int MAV_NAV_LOITER_TIME  = 19;
static constexpr int MAV_NAV_RTL          = 20;
static constexpr int MAV_NAV_LAND         = 21;
static constexpr int MAV_NAV_TAKEOFF      = 22;
static constexpr int MAV_DO_JUMP          = 177;
static constexpr int MAV_DO_CHANGE_SPEED  = 178;
// MAV_FRAME: the launch envelope admits relative-alt frames only
// (flat-ground rule - absolute and terrain frames are refused)
static constexpr int MAV_FRAME_GLOBAL_RELATIVE_ALT     = 3;
static constexpr int MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = 6;

static constexpr double CLIMB_RATE_MPS   = 2.0;
static constexpr double DESCENT_RATE_MPS = 1.5;
static constexpr double TIME_MARGIN      = 1.2;


// ---------------------------------------------------------------- envelope

bool de::mission_supervisor::svLaunchEnvelopeFromJson (
    const Json& j, SvLaunchEnvelope& out)
{
    if (!j.is_object()) return false;
    for (const auto& s : j.value("sources", Json::array()))
        if (s.is_string()) out.sources.insert(s.get<std::string>());
    for (const auto& m : j.value("missions", Json::array()))
        if (m.is_string()) out.missions.insert(m.get<std::string>());
    const Json area = j.contains("area") ? j["area"] : Json();
    if (!area.is_array() || area.size() < 3) return false;
    for (const auto& v : area)
    {
        if (!v.is_array() || v.size() < 2 ||
            !v[0].is_number() || !v[1].is_number()) return false;
        out.area.push_back({v[0].get<double>(), v[1].get<double>()});
    }
    out.max_alt_m     = j.value("max_alt_m", 0.0);
    out.max_range_m   = j.value("max_range_m", 0.0);
    out.max_flight_s  = j.value("max_flight_s", 0.0);
    out.min_bat       = j.value("min_bat", 0.0);
    out.speed_mps     = j.value("speed_mps", 5.0);
    if (out.speed_mps <= 0) out.speed_mps = 5.0;
    out.valid_for_s   = j.value("valid_for_s", 0);
    out.max_launches  = j.value("max_launches", 0);
    return true;
}


// --------------------------------------------------------------- provenance

namespace {

bool partyAllowed (const std::string& party,
                   const std::map<std::string, std::string>& binding,
                   const SvLaunchEnvelope& env,
                   std::vector<std::string>& reasons,
                   const char* tag)
{
    const auto it = binding.find(party);
    if (it == binding.end())
    {
        reasons.push_back(std::string("trigger ") + tag + " unbound " + party);
        return false;
    }
    if (env.sources.count(it->second) == 0)
    {
        reasons.push_back(std::string("trigger ") + tag + " role " + it->second);
        return false;
    }
    return true;
}

} // namespace


std::vector<std::string> de::mission_supervisor::svLaunchProvenance (
    const SvLaunchTrigger& trig,
    const SvLaunchEnvelope& env,
    const std::map<std::string, std::string>& binding)
{
    std::vector<std::string> reasons;
    const bool src_in_env = env.sources.count("gcs") != 0;

    switch (trig.kind)
    {
    case SvTrigKind::BUS:
        if (trig.src_is_gcs)
        {
            if (!src_in_env) reasons.push_back("trigger gcs");
        }
        else
            partyAllowed(trig.src, binding, env, reasons, "src");
        break;

    case SvTrigKind::BUS_RELAY:
        // the relay must be allowed AND the original source must be allowed
        if (trig.src_is_gcs)
        {
            if (!src_in_env) reasons.push_back("trigger gcs");
        }
        else
            partyAllowed(trig.src, binding, env, reasons, "src");
        if (trig.rl_is_gcs)
        {
            if (!src_in_env) reasons.push_back("trigger relay gcs");
        }
        else
            partyAllowed(trig.rl, binding, env, reasons, "relay");
        break;

    case SvTrigKind::GCS_FIRE:
    case SvTrigKind::GCS_BUS:
    case SvTrigKind::MANUAL:
        if (!src_in_env) reasons.push_back("trigger gcs");
        break;

    case SvTrigKind::WORLD:
        if (trig.wm_state_by == "operator")
        {
            // an operator-authored world event needs the gcs token
            if (!src_in_env) reasons.push_back("trigger gcs");
        }
        else if (trig.wm_state_by == "serves")
            reasons.push_back("trigger serves");
        else if (trig.wm_state_by.empty())
            reasons.push_back("trigger wm unknown target");
        else if (trig.wm_member_sources.empty())
            reasons.push_back("trigger wm members");
        else
            for (const auto& m : trig.wm_member_sources)
                partyAllowed(m, binding, env, reasons, "wm");
        break;

    case SvTrigKind::SELF:
        if (env.sources.count("self") == 0)
            reasons.push_back("trigger self");
        break;

    case SvTrigKind::LEGACY:
        reasons.push_back("trigger legacy");
        break;
    }
    return reasons;
}


// ---------------------------------------------------------- trigger verdict

SvLaunchVerdict de::mission_supervisor::svLaunchTriggerDecision (
    const SvGrantState state,
    const SvLaunchEnvelope& env,
    const std::string& mission,
    const std::vector<std::string>& prov_reasons,
    const double bat_pct,
    const double site_min_bat)
{
    SvLaunchVerdict v;
    if (state != SvGrantState::VALID) return v;   // NO_GRANT

    v.decision = SvLaunchDecision::REFUSED;
    v.reasons  = prov_reasons;
    if (env.missions.count(mission) == 0)
        v.reasons.push_back("mission " + mission);
    const double need = std::max(env.min_bat,
                                 site_min_bat > 0 ? site_min_bat : 0.0);
    if (bat_pct < 0)
        v.reasons.push_back("battery unknown");
    else if (bat_pct < need)
        v.reasons.push_back("battery " + std::to_string((int) bat_pct));
    if (v.reasons.empty()) v.decision = SvLaunchDecision::GRANTED;
    return v;
}


// -------------------------------------------------------------- route check

namespace {

bool positionalCmd (const int c)
{
    return c == MAV_NAV_WAYPOINT || c == MAV_NAV_LOITER_TIME ||
           c == MAV_NAV_LOITER_TURNS || c == MAV_NAV_TAKEOFF ||
           c == MAV_NAV_LAND;
}

bool altFrameOk (const int f)
{
    return f == MAV_FRAME_GLOBAL_RELATIVE_ALT ||
           f == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
}

} // namespace


SvLaunchRouteResult de::mission_supervisor::svLaunchRouteCheck (
    const SvLaunchEnvelope& env,
    const std::vector<SvFcItem>& items,
    const geo::GeoLla& home)
{
    SvLaunchRouteResult r;
    double   est        = 0;                    // seconds
    double   leg_speed  = env.speed_mps;
    geo::GeoLla last    = home;
    double   last_alt   = 0;
    bool     first_pos  = true;
    bool     ends_home  = false;                // RTL / LAND ends the flight
    int      seq        = 0;

    for (const auto& it : items)
    {
        ++seq;
        const int c = it.command;
        if (c == MAV_DO_JUMP)
        {
            r.ok = false;
            r.reasons.push_back("jump seq " + std::to_string(seq));
            continue;
        }
        if (c == MAV_DO_CHANGE_SPEED)
        {
            // param2 carries the new speed; 0/-1 = "don't change"
            if (it.params[1] > 0)
                leg_speed = std::min(it.params[1], leg_speed);
            continue;
        }
        if (c == MAV_NAV_LOITER_UNLIM)
        {
            r.ok = false;
            r.reasons.push_back("unbounded loiter seq " +
                                std::to_string(seq));
            continue;
        }
        if (c == MAV_NAV_RTL)
        {
            est += geo::geoDist(last, home) / leg_speed;
            last = home;
            ends_home = true;
            continue;
        }
        if (c < 176 && !positionalCmd(c))
        {
            // NAV/CONDITION commands that carry an unpredictable leg
            // refuse; DO_* (>=176) are ignored except jump/change_speed
            r.ok = false;
            r.reasons.push_back("nav cmd " + std::to_string(c) +
                                " seq " + std::to_string(seq));
            continue;
        }
        if (!positionalCmd(c))
            continue;                           // DO_* ignored

        // ---- positional item
        geo::GeoLla p{it.params[4], it.params[5]};
        const bool here = (p[0] == 0 && p[1] == 0);
        if (here) p = home;                     // "takeoff here"
        const double alt = it.params[6];

        if (!altFrameOk(it.frame))
        {
            r.ok = false;
            r.reasons.push_back("alt frame seq " + std::to_string(seq));
        }
        if (!here && !geo::geoContains(env.area, p))
        {
            r.ok = false;
            r.reasons.push_back("area seq " + std::to_string(seq));
        }
        if (alt > env.max_alt_m)
        {
            r.ok = false;
            r.reasons.push_back("alt seq " + std::to_string(seq));
        }
        if (geo::geoDist(home, p) > env.max_range_m)
        {
            r.ok = false;
            r.reasons.push_back("range seq " + std::to_string(seq));
        }

        // ---- flight-time estimate
        if (first_pos)
        {
            est += alt / CLIMB_RATE_MPS;        // climb to first alt
            first_pos = false;
        }
        else
        {
            est += geo::geoDist(last, p) / leg_speed;
            if (alt > last_alt) est += (alt - last_alt) / CLIMB_RATE_MPS;
        }
        if (c == MAV_NAV_LOITER_TIME)
            est += it.params[0];
        else if (c == MAV_NAV_LOITER_TURNS)
            est += std::fabs(it.params[0] * 2.0 * M_PI * it.params[2]) /
                   leg_speed;
        if (c == MAV_NAV_LAND) ends_home = true;
        last     = p;
        last_alt = alt;
    }

    if (!ends_home)
        est += geo::geoDist(last, home) / leg_speed; // the return leg
    est += last_alt / DESCENT_RATE_MPS;         // descent
    r.est_s = est * TIME_MARGIN;
    if (r.est_s > env.max_flight_s)
    {
        r.ok = false;
        r.reasons.push_back("time " + std::to_string((int) r.est_s) + "s");
    }
    return r;
}
