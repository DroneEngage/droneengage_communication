#ifndef SV_LAUNCH_DECIDE_HPP_
#define SV_LAUNCH_DECIDE_HPP_

/**
 * @file sv_launch_decide.hpp
 * @brief P4F-05 — pure launch-grant decision logic: provenance (who may
 *  pull this trigger), pre-arm checks (grant valid + provenance +
 *  mission + battery) and the route check against the launch envelope.
 *  No IO, no clock — the shell passes `now_ms` and the bound binding.
 *
 *  REFUSED never dead-ends a launch: the shell carries the reasons into
 *  the normal live operator approval (P4B-09's fallback rule).
 */

#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
#include "../geo/geo_core.hpp"
#include "../sv_types.hpp"
#include "sv_launch_grant.hpp"

namespace de {
namespace mission_supervisor {

// a flattened package.launch.envelope (compiled by the op compiler)
struct SvLaunchEnvelope
{
    std::set<std::string> sources;      // who may trigger this launch
    std::set<std::string> missions;     // mission ids that may fly
    geo::GeoPolygon       area;         // hard envelope polygon
    double max_alt_m     = 0;
    double max_range_m   = 0;
    double max_flight_s  = 0;
    double min_bat       = 0;
    double speed_mps     = 5;           // assumed cruise for the estimate
    int64_t valid_for_s  = 0;
    int     max_launches = 0;
};

/// package.launch.envelope json -> SvLaunchEnvelope; false on a malformed
/// polygon (the shell then treats the package as "no launch envelope")
bool svLaunchEnvelopeFromJson (const Json_de& j, SvLaunchEnvelope& out);


// ------------------------------------------------------------ provenance

enum class SvTrigKind
{
    BUS,        // 1090 onMessage / 1092 announce
    BUS_RELAY,  // a bound member fired on another's behalf (rl + via)
    GCS_FIRE,   // the 1094 `fire` shell verb
    GCS_BUS,    // fired = a GCS-issued mission event
    MANUAL,     // doNavLaunchManual / the shell action
    WORLD,      // a world-model pattern event fired
    SELF,       // our own state change fired a `self` trigger
    LEGACY,     // a bare `launch` outside a mission - never grant-able
};

struct SvLaunchTrigger
{
    SvTrigKind kind = SvTrigKind::MANUAL;
    std::string src;            // firing party ("unit"/"gcs" still resolves)
    std::string rl;             // relay party (BUS_RELAY only)
    std::string event_name;     // for the `trigger <detail>` wording
    bool src_is_gcs = false;    // the shell resolved src == the live GCS
    bool rl_is_gcs  = false;
    std::string wm_state_by;    // WORLD: the wm event's meta.state_by
    /// WORLD: the sources of every member world-model event for the
    /// pattern's group (sorted)
    std::vector<std::string> wm_member_sources;
};

/**
 * Provenance matrix (P4F-05 step 2 table). `binding` maps party -> role
 * for every bound member. Returns the `trigger <detail>` reasons; an
 * empty vector means the trigger may launch under the grant.
 */
std::vector<std::string> svLaunchProvenance (
    const SvLaunchTrigger& trig,
    const SvLaunchEnvelope& env,
    const std::map<std::string, std::string>& binding);


// --------------------------------------------------------- trigger verdict

enum class SvLaunchDecision
{
    NO_GRANT,   // no valid grant - the P4B-09 path runs byte-identical
    GRANTED,    // grant + provenance + mission + battery all pass
    REFUSED,    // grant exists but a check fails - live approval w/ reasons
};

struct SvLaunchVerdict
{
    SvLaunchDecision        decision = SvLaunchDecision::NO_GRANT;
    std::vector<std::string> reasons;   // deterministic order
};

/**
 * The pre-approval check (P4F-05 step 2):
 *   state != VALID                                  -> NO_GRANT
 *   provenance reasons                              -> REFUSED
 *   mission not in envelope.missions                -> REFUSED
 *   bat_pct < max(env.min_bat, site_min_bat)        -> REFUSED
 * bat_pct == -1 (unknown) fails the battery check.
 */
SvLaunchVerdict svLaunchTriggerDecision (
    SvGrantState state,
    const SvLaunchEnvelope& env,
    const std::string& mission,
    const std::vector<std::string>& prov_reasons,
    double bat_pct,
    double site_min_bat = -1);


// ------------------------------------------------------------- route check

struct SvLaunchRouteResult
{
    bool                     ok = true;
    std::vector<std::string> reasons;    // area/frame/alt/range/<cmd>/time
    double                   est_s = 0;  // the 1.2x flight-time estimate
};

/**
 * Route check (P4F-05 step 2) over the compiled FC items. Positional
 * items (WAYPOINT/LOITER_TIME/LOITER_TURNS/TAKEOFF/LAND) need inside-
 * polygon (boundary inclusive), global(-int) or relative-alt frame,
 * alt <= max_alt_m, geoDist(home, item) <= max_range_m; lat==lng==0
 * means "here". RTL is a leg to home. LOITER_UNLIM, DO_JUMP and
 * unknown NAV commands refuse. DO_CHANGE_SPEED lowers the leg speed.
 * est = climb(alt/2) + legs/speed + loiter terms + return + descent
 * (/1.5); est*1.2 <= max_flight_s.
 */
SvLaunchRouteResult svLaunchRouteCheck (
    const SvLaunchEnvelope& env,
    const std::vector<SvFcItem>& items,
    const geo::GeoLla& home);

} // namespace mission_supervisor
} // namespace de

#endif // SV_LAUNCH_DECIDE_HPP_
