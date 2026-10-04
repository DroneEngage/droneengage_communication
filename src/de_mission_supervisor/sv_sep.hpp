#ifndef SV_SEP_H_
#define SV_SEP_H_

/**
 * @file sv_sep.hpp
 * @brief P4B-07 — the separation-monitor decision (pure).
 *
 * Layers keep vehicles apart by construction; this is the monitor that
 * catches what construction missed. The supervisor's 1 Hz tick feeds it
 * the roster snapshot; it answers two questions deterministically:
 *
 *   1. which peers violate separation right now — "sep" (status 1087)
 *   2. which of those earn a journal line — "notify" (SEP_ALERT
 *      <party> h=… v=…, at most one line per peer per 10 s)
 *
 * A peer counts only when its roster entry is fresh (age < 3 s), it is
 * not a static unit (static units never fly, SU amendment) and it
 * carries a usable [lat, lng, alt_rel_m] position. A violation is
 * h < min_hsep_m AND v < min_vsep_m — strict, like the spec. With
 * sep_policy "block_new" a journaled alert also sets
 * block_until_ms = now + 30 s (the caller gates new activations on it
 * and journals SEP_BLOCK when one is refused). No FC command comes out
 * of this — ever.
 *
 * TS twin: droneengage_webclient_react src/js/core/mission/separation.ts
 * Both are pinned by the shared conformance vectors
 *   src/test/fixtures/sep_vectors.json  (sync_fixtures.sh).
 *
 * Input (a plain JSON object):
 *   {now_ms:int, self:{party?,pos:[lat,lng,alt]}, peers:[{party,pos,
 *    age_ms,is_static?}], min_hsep_m?, min_vsep_m?, sep_policy?,
 *    last_ms?:{party:ms}}
 * Output:
 *   {sep:[{party,h,v}], notify:[{party,h,v}], block_until_ms?}
 */

#include <cstdint>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{
namespace sep
{

/// op params min_hsep_m default (metres)
constexpr double SEP_HSEP_M_DEFAULT   = 20.0;
/// op params min_vsep_m default (metres)
constexpr double SEP_VSEP_M_DEFAULT   = 5.0;
/// only a roster entry younger than this counts as "alive" here
constexpr int64_t SEP_PEER_MAX_AGE_MS = 3000;
/// one SEP_ALERT journal line per peer per this window
constexpr int64_t SEP_ALERT_GAP_MS    = 10000;
/// sep_policy "block_new": new activations blocked this long post-alert
constexpr int64_t SEP_BLOCK_MS        = 30000;

/**
 * The alive-and-relevant peers of a roster snapshot: fresh (< 3 s),
 * positioned, non-static, not `self_party` ("" = no self filter).
 * Returned party-sorted so every caller walks the identical order.
 */
std::vector<Json_de> svSepPeers (const Json_de& peers,
                                 const std::string& self_party);

/// the 1 Hz decision over the JSON input above; never throws
Json_de svSepCheck (const Json_de& input) noexcept;

/**
 * The instantiation-time proximity half of P4B-07: which fresh peers are
 * horizontally within `hsep_m` of `self_pos` right now (the vertical
 * change still runs — the layers differ). Caller journals
 * "SEP_NEAR_AT_CLIMB <party>" per entry; returns party-sorted
 * [{party,h}] entries.
 */
Json_de svSepNearHorizontal (const Json_de& self_pos,
                             const std::string& self_party,
                             const Json_de& peers,
                             const Json_de& hsep_m);

} // namespace sep
} // namespace mission_supervisor
} // namespace de

#endif // SV_SEP_H_
