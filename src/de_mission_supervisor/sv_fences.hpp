#ifndef SV_FENCES_HPP_
#define SV_FENCES_HPP_

/**
 * @file sv_fences.hpp
 * @brief TASK-P4A-12 - the package-fence install decision (pure).
 *
 * Turns (erase flag, package "fences" array) into the ordered intermodule
 * messages the supervisor sends at load/PREPARE: a RemoteExecute
 * {C:RemoteCommand_CLEAR_FENCE_DATA} first, then one ExternalGeoFence
 * per fence object - the same messages the v1 plan path uses
 * (de_mavlink owns them). No sockets, no locks - tested in
 * src/test/test_sv_fences.cpp.
 *
 * Fence wire object (v1, de_mavlink CGeoFenceFactory):
 *   n name, a hard 0/1, o keep-outside 0/1, r radius m,
 *   t 1=line|2=polygon|3=circle, c vertex count,
 *   "0".."c-1" {a lat, g lng, l? alt}
 */

#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_common/de_databus/messages.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{

/// one intermodule message of the install plan (wire "mt" + "ms")
struct SvFenceMessage
{
    int     msg_type = 0;   // ANDRUAV_PROTOCOL_MESSAGE_TYPE value
    Json_de ms;             // ANDRUAV_PROTOCOL_MESSAGE_CMD payload
};

struct SvFencePlan
{
    bool        do_erase = false;   // erase the unit's DE fences first
    int         fence_count = 0;    // installed fence count
    std::vector<SvFenceMessage> messages;   // send order: erase, installs
};

/**
 * @brief the erase-then-install decision. `fences` is the package's
 *  "fences" member (v1 wire objects, sent verbatim); a non-array value
 *  is treated as "no fences". The erase (when requested) always precedes
 *  the installs so stale fences can never shadow the package's.
 */
inline SvFencePlan svPlanFenceInstall (const bool erase_fences,
                                       const Json_de& fences)
{
    SvFencePlan plan;
    plan.do_erase = erase_fences;
    if (plan.do_erase)
        plan.messages.push_back(
            {TYPE_AndruavMessage_RemoteExecute,
             Json_de{{"C", RemoteCommand_CLEAR_FENCE_DATA}}});
    if (fences.is_array())
        for (const Json_de& f : fences)
            if (f.is_object())
            {
                plan.messages.push_back({TYPE_AndruavMessage_ExternalGeoFence, f});
                ++plan.fence_count;
            }
    return plan;
}

} // namespace mission_supervisor
} // namespace de

#endif // SV_FENCES_HPP_
