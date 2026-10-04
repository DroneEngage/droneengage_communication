#ifndef ALLOC_ASSIGN_H_
#define ALLOC_ASSIGN_H_

/**
 * @file alloc_assign.hpp
 * @brief TASK-P4B-05 — the pure allocation assignment step.
 *
 * Given the bid set a coordinator (GCS or vehicle) has collected for one
 * allocation instance plus the template's evaluated `allocate` fields, it
 * produces the deterministic `sys.alloc.assign` body every participant
 * must agree on:
 *
 *   1. bids are sorted by party id ascending (the input order never
 *      matters);
 *   2. up to `n = min(max_n, bids)` bidders are selected, ranked by
 *        idle first, then lower current priority, then higher battery,
 *        then party id ascending;
 *   3. the effective region (region ∩ clip) is split into n sectors by
 *      the existing `sector_split` generator;
 *   4. pair cost = bidder position to the nearest sector corner in
 *      centi-metres (geoDist is already rounded to 0.01 m);
 *   5. a Hungarian/Munkres pass picks the minimum-cost matching;
 *   6. remaining ties resolve deterministically towards lower sector
 *      index for lower party ids (each matrix cell carries a tiny
 *      secondary term -(i+1)(j+1), so among equal-cost matchings the
 *      party-sorted bidder rows pair with the ascending sector order);
 *   7. P4B-07 — when alt_layers.count is declared, sector j takes the
 *      j-th FREE layer: 0..count-1 minus the role-reserved layers
 *      (`reserved`) minus every bidder's `al_used` (the layers it sees
 *      in use by other alive vehicles). Fewer free layers than n shrinks
 *      the assignment (`layer_limit` in the output; the caller journals
 *      ALLOC_LAYER_LIMIT). Without alt_layers.count the sector index
 *      stays the layer index (base + j * step).
 *
 * TS twin: droneengage_webclient_react src/js/core/mission/alloc/assign.ts
 * Both are pinned by the shared conformance vectors
 *   src/js/core/mission/test/__fixtures__/alloc_vectors.json
 * (synced here to src/test/fixtures/ by sync_fixtures.sh).
 *
 * Pure module — no sockets, no globals; every entry point is noexcept
 * and reports bad input as {ok:false, error:<stable message>}.
 */

#include <string>

#include "../../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{
namespace alloc
{

struct SvAllocResult
{
    bool        ok = false;
    /// the stable, conformance-pinned message when !ok
    std::string error;
    /// {bidset, bidset_hash, region, sectors:[{index,poly,party,layer,
    /// layer_alt}], layer_limit?:{wanted,free}} when ok — the
    /// deterministic part of sys.alloc.assign (aid/prec/coord are
    /// envelope fields the publisher adds)
    Json_de     assign;
};

/**
 * Run the deterministic assignment on a JSON input:
 *   {bids:[{party,pos,bat,cur_prio,idle,al_used?:[int…]}],
 *    region:[[lat,lng]…], clip?:[[lat,lng]…], split:'strips'|'grid',
 *    max_n:int, alt_layers?:{base,step,count?}, reserved?:[int…]}
 */
SvAllocResult svAllocAssign (const Json_de& input) noexcept;

}
}
}
#endif
