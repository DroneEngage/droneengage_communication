#ifndef ALLOC_PROGRESS_H_
#define ALLOC_PROGRESS_H_

/**
 * @file alloc_progress.hpp
 * @brief TASK-P4B-06 — the pure sector-progress + takeover decisions.
 *
 * Pure module — no sockets, no globals; every entry point is noexcept.
 * The stateful wrapper (sv_takeover) keeps the tables; these helpers
 * carry the spec's deterministic rules:
 *
 *   progress  — progress[aid][index] = {party, done:[lane ids], total,
 *               t, complete, src}; staleness is per party (CLOCK T1):
 *               src[party] tracks the newest accepted `t` per sender,
 *               `done` unions and `complete` only ever sets.
 *   orphan    — a claimed sector whose owner the roster reports LOST
 *               (never merely STALE) is orphaned; `done` is the last
 *               progress seen — the lane in flight counts as NOT done.
 *               A release orphans the sector the same way, voluntarily.
 *   ranking   — candidates (vehicles of the template's role that are
 *               idle and pass precheck, filtered by the caller) rank by
 *               distance to the first remaining lane's nearer end
 *               (geoDist already rounds to 0.01 m); ties by party id.
 *   takeover  — rank 1 claims at once; rank r claims only after no
 *               claim for that orphan is seen for 5·(r−1) s.
 *   conflicts — a 'remaining' claim beats a plain claim on the same
 *               (aid, index); between 'remaining' claims the lower
 *               party id wins (the P4B-05 rule).
 *   release   — a sys.alloc.release is accepted from the sector's owner
 *               or from the GCS (P6-07 wires the 1094 input that sets
 *               by_gcs); a release naming anyone else is ignored.
 */

#include <cstdint>
#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{
namespace alloc
{

/// rank r claims after this delay past the orphan's detection; -1 when
/// rank < 1 (not a candidate)
int64_t svAllocTakeoverDelayMs (int rank) noexcept;

/// a 'gen:' row's lane tag -> the geometric lane id: "lane3_a" -> 3,
/// -1 for anything else (transit tags, post rows, non-lane items)
int svAllocLaneIdFromTag (const std::string& tag) noexcept;
/// which end the tag names: 'a' | 'b' | '\0'
char svAllocLaneEnd (const std::string& tag) noexcept;

/// the merged lane-id set as a sorted array of numbers; `b` (an array
/// of ids) unions into `a` in place
void svAllocDoneUnion (Json_de& a, const Json_de& b) noexcept;

/**
 * Merge one sys.alloc.progress payload into the table:
 *   table[aid][index] = {party, done:[ids], total, t, complete, src}
 * Staleness is per party — a payload is stale only when the same
 * sender already delivered a newer `t` (src[party]); two parties'
 * monotonic clocks are never compared (P4B-12, CLOCK T1). `done` is
 * the union across reports, `complete` ORs, `total` keeps the max,
 * and `party`/`t` carry the latest accepted payload's values. A
 * record restored without `src` treats it as seeded from its stored
 * party/t. Returns true when the record changed.
 */
bool svAllocProgressMerge (Json_de& table, const Json_de& p) noexcept;

/**
 * P4B-12 — is our takeover moot? True iff `segment` is non-empty and
 * every lane id in it appears in `own_done` ∪ `merged_done`. For an
 * activated takeover `segment` is the sector lanes minus inherited
 * done; for a claim not yet activated it is the lanes not done at
 * claim time.
 */
bool svAllocTakeoverMoot (const Json_de& segment, const Json_de& own_done,
                          const Json_de& merged_done) noexcept;

/// the merged record for (aid, index), or null when none is stored
const Json_de* svAllocProgressGet (const Json_de& table,
                                   const std::string& aid, int index) noexcept;

/**
 * Rank the takeover candidates for one orphan.
 *
 * `candidates`: [{party, pos:[lat,lng]|null, idle, pass}] — already
 * filtered to the template's role by the caller; this filters out the
 * non-idle and the precheck-failed. `first_lane`: {a:[lat,lng],
 * b:[lat,lng]} — the first remaining lane's ends; null means the
 * geometry is unknown and every candidate distances at 0.
 *
 * Returns the candidate party ids in claim order: distance to the
 * nearer lane end first (0.01 m rounding via geoDist), a candidate
 * without a position sorts last, ties break by party id ascending.
 */
std::vector<std::string> svAllocRankCandidates (const Json_de& candidates,
                                                const Json_de& first_lane) noexcept;

/**
 * Does `claim` displace the sector's current owner? A claim carrying
 * part:'remaining' is a takeover claim and always supersedes a plain
 * claim (the orphaned sector's original claim predates it). Between
 * 'remaining' claims — and between plain claims — the lower party id
 * wins, the P4B-05 conflict rule.
 *
 * `current`: the claim the table last recorded for (aid, index);
 * null/empty means the incoming claim takes the record unconditionally.
 */
bool svAllocClaimWins (const Json_de& claim, const Json_de* current) noexcept;

/**
 * Accept a sys.alloc.release? The owner's own release (`p.party` ==
 * `owner`) always counts; `by_gcs` marks the operator override path
 * (P6-07's 1094 {a:"release"} input, handled exactly like a voluntary
 * release by the sector owner). Anything else is ignored.
 */
bool svAllocReleaseAccept (const Json_de& p, const std::string& owner,
                           bool by_gcs) noexcept;

}
}
}
#endif
