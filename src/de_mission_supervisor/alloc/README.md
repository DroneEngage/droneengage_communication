# alloc/ — sector allocation + takeover (P4B-05/06, P6-07)

The fleet work-sharing machinery. When a dynamic template with
`allocate` fires, the supervisor emits `ALLOC_BEGIN` with an
allocation-instance id (`aid`); `CSvAlloc` then coordinates bids,
assignment and claims over `sys.alloc.*` bus envelopes, and
`CSvTakeover` tracks per-sector lane progress and re-assigns orphaned
sectors. Both are transport-free — all traffic goes out through
injected hooks, all activation through `activate`/`withdraw` hooks;
called under the supervisor's lock.

Wire (1090 envelope names, broadcast to the fleet binding):

- `sys.alloc.bid` {aid, party, pos, bat, cur_prio, idle, al_used, t}
- `sys.alloc.assign` {aid, prec, coord, bidset, bidset_hash, region,
  sectors:[{index, poly, party, layer, layer_alt}]}
- `sys.alloc.claim` {aid, index, party, bidset_hash} (+ part:"remaining"
  on a takeover claim)
- `sys.alloc.release` {aid, index, party, done, reason}
- `sys.alloc.progress` {aid, index, party, done, total, t, complete?}

## Files

| File | Contents |
|------|----------|
| sv_alloc.hpp/.cpp | `CSvAlloc` — the per-aid state machine + `SvAllocHooks` |
| alloc_assign.hpp/.cpp | `svAllocAssign` — the deterministic assignment (pure) |
| alloc_progress.hpp/.cpp | the pure progress/takeover decision helpers |
| sv_takeover.hpp/.cpp | `CSvTakeover` — sector progress + orphan takeover |

## sv_alloc — CSvAlloc

One state per `aid`: `BIDDING → (assign accepted) → CLAIMED → ACTIVE →
DONE` (DONE outcome: not_selected | lost | error | done).

- `SvAllocState` — aid, mission_id, instance_key ("mid|eid"), trigger
  event, alloc spec, bid table, accepted assign, sector claim, phase.
- `SvAllocHooks` — injected plumbing: `inst_ctx`, `alt_layers`,
  `reserved` + `al_used` (P4B-07 altitude layers), `now_fleet_ms`,
  `publish`, `journal`, `activate`, `withdraw`, `active_mission`,
  `approval_pending`, `self_party`, `flight_capable`, `sector_done`.
- API: `bind`, `onBegin` (idempotent — a second begin for an aid is
  ignored), `onEnvelope` (sys.alloc.* dispatch: bid/assign/claim/
  release), `onTick` (coordinator deadlines, the deterministic
  fallback, activation retries, orphan merge, state pruning),
  `releaseSector` (P6-07 operator release — voluntary release, mission
  withdraw, DONE/"released"), `reset`, `activeLayer` (roster "al"
  field), `states`.
- Internals: `onBid`/`onAssign`/`onClaim`/`onRelease`,
  `acceptAssign`, `loseClaim`, `publishRelease`, `runAssign` +
  `evalRegion`, `sendOwnBid`, `bidWindowMs`/`expectedBidders`/
  `bidCapMs` (GL-0029 bounded bid wait), `mergeOrphans` (envelopes that
  arrived before their ALLOC_BEGIN), `pruneStates`, `journalLine`.

## alloc_assign — svAllocAssign (pure)

`svAllocAssign(input)` → `SvAllocResult` {ok, error, assign}: the
deterministic `sys.alloc.assign` body every participant must agree on.
Bids sort by party id; up to `n = min(max_n, bids)` winners rank by
idle first, then lower current priority, then higher battery, then
party id. The region (∩ clip) splits into n sectors via the
`sector_split` generator; a Hungarian/Munkres pass picks the
minimum-cost pairing (bidder pos → nearest sector corner, cm) with a
deterministic secondary tiebreak. P4B-07: when `alt_layers.count` is
declared, sector j takes the j-th FREE layer (0..count−1 minus
role-reserved minus in-use `al_used`); fewer free layers than n shrinks
the assignment (`layer_limit` in the output). TS twin
(`alloc/assign.ts`) pinned by `alloc_vectors.json`.

## alloc_progress — pure takeover decisions

- `svAllocTakeoverDelayMs(rank)` — rank 1 claims at once; rank r waits
  5·(r−1) s; −1 = not a candidate.
- `svAllocLaneIdFromTag(tag)` / `svAllocLaneEnd(tag)` — 'lane3_a' →
  (3,'a'); −1/'\0' for transit/post/non-lane tags.
- `svAllocDoneUnion(a, b)` — merged lane-id set (sorted array union).
- `svAllocProgressMerge(table, p)` — merge one sys.alloc.progress into
  table[aid][index]: per-party staleness (`src[party]` newest accepted
  `t`), `done` unions, `complete` ORs, `total` keeps max.
- `svAllocRankCandidates(candidates, first_lane)` — rank by distance to
  the first remaining lane's nearer end; no position sorts last, ties
  by party id.
- `svAllocClaimWins(claim, current)` — 'remaining' beats plain; among
  same-kind claims the lower party id wins.
- `svAllocReleaseAccept(p, owner, by_gcs)` — an owner's own release
  always counts; `by_gcs` marks the P6-07 operator override; anything
  else is ignored.

## sv_takeover — CSvTakeover

Sits beside `CSvAlloc`, shares its wire envelopes:

- Publishes `sys.alloc.progress` while our sector mission runs (a lane
  is done once its second endpoint's MISSION_ITEM_REACHED arrives —
  'lane<k>_a'/'lane<k>_b' tags), throttled to one emit per 10 s per
  sector; the final emit carries `complete:true`.
- Publishes `sys.alloc.release` for every non-completion sector end
  (handler rtl/land, operator stop, fault, activation abort) with the
  conservative done list + reason.
- Orphans: a claimed sector whose owner is roster-LOST (never merely
  STALE), a valid release (owner, or `by_gcs`), or a 1094 `rebind`
  (MP-0496 — `onPartyReplaced` orphans the swapped-out party's sectors
  with reason `"replaced"`, no LOST wait). Rank-1 claims at once, rank r
  after its delay, cancelled by any seen claim.
- The winner adopts the template: the queued 'activate' command asks
  the supervisor to instantiate with the orphan's alloc preserved and
  `gen.params.skip_lanes = done`; journals "TAKEOVER <aid>:<index>
  lanes <n>" once activating.

Records: `SvTkoCommand` (the deferred-command queue: publish/journal/
activate/withdraw), `SvTakeoverHooks` (posture/fleet snapshots,
template + lane geometry, publish, alloc states), `Sector` (orphan
bookkeeping: claim, owner, orphan_ms, claimants, resolved, we_claimed),
`Own` (our sector: inherited ∪ own done sets, lane end masks, emit
pacing).

API: `bind`, `noteProgress`/`noteClaim`/`noteRelease` (wire inputs),
`onPeerLost`/`onPeerBack`, `onPartyReplaced` (MP-0496 rebind orphan),
`onSelfOnline`/`onSelfReturn` (reconnect +
post-restore), `onReached` (lane endpoints), `onTick`,
`takeCommands()` (the supervisor drains + executes under the lock),
`sectorDone` (the conservative release snapshot), `orphanPending`,
`ownInstanceKey`, `reset`, `stateJson`/`restoreState`.

Internals: `emitProgress`/`progressPayload`/`emitRelease`,
`checkMoot` (P4B-12 — a claimant's report may moot our takeover),
`endReason` (end-of-mission classification), `checkOwnClaim` (a foreign
'remaining' win stands us down), `claimOrphan`/`adoptOrphan`,
`resolveOrphan`, `rankOrphan`, `remainingCount`, `syncOwn`,
`keyOf`/`sector`/`ownByKey`/`ownOfSector`.
