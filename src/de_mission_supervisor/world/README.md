# world/ — the shared world model (P4A-08, P4B-08)

Every vehicle (and the GCS) builds the same target table from the same
inputs: **D** = detection events (a fleet event whose declaration
carries `"target": "<class>"`, payload `pos` + optional
`unc_m`/`radius_m`/`conf`) and **O** = operator decisions (1093
DE_WORLD ops). A target is a cluster of detections of one class; its
id, fused position, uncertainty and confidence are a pure,
order-independent function of those sets — so every copy converges
without replicating the table itself.

`wm_core` is pure (TS twin: webclient
`src/js/core/mission/worldModel.ts`; both are pinned by
`src/test/fixtures/wm_vectors.json`). `wm_model` owns the mutable state
— not thread-safe; the supervisor holds the lock.

## wm_core.hpp / wm_core.cpp — pure core

Types:

- `WmState` — Candidate | Confirmed | Dismissed | Served;
  `wmStateName`, `wmStateParse`.
- `WmDetection` — one accepted target-declared event: id (envelope
  uuid, the dedupe key), target_class, fleet_ms, lat/lng,
  uncertainty_m, confidence, source_party, trk (MP-0216: detections
  sharing (src, trk) are one track — they cluster however far it
  moved), origin_ms (receiver-local instant for auto_with_veto),
  fact_sequence + event_name + payload (the P4F-03 replay copy).
- `WmDecision` — a 1093 operator op {tid_ref, st, t, by, q}.
- `WmServesMark` — an event whose declaration carries "serves".
- `WmPolicy` / `WmPolicyKind` — per-class confirm policies
  (pkg.confirm): OperatorConfirm | Auto | KSourcesWithin |
  AutoWithVeto; `wmPolicyFromConfirm` parses one pkg.confirm entry
  (unreadable → operator_confirm, fail-safe).
- `WmClock` — the instants auto_with_veto evaluates against.
- `WmTarget` — a table row: target_id (the earliest member's (t,id)),
  target_class, fused lat/lng (inverse-variance weighted),
  uncertainty_m, confidence, state, state_by ("operator"|"serves"|
  policy kind — feeds WM_STATE journal lines), veto_clock
  (auto_with_veto only: "fleet"|"local"), member_detection_ids,
  member_sources, coarse (DE-0006 convergence flag).
- `WmConfig` — merge_min_m, min_unc_m, convergence knobs (DE-0006: a
  cluster under `WM_CONVERGE_MIN_MEMBERS` members or
  `WM_CONVERGE_MIN_SPAN_S` fleet span is "coarse" and reports
  `WM_COARSE_UNC_M`).
- `WmDiff` — the event-driving diff: added (→ sys.target_new), updated
  (→ sys.target_update), stateChanged (→ sys.target_state), removed,
  `previous_target_ids` (re-key/merge lineage — clusters are matched
  by shared members, never by tid, so a merge is an update not a second
  target_new).

Functions:

- `wmDistM` — equirectangular distance (identical op order to the TS
  twin).
- `wmDetectionFromEvent(p, id, src, t, cls, out, accepted)` — build a
  detection from an envelope payload + declaration class; rejects a
  payload naming a different "class" (a "person" target never fuses a
  car); `accepted` restricts to the declaration's label list.
- `wmCompute(detections, decisions, cfg, tombstones, policies, clock,
  serves)` — cluster + fuse + apply decisions/serves/policies → sorted
  target table. Tombstoned (capped-away) detections still anchor
  decisions to the cluster they would join.
- `wmDiff(prev, next)` — the table diff.
- `wmDigestInput(targets)` — the roster "wm" digest input
  (tid:state:member_count lines; both sides hash this exact string).
- `wmCapDropIds(detections, max)` — the detection-cap policy: oldest by
  (t, id) out — a set function, so every node keeps the same set.
- `wmDetLess` — the (t, id) order (t=0 sorts last).

Constants: `WM_EARTH_R_M` 6378137, `WM_MERGE_MIN_M` 25,
`WM_MIN_UNC_M` 3, `WM_MAX_DETECTIONS` 20000, `WM_MAX_TOMBSTONES` 50000,
`WM_CONF_MAX` 0.999, `WM_UPDATE_FACTOR` 0.5, `WM_DEFAULT_UNC_M` 50,
`WM_DEFAULT_CONF` 0.5, `WM_CONVERGE_MIN_MEMBERS` 3,
`WM_CONVERGE_MIN_SPAN_S` 30, `WM_COARSE_UNC_M` 300.

## wm_model.hpp / wm_model.cpp — CWorldModel

The mutable store the supervisor owns: detections + decisions + serves
for the live run, dedupe sets, the previous table (diff base) and
serialization.

- `noteDetection(d)` — store a detection (dedupe: envelope id); false =
  duplicate or tombstoned id.
- `noteDecision(d)` — store a 1093 decision (dedupe:
  tid_ref|st|t|by|q).
- `noteServes(mark)` — store a serves mark (dedupe: envelope id).
- `noteTombstone(id)` / `restoreTombstone(d)` — cap-drop / log-replay
  tombstones (resend rejection + decision anchors).
- `recompute(clock, dropped_ids)` — enforce the cap (dropped ids out
  for WM_CAP journaling), run wmCompute, diff against the previous
  table, replace it → `WmDiff`.
- `vetoPending()` — a candidate sits inside an auto_with_veto window
  (the supervisor re-evaluates every tick; time alone moves it).
- `targets()`, `detections()` (+ tombstones) — the live table and the
  P4F-03 replay source.
- `updateEmitDue(tid, now)` — the sys.target_update rate limit
  (≤ 1/s/tid).
- Persistence: `toJson`/`restoreJson` (run-file "wm" block —
  {d,o,x} sets; recomputes on restore so a reboot converges to the same
  digest), `logRecords` (compaction: the d/x/o log lines),
  `detectionJson`/`decisionJson`/`servesJson` + `FromJson` pairs for
  the append-log records.
- `configure(cfg)` / `configurePolicies(policies)` / `config()`.
