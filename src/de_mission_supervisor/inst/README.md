# inst/ — template instantiation (P4B-04)

Turns a compiled `SvTemplate` into a `SvDynamicSegment` (FC items +
manifest rows + hash) at trigger time — the pure pipeline the nav
core's `beginTemplateActivation` wraps. TS twin: webclient
`src/js/core/mission/instantiate.ts`; both pinned by
`src/test/fixtures/inst_vectors.json` — same skip reasons, same error
strings, same canonical-JSON hash. Namespace:
`de::mission_supervisor::inst`.

Pipeline order (errors journal the named code, never FAULT):

1. `when` — false → skip 'when'; expression error → 'when_error'
   (EXPR_ERR).
2. `once_per` — key already used this run → skip 'once' (ONCE_SKIP).
3. `precheck[i]` — not true → skip 'precheck' (index i).
4. `approval` — not "auto" → skip 'approval' (APPROVAL_REQUIRED).
5. `gen` — params evaluated (`${…}` against ctx), then
   `geoGenerate`; failures → 'EXPR_ERR …' | 'GEN_ERR …'.
6. `map` — GenItem → `SvFcItem` (Phase-1 encodings; 'here' = the
   vehicle position at instantiation; accept default 5 m), then
   post_items.
7. `rows` — 'gen.*' seq rows + each_point 'action' at_seq rows on
   every wp/loiter + post_rows shifted behind.
8. `hash` — "sha256:" + SHA-256 over the canonical items JSON.

## Functions

Canonical JSON / expression eval:

- `svCanonicalJson(v)` — sorted keys, no whitespace, JS number/string
  semantics (byte-exact with the TS twin); never throws.
- `svInstEvalTemplateExpr(src, ctx)` — evaluate one template field
  ("${…}" inner text, or a bare string).
- `svInstExprErr(r)` — 'EXPR_ERR <code> <path>' journal form.
- `svInstEventTid(event)` — the target id an envelope names (payload
  "tid", else envelope "tgt").

Trigger gate (shared by nav core + sensor lane, X3):

- `svInstOnceKey(trig, mission, ctx)` — the once_per dedup key:
  TARGET `"<mission>|target|<tid>"`, EVENT `"<mission>|event|<eid>"`,
  RUN `"<mission>|run"`.
- `SvTrigGate` / `SvTrigGateResult` — PASS | WHEN_FALSE | WHEN_ERROR |
  ONCE_USED (+ expr error, once_key).
- `svTriggerGate(trig, mission, ctx, used_once)` — evaluate `when` +
  `once_per`; the caller owns the key set and the journal.

GenItem → FcItem mapping:

- `svInstGenToFc(gen_item, ctx)` — one generated item → its FC item
  ('here' resolves to ctx.self.pos; LAND alt is 0; never throws).
- `svInstGenKind(gen_item_kind)` — the manifest kind ('gen.*').
- `svInstIsActionAnchor(kind)` — each_point actions anchor on
  MISSION_ITEM_REACHED kinds (wp|loiter_turns|loiter_time).

The pipeline:

- `SvInstResult` — {ok, skip ('when'|'when_error'|'once'|'precheck'|
  'approval'), index, error, segment, once_key, warnings,
  near_at_climb} (P4B-07: peers horizontally near the climb-first
  transit — the caller journals SEP_NEAR_AT_CLIMB per entry).
- `svInstantiate(mission, tmpl, ctx, used_once)` — the full pipeline;
  never throws.

Injection + serialization:

- `svInjectDynamicSegment(pkg, seg)` — append items to `fc_items`,
  rebase segment-relative rows into `rows`, register a synthetic
  `SvMission` (`is_dynamic`, instance key, hash); rebuilds the package
  indexes. Deterministic: `seg_start = fc_items.size()+1`.
- `svDynamicSegmentToJson` / `svDynamicSegmentFromJson` — the run-file
  form ({mis,ikey,base,hash,ev,items,rows}; segment-relative rows).
- `svFcItemToJson` / `svFcItemFromJson` — `SvFcItem` ↔ the package
  wire form `{c,ft,mv:[7]}`.

MAVLink constants used by the encodings: NAV_WAYPOINT 16,
NAV_LOITER_TURNS 18, NAV_LOITER_TIME 19, NAV_LAND 21, NAV_TAKEOFF 22,
FRAME_GLOBAL_RELATIVE_ALT 3, `INST_DEFAULT_ACCEPT_M` 5.
