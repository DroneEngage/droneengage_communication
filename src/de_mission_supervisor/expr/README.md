# expr/ — DE-EXPR/1, the `${…}` expression language (P4B-02/03)

A tiny, safe, deterministic expression language for `${…}` values in
de.operation/2 documents: no loops, no user functions, no side effects,
bounded size/depth. Hand-written recursive descent — no eval, no regex
parsing. Every failure is a result (`{ok:false, error:<code>,
path:"src:<offset>"}`), never an exception.

TS twin: webclient `src/js/core/mission/expr/expr.ts`
(spec `EXPR.md`). Both are pinned by the shared conformance vectors
(`src/test/fixtures/expr_vectors.json`, synced by `sync_fixtures.sh`) —
same error codes, same round-half-even, same -0 normalization, same
code-point string order. Namespace: `de::expr`.

## de_expr.hpp / de_expr.cpp — the core

Limits (EXPR.md §4): `EXPR_MAX_SRC_BYTES` 512, `EXPR_MAX_DEPTH` 32,
`EXPR_MAX_NODES` 256, `EXPR_MAX_ARGS` 16, `EXPR_MAX_EQ_DEPTH` 64.

- `ExprError` — the closed error-code set: Length, Syntax, Depth,
  Nodes, Args, Type, DivZero, Overflow, Domain, Arity, UnknownFunction,
  NotImplemented, Limit, Internal; `exprErrorName()` maps to the wire
  string.
- `ExprKind` — Num, Str, Bool, Null, Name, Arr, Member, Index, Un, Bin,
  Call.
- `ExprNode` — one AST node: kind, source offset `pos` (error paths),
  literal slots (num/boolean/text/index), `depth` (assigned at parse).
- `ExprParseResult` — {ok, ast, error, path}.
- `ExprResult` — {ok, value (Json), error, path}.
- `ExprBuiltinFn` / `ExprBuiltinCtxFn` / `ExprBuiltinDef` — a built-in's
  implementation signature + arity range. A context-aware built-in also
  receives the evaluation context (MP-0520 world queries).

API:

- `parse(src)` — source text → AST; never throws.
- `eval(ast, ctx)` — evaluate against a context object; never throws.
- `roots(ast)` — sorted unique context roots the expression reads
  (bare identifiers).
- `isExpr(v)` — the `${…}` surface form: a string starting "${" and
  ending "}".

## de_expr_geo.hpp / de_expr_geo.cpp — geo built-ins

`geoBuiltinDef(name, def)` — fills `def` with the geo built-in's
signature + stub when `name` is one; false for non-geo names. The geo
calls — `dist`, `bearing`, `offset`, `square_around`, `circle_poly`,
`area_m2`, `centroid`, `contains`, `footprint_spacing` — evaluate their
arguments, are arity-checked against the closed signatures, and call
the geo core ([../geo/](../geo/README.md)). A `geo` argument is a
`[lat,lng]` or `[lat,lng,alt]` array; a polygon is an array of geo.
Bad shapes → `type`; out-of-range numbers → `domain`. Outputs round to
1e-7 deg / 0.01 m (TS twin `exprGeo.ts`).

MP-0520 adds the context-aware world built-ins `nearest_target_dist` and
`surface_contains`. They read only `ctx.self.world` data, never operation
parameters (D-0212), and missing or malformed facts evaluate to `null`.

## Who calls it

- [../inst/](../inst/README.md) — template `when`/`precheck`/`once_per`
  gates and `${…}` params inside `gen`/`each_actions`.
- `CSupervisorCore`/`CSensorLane` — trigger gates (`when`) share the
  same instantiation ctx `{event, target, self, op}`.
