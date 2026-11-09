# launch/ — launch grants + launch decisions (P4F-05)

The controlled-launch authorization layer. A launch grant binds one
unit, one run and one launch-envelope hash: it arrives only through a
1094 `authorize`, and leaves through `revoke_launch`, a run/engine
transition, expiry, or a reboot/package change detected at restore.
Both files are pure — no IO, no clock; the shell feeds `now_ms` and the
bound binding, does the file writes and journals the results.

## sv_launch_grant — CSvLaunchGrant

The vehicle-side grant store. States: `NONE → VALID → VOID | USED`; a
newer valid grant replaces the live one (uses reset, the replaced one
journals VOID replaced).

- `SvGrantState` — NONE | VALID | VOID | USED.
- `SvLaunchGrantRecord` — the 1094 grant object: id, role, party (the
  unit it is for), envelope_hash, valid_for_s, max_launches, by,
  gcs, sender (the authenticated decider of record), accepted_mono_ms,
  uses.
- `SvGrantCtx` — the shell-side facts an authorize checks against
  (bound run, self party, package role/envelope hash, envelope
  bounds, the `sv_allow_auto_launch` site switch).
- `SvGrantResult` — one call's outcome: ok, changed (→ {a:"grant"}
  reply + status dirty), why (wire-stable), journal line.

API:

- `accept(grant, ctx, now)` — 1094 authorize → accept or reject; every
  reject names `why`.
- `voidGrant(why)` — void the current grant (revoked | abort |
  re_prepare | run_end | fault | expired | new_boot |
  package_changed).
- `revoke(grant_id)` — {a:"revoke_launch"}: current → revoked; another
  id → rejected `unknown_grant`.
- `use(now)` — arm ok → consume one use; `uses == max_launches` flips
  to used.
- `tick(now)` — expiry check → void("expired") past
  accepted + valid_for_s.
- Queries: `state`, `stateName` (none|valid|void|used), `current`,
  `leftS` (seconds left, floored at 0 — the GCS shows it verbatim),
  `usesLeft`, `id8` (display prefix), `voidWhy`.
- Persistence: `serialize(now, boot, pkg_hash, run)` (the
  de_launch_grant.json content while valid — written on accept/void/
  use and every 60 s) and `restore` (same boot: fold elapsed; different
  boot → void("new_boot"); run/pkg/envelope mismatch →
  void("package_changed")).

## sv_launch_decide — provenance + pre-arm + route check

- `SvLaunchEnvelope` — the flattened package.launch.envelope:
  sources, missions, area polygon, max_alt_m, max_range_m,
  max_flight_s, min_bat, speed_mps, valid_for_s, max_launches;
  `svLaunchEnvelopeFromJson` parses it (false on a malformed polygon →
  the package behaves as "no launch envelope").

Provenance (who may pull this trigger):

- `SvTrigKind` — BUS | BUS_RELAY | GCS_FIRE | GCS_BUS | MANUAL |
  WORLD | SELF | LEGACY.
- `SvLaunchTrigger` — the classified trigger: kind, src, rl, event
  name, src/rl GCS flags, wm_state_by, wm_member_sources.

Decision:

- `SvLaunchDecision` — NO_GRANT (the P4B-09 path runs byte-identical)
  | GRANTED | REFUSED (falls back to the normal live approval with
  reasons — never a dead end).
- `SvLaunchVerdict` — decision + deterministic reason list.
- `svLaunchTriggerDecision(state, env, mission, prov_reasons, bat_pct,
  site_min_bat)` — the pre-approval check: VALID + provenance +
  mission-in-envelope + battery ≥ max(env.min_bat, site_min_bat).

Route check:

- `SvLaunchRouteResult` — ok, reasons (area/frame/alt/range/<cmd>/
  time), est_s (the 1.2× flight-time estimate).
- `svLaunchRouteCheck(env, items, home)` — checks compiled FC items
  against the envelope: positional items inside the polygon (boundary
  inclusive), global/relative-alt frame, alt ≤ max_alt_m, distance
  home→item ≤ max_range_m; lat==lng==0 means "here", RTL is a leg
  home; LOITER_UNLIM/DO_JUMP/unknown NAV refuse; DO_CHANGE_SPEED
  lowers the leg speed. est = climb + legs/speed + loiter terms +
  return + descent; est×1.2 ≤ max_flight_s.
