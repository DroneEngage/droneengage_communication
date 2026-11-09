# approval/ — the pending-approvals state machine (P4B-09)

Physical actions are approval-gated: template/mission activations,
ground launches and hold-anchored payload actions raise a request the
GCS answers through an addressed `sys.approval` decision. This module
owns the pending table and the deadline rules — pure, no IO. The IO
shell ([../sv_supervisor_parts/](../sv_supervisor_parts/README.md),
`sv_supervisor_approval.cpp`) raises requests from core `APPROVAL_REQ`
commands, feeds decisions/ticks and runs the continuations.

Policies (de.package/2.3 `approval` field):

- `"auto"` — no request at all (never reaches this table).
- `"operator"` — a GCS approves or denies; silence past `timeout_s`
  denies (params.approval_timeout_s, default 120).
- `{auto_with_veto: s}` — auto-grants s seconds after the raise unless
  a GCS denies first.

All timers run on the vehicle's monotonic clock; fleet ms only stamps
`t_req` for display. `launch` kind is never auto — the shell guards
that before a request is raised.

## Types

- `SvApprovalKind` — ACTIVATE | LAUNCH | ACTION;
  `svApprovalKindName()`.
- `SvApprovalPolicy` — OPERATOR | AUTO_VETO.
- `SvApprovalSpec` — the parsed `approval` field (`is_auto`, policy,
  veto_s); `svParseApprovalSpec` — malformed degrades to OPERATOR
  (fail-closed).
- `SvApprovalRequest` — one pending request: req id, kind, mission,
  policy + deadline, continuation payload (what re-enters the core on
  grant), once_key, dedup key.
- `SvApprovalOutcome` / `SvApprovalResolution` — a resolved request:
  granted | denied | timeout + the stored continuation for re-entry.

## CSvApproval

- `raise(r, is_new)` — register a request (caller mints the req id); a
  non-empty `dedup` matching a pending request returns that one
  instead (the same trigger re-firing never doubles the GCS queue).
- `decide(req, decision, by, out)` — a sys.approval decision resolves a
  pending request; false for unknown/duplicate ids (a GCS resend while
  the row lingers is a duplicate, not an error).
- `resolvedRecently(req)` — req resolved already this boot (resend
  suppression).
- `tick(now_ms, out)` — self-resolutions due now: veto grants +
  operator timeouts, one entry per request.
- `pendingJson(now)` — the 1087 "approvals" array in raise order.
- `find`, `empty`, `hasPendingFor(mission)`, `clear` (run end /
  package unload — pending requests die with it).
