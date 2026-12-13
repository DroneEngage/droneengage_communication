# de_mission_supervisor — the Mission Supervisor (v2 mission engine)

The v2 mission engine inside `de_comm`. It loads a compiled `de.package/2`
mission package, flies its missions on the flight controller through the
nav adapter (`de_mavlink`), supervises triggers, gates, branches and
actions, and coordinates fleet-wide operations between units.

`CSupervisor` is a process singleton. `main.cpp` calls `init()` after the
config loads and `uninit()` at shutdown. `de_comm` has two mission modes:

1. **v2 package.** While a v2 package is loaded (`isV2()`), the supervisor
   owns the mission.
2. **FC-only mission.** A tool outside DE (for example Mission Planner over
   MAVLink) writes an ordinary mission to the FC. DE can see the waypoints,
   but it does not sync events or insert waits. The supervisor detects the
   write as `fc_mission_changed`. It faults a live run and unloads an idle
   package.

`shouldBlockServerMessage` always drops the removed v1 uploads (1046/1075)
at the server pre-gate.

## Architecture

Pure core / IO shell split:

- **Pure code** — no sockets, no files, no wall clock, no globals —
  makes every decision and is unit-testable. Each input method takes
  values (callers pass monotonic ms) and returns `std::vector<SvCommand>`.
- **The IO shell** (`CSupervisor`) owns everything the core must not
  touch: sockets, the package/run/journal files, module-command dispatch
  and a 10 Hz tick thread. It executes the returned commands *after*
  releasing the lock, because execution calls back into de_comm
  (module forwarding, GCS send) and may re-enter the core
  (`EMIT_EVENT → onEvent`).

Threading: one `std::recursive_mutex` (`m_lock`) guards the core and run
state. Every public input follows the same pattern:
`{ lock; cmds = m_core.onX(...); } execCommands(cmds);`.

State machines:

- engine: `NO_PACKAGE → READY → RUNNING ⇄ PAUSED → COMPLETED | STOPPED`;
  `FAULT` from any state.
- mission (only while RUNNING/PAUSED): `ACTIVATING → ACTIVE → ENDING`;
  `CONTINGENCY` when the FC drives a timeout/backstop itself.

Two lanes run side by side per run:

- **nav lane** (`CSupervisorCore`) — flight missions on the FC.
- **sensor lane** (`CSensorLane`) — up to `SV_SENSOR_SLOTS` (4)
  concurrent step-program missions (do/gate/branch/emit/perceive/track)
  that never touch the FC.

## Wire interface

GCS ↔ unit (through the comm server):

| Type | Name | Use |
|------|------|-----|
| 1085 | DE_Package_Upload | package upload (`ms`) |
| 1086 | DE_Supervisor_Action | operator actions (`ms.a`: start/stop/pause/...) |
| 1087 | DE_Supervisor_Status | status push (state, wait, rel, seen, sep, launch, approvals, aerr) |
| 1088 | DE_Supervisor_Journal | journal pages + retained-run listing |
| 1090 | DE_EVENT | fleet event envelope |
| 1091 | DE_EVENT_ACK | ack batches |
| 1092 | DE_ROSTER | presence/roster beacons |
| 1093 | DE_WORLD | operator target decisions |
| 1094 | DE_OP_CONTROL | two-phase fleet deploy (prepare/start/abort/status/release/authorize/revoke_launch) + live amend (amend/commit, MP-0492) |

Intermodule (local UDP bus, sender key `de_comm_sv`):

| Type | Name | Direction |
|------|------|-----------|
| 6540 | NAV_ADAPTER_ACTION | out → de_mavlink (load/goto/mode/hold/upload_start/guided/launch/check/unload) |
| 6541 | NAV_ADAPTER_STATUS | in ← de_mavlink (hello/mode/health/current/reached/guided/hold/results) |
| 6542 | MODULE_CAPABILITIES | in ← modules (capability adverts → the registry) |
| 6543 | CAPABILITY_INVOKE | out → owning module |
| 6544 | CAPABILITY_RESULT | in ← module |
| 6545 | MODULE_STATE | in ← module |

Also: 1025 geofence hit (feeds the `geofence` handler), 1061
Sync_EventFire (unit-local only after GF-02 — events cross units only on
the 1090 fleet bus), 9005 pong / 9007 connected (fleet-clock samples),
1046/1075 v1 mission uploads (always blocked).

Persisted files: `de_package_file` (loaded package), `de_run_file` (live
run state; renamed `*.last.json` on a terminal run), `de_journal_dir`
(`<run>.log` per run + `<pkg-hash>.pre.log` pre-run sink),
`de_launch_grant.json` (next to the run file), the world-model log
(`<run>.wm.log` append/rewrite records).

## Root files

| File | Contents |
|------|----------|
| [sv_types.hpp](#sv_typeshpp) | the whole data model (package, missions, rows, states) |
| [sv_commands.hpp](#sv_commandshpp) | `SvCommand` — what pure code returns to the IO shell |
| [sv_core.hpp/.cpp](#sv_corehpp--sv_corecpp) | `CSupervisorCore` — the nav-lane engine (pure) |
| [sv_supervisor.hpp/.cpp](#sv_supervisorhpp--sv_supervisorcpp) | `CSupervisor` — the IO shell singleton |
| [sv_supervisor_parts/](sv_supervisor_parts/README.md) | the `CSupervisor` implementation split by concern |
| [sv_sensor_lane.hpp/.cpp](#sv_sensor_lanehpp--sv_sensor_lanecpp) | `CSensorLane` — the sensor-mission lane (pure) |
| [sv_evidence.hpp/.cpp](#sv_evidencehpp--sv_evidencecpp) | `CSvEvidence` — the per-run fact store |
| [sv_cond.hpp](#sv_condhpp) | `svEvalCond` — gate-condition evaluator (header-only, pure) |
| [sv_action_dispatch.hpp/.cpp](#sv_action_dispatchhpp--sv_action_dispatchcpp) | capability-invoke dispatch planner + invoke tracker |
| [sv_action_bridge.hpp/.cpp](#sv_action_bridgehpp--sv_action_bridgecpp) | legacy (Phase-2) action bridge |
| [sv_package_model.hpp/.cpp](#sv_package_modelhpp--sv_package_modelcpp) | `svPackageFromJson` — package parser |
| [sv_package_io.hpp/.cpp](#sv_package_iohpp--sv_package_iocpp) | hashing, capability→class map, event names, atomic write |
| [sv_package_file.hpp](#sv_package_filehpp) | `SvPackageFileGuard` — package-file rollback |
| [sv_journal_store.hpp](#sv_journal_storehpp) | retained journal files: list/page/prune |
| [sv_fences.hpp](#sv_fenceshpp) | `svPlanFenceInstall` — package geofence install |
| [sv_op_control.hpp](#sv_op_controlhpp) | 1094 DE_OP_CONTROL parse/schedule/reply helpers |
| [sv_roster_rate.hpp](#sv_roster_ratehpp) | congestion-scaled roster send rate |
| [sv_sep.hpp/.cpp](#sv_sephpp--sv_sepcpp) | the separation monitor's pure decisions |

Subfolders (each has its own README):

| Folder | Contents |
|--------|----------|
| [bus/](bus/README.md) | the 1090/1091/1092 fleet event bus: envelopes, dedupe/ordering, delivery/acks, roster, fleet clock, fact sync |
| [world/](world/README.md) | the shared world model: detections → targets, operator decisions, serves |
| [expr/](expr/README.md) | DE-EXPR/1 — the `${…}` expression language + geo built-ins |
| [geo/](geo/README.md) | geo core (ENU projection, polygon math) + mission generators |
| [inst/](inst/README.md) | template instantiation → dynamic segments |
| [alloc/](alloc/README.md) | sector allocation state machine + deterministic assignment + takeover |
| [approval/](approval/README.md) | the pending-approvals state machine |
| [launch/](launch/README.md) | launch-grant store + provenance/pre-arm/route decisions |

---

## sv_types.hpp

Pure data model — no IO. Mirrors the webclient package model
(`src/js/core/mission/types.ts`): `fc_items[]` (seq = index+1),
`missions{}`, `manifest[]` rows, run-time states.

Enums and state names:

- `SvEngineState` — NO_PACKAGE/READY/RUNNING/PAUSED/COMPLETED/STOPPED/FAULT;
  `svEngineStateName()`.
- `SvMissionState` — NONE/ACTIVATING/ACTIVE/ENDING/CONTINGENCY;
  `svMissionStateName()`.
- `SvTriggerType` — OP_START/MANUAL/EVENT.
- `SvOncePer` — NONE/TARGET/EVENT/RUN: the `once_per` dedup scope.
- `SvSensorStepKind` — DO/GATE/BRANCH/EMIT/PERCEIVE/TRACK.
- `svHelloNeedsRecheck(hello, has_pkg, st, resync, recheck)` — MP-0212:
  does a nav-adapter hello with `v2:false` need an FC mission re-check.

Records:

- `SvTrigger` — type + event + `when` (`${…}` gate) + `once_per`.
- `SvFcItem` — one ArduPilot mission item (MAV_CMD, MAV_FRAME, 7 params).
- `SvRow` — one manifest row: `seq` (a real FC item) or `at_seq`
  (emit/action directive anchored to an FC item, `anchor_on` =
  "start"|"reached"); `extra` carries kind-specific fields; typed
  getters `extraString/extraInt/extraNumber/hasExtra`.
- `SvSensorStep` — one sensor-mission step (`k` = do/gate/branch/emit/
  perceive/track, with timeout/on_error/on_timeout/event/then/else/
  payload/when/cond/max_age_s).
- `SvTrackLockTarget` — MP-0217: where a TRACK step locks (party, trk,
  cls, cam).
- `SvExitAction` — a mission `on_exit` action `{do, with}`.
- `SvMission` — trigger, priority, FC segment `[seg_start..seg_end]`
  (-1/-1 = no segment), end_state, backstop, sensor fields (steps,
  claims, on_exit, repeat_min_s), dynamic-instance fields.
- `SvTemplate` / `SvTemplateAction` — a compiled template (de.package/2.3):
  trigger, precheck, approval, allocate, transit, gen_type/gen_params,
  each_point actions (MP-0519: plus dispatch-time action prechecks on
  de.package/2.7), post_items/post_rows, end_state.
- `SvDynamicSegment` — one instantiated template: items + rows + hash +
  trigger_event + warnings; seqs become package-relative at injection.
- `SvFrame` — one preemption-stack entry: mission, resume_seq,
  activation_no, activation-scoped fired_rows/hold_acted/last_reached,
  trigger_event.
- `SvEventMeta` — fleet metadata riding a delivered event (src, role,
  fleet t, target id, envelope id + age, fact seq fq, relay rl, via).
- `SvEventSeen` — one latched occurrence (world-model seed; persisted in
  the run file); `svEventSeenJson()` is the shared {n,src,role,at,t,tgt,
  p,eid,rl,via} wire/log form.
- `SvReleaseCause` — SG-05: the exact cause of the last gate/branch
  release (1087 "rel" block); `svReleaseCauseSuffix()`,
  `svReleaseStatusJson()`.
- `SvActionError` — MP-0268: the last refused supervisor action (1087
  "aerr" block; journaled "REFUSED <a>: <text> by <sender>").
- `SvPhase` / `SvOpEnd` — fleet.phases[i] (enter_on) and fleet.end
  (on events → per-role then policy).
- `SvPackage` — the compiled per-vehicle package (de.package/2): hash,
  op/role/vehicle_type, operation_hash, fleet JSON + typed phases/op_end,
  required_caps, fc_items, missions, rows, events, handlers, fences,
  templates, area/alt_layers/confirm/params, role_start/auto_launch,
  launch block, role_layer/reserved_layers. Methods: `buildIndexes()`,
  `rowBySeq()`, `rowsAnchoredAt()`, `missionOfSeq()`, `rowAt()`,
  `hasSensorMissions()`, `hasFlightMissions()`, `isStickyEvent()`,
  `isTargetEvent()`, `eventTtlS()`, `declaresEvent()`. The copy
  ctor/assign rebuild the index pointers (they point into the package).

Constants: `SV_SENSOR_SLOTS` (4), `SV_RESTORE_SERIAL_SKIP` (64),
`SV_STACK_MAX` (8), `SV_PAUSED_QUEUE_MAX` (16), `SV_ACTIVATION_TIMEOUT_MS`
(5 s), `SV_PAGED_ACTIVATION_TIMEOUT_MS` (25 s) + `svPagedActivationTimeoutMs()`
per-item allowance, `SV_LAUNCH_ACTIVATION_TIMEOUT_MS` (45 s),
`SV_MODE_TRANSITION_MS` (2 s), `SV_BATTERY_LOW_MS` (5 s),
`SV_EVENT_SEEN_MAX` (128).

## sv_commands.hpp

`SvCmdKind` — every command the pure code can ask the IO shell to run:

- nav: `NAV_LOAD`, `NAV_GOTO`, `NAV_MODE`, `NAV_HOLD`, `NAV_UPLOAD_START`,
  `NAV_GUIDED`, `NAV_GUIDED_LEASE`, `NAV_GUIDED_END`, `NAV_UNLOAD`,
  `NAV_LAUNCH` (the controlled launch sequence), `NAV_ACTIVATE` (sensor
  branch → flight mission).
- lanes/actions: `DISPATCH_ACTION` (manifest action row or sensor
  do/on_exit), `SENSOR_ACTIVATE`, `EMIT_EVENT`, `ALLOC_BEGIN`,
  `APPROVAL_REQ`, `TRACK_LOCK`, `TRACK_UNLOCK`.
- bookkeeping: `JOURNAL`, `STATUS`, `ERROR_CMD`, `PERSIST`,
  `LAUNCH_REFUSAL`.

`SvCommand` — the payload carrier (nav_id, seq, auto_mode, items, hash,
start_seq, row_index, action_id, action, with, name, payload, nonce,
on_end_seq, text, severity) + factories `journal()`, `status()`,
`error()`, `launch_refusal()`.

MP-0519 action-precheck journal lines are machine-readable single-line
decisions: `ACTION_ALLOW <do> row=<n> id=<id> cause=<event-id>/<src>
stage=<anchor|grant> evidence=<json>` or `ACTION_REFUSED <do> row=<n>
cause=<event-id>/<src> stage=<anchor|grant> precheck=<i>
result=<false|error:<code>|malformed> evidence=<json>`. The evidence
entries carry the expression text, result and evaluated member/call input
values; large arrays/objects are byte-size markers so a world table cannot
flood the journal.

MP-0518 signed-plan auto launch: on a `start:"ground"` + `auto_launch`
role, a template whose approval is `auto` launches without an operator
request only when the package opts in (`params.allow_auto_physical`)
AND `sv_allow_auto_launch` is on AND every template `precheck` evaluates
boolean true. The decision journals `LAUNCH_AUTO <tmpl> cause=<id>/<src>
evidence=<json>`; a `false`/error precheck journals `LAUNCH_AUTO_REFUSED
<tmpl> cause=<id>/<src> precheck=<i> result=<false|error:<code>|
evidence=<json>` and the vehicle stays disarmed. The launch rides the
normal NAV_LAUNCH stepper (upload → preflight → arm → goto); a declared
launch envelope still route-checks the generated segment (refusal falls
back to the live operator approval) and its `min_bat` merges into the
preflight — never a grant use, never the unattended window.

## sv_core.hpp / sv_core.cpp

`CSupervisorCore` — the pure nav-lane engine (TASK-P2-02). No sockets,
files or FC access; every input returns commands for the IO layer.

Inputs (all → `vector<SvCommand>`):

- package/run lifecycle: `onPackageLoaded`, `onPackageAmended` (MP-0492
  live amend swap - run state preserved, appended-segment missions
  marked), `onPackageUnloaded`,
  `onStart`, `onStop`, `onPause(hold)`, `onResume`,
  `onActivateMission`, `onMissionEndedByOperator`, `onVehicleDisarmed`,
  `onOpEndLaneDrained`.
- events/FC reports: `onEvent` (latch + triggers + gates, `SvEventMeta`),
  `onFcCurrent`, `onFcReached`, `onNavResult`, `onTick`, `onFcMode`
  (unexpected-mode policy), `onCommLine`, `onHealth` (battery_low),
  `onGeofenceHit`.
- guided behaviours: `onGuidedRequest`, `onGuidedEndRequest`,
  `onGuidedEnded`, `onHoldEnded`.
- approvals/launch: `onActivationApproved`/`Denied`,
  `onActionApproved`/`Denied`, `onActivationAborted`,
  `onLaunchTimeLimit`.
- allocation: `onAllocActivate`, `onMissionWithdrawn`,
  `buildInstCtx` (the {event,target,self,op} ctx for alloc expressions).
- faults/restore: `onAdapterFault`, `onRestoreRun` (boot re-sync of a
  persisted run).

State access: engine/mission state, run id, active mission, current/last
seqs, pending nav id, activation no, latched events + `eventSeen`/`seen`/
`seenEpoch` cursors, preemption stack, guided state, pause reason/seq,
FC mode, action error, `waitStatus`, `missionNavProgress`,
`lastRelease`, `serializeRunState`, `isLatched` (plain and age-aware),
`evidence()` fact store, `commLineOnline`, `phaseId`, `opEnded`,
`pagedActivationTimeoutMs`, `holdReleaseMonoMs`, launch envelope getters.

Configuration setters (fed by the shell): `setPagedUploads`,
`setInstCtx`, `setGatePeers`, `setFleetClock`, `setDefaultNavSpeed`,
`setAccelS`, `setCommLostS`, `setBatteryLowPct`, `setAllowAutoLaunch`,
`setPeerHeardMs`, `setDePilotActive`, `setSepBlockUntil`, `setBootId`.

Protected machinery: `evaluateTriggers`/`bestTriggerCandidate`/
`maybeActivate`/`evaluatePending` (trigger matching, preemption, the
one-slot pending trigger), `beginActivation`/`beginTemplateActivation`/
`beginAllocation` (activation paths incl. approvals and launch-route
checks), `evaluateHolds`/`onHoldDeparted`/`activateMissionById` (gate and
branch release), `pushFrame`/`popFrame`/`missionOnStack` (preemption
stack), `dispatchAnchored` (emit/action rows at a seq), `evalPhases`/
`enterPhase`/`evalOpEnd`/`applyOpEnd` (operation phases + fleet end),
`pauseRun`/`applyHandler`/`expectModes`/`clearStackForContingency`/
`completeActiveMission` (pause, package handlers, expected-mode
tracking), `injectSegment`/`stripDynamicFromPackage`/
`restoreDynamicSegments`/`consumeOnceKey`/`instCtx`/`newestEventSeen`
(dynamic templates), `engineTransition`/`fault`/`nextNavId`/`finish`/
`reconcileMissedRows` (transitions, the PERSIST-on-change funnel).

Free helpers (also pure): `svDecideHold` (gate/branch release decision),
`svResumeTarget` (resume seq after preemption), `svFcSeqToPkgSeq` (paged
rebase), `svNavPlanForSeq`/`svNavPlanForSeqDynamic` (goto vs upload),
`svPagedStartMission`, `svSegmentFor`, `svGuidedOnEnd` (behaviour on_end
policy), `svModeName`/`svModeIsFailsafe`/`svHandlerPolicy` (mode table),
`svDecideResync` (the boot re-sync decision table).

MP-0492 additions: `onPackageAmended` swaps the package content
field-by-field under a RUNNING/PAUSED run (missions map updated per
node so sensor-lane `const SvMission*` stay valid, stale dynamic
missions re-injected at the new static end); `isAmendedMission`/
`amendedMissions` mark missions whose appended FC segment rides
`upload_start` at activation; `fcLayoutCount`/`setFcLayoutCount` bound
whole-layout `check`s to the FC-held prefix; `svNavPlanForSeqAmended`
plans their goto/upload like the dynamic path; the run file persists
the `amended` id list.

Interfaces: `ISvInstCtx` (world-model target + vehicle snapshot +
peers for instantiation ctx). Value types: `SvHoldDecision`,
`SvLoadedSegment` (which package segment is on the FC, paged mode),
`SvNavPlan`, `SvTrigCandidate`, `SvResyncDecision`.

## sv_supervisor.hpp / sv_supervisor.cpp

`CSupervisor` — the IO shell and process singleton
(`getInstance()`). Owns `CSupervisorCore` plus everything the core must
not touch: sockets (nav-adapter actions, GCS status/journal/error), the
package/run/journal/grant files, module-command dispatch, the event bus
and the 10 Hz tick.

Three small adapter classes bind the pure code to the shell:

- `CSvGatePeers : ISvGatePeers` — the roster/binding view gate terms
  consult (`partiesOfRole`, `lost`, `selfParty`).
- `CSvInstCtx : ISvInstCtx` — the instantiation-ctx provider the nav
  core and sensor lane share (`svInstTargetJson`, `svInstSelfJson`,
  `svInstPeersJson`).
- `CSvTrackResolver : ISvTrackResolver` — resolves a TRACK step's
  `{target|trk|cls}` selector against the world model.

Public surface:

- `init`/`uninit`; engine queries `isV2`, `isV2Running`, `isV2Loading`.
- inputs: `onPackageUpload` (1085), `onSupervisorAction` (1086),
  `onNavStatus` (6541), `onCapabilityResult` (6544), `onModuleState`
  (6545), `onExternalEvent` (legacy 1061), `onFleetEvent` (1090),
  `onFleetEventAck` (1091), `onFleetRoster` (1092), `onWorldDecision`
  (1093), `onOpControl` (1094), `onServerTimePush` (9007),
  `onServerPong` (9005), `onModuleEvent` (module-bus events, optional
  fleet republication), `onGeofenceHit` (1025), `onGcsSeen`,
  `onCongestionLevel`, `journalUnit`.
- gate: `shouldBlockServerMessage` — drops intermodule-only types and
  every server-sourced 1061 from the server path; side effect: a v1
  mission upload while idle unloads the v2 package.
- `onTick` — the 10 Hz body (also the tick thread entry).

The implementation is split by concern — see
[sv_supervisor_parts/README.md](sv_supervisor_parts/README.md) for what
lives in each file (exec/dispatch, fleet bus + roster + clock, world
model, facts, allocation/takeover, approvals, launch + grant,
op-control, GCS status/journal/plan, persistence + boot re-sync).

## sv_sensor_lane.hpp / sv_sensor_lane.cpp

`CSensorLane` — the pure sensor lane (TASK-SU-02). Runs up to
`SV_SENSOR_SLOTS` sensor missions concurrently; every input returns
`vector<SvCommand>`; never an FC command.

- `SvSensorSlot` — one active mission: cursor, state
  (`SvSensorSlotState` RUNNING/SUSPENDED/WAIT_REPEAT), step deadline,
  trigger payload/meta, released gate payloads, pending do action id,
  repeat pacing, on_exit/perceive/track scope flags, armed cond release.
- Binding: `bindPackage`, `bindEvidence` (the core's fact store),
  `bindGatePeers`, `bindInstCtx` + `bindOnceKeys` (shared with the nav
  core), `bindClaimScope` (PF-01 claim narrowing), `bindTrackResolver`,
  `setFleetClock`, `setRunStartMs`, `nextTimeReleaseMs`.
- Inputs: `onRunStart`, `onRunStop`, `onEvent` (triggers, gate/branch
  releases, sys.op_end drain), `onActivate`, `onEndMission` (operator),
  `onActionResult`, `onTick`, `onRestore` (run-file "sensor" object).
- Queries: `empty`, `slotCount`, `slots`, `runId`, `ended`,
  `lastRelease`, `serializeState`, `statusSensors` (6541/1087 "sensors").
- Internals: `advanceSlot`/`endPass`/`dispatchOnExit`/
  `activateBranchTarget`/`stepTimedOut`/`trackTryLock`/`startNextPass`/
  `claimsFreeFor`/`holderOf`/`recheckSuspended`/`suspendSlot`/
  `makeActionId`/`nextUnseen`/`pushSlot`/`evalCondGate`/`condCtx`/
  `instCtxFor`.

Free helpers: `svClaimKeys` + `svClaimKeysConflict` (TASK-PF-01
namespace-vs-`<ns>.<action>` claim contention), `svResolveTrackTarget`
(pure {target} selector over the world model), `ISvTrackResolver`
interface.

## sv_evidence.hpp / sv_evidence.cpp

`CSvEvidence` — the per-run fact store (P4F-02). Every accepted event
lands here; sticky facts keep payloads + per-source recency, TTL events
keep (name, src) presence only — the Phase-2 latch semantics, bounded.

- `SvFact` — one recorded occurrence: envelope id, name, source party,
  role, fleet t, payload_json, age_at_rx, rx_mono, fact sequence fq,
  sticky/detection/age_unknown flags.
- `add` → `AddResult` (stored/updated/drop reasons the caller journals
  as FACT_DROP); `isLatched` (plain and max_age_s-aware);
  `fact`/`facts` (newest per source); `distinctSources`; `hasFact`;
  `hasId` (fact dedupe); `stickyFacts`; `freshestAgeMs`;
  `stickyCount`/`stickyBytes`.
- persistence: `serializeFacts`/`restoreFacts` (run-file "evidence"
  block; a new boot marks every fact age_unknown),
  `restoreLegacyLatched` (pre-P4F run-file upgrade).
- bounds: `SV_FACT_MAX_SOURCES` 16, `SV_FACT_MAX_GLOBAL` 256,
  `SV_FACT_PAYLOAD_MAX` 2048.

## sv_cond.hpp

Header-only gate-condition evaluator (P4A-10) — `svEvalCond(cond, ctx,
leg_m, leg_speed)` over `all_of` / `any_of` / `time_at` / `arrive_at`
conditions. A term is an event name or `{event, from, n, max_age_s}`:
roster terms count distinct bound parties of a role; "all" requires
every bound party (LOST peers excluded unless handlers.peer_lost is
"hold_gates"). `time_at`/`arrive_at` release at fleet `at_ms` (unarmed
while tq=0) or `after_start_s` on local mono; `arrive_at` releases
early by leg_m/v + accel_s so the vehicle *arrives* on time.

- `ISvGatePeers` — the roster/binding view (`partiesOfRole`, `lost`,
  `selfParty`); `CSvGatePeers` in the shell implements it.
- `SvCondCtx` — evidence, peers, clock quality, mono/fleet now,
  run start, peer_lost policy, default speed, accel, sensor edge floor.
- `SvCondResult` — released, wait text, time_gate/unarmed,
  release_mono_ms (the 20 ms wake target), arrive fallback, late_ms.
- `sv_cond_detail` internals: `eventSeen`, `eventStale`, `rosterTerm`
  (satisfied/required sets), `evalTerm`, `evalTimeSpec`, `joinNames`.

## sv_action_dispatch.hpp / sv_action_dispatch.cpp

Phase-3 capability dispatch (TASK-P3-03), pure.

- `ISvCapRegistryView` — the minimal registry surface (`hasAction`,
  `ownerModule`, `advertOf`, `namespaces`, `resolveCamNamespace` for
  cam-scoped families like `perceive_<cam_id>`).
- `svPlanActionDispatch(row, action_id, registry)` → `SvDispatchPlan`:
  INVOKE (6543 to the advert owner, advert timeout) → BRIDGE (Phase-2
  legacy command) → UNAVAILABLE, in that order.
- `svCapabilitySatisfied` — the package `requires` check (advert owner,
  else legacy module-class mapping; Phase-3 modules without the advert
  don't count).
- `svIsBridgeOnlyNamespace` — telemetry/comm/swarm/p2p never get adverts.
- `SvInvokeTracker` — the pending-invoke table: `add`, `onResult`
  (FOUND/LATE), `tick` (one same-id resend, then timed_out), `find`,
  `clear`. The shell owns the actual sends.

## sv_action_bridge.hpp / sv_action_bridge.cpp

The legacy (Phase-2) action bridge — maps a manifest `action` row's
`do`/`with` to a v1 Andruav module command in the same wire layout the
webclient `CCommandAPI` sends, so camera/gpio/sound modules work
unchanged. `svBuildActionCommand` → `SvActionDispatch` (`SvBridgeResult`
OK/UNSUPPORTED/BAD_ARGS). `svIsIntermoduleOnlyMessageType` (6540/6541 +
6542–6545) and `svIsServerBlockedMessageType` (that set + 1061) drive
`shouldBlockServerMessage`.

## sv_package_model.hpp / sv_package_model.cpp

`svPackageFromJson(Json_de)` → `SvPackage`: the de.package/2 parser.
Throws `std::invalid_argument` with a path-like message on bad shape;
the IO layer catches and answers a package-load error.

## sv_package_io.hpp / sv_package_io.cpp

Pure IO helpers: `svSha256Hex` ("sha256:<hex>" over the canonical pkg
string, OpenSSL EVP), `svModuleClassesForCapability` (capability
namespace → module classes), `svVehicleClassName`
(ANDRUAV_UNIT_TYPE_* → "copter"/"plane"/"rover"), `svEventWireName`/
`svEventLatchName` ("v1.<n>" ↔ "<n>" mapping), `svAtomicWriteFile`
(tmp + rename — no truncated run/package files).

## sv_package_file.hpp

`SvPackageFileGuard` — keeps `de_package_file` consistent with the core
across a load: `begin(previous_active)` snapshots the old file,
`commit()` keeps the new one, `rollback()` restores the previous package
(atomically) or deletes the file, `forgetPrevious()` drops the snapshot
when the core loses its package mid-load.

## sv_journal_store.hpp

Retained run-journal files (SG-10): `svJournalRunIdSafe` (path-escape
guard), `svJournalLineTime`, `svJournalFirstLast` (bounded tail read),
`svJournalList` → `SvJournalFile` {run,size,t0,t1} (the `{a:"journals"}`
reply), `svJournalPageFile` → `SvJournalFilePage` (the
`{a:"journal",run,from}` reply; found=false → "not_retained"),
`svJournalPrune` (keep newest `de_journal_keep`, default
`SV_JOURNAL_KEEP_FILES` = 20).

## sv_fences.hpp

`svPlanFenceInstall(erase_fences, fences)` → `SvFencePlan`: the
erase-then-install decision for the package `fences` array — a
RemoteExecute CLEAR_FENCE_DATA first (when erasing), then one
ExternalGeoFence per v1 wire fence object, sent through the shared
intermodule path (`SvFenceMessage`).

## sv_op_control.hpp

Pure helpers for the 1094 DE_OP_CONTROL two-phase deploy (P4A-09/P4F-05/
P6-07): `svOpParsePrepare` + `svOpCheckPrepare` (bind/role/hash checks),
`svOpParseStart` + `svOpStartMission` (per-role mission map),
`svOpScheduleStart` (t_start on fleet time vs the start_in_ms relative
fallback; SV_OP_START_MAX_AHEAD_MS/PAST_MS bounds),
`svOpParseAuthorize`/`svOpParseRevoke` (launch-grant verbs),
`svOpParseAmend`/`svOpParseCommit` + `svAmendMergePackages` (MP-0492:
the two-phase live amend - safe-subset diff, append-only
fc_items/manifest merge), and the reply builders
`svOpReplyReady/Fail/Started/Released/Status/Grant/Amended/Committed`.

## sv_roster_rate.hpp

TASK-07.1 congestion scaling of the 1092 roster rate:
`SV_ROSTER_CONGESTION_SCALE_DEFAULT` {1,1,0.5,0.5}, `SV_ROSTER_HZ_MIN`
(0.05), `svRosterEffectiveHz(base, scale, level)`,
`svParseRosterCongestionScale(cfg, out)` (the
`sv_roster_congestion_scale` config).

## sv_sep.hpp / sv_sep.cpp

`sep::` — the separation monitor's pure decisions (P4B-07; TS twin in
the webclient): `svSepPeers` (fresh/positioned/non-static peers),
`svSepCheck` (the 1 Hz h/v-separation check → SEP_ALERT lines + the
status "sep" field), `svSepNearHorizontal` (peers within hsep_m for the
climb-first transit check). Constants: `SEP_HSEP_M_DEFAULT` 20 m,
`SEP_VSEP_M_DEFAULT` 5 m, `SEP_PEER_MAX_AGE_MS` 3 s,
`SEP_ALERT_GAP_MS` 10 s, `SEP_BLOCK_MS` 30 s.

## Config keys

Read in `CSupervisor::init` (module config JSON):

| Key | Default | Use |
|-----|---------|-----|
| `de_package_file` | — | persisted package path |
| `de_run_file` | — | live run-state path |
| `de_journal_dir` | — | journal directory |
| `de_journal_keep` | 20 | retained journal files |
| `sv_force_paged` | false | force paged (segment) FC mode |
| `sv_comm_lost_s` | 20 | comm_lost handler threshold |
| `sv_battery_low_pct` | 25 | battery_low handler threshold |
| `sv_accel_s` | 3.0 | arrive_at acceleration allowance |
| `sv_roster_hz` | 0.2 | roster send rate |
| `sv_peer_lost_s` | 15 | peer-lost threshold |
| `sv_roster_congestion_scale` | {1,1,.5,.5} | per-level rate scale |
| `sv_allow_auto_launch` | false | site switch for ground auto-launch |
| `sv_standby_preflight_s` | 60 | grant standby preflight period (0=off) |

## Tests

`src/test/test_*.cpp` drive the pure classes directly (sv_core, sensor
lane, dispatch, journal, approval, takeover, ev bus, world model, geo,
expr, inst). Several subsystems share conformance vectors with the
webclient TypeScript twins (`src/test/fixtures/`, synced by
`sync_fixtures.sh`) — the C++ and TS must agree line-for-line.
