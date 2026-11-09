# sv_supervisor_parts/ — the CSupervisor implementation split

`CSupervisor` ([../sv_supervisor.hpp](../sv_supervisor.hpp)) grew too
large for one file, so its method bodies are split by concern. Every
file here implements members of the same class — there are no new
classes in this folder. `sv_supervisor_internal.hpp` is the shared
include + constant block the parts compile against.

`sv_supervisor.cpp` itself keeps: `init`/`uninit`, the engine queries
(`isV2`, `isV2Running`, `isV2Loading`), the GCS/intermodule inputs
(`onPackageUpload`, `onSupervisorAction`, `onNavStatus`,
`onCapabilityResult`, `onModuleState`, `onExternalEvent`,
`onGeofenceHit`, `onGcsSeen`, `onFcMissionChanged`, `journalUnit`),
`onTick` (the 10 Hz body that fans work out to the subsystems below),
`shouldBlockServerMessage`, command execution (`execCommands`,
`sendNavAction`, `sendModuleAction`, `installPackageFences`,
`dispatchActionRow`/`dispatchSensorAction`/`execDispatchPlan`/
`dispatchTrackCommand`/`dispatchLegacyAction`, `emitEvent`), the
package-load tail (`loadPackageValidated`, `packageLoadFail`,
`loadPackageFileAtBoot`, `vehicleClassNow`, `missingCapabilities`,
`fcItemsJson`, `sendSegmentLoad`, `startRunNow`), the sensor-lane
binding (`bindSensorLane`, `resetSensorLane`, `restoreSensorLane`,
`sensorStopIfTerminal`), refusal recording (`recordActionRefusal`,
`refuseAction`), `CSvGatePeers::partiesOfRole`, and the small helpers
(`nowMs`, `makeRunId`).

## sv_supervisor_internal.hpp

Shared includes (sv_supervisor.hpp + the pure helpers + de_comm
singletons: capability registry, modules manager, comm server, parser,
unit, mission planner), `using namespace de::mission_supervisor`, and
the constants every part uses: `SV_LOAD_TIMEOUT_MS` (30 s nav-adapter
load), `SV_JOURNAL_PAGE_BYTES`/`SV_JOURNAL_MAX_LINES`, `SV_MODULE_KEY`
("de_comm_sv"), the resync stage deadlines
(`SV_RESYNC_HELLO/CHECK/FC_MS`), `SV_PERSIST_MIN_MS` (≤5 run-file
writes/s), journal fsync/page/status pacing
(`SV_JOURNAL_FSYNC_MS`, `SV_JOURNAL_REQ_MIN_MS`, `SV_STATUS_MIN_MS`,
`SV_STATUS_HEARTBEAT_MS`), ping-burst timing (`SV_PING_BURST_*`),
roster change-send cap (`SV_ROSTER_CHANGE_MS`).

## The parts

| File | Concern (verified member list) |
|------|---------|
| sv_supervisor_fleet.cpp | the 1090/1091/1092 wiring: `busContextLocked`, `deliverBusEvent`, `drainBus`, `onLocalEvent`, `onModuleEvent` (local events → bus), the bus inputs (`onFleetEvent`, `onFleetEventAck`, `onFleetRoster`), roster (`rosterNoteLocked`, `rosterTickLocked`, `rosterSendLocked`), the 1 Hz separation monitor (`sepPeersJsonLocked`, `sepTickLocked`, `sepResetLocked`), the fleet clock inputs (`onServerTimePush`, `onServerPong`, `pingTickLocked`, `clockTickLocked`, `clockJournalLocked`, `onCongestionLevel`) |
| sv_supervisor_world.cpp | the world-model shell: `onWorldDecision` (1093), `wmIngestLocked` (detection envelope → store), `wmRecomputeLocked` (diff → WM_CAP/WM_NEW/WM_UPDATE/WM_STATE journals + sys.target_* emits), `wmConfigurePoliciesLocked`, `wmDivergenceLocked`, `phaseDivergenceLocked`, `wmHeldUpdatesLocked` (rate-limited updates), the W8 append log (`wmLogPath`, `wmDigestLocked`, `wmResetLocked`, `wmLogLocked`, `wmTakeLogLocked`, `wmWriteLog`, `wmReplayLogLocked`), `CSvTrackResolver::svResolveTrack` |
| sv_supervisor_facts.cpp | P4F-03 fact sync: `factDigestLocked`, `factDivergenceLocked`, `factSyncTickLocked` (requester pick + responder replay drain), `factServeRequestLocked`, `factsRebuildLocked`, `factsResetLocked`, `factEnvelopeFor` (detection + non-detection forms), `factPeersLocked`, `wmDetection` (live table, then tombstones) |
| sv_supervisor_alloc.cpp | P4B-05/06 wiring: `allocBindHooks` + `takeoverBindHooks` (the CSvAlloc/CSvTakeover hook bodies — bus publish, ctx provider, journal, activation/withdrawal into the core), `allocBeginLocked`, `allocEventLocked`, `allocTickLocked`, `takeoverRunLocked` |
| sv_supervisor_approval.cpp | P4B-09 approvals + the controlled launch: `approvalRaiseLocked`, `approvalEventLocked`, `approvalTickLocked`, `approvalResolveLocked`, `approvalResetLocked`, and the NAV_LAUNCH stepper `launchStart`/`launchResultLocked`/`launchAbortLocked`/`launchStepLocked` (upload → preflight → arm → goto) |
| sv_supervisor_launch.cpp | P4F-05 the launch grant's IO shell: `launchGrantApply`, `opAuthorize`, `opRevokeLaunch`, `launchTriggerFor`, `partyIsGcs`, `launchStatusBlock`, `persistLaunchGrant`, `restoreLaunchGrant`, `launchTickLocked` (expiry, engine-edge voids, the unattended window, standby preflight), `standbyPreflightResult` |
| sv_supervisor_op.cpp | P4A-09 DE_OP_CONTROL: `onOpControl` (the 1094 entry), `opPrepare`/`opStart`/`opAbort`/`opRelease`/`opStatus`, `opReply`, `opPrepareDone`, `opResetLocked` |
| sv_supervisor_persist.cpp | package/run file persistence + boot re-sync: `persistPackage`, `deletePackageFile`, `rollbackPackageFile`, `onPersistRequest`, `persistRunFileNow`, `deleteRunFile`, `finalizeRunFile`, `readRunFile`, `bootResync`, `resyncOnHello`, `resyncOnCheckResult`, `resyncMaybeDecide`, `navRestartRecheck` (MP-0212) |
| sv_supervisor_gcs.cpp | GCS surface: `sendStatus` (the 1087), `sendJournalPage`/`sendJournalList` (1088), `sendPlan`, the journal file sink (`journalAppend`, `journalFileWrite`, `journalFileFlush`, `journalFileRotate`), `errorToGcs` |
| sv_supervisor_inst.cpp | P4B-04/X3: the `CSvInstCtx` provider bodies — `svInstTargetJson` (world-model entry), `svInstSelfJson` (vehicle snapshot), `svInstPeersJson` (roster peers for ctx.peers) |
