# Changelog

Major changes to the DroneEngage communication broker (`de_comm`), newest first.

## [Unreleased]

- Removed the `swarm` bridge stub and the `swarm.make`/`swarm.follow` legacy bridge builders: de_mavlink >=7.5.11 advertises the real `de.cap/1` `swarm` namespace, so `swarm.*` actions now dispatch as capability invokes. A unit without the advert fails loudly with an unsupported-action error instead of silently bridging `Make_Swarm`/`FollowHim_Request`. (DE-0147)
- Fixed the unit position staying at (0,0) on the GCS after an FCB disconnect: de_comm now sends the unit GPS (1002) whenever no live fcb module reports FC telemetry, not only for a `control_unit`. de_mavlink's ID (VT=0 with no FC) no longer hides a position that another module (andruav_phone) reports. A fresh or dead fcb module resets the FC telemetry state, so the phone position returns about 2 s after de_mavlink restarts. (DE-0145)
- Fixed mission progress going blind after a mid-flight `de_mavlink` restart: the nav-adapter `hello` now carries `v2` (whether the module still owns the active package); on `v2:false` while a run is RUNNING/PAUSED the supervisor sends an FC mission `check` that re-arms the adapter's v2 reporting — the run completes instead of stalling. A check mismatch takes the standard "FC mission replaced" fault path. (MP-0212)
- `de_common` is now vendored as a git submodule (de_databus layout).
- Added the `RemoteExecute_Result` message type (1084) so modules can report command results.
- Added precision-landing message types and calibration/cancel/reason codes.
- **Static location is now a declaration, not a fallback (TASK-SU-06 / MP-0177).**
  `location` requires `"static": true` to take effect; without it the block is
  ignored (one boot warning + a `POS_STATIC_UNDECLARED` journal line). A
  flyable unit whose position source dies keeps its last known fix and is
  marked stale in the roster (`ms.pa` = position age in seconds) instead of
  jumping to the configured site; `POS_SOURCE_LOST`/`POS_SOURCE_BACK` are
  journaled on the transitions. The shipped CMAC `location` block is
  commented out — add `"static": true` to restore it on a static unit.
  The static geo-projector and the `static` vehicle class also require the
  declaration (a class only stays `static` while no fcb module has ever
  registered).

## [4.5.x] - 2026-09-11

- Added module-specific memory health thresholds.
- Added centralized message-permission enforcement at the broker, including the view-mode (read-only GCS) account bit.
- Memory health now reports a rolling-window peak instead of the lifetime peak.
- The broker checks directory writability before using `/run/de_comm`.

## [4.4.x] - 2026-09-06

- The unix socket falls back from `/run/de_comm` to `/tmp/de_comm` at runtime when not running as root.
- Config files now report parse errors with line/column detail.

## [4.3.0] - 2026-08-29

- Added in-process memory health monitoring that modules report about themselves.

## [4.2.x] - 2026-08

- Added the localConfig override layer (`*.local` files merge on top of the module config).
- Added auto-detect UDP chunk-size mode with per-destination MTU optimization.
- Added the `SOUND_LIST` message type.
- Fixed a missing `isLocalhost()` helper.

## [4.1.0] - 2026-08-18

- Added the JSON template schema that describes each module's config to the WebClient UI.
- WebSocket authentication credentials moved from the URL into a post-handshake frame.
- Added event firing for logical waypoints and communication-line status changes.

## [4.0.0] - 2026-07-18

- Removed the GCS blocking check and cleaned up debug output.

## [3.x and earlier] - 2026-04 and earlier

- Added the unix-domain broker socket for on-vehicle module traffic.
- Mesh networking fixes and DE pilot-mode fields in the ID message.
- Auto-incrementing build version and Debian (CPack) packaging.
- Early releases: UDP module bus, binary messages, hardware verification, camera module support, and the first working connection to the Andruav communication server.
