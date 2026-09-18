# Changelog

Major changes to the DroneEngage communication broker (`de_comm`), newest first.

## [Unreleased]

- `de_common` is now vendored as a git submodule (de_databus layout).
- Added the `RemoteExecute_Result` message type (1084) so modules can report command results.
- Added precision-landing message types and calibration/cancel/reason codes.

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
