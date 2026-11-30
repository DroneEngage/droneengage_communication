# droneengage_communication_pro — overview

DroneEngage Communication broker (`de_comm`). The hub all vehicle modules
talk to over UDP; bridges modules to the Andruav servers/WebClients. C++17,
plugin-broker pattern. See the parent `../AGENTS.md` for the workspace-wide
architecture, `de_common` vendoring model, and config conventions — this
file only adds what's specific to this module.

## Build

    ./build.sh                 # DEBUG (default); accepts RELEASE + extra -D flags
    ./build_release.sh         # RELEASE
    ./build_ddebug.sh          # DEBUG + DDEBUG=ON

`build.sh` is the flexible one: `./build.sh RELEASE FOO=ON BAR` sets
`CMAKE_BUILD_TYPE=RELEASE`, passes `FOO=ON` to CMake, and `-DBAR` to the
compiler. Out-of-source in `build/` (in-source builds are blocked).
Binary: `bin/de_comm`.

### CMake options

- `DDEBUG` — detailed debug output.
- `DE_ANDROID` — build de_comm as an Android shared library.
- Auto-increment build number from `.version` on RELEASE builds
  (MAJOR.MINOR.BUGFIX.BUILD). Edit `MAJOR_VERSION`/`MINOR_VERSION`/
  `BUGFIX_VERSION` near the top of `CMakeLists.txt` to bump.
- The build hard-fails when the vendored `src/de_common` does not contain
  the commit this module's gitlink records — `-DSKIP_DE_COMMON_CHECK=ON`
  overrides (e.g. source tarball without git metadata).
- CPack Debian packaging configured (`CPACK_PACKAGE_VERSION`).

### Dependencies

Boost 1.74+ (coroutine, context, thread, system, chrono), libcurl,
OpenSSL, plog (vendored in `3rdparty`), Threads. See `llms.txt` for the
full stack summary.

## Run

    ./start1.sh                # xterm launching bin/de_comm with config
    ./bin/de_comm -c ./de_comm.config.module.json

`start1.sh` / `start2.sh` / `start3.sh` launch separate instances.
`start_local_server.sh` runs a local server. `deployment/` holds
parent/slave multi-unit configs (`de_comm.config.module.parent.json`,
`...slave.json`) with `start_parent.sh` / `start_slave.sh`.

## Config

- `de_comm.config.module.json` — module config (WebClient UI).
- `template.json` — schema for the UI groups.
- `de_comm.local` — instance identity (`module_key`, `party_id`,
  `unitID`, `unitDescription`).
- `use_unix_socket` + `unix_socket_dir` (GL-0057) — optional Unix-dgram
  module bus alongside UDP; base dir defaults to
  `DE_UNIX_SOCKET_DIR` env, else `/run/de_comm` → `/tmp/de_comm`.
  Every module of the unit must use the same folder — see the *Unit
  consistency checklist* in `../.agents/wiki/agents_config.md`
  (`party_id`/`unitID` unique per unit, `module_key` unique per module).

## Diagnosis — unit silent while the server TCP link stays up

`forwardMessageToModule` sends to a module with a blocking `sendto`
while it holds `g_i_mutex_process`. If one module stops reading its bus
socket, its queue fills, that send blocks, and the server reader thread
(`processIncommingServerMessage`) then waits on the same mutex. The unit
goes silent; the server keeps the TCP link, so it does not remove the
member. Seen on rpi5 (CA-0080, a de_camera WebRTC deadlock).

1. `ss -tn | grep 9966` on the board — a Recv-Q that grows and does not
   drain means de_comm no longer reads the server.
2. `gdb -p <de_comm pid> -batch -ex "thread apply all bt 12"` — look for
   `sendto` under `forwardMessageToModule`; the `sun_path` of that send
   (`p (char*)($x4+2)` in frame 0 on arm64) names the stuck module.
3. Run the same backtrace on that module to find why it does not read.
4. Restart the stuck module first; then restart de_comm with `pgrep`
   (a stale `de_comm.pid` makes a stop script miss the live process).

## Source layout

`src/` — `main.cpp`, `main_sim.cpp` (sim-build entry, `de_comm_sim`),
`comm_server/`, `de_broker/` (plugin broker),
`de_mission_supervisor/` (mission supervision), `de_geo/` (geo/zone
logic), `configFile.{cpp,hpp}`, `hal/` + `hal_linux/`, `helpers/`,
`notification_module/`, `3rdparty/`, `test/` (incl. `sv_shell` harness
+ fakes).
`src/de_common/` is the vendored `de_common` copy (see parent AGENTS.md).
