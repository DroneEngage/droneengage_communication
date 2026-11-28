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

## Source layout

`src/` — `main.cpp`, `main_sim.cpp` (sim-build entry, `de_comm_sim`),
`comm_server/`, `de_broker/` (plugin broker),
`de_mission_supervisor/` (mission supervision), `de_geo/` (geo/zone
logic), `configFile.{cpp,hpp}`, `hal/` + `hal_linux/`, `helpers/`,
`notification_module/`, `3rdparty/`, `test/` (incl. `sv_shell` harness
+ fakes).
`src/de_common/` is the vendored `de_common` copy (see parent AGENTS.md).
