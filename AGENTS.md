# AGENTS.md — droneengage_communication_pro

DroneEngage Communication broker (`de_comm`). The hub all vehicle modules
talk to over UDP; bridges modules to the Andruav servers/WebClients. C++17,
plugin-broker pattern.

## Quickstart

    ./build.sh                 # DEBUG (accepts RELEASE + extra -D flags)
    ./bin/de_comm -c ./de_comm.config.module.json

## Index — `.agents/wiki/`

| File | What it covers |
|---|---|
| [`agents_overview.md`](.agents/wiki/agents_overview.md) | build scripts & CMake options, run/start scripts, config files, source layout |

See `../AGENTS.md` for the workspace architecture, `de_common` vendoring
and config conventions.
