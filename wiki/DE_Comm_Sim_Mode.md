# DE Comm Sim Mode: What `de_comm_sim` Simulates

## Overview

`de_comm` is a broker. It has no device to fake. `de_comm_sim` is the
**same code** compiled with `DE_SIM_BUILD=1` — it is not a different
implementation and it is not a stub. Sim mode changes three things:
which modules may register, which clock each timer reads, and which
config the binary accepts at startup. Everything else stays real.

## What sim mode changes

### 1. Module admission

A production `de_comm` refuses a module whose advert carries the sim
flag (GL-0133/GL-0135). `de_comm_sim` accepts them. Any bench that runs
a `_sim` module must therefore run `de_comm_sim` as its broker — a
mixed bench (real modules + sim modules) cannot register on a
production `de_comm`. See `isSimModuleAdvert` /
`refuseSimModule` in `src/de_broker/de_modules_manager.cpp`.

### 2. Clock classification

Timers that must stay consistent with the simulated world ride the
scaled sim clock (`de::clock::simNowUsec` / `sleepSimUsec`):

- mission time and the mission supervisor loop
  (`src/de_mission_supervisor/sv_supervisor.cpp`)
- the event-bus `now` (`src/de_mission_supervisor/bus/ev_bus.cpp`)
- the outbound queue timestamp (`src/comm_server/de_outbound_queue.hpp`)
- the ping `tm` field (`src/comm_server/andruav_comm_ws.cpp`)
- the main-loop tick sleep (`src/main.cpp`)

Timers that guard a real socket stay on wall time, so a fast sim
clock cannot cut a healthy link:

- connection keepalive, reconnect and idle checks
  (`m_lasttime_access`, ping on/off sleeps)
- UDP chunk-reassembly TTL bookkeeping
  (`src/de_broker/udpCommunicator.cpp`,
  `src/de_broker/unixDgramCommunicator.cpp`)

### 3. Startup gate

`de::sim::verifyStartup` runs after the config loads
(`src/main.cpp`). `de_comm_sim` stops at startup when the config has
no `sim` block; the production `de_comm` stops when the config has
`sim.enabled: true`. A sim binary cannot run production, and a
production binary cannot run sim.

## What stays real

- the UDP module bus and the plugin-broker protocol
- the WebSocket link to the Andruav server — Studio runs the real
  server stack
- message routing, licensing and the rest of broker behaviour

No link, no server and no protocol is faked. "Sim" in `de_comm`
means: the real broker, on sim time, carrying sim modules.

## Build

```
./build.sh                    # builds de_comm only (no sim marker)
./build.sh DE_SIM_BUILD=ON    # builds de_comm AND de_comm_sim
```

`src/main_sim.cpp` is the sim-only entry point
(`DE_EXPECT_SIM(true)`); the production glob excludes it and
`src/main.cpp` declares `DE_EXPECT_SIM(false)`. A release `de_comm`
binary must not contain `DE_SIM_BUILD_MARKER_V1`; `de_comm_sim` must.

## Related work

GL-0125 (sim gate), GL-0134 (build target), GL-0135 (production
refusal), GL-0191 (keepalive on wall time), GL-0192 (mission time on
the sim clock). The program: GL-0372 "Proof without flight".
