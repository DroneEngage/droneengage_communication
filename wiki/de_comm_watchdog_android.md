# de_comm watchdog abort() inside the Andruav Android app

Status: problem description only — no fix decided yet.
Recorded: 2026-11-14, found while verifying AN-0168 (NTRIP settings wiring)
on a Huawei MNA-L29 (unit 10252198) connected through
cloud.ardupilot.org / andruav.com:9965.

---

## Summary

`CAndruavCommServer::startWatchDogThread()` calls `abort()` after a fixed
number of failed reconnects while the unit is unregistered. The mechanism
was designed for a systemd-supervised Linux process. Inside the Andruav
Android app the same abort() kills `ardupilot.andruav:de_comm`, Android
reports a binder death, and the app's native supervisor tears down the
whole module stack — `de_mavlink` dies with it and the FC link, NTRIP
client and GNSS injection all drop, then everything restarts.

On the test phone this produced a ~66 s crash loop whenever the cloud
link stayed unregistered — which happens routinely while the phone is
idle because Wi-Fi power management drops the socket.

## The code

`src/comm_server/andruav_comm_server.cpp` — `startWatchDogThread()`:

```cpp
if (off_count > max_offline_count) abort();
if (diff > reconnect_rate) {
    off_count++;
    m_lasttime_access = get_time_usec_monotonic();
    const auto cwsa = std::atomic_load(&_cwsa_session);
    if (cwsa) { cwsa->shutdown(); onSocketError(); }
}
```

- Every `reconnect_rate` unregistered period: `off_count++` and a socket
  restart.
- `off_count > max_offline_count` → `abort()`.

Config (the Android asset `de_comm.config.module.json`):

```json
"max_allowed_ping_delay_in_ms": 5000,   // -> reconnect_rate ~5 s
// max failed reconnection attempts before app exits (for systemd restart)
"max_offline_count": 5
```

So the fuse inside the app is roughly 5 reconnects x ~5 s = ~25-30 s of
unregistered link, then SIGABRT.

## Evidence collected on the phone (2026-11-14)

- `de_comm` died with `Fatal signal 6 (SIGABRT)` on thread `de_de_comm`,
  symbolized against the shipped `libde_comm.so` to
  `andruav_comm_server.cpp:90` (the `abort()` line) called from the
  watchdog thread spawned at `andruav_comm_server.cpp:120`.
- Observed deaths at ~66 s cadence while the unit sat idle:
  20:09:33, 20:10:39, 20:11:45, 20:12:51, 20:13:57, 20:15:18, 20:30:05.
- ActivityManager shows `de_comm` dying first (`fromBinderDied`), then
  `de_mavlink` ~1 s later.

## What stops :de_mavlink (AN-0179, 2026-11-15)

The supervisor is NOT the killer. `DeUnitSupervisor.onModuleGone()`
restarts only the module whose binding died — it has no stack-teardown
path, and the code is unchanged since before the Nov-14 evidence.

Controlled test on the same phone: `adb shell am crash
ardupilot.andruav` landed on `:de_mavlink` (pid 3938). Logcat shows
`appDiedLocked ... :de_mavlink fromBinderDied`, then
`DeUnitSupervisor: de_mavlink died; restart 1 in 1000 ms`, and Android
respawned it as pid 9640. `:de_comm` (pid 3930) never stopped — a
per-module death triggers only a per-module restart.

So the Nov-14 `de_mavlink` death ~1 s after `de_comm`'s SIGABRT came
from Android itself: a native crash in a foreground app's process
makes ActivityManager treat the app as crashed and kill the whole
package — every sibling process dies with it. A clean per-process
death (supervisor stop, shell-induced Java crash) does not do that.
DE-0165 removes the trigger: `de_comm` no longer crashes at all, so the
package-kill path cannot fire. Post-fix proof: the 2026-11-15 link-cut
soak ran 7 watchdog resets with `:de_mavlink` pid 3938 untouched and FC
status text streaming throughout.
- Before each crash the log shows the register/drop churn:
  OFFLINE -> "Auth Server connection established" -> "OK:connected" ->
  drop -> OFFLINE again.

## Why it is fine on a board but harmful inside Andruav

- On a Linux unit: `de_comm` aborts, systemd restarts only `de_comm`.
  `de_mavlink`, the FC link and the injected streams keep running. Cheap
  self-heal.
- In the app: the abort is a native crash in a supervised process. The
  app tears down and restarts the whole stack, so a cloud-link problem
  becomes an FC-link problem. The config comment even says the exit is
  "(for systemd restart)" — Android has no systemd.
- Phones lose the cloud socket in normal operation (doze, Wi-Fi power
  save, network switches). The watchdog then crash-loops while the phone
  is idle, exactly when nobody watches.

## Contributing defect found at the same time

`src/de_common/de_databus/unixDgramClient.cpp` — `sendMSG()` holds
`m_lock` and, when the broker socket is missing (ENOENT), retries up to
5 times with exponential backoff (~3.1 s total) inside the lock.

Whenever `de_comm` is down or restarting, every module's bus send sleeps
~3.1 s while holding the lock. The module scheduler loop (de_mavlink's
10 ms tick) then degrades to ~30-60 s per pass. Side effect measured on
Linux: the config `fileUpdated()` check in the %500 block fired minutes
late instead of every 5 s, delaying the runtime-apply path.

## Directions to consider (not decided)

1. Cheapest: raise `max_offline_count` in the Android generated config
   (e.g. 5 -> 20) so the fuse is ~2 min instead of ~30 s.
2. Better: on Android builds do not `abort()` — keep retrying, or exit
   with a distinct code the app maps to "restart de_comm only" so
   `de_mavlink` and the FC link survive. (Done: DE-0165 in-process
   reset, option 2 without the exit.)
3. Also worth checking why registration drops on this phone's link —
   the abort treats the symptom.

---

## Root cause (AN-0178, 2026-11-15)

What loses registration: the phone's cloud TCP socket goes silent while
the `:de_comm` process is healthy. The unit pings the server every 1.5 s
(`ping_server_rate_in_ms`) and the comm server answers every ping with
`OK:pong`, so a live socket never stays quiet — more than ~10 s without
inbound frames means the transport failed. The watchdog then shuts the
socket down and reconnects; that is the OFFLINE -> auth -> OK:connected
-> drop churn in the phone log.

### Server side (andruav.com:9965, `shadow_droneengage_server`, pm2 log
`shadow-droneengage-server-out.log`)

- The server never drops an idle-but-alive session: the Rust comm server
  has no client-facing idle or keepalive timeout. Sessions end only on a
  client close (`deleteMemberByName: deleteMember <unit>`) or on a
  duplicate-name kick when a new socket registers the same unit
  (`deleteMember` + `terminateSocket` at `New Party`).
- Unit `10252198` (the phone) shows repeated `deleteMember` ->
  `New Party` -> `addMember` cycles: sessions of ~7-15 min while the
  link was marginal, then the fast loop while the link was down.
- Matching timestamps (phone +0300 -> UTC): phone death 20:13:57 ->
  server `New Party` + `deleteMember`/`terminateSocket` ~17:14 UTC;
  phone death 20:15:18 -> the same pair ~17:15 UTC. Each server-side
  removal maps to a phone-side death and re-register, not to a server
  kick.
- Comparison unit `1958129` (account `3486xx`, different client flags
  `prm: 4294967295` vs the phone's `1610612735`) held one session from
  16:14 UTC through 17:1x UTC with zero drops — same server, same time
  window. Its OS is not recorded in the capture, so this only proves
  that a non-phone client on the same server does not drop.

### Phone side

- Confirmed by the operator: during the Nov-14 events the phone had no
  Wi-Fi — it was disconnected. The socket rode STC mobile data.
- The phone's public source IP changes between sessions on the STC
  mobile network: 66.118.147.52 (14:00 UTC), 66.118.137.123 (14:30),
  66.118.141.224, 66.118.153.111 (17:13), 66.118.172.180 — a carrier
  NAT pool that rebinds addresses. A mid-session rebind would kill the
  socket silently: no FIN, no server-side error, pongs just stop. This
  mechanism is a hypothesis — the IP churn between sessions is on
  record, but no phone-side capture (adb logcat, tcpdump) shows a
  rebind landing inside a live session.
- Mobile-data radios also power-manage: the modem can stall the socket
  for seconds at a time, which starves the 1.5 s pong stream the same
  way.
- Post-DE-0165 verification on the same phone: with the link cut, the
  watchdog fires `watchdog reset (off_count=6)` every ~64 s — the same
  cadence as the old abort loop — but the process survives and
  `:de_mavlink` keeps running.

### Conclusion

The server does not cause the registration loss: no idle timeout exists
and the only removals logged are client closes and stale-name kicks at
re-register. The drop is phone-side: the mobile-data transport stalls
silently (hypothesis: STC carrier-NAT rebinding and/or modem power
management — no phone-side capture proves which), the
pong stream
stops, and the watchdog fuse is what converts that into the churn.
Pre-fix, `abort()` converted the churn into the crash loop.

Does a Linux unit show the same drop? The concurrent comparison session
(`1958129`, ~1 h clean) says the same server and time window does not
drop idle sessions — the mechanism is specific to the phone's network
path, not to de_comm or the server. The comparison unit's OS is not on
record, so the honest statement is narrower: a non-phone client on a
stable link does not drop.

### Fix recommendation

- DE-0165 (in-process reset) is the primary fix and is verified: the
  phone now heals each silent period without losing `:de_comm`,
  `:de_mavlink`, the FC link or NTRIP.
- Follow-up worth proposing: detect the dead socket faster on Android —
  an `ConnectivityManager.NetworkCallback` `onLost`/`onCapabilitiesChanged`
  signal into the native layer, or TCP keepalive on the session socket,
  would cut the ~10 s pong-silence detection window.
