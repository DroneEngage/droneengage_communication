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
  `de_mavlink` ~1 s later — the supervisor tears the stack down, it is
  not `de_mavlink` crashing by itself.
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
   `de_mavlink` and the FC link survive.
3. Also worth checking why registration drops on this phone's link —
   the abort treats the symptom.
