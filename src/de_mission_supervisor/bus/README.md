# bus/ — the fleet event bus (1090/1091/1092)

The inter-unit transport for fleet operations. Events cross units only
here — the legacy 1061 Sync_EventFire leg is unit-local since GF-02.
All classes are pure bookkeeping: no sockets, no globals, no threads;
the supervisor (`CSupervisor`) feeds wire messages in and sends the
wire messages out.

Wire messages (see `de_databus/messages.hpp` docblocks and
PROTOCOL.md):

| Type | Name | What |
|------|------|------|
| 1090 | DE_EVENT | the event envelope `{v,op,oh,run,id,src,role,seq,t,age,ttl,n,p,tgt,ack,st,fq,rl}` |
| 1091 | DE_EVENT_ACK | ack batches `{v,run,ids,from}` |
| 1092 | DE_ROSTER | presence/roster beacons |

Time discipline (CLOCK.md T1): every deadline runs on the local
monotonic clock — TTL is `age + (now_mono - rx_mono) > ttl_s`; fleet ms
(the `t` field) is data, never a timer.

## Files

| File | Class / contents |
|------|------------------|
| ev_envelope.hpp/.cpp | `SvEvEnvelope` + envelope parse/validate/expiry |
| ev_bus.hpp/.cpp | `CEventBus` — the transport front end |
| ev_dedupe.hpp/.cpp | `CEvDedupe` — duplicate suppression + per-source ordering |
| ev_delivery.hpp/.cpp | `CEvDelivery` — sender-side reliability (retries, catch-up) + `IEvRecipients` |
| ev_ack.hpp/.cpp | `CEvAckOut` — outbound 1091 batching; `evAckParse` inbound |
| ev_roster.hpp/.cpp | `CEvRoster` — peer table + alive/stale/lost ladder |
| ev_clock.hpp/.cpp | `CEvClock` — the fleet clock estimator |
| ev_cover.hpp/.cpp | `CEvCover` — per-source fact coverage ranges + digest |
| ev_facts.hpp/.cpp | `CEvFacts` replay index + `CEvFactSync` requester/responder |
| ev_routing.hpp | routing predicates + `CEvDrainQueue` (header-only) |

## ev_envelope — SvEvEnvelope

The parsed/to-be-sent 1090 envelope. Fields: `v` (==1), `op`/`oh`
(operation name + "sha256:" hash), `run`, `id` (uuid v4, the dedupe
key), `src` (sender party — checked against the server-stamped `sd`),
`role`, `seq` (per-(src,run) counter from 1), `t` (fleet ms, 0 = none),
`age` (sender-side ms since creation, refreshed on resend), `ttl_s`,
`n` (event name), `p` (payload), `tgt` (world-model target link),
`ack` (sender wants acks). Sticky facts (P4F-03): `st`==1, `fq` =
per-(src,run) fact sequence, `rl` = relaying party on a replay.

Functions: `toJson()` (the wire "ms"), `evEnvelopeParse` (validate;
`why` drop reason), `evEnvelopeExpired` (age-based TTL on the receive
clock), `evMakeUuid4`.

## ev_bus — CEventBus

The front end the supervisor wires up through `std::function` hooks:
`send_msg` (enqueue a wire message), `deliver` (push an accepted
envelope into the core + sensor lane), `journal`, `context`
(`EvBusContext` — op hash, run id, self party/role, started flag,
event TTLs, sticky events, bound parties), `persist_seq`, `now_mono`,
`now_fleet_ms`, `notify` (UNDELIVERED → GCS), `boot_id` (persistence),
`fact_known` (sticky dedupe against the fact store).

API:

- `publish(name, payload, target)` — emit a 1090 envelope; returns the
  wire message ({} when inactive).
- `onWire(jMsg, path)` — inbound 1090: parse → op hash → sd identity →
  run/pre-START → ttl → dedupe → ordering; queues a 1091 id when the
  envelope asked for acks.
- `onAck(ms, sd)` — inbound 1091 → delivery tracker.
- `onRoster(ms, sd)` — inbound 1092 → learned recipients + heard stamp.
- `onPartyBack(party)` — roster back-edge: resend unexpired unacked
  events oldest-first + join the party to live events it missed.
- `onStart()` — START committed: deliver still-valid buffered events.
- `onTick()` (~100 ms heartbeat): gap-buffer sweep, ack flush, retry
  schedule, the 5 s presence beacon (silent while the full roster runs).
- `sendSys(name, payload, to)` — unicast sys.* envelope (facts.req /
  facts.done; untracked, unacked).
- `sendFactReplay(fact, to)` — replay a held fact with `rl`=self.
- `syncContext`, `reset`, `resetAll`, `onPartyRemoved`,
  `setBackSilenceMs`, `markDirty`/`consumeDirty`.
- persistence: `setBusSeq`/`busSeq`, `setFactSeq`/`factSeq`,
  `stateJson`/`restoreState` (per-source ordering + recent ids).
- status counters: `m_events_out/in`, `m_duplicates`, `m_drops`,
  `m_gaps`, `m_received_via`, `pendingEvents`, `undeliveredTotal`,
  `avgDeliveryMs`, `undeliveredJson` (the 1087 "bus" block).

Internals: `drop` (rate-limited journal), `deliverEnv`,
`ingestAndDeliver`, `deliverReleased`, `flushPreStart`, `noteAck`,
`flushAcks`, `expectedFor` (union of registered `IEvRecipients`
sources − self − lost), `sendRetries`, `learnPeer`, `heard`,
`sendBeacon`; members `m_dedupe_store`, `m_delivery_tracker`,
`m_ack_sender`, `m_learned_recipients`, `m_pre_start_events`.

## ev_dedupe — CEvDedupe

Receiver-side duplicate suppression + per-source ordering (F3/F5).
`check()` → `EvDedupeVerdict` DELIVER/BUFFERED/DUPLICATE. A seq gap
holds up to `EV_SEQ_BUFFER` (16) events or `EV_GAP_TIMEOUT_MS` (2 s),
then flushes in order — `on_gap(src, lo, hi)` reports each lost range,
`on_late(src, seq)` reports old-but-new seqs. The id cache keeps an id
duplicate until both `EV_ID_CACHE` (4096, hard `EV_ID_HARD_MAX` 65536)
and the keep window (max of `EV_ID_TTL_MS` 30 min and the event's ttl)
pass. Pre-START buffering: `EV_PRESTART_TTL_MS` 30 s /
`EV_PRESTART_MAX` 64.

## ev_delivery — CEvDelivery + IEvRecipients

Sender-side reliability (P4A-05). Tracks a pending party set per
published event; retries on the 1/2/4/8 s then 10 s cadence, per missing
party (`tg` = party), until all acked (DELIVERED) or TTL
(UNDELIVERED). Catch-up resends unexpired unacked events paced at
`EV_CATCHUP_MS` when a party returns. Late joiners (`join()`) attach to
live events of their run; an event stays live until TTL even when
every known party acked; no-recipient events end NO_RECIPIENTS at TTL.
Sticky facts (`st`==1) never TTL-expire — they retry until every
expected party acks or the party leaves the binding (`removeParty`),
slowing to `EV_FACT_TAIL_MS` after `EV_FACT_SLOW_MS`.

- `IEvRecipients` — pluggable recipient sources (`recipients(run)`);
  `CEvLearnedRecipients` learns parties from their 1090/1092 traffic.
- `EvSend` — a due retransmit; `EvDeliveryReport` — journal outcomes.
- Persistence rides the run file ("bus"."dlv"): same-boot restores
  resume with folded ages; new-boot events report UNDELIVERED "reboot".

## ev_ack — CEvAckOut + evAckParse

`CEvAckOut` batches outbound acks: one 1091 per (target, run), flushed
at `EV_ACK_MAX_IDS` (32) ids or `EV_ACK_FLUSH_MS` (200 ms) wait on the
first id, backlog-capped (`EV_ACK_BACKLOG` 512). `queue()` per accepted
envelope, `poll()` from the tick. `evAckParse` validates an inbound
1091 "ms" → `SvEvAck` {run, from, ids}.

## ev_roster — CEvRoster

The peer table + `ALIVE → STALE → LOST → ALIVE` ladder on the local
monotonic clock. Stale: no roster for 3/hz s (hz = the peer's
advertised rate, default 0.2 → 15 s). Lost: max(`sv_peer_lost_s`,
2 × stale). A roster from a LOST peer flips it back. `note()` (a
validated 1092) and `tick()` return `EvRosterTransition`s so the
supervisor journals ROSTER lines and raises local `sys.peer_lost` /
`sys.peer_back` events exactly once per change.

Acceptance mirrors 1090: v==1, non-empty src == stamped sd, same op
hash, same run — except while our engine is READY (any run accepted).
Peers outside a non-empty binding are ignored. Also an `IEvRecipients`
source: contributes every non-lost peer of the run and keeps LOST
parties out of the bus's pending sets. `EvRosterPeerView` is the read
view (role, state, last-heard age, position fields for sep/allocation).

## ev_clock — CEvClock

The fleet clock = the comm server's clock. Keeps local monotonic + an
offset fed by two sample kinds:

1. `onConnectPush(ts, rx_mono)` — the 9007 `ts` stamp; coarse
   (`EV_CLOCK_COARSE_ERR_MS` 2 s).
2. `onPong(tx_mono, rx_mono, ts, bid)` — a 9005 pong; offset =
   ts − (tx + rtt/2). Inside a burst id `b`, only the best RTT so far
   is a candidate.

A fresh (quality-2) sync rejects a much-worse sample as a queueing
spike (`EV_CLOCK_SPIKE_*`); holdover accepts everything.
`nowFleet()` = mono + offset; `clockQuality()`: 2 = synced within
`EV_CLOCK_FRESH_MS` (10 min), 1 = holdover, 0 = never synced — callers
gate envelope/roster `t` on it. Drift modelled at ~50 ppm
(`EV_CLOCK_DRIFT_NUM/DEN`).

## ev_cover — CEvCover

Per-source fact coverage as merged `fq` ranges (P4F-03).
`cover[src]` = disjoint ranges of held facts; canonical text
"src:lo-hi,lo-hi;src2:..." — `digest()` is the first 16 hex of SHA-256
over it (the roster "fx" field; hash injected, stays crypto-free).
`add`, `contains`, `count` (roster "fn"), `encode`, `haveJson` (the
sys.facts.req "have" payload), `missing(src, have_ranges)` (the
responder's send list for one source).

## ev_facts — CEvFacts + CEvFactSync

`CEvFacts` — the held-fact replay index: one wire copy per held sticky
envelope keyed (src, fq) for dedupe (`known`) and serving (`envOf`,
`detIdOf`, `missing`); bounds `EV_FACTS_MAX_NONDET` 256 /
`EV_FACTS_MAX_DET` 20000; `note`, `covered`, `cover`/`haveJson`,
`evictOverflow`, `stateJson`/`restoreState`.

`CEvFactSync` — the requester/responder state machine: one responder at
a time (`nextResponder` — live bound peers with fx != ours by fn
descending, then bound GCS parties), 3 s answer window (`requestDue`),
wrap-around rounds with a 10 s pause; `noteRequested`/`noteDone`/
`dropPeer`. Responder side: per-requester paced replay queue
(`queueServe`, `pollServe` ~10/s, `serveDone`, `serveParties`,
`serving`), `requestSpam` drops requesters faster than 1/3 s.
`EvFactPeer` is the planner's peer view (party, fx digest, fn count,
is_ground_station).

## ev_routing — routing predicates + CEvDrainQueue

Header-only pure routing decisions:

- `evEmitLegs()` — a supervisor emit goes to this unit's modules only
  (the inter-unit 1061 leg is gone, GF-02).
- `evShouldRepublish(allow_fleet, bus_active, started, declared)` — a
  local module event becomes a 1090 envelope only for a package-declared
  event on an active bus inside a started run.
- `evStartRunIdOk(has_fleet, run_id, prev_run)` — a fleet run id is
  single-use (peers keep (src, run) ordering).
- `CEvDrainQueue<T>` — the single-drainer delivery queue: producers
  push under the bus lock, one drainer pops without the lock and feeds
  the core/lanes (`push`, `drain`, guarded wait).
