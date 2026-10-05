/**
 * @file test_ev_bus.cpp
 * @brief standalone tests for the P4A-04 fleet event bus (1090 DE_EVENT).
 *
 * Pure bus/dedupe/envelope only - no de_comm objects, no sockets: the
 * CEventBus hooks (send_msg/deliver/journal/context/now_mono) are wired
 * to in-test fakes, and a manually advanced clock drives the gap and
 * pre-START timeouts.
 *
 * Build & run:  make -C src/test ev-bus   &&   ./src/test/test_ev_bus
 */
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/bus/ev_envelope.hpp"
#include "../de_mission_supervisor/bus/ev_dedupe.hpp"
#include "../de_mission_supervisor/bus/ev_delivery.hpp"
#include "../de_mission_supervisor/bus/ev_ack.hpp"
#include "../de_mission_supervisor/bus/ev_bus.hpp"
#include "../de_mission_supervisor/bus/ev_routing.hpp"

#include <atomic>
#include <chrono>
#include <thread>

using namespace de::mission_supervisor;
using namespace de::mission_supervisor::bus;
using Json = nlohmann::json;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))


// ------------------------------------------------------------- harness

static int64_t g_now = 100000;              // fake steady ms

static SvEvEnvelope makeEnv (const std::string& src, const int64_t seq,
                             const std::string& run = "run-1",
                             const std::string& oh = "sha256:op",
                             const std::string& id = "")
{
    SvEvEnvelope e;
    e.v = 1; e.op = "op1"; e.oh = oh; e.run = run;
    e.id = id.empty() ? ("id-" + src + "-" + std::to_string(seq)) : id;
    e.src = src; e.role = "scout"; e.seq = seq;
    e.age = 0; e.ttl_s = 300; e.n = "staging.ready";
    e.p = Json{{"k", 1}};
    return e;
}

static Json_de wireOf (const SvEvEnvelope& e, const std::string& sd)
{
    return Json{{"ms", e.toJson()}, {"sd", sd}};
}

struct BusFixture
{
    bus::CEventBus bus;
    EvBusContext   ctx;
    std::vector<SvEvEnvelope> delivered;
    std::vector<Json_de>      sent;       // 1090/1091
    std::vector<Json_de>      beacons;    // 1092 presence (P4A-05)
    std::vector<std::pair<std::string, Json_de>> journal;

    BusFixture ()
    {
        ctx.fleet_active = true;
        ctx.operation_name = "op1"; ctx.operation_hash = "sha256:op"; ctx.run_id = "run-1";
        ctx.self_party_id = "SELF"; ctx.role = "scout"; ctx.run_started = true;
        bus.context = [this] () { return ctx; };
        bus.now_mono = [] () { return g_now; };
        bus.deliver = [this] (const SvEvEnvelope& e) { delivered.push_back(e); };
        bus.send_msg = [this] (const Json_de& m)
        {
            (m.value("mt", 0) == 1092 ? beacons : sent).push_back(m);
        };
        bus.journal = [this] (const std::string& k, const Json_de& f)
        { journal.push_back({k, f}); };
    }

    int journalCount (const std::string& kind) const
    {
        int n = 0;
        for (const auto& j : journal) if (j.first == kind) ++n;
        return n;
    }
    bool journalHas (const std::string& kind, const std::string& key,
                     const std::string& val) const
    {
        for (const auto& j : journal)
            if (j.first == kind && j.second.contains(key) &&
                j.second[key].is_string() &&
                j.second[key].get<std::string>() == val)
                return true;
        return false;
    }
};


// ------------------------------------------------------------- envelope

static bool test_envelope_roundtrip ()
{
    SvEvEnvelope e = makeEnv("U1", 17);
    e.t = 1727431200123LL; e.age = 850; e.ttl_s = 120;
    e.n = "phone.signal"; e.p = Json{{"rssi", -60}}; e.tgt = "tg9";
    e.ack = true;

    const Json_de j = e.toJson();
    ASSERT_EQ(j["v"].get<int>(), 1);
    ASSERT_EQ(j["oh"].get<std::string>(), "sha256:op");
    ASSERT_EQ(j["run"].get<std::string>(), "run-1");
    ASSERT_EQ(j["seq"].get<int64_t>(), 17);
    ASSERT_EQ(j["ttl"].get<int64_t>(), 120);
    ASSERT_EQ(j["n"].get<std::string>(), "phone.signal");

    SvEvEnvelope back;
    std::string why;
    ASSERT_TRUE(evEnvelopeParse(j, back, why));
    ASSERT_EQ(back.src, "U1");
    ASSERT_EQ(back.seq, 17);
    ASSERT_EQ(back.t, 1727431200123LL);
    ASSERT_EQ(back.age, 850);
    ASSERT_EQ(back.ttl_s, 120);
    ASSERT_EQ(back.tgt, "tg9");
    ASSERT_TRUE(back.ack);
    ASSERT_EQ(back.p["rssi"].get<int>(), -60);
    return true;
}

static bool test_envelope_parse_failures ()
{
    SvEvEnvelope e;
    std::string why;

    ASSERT_FALSE(evEnvelopeParse(Json::array(), e, why));       // not obj
    ASSERT_FALSE(evEnvelopeParse(Json{{"v", 2}, {"run","r"}, {"id","i"},
                        {"src","s"}, {"seq",1}, {"ttl",10}, {"age",0},
                        {"n","x"}}, e, why));                   // v != 1
    ASSERT_FALSE(evEnvelopeParse(Json{{"v",1}, {"id","i"},
                        {"src","s"}, {"seq",1}, {"ttl",10}, {"age",0},
                        {"n","x"}}, e, why));                   // no run
    ASSERT_FALSE(evEnvelopeParse(Json{{"v",1}, {"run","r"}, {"id","i"},
                        {"src","s"}, {"seq",0}, {"ttl",10}, {"age",0},
                        {"n","x"}}, e, why));                   // seq < 1
    ASSERT_FALSE(evEnvelopeParse(Json{{"v",1}, {"run","r"}, {"id","i"},
                        {"src","s"}, {"seq",1}, {"ttl",0}, {"age",0},
                        {"n","x"}}, e, why));                   // ttl <= 0
    ASSERT_FALSE(evEnvelopeParse(Json{{"v",1}, {"run","r"}, {"id","i"},
                        {"src","s"}, {"seq",1}, {"ttl",10}, {"age",-1},
                        {"n","x"}}, e, why));                   // age < 0
    return true;
}

static bool test_envelope_expiry ()
{
    SvEvEnvelope e = makeEnv("U1", 1);
    e.age = 850; e.ttl_s = 1;                    // 1000 ms
    // CLOCK.md T1: current age = age + (now - rx_mono); wall clock is
    // never consulted
    ASSERT_FALSE(evEnvelopeExpired(e, 1000, 1000));          // 850 <= 1000
    ASSERT_FALSE(evEnvelopeExpired(e, 1000, 1149));          // 999 <= 1000
    ASSERT_TRUE (evEnvelopeExpired(e, 1000, 1151));          // 1001 > 1000
    // buffered for a while, re-checked before delivery
    ASSERT_TRUE (evEnvelopeExpired(e, 1000, 5000));
    return true;
}


// ------------------------------------------------------------- dedupe

static bool test_dedupe_duplicate ()
{
    CEvDedupe d;
    SvEvEnvelope e = makeEnv("U1", 1);
    ASSERT_TRUE(d.ingest(e, g_now) == EvDedupeVerdict::DELIVER);
    // same id again -> silent dup regardless of seq bookkeeping
    ASSERT_TRUE(d.ingest(e, g_now) == EvDedupeVerdict::DUPLICATE);
    // a different id with the same seq is a late arrival, not a dup
    SvEvEnvelope late = e; late.id = "other-id";
    bool late_seen = false;
    d.on_late = [&late_seen] (const std::string&, const int64_t)
    { late_seen = true; };
    ASSERT_TRUE(d.ingest(late, g_now) == EvDedupeVerdict::DELIVER);
    ASSERT_TRUE(late_seen);
    return true;
}

static bool test_dedupe_eviction ()
{
    CEvDedupe d;
    // more than EV_ID_CACHE ids inside the 30 min window: nothing evicts
    // (an id is forgotten only when BOTH bounds are passed)
    for (int i = 0; i < (int) CEvDedupe::EV_ID_CACHE + 4; ++i)
    {
        const std::string id = "evict-" + std::to_string(i);
        ASSERT_FALSE(d.isDup(id));
        d.markSeen(id, g_now);
    }
    ASSERT_TRUE(d.isDup("evict-0"));
    ASSERT_EQ(d.idCount(), CEvDedupe::EV_ID_CACHE + 4);

    // past the window the cache trims back to EV_ID_CACHE, oldest first
    d.markSeen("late", g_now + CEvDedupe::EV_ID_TTL_MS + 1);
    ASSERT_FALSE(d.isDup("evict-0"));
    ASSERT_FALSE(d.isDup("evict-4"));
    ASSERT_TRUE (d.isDup("evict-5"));
    ASSERT_TRUE (d.isDup("late"));
    ASSERT_EQ(d.idCount(), CEvDedupe::EV_ID_CACHE);
    return true;
}

static bool test_dedupe_window_vs_size ()
{
    CEvDedupe d;
    SvEvEnvelope e = makeEnv("U1", 1);
    ASSERT_TRUE(d.ingest(e, g_now) == EvDedupeVerdict::DELIVER);
    // a small cache keeps the id even after 30 min ("whichever is larger")
    d.markSeen("x", g_now + CEvDedupe::EV_ID_TTL_MS + 1);
    ASSERT_TRUE(d.isDup(e.id));

    // an event whose ttl exceeds 30 min is remembered for its whole ttl,
    // even when the cache is over EV_ID_CACHE
    CEvDedupe big;
    SvEvEnvelope lng = makeEnv("U1", 1);
    lng.id = "long"; lng.ttl_s = 3600;          // 60 min
    ASSERT_TRUE(big.ingest(lng, g_now) == EvDedupeVerdict::DELIVER);
    for (int i = 0; i < (int) CEvDedupe::EV_ID_CACHE + 10; ++i)
        big.markSeen("f" + std::to_string(i),
                     g_now + CEvDedupe::EV_ID_TTL_MS + 1000);
    ASSERT_TRUE(big.isDup("long"));             // 31 min < its 60 min ttl
    big.markSeen("tail", g_now + 3600 * 1000 + 1);
    ASSERT_FALSE(big.isDup("long"));            // past its ttl -> evicted
    return true;
}

static bool test_dedupe_hard_cap ()
{
    CEvDedupe d;
    // a flood of unique ids inside the window still cannot grow forever
    for (size_t i = 0; i < CEvDedupe::EV_ID_HARD_MAX + 10; ++i)
        d.markSeen("h" + std::to_string(i), g_now);
    ASSERT_TRUE(d.idCount() <= CEvDedupe::EV_ID_HARD_MAX);
    ASSERT_FALSE(d.isDup("h0"));
    return true;
}

static bool test_dedupe_ordering ()
{
    CEvDedupe d;
    std::vector<int64_t> gaps;
    d.on_gap = [&gaps] (const std::string&, const int64_t lo,
                        const int64_t hi)
    { gaps.push_back(lo); gaps.push_back(hi); };

    // in-order from two sources
    ASSERT_TRUE(d.ingest(makeEnv("A", 1), g_now) == EvDedupeVerdict::DELIVER);
    ASSERT_TRUE(d.ingest(makeEnv("A", 2), g_now) == EvDedupeVerdict::DELIVER);
    ASSERT_EQ(d.nextSeq("A"), 3);

    // seq 4 arrives before 3: held
    ASSERT_TRUE(d.ingest(makeEnv("A", 4), g_now) == EvDedupeVerdict::BUFFERED);
    ASSERT_EQ(d.bufferedFor("A"), 1);
    // seq 3 fills the gap -> delivered on ingest, AND releases the
    // now-contiguous held seq 4 immediately (no gap wait)
    ASSERT_TRUE(d.ingest(makeEnv("A", 3), g_now) == EvDedupeVerdict::DELIVER);
    auto due = d.popContiguous("A");
    ASSERT_EQ(due.size(), (size_t) 1);
    ASSERT_EQ(due[0].envelope.seq, 4);
    ASSERT_EQ(d.nextSeq("A"), 5);
    ASSERT_TRUE(gaps.empty());          // 3 arrived, no missing range

    // real gap: seq 8 while next is 5 -> held; 5..7 never arrive
    ASSERT_TRUE(d.ingest(makeEnv("A", 8), g_now) == EvDedupeVerdict::BUFFERED);
    due = d.popDue(g_now + 2 * CEvDedupe::EV_GAP_TIMEOUT_MS);
    ASSERT_EQ(due.size(), (size_t) 1);
    ASSERT_EQ(due[0].envelope.seq, 8);
    ASSERT_EQ(gaps.size(), (size_t) 2);
    ASSERT_EQ(gaps[0], 5);              // BUS_GAP src=A missed 5..7
    ASSERT_EQ(gaps[1], 7);
    ASSERT_EQ(d.nextSeq("A"), 9);

    // per-source isolation: B's seq is untouched by A's gaps
    ASSERT_EQ(d.nextSeq("B"), 1);
    ASSERT_TRUE(d.ingest(makeEnv("B", 1), g_now) == EvDedupeVerdict::DELIVER);
    ASSERT_EQ(d.nextSeq("B"), 2);
    return true;
}

static bool test_dedupe_buffer_cap ()
{
    CEvDedupe d;
    std::vector<std::pair<int64_t, int64_t>> gaps;
    d.on_gap = [&gaps] (const std::string&, const int64_t lo,
                        const int64_t hi) { gaps.push_back({lo, hi}); };
    // EV_SEQ_BUFFER out-of-order events are held...
    for (int i = 0; i < (int) CEvDedupe::EV_SEQ_BUFFER; ++i)
        ASSERT_TRUE(d.ingest(makeEnv("A", 100 + i), g_now) ==
                    EvDedupeVerdict::BUFFERED);
    ASSERT_TRUE(d.popDue(g_now).empty());       // window still open
    // ...one more gives the gap up at once: nothing is dropped, all
    // EV_SEQ_BUFFER+1 deliver in seq order and the gap is journaled
    ASSERT_TRUE(d.ingest(makeEnv("A", 100 + CEvDedupe::EV_SEQ_BUFFER),
                         g_now) == EvDedupeVerdict::BUFFERED);
    auto due = d.popDue(g_now);
    ASSERT_EQ(due.size(), CEvDedupe::EV_SEQ_BUFFER + 1);
    for (size_t i = 0; i < due.size(); ++i)
        ASSERT_EQ(due[i].envelope.seq, (int64_t) (100 + i));
    ASSERT_EQ(gaps.size(), (size_t) 1);
    ASSERT_EQ(gaps[0].first, 1);
    ASSERT_EQ(gaps[0].second, 99);
    ASSERT_EQ(d.bufferedFor("A"), (size_t) 0);
    ASSERT_EQ(d.nextSeq("A"), (int64_t) (101 + CEvDedupe::EV_SEQ_BUFFER));
    return true;
}

static bool test_dedupe_same_seq_twins ()
{
    CEvDedupe d;
    int late = 0;
    d.on_late = [&late] (const std::string&, const int64_t) { ++late; };
    // two DIFFERENT events with the same seq (a restarted sender reused
    // it) are both held - neither is silently lost
    SvEvEnvelope a = makeEnv("A", 3, "run-1", "sha256:op", "twin-a");
    SvEvEnvelope b = makeEnv("A", 3, "run-1", "sha256:op", "twin-b");
    ASSERT_TRUE(d.ingest(a, g_now) == EvDedupeVerdict::BUFFERED);
    ASSERT_TRUE(d.ingest(b, g_now + 500) == EvDedupeVerdict::BUFFERED);
    ASSERT_EQ(d.bufferedFor("A"), (size_t) 2);
    ASSERT_TRUE(d.ingest(makeEnv("A", 1), g_now) == EvDedupeVerdict::DELIVER);
    ASSERT_TRUE(d.ingest(makeEnv("A", 2), g_now) == EvDedupeVerdict::DELIVER);
    auto due = d.popContiguous("A");
    ASSERT_EQ(due.size(), (size_t) 2);
    ASSERT_EQ(due[0].envelope.id, "twin-a");
    ASSERT_EQ(due[1].envelope.id, "twin-b");
    ASSERT_EQ(late, 1);                 // the second one journals late
    ASSERT_EQ(d.nextSeq("A"), 4);
    return true;
}

static bool test_dedupe_gap_timer_earliest ()
{
    CEvDedupe d;
    // seq 5 held at t0; seq 3 (lower) arrives at t0+1900 and becomes the
    // front - the 2 s window still runs from t0, so nothing waits > 2 s
    ASSERT_TRUE(d.ingest(makeEnv("A", 5), g_now) == EvDedupeVerdict::BUFFERED);
    ASSERT_TRUE(d.ingest(makeEnv("A", 3), g_now + 1900) ==
                EvDedupeVerdict::BUFFERED);
    ASSERT_TRUE(d.popDue(g_now + 1999).empty());
    auto due = d.popDue(g_now + CEvDedupe::EV_GAP_TIMEOUT_MS);
    ASSERT_EQ(due.size(), (size_t) 2);
    ASSERT_EQ(due[0].envelope.seq, 3);
    ASSERT_EQ(due[1].envelope.seq, 5);
    return true;
}

static bool test_dedupe_forget ()
{
    CEvDedupe d;
    SvEvEnvelope e = makeEnv("A", 4);
    ASSERT_TRUE(d.ingest(e, g_now) == EvDedupeVerdict::BUFFERED);
    // dropped before delivery -> forgotten -> a resend is NOT a dup
    d.forget(e.id);
    ASSERT_FALSE(d.isDup(e.id));
    d.popDue(g_now + CEvDedupe::EV_GAP_TIMEOUT_MS);
    ASSERT_TRUE(d.ingest(e, g_now + 3000) != EvDedupeVerdict::DUPLICATE);
    // the stale ring entry of the forgotten id must not evict the
    // re-noted one later
    ASSERT_TRUE(d.isDup(e.id));
    return true;
}

static bool test_dedupe_state_roundtrip ()
{
    CEvDedupe d;
    ASSERT_TRUE(d.ingest(makeEnv("A", 1), g_now) == EvDedupeVerdict::DELIVER);
    ASSERT_TRUE(d.ingest(makeEnv("A", 2), g_now) == EvDedupeVerdict::DELIVER);
    const Json_de st = d.stateJson(256);

    // a restarted receiver resumes the source's position and still
    // knows the recent ids
    CEvDedupe r;
    r.restoreState(st, g_now + 10);
    ASSERT_EQ(r.nextSeq("A"), 3);
    ASSERT_TRUE(r.ingest(makeEnv("A", 2), g_now) ==
                EvDedupeVerdict::DUPLICATE);    // replay of a delivered one
    ASSERT_TRUE(r.ingest(makeEnv("A", 3), g_now) ==
                EvDedupeVerdict::DELIVER);      // no false gap, no hold

    // the id list is capped to the newest entries
    CEvDedupe m;
    for (int i = 0; i < 10; ++i) m.markSeen("m" + std::to_string(i), g_now);
    const Json_de cap = m.stateJson(3);
    ASSERT_EQ(cap["ids"].size(), (size_t) 3);
    ASSERT_EQ(cap["ids"][0].get<std::string>(), "m7");
    ASSERT_EQ(cap["ids"][2].get<std::string>(), "m9");
    return true;
}

static bool test_dedupe_run_reset ()
{
    CEvDedupe d;
    ASSERT_TRUE(d.ingest(makeEnv("A", 1, "run-1"), g_now) ==
                EvDedupeVerdict::DELIVER);
    ASSERT_TRUE(d.ingest(makeEnv("A", 2, "run-1"), g_now) ==
                EvDedupeVerdict::DELIVER);
    // a new run restarts the source's sequence at 1 (fresh event ids)
    ASSERT_TRUE(d.ingest(makeEnv("A", 1, "run-2", "sha256:op", "r2-1"),
                         g_now) == EvDedupeVerdict::DELIVER);
    ASSERT_EQ(d.nextSeq("A"), 2);
    return true;
}


// ------------------------------------------------------------- bus

static bool test_bus_publish ()
{
    BusFixture f;
    Json_de wire = f.bus.publish("staging.ready", Json{{"x", 1}});
    ASSERT_EQ(wire["mt"].get<int>(), 1090);
    ASSERT_EQ(wire["tg"].get<std::string>(), "_GD_");
    const Json_de& ms = wire["ms"];
    ASSERT_EQ(ms["v"].get<int>(), 1);
    ASSERT_EQ(ms["oh"].get<std::string>(), "sha256:op");
    ASSERT_EQ(ms["run"].get<std::string>(), "run-1");
    ASSERT_EQ(ms["src"].get<std::string>(), "SELF");
    ASSERT_EQ(ms["role"].get<std::string>(), "scout");
    ASSERT_EQ(ms["seq"].get<int64_t>(), 1);
    ASSERT_EQ(ms["t"].get<int64_t>(), 0);   // fleet clock lands in P4A-07
    ASSERT_EQ(ms["age"].get<int64_t>(), 0);
    ASSERT_EQ(ms["ttl"].get<int64_t>(), 300);   // default
    ASSERT_EQ(ms["n"].get<std::string>(), "staging.ready");
    ASSERT_FALSE(ms["id"].get<std::string>().empty());
    ASSERT_EQ(f.delivered.size(), (size_t) 1);       // local delivery
    ASSERT_EQ(f.sent.size(), (size_t) 1);
    ASSERT_EQ(f.bus.m_events_out, 1);
    ASSERT_EQ(f.journalCount("BUS_OUT"), 1);

    // event_ttl override
    f.ctx.event_ttl_s["attack.done"] = 42;
    wire = f.bus.publish("attack.done", Json::object());
    ASSERT_EQ(wire["ms"]["ttl"].get<int64_t>(), 42);
    ASSERT_EQ(wire["ms"]["seq"].get<int64_t>(), 2);   // per-run counter
    return true;
}

static bool test_bus_own_echo ()
{
    BusFixture f;
    const Json_de wire = f.bus.publish("staging.ready", Json::object());
    const std::string id = wire["ms"]["id"].get<std::string>();
    // a server echo carries the same id back -> dup, no second delivery
    f.bus.onWire(Json{{"ms", wire["ms"]}, {"sd", "SELF"}});
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    ASSERT_EQ(f.bus.m_duplicates, 1);
    ASSERT_EQ(f.bus.m_events_in, 0);           // `in` counts remote accepts only
    return true;
}

static bool test_bus_inactive ()
{
    BusFixture f;
    f.ctx.fleet_active = false;
    ASSERT_TRUE(f.bus.publish("x", Json::object()).empty());
    ASSERT_TRUE(f.sent.empty());
    ASSERT_TRUE(f.delivered.empty());
    return true;
}

static bool test_bus_receive_pipeline ()
{
    BusFixture f;
    // happy path: parse -> oh -> run -> sd -> ttl -> dedupe -> seq
    f.bus.onWire(wireOf(makeEnv("U1", 1), "U1"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    ASSERT_EQ(f.delivered[0].src, "U1");
    ASSERT_EQ(f.bus.m_events_in, 1);
    ASSERT_EQ(f.journalCount("BUS_IN"), 1);

    // version rejection
    SvEvEnvelope bad = makeEnv("U1", 2);
    bad.v = 9;
    f.bus.onWire(wireOf(bad, "U1"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    ASSERT_EQ(f.bus.m_drops, 1);
    ASSERT_EQ(f.journalCount("BUS_DROP"), 1);

    // op hash mismatch -> "other operation"
    SvEvEnvelope e2 = makeEnv("U1", 2);
    e2.oh = "sha256:other";
    f.bus.onWire(wireOf(e2, "U1"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "other operation"));

    // other run while RUNNING -> drop (the run IS started here)
    SvEvEnvelope e3 = makeEnv("U1", 1, "other-run");
    f.bus.onWire(wireOf(e3, "U1"));
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "other run"));

    // sender identity: envelope src must equal the stamped sd
    SvEvEnvelope e4 = makeEnv("U2", 1);
    f.bus.onWire(wireOf(e4, "U3"));                 // src U2, sd U3
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "sender mismatch"));

    // ttl dead on arrival
    SvEvEnvelope e5 = makeEnv("U1", 5);
    e5.id = "dead"; e5.age = 9999; e5.ttl_s = 1;
    f.bus.onWire(wireOf(e5, "U1"));
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "ttl expired"));

    // out-of-order buffers until the gap window closes
    SvEvEnvelope e6 = makeEnv("U9", 5);             // next for U9 is 1
    f.bus.onWire(wireOf(e6, "U9"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    g_now += CEvDedupe::EV_GAP_TIMEOUT_MS + 10;
    f.bus.onTick();
    ASSERT_EQ(f.delivered.size(), (size_t) 2);
    ASSERT_EQ(f.delivered[1].seq, 5);
    ASSERT_EQ(f.bus.m_gaps, 1);
    ASSERT_EQ(f.journalCount("BUS_GAP"), 1);
    return true;
}

static bool test_bus_prestart ()
{
    BusFixture f;
    f.ctx.run_started = false;          // READY - the run id is still ""
    f.ctx.run_id = "";

    // correct oh, future run: buffered (no delivery, no drop)
    SvEvEnvelope e = makeEnv("U1", 1, "run-2");
    f.bus.onWire(wireOf(e, "U1"));
    ASSERT_TRUE(f.delivered.empty());
    ASSERT_EQ(f.bus.m_drops, 0);

    // 30 s without the matching START -> prestart expired
    g_now += CEvDedupe::EV_PRESTART_TTL_MS + 10;
    f.bus.onTick();
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "prestart expired"));
    return true;
}

static bool test_bus_prestart_flush ()
{
    BusFixture f;
    f.ctx.run_started = false;
    f.ctx.run_id = "";
    f.bus.onWire(wireOf(makeEnv("U1", 1, "run-9"), "U1"));
    f.bus.onWire(wireOf(makeEnv("U1", 2, "run-9"), "U1"));
    f.bus.onWire(wireOf(makeEnv("U1", 7, "run-9"), "U1"));   // gap 3..6
    ASSERT_TRUE(f.delivered.empty());

    // START lands for run-9: buffered events re-enter the pipeline in
    // order - 1 and 2 deliver, 7 holds its gap window (fresh anchor)
    f.ctx.run_id = "run-9";
    f.ctx.run_started = true;
    f.bus.onStart();
    ASSERT_EQ(f.delivered.size(), (size_t) 2);
    ASSERT_EQ(f.delivered[0].seq, 1);
    ASSERT_EQ(f.delivered[1].seq, 2);

    g_now += CEvDedupe::EV_GAP_TIMEOUT_MS + 10;
    f.bus.onTick();
    ASSERT_EQ(f.delivered.size(), (size_t) 3);
    ASSERT_EQ(f.delivered[2].seq, 7);
    ASSERT_EQ(f.bus.m_gaps, 1);

    // a buffered event of a DIFFERENT run dies when START commits
    f.ctx.run_started = false;
    f.bus.onWire(wireOf(makeEnv("U2", 1, "run-elsewhere"), "U2"));
    f.ctx.run_id = "run-9"; f.ctx.run_started = true;
    f.bus.onStart();
    ASSERT_EQ(f.delivered.size(), (size_t) 3);
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "other run"));
    return true;
}

static bool test_bus_prestart_cap ()
{
    BusFixture f;
    f.ctx.run_started = false;
    f.ctx.run_id = "";
    // 72 pre-START arrivals, unique ids: the queue keeps the newest 64
    for (int i = 0; i < (int) CEvDedupe::EV_PRESTART_MAX + 8; ++i)
    {
        SvEvEnvelope e = makeEnv("U1", 1, "run-2");
        e.id = "cap-" + std::to_string(i);
        f.bus.onWire(wireOf(e, "U1"));
    }
    f.ctx.run_id = "run-2"; f.ctx.run_started = true;
    f.bus.onStart();
    // 64 flush through the pipeline (seq 1 delivers, the rest as late)
    ASSERT_EQ(f.delivered.size(), (size_t) CEvDedupe::EV_PRESTART_MAX);
    ASSERT_EQ(f.delivered.front().id, "cap-8");     // 0..7 dropped off
    return true;
}

static bool test_bus_persist_seq ()
{
    BusFixture f;
    f.bus.publish("a", Json::object());
    f.bus.publish("b", Json::object());
    ASSERT_EQ(f.bus.busSeq(), 2);
    ASSERT_TRUE(f.bus.consumeDirty());              // needs a run write
    ASSERT_FALSE(f.bus.consumeDirty());             // once

    // a "restart" reloads the persisted seq - the next publish continues
    BusFixture g;
    g.bus.setBusSeq(f.bus.busSeq());
    Json_de wire = g.bus.publish("c", Json::object());
    ASSERT_EQ(wire["ms"]["seq"].get<int64_t>(), 3);
    return true;
}

static bool test_bus_journal_rate_limit ()
{
    BusFixture f;
    for (int i = 0; i < 5; ++i)
    {
        SvEvEnvelope e = makeEnv("U1", 1);
        e.id = "bad" + std::to_string(i);
        e.oh = "sha256:nope";
        f.bus.onWire(wireOf(e, "U1"));
    }
    // 5 drops counted, <= 1 journal line per reason per second
    ASSERT_EQ(f.bus.m_drops, 5);
    ASSERT_EQ(f.journalCount("BUS_DROP"), 1);
    // a second later the reason journals again
    g_now += 1100;
    SvEvEnvelope e = makeEnv("U1", 1);
    e.id = "bad6"; e.oh = "sha256:nope";
    f.bus.onWire(wireOf(e, "U1"));
    ASSERT_EQ(f.journalCount("BUS_DROP"), 2);
    return true;
}


static bool test_bus_prestart_sender_check ()
{
    BusFixture f;
    f.ctx.run_started = false;
    f.ctx.run_id = "";
    // a forged src arriving before START is rejected right away - the
    // pre-START buffer only ever holds authenticated events
    SvEvEnvelope forged = makeEnv("U2", 1, "run-5");
    f.bus.onWire(wireOf(forged, "EVIL"));
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "sender mismatch"));
    f.ctx.run_id = "run-5"; f.ctx.run_started = true;
    f.bus.onStart();
    ASSERT_TRUE(f.delivered.empty());
    return true;
}

static bool test_bus_prestart_ttl_at_receive ()
{
    BusFixture f;
    f.ctx.run_started = false;
    f.ctx.run_id = "";
    // an event already dead on arrival never takes a pre-START slot
    SvEvEnvelope dead = makeEnv("U1", 1, "run-5");
    dead.age = 5000; dead.ttl_s = 1;
    f.bus.onWire(wireOf(dead, "U1"));
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "ttl expired"));
    f.ctx.run_id = "run-5"; f.ctx.run_started = true;
    f.bus.onStart();
    ASSERT_TRUE(f.delivered.empty());
    ASSERT_EQ(f.bus.m_drops, 1);
    return true;
}

static bool test_bus_overflow_flush ()
{
    BusFixture f;
    // 17 out-of-order events: the 17th gives the gap up immediately -
    // all deliver in order, BUS_GAP journals the missing 1..9
    for (int i = 0; i <= (int) CEvDedupe::EV_SEQ_BUFFER; ++i)
        f.bus.onWire(wireOf(makeEnv("U1", 10 + i), "U1"));
    ASSERT_EQ(f.delivered.size(), CEvDedupe::EV_SEQ_BUFFER + 1);
    ASSERT_EQ(f.delivered.front().seq, 10);
    ASSERT_EQ(f.delivered.back().seq,
              (int64_t) (10 + CEvDedupe::EV_SEQ_BUFFER));
    ASSERT_EQ(f.bus.m_gaps, 1);
    ASSERT_EQ(f.bus.m_drops, 0);
    return true;
}

static bool test_bus_held_expiry_forgets ()
{
    BusFixture f;
    SvEvEnvelope e = makeEnv("U1", 3);
    e.ttl_s = 1;                                // 1000 ms
    f.bus.onWire(wireOf(e, "U1"));              // held (next is 1)
    g_now += CEvDedupe::EV_GAP_TIMEOUT_MS + 10; // expires while held
    f.bus.onTick();
    ASSERT_TRUE(f.delivered.empty());
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "ttl expired"));
    // a P4A-05 style resend (same id, fresh age) still lands
    f.bus.onWire(wireOf(e, "U1"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    ASSERT_EQ(f.delivered[0].id, e.id);
    ASSERT_EQ(f.bus.m_duplicates, 0);
    return true;
}

static bool test_bus_persist_before_send ()
{
    BusFixture f;
    std::vector<std::string> order;
    int64_t persisted = -1;
    f.bus.persist_seq = [&] ()
    {
        order.push_back("persist");
        persisted = f.bus.busSeq();
    };
    f.bus.send_msg = [&] (const Json_de&) { order.push_back("send"); };
    f.bus.publish("a", Json::object());
    ASSERT_EQ(order.size(), (size_t) 2);
    ASSERT_EQ(order[0], "persist");             // on disk before it leaves
    ASSERT_EQ(order[1], "send");
    ASSERT_EQ(persisted, 1);
    return true;
}

static bool test_bus_receiver_restart ()
{
    BusFixture f;
    f.bus.onWire(wireOf(makeEnv("U1", 1), "U1"));
    f.bus.onWire(wireOf(makeEnv("U1", 2), "U1"));
    const Json_de st = f.bus.stateJson();

    BusFixture g;
    g.bus.restoreState(st);
    // the replay of a delivered event is a dup, the next seq delivers
    // at once (no 2 s false-gap hold)
    g.bus.onWire(wireOf(makeEnv("U1", 2), "U1"));
    ASSERT_EQ(g.bus.m_duplicates, 1);
    g.bus.onWire(wireOf(makeEnv("U1", 3), "U1"));
    ASSERT_EQ(g.delivered.size(), (size_t) 1);
    ASSERT_EQ(g.delivered[0].seq, 3);
    ASSERT_EQ(g.bus.m_gaps, 0);
    return true;
}

static bool test_bus_first_drop_journals ()
{
    BusFixture f;
    const int64_t saved = g_now;
    g_now = 0;                                  // a clock near zero
    SvEvEnvelope e = makeEnv("U1", 1);
    e.oh = "sha256:nope";
    f.bus.onWire(wireOf(e, "U1"));
    ASSERT_EQ(f.journalCount("BUS_DROP"), 1);
    g_now = saved;
    return true;
}

static bool test_bus_via_counters ()
{
    BusFixture f;
    f.bus.onWire(wireOf(makeEnv("U1", 1), "U1"));
    f.bus.onWire(wireOf(makeEnv("U1", 2), "U1"), "srv");
    f.bus.onWire(wireOf(makeEnv("U1", 3), "U1"), "p2p");
    ASSERT_EQ(f.bus.m_received_via["srv"], 2);
    ASSERT_EQ(f.bus.m_received_via["p2p"], 1);
    return true;
}


// ------------------------------------------------------------- delivery

static bool test_delivery_schedule ()
{
    CEvDelivery d;
    std::vector<EvDeliveryReport> reps;
    d.on_report = [&reps] (const EvDeliveryReport& r)
    { reps.push_back(r); };
    SvEvEnvelope e = makeEnv("SELF", 1);
    e.id = "dlv-1"; e.ttl_s = 300;
    d.track(e, {"U2", "U3"}, g_now);

    // nothing before 1 s; at 1 s one send per missing party (age on the
    // wire is refreshed - CLOCK.md T1)
    ASSERT_TRUE(d.poll(g_now + 999).empty());
    std::vector<EvSend> s = d.poll(g_now + 1000);
    ASSERT_EQ(s.size(), (size_t) 2);
    ASSERT_EQ(s[0].target_party, "U2");
    ASSERT_EQ(s[1].target_party, "U3");
    ASSERT_EQ(s[0].envelope.age, 1000);
    ASSERT_EQ(s[0].envelope.id, "dlv-1");

    // gaps 1, 2, 4, 8 s then every 10 s
    ASSERT_TRUE(d.poll(g_now + 2999).empty());
    ASSERT_EQ(d.poll(g_now + 3000).size(), (size_t) 2);

    // U2 acks -> only U3 keeps getting resends
    d.ack("U2", {"dlv-1"}, g_now + 3100);
    s = d.poll(g_now + 7000);
    ASSERT_EQ(s.size(), (size_t) 1);
    ASSERT_EQ(s[0].target_party, "U3");

    // U3 acks -> DELIVERED with the publish->all-acked latency
    d.ack("U3", {"dlv-1"}, g_now + 7200);
    ASSERT_EQ(reps.size(), (size_t) 1);
    ASSERT_TRUE(reps[0].delivered);
    ASSERT_EQ(reps[0].latency_ms, 7200);
    ASSERT_EQ(d.avgDeliveryMs(), 7200);
    ASSERT_EQ(d.pendingEvents(), 0);
    ASSERT_TRUE(d.poll(g_now + 100000).empty());
    return true;
}

static bool test_delivery_ttl ()
{
    CEvDelivery d;
    std::vector<EvDeliveryReport> reps;
    d.on_report = [&reps] (const EvDeliveryReport& r)
    { reps.push_back(r); };
    SvEvEnvelope e = makeEnv("SELF", 1);
    e.id = "ttl-1"; e.ttl_s = 20;                 // dies at +20 s
    d.track(e, {"U2"}, g_now);
    ASSERT_EQ(d.poll(g_now + 1000).size(), (size_t) 1);
    ASSERT_EQ(d.poll(g_now + 3000).size(), (size_t) 1);
    ASSERT_EQ(d.poll(g_now + 7000).size(), (size_t) 1);
    ASSERT_EQ(d.poll(g_now + 15000).size(), (size_t) 1);
    // the +25 s retry never comes: the TTL fires first
    ASSERT_TRUE(d.poll(g_now + 19999).empty());
    ASSERT_TRUE(d.poll(g_now + 20000).empty());
    ASSERT_EQ(reps.size(), (size_t) 1);
    ASSERT_FALSE(reps[0].delivered);
    ASSERT_EQ(reps[0].missing.size(), (size_t) 1);
    ASSERT_EQ(reps[0].missing[0], "U2");
    ASSERT_EQ(std::string(reps[0].why), "ttl");
    ASSERT_EQ(d.undeliveredTotal(), 1);
    ASSERT_EQ(d.pendingEvents(), 0);
    ASSERT_EQ(d.undeliveredJson().size(), (size_t) 1);
    ASSERT_EQ(d.undeliveredJson()[0]["id"], "ttl-1");
    return true;
}

static bool test_delivery_catchup ()
{
    CEvDelivery d;
    d.on_report = [] (const EvDeliveryReport&) {};
    for (int i = 0; i < 3; ++i)
    {
        SvEvEnvelope e = makeEnv("SELF", i + 1);
        e.id = "c" + std::to_string(i);
        d.track(e, {"U2"}, g_now);
    }
    // "back" right after the publish: every copy is inside the ack
    // grace (its ack may still be batched) - nothing is requeued
    d.partyBack("U2", g_now + 100);
    ASSERT_TRUE(d.poll(g_now + 100).empty());

    // the party comes back later: every unacked event requeues, oldest
    // first, one send per 200 ms (ahead of the 1 s retry)
    const int64_t b = g_now + CEvDelivery::EV_ACK_GRACE_MS;
    d.partyBack("U2", b);
    std::vector<EvSend> s = d.poll(b);
    ASSERT_EQ(s.size(), (size_t) 1);
    ASSERT_EQ(s[0].envelope.id, "c0");
    ASSERT_TRUE(d.poll(b + 199).empty());
    s = d.poll(b + 200);
    ASSERT_EQ(s.size(), (size_t) 1);
    ASSERT_EQ(s[0].envelope.id, "c1");
    // a second partyBack before c2's turn does not queue twice
    d.partyBack("U2", b + 300);
    s = d.poll(b + 400);
    ASSERT_EQ(s.size(), (size_t) 1);
    ASSERT_EQ(s[0].envelope.id, "c2");
    ASSERT_EQ(s[0].envelope.age, CEvDelivery::EV_ACK_GRACE_MS + 400);

    // an ack before its catch-up turn drops the event from the queue
    CEvDelivery d2;
    d2.on_report = [] (const EvDeliveryReport&) {};
    SvEvEnvelope e = makeEnv("SELF", 9);
    e.id = "c9"; e.ttl_s = 300;
    d2.track(e, {"U4"}, g_now);
    d2.partyBack("U4", g_now + 600);
    d2.ack("U4", {"c9"}, g_now + 650);         // DELIVERED before its turn
    ASSERT_TRUE(d2.poll(g_now + 1000).empty()); // no catch-up, no retry
    return true;
}

static bool test_delivery_memory_bound ()
{
    // 256 live undelivered events: nothing may be forgotten early - a
    // new track reports the full table instead
    CEvDelivery d;
    int full = 0;
    d.on_table_full = [&full] () { ++full; };
    d.on_report = [] (const EvDeliveryReport&) {};
    for (size_t i = 0; i < CEvDelivery::EV_TRACK_MAX; ++i)
    {
        SvEvEnvelope e = makeEnv("SELF", i + 1);
        e.id = "live-" + std::to_string(i);
        d.track(e, {"U2"}, g_now);
    }
    SvEvEnvelope extra = makeEnv("SELF", 999);
    extra.id = "extra";
    d.track(extra, {"U2"}, g_now);
    ASSERT_EQ(full, 1);
    ASSERT_EQ(d.pendingEvents(), (int64_t) CEvDelivery::EV_TRACK_MAX);

    // delivered events are forgotten first - the bound never blocks a
    // new event while stale delivered ones sit in the table
    CEvDelivery d2;
    d2.on_report = [] (const EvDeliveryReport&) {};
    for (size_t i = 0; i < CEvDelivery::EV_TRACK_MAX; ++i)
    {
        SvEvEnvelope e = makeEnv("SELF", i + 1);
        e.id = "done-" + std::to_string(i);
        d2.track(e, {"U2"}, g_now);
        d2.ack("U2", {e.id}, g_now);
    }
    int d2_full = 0;
    d2.on_table_full = [&d2_full] () { ++d2_full; };
    d2.track(extra, {"U2"}, g_now);
    ASSERT_EQ(d2_full, 0);
    return true;
}

static bool test_delivery_persist ()
{
    CEvDelivery d;
    d.on_report = [] (const EvDeliveryReport&) {};
    SvEvEnvelope e = makeEnv("SELF", 1);
    e.id = "p1"; e.ttl_s = 300;
    d.track(e, {"U2"}, g_now);
    const Json_de st = d.stateJson(g_now + 500);
    ASSERT_EQ(st["ev"].size(), (size_t) 1);
    ASSERT_EQ(st["ev"][0]["age"].get<int64_t>(), 500);
    ASSERT_EQ(st["mono"].get<int64_t>(), g_now + 500);

    // same boot, de_comm restarted 1.5 s after the save: the age runs
    // on and the resend is staggered at 1/s
    CEvDelivery r;
    r.on_report = [] (const EvDeliveryReport&) {};
    r.restoreState(st, g_now + 2000, true);
    ASSERT_TRUE(r.poll(g_now + 2999).empty());
    std::vector<EvSend> s = r.poll(g_now + 3000);
    ASSERT_EQ(s.size(), (size_t) 1);
    ASSERT_EQ(s[0].target_party, "U2");
    ASSERT_EQ(s[0].envelope.age, 3000);            // 500 saved + 1500 + 1000

    // a new boot: the saved mono is meaningless -> UNDELIVERED "reboot"
    CEvDelivery dead;
    std::vector<EvDeliveryReport> reps;
    dead.on_report = [&reps] (const EvDeliveryReport& rr)
    { reps.push_back(rr); };
    dead.restoreState(st, g_now + 2000, false);
    ASSERT_EQ(reps.size(), (size_t) 1);
    ASSERT_FALSE(reps[0].delivered);
    ASSERT_EQ(std::string(reps[0].why), "reboot");
    ASSERT_TRUE(dead.poll(g_now + 60000).empty());
    return true;
}

static bool test_delivery_empty_expected ()
{
    // nobody known yet -> the event stays open (no fake DELIVERED, no
    // stats); with nobody ever joining it ends NO_RECIPIENTS at its TTL
    CEvDelivery d;
    std::vector<EvDeliveryReport> reps;
    d.on_report = [&reps] (const EvDeliveryReport& r)
    { reps.push_back(r); };
    SvEvEnvelope e = makeEnv("SELF", 1);
    e.id = "solo"; e.ttl_s = 10;
    d.track(e, {}, g_now);
    ASSERT_TRUE(reps.empty());
    ASSERT_TRUE(d.poll(g_now + 5000).empty());
    d.poll(g_now + 10000);
    ASSERT_EQ(reps.size(), (size_t) 1);
    ASSERT_TRUE(reps[0].no_recipients);
    ASSERT_FALSE(reps[0].delivered);
    ASSERT_EQ(d.avgDeliveryMs(), 0);
    ASSERT_EQ(d.undeliveredTotal(), 0);
    return true;
}


static bool test_delivery_late_join ()
{
    CEvDelivery d;
    std::vector<EvDeliveryReport> reps;
    d.on_report = [&reps] (const EvDeliveryReport& r)
    { reps.push_back(r); };
    SvEvEnvelope e = makeEnv("SELF", 1);
    e.id = "lj"; e.ttl_s = 60;
    d.track(e, {"U2"}, g_now);
    d.ack("U2", {"lj"}, g_now + 300);
    ASSERT_EQ(reps.size(), (size_t) 1);
    ASSERT_TRUE(reps[0].delivered);

    // U3 learned later: joins the still-live event; an ack inside the
    // grace window cancels its copy
    ASSERT_EQ(d.join("U3", "run-1", g_now + 1000), (size_t) 1);
    ASSERT_TRUE(d.poll(g_now + 1200).empty());
    d.ack("U3", {"lj"}, g_now + 1300);
    ASSERT_EQ(reps.size(), (size_t) 2);
    ASSERT_TRUE(reps[1].delivered);
    ASSERT_TRUE(reps[1].late);
    ASSERT_EQ(d.avgDeliveryMs(), 300);              // counted once

    // an acked party, another run, or the source never join
    ASSERT_EQ(d.join("U2", "run-1", g_now + 2000), (size_t) 0);
    ASSERT_EQ(d.join("U4", "run-2", g_now + 2000), (size_t) 0);
    ASSERT_EQ(d.join("SELF", "run-1", g_now + 2000), (size_t) 0);

    // a joiner that never acks gets the copy after the grace, then
    // UNDELIVERED at the TTL
    ASSERT_EQ(d.join("U5", "run-1", g_now + 3000), (size_t) 1);
    std::vector<EvSend> s =
        d.poll(g_now + 3000 + CEvDelivery::EV_ACK_GRACE_MS);
    ASSERT_EQ(s.size(), (size_t) 1);
    ASSERT_EQ(s[0].target_party, "U5");
    d.poll(g_now + 60000);
    ASSERT_EQ(reps.back().missing.size(), (size_t) 1);
    ASSERT_FALSE(reps.back().delivered);
    // an expired event is not joined
    ASSERT_EQ(d.join("U6", "run-1", g_now + 61000), (size_t) 0);
    return true;
}

static bool test_delivery_order_pruned ()
{
    // evicted ids leave the order list too - it never outgrows the table
    CEvDelivery d;
    d.on_report = [] (const EvDeliveryReport&) {};
    for (size_t i = 0; i < 3 * CEvDelivery::EV_TRACK_MAX; ++i)
    {
        SvEvEnvelope e = makeEnv("SELF", i + 1);
        e.id = "o-" + std::to_string(i);
        d.track(e, {"U2"}, g_now);
        d.ack("U2", {e.id}, g_now);
    }
    ASSERT_EQ(d.trackedCount(), CEvDelivery::EV_TRACK_MAX);
    ASSERT_EQ(d.orderCount(), CEvDelivery::EV_TRACK_MAX);
    // a repeated id is tracked once
    SvEvEnvelope e = makeEnv("SELF", 1);
    e.id = "o-" + std::to_string(3 * CEvDelivery::EV_TRACK_MAX - 1);
    d.track(e, {"U2"}, g_now);
    ASSERT_EQ(d.orderCount(), CEvDelivery::EV_TRACK_MAX);

    // events that never had a recipient are evictable too
    CEvDelivery d2;
    int full = 0;
    d2.on_table_full = [&full] () { ++full; };
    d2.on_report = [] (const EvDeliveryReport&) {};
    for (size_t i = 0; i < CEvDelivery::EV_TRACK_MAX + 10; ++i)
    {
        SvEvEnvelope x = makeEnv("SELF", i + 1);
        x.id = "z-" + std::to_string(i);
        d2.track(x, {}, g_now);
    }
    ASSERT_EQ(full, 0);
    ASSERT_EQ(d2.orderCount(), CEvDelivery::EV_TRACK_MAX);
    return true;
}


// ------------------------------------------------------------- ack out

static bool test_ack_batching ()
{
    CEvAckOut q;
    // the 200 ms window gates a partial batch
    q.note("U2", "run-1", "e1", g_now);
    ASSERT_TRUE(q.poll(g_now + 199).empty());
    std::vector<CEvAckOut::Batch> b = q.poll(g_now + 200);
    ASSERT_EQ(b.size(), (size_t) 1);
    ASSERT_EQ(b[0].target_party, "U2");
    ASSERT_EQ(b[0].run_id, "run-1");
    ASSERT_EQ(b[0].event_ids.size(), (size_t) 1);
    ASSERT_EQ(b[0].event_ids[0], "e1");
    ASSERT_EQ(q.size(), (size_t) 0);

    // 32 ids flush immediately
    for (int i = 0; i < (int) CEvAckOut::EV_ACK_MAX_IDS; ++i)
        q.note("U3", "run-1", "x" + std::to_string(i), g_now);
    b = q.poll(g_now);
    ASSERT_EQ(b.size(), (size_t) 1);
    ASSERT_EQ(b[0].event_ids.size(), CEvAckOut::EV_ACK_MAX_IDS);

    // a repeated id in an open batch stays one ack
    q.note("U2", "run-1", "e9", g_now);
    q.note("U2", "run-1", "e9", g_now);
    b = q.poll(g_now + 200);
    ASSERT_EQ(b.size(), (size_t) 1);
    ASSERT_EQ(b[0].event_ids.size(), (size_t) 1);

    // batches split per (to, run)
    q.note("U2", "run-1", "a", g_now);
    q.note("U2", "run-2", "b", g_now);
    q.note("U3", "run-1", "c", g_now);
    b = q.poll(g_now + 200);
    ASSERT_EQ(b.size(), (size_t) 3);
    return true;
}

static bool test_ack_parse ()
{
    SvEvAck a;
    std::string why;
    ASSERT_TRUE(evAckParse(
        Json{{"v", 1}, {"run", "r"}, {"ids", {"a", "b"}}, {"from", "U2"}},
        a, why));
    ASSERT_EQ(a.from, "U2");
    ASSERT_EQ(a.ids.size(), (size_t) 2);

    ASSERT_FALSE(evAckParse(Json::array(), a, why));
    ASSERT_FALSE(evAckParse(Json{{"v", 2}, {"run", "r"},
                                 {"ids", {"a"}}, {"from", "U2"}}, a, why));
    ASSERT_FALSE(evAckParse(Json{{"v", 1}, {"run", "r"},
                                 {"from", "U2"}}, a, why));      // no ids
    ASSERT_FALSE(evAckParse(Json{{"v", 1}, {"run", "r"},
                                 {"ids", Json::array()},
                                 {"from", "U2"}}, a, why));      // empty
    ASSERT_FALSE(evAckParse(Json{{"v", 1}, {"run", "r"},
                                 {"ids", {1}},
                                 {"from", "U2"}}, a, why));      // non-string
    ASSERT_FALSE(evAckParse(Json{{"v", 1}, {"run", "r"},
                                 {"ids", {"a"}}}, a, why));      // no from
    return true;
}

static bool test_learned_recipients ()
{
    CEvLearnedRecipients l;
    l.note("U2", "oh1", "run-1");
    l.note("U3", "oh1", "run-2");
    std::set<std::string> out;
    l.expected("run-1", out);
    ASSERT_EQ(out.size(), (size_t) 1);
    ASSERT_TRUE(out.count("U2") == 1);
    out.clear();
    l.expected("run-2", out);
    ASSERT_EQ(out.size(), (size_t) 1);
    ASSERT_TRUE(out.count("U3") == 1);
    return true;
}


// ------------------------------------------------------------- bus + P4A-05

static bool test_bus_ack_on_receive ()
{
    BusFixture f;
    SvEvEnvelope e = makeEnv("U2", 1);
    e.ack = true;
    f.bus.onWire(wireOf(e, "U2"));
    ASSERT_TRUE(f.sent.empty());            // batch window still open
    g_now += CEvAckOut::EV_ACK_FLUSH_MS;
    f.bus.onTick();
    ASSERT_EQ(f.sent.size(), (size_t) 1);
    const Json_de& w = f.sent[0];
    ASSERT_EQ(w["mt"].get<int>(), 1091);
    ASSERT_EQ(w["tg"].get<std::string>(), "U2");
    ASSERT_EQ(w["ms"]["v"].get<int>(), 1);
    ASSERT_EQ(w["ms"]["run"].get<std::string>(), "run-1");
    ASSERT_EQ(w["ms"]["from"].get<std::string>(), "SELF");
    ASSERT_EQ(w["ms"]["ids"].size(), (size_t) 1);
    ASSERT_EQ(w["ms"]["ids"][0].get<std::string>(), e.id);
    return true;
}

static bool test_bus_ack_dup_and_expired ()
{
    BusFixture f;
    SvEvEnvelope e = makeEnv("U2", 1);
    e.ack = true;
    f.bus.onWire(wireOf(e, "U2"));          // accepted -> queued
    f.bus.onWire(wireOf(e, "U2"));          // duplicate -> queued again,
                                            // deduped inside the batch
    g_now += CEvAckOut::EV_ACK_FLUSH_MS;
    f.bus.onTick();
    ASSERT_EQ(f.sent.size(), (size_t) 1);
    ASSERT_EQ(f.sent[0]["ms"]["ids"].size(), (size_t) 1);

    // an expired copy is still acked (it stops useless retries)
    SvEvEnvelope old = makeEnv("U3", 1);
    old.ack = true; old.age = 9999; old.ttl_s = 1; old.id = "dead";
    f.bus.onWire(wireOf(old, "U3"));
    g_now += CEvAckOut::EV_ACK_FLUSH_MS;
    f.bus.onTick();
    ASSERT_EQ(f.sent.size(), (size_t) 2);
    ASSERT_EQ(f.sent[1]["tg"].get<std::string>(), "U3");
    ASSERT_EQ(f.sent[1]["ms"]["ids"][0].get<std::string>(), "dead");
    return true;
}

static bool test_bus_ack_not_for_other_run ()
{
    BusFixture f;
    SvEvEnvelope e = makeEnv("U2", 1, "other-run");
    e.ack = true;
    f.bus.onWire(wireOf(e, "U2"));          // "other run" drop - no ack
    g_now += CEvAckOut::EV_ACK_FLUSH_MS;
    f.bus.onTick();
    ASSERT_TRUE(f.sent.empty());
    // and a no-ack envelope never produces a 1091
    f.bus.onWire(wireOf(makeEnv("U2", 1), "U2"));
    g_now += CEvAckOut::EV_ACK_FLUSH_MS;
    f.bus.onTick();
    ASSERT_TRUE(f.sent.empty());
    return true;
}

static bool test_bus_retry_and_delivered ()
{
    BusFixture f;
    // U2 speaks -> learned as a recipient of this run
    f.bus.onWire(wireOf(makeEnv("U2", 1), "U2"));
    const Json_de wire = f.bus.publish("area.clear", Json::object());
    const std::string id = wire["ms"]["id"].get<std::string>();
    ASSERT_TRUE(wire["ms"]["ack"].get<bool>());
    ASSERT_EQ(f.bus.pendingEvents(), 1);    // waiting on U2

    // +1 s: a resend to U2 individually + a BUS_RETRY journal line
    g_now += 1100;
    f.bus.onTick();
    bool resent = false;
    for (const Json_de& m : f.sent)
        if (m.value("mt", 0) == 1090 && m.value("tg", "") == "U2")
            resent = true;
    ASSERT_TRUE(resent);
    ASSERT_EQ(f.journalCount("BUS_RETRY"), 1);

    // U2's 1091 lands -> DELIVERED journal, resends stop
    const Json_de ack = {{"v", 1}, {"run", "run-1"},
                         {"ids", {id}}, {"from", "U2"}};
    f.bus.onAck(ack, "U2");
    ASSERT_EQ(f.journalCount("DELIVERED"), 1);
    ASSERT_EQ(f.bus.pendingEvents(), 0);
    const size_t n = f.sent.size();
    g_now += 30000;
    f.bus.onTick();
    ASSERT_EQ(f.sent.size(), n);            // nothing more went out
    return true;
}

static bool test_bus_undelivered ()
{
    BusFixture f;
    f.bus.onWire(wireOf(makeEnv("U2", 1), "U2"));   // learn U2
    std::vector<std::string> notes;
    f.bus.notify = [&notes] (const std::string& t) { notes.push_back(t); };
    f.ctx.event_ttl_s["quick"] = 3;                  // 3 s ttl
    f.bus.publish("quick", Json::object());
    g_now += 3100;                                 // past the ttl
    f.bus.onTick();
    ASSERT_EQ(f.journalCount("UNDELIVERED"), 1);
    ASSERT_TRUE(f.journalHas("UNDELIVERED", "why", "ttl"));
    ASSERT_EQ(notes.size(), (size_t) 1);           // GCS warning
    ASSERT_EQ(f.bus.undeliveredTotal(), 1);
    ASSERT_EQ(f.bus.undeliveredJson().size(), (size_t) 1);
    return true;
}

static size_t sentTo (const BusFixture& f, const std::string& to,
                      const size_t from = 0)
{
    size_t n = 0;
    for (size_t i = from; i < f.sent.size(); ++i)
        if (f.sent[i].value("mt", 0) == 1090 &&
            f.sent[i].value("tg", "") == to)
            ++n;
    return n;
}

static Json_de rosterOf (const std::string& src,
                         const std::string& oh = "sha256:op",
                         const std::string& run = "run-1")
{
    return Json{{"v", 1}, {"op", "op1"}, {"oh", oh}, {"run", run},
                {"src", src}, {"role", "worker"}};
}

static bool test_bus_catchup_on_peer_traffic ()
{
    BusFixture f;
    f.bus.onRoster(rosterOf("U2"), "U2");          // learn U2
    f.bus.publish("a", Json::object());             // pending U2
    const size_t n = f.sent.size();

    // U2 reacts at once (its ack still sits in its 200 ms batch): that
    // is not a link loss - no catch-up copy, scenario 4 stays 1 + N
    g_now += 100;
    f.bus.onWire(wireOf(makeEnv("U2", 1), "U2"));
    f.bus.onTick();
    ASSERT_EQ(sentTo(f, "U2", n), (size_t) 0);

    // U2 then goes silent (retries at 1, 3, 7 s go unanswered) and is
    // heard again after > EV_BACK_SILENCE_MS: the missed event is resent
    // right away, before the 15 s retry
    for (int i = 0; i < 130; ++i) { g_now += 100; f.bus.onTick(); }
    const size_t before = sentTo(f, "U2");
    ASSERT_EQ(before, (size_t) 3);
    f.bus.onRoster(rosterOf("U2"), "U2");          // back
    f.bus.onTick();
    ASSERT_EQ(sentTo(f, "U2"), before + 1);
    return true;
}

static bool test_bus_learn_from_roster ()
{
    BusFixture f;
    // another operation's beacon is ignored silently
    f.bus.onRoster(rosterOf("U9", "sha256:other"), "U9");
    // a forged src is dropped
    f.bus.onRoster(rosterOf("U3"), "U4");
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "roster sender mismatch"));
    // U2's beacon makes it an expected recipient of the run
    f.bus.onRoster(rosterOf("U2"), "U2");
    const Json_de wire = f.bus.publish("a", Json::object());
    const std::string id = wire["ms"]["id"].get<std::string>();
    ASSERT_EQ(f.bus.pendingEvents(), 1);
    f.bus.onAck(Json{{"v", 1}, {"run", "run-1"}, {"ids", {id}},
                     {"from", "U2"}}, "U2");
    ASSERT_EQ(f.journalCount("DELIVERED"), 1);
    return true;
}

static bool test_bus_late_joiner ()
{
    BusFixture f;
    // published before any peer was heard: no fake DELIVERED
    const Json_de wire = f.bus.publish("area.clear", Json::object());
    const std::string id = wire["ms"]["id"].get<std::string>();
    ASSERT_EQ(f.journalCount("DELIVERED"), 0);

    // U2 acks the broadcast before we ever heard from it: it is learned
    // through the ack and is NOT re-added to the event it acked
    f.bus.onAck(Json{{"v", 1}, {"run", "run-1"}, {"ids", {id}},
                     {"from", "U2"}}, "U2");

    // U3 shows up later (beacon) without having acked: it joins and
    // gets the event once the ack grace has passed
    g_now += 2000;
    f.bus.onRoster(rosterOf("U3"), "U3");
    ASSERT_EQ(f.bus.pendingEvents(), 1);
    f.bus.onTick();
    ASSERT_EQ(sentTo(f, "U3"), (size_t) 0);         // grace window
    g_now += CEvDelivery::EV_ACK_GRACE_MS;
    f.bus.onTick();
    ASSERT_EQ(sentTo(f, "U3"), (size_t) 1);
    ASSERT_EQ(sentTo(f, "U2"), (size_t) 0);
    f.bus.onAck(Json{{"v", 1}, {"run", "run-1"}, {"ids", {id}},
                     {"from", "U3"}}, "U3");
    ASSERT_EQ(f.journalCount("DELIVERED"), 1);
    ASSERT_EQ(f.bus.pendingEvents(), 0);
    return true;
}

static bool test_bus_beacon ()
{
    BusFixture f;
    f.bus.onTick();
    ASSERT_EQ(f.beacons.size(), (size_t) 1);
    const Json_de& ms = f.beacons[0]["ms"];
    ASSERT_EQ(ms["src"].get<std::string>(), "SELF");
    ASSERT_EQ(ms["oh"].get<std::string>(), evOhShort("sha256:op"));   // short form
    ASSERT_EQ(ms["run"].get<std::string>(), "run-1");
    ASSERT_EQ(ms["role"].get<std::string>(), "scout");
    g_now += 1000;
    f.bus.onTick();
    ASSERT_EQ(f.beacons.size(), (size_t) 1);        // slow: 5 s period
    // a broadcast 1090 announces us too - the beacon timer restarts
    g_now += 3000;
    f.bus.publish("a", Json::object());
    g_now += 2000;
    f.bus.onTick();
    ASSERT_EQ(f.beacons.size(), (size_t) 1);
    g_now += 3000;
    f.bus.onTick();
    ASSERT_EQ(f.beacons.size(), (size_t) 2);
    return true;
}

struct FakeRecipients : public IEvRecipients
{
    std::set<std::string> peers;
    std::set<std::string> lost_set;
    void expected (const std::string&, std::set<std::string>& out) const override
    { out.insert(peers.begin(), peers.end()); }
    bool lost (const std::string& p) const override { return lost_set.count(p) > 0; }
};

static bool test_bus_back_joins_events_sent_while_lost ()
{
    // R1: U3 is LOST when the event goes out (skipped at publish); on
    // its back edge it joins the still-live event and gets it
    BusFixture f;
    FakeRecipients rc;
    rc.peers = {"U2", "U3"};
    rc.lost_set = {"U3"};
    f.bus.addRecipients(&rc);
    const Json_de wire = f.bus.publish("area.clear", Json::object());
    const std::string id = wire["ms"]["id"].get<std::string>();
    f.bus.onAck(Json{{"v", 1}, {"run", "run-1"}, {"ids", {id}},
                     {"from", "U2"}}, "U2");
    ASSERT_EQ(f.journalCount("DELIVERED"), 1);       // U2 was all we knew
    ASSERT_EQ(f.bus.pendingEvents(), 0);

    g_now += 20000;
    rc.lost_set.clear();                             // the roster: back
    f.bus.onPartyBack("U3");
    ASSERT_EQ(f.bus.pendingEvents(), 1);
    f.bus.onTick();
    ASSERT_EQ(sentTo(f, "U3"), (size_t) 0);          // ack grace first
    g_now += CEvDelivery::EV_ACK_GRACE_MS;
    f.bus.onTick();
    ASSERT_EQ(sentTo(f, "U3"), (size_t) 1);
    f.bus.onAck(Json{{"v", 1}, {"run", "run-1"}, {"ids", {id}},
                     {"from", "U3"}}, "U3");
    ASSERT_EQ(f.bus.pendingEvents(), 0);
    // a party that already acked is never re-added
    f.bus.onPartyBack("U2");
    ASSERT_EQ(f.bus.pendingEvents(), 0);
    return true;
}

static bool test_bus_delivery_persist ()
{
    BusFixture f;
    f.bus.onWire(wireOf(makeEnv("U2", 1), "U2"));
    f.bus.publish("a", Json::object());             // pending U2
    f.bus.boot_id = [] () { return std::string("boot-1"); };
    const Json_de st = f.bus.stateJson();
    ASSERT_TRUE(st.contains("dlv"));
    ASSERT_EQ(st["dlv"]["ev"].size(), (size_t) 1);
    ASSERT_EQ(st["dlv"]["boot"].get<std::string>(), "boot-1");

    // same boot -> the retry schedule resumes (throttled, 1 event/s)
    BusFixture g;
    g.bus.boot_id = [] () { return std::string("boot-1"); };
    g.bus.restoreState(st);
    g_now += 1000;
    g.bus.onTick();
    bool resent = false;
    for (const Json_de& m : g.sent)
        if (m.value("mt", 0) == 1090 && m.value("tg", "") == "U2")
            resent = true;
    ASSERT_TRUE(resent);
    ASSERT_EQ(g.journalCount("UNDELIVERED"), 0);

    // a new boot -> UNDELIVERED "reboot", nothing resent
    BusFixture h;
    h.bus.boot_id = [] () { return std::string("boot-2"); };
    h.bus.restoreState(st);
    ASSERT_EQ(h.journalCount("UNDELIVERED"), 1);
    ASSERT_TRUE(h.journalHas("UNDELIVERED", "why", "reboot"));
    g_now += 60000;
    h.bus.onTick();
    ASSERT_TRUE(h.sent.empty());
    return true;
}

static bool test_bus_ack_sender_mismatch ()
{
    BusFixture f;
    f.bus.onWire(wireOf(makeEnv("U2", 1), "U2"));
    const Json_de wire = f.bus.publish("a", Json::object());
    const std::string id = wire["ms"]["id"].get<std::string>();
    // an ack whose "from" does not match the stamped sender is dropped
    const Json_de forged = {{"v", 1}, {"run", "run-1"},
                            {"ids", {id}}, {"from", "U3"}};
    f.bus.onAck(forged, "U4");
    ASSERT_EQ(f.journalCount("DELIVERED"), 0);
    ASSERT_EQ(f.bus.pendingEvents(), 1);
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "ack sender mismatch"));
    return true;
}

static bool test_bus_own_echo_not_acked ()
{
    BusFixture f;
    const Json_de wire = f.bus.publish("a", Json::object());
    f.bus.onWire(Json{{"ms", wire["ms"]}, {"sd", "SELF"}});  // own echo
    g_now += CEvAckOut::EV_ACK_FLUSH_MS;
    f.bus.onTick();
    ASSERT_TRUE(f.sent.size() == 1);        // only the original send
    return true;
}


// ------------------------------------------------------------- send queue

static bool test_sendq_priority ()
{
    CEvSendQueue q;
    q.push(EvSendPrio::EVENT, Json{{"n", 1}});
    q.push(EvSendPrio::ACK,   Json{{"n", 2}});
    q.push(EvSendPrio::EVENT, Json{{"n", 3}});
    q.push(EvSendPrio::ACK,   Json{{"n", 4}});
    Json_de m;
    ASSERT_TRUE(q.pop(m)); ASSERT_EQ(m["n"].get<int>(), 2);   // acks first
    ASSERT_TRUE(q.pop(m)); ASSERT_EQ(m["n"].get<int>(), 4);
    ASSERT_TRUE(q.pop(m)); ASSERT_EQ(m["n"].get<int>(), 1);   // then events
    ASSERT_TRUE(q.pop(m)); ASSERT_EQ(m["n"].get<int>(), 3);
    q.stop();
    ASSERT_FALSE(q.pop(m));                 // stopped + drained
    return true;
}

static bool test_sendq_thread ()
{
    CEvSendQueue q;
    std::vector<int> got;
    std::mutex mtx;
    std::thread t([&] ()
    {
        Json_de m;
        while (q.pop(m))
        {
            std::lock_guard<std::mutex> l(mtx);
            got.push_back(m["n"].get<int>());
        }
    });
    q.push(EvSendPrio::EVENT, Json{{"n", 1}});
    q.push(EvSendPrio::ACK,   Json{{"n", 2}});
    q.stop();                               // drains first, then exits
    t.join();
    ASSERT_EQ(got.size(), (size_t) 2);
    ASSERT_EQ(got[0], 2);
    ASSERT_EQ(got[1], 1);
    return true;
}


static bool test_sendq_bound_and_dedupe ()
{
    CEvSendQueue q;
    const Json_de ev = {{"mt", 1090}, {"tg", "U2"},
                        {"ms", {{"id", "e1"}, {"ttl", 60}}}};
    q.push(EvSendPrio::EVENT, ev);
    q.push(EvSendPrio::EVENT, ev);                  // same copy waits
    ASSERT_EQ(q.size(), (size_t) 1);
    Json_de other = ev;
    other["tg"] = "U3";                             // another target
    q.push(EvSendPrio::EVENT, other);
    ASSERT_EQ(q.size(), (size_t) 2);
    Json_de m;
    ASSERT_TRUE(q.pop(m));
    q.push(EvSendPrio::EVENT, ev);                  // popped -> queues again
    ASSERT_EQ(q.size(), (size_t) 2);
    q.clear();

    // the event lane is bounded: the oldest falls out
    for (size_t i = 0; i < CEvSendQueue::EV_SENDQ_MAX_EVENTS + 3; ++i)
        q.push(EvSendPrio::EVENT,
               Json{{"mt", 1090}, {"tg", "U2"},
                    {"ms", {{"id", "b" + std::to_string(i)}}}});
    ASSERT_EQ(q.size(), CEvSendQueue::EV_SENDQ_MAX_EVENTS);
    ASSERT_EQ(q.dropped(), 3);
    ASSERT_TRUE(q.pop(m));
    ASSERT_EQ(m["ms"]["id"].get<std::string>(), "b3");

    // stop(discard) drops the rest - shutdown never waits on a socket
    q.stop(true);
    ASSERT_FALSE(q.pop(m));
    return true;
}

static bool test_stamp_age ()
{
    // the age is stamped when the copy leaves, not when it was queued
    Json_de m = {{"mt", 1090}, {"tg", "U2"},
                 {"ms", {{"id", "e1"}, {"age", 0}, {"ttl", 10}}}};
    m[EV_WIRE_CREATED_KEY] = 1000;
    Json_de a = m;
    ASSERT_TRUE(evStampAge(a, 4500));
    ASSERT_EQ(a["ms"]["age"].get<int64_t>(), 3500);
    ASSERT_FALSE(a.contains(EV_WIRE_CREATED_KEY));
    // expired while queued -> dropped
    Json_de b = m;
    ASSERT_FALSE(evStampAge(b, 11000));
    // an unstamped message passes untouched
    Json_de c = {{"mt", 1091}, {"ms", {{"v", 1}}}};
    ASSERT_TRUE(evStampAge(c, 99999));
    ASSERT_FALSE(c["ms"].contains("age"));

    // the bus stamps its publish and retries with the creation mono
    BusFixture f;
    f.bus.onRoster(rosterOf("U2"), "U2");
    const Json_de w = f.bus.publish("a", Json::object());
    ASSERT_EQ(w[EV_WIRE_CREATED_KEY].get<int64_t>(), g_now);
    g_now += 1000;
    f.bus.onTick();
    ASSERT_EQ(f.sent.back()[EV_WIRE_CREATED_KEY].get<int64_t>(),
              g_now - 1000);
    return true;
}


// ------------------------------------------------------------- routing

static bool test_routing_emit_legs ()
{
    // no fleet: modules + units, untagged
    EvEmitLegs l = evEmitLegs(false, false);
    ASSERT_TRUE(l.to_modules); ASSERT_TRUE(l.to_units); ASSERT_FALSE(l.tag_event_id);
    // fleet, named event: modules still get it, units only via 1090
    l = evEmitLegs(true, false);
    ASSERT_TRUE(l.to_modules); ASSERT_FALSE(l.to_units);
    // fleet, v1 event: also Sync_EventFire to units, tagged with the eid
    l = evEmitLegs(true, true);
    ASSERT_TRUE(l.to_modules); ASSERT_TRUE(l.to_units); ASSERT_TRUE(l.tag_event_id);
    return true;
}

static bool test_routing_fleet_twin ()
{
    const Json_de twin = {{"d", "5"}, {"n", "x"}, {"eid", "abc"}};
    const Json_de plain = {{"d", "5"}, {"n", "x"}};
    ASSERT_TRUE (evIsFleetTwin(true, twin));    // fleet unit skips it
    ASSERT_FALSE(evIsFleetTwin(false, twin));   // v1/2.1 unit uses it
    ASSERT_FALSE(evIsFleetTwin(true, plain));   // a v1 peer's event
    return true;
}

static bool test_routing_republish ()
{
    ASSERT_TRUE (evShouldRepublish(true, true, true, true));
    ASSERT_FALSE(evShouldRepublish(false, true, true, true));  // intermodule
    ASSERT_FALSE(evShouldRepublish(true, false, true, true));  // no fleet
    ASSERT_FALSE(evShouldRepublish(true, true, false, true));  // no run
    ASSERT_FALSE(evShouldRepublish(true, true, true, false));  // undeclared
    ASSERT_TRUE (evRepublishNeedsTwin("v1.5", "5"));
    ASSERT_FALSE(evRepublishNeedsTwin("area.clear", "area.clear"));
    return true;
}

static bool test_routing_start_run_id ()
{
    ASSERT_TRUE (evStartRunIdOk(true, "r2", "r1"));
    ASSERT_TRUE (evStartRunIdOk(true, "", "r1"));     // generated locally
    ASSERT_FALSE(evStartRunIdOk(true, "r1", "r1"));   // reused fleet run
    ASSERT_TRUE (evStartRunIdOk(false, "r1", "r1"));  // non-fleet: as before
    return true;
}

static bool test_local_forward_target ()
{
    // GE-06: registry fake - "gpio" is a module's, "detect" is de_comm's
    // own in-process projector, everything else is unclaimed
    auto owner_of = [] (const std::string& ns) -> std::string
    {
        if (ns == "gpio")   return "GPIO_MOD";
        if (ns == "detect") return "de_comm";
        return std::string();
    };
    // subscription + liveness: everything but "de_comm" is subscribed
    auto subscribed_alive = [] (const std::string& module_id)
    { return module_id != "de_comm"; };

    // a subscribed live owner gets the event
    ASSERT_EQ(evLocalForwardTarget("gpio.7.on", "OTHER_MOD",
                                   owner_of, subscribed_alive),
              std::string("GPIO_MOD"));

    // the owner never gets its own event back
    ASSERT_TRUE(evLocalForwardTarget("gpio.7.went_on", "GPIO_MOD",
                                     owner_of, subscribed_alive).empty());

    // a namespace nobody owns forwards nowhere
    ASSERT_TRUE(evLocalForwardTarget("camera.start", "OTHER_MOD",
                                     owner_of, subscribed_alive).empty());

    // reserved namespaces never forward
    ASSERT_TRUE(evLocalForwardTarget("sys.tick", "OTHER_MOD",
                                     owner_of, subscribed_alive).empty());
    ASSERT_TRUE(evLocalForwardTarget("op.start", "OTHER_MOD",
                                     owner_of, subscribed_alive).empty());
    ASSERT_TRUE(evLocalForwardTarget("v1.5", "OTHER_MOD",
                                     owner_of, subscribed_alive).empty());

    // no dot -> no namespace -> none (also a leading dot / empty name)
    ASSERT_TRUE(evLocalForwardTarget("plain", "OTHER_MOD",
                                     owner_of, subscribed_alive).empty());
    ASSERT_TRUE(evLocalForwardTarget(".x", "OTHER_MOD",
                                     owner_of, subscribed_alive).empty());
    ASSERT_TRUE(evLocalForwardTarget("", "OTHER_MOD",
                                     owner_of, subscribed_alive).empty());

    // a dead / unsubscribed owner gets nothing
    auto not_subscribed = [] (const std::string&) { return false; };
    ASSERT_TRUE(evLocalForwardTarget("gpio.7.on", "OTHER_MOD",
                                     owner_of, not_subscribed).empty());

    // a de_comm-owned namespace (static "detect") is not a module
    ASSERT_TRUE(evLocalForwardTarget("detect.detected", "OTHER_MOD",
                                     owner_of, subscribed_alive).empty());

    // operator fires carry a party id, never a module id: still forward
    ASSERT_EQ(evLocalForwardTarget("gpio.7.on", "gcs",
                                   owner_of, subscribed_alive),
              std::string("GPIO_MOD"));
    return true;
}


static bool test_drain_queue_nested ()
{
    CEvDrainQueue<int> q;
    std::vector<int> got;
    q.push(1); q.push(2);
    q.drain([&] (const int v)
    {
        got.push_back(v);
        if (v == 1)
        {
            q.push(3);
            // nested drain returns at once; the outer loop delivers 3
            // after 2 (FIFO), never before
            ASSERT_EQ(q.drain([&] (const int x) { got.push_back(-x); }),
                      (size_t) 0);
        }
        return true;
    });
    ASSERT_EQ(got.size(), (size_t) 3);
    ASSERT_EQ(got[0], 1); ASSERT_EQ(got[1], 2); ASSERT_EQ(got[2], 3);
    ASSERT_TRUE(q.empty());
    return true;
}

static bool test_drain_queue_threads ()
{
    CEvDrainQueue<int> q;
    std::vector<int> got;
    std::mutex got_mtx;
    std::atomic<int> active{0};
    std::atomic<bool> overlap{false};
    const int N = 2000;
    auto sink = [&] (const int v)
    {
        if (++active > 1) overlap = true;       // two deliveries at once
        {
            std::lock_guard<std::mutex> l(got_mtx);
            got.push_back(v);
        }
        if (v % 97 == 0)
            std::this_thread::sleep_for(std::chrono::microseconds(50));
        --active;
    };
    // one producer pushes in order; two threads keep draining
    std::atomic<bool> done{false};
    std::thread prod([&] ()
    {
        for (int i = 0; i < N; ++i) { q.push(i); q.drain(sink); }
        done = true;
    });
    std::thread other([&] ()
    {
        while (!done) q.drain(sink);
    });
    prod.join(); other.join();
    q.drain(sink);
    ASSERT_FALSE(overlap.load());
    ASSERT_EQ(got.size(), (size_t) N);
    for (int i = 0; i < N; ++i) ASSERT_EQ(got[i], i);    // order kept
    return true;
}


// ---------------------------------------------------------------- main

int main ()
{
    int failures = 0;
    auto run = [&failures] (const char* name, bool (*fn)())
    {
        if (!fn())
        {
            std::cerr << "FAILED: " << name << std::endl;
            ++failures;
        }
        else
        {
            std::cout << "PASSED: " << name << std::endl;
        }
    };

    run("envelope_roundtrip",     test_envelope_roundtrip);
    run("envelope_parse_failures", test_envelope_parse_failures);
    run("envelope_expiry",        test_envelope_expiry);
    run("dedupe_duplicate",       test_dedupe_duplicate);
    run("dedupe_eviction",        test_dedupe_eviction);
    run("dedupe_window_vs_size",  test_dedupe_window_vs_size);
    run("dedupe_hard_cap",        test_dedupe_hard_cap);
    run("dedupe_ordering",        test_dedupe_ordering);
    run("dedupe_buffer_cap",      test_dedupe_buffer_cap);
    run("dedupe_same_seq_twins",  test_dedupe_same_seq_twins);
    run("dedupe_gap_timer_earliest", test_dedupe_gap_timer_earliest);
    run("dedupe_forget",          test_dedupe_forget);
    run("dedupe_state_roundtrip", test_dedupe_state_roundtrip);
    run("dedupe_run_reset",       test_dedupe_run_reset);
    run("bus_publish",            test_bus_publish);
    run("bus_own_echo",           test_bus_own_echo);
    run("bus_inactive",           test_bus_inactive);
    run("bus_receive_pipeline",   test_bus_receive_pipeline);
    run("bus_prestart",           test_bus_prestart);
    run("bus_prestart_flush",     test_bus_prestart_flush);
    run("bus_prestart_cap",       test_bus_prestart_cap);
    run("bus_persist_seq",        test_bus_persist_seq);
    run("bus_journal_rate_limit", test_bus_journal_rate_limit);
    run("bus_prestart_sender_check", test_bus_prestart_sender_check);
    run("bus_prestart_ttl_at_receive", test_bus_prestart_ttl_at_receive);
    run("bus_overflow_flush",     test_bus_overflow_flush);
    run("bus_held_expiry_forgets", test_bus_held_expiry_forgets);
    run("bus_persist_before_send", test_bus_persist_before_send);
    run("bus_receiver_restart",   test_bus_receiver_restart);
    run("bus_first_drop_journals", test_bus_first_drop_journals);
    run("bus_via_counters",       test_bus_via_counters);
    run("delivery_schedule",      test_delivery_schedule);
    run("delivery_ttl",           test_delivery_ttl);
    run("delivery_catchup",       test_delivery_catchup);
    run("delivery_memory_bound",  test_delivery_memory_bound);
    run("delivery_persist",       test_delivery_persist);
    run("delivery_empty_expected", test_delivery_empty_expected);
    run("ack_batching",           test_ack_batching);
    run("ack_parse",              test_ack_parse);
    run("learned_recipients",     test_learned_recipients);
    run("bus_ack_on_receive",     test_bus_ack_on_receive);
    run("bus_ack_dup_and_expired", test_bus_ack_dup_and_expired);
    run("bus_ack_not_for_other_run", test_bus_ack_not_for_other_run);
    run("bus_retry_and_delivered", test_bus_retry_and_delivered);
    run("bus_undelivered",        test_bus_undelivered);
    run("bus_catchup_on_peer_traffic", test_bus_catchup_on_peer_traffic);
    run("bus_learn_from_roster",  test_bus_learn_from_roster);
    run("bus_late_joiner",        test_bus_late_joiner);
    run("bus_beacon",             test_bus_beacon);
    run("bus_back_joins_lost",    test_bus_back_joins_events_sent_while_lost);
    run("delivery_late_join",     test_delivery_late_join);
    run("delivery_order_pruned",  test_delivery_order_pruned);
    run("bus_delivery_persist",   test_bus_delivery_persist);
    run("bus_ack_sender_mismatch", test_bus_ack_sender_mismatch);
    run("bus_own_echo_not_acked", test_bus_own_echo_not_acked);
    run("sendq_priority",         test_sendq_priority);
    run("sendq_thread",           test_sendq_thread);
    run("sendq_bound_and_dedupe", test_sendq_bound_and_dedupe);
    run("stamp_age",              test_stamp_age);
    run("routing_emit_legs",      test_routing_emit_legs);
    run("routing_fleet_twin",     test_routing_fleet_twin);
    run("routing_republish",      test_routing_republish);
    run("routing_start_run_id",   test_routing_start_run_id);
    run("local_forward_target",   test_local_forward_target);
    run("drain_queue_nested",     test_drain_queue_nested);
    run("drain_queue_threads",    test_drain_queue_threads);

    if (failures == 0)
        std::cout << "all tests passed" << std::endl;
    return failures;
}
