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
    std::vector<Json_de>      sent;
    std::vector<std::pair<std::string, Json_de>> journal;

    BusFixture ()
    {
        ctx.active = true;
        ctx.op = "op1"; ctx.op_hash = "sha256:op"; ctx.run = "run-1";
        ctx.src = "SELF"; ctx.role = "scout"; ctx.started = true;
        bus.context = [this] () { return ctx; };
        bus.now_mono = [] () { return g_now; };
        bus.deliver = [this] (const SvEvEnvelope& e) { delivered.push_back(e); };
        bus.send_msg = [this] (const Json_de& m) { sent.push_back(m); };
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
    ASSERT_EQ(due[0].env.seq, 4);
    ASSERT_EQ(d.nextSeq("A"), 5);
    ASSERT_TRUE(gaps.empty());          // 3 arrived, no missing range

    // real gap: seq 8 while next is 5 -> held; 5..7 never arrive
    ASSERT_TRUE(d.ingest(makeEnv("A", 8), g_now) == EvDedupeVerdict::BUFFERED);
    due = d.popDue(g_now + 2 * CEvDedupe::EV_GAP_TIMEOUT_MS);
    ASSERT_EQ(due.size(), (size_t) 1);
    ASSERT_EQ(due[0].env.seq, 8);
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
        ASSERT_EQ(due[i].env.seq, (int64_t) (100 + i));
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
    ASSERT_EQ(due[0].env.id, "twin-a");
    ASSERT_EQ(due[1].env.id, "twin-b");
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
    ASSERT_EQ(due[0].env.seq, 3);
    ASSERT_EQ(due[1].env.seq, 5);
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
    ASSERT_EQ(f.bus.m_out, 1);
    ASSERT_EQ(f.journalCount("BUS_OUT"), 1);

    // event_ttl override
    f.ctx.event_ttl["attack.done"] = 42;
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
    ASSERT_EQ(f.bus.m_dup, 1);
    ASSERT_EQ(f.bus.m_in, 0);           // `in` counts remote accepts only
    return true;
}

static bool test_bus_inactive ()
{
    BusFixture f;
    f.ctx.active = false;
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
    ASSERT_EQ(f.bus.m_in, 1);
    ASSERT_EQ(f.journalCount("BUS_IN"), 1);

    // version rejection
    SvEvEnvelope bad = makeEnv("U1", 2);
    bad.v = 9;
    f.bus.onWire(wireOf(bad, "U1"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    ASSERT_EQ(f.bus.m_drop, 1);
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
    ASSERT_EQ(f.bus.m_gap, 1);
    ASSERT_EQ(f.journalCount("BUS_GAP"), 1);
    return true;
}

static bool test_bus_prestart ()
{
    BusFixture f;
    f.ctx.started = false;          // READY - the run id is still ""
    f.ctx.run = "";

    // correct oh, future run: buffered (no delivery, no drop)
    SvEvEnvelope e = makeEnv("U1", 1, "run-2");
    f.bus.onWire(wireOf(e, "U1"));
    ASSERT_TRUE(f.delivered.empty());
    ASSERT_EQ(f.bus.m_drop, 0);

    // 30 s without the matching START -> prestart expired
    g_now += CEvDedupe::EV_PRESTART_TTL_MS + 10;
    f.bus.onTick();
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "prestart expired"));
    return true;
}

static bool test_bus_prestart_flush ()
{
    BusFixture f;
    f.ctx.started = false;
    f.ctx.run = "";
    f.bus.onWire(wireOf(makeEnv("U1", 1, "run-9"), "U1"));
    f.bus.onWire(wireOf(makeEnv("U1", 2, "run-9"), "U1"));
    f.bus.onWire(wireOf(makeEnv("U1", 7, "run-9"), "U1"));   // gap 3..6
    ASSERT_TRUE(f.delivered.empty());

    // START lands for run-9: buffered events re-enter the pipeline in
    // order - 1 and 2 deliver, 7 holds its gap window (fresh anchor)
    f.ctx.run = "run-9";
    f.ctx.started = true;
    f.bus.onStart();
    ASSERT_EQ(f.delivered.size(), (size_t) 2);
    ASSERT_EQ(f.delivered[0].seq, 1);
    ASSERT_EQ(f.delivered[1].seq, 2);

    g_now += CEvDedupe::EV_GAP_TIMEOUT_MS + 10;
    f.bus.onTick();
    ASSERT_EQ(f.delivered.size(), (size_t) 3);
    ASSERT_EQ(f.delivered[2].seq, 7);
    ASSERT_EQ(f.bus.m_gap, 1);

    // a buffered event of a DIFFERENT run dies when START commits
    f.ctx.started = false;
    f.bus.onWire(wireOf(makeEnv("U2", 1, "run-elsewhere"), "U2"));
    f.ctx.run = "run-9"; f.ctx.started = true;
    f.bus.onStart();
    ASSERT_EQ(f.delivered.size(), (size_t) 3);
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "other run"));
    return true;
}

static bool test_bus_prestart_cap ()
{
    BusFixture f;
    f.ctx.started = false;
    f.ctx.run = "";
    // 72 pre-START arrivals, unique ids: the queue keeps the newest 64
    for (int i = 0; i < (int) CEvDedupe::EV_PRESTART_MAX + 8; ++i)
    {
        SvEvEnvelope e = makeEnv("U1", 1, "run-2");
        e.id = "cap-" + std::to_string(i);
        f.bus.onWire(wireOf(e, "U1"));
    }
    f.ctx.run = "run-2"; f.ctx.started = true;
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
    ASSERT_EQ(f.bus.m_drop, 5);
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
    f.ctx.started = false;
    f.ctx.run = "";
    // a forged src arriving before START is rejected right away - the
    // pre-START buffer only ever holds authenticated events
    SvEvEnvelope forged = makeEnv("U2", 1, "run-5");
    f.bus.onWire(wireOf(forged, "EVIL"));
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "sender mismatch"));
    f.ctx.run = "run-5"; f.ctx.started = true;
    f.bus.onStart();
    ASSERT_TRUE(f.delivered.empty());
    return true;
}

static bool test_bus_prestart_ttl_at_receive ()
{
    BusFixture f;
    f.ctx.started = false;
    f.ctx.run = "";
    // an event already dead on arrival never takes a pre-START slot
    SvEvEnvelope dead = makeEnv("U1", 1, "run-5");
    dead.age = 5000; dead.ttl_s = 1;
    f.bus.onWire(wireOf(dead, "U1"));
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "ttl expired"));
    f.ctx.run = "run-5"; f.ctx.started = true;
    f.bus.onStart();
    ASSERT_TRUE(f.delivered.empty());
    ASSERT_EQ(f.bus.m_drop, 1);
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
    ASSERT_EQ(f.bus.m_gap, 1);
    ASSERT_EQ(f.bus.m_drop, 0);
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
    ASSERT_EQ(f.bus.m_dup, 0);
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
    ASSERT_EQ(g.bus.m_dup, 1);
    g.bus.onWire(wireOf(makeEnv("U1", 3), "U1"));
    ASSERT_EQ(g.delivered.size(), (size_t) 1);
    ASSERT_EQ(g.delivered[0].seq, 3);
    ASSERT_EQ(g.bus.m_gap, 0);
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
    ASSERT_EQ(f.bus.m_via["srv"], 2);
    ASSERT_EQ(f.bus.m_via["p2p"], 1);
    return true;
}


// ------------------------------------------------------------- routing

static bool test_routing_emit_legs ()
{
    // no fleet: modules + units, untagged
    EvEmitLegs l = evEmitLegs(false, false);
    ASSERT_TRUE(l.to_modules); ASSERT_TRUE(l.to_units); ASSERT_FALSE(l.tag_eid);
    // fleet, named event: modules still get it, units only via 1090
    l = evEmitLegs(true, false);
    ASSERT_TRUE(l.to_modules); ASSERT_FALSE(l.to_units);
    // fleet, v1 event: also Sync_EventFire to units, tagged with the eid
    l = evEmitLegs(true, true);
    ASSERT_TRUE(l.to_modules); ASSERT_TRUE(l.to_units); ASSERT_TRUE(l.tag_eid);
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
    run("routing_emit_legs",      test_routing_emit_legs);
    run("routing_fleet_twin",     test_routing_fleet_twin);
    run("routing_republish",      test_routing_republish);
    run("routing_start_run_id",   test_routing_start_run_id);
    run("drain_queue_nested",     test_drain_queue_nested);
    run("drain_queue_threads",    test_drain_queue_threads);

    if (failures == 0)
        std::cout << "all tests passed" << std::endl;
    return failures;
}
