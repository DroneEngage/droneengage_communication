/**
 * @file test_ev_facts.cpp
 * @brief standalone tests for P4F-03: fact coverage, the replay index,
 * the sync planner, sticky delivery, and the receiver relay rules.
 *
 * Pure bus components only - the CEventBus hooks are wired to in-test
 * fakes and a manually advanced clock.
 *
 * Build & run:  make -C src/test ev-facts   &&   ./src/test/test_ev_facts
 */
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <openssl/evp.h>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/bus/ev_envelope.hpp"
#include "../de_mission_supervisor/bus/ev_dedupe.hpp"
#include "../de_mission_supervisor/bus/ev_delivery.hpp"
#include "../de_mission_supervisor/bus/ev_ack.hpp"
#include "../de_mission_supervisor/bus/ev_cover.hpp"
#include "../de_mission_supervisor/bus/ev_facts.hpp"
#include "../de_mission_supervisor/bus/ev_bus.hpp"
#include "../de_mission_supervisor/bus/ev_routing.hpp"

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

// first 16 hex of sha256 - the roster "fx" convention (same as
// svSha256Hex(...).substr(7,16) and the TS fn_coverDigest)
static std::string sha256_16 (const std::string& bytes)
{
    unsigned char digest[EVP_MAX_MD_SIZE] = {0};
    unsigned int len = 0;
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr);
    EVP_DigestUpdate(ctx, bytes.data(), bytes.size());
    EVP_DigestFinal_ex(ctx, digest, &len);
    EVP_MD_CTX_free(ctx);
    std::ostringstream hex;
    for (unsigned int i = 0; i < len; ++i)
    {
        char b[3];
        std::snprintf(b, sizeof(b), "%02x", digest[i]);
        hex << b;
    }
    return hex.str().substr(0, 16);
}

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
    e.ack = true;                           // senders ask for the 1091
    return e;
}

static SvEvEnvelope makeFact (const std::string& src, const int64_t seq,
                              const int64_t fq, const std::string& id = "")
{
    SvEvEnvelope e = makeEnv(src, seq, "run-1", "sha256:op", id);
    e.n = "target.found";
    e.st = 1; e.fq = fq; e.ttl_s = 86400;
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
    std::vector<Json_de>      beacons;
    std::vector<std::pair<std::string, Json_de>> journal;
    CEvFacts       facts;                   // the supervisor-side index

    BusFixture ()
    {
        ctx.fleet_active = true;
        ctx.operation_name = "op1"; ctx.operation_hash = "sha256:op";
        ctx.run_id = "run-1";
        ctx.self_party_id = "SELF"; ctx.role = "scout";
        ctx.run_started = true;
        ctx.sticky_events = {"target.found"};
        bus.context = [this] () { return ctx; };
        bus.now_mono = [] () { return g_now; };
        bus.deliver = [this] (const SvEvEnvelope& e)
        {
            delivered.push_back(e);
            if (e.st == 1) facts.note(e);   // mirrors deliverBusEvent
        };
        bus.send_msg = [this] (const Json_de& m)
        {
            (m.value("mt", 0) == 1092 ? beacons : sent).push_back(m);
        };
        bus.journal = [this] (const std::string& k, const Json_de& f)
        { journal.push_back({k, f}); };
        bus.fact_known = [this] (const std::string& id)
        { return facts.known(id); };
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


// ------------------------------------------------------------- coverage

static bool test_cover_merge_holes ()
{
    CEvCover c;
    ASSERT_TRUE(c.add("u1", 1));
    ASSERT_TRUE(c.add("u1", 3));
    ASSERT_TRUE(c.add("u1", 5));
    ASSERT_TRUE(c.contains("u1", 1));
    ASSERT_TRUE(c.contains("u1", 3));
    ASSERT_TRUE(c.contains("u1", 5));
    ASSERT_FALSE(c.contains("u1", 2));
    ASSERT_FALSE(c.contains("u1", 4));
    ASSERT_FALSE(c.contains("u2", 1));
    ASSERT_EQ(c.count(), (int64_t) 3);
    ASSERT_EQ(c.encode(), "u1:1,3,5");

    // bridging: 4 joins {5}; 2 joins {1} and {3,5} into 1-5
    ASSERT_TRUE(c.add("u1", 4));
    ASSERT_EQ(c.encode(), "u1:1,3-5");
    ASSERT_TRUE(c.add("u1", 2));
    ASSERT_EQ(c.encode(), "u1:1-5");
    ASSERT_EQ(c.count(), (int64_t) 5);
    ASSERT_FALSE(c.add("u1", 3));             // duplicate
    ASSERT_EQ(c.count(), (int64_t) 5);

    // per-source ordering and disjoint ranges
    ASSERT_TRUE(c.add("u2", 7));
    ASSERT_TRUE(c.add("u2", 9));
    ASSERT_EQ(c.encode(), "u1:1-5;u2:7,9");
    return true;
}


static bool test_cover_permutation_digest ()
{
    // the same facts added in any order produce the same text+digest
    CEvCover a, b;
    for (int i = 1; i <= 50; ++i) a.add("u1", i);
    for (int i = 50; i >= 1; --i) b.add("u1", i);
    for (int i = 2; i <= 10; i += 2) { a.add("u2", i); b.add("u2", i); }
    ASSERT_EQ(a.encode(), b.encode());
    a.digest_fn = [] (const std::string& s) { return "H:" + s; };
    b.digest_fn = a.digest_fn;
    ASSERT_EQ(a.digest(), b.digest());
    ASSERT_EQ(a.digest(), "H:" + a.encode());

    // 20 000 ids stay compact (a contiguous range is a few chars)
    CEvCover big;
    for (int i = 1; i <= 20000; ++i) big.add("u1", i);
    ASSERT_TRUE(big.encode().size() < 64);
    ASSERT_EQ(big.count(), (int64_t) 20000);
    return true;
}


static bool test_cover_have_missing ()
{
    CEvCover c;
    for (int64_t f : {1, 2, 3, 4, 5, 8, 9}) c.add("u1", f);
    const Json_de have = c.haveJson();
    ASSERT_TRUE(have.contains("u1"));
    ASSERT_EQ(have["u1"].size(), (size_t) 2);

    EvCoverMap parsed;
    ASSERT_TRUE(CEvCover::parseHave(have, parsed));
    ASSERT_EQ(parsed["u1"].size(), (size_t) 2);
    ASSERT_EQ(CEvCover::encodeMap(parsed), c.encode());

    // the requester has 1-3: we are missing nothing for it; it lacks 4-5,8-9
    EvCoverMap their;
    ASSERT_TRUE(CEvCover::parseHave(Json{{"u1", {{1, 3}}}}, their));
    const std::vector<int64_t> miss = c.missing("u1", their["u1"]);
    ASSERT_EQ(miss.size(), (size_t) 4);
    ASSERT_EQ(miss[0], (int64_t) 4);
    ASSERT_EQ(miss[3], (int64_t) 9);

    // malformed have payloads refuse
    ASSERT_FALSE(CEvCover::parseHave(Json::array(), parsed));
    ASSERT_FALSE(CEvCover::parseHave(Json{{"u1", {{3, 1}}}}, parsed));
    ASSERT_FALSE(CEvCover::parseHave(Json{{"u1", {{1, 2}, {2, 4}}}}, parsed));
    return true;
}


// ------------------------------------------------------------- CEvFacts

static bool test_facts_note_known_cover ()
{
    CEvFacts f;
    ASSERT_TRUE(f.note(makeFact("u1", 1, 1)));
    ASSERT_TRUE(f.note(makeFact("u1", 2, 2)));
    ASSERT_TRUE(f.note(makeFact("u2", 1, 1)));
    ASSERT_TRUE(f.known("id-u1-1"));
    ASSERT_TRUE(f.covered("u1", 2));
    ASSERT_FALSE(f.covered("u1", 3));
    ASSERT_EQ(f.cover().encode(), "u1:1-2;u2:1");
    ASSERT_EQ(f.size(), (size_t) 3);
    // a non-sticky envelope is refused
    ASSERT_FALSE(f.note(makeEnv("u1", 3)));
    // a repeated (src,fq) is not stored twice but stays covered
    ASSERT_FALSE(f.note(makeFact("u1", 9, 2, "id-other")));
    ASSERT_EQ(f.size(), (size_t) 3);
    return true;
}


static bool test_facts_missing_for ()
{
    CEvFacts f;
    for (int64_t fq = 1; fq <= 4; ++fq) f.note(makeFact("u1", fq, fq));
    f.note(makeFact("u2", 1, 1));
    EvCoverMap have;
    ASSERT_TRUE(CEvCover::parseHave(
        Json{{"u1", {{1, 2}}}, {"u2", {{1, 1}}}}, have));
    const auto miss = f.missingFor(have);
    ASSERT_EQ(miss.size(), (size_t) 2);      // u1:3, u1:4
    ASSERT_EQ(miss[0].second, (int64_t) 3);
    ASSERT_EQ(miss[1].second, (int64_t) 4);
    ASSERT_TRUE(f.envOf("u1", 3) != nullptr);
    ASSERT_TRUE(f.detIdOf("u1", 3) == nullptr);
    return true;
}


static bool test_facts_state_roundtrip ()
{
    CEvFacts f;
    for (int64_t fq = 1; fq <= 3; ++fq) f.note(makeFact("u1", fq, fq));
    SvEvEnvelope det = makeFact("u1", 4, 4);
    det.tgt = "car";                         // detection copies ride wm
    f.note(det);
    const Json_de st = f.stateJson();

    CEvFacts g;
    g.restoreState(st);
    // coverage is complete (incl. the detection range) but the replay
    // index holds only the non-detection copies
    ASSERT_TRUE(g.covered("u1", 4));
    ASSERT_EQ(g.size(), (size_t) 3);
    ASSERT_EQ(g.cover().encode(), "u1:1-4");
    EvCoverMap have;
    ASSERT_TRUE(CEvCover::parseHave(Json{{"u1", {{1, 2}}}}, have));
    // u1:3 (a replay copy) + u1:4 (coverage survives; the key is
    // re-registered when factsRebuildLocked re-notes the wm's
    // detections - the index itself holds no detection payload)
    ASSERT_EQ(g.missingFor(have).size(), (size_t) 2);
    ASSERT_TRUE(g.envOf("u1", 3) != nullptr);
    ASSERT_TRUE(g.envOf("u1", 4) == nullptr);
    ASSERT_TRUE(g.detIdOf("u1", 4) == nullptr);
    g.note(det);                             // the rebuild re-note
                                             // (covered -> returns false)
    const std::string* did = g.detIdOf("u1", 4);
    ASSERT_TRUE(did != nullptr && *did == det.id);
    return true;
}


// --------------------------------------------------------- CEvFactSync

static bool test_sync_responder_order ()
{
    CEvFactSync s;
    const std::vector<EvFactPeer> peers = {
        {"b",  "fa",  5, false},
        {"a",  "fb",  9, false},   // highest fn first
        {"g1", "",    0, true},    // the GCS asks last
        {"c",  "mine", 7, false},  // fx == ours: not a candidate
    };
    ASSERT_EQ(s.nextResponder(peers, "mine", g_now), "a");
    s.noteRequested("a", "fb", g_now);
    // in flight: nothing new to ask until the 3 s answer window passes
    ASSERT_EQ(s.nextResponder(peers, "mine", g_now + 1000), "");
    // timeout -> the next candidate
    ASSERT_EQ(s.nextResponder(peers, "mine", g_now + 3100), "b");
    s.noteRequested("b", "fa", g_now + 3100);
    // b answers sent:0 -> done_fx pins it while its coverage stands
    s.noteDone("b", 0, g_now + 3200);
    g_now += 4000;
    // a + b answered; the GCS is the last resort while a vehicle's
    // digest still differs from ours (spec: "then known GCS parties")
    ASSERT_EQ(s.nextResponder(peers, "mine", g_now), "g1");
    return true;
}


static bool test_sync_gcs_fallback ()
{
    CEvFactSync s;
    // the GCS never advertises fx - it is asked directly, but only while
    // a vehicle's digest differs from ours
    std::vector<EvFactPeer> peers = {{"g1", "", 0, true}};
    ASSERT_EQ(s.nextResponder(peers, "mine", g_now), "");
    peers.push_back({"v1", "other", 8, false});
    ASSERT_EQ(s.nextResponder(peers, "mine", g_now), "v1");
    // v1 stays silent past its window: the round falls to the GCS
    s.noteRequested("v1", "other", g_now);
    ASSERT_EQ(s.nextResponder(peers, "mine", g_now + 3100), "g1");
    return true;
}


static bool test_sync_sent0_pins_until_fx_change ()
{
    CEvFactSync s;
    std::vector<EvFactPeer> peers = {{"b", "fa", 5, false}};
    ASSERT_EQ(s.nextResponder(peers, "mine", g_now), "b");
    s.noteRequested("b", "fa", g_now);
    s.noteDone("b", 0, g_now + 200);
    g_now += 4000;
    ASSERT_EQ(s.nextResponder(peers, "mine", g_now), "");
    // its coverage changed -> re-ask
    peers[0].fact_digest = "fa2";
    ASSERT_EQ(s.nextResponder(peers, "mine", g_now), "b");
    return true;
}


static bool test_sync_serve_pacing ()
{
    CEvFactSync s;
    std::vector<SvEvEnvelope> envs;
    for (int64_t i = 1; i <= 3; ++i) envs.push_back(makeFact("u1", i, i));
    s.queueServe("req1", std::move(envs));
    std::string party; SvEvEnvelope out;
    ASSERT_TRUE(s.pollServe(g_now, party, out));
    ASSERT_EQ(party, "req1");
    ASSERT_EQ(out.fq, (int64_t) 1);
    ASSERT_FALSE(s.pollServe(g_now + 50, party, out));   // 10/s pacing
    ASSERT_TRUE(s.pollServe(g_now + 100, party, out));
    ASSERT_TRUE(s.pollServe(g_now + 200, party, out));
    ASSERT_FALSE(s.pollServe(g_now + 300, party, out));
    ASSERT_EQ(s.serveDone("req1"), (int64_t) 3);         // done{sent:3}
    ASSERT_EQ(s.serveDone("req1"), (int64_t) -1);        // consumed once
    return true;
}


static bool test_sync_request_spam ()
{
    CEvFactSync s;
    ASSERT_FALSE(s.requestSpam("req1", g_now));
    ASSERT_TRUE(s.requestSpam("req1", g_now + 1000));    // < 3 s
    ASSERT_FALSE(s.requestSpam("req1", g_now + 3100));
    ASSERT_FALSE(s.requestSpam("req2", g_now + 3100));   // per requester
    return true;
}


// -------------------------------------------- sticky delivery tracker

static bool test_delivery_sticky_no_ttl ()
{
    CEvDelivery d;
    std::vector<EvDeliveryReport> reports;
    d.on_report = [&reports] (const EvDeliveryReport& r)
    { reports.push_back(r); };

    SvEvEnvelope sig = makeEnv("SELF", 1);               // ttl 300 s
    SvEvEnvelope fact = makeFact("SELF", 2, 1);
    d.track(sig,  {"u1"}, g_now);
    d.track(fact, {"u1"}, g_now);

    // past the signal's TTL: the signal reports UNDELIVERED ttl, the
    // fact keeps being retried
    g_now += 400000;
    const auto sends = d.poll(g_now);
    ASSERT_TRUE(!sends.empty());
    bool fact_sent = false, sig_sent = false;
    for (const EvSend& s : sends)
    {
        if (s.envelope.id == fact.id) fact_sent = true;
        if (s.envelope.id == sig.id) sig_sent = true;
    }
    ASSERT_TRUE(fact_sent);
    ASSERT_FALSE(sig_sent);
    ASSERT_EQ(reports.size(), (size_t) 1);
    ASSERT_FALSE(reports[0].delivered);
    ASSERT_EQ(std::string(reports[0].why), "ttl");
    ASSERT_EQ(reports[0].id, sig.id);
    return true;
}


static bool test_delivery_sticky_slow_tail ()
{
    CEvDelivery d;
    d.on_report = [] (const EvDeliveryReport&) {};
    SvEvEnvelope fact = makeFact("SELF", 1, 1);
    d.track(fact, {"u1"}, g_now);
    // schedule: 1,2,4,8,10 s... while acks keep absent past 5 min the
    // gap grows to 30 s
    g_now += 1000;
    ASSERT_EQ(d.poll(g_now).size(), (size_t) 1);         // 1 s retry
    g_now += 2000;
    ASSERT_EQ(d.poll(g_now).size(), (size_t) 1);         // 2 s retry
    g_now += 400000;                                     // > 5 min, no ack
    ASSERT_EQ(d.poll(g_now).size(), (size_t) 1);         // due send
    g_now += 11000;                                      // 10 s later: not due
    ASSERT_TRUE(d.poll(g_now).empty());
    g_now += 19000;                                      // 30 s tail
    ASSERT_EQ(d.poll(g_now).size(), (size_t) 1);
    return true;
}


static bool test_delivery_sticky_reboot ()
{
    CEvDelivery d;
    std::vector<EvDeliveryReport> reports;
    d.on_report = [&reports] (const EvDeliveryReport& r)
    { reports.push_back(r); };
    SvEvEnvelope sig = makeEnv("SELF", 1);
    SvEvEnvelope fact = makeFact("SELF", 2, 1);
    d.track(sig,  {"u1"}, g_now);
    d.track(fact, {"u1"}, g_now);
    const Json_de saved = d.stateJson(g_now);

    CEvDelivery g;
    std::vector<EvDeliveryReport> reps2;
    g.on_report = [&reps2] (const EvDeliveryReport& r)
    { reps2.push_back(r); };
    g.restoreState(saved, g_now + 5000, false);          // a NEW boot
    // the signal reports UNDELIVERED reboot; the fact keeps its pending
    ASSERT_EQ(reps2.size(), (size_t) 1);
    ASSERT_EQ(std::string(reps2[0].why), "reboot");
    ASSERT_EQ(g.pendingOf(fact.id).count("u1"), (size_t) 1);
    ASSERT_EQ(g.pendingOf(sig.id).size(), (size_t) 0);
    // and it resumes sending
    g_now += 60000;
    ASSERT_EQ(g.poll(g_now).size(), (size_t) 1);
    return true;
}


static bool test_delivery_remove_party ()
{
    CEvDelivery d;
    std::vector<EvDeliveryReport> reports;
    d.on_report = [&reports] (const EvDeliveryReport& r)
    { reports.push_back(r); };
    SvEvEnvelope fact = makeFact("SELF", 1, 1);
    d.track(fact, {"u1", "u2"}, g_now);
    d.ack("u1", {fact.id}, g_now + 100);
    // u2 leaves the binding -> pending drains -> DELIVERED
    d.removeParty("u2", g_now + 200);
    ASSERT_TRUE(d.pendingOf(fact.id).empty());
    ASSERT_EQ(reports.size(), (size_t) 1);
    ASSERT_TRUE(reports[0].delivered);
    return true;
}


static bool test_delivery_sticky_lost_skip ()
{
    CEvDelivery d;
    d.on_report = [] (const EvDeliveryReport&) {};
    std::set<std::string> lost {"u2"};
    d.is_lost = [&lost] (const std::string& p) { return lost.count(p) != 0; };
    SvEvEnvelope fact = makeFact("SELF", 1, 1);
    SvEvEnvelope sig  = makeEnv("SELF", 2);
    d.track(fact, {"u1", "u2"}, g_now);
    d.track(sig,  {"u1", "u2"}, g_now);
    g_now += 1000;
    const auto sends = d.poll(g_now);
    int fact_to_u2 = 0, sig_to_u2 = 0;
    for (const EvSend& s : sends)
    {
        if (s.target_party != "u2") continue;
        if (s.envelope.id == fact.id) ++fact_to_u2;
        if (s.envelope.id == sig.id)  ++sig_to_u2;
    }
    ASSERT_EQ(fact_to_u2, 0);            // lost parties skipped for facts
    ASSERT_EQ(sig_to_u2, 1);             // signals unchanged (P4A-05)
    return true;
}


// ------------------------------------------------- bus: publish/receive

static bool test_bus_sticky_publish ()
{
    BusFixture f;
    const Json_de wire = f.bus.publish("target.found", Json{{"pos", {1, 2}}});
    ASSERT_TRUE(wire.is_object());
    const Json_de& ms = wire["ms"];
    ASSERT_EQ(ms.value("st", 0), 1);
    ASSERT_EQ(ms.value("fq", (int64_t) 0), (int64_t) 1);
    ASSERT_EQ(ms.value("ttl", (int64_t) 0), (int64_t) 86400);
    ASSERT_TRUE(f.journalHas("FACT_OUT", "n", "target.found"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);           // local delivery
    ASSERT_EQ(f.delivered[0].st, 1);
    ASSERT_EQ(f.facts.cover().count(), (int64_t) 1);

    // a second sticky event takes fq 2; a signal takes no fq
    f.bus.publish("target.found", Json{{"pos", {3, 4}}});
    f.bus.publish("staging.ready", Json::object());
    ASSERT_EQ(f.bus.factSeq(), (int64_t) 2);
    const Json_de& last = f.sent.back();
    ASSERT_EQ(last["ms"].value("n", ""), "staging.ready");
    ASSERT_FALSE(last["ms"].contains("st"));
    ASSERT_FALSE(last["ms"].contains("fq"));
    return true;
}


static bool test_bus_sticky_name_no_st ()
{
    // a sticky name without st:1 is still a fact for the receiver
    BusFixture f;
    SvEvEnvelope e = makeFact("U1", 1, 1);
    e.st = 0; e.fq = 0;                                  // pre-P4F sender
    e.ttl_s = 60;
    g_now += 120000;                                     // past its ttl
    f.bus.onWire(wireOf(e, "U1"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);           // no TTL drop
    return true;
}


static bool test_bus_sticky_dedupe_fact_store ()
{
    BusFixture f;
    SvEvEnvelope e = makeFact("U1", 1, 1);
    f.bus.onWire(wireOf(e, "U1"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    ASSERT_TRUE(f.facts.known(e.id));

    // a replay hours later (long past the 30-min id cache) is still a
    // duplicate via the fact store - and it is still acked
    g_now += 40 * 60 * 1000;
    f.bus.onWire(wireOf(e, "U1"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    ASSERT_EQ(f.bus.m_duplicates, (int64_t) 1);
    // the ack batch went out (1091 flushes 200 ms after the first id)
    g_now += 200;
    f.bus.onTick();
    bool acked = false;
    for (const Json_de& m : f.sent)
        if (m.value("mt", 0) == 1091) acked = true;
    ASSERT_TRUE(acked);
    return true;
}


static bool test_bus_relay_accept ()
{
    BusFixture f;
    f.ctx.bound_parties = {"U1", "U2", "SELF"};
    // U2 relays U1's fact: rl == the stamped sd, src bound, sticky
    SvEvEnvelope e = makeFact("U1", 7, 3);
    e.rl = "U2";
    f.bus.onWire(wireOf(e, "U2"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    ASSERT_EQ(f.delivered[0].src, "U1");
    ASSERT_EQ(f.delivered[0].rl, "U2");
    ASSERT_TRUE(f.journalHas("BUS_RELAY", "src", "U1"));
    // the ack went to the relay, not the author (after the 200 ms
    // batch window)
    g_now += 200;
    f.bus.onTick();
    bool ack_to_relay = false, ack_to_src = false;
    for (const Json_de& m : f.sent)
        if (m.value("mt", 0) == 1091)
        {
            if (m.value("tg", "") == "U2") ack_to_relay = true;
            if (m.value("tg", "") == "U1") ack_to_src = true;
        }
    ASSERT_TRUE(ack_to_relay);
    ASSERT_FALSE(ack_to_src);
    return true;
}


static bool test_bus_relay_spoof ()
{
    BusFixture f;
    f.ctx.bound_parties = {"U1", "U2", "SELF"};

    // a relay whose author is not a bound party is dropped
    SvEvEnvelope e1 = makeFact("U9", 7, 3);
    e1.rl = "U2";
    f.bus.onWire(wireOf(e1, "U2"));
    ASSERT_TRUE(f.delivered.empty());
    ASSERT_TRUE(f.journalHas("BUS_DROP", "why", "sender mismatch"));

    // rl naming someone other than the stamped sender is dropped
    SvEvEnvelope e2 = makeFact("U1", 7, 3);
    e2.rl = "U9";
    f.bus.onWire(wireOf(e2, "U2"));
    ASSERT_TRUE(f.delivered.empty());

    // a relay for a NON-sticky event is dropped (relays are fact-only)
    SvEvEnvelope e3 = makeEnv("U1", 7);
    e3.rl = "U2";
    f.bus.onWire(wireOf(e3, "U2"));
    ASSERT_TRUE(f.delivered.empty());
    return true;
}


static bool test_bus_relay_no_seq_touch ()
{
    BusFixture f;
    f.ctx.bound_parties = {"U1", "U2", "SELF"};
    // U1's seq 5 arrives relayed (the original stream is missing 1-4) -
    // delivered at once, never held as a gap
    SvEvEnvelope r = makeFact("U1", 5, 3);
    r.rl = "U2";
    f.bus.onWire(wireOf(r, "U2"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    // a direct seq 1 from U1 lands in order (the relay never consumed
    // next_seq - no false gap, no BUS_GAP journal)
    SvEvEnvelope d1 = makeFact("U1", 1, 1);
    d1.rl = "";
    f.bus.onWire(wireOf(d1, "U1"));
    ASSERT_EQ(f.delivered.size(), (size_t) 2);
    ASSERT_EQ(f.bus.m_gaps, (int64_t) 0);
    return true;
}


static bool test_bus_relay_self ()
{
    BusFixture f;
    f.ctx.bound_parties = {"U1", "U2", "SELF"};
    // U1 replays its OWN fact (rl == src == the stamped sd): the
    // original seq 5 sits ahead of the live stream, yet it delivers at
    // once - a self-relay must not gate next_seq either
    SvEvEnvelope e = makeFact("U1", 5, 3);
    e.rl = "U1";
    f.bus.onWire(wireOf(e, "U1"));
    ASSERT_EQ(f.delivered.size(), (size_t) 1);
    ASSERT_TRUE(f.journalHas("BUS_RELAY", "rl", "U1"));
    ASSERT_EQ(f.bus.m_gaps, (int64_t) 0);
    // and its seq is untouched: the author's live seq 1 still lands in
    // order with no false gap
    SvEvEnvelope d1 = makeFact("U1", 1, 1);
    f.bus.onWire(wireOf(d1, "U1"));
    ASSERT_EQ(f.delivered.size(), (size_t) 2);
    ASSERT_EQ(f.bus.m_gaps, (int64_t) 0);
    return true;
}


static bool test_bus_fq_persist ()
{
    BusFixture f;
    f.bus.publish("target.found", Json{{"pos", {1, 2}}});
    f.bus.publish("target.found", Json{{"pos", {3, 4}}});
    const Json_de st = f.bus.stateJson();
    ASSERT_EQ(st.value("fq", (int64_t) 0), (int64_t) 2);

    BusFixture g;
    g.bus.restoreState(st);
    const Json_de wire = g.bus.publish("target.found", Json::object());
    ASSERT_EQ(wire["ms"].value("fq", (int64_t) 0), (int64_t) 3);
    return true;
}


static bool test_bus_sys_send ()
{
    BusFixture f;
    const Json_de wire = f.bus.sendSys("sys.facts.req",
                                     Json{{"have", Json::object()}}, "U1");
    ASSERT_EQ(wire.value("tg", ""), "U1");
    ASSERT_EQ(wire["ms"].value("n", ""), "sys.facts.req");
    ASSERT_FALSE(wire["ms"].value("ack", false));
    ASSERT_TRUE(f.delivered.empty());            // never delivered locally
    ASSERT_EQ(f.journalCount("BUS_RETRY"), 0);   // untracked - no retries
    g_now += 400000;
    f.bus.onTick();
    int retries = 0;
    for (const Json_de& m : f.sent)
        if (m.value("mt", 0) == 1090 &&
            m["ms"].value("n", "") == "sys.facts.req") ++retries;
    ASSERT_EQ(retries, 1);                       // the single send only
    return true;
}


// --------------------------------------- shared conformance vectors
//
// fixtures/fact_cover_vectors.json is authored next to the TS twin
// (droneengage_webclient_react src/js/core/mission/factCover.ts) and
// synced by ./sync_fixtures.sh - the C++ cover must agree byte for byte.

static bool test_cover_vectors ()
{
    std::ifstream f ("fixtures/fact_cover_vectors.json");
    if (!f)
    {
        std::cerr << "cannot open fixtures/fact_cover_vectors.json"
                     " (run ./sync_fixtures.sh first)" << std::endl;
        return false;
    }
    const Json vectors = Json::parse(f, nullptr, false);
    if (vectors.is_discarded() || !vectors.contains("cases"))
    {
        std::cerr << "bad json in fact_cover_vectors.json" << std::endl;
        return false;
    }
    bool ok = true;
    for (const Json& c : vectors["cases"])
    {
        const std::string name = c.value("name", "?");
        CEvCover cover;
        for (const Json& a : c["adds"])
            cover.add(a[0].get<std::string>(), a[1].get<int64_t>());
        for (const Json& fl : c["fill"])
            for (int64_t fq = fl[1].get<int64_t>();
                 fq <= fl[2].get<int64_t>(); ++fq)
                cover.add(fl[0].get<std::string>(), fq);
        cover.digest_fn = sha256_16;
        const Json& ex = c["expect"];
        const bool pass =
            cover.encode() == ex.value("encode", "") &&
            cover.count() == ex.value("count", (int64_t) -1) &&
            cover.digest() == ex.value("digest", "") &&
            cover.haveJson() == ex["have"];
        if (!pass)
        {
            std::cerr << "  vector failed: " << name
                      << " (encode=" << cover.encode() << ")" << std::endl;
            ok = false;
        }
    }
    for (const Json& c : vectors["missing_cases"])
    {
        CEvCover cover;
        for (const Json& a : c["adds"])
            cover.add(a[0].get<std::string>(), a[1].get<int64_t>());
        EvCoverMap have;
        if (!CEvCover::parseHave(c["have"], have))
        {
            std::cerr << "  missing vector: unparseable have"
                      << std::endl;
            ok = false;
            continue;
        }
        const auto miss = cover.missing(c.value("src", ""),
                                        have[c.value("src", "")]);
        std::vector<int64_t> want;
        for (const Json& x : c["expect"]) want.push_back(x.get<int64_t>());
        if (miss != want)
        {
            std::cerr << "  missing vector failed: "
                      << c.value("name", "?") << std::endl;
            ok = false;
        }
    }
    return ok;
}


// ------------------------------------------------------------- main

int main ()
{
    struct { const char* name; bool (*fn) (); } tests[] = {
        {"cover_vectors",                 test_cover_vectors},
        {"cover_merge_holes",             test_cover_merge_holes},
        {"cover_permutation_digest",      test_cover_permutation_digest},
        {"cover_have_missing",            test_cover_have_missing},
        {"facts_note_known_cover",        test_facts_note_known_cover},
        {"facts_missing_for",             test_facts_missing_for},
        {"facts_state_roundtrip",         test_facts_state_roundtrip},
        {"sync_responder_order",          test_sync_responder_order},
        {"sync_gcs_fallback",             test_sync_gcs_fallback},
        {"sync_sent0_pins_until_fx_change",
                                         test_sync_sent0_pins_until_fx_change},
        {"sync_serve_pacing",             test_sync_serve_pacing},
        {"sync_request_spam",             test_sync_request_spam},
        {"delivery_sticky_no_ttl",        test_delivery_sticky_no_ttl},
        {"delivery_sticky_slow_tail",     test_delivery_sticky_slow_tail},
        {"delivery_sticky_reboot",        test_delivery_sticky_reboot},
        {"delivery_remove_party",         test_delivery_remove_party},
        {"delivery_sticky_lost_skip",     test_delivery_sticky_lost_skip},
        {"bus_sticky_publish",            test_bus_sticky_publish},
        {"bus_sticky_name_no_st",         test_bus_sticky_name_no_st},
        {"bus_sticky_dedupe_fact_store",  test_bus_sticky_dedupe_fact_store},
        {"bus_relay_accept",              test_bus_relay_accept},
        {"bus_relay_spoof",               test_bus_relay_spoof},
        {"bus_relay_no_seq_touch",        test_bus_relay_no_seq_touch},
        {"bus_relay_self",                test_bus_relay_self},
        {"bus_fq_persist",                test_bus_fq_persist},
        {"bus_sys_send",                  test_bus_sys_send},
    };
    int passed = 0, failed = 0;
    for (auto& t : tests)
    {
        g_now = 100000;
        if (t.fn()) { std::cout << "PASSED: " << t.name << std::endl; ++passed; }
        else { std::cout << "FAILED: " << t.name << std::endl; ++failed; }
    }
    std::cout << (failed ? "FAILURES" : "all tests passed") << std::endl;
    return failed ? 1 : 0;
}
