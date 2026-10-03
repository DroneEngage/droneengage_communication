/**
 * @file test_sv_evidence.cpp
 * @brief standalone test for the P4F-02 fact store (sv_evidence):
 *  - latest per (name, src) ordered by (t, id); t==0 sorts last
 *  - a not-newer arrival is an ignored duplicate (any permutation
 *    converges to the same fact()/facts())
 *  - 16 sources per name / 256 sticky facts per run / 2 KB payloads
 *  - isLatched(name) is the Phase-2 latch; isLatched(name, max_age_s,
 *    now) is the age-aware fact check
 *  - run-file persistence: a same-boot restore keeps rx, a new-boot
 *    restore freezes the last-known age and marks age_unknown
 *
 * Build & run:  make -C src/test sv-evidence   &&   ./src/test/test_sv_evidence
 */
#include <algorithm>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/sv_evidence.hpp"

using namespace de::mission_supervisor;
using Json = nlohmann::json;

static int g_failures = 0;

#define CHECK_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "CHECK FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            ++g_failures; \
        } \
    } while(0)

#define CHECK_EQ(val1, val2) CHECK_TRUE((val1) == (val2))

static SvFact mkFact (const std::string& name, const std::string& src,
                      const int64_t t, const std::string& id,
                      const std::string& payload = std::string())
{
    SvFact f;
    f.name = name;
    f.source_party = src;
    f.fleet_time_ms = t;
    f.id = id;
    f.sticky = true;
    f.payload_json = payload;
    return f;
}


// latest per (name, src): a newer (t,id) replaces, an older one is
// ignored, an equal one is a duplicate
static void test_latest_per_source ()
{
    CSvEvidence ev;
    CHECK_TRUE(ev.add(mkFact("see.person", "u1", 100, "a1", "{\"x\":1}")).stored);
    CHECK_EQ(ev.stickyCount(), (size_t) 1);

    // older t -> ignored
    CSvEvidence::AddResult r = ev.add(mkFact("see.person", "u1", 50, "b1"));
    CHECK_TRUE(!r.stored);
    CHECK_EQ(ev.fact("see.person")->fleet_time_ms, (int64_t) 100);
    CHECK_EQ(ev.fact("see.person")->id, "a1");

    // same t, smaller id -> ignored
    r = ev.add(mkFact("see.person", "u1", 100, "a0"));
    CHECK_TRUE(!r.stored);

    // same t, bigger id -> replaces
    r = ev.add(mkFact("see.person", "u1", 100, "a9", "{\"x\":9}"));
    CHECK_TRUE(r.stored && r.updated);
    CHECK_EQ(ev.fact("see.person")->id, "a9");
    CHECK_EQ(ev.fact("see.person")->payload_json, "{\"x\":9}");

    // newer t -> replaces
    r = ev.add(mkFact("see.person", "u1", 200, "a2", "{\"x\":2}"));
    CHECK_TRUE(r.stored && r.updated);
    CHECK_EQ(ev.fact("see.person")->fleet_time_ms, (int64_t) 200);
    CHECK_EQ(ev.stickyCount(), (size_t) 1);      // still one (name, src)
}


// t == 0 (unstamped) sorts last - both in per-src recency and facts()
static void test_unstamped_sorts_last ()
{
    CSvEvidence ev;
    ev.add(mkFact("go", "u1", 0, "zz"));           // unstamped, big id
    ev.add(mkFact("go", "u1", 5, "aa"));           // stamped -> newer
    CHECK_EQ(ev.fact("go")->fleet_time_ms, (int64_t) 5);

    CSvEvidence ev2;
    ev2.add(mkFact("go", "u1", 5, "aa"));
    ev2.add(mkFact("go", "u1", 0, "zz"));          // unstamped -> older
    CHECK_EQ(ev2.fact("go")->fleet_time_ms, (int64_t) 5);

    // facts() newest first; unstamped source last
    CSvEvidence ev3;
    ev3.add(mkFact("go", "u1", 10, "i1"));
    ev3.add(mkFact("go", "u2", 0, "i9"));
    ev3.add(mkFact("go", "u3", 30, "i3"));
    const std::vector<const SvFact*> all = ev3.facts("go");
    CHECK_EQ(all.size(), (size_t) 3);
    CHECK_EQ(all[0]->fleet_time_ms, (int64_t) 30);
    CHECK_EQ(all[1]->fleet_time_ms, (int64_t) 10);
    CHECK_EQ(all[2]->fleet_time_ms, (int64_t) 0);
}


// any arrival permutation converges to the same fact()/facts()
static void test_permutation_stable ()
{
    std::vector<SvFact> batch;
    for (int i = 0; i < 8; ++i)
        batch.push_back(mkFact("see.person", "u" + std::to_string(i),
                               i * 10, "id" + std::to_string(i),
                               "{\"n\":" + std::to_string(i) + "}"));
    CSvEvidence ref;
    for (const SvFact& f : batch) ref.add(f);

    std::mt19937 rng(42);
    for (int p = 0; p < 50; ++p)
    {
        std::vector<SvFact> shuffled = batch;
        std::shuffle(shuffled.begin(), shuffled.end(), rng);
        CSvEvidence ev;
        for (const SvFact& f : shuffled) ev.add(f);
        const std::vector<const SvFact*> a = ref.facts("see.person");
        const std::vector<const SvFact*> b = ev.facts("see.person");
        CHECK_EQ(a.size(), b.size());
        for (size_t i = 0; i < a.size() && i < b.size(); ++i)
        {
            CHECK_EQ(a[i]->source_party, b[i]->source_party);
            CHECK_EQ(a[i]->fleet_time_ms, b[i]->fleet_time_ms);
            CHECK_EQ(a[i]->id, b[i]->id);
            CHECK_EQ(a[i]->payload_json, b[i]->payload_json);
        }
    }
}


// 16 sources per name: a 17th evicts the oldest, journaled as a drop
static void test_source_cap ()
{
    CSvEvidence ev;
    for (int i = 0; i < SV_FACT_MAX_SOURCES; ++i)
        ev.add(mkFact("see.car", "s" + std::to_string(i),
                      100 + i, "i" + std::to_string(i)));
    CHECK_EQ(ev.facts("see.car").size(), (size_t) SV_FACT_MAX_SOURCES);

    const CSvEvidence::AddResult r =
        ev.add(mkFact("see.car", "s_new", 999, "new"));
    CHECK_TRUE(r.stored);
    CHECK_EQ(ev.facts("see.car").size(), (size_t) SV_FACT_MAX_SOURCES);
    CHECK_TRUE(!r.drops.empty());
    // the oldest (s0, t=100) was dropped; the new one is there
    CHECK_TRUE(ev.fact("see.car")->source_party == "s_new");
    for (const SvFact* f : ev.facts("see.car"))
        CHECK_TRUE(f->source_party != "s0");
}


// 256 non-detection sticky facts per run: the oldest goes
static void test_global_cap ()
{
    CSvEvidence ev;
    for (int i = 0; i < SV_FACT_MAX_GLOBAL; ++i)
        ev.add(mkFact("e" + std::to_string(i), "u", i, "i" + std::to_string(i),
                      "{}"));
    CHECK_EQ(ev.stickyCount(), (size_t) SV_FACT_MAX_GLOBAL);

    const CSvEvidence::AddResult r =
        ev.add(mkFact("e_new", "u", 99999, "x", "{}"));
    CHECK_TRUE(r.stored);
    CHECK_EQ(ev.stickyCount(), (size_t) SV_FACT_MAX_GLOBAL);
    CHECK_TRUE(!r.drops.empty());
    CHECK_TRUE(!ev.isLatched("e0"));          // the oldest was dropped
    CHECK_TRUE(ev.isLatched("e_new"));

    // detections do not count against the bound
    SvFact d = mkFact("tgt", "u", 1, "d1");
    d.detection = true;
    d.payload_json.clear();
    ev.add(d);
    CHECK_EQ(ev.stickyCount(), (size_t) SV_FACT_MAX_GLOBAL);
    CHECK_TRUE(ev.isLatched("tgt"));
}


// a payload over 2 KB is refused whole - never truncated
static void test_payload_cap ()
{
    CSvEvidence ev;
    SvFact big = mkFact("big", "u", 1, "i");
    big.payload_json.assign(SV_FACT_PAYLOAD_MAX + 1, 'x');
    const CSvEvidence::AddResult r = ev.add(big);
    CHECK_TRUE(!r.stored);
    CHECK_TRUE(!r.drops.empty());
    CHECK_TRUE(!ev.isLatched("big"));

    SvFact ok = mkFact("ok", "u", 1, "i");
    ok.payload_json.assign(SV_FACT_PAYLOAD_MAX, 'y');
    CHECK_TRUE(ev.add(ok).stored);
    CHECK_EQ(ev.stickyBytes(), SV_FACT_PAYLOAD_MAX);
}


// isLatched(name) - the Phase-2 latch: any entry counts
static void test_latch_semantics ()
{
    CSvEvidence ev;
    CHECK_TRUE(!ev.isLatched("ttl_ev"));
    SvFact f = mkFact("ttl_ev", "u", 10, "i");
    f.sticky = false;                        // a TTL signal - presence only
    ev.add(f);
    CHECK_TRUE(ev.isLatched("ttl_ev"));
    // a signal entry is evidence of the latch, not a fact: hasFact is
    // false and the (newest-first) entry carries no payload
    CHECK_TRUE(!ev.hasFact("ttl_ev"));
    CHECK_TRUE(ev.fact("ttl_ev") != nullptr);
    CHECK_TRUE(ev.fact("ttl_ev")->payload_json.empty());
    CHECK_TRUE(!ev.fact("ttl_ev")->sticky);
    CHECK_EQ(ev.stickyCount(), (size_t) 0);
}


// isLatched(name, max_age_s, now): the age-aware check
static void test_age_bounded_latch ()
{
    CSvEvidence ev;
    SvFact f = mkFact("see.person", "u1", 100, "i", "{}");
    f.age_at_rx_ms = 2000;                     // already 2 s old on arrival
    f.rx_mono_ms = 10000;                      // received at mono 10 s
    ev.add(f);

    // at now=12 s: age = 2000 + (12000-10000) = 4000 ms
    CHECK_TRUE(ev.isLatched("see.person", 4, 12000));
    CHECK_TRUE(!ev.isLatched("see.person", 3, 12000));

    // a TTL event with max_age_s (validator-forbidden): plain latch
    SvFact t = mkFact("sig", "u1", 100, "i");
    t.sticky = false;
    ev.add(t);
    CHECK_TRUE(ev.isLatched("sig", 1, 99999));
    CHECK_TRUE(ev.isLatched("sig", 0, 99999));

    // any source fresh enough releases
    SvFact fresh = mkFact("see.person", "u2", 100, "i2", "{}");
    fresh.age_at_rx_ms = 0;
    fresh.rx_mono_ms = 11500;
    ev.add(fresh);
    CHECK_TRUE(ev.isLatched("see.person", 3, 12000));  // u2: 500 ms old
    CHECK_EQ(ev.freshestAgeMs("see.person", 12000), (int64_t) 500);
}


// age_unknown facts satisfy unconstrained gates only
static void test_age_unknown ()
{
    CSvEvidence ev;
    SvFact f = mkFact("old.fact", "u", 10, "i", "{}");
    f.age_unknown = true;
    f.age_at_rx_ms = 60000;
    f.rx_mono_ms = 0;
    ev.add(f);
    CHECK_TRUE(ev.isLatched("old.fact"));
    CHECK_TRUE(!ev.isLatched("old.fact", 3600, 5000));
}


// distinctSources for the future {event, from, n} barrier
static void test_distinct_sources ()
{
    CSvEvidence ev;
    SvFact a = mkFact("see.person", "u1", 100, "i1", "{}");
    a.role = "scout";
    a.age_at_rx_ms = 0;
    a.rx_mono_ms = 1000;
    SvFact b = mkFact("see.person", "u2", 200, "i2", "{}");
    b.role = "scout";
    b.age_at_rx_ms = 90000;                  // 90 s old on arrival
    b.rx_mono_ms = 1000;
    SvFact c = mkFact("see.person", "u3", 300, "i3", "{}");
    c.role = "cam";
    ev.add(a); ev.add(b); ev.add(c);

    CHECK_EQ(ev.distinctSources("see.person", "", 0, 2000), (size_t) 3);
    CHECK_EQ(ev.distinctSources("see.person", "scout", 0, 2000), (size_t) 2);
    CHECK_EQ(ev.distinctSources("see.person", "cam", 0, 2000), (size_t) 1);
    CHECK_EQ(ev.distinctSources("see.person", "none", 0, 2000), (size_t) 0);
    // age bound: u1 is 1 s old at now=2 s, u2 is 91 s old
    CHECK_EQ(ev.distinctSources("see.person", "scout", 60, 2000), (size_t) 1);
    CHECK_EQ(ev.distinctSources("see.person", "scout", 120, 2000), (size_t) 2);
    CHECK_EQ(ev.distinctSources("nobody", "", 0, 2000), (size_t) 0);
}


// fact() returns the newest payload over all sources
static void test_fact_payload ()
{
    CSvEvidence ev;
    ev.add(mkFact("mark", "u1", 100, "i1", "{\"lat\":1}"));
    ev.add(mkFact("mark", "u2", 200, "i2", "{\"lat\":2}"));
    ev.add(mkFact("mark", "u3", 50, "i3", "{\"lat\":0}"));
    CHECK_EQ(ev.fact("mark")->payload_json, "{\"lat\":2}");
    CHECK_EQ(ev.facts("mark").size(), (size_t) 3);
}


// persistence: same-boot restore keeps rx; a new boot freezes the age
static void test_persistence ()
{
    CSvEvidence ev;
    SvFact f = mkFact("see.person", "u1", 100, "i1", "{\"x\":1}");
    f.age_at_rx_ms = 1000;
    f.rx_mono_ms = 5000;
    ev.add(f);
    SvFact sig = mkFact("sig", "u1", 50, "i2");
    sig.sticky = false;
    ev.add(sig);

    const Json_de saved = ev.serializeFacts("boot-A", 8000);
    CHECK_TRUE(saved.contains("facts"));
    CHECK_EQ(saved["facts"].size(), (size_t) 1);   // signals not persisted

    // same boot: rx preserved, age keeps running on the same clock
    CSvEvidence r1;
    const auto res1 = r1.restoreFacts(saved, true, 9000);
    CHECK_EQ(res1.restored_count, 1);
    CHECK_EQ(res1.unknown_age_count, 0);
    // age at restore = 1000 + (9000-5000) = 5000 ms
    CHECK_TRUE(r1.isLatched("see.person", 6, 9000));
    CHECK_TRUE(!r1.isLatched("see.person", 4, 9000));
    CHECK_EQ(r1.fact("see.person")->payload_json, "{\"x\":1}");
    // signals are gone
    CHECK_TRUE(!r1.isLatched("sig"));

    // new boot: the age was frozen at the write - 1000 + (8000-5000) =
    // 4000 ms, marked unknown, satisfies only unconstrained gates
    CSvEvidence r2;
    const auto res2 = r2.restoreFacts(saved, false, 100);
    CHECK_EQ(res2.restored_count, 1);
    CHECK_EQ(res2.unknown_age_count, 1);
    CHECK_TRUE(r2.isLatched("see.person"));
    CHECK_TRUE(!r2.isLatched("see.person", 3600, 100));

    // a missing/malformed block restores nothing
    CSvEvidence r3;
    CHECK_EQ(r3.restoreFacts(Json_de(), false, 0).restored_count, 0);
    CHECK_EQ(r3.restoreFacts(Json_de::object(), false, 0).restored_count, 0);
}


// a pre-P4F run file's "latched" list rebuilds gate evidence
static void test_legacy_latched ()
{
    CSvEvidence ev;
    const int n = ev.restoreLegacyLatched({"op.start", "see.person", "sig"}, "",
        [](const std::string& name) { return name == "see.person"; },
        1000);
    CHECK_EQ(n, 3);
    CHECK_TRUE(ev.isLatched("op.start"));
    CHECK_TRUE(ev.isLatched("see.person"));
    CHECK_TRUE(ev.isLatched("sig"));
    // sticky semantics from the predicate; age is unknown -> only the
    // unconstrained gate is satisfied
    CHECK_TRUE(ev.hasFact("see.person"));
    CHECK_TRUE(!ev.isLatched("see.person", 10, 2000));
    CHECK_TRUE(ev.isLatched("see.person", 0, 2000));
    CHECK_TRUE(!ev.hasFact("sig"));
    // re-adding an already-present name is a no-op
    CHECK_EQ(ev.restoreLegacyLatched({"sig"}, "",
             [](const std::string&) { return false; }, 1000), 0);
}


// clear() resets everything
static void test_clear ()
{
    CSvEvidence ev;
    ev.add(mkFact("a", "u", 1, "i", "{}"));
    ev.clear();
    CHECK_TRUE(!ev.isLatched("a"));
    CHECK_EQ(ev.stickyCount(), (size_t) 0);
    CHECK_EQ(ev.stickyBytes(), (size_t) 0);
}


int main ()
{
    test_latest_per_source();
    test_unstamped_sorts_last();
    test_permutation_stable();
    test_source_cap();
    test_global_cap();
    test_payload_cap();
    test_latch_semantics();
    test_age_bounded_latch();
    test_age_unknown();
    test_distinct_sources();
    test_fact_payload();
    test_persistence();
    test_legacy_latched();
    test_clear();

    if (g_failures == 0)
    {
        std::cout << "test_sv_evidence: all checks passed" << std::endl;
        return 0;
    }
    std::cerr << "test_sv_evidence: " << g_failures << " check(s) failed"
              << std::endl;
    return 1;
}
