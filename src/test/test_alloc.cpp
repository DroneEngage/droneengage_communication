/**
 * @file test_alloc.cpp
 * @brief standalone conformance test for TASK-P4B-05 allocation
 * assignment (de::mission_supervisor::alloc): the shared vectors in
 * fixtures/alloc_vectors.json pin the identical result — bidset,
 * bidset_hash, region and the sector/party/layer rows — the TS twin
 * (webclient src/js/core/mission/alloc/assign.ts) produces.
 *
 * Each case carries the evaluated `allocate` input ({bids, region,
 * clip?, split, max_n, alt_layers?}) and `expect` — either the assign
 * body or a stable `error` message.
 *
 * Refresh the fixture with ./sync_fixtures.sh after the TS vectors
 * change.
 *
 * Build & run:  make -C src/test alloc   &&   ./src/test/test_alloc
 */
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/alloc/alloc_assign.hpp"
#include "../de_mission_supervisor/alloc/sv_alloc.hpp"
#include "../de_mission_supervisor/sv_supervisor_parts/sv_restore_downtime.hpp"

using Json = nlohmann::json;
using namespace de::mission_supervisor;

static int g_failures = 0;

#define CHECK_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "CHECK FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            ++g_failures; \
        } \
    } while(0)


int vectorsMain (int argc, char** argv)
{
    const char* path = argc > 1 ? argv[1] : "fixtures/alloc_vectors.json";
    std::ifstream f (path);
    if (!f)
    {
        std::cerr << "cannot open " << path
                  << " (run ./sync_fixtures.sh first)" << std::endl;
        return 1;
    }
    Json vectors = Json::parse(f, nullptr, false);
    if (vectors.is_discarded())
    {
        std::cerr << "bad json in " << path << std::endl;
        return 1;
    }

    int passed = 0;
    for (const auto& c : vectors["cases"])
    {
        const std::string name = c.value("name", "?");
        const int before = g_failures;

        const alloc::SvAllocResult r = alloc::svAllocAssign(c);

        if (c.contains("error"))
        {
            CHECK_TRUE(!r.ok);
            CHECK_TRUE(r.error == c["error"].get<std::string>());
        }
        else
        {
            CHECK_TRUE(r.ok);
            if (r.ok)
            {
                const Json& expect = c["expect"];
                CHECK_TRUE(r.assign["bidset"] == expect["bidset"]);
                CHECK_TRUE(r.assign["bidset_hash"] == expect["bidset_hash"]);
                CHECK_TRUE(r.assign["region"] == expect["region"]);
                CHECK_TRUE(r.assign["sectors"] == expect["sectors"]);
                if (r.assign != expect)
                {
                    std::cerr << "  assign mismatch in case: " << name << std::endl
                              << "  got:    " << r.assign.dump() << std::endl
                              << "  wanted: " << expect.dump() << std::endl;
                    ++g_failures;
                }
            }
        }

        if (g_failures == before) ++passed;
    }

    std::cout << (g_failures == 0 ? "PASS" : "FAIL")
              << " " << passed << "/" << vectors["cases"].size()
              << " alloc vectors" << std::endl;
    return g_failures == 0 ? 0 : 1;
}


/* ================================================================== *
 *  CSvAlloc state machine - bids, coordinator, fallback, claims       *
 * ================================================================== */
namespace
{

/// a wired-up CSvAlloc whose hooks capture every side effect
struct AllocHarness
{
    alloc::CSvAlloc alloc;
    std::string self_party = "u1";
    std::string active;                      // active_mission() answer
    std::vector<Json>  published;            // {n,p}
    std::vector<std::string> journals;       // "KIND text"
    std::vector<Json>  activations;          // {mid,alloc}
    std::vector<std::string> withdrawals;
    bool approval_pending = false;           // approval_pending() answer
    Json  sector_done_result;                // sector_done() answer (P6-07)

    AllocHarness ()
    {
        alloc::SvAllocHooks h;
        h.inst_ctx = [this] (const Json& event)
        {
            return Json{{"event", event},
                        {"target", nullptr},
                        {"self", Json{{"pos", Json::array({10.0, 10.0, 0.0})},
                                      {"bat", 80}, {"party", self_party}}},
                        {"op", Json{{"area", Json::array(
                                            {Json::array({10.0, 10.0}),
                                             Json::array({10.01, 10.0}),
                                             Json::array({10.01, 10.01}),
                                             Json::array({10.0, 10.01})})},
                                    {"params", Json::object()}}}};
        };
        h.alt_layers = [] ()
        {
            return Json{{"base", 40.0}, {"step", 20.0}};
        };
        h.now_fleet_ms = [] () { return (int64_t) 0; };
        h.publish = [this] (const std::string& n, const Json& p)
        {
            published.push_back(Json{{"n", n}, {"p", p}});
        };
        h.journal = [this] (const std::string& kind, const std::string& text)
        {
            journals.push_back(kind + " " + text);
        };
        h.activate = [this] (const std::string& mid, const Json& ev,
                             const Json& alloc_ctx, const std::string& ak)
        {
            (void) ev;
            activations.push_back(Json{{"mid", mid}, {"alloc", alloc_ctx},
                                       {"ak", ak}});
            return std::vector<SvCommand>{};
        };
        h.withdraw = [this] (const std::string& ikey)
        {
            withdrawals.push_back(ikey);
            return std::vector<SvCommand>{};
        };
        h.active_mission = [this] () { return active; };
        h.approval_pending = [this] (const std::string&)
        {
            return approval_pending;
        };
        h.self_party = [this] () { return self_party; };
        h.flight_capable = [] () { return true; };
        h.sector_done = [this] (const std::string&, int)
        {
            return sector_done_result;
        };
        alloc.bind(h);
    }

    static Json spec (const double window_s = 2.0)
    {
        return Json{{"policy", "partition"}, {"split", "strips"},
                    {"region", "${op.area}"}, {"max_n", 3},
                    {"bid_window_s", window_s}};
    }
    static Json triggerEvent ()
    {
        return Json{{"id", "e1"}, {"n", "sdr.signal"},
                    {"p", Json{{"tid", "t1"}}}, {"src", "gcs"}};
    }

    bool journaled (const std::string& prefix) const
    {
        for (const std::string& j : journals)
            if (j.rfind(prefix, 0) == 0) return true;
        return false;
    }
    int publishedCount (const std::string& name) const
    {
        int n = 0;
        for (const Json& e : published) if (e["n"] == name) ++n;
        return n;
    }
};

/// a foreign assign body assigning `party` sector 0 (and nobody else)
Json assignFor (const std::string& aid, const std::string& party,
                const int prec)
{
    return Json{{"aid", aid}, {"prec", prec}, {"coord", "x"},
                {"bidset", Json::array({party})},
                {"bidset_hash", "hhhhhhhhhhhhhhhh"},
                {"region", Json::array()},
                {"sectors", Json::array({
                    Json{{"index", 0},
                         {"poly", Json::array(
                             {Json::array({10.0, 10.0}),
                              Json::array({10.005, 10.0}),
                              Json::array({10.005, 10.005}),
                              Json::array({10.0, 10.005})})},
                         {"party", party},
                         {"layer", 0}, {"layer_alt", 40.0}}})}};
}

/// run the assignment against whatever bids are visible to `h` by
/// reaching the fallback deadline (self always bids first at t0)
void smTestBidAssignClaim ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);
    CHECK_TRUE(h.publishedCount("sys.alloc.bid") == 1);
    CHECK_TRUE(h.journaled("ALLOC_BID a1 search"));

    // the vehicle coordinator: self is the only (lowest) bidder - at
    // window+1 s it publishes prec:1 and claims its own assignment
    h.alloc.onTick(1000 + 2000 + 1000, cmds);
    CHECK_TRUE(h.publishedCount("sys.alloc.assign") == 1);
    Json asg;
    for (const Json& e : h.published)
        if (e["n"] == "sys.alloc.assign") asg = e["p"];
    CHECK_TRUE(asg["prec"] == 1);
    CHECK_TRUE(asg["coord"] == "u1");
    CHECK_TRUE(h.publishedCount("sys.alloc.claim") == 1);
    CHECK_TRUE(h.activations.size() == 1);
    CHECK_TRUE(h.activations[0]["mid"] == "search");
    CHECK_TRUE(h.activations[0]["alloc"]["index"] == 0);
    CHECK_TRUE(h.activations[0]["alloc"]["layer_alt"] == 40.0);
    CHECK_TRUE(h.journaled("ALLOC_ASSIGN a1 prec 1"));
    CHECK_TRUE(h.journaled("CLAIM a1 index 0"));
    CHECK_TRUE(h.journaled("CLAIM_LOST") == false);

    // the mission starts - the tick flips CLAIMED -> ACTIVE
    h.active = "search|e1";
    h.alloc.onTick(5000, cmds);
    const auto& st = h.alloc.states().at("a1");
    CHECK_TRUE(st.phase == alloc::SvAllocPhase::ACTIVE);
}

void smTestForeignAssignAndNotSelected ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);

    // an assign that does not select us ends the instance
    Json other = assignFor("a1", "u9", 2);
    h.alloc.onEnvelope("sys.alloc.assign", other, 1200, cmds);
    CHECK_TRUE(h.journaled("ALLOC_NOT_SELECTED a1"));
    CHECK_TRUE(h.publishedCount("sys.alloc.claim") == 0);
    CHECK_TRUE(h.activations.empty());

    // ...and no coordinator publish or fallback afterwards
    h.alloc.onTick(1000 + 2000 + 7000, cmds);
    CHECK_TRUE(h.publishedCount("sys.alloc.assign") == 0);
}

void smTestClaimConflict ()
{
    AllocHarness h;
    h.self_party = "u2";            // u1 outranks us on a conflict
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);
    Json mine = assignFor("a1", "u2", 2);
    h.alloc.onEnvelope("sys.alloc.assign", mine, 1200, cmds);
    CHECK_TRUE(h.publishedCount("sys.alloc.claim") == 1);

    // a claim for our sector from a HIGHER party id - we hold
    Json c1 = Json{{"aid", "a1"}, {"index", 0}, {"party", "u3"},
                   {"bidset_hash", "hhhhhhhhhhhhhhhh"}};
    h.alloc.onEnvelope("sys.alloc.claim", c1, 1300, cmds);
    CHECK_TRUE(h.withdrawals.empty());
    CHECK_TRUE(h.publishedCount("sys.alloc.release") == 0);

    // a claim for our sector from a LOWER party id - we lose: release
    // published, the sector mission withdrawn through its end_state
    h.active = "search|e1";
    Json c2 = Json{{"aid", "a1"}, {"index", 0}, {"party", "u1"},
                   {"bidset_hash", "hhhhhhhhhhhhhhhh"}};
    h.alloc.onEnvelope("sys.alloc.claim", c2, 1400, cmds);
    CHECK_TRUE(h.journaled("CLAIM_LOST a1 index 0 to u1"));
    CHECK_TRUE(h.publishedCount("sys.alloc.release") == 1);
    CHECK_TRUE(h.withdrawals.size() == 1);
    CHECK_TRUE(h.withdrawals[0] == "search|e1");
    CHECK_TRUE(h.alloc.states().at("a1").phase ==
               alloc::SvAllocPhase::DONE);
}

void smTestReplacement ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);
    Json a_prec1 = assignFor("a1", "u1", 1);
    h.alloc.onEnvelope("sys.alloc.assign", a_prec1, 1200, cmds);
    CHECK_TRUE(h.activations.size() == 1);

    // a higher-prec assign inside 3 s replaces it (release + re-claim)
    Json a_prec2 = assignFor("a1", "u1", 2);
    h.alloc.onEnvelope("sys.alloc.assign", a_prec2, 2000, cmds);
    CHECK_TRUE(h.journaled("ALLOC_REPLACED a1"));
    CHECK_TRUE(h.publishedCount("sys.alloc.release") == 1);
    CHECK_TRUE(h.activations.size() == 2);
    if (h.activations.size() != 2)
        for (const std::string& j : h.journals)
            std::cerr << "  journal: " << j << std::endl;

    // another higher prec AFTER the 3 s window is ignored
    Json a_prec3 = assignFor("a1", "u1", 3);
    h.alloc.onEnvelope("sys.alloc.assign", a_prec3, 1200 + 3500, cmds);
    CHECK_TRUE(h.activations.size() == 2);
    CHECK_TRUE(h.publishedCount("sys.alloc.claim") == 2);
}

void smTestOrphanEnvelope ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    // a bid and the assign arrive before our own begin - the envelopes
    // buffer per aid and replay when the state is created
    Json bid = Json{{"aid", "a9"}, {"party", "u7"},
                    {"pos", Json::array({10.0, 10.0})},
                    {"bat", 50}, {"cur_prio", 0}, {"idle", true}, {"t", 0}};
    h.alloc.onEnvelope("sys.alloc.bid", bid, 900, cmds);
    Json a = assignFor("a9", "u1", 2);
    h.alloc.onEnvelope("sys.alloc.assign", a, 950, cmds);
    CHECK_TRUE(h.activations.empty());          // nothing yet

    h.alloc.onBegin("a9", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);
    CHECK_TRUE(h.alloc.states().at("a9").bids.count("u7") == 1);
    CHECK_TRUE(h.publishedCount("sys.alloc.claim") == 1);
    CHECK_TRUE(h.activations.size() == 1);
}

void smTestFallback ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);
    // a lower-party bidder exists - we never take the coordinator shot
    Json bid = Json{{"aid", "a1"}, {"party", "a0"},
                    {"pos", Json::array({10.0, 10.0})},
                    {"bat", 50}, {"cur_prio", 0}, {"idle", true}, {"t", 0}};
    h.alloc.onEnvelope("sys.alloc.bid", bid, 1100, cmds);
    h.alloc.onTick(1000 + 2000 + 1000, cmds);
    CHECK_TRUE(h.publishedCount("sys.alloc.assign") == 0);

    // still silent at window+6 s - the deterministic fallback assigns
    h.alloc.onTick(1000 + 2000 + 6000, cmds);
    CHECK_TRUE(h.journaled("ALLOC_FALLBACK a1"));
    CHECK_TRUE(h.publishedCount("sys.alloc.assign") == 0); // local only
    // the assign itself is pinned by the vectors; what matters is the
    // fallback ran it and the instance accepted it (claimed or not ours)
    CHECK_TRUE(h.journaled("ALLOC_ASSIGN a1"));
    CHECK_TRUE(h.alloc.states().at("a1").phase != alloc::SvAllocPhase::BIDDING);
}

/// equal-prec assigns from two vehicle coordinators: the larger bid set
/// wins inside the window, then the lower hash; a smaller one is ignored
void smTestEqualPrecConverges ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);
    Json small = assignFor("a1", "u1", 1);
    h.alloc.onEnvelope("sys.alloc.assign", small, 1200, cmds);
    CHECK_TRUE(h.activations.size() == 1);

    Json big = assignFor("a1", "u1", 1);
    big["bidset"] = Json::array({"u1", "u2"});
    h.alloc.onEnvelope("sys.alloc.assign", big, 1500, cmds);
    CHECK_TRUE(h.journaled("ALLOC_REPLACED a1"));
    CHECK_TRUE(h.activations.size() == 2);

    // a smaller set (or an identical re-delivery) never replaces it back
    h.alloc.onEnvelope("sys.alloc.assign", small, 1600, cmds);
    h.alloc.onEnvelope("sys.alloc.assign", big, 1700, cmds);
    CHECK_TRUE(h.activations.size() == 2);
}

/// a claim from a higher id must not overwrite a lower id's held claim
void smTestClaimKeepsLowerParty ()
{
    AllocHarness h;
    h.self_party = "u5";
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);
    Json c_low = Json{{"aid", "a1"}, {"index", 0}, {"party", "u2"}};
    Json c_high = Json{{"aid", "a1"}, {"index", 0}, {"party", "u9"}};
    h.alloc.onEnvelope("sys.alloc.claim", c_low, 1100, cmds);
    h.alloc.onEnvelope("sys.alloc.claim", c_high, 1200, cmds);
    CHECK_TRUE(h.alloc.states().at("a1").claims.at(0)["party"] == "u2");
    // our assign for that index now loses to the held lower-id claim
    Json mine = assignFor("a1", "u5", 2);
    h.alloc.onEnvelope("sys.alloc.assign", mine, 1300, cmds);
    CHECK_TRUE(h.publishedCount("sys.alloc.claim") == 0);
    CHECK_TRUE(h.journaled("CLAIM_LOST a1"));
}

/// first bid wins: a re-sent bid never changes the stored bid
void smTestFirstBidWins ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);
    Json b1 = Json{{"aid", "a1"}, {"party", "u7"}, {"bat", 50}, {"idle", true}};
    Json b2 = Json{{"aid", "a1"}, {"party", "u7"}, {"bat", 99}, {"idle", true}};
    h.alloc.onEnvelope("sys.alloc.bid", b1, 1100, cmds);
    h.alloc.onEnvelope("sys.alloc.bid", b2, 1200, cmds);
    CHECK_TRUE(h.alloc.states().at("a1").bids.at("u7")["bat"] == 50);
}

/// a pending operator approval pauses the activation retry budget; a real
/// stall releases the claimed sector
void smTestApprovalPausesStall ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);
    Json mine = assignFor("a1", "u1", 2);
    h.alloc.onEnvelope("sys.alloc.assign", mine, 1200, cmds);
    CHECK_TRUE(h.alloc.states().at("a1").phase == alloc::SvAllocPhase::CLAIMED);

    h.approval_pending = true;           // 200 s of waiting for a human
    for (uint64_t t = 2000; t < 200000; t += 1000) h.alloc.onTick(t, cmds);
    CHECK_TRUE(h.alloc.states().at("a1").phase == alloc::SvAllocPhase::CLAIMED);
    CHECK_TRUE(h.publishedCount("sys.alloc.release") == 0);

    h.approval_pending = false;          // decided/denied: budget runs
    for (uint64_t t = 200000; t < 260000; t += 1000) h.alloc.onTick(t, cmds);
    CHECK_TRUE(h.alloc.states().at("a1").phase == alloc::SvAllocPhase::DONE);
    CHECK_TRUE(h.alloc.states().at("a1").outcome == "stalled");
    CHECK_TRUE(h.publishedCount("sys.alloc.release") == 1);
}

/// P6-07: the operator {a:"release"} on the sector owner - the real
/// sys.alloc.release (reason "operator", done from the takeover
/// snapshot), the sector mission withdrawn, the state parked
/// DONE/"released" so nothing retries or re-releases it
void smTestOperatorRelease ()
{
    AllocHarness h;
    h.sector_done_result = Json{{"done", Json::array({1, 2})},
                                {"total", 4}};
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);
    h.alloc.onEnvelope("sys.alloc.assign", assignFor("a1", "u1", 2),
                       1200, cmds);
    CHECK_TRUE(h.alloc.states().at("a1").phase == alloc::SvAllocPhase::CLAIMED);

    // not ours: an unknown aid or a foreign sector index refuses,
    // nothing leaves the bus
    CHECK_TRUE(h.alloc.releaseSector("ghost", 0, 1300, cmds) == false);
    CHECK_TRUE(h.alloc.releaseSector("a1", 7, 1300, cmds) == false);
    CHECK_TRUE(h.publishedCount("sys.alloc.release") == 0);

    // the owner release: envelope + withdrawal + DONE/"released"
    h.active = "search|e1";
    CHECK_TRUE(h.alloc.releaseSector("a1", 0, 1400, cmds) == true);
    CHECK_TRUE(h.journaled("RELEASE a1 index 0 by operator"));
    CHECK_TRUE(h.publishedCount("sys.alloc.release") == 1);
    for (const Json& e : h.published)
        if (e["n"] == "sys.alloc.release")
        {
            CHECK_TRUE(e["p"]["aid"] == "a1");
            CHECK_TRUE(e["p"]["index"] == 0);
            CHECK_TRUE(e["p"]["party"] == "u1");
            CHECK_TRUE(e["p"]["reason"] == "operator");
            CHECK_TRUE(e["p"]["done"] == Json::array({1, 2}));
        }
    CHECK_TRUE(h.withdrawals.size() == 1);
    CHECK_TRUE(h.withdrawals[0] == "search|e1");
    const auto& st = h.alloc.states().at("a1");
    CHECK_TRUE(st.phase == alloc::SvAllocPhase::DONE);
    CHECK_TRUE(st.outcome == "released");
    CHECK_TRUE(st.claimed == false);

    // DONE stops the retry/stall machinery - a long tick range emits
    // no second release and re-activates nothing
    for (uint64_t t = 2000; t < 260000; t += 1000) h.alloc.onTick(t, cmds);
    CHECK_TRUE(h.publishedCount("sys.alloc.release") == 1);
    CHECK_TRUE(h.activations.size() == 1);

    // the same input again is a no-op refusal
    CHECK_TRUE(h.alloc.releaseSector("a1", 0, 300000, cmds) == false);
    CHECK_TRUE(h.publishedCount("sys.alloc.release") == 1);
}

/// GL-0029: expect_bidders defers the coordinator publish until the bid
/// set is complete or bid_cap_s expires - a bid landing after window+1 s
/// but before the cap joins the assignment instead of arriving too late
void smTestExpectedBiddersWait ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    Json spec = AllocHarness::spec(2.0);          // window 2 s
    spec["expect_bidders"] = 2;
    spec["bid_cap_s"]      = 20;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    spec, 0, true, 1000, cmds);

    // window+1 s with only the own bid: no publish yet, and the deferral
    // is journaled so a partial convergence is diagnosable
    h.alloc.onTick(1000 + 2000 + 1000, cmds);
    CHECK_TRUE(h.publishedCount("sys.alloc.assign") == 0);
    CHECK_TRUE(h.journaled("ALLOC_WAIT a1 bids 1/2"));

    // nor does the deterministic fallback fire while the set is incomplete
    h.alloc.onTick(1000 + 2000 + 6000, cmds);
    CHECK_TRUE(h.journaled("ALLOC_FALLBACK") == false);
    CHECK_TRUE(h.publishedCount("sys.alloc.assign") == 0);

    // the late bid arrives after the window but before the cap: the next
    // tick collapses the deadline and the assign covers the full set
    Json bid = Json{{"aid", "a1"}, {"party", "u2"},
                    {"pos", Json::array({10.0, 10.0})},
                    {"bat", 50}, {"cur_prio", 0}, {"idle", true}, {"t", 0}};
    h.alloc.onEnvelope("sys.alloc.bid", bid, 10000, cmds);
    h.alloc.onTick(10500, cmds);
    CHECK_TRUE(h.publishedCount("sys.alloc.assign") == 1);
    Json asg;
    for (const Json& e : h.published)
        if (e["n"] == "sys.alloc.assign") asg = e["p"];
    CHECK_TRUE(asg["bidset"].size() == 2);
    CHECK_TRUE(asg["sectors"].size() == 2);
    CHECK_TRUE(h.activations.size() == 1);
    CHECK_TRUE(h.activations[0]["alloc"]["n"] == 2);
    CHECK_TRUE(h.journaled("CLAIM a1 index 0 of 2"));
}

/// the deferral is bounded: a bidder that never arrives lets the
/// coordinator publish over the partial set at bid_cap_s + 1 s
void smTestExpectedBiddersCap ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    Json spec = AllocHarness::spec(2.0);
    spec["expect_bidders"] = 2;
    spec["bid_cap_s"]      = 20;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    spec, 0, true, 1000, cmds);

    h.alloc.onTick(1000 + 2000 + 6000, cmds);      // past window+6: nothing
    CHECK_TRUE(h.publishedCount("sys.alloc.assign") == 0);
    CHECK_TRUE(h.journaled("ALLOC_FALLBACK") == false);

    h.alloc.onTick(1000 + 20000 + 999, cmds);      // still inside the cap
    CHECK_TRUE(h.publishedCount("sys.alloc.assign") == 0);

    h.alloc.onTick(1000 + 20000 + 1000, cmds);     // cap + 1 s: publish
    CHECK_TRUE(h.publishedCount("sys.alloc.assign") == 1);
    Json asg;
    for (const Json& e : h.published)
        if (e["n"] == "sys.alloc.assign") asg = e["p"];
    CHECK_TRUE(asg["bidset"].size() == 1);
    CHECK_TRUE(h.journaled("CLAIM a1 index 0 of 1"));
}

/// the non-coordinator fallback also waits for the cap while its own bid
/// set is incomplete - it must not decide over a partial set first
void smTestFallbackWaitsForCap ()
{
    AllocHarness h;
    h.self_party = "u2";                    // u1 outranks: no coord shot
    std::vector<SvCommand> cmds;
    Json spec = AllocHarness::spec(2.0);
    spec["expect_bidders"] = 3;
    spec["bid_cap_s"]      = 20;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    spec, 0, true, 1000, cmds);
    Json bid = Json{{"aid", "a1"}, {"party", "u1"},
                    {"pos", Json::array({10.0, 10.0})},
                    {"bat", 50}, {"cur_prio", 0}, {"idle", true}, {"t", 0}};
    h.alloc.onEnvelope("sys.alloc.bid", bid, 1100, cmds);

    // window+6 s with 2/3 bids: the fallback defers instead of assigning
    h.alloc.onTick(1000 + 2000 + 6000, cmds);
    CHECK_TRUE(h.journaled("ALLOC_FALLBACK") == false);
    CHECK_TRUE(h.alloc.states().at("a1").phase ==
               alloc::SvAllocPhase::BIDDING);

    // past cap+6 s it decides locally over the partial set
    h.alloc.onTick(1000 + 20000 + 6000, cmds);
    CHECK_TRUE(h.journaled("ALLOC_FALLBACK a1"));
    CHECK_TRUE(h.journaled("ALLOC_ASSIGN a1"));
    CHECK_TRUE(h.alloc.states().at("a1").phase != alloc::SvAllocPhase::BIDDING);
}

// D7 (MP-0434): a table full of DONE states sheds them for a fresh
// begin - 40 sequential allocations all begin and finish; the cap only
// refuses when every state is live
void smTestDoneStatesShedAtCap ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    for (int i = 0; i < 40; ++i)
    {
        const std::string aid = "a" + std::to_string(i);
        h.alloc.onBegin(aid, "search", AllocHarness::triggerEvent(),
                        AllocHarness::spec(), 0, true, 1000 + i, cmds);
        // a dropped begin never bids - the count proves each one ran
        CHECK_TRUE(h.publishedCount("sys.alloc.bid") == i + 1);
        // a foreign assign that does not select us ends the instance
        h.alloc.onEnvelope("sys.alloc.assign", assignFor(aid, "u9", 1),
                           1100 + i, cmds);
        const auto it = h.alloc.states().find(aid);
        CHECK_TRUE(it != h.alloc.states().end());
        if (it != h.alloc.states().end())
            CHECK_TRUE(it->second.phase == alloc::SvAllocPhase::DONE);
    }
    CHECK_TRUE(h.journaled("ALLOC_ERR") == false);
    CHECK_TRUE(h.alloc.states().size() <= 32);
    // live states are never shed: fill the table with unfinished begins
    // and the next one still refuses at the cap
    AllocHarness h2;
    for (int i = 0; i < 40; ++i)
    {
        const std::string aid = "b" + std::to_string(i);
        h2.alloc.onBegin(aid, "search", AllocHarness::triggerEvent(),
                         AllocHarness::spec(), 0, true, 2000 + i, cmds);
    }
    CHECK_TRUE(h2.publishedCount("sys.alloc.bid") == 32);
    CHECK_TRUE(h2.journaled("ALLOC_ERR"));
}

// MP-0440 (D13): the alloc table survives a de_comm restart - a claimed
// sector, an active sector and a terminal row all restore verbatim
void smTestPersistRoundTrip ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    // a1: claimed sector (assigned, claim seen, activation pending)
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 1000, cmds);
    h.alloc.onEnvelope("sys.alloc.assign", assignFor("a1", "u1", 1),
                       2000, cmds);
    h.alloc.onEnvelope("sys.alloc.claim",
                       Json{{"aid", "a1"}, {"index", 0}, {"party", "u1"},
                            {"bidset_hash", "hhhhhhhhhhhhhhhh"}},
                       2500, cmds);
    // a2: a row still in its bid window
    h.alloc.onBegin("a2", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 3000, cmds);
    CHECK_TRUE(h.alloc.states().size() == 2);

    // the restart: serialize at mono t=4000, restore into a fresh table
    const Json saved = h.alloc.stateJson(4000);
    CHECK_TRUE(saved.is_array() && saved.size() == 2);
    alloc::CSvAlloc back;
    back.restoreState(saved, 4000);

    CHECK_TRUE(back.states().size() == 2);
    const alloc::SvAllocState& a1 = back.states().at("a1");
    const alloc::SvAllocState& a2 = back.states().at("a2");
    const alloc::SvAllocState& o1 = h.alloc.states().at("a1");
    const alloc::SvAllocState& o2 = h.alloc.states().at("a2");
    CHECK_TRUE(a1.phase == o1.phase);
    CHECK_TRUE(a1.my_sector == o1.my_sector && a1.claimed == o1.claimed);
    CHECK_TRUE(a1.assign_seen && a1.assign == o1.assign);
    CHECK_TRUE(a1.instance_key == o1.instance_key);
    CHECK_TRUE(a1.event == o1.event && a1.spec == o1.spec);
    CHECK_TRUE(a1.begin_ms == o1.begin_ms &&
               a1.assign_accept_ms == o1.assign_accept_ms);
    CHECK_TRUE(a1.claims == o1.claims);
    CHECK_TRUE(a2.phase == o2.phase &&
               a2.phase == alloc::SvAllocPhase::BIDDING);
    CHECK_TRUE(a2.begin_ms == o2.begin_ms && a2.bids == o2.bids);

    // a restore at a later boot clock re-bases the stamps, not the ages:
    // serializing again at the same clock yields the same ages
    const Json saved2 = back.stateJson(4000);
    CHECK_TRUE(saved2 == saved);

    // fail-closed: malformed rows are dropped, a bad phase kills its row
    alloc::CSvAlloc bad;
    bad.restoreState(Json::array({
        Json{{"aid", "x"}, {"ph", "bogus"}},
        "not-an-object",
        Json{{"ph", "done"}}}),               // no aid - skipped
        5000);
    CHECK_TRUE(bad.states().empty());
}

// DE-0195: the reboot downtime counts toward every restored stamp - a
// bid window that lapsed while down is in the past at boot, not given
// the downtime extra
void smTestPersistDowntime ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 3000, cmds);
    // begin at mono 3000, serialized at 4000 -> b_age = 1000
    const Json saved = h.alloc.stateJson(4000);

    // 46 s of downtime: the stamp is 47 s old at the restore - the bid
    // window (seconds) is far in the past
    alloc::CSvAlloc back;
    back.restoreState(saved, 50000, 46000);
    const alloc::SvAllocState& r = back.states().at("a1");
    CHECK_TRUE(r.begin_ms == 3000);                 // 50000 - (1000 + 46000)

    // DE-0205: a wall-clock jump gives a huge raw down_ms. The
    // supervisor clamps it through restoreDowntimeMs
    // (sv_restore_downtime.hpp). The capped value keeps the stamp sane
    {
        alloc::CSvAlloc cj;
        const int64_t now_s = 40000LL * 24 * 3600;
        const uint64_t capped = (uint64_t) restoreDowntimeMs(now_s, now_s - 40LL * 24 * 3600);   // 40 days down
        CHECK_TRUE(capped == (uint64_t) SV_RESTORE_DOWNTIME_CAP_MS);
        cj.restoreState(saved, 1000000, capped);
        CHECK_TRUE(cj.states().at("a1").begin_ms == 1000000 - (1000 + capped));
    }

    // without the downtime the same file restores the stamp at 49000 -
    // the deadline sits ahead and the row gets the downtime extra
    alloc::CSvAlloc back2;
    back2.restoreState(saved, 50000);
    CHECK_TRUE(back2.states().at("a1").begin_ms == 49000);
}

// D7 (MP-0434): a run start resets the table - reset() empties live
// and terminal states alike
void smTestResetEmptiesTable ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 3000, cmds);
    h.alloc.onEnvelope("sys.alloc.assign", assignFor("a1", "u9", 1),
                       3100, cmds);
    h.alloc.onBegin("a2", "search", AllocHarness::triggerEvent(),
                    AllocHarness::spec(), 0, true, 3200, cmds);
    CHECK_TRUE(h.alloc.states().size() == 2);
    h.alloc.reset();
    CHECK_TRUE(h.alloc.states().empty());
}

// DE-0003: allocate.region/clip accept an inline [[lat,lng],...]
// polygon - the same assignment the '${op.area}' expression produces
void smTestInlinePolygonRegion ()
{
    AllocHarness h;
    std::vector<SvCommand> cmds;
    Json spec = AllocHarness::spec();
    spec["region"] = Json::array(
        {Json::array({10.0, 10.0}), Json::array({10.01, 10.0}),
         Json::array({10.01, 10.01}), Json::array({10.0, 10.01})});
    spec["clip"] = Json::array(
        {Json::array({10.0, 10.0}), Json::array({10.01, 10.0}),
         Json::array({10.01, 10.01}), Json::array({10.0, 10.01})});
    h.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                    spec, 0, true, 1000, cmds);
    h.alloc.onTick(1000 + 2000 + 1000, cmds);
    CHECK_TRUE(h.publishedCount("sys.alloc.assign") == 1);
    CHECK_TRUE(h.journaled("ALLOC_ASSIGN a1 prec 1"));

    // a non-polygon inline region errors exactly like a bad expression
    AllocHarness h2;
    std::vector<SvCommand> cmds2;
    Json bad = AllocHarness::spec();
    bad["region"] = Json::array(
        {Json::array({10.0}), Json::array({10.01, 10.0}),
         Json::array({10.01, 10.01})});
    h2.alloc.onBegin("a1", "search", AllocHarness::triggerEvent(),
                     bad, 0, true, 1000, cmds2);
    h2.alloc.onTick(1000 + 2000 + 1000, cmds2);
    CHECK_TRUE(h2.publishedCount("sys.alloc.assign") == 0);
    CHECK_TRUE(h2.journaled("ALLOC_ERR"));
}

int smMain ()
{
    const int before = g_failures;
    smTestBidAssignClaim();
    smTestDoneStatesShedAtCap();
    smTestResetEmptiesTable();
    smTestPersistRoundTrip();
    smTestPersistDowntime();
    smTestForeignAssignAndNotSelected();
    smTestClaimConflict();
    smTestReplacement();
    smTestOrphanEnvelope();
    smTestFallback();
    smTestEqualPrecConverges();
    smTestClaimKeepsLowerParty();
    smTestFirstBidWins();
    smTestApprovalPausesStall();
    smTestOperatorRelease();
    smTestExpectedBiddersWait();
    smTestExpectedBiddersCap();
    smTestFallbackWaitsForCap();
    smTestInlinePolygonRegion();
    std::cout << (g_failures == before ? "PASS" : "FAIL")
              << " alloc state machine" << std::endl;
    return g_failures == before ? 0 : 1;
}

} // anonymous namespace


int main (int argc, char** argv)
{
    const int v = vectorsMain(argc, argv);
    const int s = smMain();
    return v == 0 && s == 0 ? 0 : 1;
}
