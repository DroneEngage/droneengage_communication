/**
 * @file test_takeover.cpp
 * @brief standalone conformance test for TASK-P4B-06 sector progress +
 *  takeover (de::mission_supervisor::alloc + CSvTakeover):
 *
 *    pure rules   - lane-tag parsing, the progress merge (latest wins),
 *                   candidate ranking (distance, 0.01 m, party ties),
 *                   rank timing (5 s per rank step), claim precedence
 *                   ('remaining' beats plain; lower party id inside a
 *                   kind), release authorization (owner | GCS)
 *    the machine  - an orphan on owner-LOST is claimed by rank 1 and
 *                   adopted with skip_lanes = done; a rank-r candidate
 *                   waits; a seen claim cancels the wait; two orphans
 *                   activate one-at-a-time; a candidate that goes LOST
 *                   drops out of the rank; our own sector stands down
 *                   on a winning 'remaining' claim (SECTOR_TAKEN_OVER /
 *                   CLAIM_LOST) and on a P2-11 restore; lane progress
 *                   emits throttled with a complete:true final; a
 *                   non-completion end publishes sys.alloc.release.
 *
 * Build & run:  make -C src/test takeover   &&   ./src/test/test_takeover
 */
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/alloc/alloc_progress.hpp"
#include "../de_mission_supervisor/alloc/sv_takeover.hpp"

using Json = nlohmann::json;
using namespace de::mission_supervisor;

static int g_failures = 0;

#define CHECK_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "CHECK FAILED: " << #condition \
                      << " at line " << __LINE__ << std::endl; \
            ++g_failures; \
        } \
    } while(0)


/* ================================================================== *
 *  pure helpers                                                       *
 * ================================================================== */

void pureTestLaneTags ()
{
    CHECK_TRUE(alloc::svAllocLaneIdFromTag("lane3_a") == 3);
    CHECK_TRUE(alloc::svAllocLaneIdFromTag("lane12_b") == 12);
    CHECK_TRUE(alloc::svAllocLaneEnd("lane3_a") == 'a');
    CHECK_TRUE(alloc::svAllocLaneEnd("lane12_b") == 'b');
    CHECK_TRUE(alloc::svAllocLaneIdFromTag("transit") == -1);
    CHECK_TRUE(alloc::svAllocLaneIdFromTag("lane3") == -1);
    CHECK_TRUE(alloc::svAllocLaneIdFromTag("lane3_c") == -1);
    CHECK_TRUE(alloc::svAllocLaneIdFromTag("lane_a") == -1);
    CHECK_TRUE(alloc::svAllocLaneEnd("transit") == '\0');
}

void pureTestProgressMerge ()
{
    Json table = Json::object();
    // first write: unsorted ids normalize
    CHECK_TRUE(alloc::svAllocProgressMerge(table,
        Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
             {"done", Json::array({2, 0})}, {"total", 4}, {"t", 100}}));
    const Json* rec = alloc::svAllocProgressGet(table, "a1", 0);
    CHECK_TRUE(rec != nullptr);
    CHECK_TRUE((*rec)["done"] == Json::array({0, 2}));
    CHECK_TRUE((*rec)["total"] == 4);

    // an older t is stale - the latest message wins
    CHECK_TRUE(!alloc::svAllocProgressMerge(table,
        Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
             {"done", Json::array({3})}, {"total", 4}, {"t", 50}}));
    CHECK_TRUE((*alloc::svAllocProgressGet(table, "a1", 0))["done"] ==
               Json::array({0, 2}));

    // a newer t replaces - including the complete flag
    CHECK_TRUE(alloc::svAllocProgressMerge(table,
        Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
             {"done", Json::array({0, 2, 3})}, {"total", 4}, {"t", 200},
             {"complete", true}}));
    rec = alloc::svAllocProgressGet(table, "a1", 0);
    CHECK_TRUE((*rec)["done"] == Json::array({0, 2, 3}));
    CHECK_TRUE((*rec)["complete"] == true);

    // a second sector keys independently; an unknown key is null
    CHECK_TRUE(alloc::svAllocProgressMerge(table,
        Json{{"aid", "a1"}, {"index", 1}, {"party", "u9"},
             {"done", Json::array({1})}, {"total", 2}, {"t", 10}}));
    CHECK_TRUE(alloc::svAllocProgressGet(table, "a1", 7) == nullptr);
    CHECK_TRUE(alloc::svAllocProgressGet(table, "a9", 0) == nullptr);

    // malformed payloads merge nothing
    const size_t before = table.size();
    CHECK_TRUE(!alloc::svAllocProgressMerge(table, Json{{"aid", ""}}));
    CHECK_TRUE(table.size() == before);
}

void pureTestRanking ()
{
    // lane around [10.000,10.000] - u3 sits ~110 m east of its 'a' end
    // (0.001 deg lng ~= 111 m), u1 far north, u2 south
    const Json first_lane = {{"a", Json::array({10.0, 10.0})},
                             {"b", Json::array({10.0, 10.001})}};
    const Json cands = Json::array({
        Json{{"party", "u1"}, {"pos", Json::array({10.005, 10.0})},
             {"idle", true}, {"pass", true}},
        Json{{"party", "u2"}, {"pos", Json::array({9.995, 10.0})},
             {"idle", true}, {"pass", true}},
        Json{{"party", "u3"}, {"pos", Json::array({10.0, 10.002})},
             {"idle", true}, {"pass", true}},
        Json{{"party", "u4"}, {"pos", Json::array({10.0, 10.0})},
             {"idle", false}, {"pass", true}},
        Json{{"party", "u5"}, {"pos", Json::array({10.0, 10.0})},
             {"idle", true}, {"pass", false}},
    });
    const std::vector<std::string> order =
        alloc::svAllocRankCandidates(cands, first_lane);
    // u3 nearest the 'b' end (~111 m), u1/u2 ~556 m away - and the
    // non-idle / precheck-failed are struck entirely
    CHECK_TRUE(order.size() == 3);
    CHECK_TRUE(order[0] == "u3");
    // u1 vs u2: equal distances (same |dlat|) -> party id breaks the tie
    CHECK_TRUE(order[1] == "u1");
    CHECK_TRUE(order[2] == "u2");

    // unknown geometry: distance 0 for everyone -> pure party order
    const std::vector<std::string> flat =
        alloc::svAllocRankCandidates(cands, Json(nullptr));
    CHECK_TRUE(flat == std::vector<std::string>({"u1", "u2", "u3"}));
}

void pureTestTiming ()
{
    CHECK_TRUE(alloc::svAllocTakeoverDelayMs(1) == 0);
    CHECK_TRUE(alloc::svAllocTakeoverDelayMs(2) == 5000);
    CHECK_TRUE(alloc::svAllocTakeoverDelayMs(3) == 10000);
    CHECK_TRUE(alloc::svAllocTakeoverDelayMs(0) == -1);
    CHECK_TRUE(alloc::svAllocTakeoverDelayMs(-4) == -1);
}

void pureTestClaimPrecedence ()
{
    const Json plain_u2 = Json{{"party", "u2"}, {"part", "origin"}};
    const Json plain_u5 = Json{{"party", "u5"}, {"part", "join"}};
    const Json tko_u2   = Json{{"party", "u2"}, {"part", "remaining"}};
    const Json tko_u5   = Json{{"party", "u5"}, {"part", "remaining"}};

    // a takeover claim always supersedes a plain one; never the reverse
    CHECK_TRUE(alloc::svAllocClaimWins(tko_u5, &plain_u2));
    CHECK_TRUE(!alloc::svAllocClaimWins(plain_u2, &tko_u5));
    // inside a kind: the lower party id wins (the P4B-05 rule)
    CHECK_TRUE(alloc::svAllocClaimWins(tko_u2, &tko_u5));
    CHECK_TRUE(!alloc::svAllocClaimWins(tko_u5, &tko_u2));
    CHECK_TRUE(alloc::svAllocClaimWins(plain_u2, &plain_u5));
    CHECK_TRUE(!alloc::svAllocClaimWins(plain_u5, &plain_u2));
    // no current record: any well-formed claim takes it
    CHECK_TRUE(alloc::svAllocClaimWins(plain_u5, nullptr));
    // a same-party resend never displaces
    CHECK_TRUE(!alloc::svAllocClaimWins(tko_u5, &tko_u5));
}

void pureTestReleaseAccept ()
{
    const Json rel = Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"}};
    CHECK_TRUE(alloc::svAllocReleaseAccept(rel, "u5", false));
    CHECK_TRUE(!alloc::svAllocReleaseAccept(rel, "u9", false));
    CHECK_TRUE(alloc::svAllocReleaseAccept(rel, "u9", true));   // GCS path
    CHECK_TRUE(!alloc::svAllocReleaseAccept(
        Json{{"aid", "a1"}, {"index", 0}}, "u5", false));
}


/* ---- P4B-12: the merge is clock-correct and unions across parties -- */

void pureTestProgressMergeCrossParty ()
{
    Json table = Json::object();
    CHECK_TRUE(alloc::svAllocProgressMerge(table,
        Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
             {"done", Json::array({0})}, {"total", 2}, {"t", 900000}}));
    // a different party's clock is never compared (CLOCK T1): a report
    // with a smaller `t` from another party still merges, done unions
    CHECK_TRUE(alloc::svAllocProgressMerge(table,
        Json{{"aid", "a1"}, {"index", 0}, {"party", "u9"},
             {"done", Json::array({1})}, {"total", 2}, {"t", 100}}));
    const Json* rec = alloc::svAllocProgressGet(table, "a1", 0);
    CHECK_TRUE((*rec)["done"] == Json::array({0, 1}));
    // party and t carry the latest ACCEPTED payload
    CHECK_TRUE((*rec)["party"] == "u9");
    CHECK_TRUE((*rec)["t"] == 100);
    // ...and that party's own older resend is still stale
    CHECK_TRUE(!alloc::svAllocProgressMerge(table,
        Json{{"aid", "a1"}, {"index", 0}, {"party", "u9"},
             {"done", Json::array()}, {"total", 2}, {"t", 50}}));
    CHECK_TRUE((*alloc::svAllocProgressGet(table, "a1", 0))["done"] ==
               Json::array({0, 1}));
}

void pureTestProgressMergeUnion ()
{
    Json table = Json::object();
    CHECK_TRUE(alloc::svAllocProgressMerge(table,
        Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
             {"done", Json::array({0, 1})}, {"total", 3}, {"t", 100}}));
    // same party, newer t, SMALLER done: the union keeps lane 1 - a
    // lane once reported done stays done
    CHECK_TRUE(alloc::svAllocProgressMerge(table,
        Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
             {"done", Json::array({0})}, {"total", 3}, {"t", 200}}));
    const Json* rec = alloc::svAllocProgressGet(table, "a1", 0);
    CHECK_TRUE((*rec)["done"] == Json::array({0, 1}));
    CHECK_TRUE((*rec)["t"] == 200);   // newest accepted payload wins t

    // complete only ever sets; total keeps the max
    CHECK_TRUE(alloc::svAllocProgressMerge(table,
        Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
             {"done", Json::array({0, 1, 2})}, {"total", 3}, {"t", 300},
             {"complete", true}}));
    CHECK_TRUE((*alloc::svAllocProgressGet(table, "a1", 0))["complete"] ==
               true);

    // a record restored from an older run file - no `src` map - merges
    Json old = Json::object();
    old["a1"]["0"] = Json{{"party", "u5"}, {"done", Json::array({0})},
                          {"total", 2}, {"t", 100}, {"complete", false}};
    CHECK_TRUE(alloc::svAllocProgressMerge(old,
        Json{{"aid", "a1"}, {"index", 0}, {"party", "u9"},
             {"done", Json::array({1})}, {"total", 2}, {"t", 10}}));
    CHECK_TRUE((*alloc::svAllocProgressGet(old, "a1", 0))["done"] ==
               Json::array({0, 1}));
}

void pureTestTakeoverMoot ()
{
    const Json seg = Json::array({0, 1, 2});
    // an empty segment never moots - nothing was adopted
    CHECK_TRUE(!alloc::svAllocTakeoverMoot(Json::array(),
        Json::array(), Json::array({0, 1, 2})));
    // coverage split across our own lanes and the merged report
    CHECK_TRUE(alloc::svAllocTakeoverMoot(seg,
        Json::array({0}), Json::array({1, 2})));
    // one lane still missing
    CHECK_TRUE(!alloc::svAllocTakeoverMoot(seg,
        Json::array({0}), Json::array({1})));
    // the report alone covers it
    CHECK_TRUE(alloc::svAllocTakeoverMoot(seg,
        Json::array(), Json::array({0, 1, 2})));
}


/* ================================================================== *
 *  CSvTakeover harness                                                *
 * ================================================================== */
namespace
{

struct TkoHarness
{
    CSvTakeover tko;
    std::string self = "u1";
    Json posture;                                  // set per scenario
    Json fleet = Json::array();
    std::map<std::string, alloc::SvAllocState> states;
    std::map<std::string, Json> templates;         // aid -> template_info
    std::map<std::string, Json> lanes;             // aid -> sector_lanes
    std::map<std::string, int> lane_counts;        // ikey -> lane count
    std::map<int, std::string> steps;              // seq -> row step
    bool expr_ok = true;
    bool online = true;
    std::vector<SvTkoCommand> cmds;                // drained, in order

    TkoHarness ()
    {
        SvTakeoverHooks h;
        h.self_party = [this] () { return self; };
        h.flight_capable = [] () { return true; };
        h.self_online = [this] () { return online; };
        h.posture = [this] () { return posture; };
        h.fleet = [this] () { return fleet; };
        h.alloc_states = [this] ()
            -> const std::map<std::string, alloc::SvAllocState>&
        { return states; };
        h.template_info = [this] (const std::string& aid) -> Json
        {
            const auto it = templates.find(aid);
            return it == templates.end() ? Json(nullptr) : it->second;
        };
        h.sector_lanes = [this] (const std::string& aid, const int) -> Json
        {
            const auto it = lanes.find(aid);
            return it == lanes.end() ? Json::array() : it->second;
        };
        h.lane_count = [this] (const std::string& ikey) -> int
        {
            const auto it = lane_counts.find(ikey);
            return it == lane_counts.end() ? -1 : it->second;
        };
        h.row_step = [this] (const int seq) -> std::string
        {
            const auto it = steps.find(seq);
            return it == steps.end() ? "" : it->second;
        };
        h.expr_check = [this] (const Json&) { return expr_ok; };
        h.active_mission = [this] ()
        { return posture.value("active", ""); };
        h.publish = [] (const std::string&, const Json&) {};
        tko.bind(h);
        posture = {
            {"pos",     Json::array({10.0, 10.0})},
            {"role",    "searcher"},
            {"engine",  "RUNNING"},
            {"mission", "NONE"},
            {"active",  ""},
            {"pause",   ""},
            {"stack",   Json::array()},
        };
    }

    void drain ()
    {
        std::vector<SvTkoCommand> v = tko.takeCommands();
        cmds.insert(cmds.end(), v.begin(), v.end());
    }
    void tick (const uint64_t now) { tko.onTick(now); drain(); }

    int cmdCount (const std::string& type) const
    {
        int n = 0;
        for (const SvTkoCommand& c : cmds) if (c.type == type) ++n;
        return n;
    }
    int publishCount (const std::string& name) const
    {
        int n = 0;
        for (const SvTkoCommand& c : cmds)
            if (c.type == "publish" && c.name == name) ++n;
        return n;
    }
    const SvTkoCommand* lastPublish (const std::string& name) const
    {
        for (auto it = cmds.rbegin(); it != cmds.rend(); ++it)
            if (it->type == "publish" && it->name == name) return &*it;
        return nullptr;
    }
    bool journaled (const std::string& prefix) const
    {
        for (const SvTkoCommand& c : cmds)
            if (c.type == "journal" && c.payload.is_string() &&
                (c.name + " " + c.payload.get<std::string>())
                    .rfind(prefix, 0) == 0)
                return true;
        return false;
    }
};

/// an alloc state holding a claim by `owner` on a1:index - the shape
/// CSvAlloc::acceptAssign leaves behind (assign + claims + my sector
/// when `owner` is self)
alloc::SvAllocState claimedState (const std::string& aid,
                                   const std::string& mission,
                                   const std::string& owner,
                                   const int index,
                                   const std::string& ikey = "")
{
    alloc::SvAllocState st;
    st.aid = aid;
    st.mission_id = mission;
    st.assign_seen = true;
    st.assign = {
        {"prec", 1}, {"coord", owner},
        {"sectors", Json::array({
            Json{{"index", index},
                 {"poly", Json::array({Json::array({10.0, 10.0}),
                                       Json::array({10.01, 10.0}),
                                       Json::array({10.01, 10.01}),
                                       Json::array({10.0, 10.01})})},
                 {"party", owner}, {"layer", 0}, {"layer_alt", 40.0}}})}};
    st.claims[index] = {{"party", owner}, {"part", "origin"}};
    if (!ikey.empty())
    {
        st.instance_key = ikey;
        st.claimed = true;
        st.my_sector = index;
        st.phase = alloc::SvAllocPhase::ACTIVE;
    }
    return st;
}

/// a lawnmower-ish template for the orphan tests
Json tkoTemplate ()
{
    return {{"id", "search"}, {"role", "searcher"},
            {"precheck", Json::array()},
            {"gen_type", "lawnmower"}, {"gen_params", Json::object()},
            {"alloc", Json::object()}, {"end_state", "hold"}};
}

/// two fake lanes around [10,10] - ids 0 and 1
Json twoLanes ()
{
    return Json::array({
        Json{{"id", 0}, {"a", Json::array({10.0, 10.0})},
             {"b", Json::array({10.0, 10.001})}},
        Json{{"id", 1}, {"a", Json::array({10.001, 10.0})},
             {"b", Json::array({10.001, 10.001})}},
    });
}

/// feed an orphan pair: claim by owner + progress done [0] + LOST
void makeOrphan (TkoHarness& h, const std::string& aid, const int index,
                 const std::string& owner, const Json& done,
                 const uint64_t now)
{
    h.tko.noteClaim(Json{{"aid", aid}, {"index", index}, {"party", owner},
                         {"part", "origin"}}, owner);
    h.tko.noteProgress(Json{{"aid", aid}, {"index", index}, {"party", owner},
                            {"done", done}, {"total", 2}, {"t", now - 10}},
                       owner);
    h.tko.onPeerLost(owner, now);
    h.drain();
}


/* ---- orphan detection + rank-1 takeover --------------------------- */

void smTestLostOrphansAndRank1TakesOver ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);

    makeOrphan(h, "a1", 0, "u5", Json::array({0}), 1000);
    CHECK_TRUE(h.journaled("ORPHAN a1:0 owner u5 lost, done 1"));

    h.tick(1000);       // rank 1 -> delay 0 -> claim + adopt, same tick
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 1);
    const SvTkoCommand* claim = h.lastPublish("sys.alloc.claim");
    CHECK_TRUE((*claim).payload["part"] == "remaining");
    CHECK_TRUE((*claim).payload["skip"] == Json::array({0}));
    CHECK_TRUE(h.cmdCount("activate") == 1);
    bool saw_activate = false;
    for (const SvTkoCommand& c : h.cmds)
        if (c.type == "activate")
        {
            saw_activate = true;
            CHECK_TRUE(c.name == "search");
            CHECK_TRUE(c.payload["skip_lanes"] == Json::array({0}));
            CHECK_TRUE(c.payload["layer_alt"] == 40.0);   // original alloc
        }
    CHECK_TRUE(saw_activate);
    CHECK_TRUE(h.journaled("TAKEOVER a1:0 lanes 1"));
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == false);
}

/* ---- P4A-11: no takeover after OP_END ---------------------------- */

void smTestNoTakeoverAfterOpEnd ()
{
    // the p4b10_b sweep case: an idle unit already on its op-end RTL
    // sees a peer release its sector with lanes left - it must stay home
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    h.posture["op_ended"] = true;

    makeOrphan(h, "a1", 0, "u5", Json::array({0}), 1000);
    h.tick(1000);
    h.tick(60000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 0);
    CHECK_TRUE(h.cmdCount("activate") == 0);
    CHECK_TRUE(!h.journaled("TAKEOVER"));
}

/* ---- a seen claim cancels the wait -------------------------------- */

void smTestForeignClaimCancelsTimer ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    // u2 idles closer to the first remaining lane - we rank second
    h.fleet = Json::array({
        Json{{"party", "u2"}, {"role", "searcher"}, {"act", "IDLE"},
             {"pos", Json::array({10.001, 10.0})}, {"stc", false},
             {"lost", false}},
    });

    makeOrphan(h, "a1", 0, "u5", Json::array({0}), 1000);
    h.tick(1000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 0);   // rank 2 waits

    // u2's takeover claim lands inside our 5 s window - we stand down
    h.tko.noteClaim(Json{{"aid", "a1"}, {"index", 0}, {"party", "u2"},
                         {"part", "remaining"}}, "u2");
    h.tick(6001);
    CHECK_TRUE(h.journaled("ORPHAN a1:0 adopted by u2"));
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 0);
    CHECK_TRUE(h.cmdCount("activate") == 0);
}

/* ---- rank-2 claims after 5 s -------------------------------------- */

void smTestRank2WaitsFiveSeconds ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    h.fleet = Json::array({
        Json{{"party", "u2"}, {"role", "searcher"}, {"act", "IDLE"},
             {"pos", Json::array({10.001, 10.0})}, {"stc", false},
             {"lost", false}},
    });

    makeOrphan(h, "a1", 0, "u5", Json::array({0}), 1000);
    h.tick(1000);
    h.tick(5999);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 0);
    // no claim seen within 5*(r-1) s - the rank-2 candidate claims
    h.tick(6000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 1);
    CHECK_TRUE(h.cmdCount("activate") == 1);
}

/* ---- a candidate lost while waiting drops out --------------------- */

void smTestCandidateLostWhileWaiting ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    h.fleet = Json::array({
        Json{{"party", "u2"}, {"role", "searcher"}, {"act", "IDLE"},
             {"pos", Json::array({10.001, 10.0})}, {"stc", false},
             {"lost", false}},
    });

    makeOrphan(h, "a1", 0, "u5", Json::array({0}), 1000);
    h.tick(2000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 0);   // rank 2 waits

    // u2 goes LOST mid-wait - the rank recomputes and we are rank 1,
    // whose delay is zero: claim immediately, no 5 s tail
    h.fleet[0]["lost"] = true;
    h.tick(2500);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 1);
    CHECK_TRUE(h.cmdCount("activate") == 1);
}

/* ---- two orphans, one candidate: claims both, adopts one at a time - */

void smTestTwoOrphansOneCandidate ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    // the same owner holds a second sector on a2
    h.templates["a2"] = tkoTemplate();
    h.lanes["a2"] = twoLanes();
    h.states["a2"] = claimedState("a2", "search", "u5", 0);

    makeOrphan(h, "a1", 0, "u5", Json::array({0}), 1000);
    makeOrphan(h, "a2", 0, "u5", Json::array({1}), 1000);

    h.tick(1000);
    // both orphans get 'remaining' claims at once; only one activates
    // while our mission slot is still free in this sweep
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 2);
    CHECK_TRUE(h.cmdCount("activate") == 1);

    // the first takeover mission is now ACTIVE - the second stays
    // claimed but pending (it never double-books the airframe)
    h.posture["mission"] = "ACTIVE";
    h.posture["active"] = "search|tko:a1:0:1";
    h.tick(2000);
    CHECK_TRUE(h.cmdCount("activate") == 1);

    // the first sector parks (end.hold -> mission NONE) - the second
    // adoption runs on the next sweep
    h.posture["mission"] = "NONE";
    h.posture["active"] = "";
    h.tick(3000);
    CHECK_TRUE(h.cmdCount("activate") == 2);
}

/* ---- the returning owner never resumes ---------------------------- */

void smTestOwnerComesBackAfterTakeover ()
{
    TkoHarness h;
    h.self = "u1";
    // OUR original sector: claimed, ACTIVE under "search|e1"
    h.states["a1"] = claimedState("a1", "search", "u1", 0, "search|e1");
    h.posture["mission"] = "ACTIVE";
    h.posture["active"] = "search|e1";
    h.tick(1000);                                   // registers our own row

    // a peer's takeover claim won while our link was down - we end the
    // sector mission through end_state and never resume it
    h.tko.noteClaim(Json{{"aid", "a1"}, {"index", 0}, {"party", "u9"},
                         {"part", "remaining"}}, "u9");
    h.drain();
    CHECK_TRUE(h.journaled("SECTOR_TAKEN_OVER a1:0 to u9"));
    CHECK_TRUE(h.cmdCount("withdraw") == 1);
    bool saw_withdraw = false;
    for (const SvTkoCommand& c : h.cmds)
        if (c.type == "withdraw")
        {
            saw_withdraw = true;
            CHECK_TRUE(c.instance_key == "search|e1");
        }
    CHECK_TRUE(saw_withdraw);
    // a taken-over sector is claimed, not free - no release goes out
    CHECK_TRUE(h.publishCount("sys.alloc.release") == 0);
}

void smTestRestoreDoesNotResumeTakenOver ()
{
    TkoHarness h;
    h.self = "u1";
    // the 'remaining' claim predates our reboot - recorded but harmless
    // while we hold no own-sector row
    h.tko.noteClaim(Json{{"aid", "a1"}, {"index", 0}, {"party", "u9"},
                         {"part", "remaining"}}, "u9");
    h.drain();
    CHECK_TRUE(h.cmdCount("withdraw") == 0);

    // the P2-11 restore feeds the persisted own-sector row - the same
    // claim check now stands us down
    h.tko.onSelfReturn(Json{
        {"own", Json{{"aid", "a1"}, {"index", 0},
                     {"instance_key", "search|e1"}, {"takeover", false},
                     {"inherited_done", Json::array()},
                     {"own_done", Json::array()}}},
        {"progress", Json::object()}}, 5000);
    h.drain();
    CHECK_TRUE(h.journaled("SECTOR_TAKEN_OVER a1:0 to u9"));
    CHECK_TRUE(h.cmdCount("withdraw") == 1);
}

/* ---- lane progress + the conservative release ---------------------- */

void smTestProgressEmitAndRelease ()
{
    TkoHarness h;
    h.self = "u1";
    h.states["a1"] = claimedState("a1", "search", "u1", 0, "search|e1");
    h.posture["mission"] = "ACTIVE";
    h.posture["active"] = "search|e1";
    h.lane_counts["search|e1"] = 2;
    h.steps[1] = "gen:lane0_a";
    h.steps[2] = "gen:transit";
    h.steps[3] = "gen:lane0_b";
    h.steps[4] = "gen:lane1_a";
    h.steps[5] = "gen:lane1_b";

    // endpoint 'a' alone is not done; a non-lane row is ignored; the
    // second endpoint completes the lane and emits at once
    h.tko.onReached(1, 1000);
    h.tko.onReached(2, 1000);
    h.drain();
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 0);
    // SG-05: a generated lane step names its alloc (<aid>:<index>) so the
    // run graph maps gen:* rows back to their generator
    CHECK_TRUE(h.journaled("GEN_STEP a1:0 gen:lane0_a"));
    CHECK_TRUE(!h.journaled("GEN_STEP a1:0 gen:transit"));
    h.tko.onReached(3, 1100);
    h.drain();
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 1);
    const SvTkoCommand* p = h.lastPublish("sys.alloc.progress");
    CHECK_TRUE((*p).payload["done"] == Json::array({0}));
    CHECK_TRUE((*p).payload["total"] == 2);
    CHECK_TRUE((*p).payload["party"] == "u1");
    CHECK_TRUE(!(*p).payload.contains("complete"));

    // lane 1 finishes inside the 10 s window - throttled; the next
    // sweep past the window emits the union
    h.tko.onReached(4, 1200);
    h.tko.onReached(5, 1300);
    h.drain();
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 1);
    h.tick(12000);
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 2);
    CHECK_TRUE((*h.lastPublish("sys.alloc.progress")).payload["done"] ==
               Json::array({0, 1}));

    // a handler rtl pauses the sector mission into contingency - the
    // conservative done list rides the release
    h.posture["mission"] = "CONTINGENCY";
    h.posture["pause"] = "handler:battery_low";
    h.tick(13000);
    const SvTkoCommand* rel = h.lastPublish("sys.alloc.release");
    CHECK_TRUE(rel != nullptr);
    CHECK_TRUE((*rel).payload["reason"] == "handler:battery_low");
    CHECK_TRUE((*rel).payload["done"] == Json::array({0, 1}));
    CHECK_TRUE((*rel).payload["party"] == "u1");
    CHECK_TRUE(h.journaled("RELEASE a1:0 (handler:battery_low) done 2"));
}

void smTestCompletionEmitsComplete ()
{
    TkoHarness h;
    h.self = "u1";
    h.states["a1"] = claimedState("a1", "search", "u1", 0, "search|e1");
    h.posture["mission"] = "ACTIVE";
    h.posture["active"] = "search|e1";
    h.lane_counts["search|e1"] = 1;
    h.steps[1] = "gen:lane0_a";
    h.steps[2] = "gen:lane0_b";

    h.tko.onReached(1, 1000);
    h.tko.onReached(2, 1100);
    h.drain();
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 1);

    // the sector mission reaches end.hold - the final state emits with
    // complete:true even inside the 10 s window
    h.posture["mission"] = "NONE";
    h.posture["active"] = "";
    h.states["a1"].phase = alloc::SvAllocPhase::DONE;
    h.states["a1"].outcome = "done";
    h.tick(2000);
    const SvTkoCommand* p = h.lastPublish("sys.alloc.progress");
    CHECK_TRUE(p != nullptr);
    CHECK_TRUE((*p).payload["complete"] == true);
    CHECK_TRUE((*p).payload["done"] == Json::array({0}));
    CHECK_TRUE(h.publishCount("sys.alloc.release") == 0);
    CHECK_TRUE(h.journaled("PROGRESS a1:0 complete 1/1"));
}

/* ---- a voluntary release orphans the same way ---------------------- */

void smTestReleaseOrphans ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    h.tko.noteClaim(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                         {"part", "origin"}}, "u5");
    h.tko.noteProgress(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                            {"done", Json::array({0})}, {"total", 2},
                            {"t", 900}}, "u5");

    // a release from a third party is ignored - only the owner (or the
    // GCS path) releases
    h.tko.noteRelease(Json{{"aid", "a1"}, {"index", 0}, {"party", "u9"},
                           {"done", Json::array()}, {"reason", "x"}},
                      "u9", false, 1000);
    h.drain();
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == false);

    // the owner's own release carries a done list that unions into the
    // orphan's coverage
    h.tko.noteRelease(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                           {"done", Json::array({0, 1})},
                           {"reason", "handler:battery_low"}},
                      "u5", false, 1000);
    h.drain();
    // ...except a fully-done sector has nothing left to take
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == false);

    // a partial release orphans and the takeover skips exactly done
    h.tko.noteProgress(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                            {"done", Json::array({0})}, {"total", 3},
                            {"t", 1100}}, "u5");
    h.lanes["a1"].push_back(Json{{"id", 2},
                                 {"a", Json::array({10.002, 10.0})},
                                 {"b", Json::array({10.002, 10.001})}});
    h.tko.noteRelease(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                           {"done", Json::array({0})},
                           {"reason", "handler:battery_low"}},
                      "u5", false, 1200);
    h.drain();
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == true);
    h.tick(1200);
    const SvTkoCommand* claim = h.lastPublish("sys.alloc.claim");
    CHECK_TRUE(claim != nullptr);
    // P4B-12 union semantics: the earlier done:[0,1] release stays
    // unioned - the newer done:[0] report does not retract it, so the
    // claim skips both lanes and only lane 2 remains
    CHECK_TRUE((*claim).payload["skip"] == Json::array({0, 1}));
}

/* ---- conflicting takeover claims: lower party id wins -------------- */

void smTestTakeoverClaimConflict ()
{
    TkoHarness h;
    h.self = "u5";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u7", 0);

    makeOrphan(h, "a1", 0, "u7", Json::array({0}), 1000);
    h.tick(1000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 1);
    CHECK_TRUE(h.cmdCount("activate") == 1);
    std::string ikey;
    for (const SvTkoCommand& c : h.cmds)
        if (c.type == "activate") ikey = c.instance_key;
    CHECK_TRUE(!ikey.empty());
    // the takeover mission is now ACTIVE under its instance key
    h.posture["mission"] = "ACTIVE";
    h.posture["active"] = ikey;
    h.tick(1500);

    // a 'remaining' claim from a HIGHER party - we hold the sector
    h.tko.noteClaim(Json{{"aid", "a1"}, {"index", 0}, {"party", "u9"},
                         {"part", "remaining"}}, "u9");
    h.drain();
    CHECK_TRUE(h.cmdCount("withdraw") == 0);

    // a 'remaining' claim from a LOWER party - we lose it
    h.tko.noteClaim(Json{{"aid", "a1"}, {"index", 0}, {"party", "u2"},
                         {"part", "remaining"}}, "u2");
    h.drain();
    CHECK_TRUE(h.journaled("CLAIM_LOST a1:0 to u2"));
    CHECK_TRUE(h.cmdCount("withdraw") == 1);
}

/* ---- a STALE owner never orphans ----------------------------------- */

void smTestNoOrphanWithoutLost ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    h.tko.noteClaim(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                         {"part", "origin"}}, "u5");
    // only the roster's LOST edge orphans - silence is not a signal
    h.tick(60000);
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == false);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 0);
}

/* ---- the owner is back before anyone claimed: orphan cleared ------ */

void smTestOwnerBackBeforeClaimClearsOrphan ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    // we are busy on our own sector - no claim while the owner is lost
    h.posture["mission"] = "ACTIVE";
    h.posture["active"] = "other|0";

    makeOrphan(h, "a1", 0, "u5", Json::array({0}), 1000);
    h.tick(1000);
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == true);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 0);

    // the owner (or our own link) comes back - it was never gone
    h.tko.onPeerBack("u5", 2000);
    h.drain();
    CHECK_TRUE(h.journaled("ORPHAN a1:0 owner u5 back - cleared"));
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == false);

    // once we are free nothing is claimed off the live owner
    h.posture["mission"] = "NONE";
    h.posture["active"] = "";
    h.tick(3000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 0);
    CHECK_TRUE(h.cmdCount("activate") == 0);
}

/* ---- an isolated vehicle neither orphans nor claims ---------------- */

void smTestIsolatedNeverOrphansOrClaims ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);

    // our own link is down: every peer goes LOST - our partition
    h.online = false;
    makeOrphan(h, "a1", 0, "u5", Json::array({0}), 1000);
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == false);
    h.tick(1000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 0);

    // an orphan seen while online is not claimed while we are cut off
    h.online = true;
    h.tko.onPeerLost("u5", 2000);
    h.drain();
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == true);
    h.online = false;
    h.tick(2000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 0);
    // back online: the claim goes out
    h.online = true;
    h.tick(3000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 1);
}

/* ---- P6-07: the operator release (1094 {a:"release"}) --------------- */

// by_gcs accepts the release without waiting for the owner's envelope -
// claim-table divergence never leaves a stale owner behind
void smTestGcsReleaseOrphans ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    h.tko.noteClaim(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                         {"part", "origin"}}, "u5");
    h.tko.noteProgress(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                            {"done", Json::array({0})}, {"total", 2},
                            {"t", 900}}, "u5");

    // the same input rejected without by_gcs when the party isn't the
    // recorded owner (u9), accepted by_gcs - like a GCS release would be
    h.tko.noteRelease(Json{{"aid", "a1"}, {"index", 0}, {"party", "u9"},
                           {"done", Json::array()}, {"reason", "operator"}},
                      "gcs", false, 950);
    h.drain();
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == false);

    h.tko.noteRelease(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                           {"done", Json::array({0})},
                           {"reason", "operator"}},
                      "gcs", true, 1000);
    h.drain();
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == true);
    CHECK_TRUE(h.journaled("RELEASE a1:0 by u5 (operator)"));

    // the takeover runs: rank 1 claims immediately, skipping the done lane
    h.tick(1000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 1);
    const SvTkoCommand* claim = h.lastPublish("sys.alloc.claim");
    CHECK_TRUE(claim != nullptr);
    CHECK_TRUE((*claim).payload["part"] == "remaining");
    CHECK_TRUE((*claim).payload["skip"] == Json::array({0}));
}

// the owner's own sector ended through CSvAlloc::releaseSector leaves a
// DONE/"released" state - endReason must classify it as already released
// (skip), or the tick would emit a SECOND sys.alloc.release
void smTestOperatorReleaseSkipsSecondEmit ()
{
    // released: skip - no second release, no complete emit
    {
        TkoHarness h;
        h.self = "u1";
        h.states["a1"] = claimedState("a1", "search", "u1", 0, "search|e1");
        h.posture["mission"] = "ACTIVE";
        h.posture["active"] = "search|e1";
        h.lane_counts["search|e1"] = 1;
        h.steps[1] = "gen:lane0_a";
        h.steps[2] = "gen:lane0_b";

        h.tko.onReached(1, 1000);
        h.tko.onReached(2, 1100);
        h.drain();
        CHECK_TRUE(h.publishCount("sys.alloc.progress") == 1);

        // the operator release already went out via CSvAlloc; the
        // sector mission is gone and the state parked DONE/"released"
        h.posture["mission"] = "NONE";
        h.posture["active"] = "";
        h.states["a1"].claimed = false;
        h.states["a1"].phase = alloc::SvAllocPhase::DONE;
        h.states["a1"].outcome = "released";
        h.tick(2000);
        CHECK_TRUE(h.publishCount("sys.alloc.release") == 0);
        CHECK_TRUE(h.publishCount("sys.alloc.progress") == 1);
    }

    // control: a plain terminal outcome still emits through this layer
    {
        TkoHarness h;
        h.self = "u1";
        h.states["a1"] = claimedState("a1", "search", "u1", 0, "search|e1");
        h.posture["mission"] = "ACTIVE";
        h.posture["active"] = "search|e1";
        h.tick(1000);

        h.posture["mission"] = "NONE";
        h.posture["active"] = "";
        h.states["a1"].claimed = false;
        h.states["a1"].phase = alloc::SvAllocPhase::DONE;
        h.states["a1"].outcome = "stalled";
        h.tick(2000);
        CHECK_TRUE(h.publishCount("sys.alloc.release") == 1);
        CHECK_TRUE(h.journaled("RELEASE a1:0 (stalled)"));
    }
}

/* ---- P4B-12: the adopter stands down when the deaf owner's report
 *      covers its whole remaining segment (TAKEOVER_MOOT) ------------ */

/// adopt a1:0 (two lanes, lane 0 done) from the lost owner u5; returns
/// the takeover mission's instance key in `ikey`
void adoptOneLane (TkoHarness& h, std::string& ikey)
{
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    makeOrphan(h, "a1", 0, "u5", Json::array({0}), 1000);
    h.tick(1000);
    for (const SvTkoCommand& c : h.cmds)
        if (c.type == "activate") ikey = c.instance_key;
    h.posture["mission"] = "ACTIVE";
    h.posture["active"] = ikey;
    h.lane_counts[ikey] = 1;
    h.tick(1500);
}

void smTestOwnerCompleteWhileDeafMootsAdopter ()
{
    TkoHarness h;
    h.self = "u1";
    std::string ikey;
    adoptOneLane(h, ikey);
    CHECK_TRUE(!ikey.empty());

    // u5 returns and reports the sector fully flown - our remaining
    // lane is already done, so our takeover is moot
    h.tko.noteProgress(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                            {"done", Json::array({0, 1})}, {"total", 2},
                            {"t", 900}, {"complete", true}}, "u5");
    h.drain();
    CHECK_TRUE(h.journaled("TAKEOVER_MOOT a1:0 by u5"));
    CHECK_TRUE(h.cmdCount("withdraw") == 1);
    bool saw_reason = false;
    for (const SvTkoCommand& c : h.cmds)
        if (c.type == "withdraw")
        {
            CHECK_TRUE(c.instance_key == ikey);
            CHECK_TRUE(c.name == "takeover moot");
            saw_reason = true;
        }
    CHECK_TRUE(saw_reason);
    // a forced complete final emit reports the union - never a release
    const SvTkoCommand* p = h.lastPublish("sys.alloc.progress");
    CHECK_TRUE(p != nullptr);
    CHECK_TRUE((*p).payload["complete"] == true);
    CHECK_TRUE((*p).payload["done"] == Json::array({0, 1}));
    CHECK_TRUE(h.publishCount("sys.alloc.release") == 0);
}

void smTestPartialReportKeepsFlying ()
{
    TkoHarness h;
    h.self = "u1";
    std::string ikey;
    adoptOneLane(h, ikey);

    // the owner's report does not cover our remaining lane - no moot,
    // no withdraw, no journal
    h.tko.noteProgress(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                            {"done", Json::array({0})}, {"total", 2},
                            {"t", 900}}, "u5");
    h.drain();
    CHECK_TRUE(h.cmdCount("withdraw") == 0);
    CHECK_TRUE(!h.journaled("TAKEOVER_MOOT"));
}

void smTestMootRefusedNonClaimant ()
{
    TkoHarness h;
    h.self = "u1";
    std::string ikey;
    adoptOneLane(h, ikey);

    // u9 never claimed this sector - a complete report from a
    // bystander cannot stand the adopter down
    h.tko.noteProgress(Json{{"aid", "a1"}, {"index", 0}, {"party", "u9"},
                            {"done", Json::array({0, 1})}, {"total", 2},
                            {"t", 900}, {"complete", true}}, "u9");
    h.drain();
    CHECK_TRUE(h.cmdCount("withdraw") == 0);
    CHECK_TRUE(!h.journaled("TAKEOVER_MOOT"));
}

void smTestMootRefusedSrcMismatch ()
{
    TkoHarness h;
    h.self = "u1";
    std::string ikey;
    adoptOneLane(h, ikey);

    // the server-stamped src differs from the payload's party - a
    // forged or relayed report never moots (TRANSPORT L2)
    h.tko.noteProgress(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                            {"done", Json::array({0, 1})}, {"total", 2},
                            {"t", 900}, {"complete", true}}, "u2");
    h.drain();
    CHECK_TRUE(h.cmdCount("withdraw") == 0);
    CHECK_TRUE(!h.journaled("TAKEOVER_MOOT"));
}

void smTestMootBeforeActivation ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.templates["a2"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.lanes["a2"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    h.states["a2"] = claimedState("a2", "search", "u5", 0);

    // two orphans in one sweep: a1 claims and adopts, a2 claims but
    // the one-adoption-per-sweep rule leaves it claimed, not activated
    makeOrphan(h, "a1", 0, "u5", Json::array({0}), 1000);
    makeOrphan(h, "a2", 0, "u5", Json::array({0}), 1000);
    h.tick(1000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 2);
    CHECK_TRUE(h.cmdCount("activate") == 1);

    // the owner's fresh report covers the lanes a2 claimed - drop the
    // claim, never instantiate
    h.tko.noteProgress(Json{{"aid", "a2"}, {"index", 0}, {"party", "u5"},
                            {"done", Json::array({0, 1})}, {"total", 2},
                            {"t", 900}, {"complete", true}}, "u5");
    h.drain();
    CHECK_TRUE(h.journaled("TAKEOVER_MOOT a2:0 by u5"));
    h.tick(2000);
    CHECK_TRUE(h.cmdCount("activate") == 1);
    CHECK_TRUE(h.cmdCount("withdraw") == 0);
}

void smTestAdoptZeroRemainingResolves ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.templates["a2"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.lanes["a2"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    h.states["a2"] = claimedState("a2", "search", "u5", 0);

    // a2 claims but cannot adopt this sweep; a non-claimant's report
    // covers the rest before it can - the adoption guard resolves it
    makeOrphan(h, "a1", 0, "u5", Json::array({0}), 1000);
    makeOrphan(h, "a2", 0, "u5", Json::array({0}), 1000);
    h.tick(1000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 2);
    CHECK_TRUE(h.cmdCount("activate") == 1);

    h.tko.noteProgress(Json{{"aid", "a2"}, {"index", 0}, {"party", "u9"},
                            {"done", Json::array({0, 1})}, {"total", 2},
                            {"t", 900}}, "u9");
    h.drain();

    h.tick(2000);
    CHECK_TRUE(h.journaled("ORPHAN a2:0 nothing left"));
    CHECK_TRUE(h.cmdCount("activate") == 1);
    CHECK_TRUE(!h.journaled("TAKEOVER a2:0"));
}

void smTestDigestOnSelfOnline ()
{
    TkoHarness h;
    h.self = "u1";
    h.states["a1"] = claimedState("a1", "search", "u1", 0, "search|e1");
    h.posture["mission"] = "ACTIVE";
    h.posture["active"] = "search|e1";
    h.lane_counts["search|e1"] = 1;
    h.steps[1] = "gen:lane0_a";
    h.steps[2] = "gen:lane0_b";
    h.tko.onReached(1, 1000);
    h.tko.onReached(2, 1100);
    h.drain();
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 1);

    // our link returns: the own row re-publishes a forced digest
    h.tko.onSelfOnline(1500);
    h.drain();
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 2);
    const SvTkoCommand* d = h.lastPublish("sys.alloc.progress");
    CHECK_TRUE((*d).payload["done"] == Json::array({0}));
    CHECK_TRUE(!(*d).payload.contains("complete"));   // not finished yet
    CHECK_TRUE(h.journaled("PROGRESS_DIGEST a1:0 done 1/1"));

    // the mission then completes; the row ends with complete:true
    h.posture["mission"] = "NONE";
    h.posture["active"] = "";
    h.states["a1"].phase = alloc::SvAllocPhase::DONE;
    h.states["a1"].outcome = "done";
    h.tick(2000);
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 3);
    CHECK_TRUE((*h.lastPublish("sys.alloc.progress")).payload["complete"] ==
               true);

    // a second offline→online edge digests again - the ended row
    // re-states complete:true
    h.tko.onSelfOnline(5000);
    h.drain();
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 4);
    CHECK_TRUE((*h.lastPublish("sys.alloc.progress")).payload["complete"] ==
               true);
}

void smTestDigestDoesNotResetThrottle ()
{
    TkoHarness h;
    h.self = "u1";
    h.states["a1"] = claimedState("a1", "search", "u1", 0, "search|e1");
    h.posture["mission"] = "ACTIVE";
    h.posture["active"] = "search|e1";
    h.lane_counts["search|e1"] = 2;
    h.steps[1] = "gen:lane0_a";
    h.steps[2] = "gen:lane0_b";
    h.steps[3] = "gen:lane1_a";
    h.steps[4] = "gen:lane1_b";

    h.tko.onReached(1, 1000);
    h.tko.onReached(2, 1100);
    h.drain();
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 1);   // emit at 1100

    // lane 1 completes inside the 10 s window - dirty but throttled
    h.tko.onReached(3, 1200);
    h.tko.onReached(4, 1300);
    h.drain();
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 1);

    // the digest is forced but must NOT reset the window: the pending
    // emit still lands on the original schedule (11100, not 11500)
    h.tko.onSelfOnline(1500);
    h.drain();
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 2);   // the digest
    CHECK_TRUE(h.journaled("PROGRESS_DIGEST a1:0 done 2/2"));

    h.tick(11101);
    CHECK_TRUE(h.publishCount("sys.alloc.progress") == 3);   // throttle kept
    CHECK_TRUE((*h.lastPublish("sys.alloc.progress")).payload["done"] ==
               Json::array({0, 1}));
}

void smTestRetakeoverAfterMootSeesUnion ()
{
    TkoHarness h;
    h.self = "u1";
    std::string ikey;
    adoptOneLane(h, ikey);
    h.steps[1] = "gen:lane1_a";
    h.steps[2] = "gen:lane1_b";
    h.tko.onReached(1, 1600);
    h.tko.onReached(2, 1700);
    h.drain();

    // the owner returns having finished lane 0 - the union (its lane 0
    // + our lane 1) covers our remaining segment -> moot. The report is
    // deliberately not complete: a complete record could never
    // re-orphan and the retakeover below needs one
    h.tko.noteProgress(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                            {"done", Json::array({0})}, {"total", 2},
                            {"t", 900}}, "u5");
    h.drain();
    CHECK_TRUE(h.journaled("TAKEOVER_MOOT a1:0 by u5"));
    CHECK_TRUE(h.cmdCount("withdraw") == 1);

    // the sector re-orphans with a NEW lane - the fresh claim skips
    // the union of our lanes and the owner's report
    h.lanes["a1"].push_back(Json{{"id", 2},
                                 {"a", Json::array({10.002, 10.0})},
                                 {"b", Json::array({10.002, 10.001})}});
    h.posture["mission"] = "NONE";
    h.posture["active"] = "";
    h.tko.onPeerLost("u5", 3000);
    h.drain();
    h.tick(3000);
    const SvTkoCommand* claim = h.lastPublish("sys.alloc.claim");
    CHECK_TRUE(claim != nullptr);
    CHECK_TRUE((*claim).payload["skip"] == Json::array({0, 1}));
}

} // anonymous namespace


/* ---- MP-0496: a 1094 rebind orphans the replaced party's sectors -- */

void smTestPartyReplacedOrphans ()
{
    TkoHarness h;
    h.self = "u1";
    h.templates["a1"] = tkoTemplate();
    h.lanes["a1"] = twoLanes();
    h.states["a1"] = claimedState("a1", "search", "u5", 0);
    // a second sector owned by a party the rebind does not touch
    h.states["a2"] = claimedState("a2", "search", "u6", 0);
    h.templates["a2"] = tkoTemplate();
    h.lanes["a2"] = twoLanes();

    h.tko.noteClaim(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                         {"part", "origin"}}, "u5");
    h.tko.noteProgress(Json{{"aid", "a1"}, {"index", 0}, {"party", "u5"},
                            {"done", Json::array({0})}, {"total", 2},
                            {"t", 990}}, "u5");
    h.tko.noteClaim(Json{{"aid", "a2"}, {"index", 0}, {"party", "u6"},
                         {"part", "origin"}}, "u6");
    h.drain();

    // our own link down: every peer reads LOST - that is isolation,
    // not a replacement, so nothing orphans yet
    h.online = false;
    h.tko.onPartyReplaced("u5", 1000);
    h.drain();
    CHECK_TRUE(!h.journaled("ORPHAN a1:0"));

    h.online = true;
    h.tko.onPartyReplaced("u5", 1000);
    h.drain();
    CHECK_TRUE(h.journaled("ORPHAN a1:0 owner u5 replaced, done 1"));
    CHECK_TRUE(!h.journaled("ORPHAN a2:0"));
    CHECK_TRUE(h.tko.orphanPending("a1", 0) == true);
    CHECK_TRUE(h.tko.orphanPending("a2", 0) == false);

    // a peer claims the remaining lanes at once - rank 1, no delay
    h.tick(1000);
    CHECK_TRUE(h.publishCount("sys.alloc.claim") == 1);
    const SvTkoCommand* claim = h.lastPublish("sys.alloc.claim");
    CHECK_TRUE((*claim).payload["aid"] == "a1");
    CHECK_TRUE((*claim).payload["part"] == "remaining");
    CHECK_TRUE((*claim).payload["skip"] == Json::array({0}));
    CHECK_TRUE(h.cmdCount("activate") == 1);
}


int main ()
{
    pureTestLaneTags();
    pureTestProgressMerge();
    pureTestRanking();
    pureTestTiming();
    pureTestClaimPrecedence();
    pureTestReleaseAccept();
    pureTestProgressMergeCrossParty();
    pureTestProgressMergeUnion();
    pureTestTakeoverMoot();

    smTestLostOrphansAndRank1TakesOver();
    smTestNoTakeoverAfterOpEnd();
    smTestForeignClaimCancelsTimer();
    smTestRank2WaitsFiveSeconds();
    smTestCandidateLostWhileWaiting();
    smTestTwoOrphansOneCandidate();
    smTestOwnerComesBackAfterTakeover();
    smTestRestoreDoesNotResumeTakenOver();
    smTestProgressEmitAndRelease();
    smTestCompletionEmitsComplete();
    smTestReleaseOrphans();
    smTestTakeoverClaimConflict();
    smTestNoOrphanWithoutLost();
    smTestOwnerBackBeforeClaimClearsOrphan();
    smTestIsolatedNeverOrphansOrClaims();
    smTestGcsReleaseOrphans();
    smTestOperatorReleaseSkipsSecondEmit();
    smTestOwnerCompleteWhileDeafMootsAdopter();
    smTestPartialReportKeepsFlying();
    smTestMootRefusedNonClaimant();
    smTestMootRefusedSrcMismatch();
    smTestMootBeforeActivation();
    smTestAdoptZeroRemainingResolves();
    smTestDigestOnSelfOnline();
    smTestDigestDoesNotResetThrottle();
    smTestRetakeoverAfterMootSeesUnion();
    smTestPartyReplacedOrphans();

    std::cout << (g_failures == 0 ? "PASS" : "FAIL")
              << " takeover" << std::endl;
    return g_failures == 0 ? 0 : 1;
}
