/**
 * @file test_ev_fleet.cpp
 * @brief standalone tests for the P4A-07 fleet clock (ev_clock) and the
 * fleet roster (ev_roster).
 *
 * Pure cores only - a manually advanced monotonic clock drives the
 * samples and the stale/lost thresholds; the same scenario vectors are
 * mirrored by the webclient's fleetClock.test.ts twin.
 *
 * Build & run:  make -C src/test ev-fleet   &&   ./src/test/test_ev_fleet
 */
#include <iostream>
#include <set>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/bus/ev_clock.hpp"
#include "../de_mission_supervisor/bus/ev_roster.hpp"
#include "../de_mission_supervisor/bus/ev_routing.hpp"
#include "../de_mission_supervisor/sv_roster_rate.hpp"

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


// ------------------------------------------------------------- clock

// connect push: coarse sync, tq 2, offset = ts - rx
static bool test_clock_connect_push ()
{
    CEvClock c;
    ASSERT_EQ(c.clockQuality(0), 0);
    c.onConnectPush(1000000, 1000);          // server says t=1e6 at rx 1000
    ASSERT_TRUE(c.synced());
    ASSERT_EQ(c.clockQuality(1000), 2);
    ASSERT_EQ(c.nowFleet(2000), 1000000 + 1000);
    ASSERT_EQ(c.errMs(1000), CEvClock::EV_CLOCK_COARSE_ERR_MS);
    return true;
}

// a 3-ping burst keeps the smallest round trip (bid groups them)
static bool test_clock_min_rtt_burst ()
{
    CEvClock c;
    c.onConnectPush(1000000, 1000);
    // burst 7: rtts 60, 20, 40 - the middle sample wins
    ASSERT_TRUE (c.onPong(2000, 2060, 1001030, 7));   // rtt 60, offset = 1e6+30-2060? ts-(tx+rtt/2)
    ASSERT_TRUE (c.onPong(2100, 2120, 1001020, 7));   // rtt 20 -> adopt
    ASSERT_FALSE(c.onPong(2200, 2240, 1001040, 7));   // rtt 40 - worse
    // adopted: offset = ts - (tx + rtt/2) = 1001020 - 2110 = 999 - wait compute:
    // 1001020 - (2100 + 10) = 998910
    ASSERT_EQ(c.offset(), 1001020 - (2100 + 10));
    ASSERT_EQ(c.errMs(2120), 10);
    return true;
}

// a lone ping (bid 0) is its own burst - every sample is a candidate
static bool test_clock_lone_pings ()
{
    CEvClock c;
    ASSERT_TRUE(c.onPong(100, 120, 5010, 0));         // rtt 20
    ASSERT_EQ(c.offset(), 5010 - 110);
    ASSERT_TRUE(c.onPong(200, 300, 5250, 0));         // rtt 100 (fresh sync: ref 20*4=80 < 100? gated!)
    return true;
}

// while freshly synced, a far-worse rtt is a spike and is rejected
static bool test_clock_spike_rejection ()
{
    CEvClock c;
    c.onConnectPush(1000000, 0);
    ASSERT_TRUE (c.onPong(1000, 1020, 1001010, 1));   // rtt 20 -> err 10
    ASSERT_FALSE(c.onPong(2000, 2500, 1002250, 2));   // rtt 500 spike
    ASSERT_EQ(c.errMs(2500), 10);                     // old sync kept
    ASSERT_EQ(c.offset(), 1001010 - 1010);
    return true;
}

// tq ladder: 2 within 10 min of the last sync, 1 (holdover) past it
static bool test_clock_tq_transitions ()
{
    CEvClock c;
    ASSERT_EQ(c.clockQuality(0), 0);
    c.onConnectPush(1000000, 0);
    ASSERT_EQ(c.clockQuality(0), 2);
    ASSERT_EQ(c.clockQuality(599999), 2);
    ASSERT_EQ(c.clockQuality(600001), 1);                       // holdover
    // in holdover a fresh sample re-syncs (no spike gate there)
    ASSERT_TRUE(c.onPong(700000, 700100, 2000000 + 100, 9));
    ASSERT_EQ(c.clockQuality(700100), 2);
    return true;
}

// err grows at 50 ppm while in holdover
static bool test_clock_holdover_drift ()
{
    CEvClock c;
    c.onConnectPush(1000000, 0);
    c.onPong(1000, 1020, 1001010, 1);                 // err 10
    ASSERT_EQ(c.errMs(1020), 10);
    // 200000 ms into holdover: +50 ppm = +10 ms
    const int64_t t = 1020 + 600001 + 200000;
    ASSERT_EQ(c.clockQuality(t), 1);
    ASSERT_EQ(c.errMs(t), 10 + (t - 1020) / 20000);   // 50ppm = 1/20000
    return true;
}

// a clock never synced reports tq 0 and callers write t=0
static bool test_clock_never_synced ()
{
    CEvClock c;
    ASSERT_EQ(c.clockQuality(12345), 0);
    ASSERT_FALSE(c.synced());
    return true;
}

// in-burst samples interleaved with a lone ping still pick the burst min
static bool test_clock_burst_interleave ()
{
    CEvClock c;
    c.onConnectPush(1000000, 0);
    c.onPong(1000, 1010, 1001005, 1);                 // ref rtt 10
    ASSERT_TRUE (c.onPong(2000, 2080, 1002040, 5));   // burst 5 rtt 80 - adopted? spike gate: 80 > max(40, 100+40)=140? no -> adopt, err 40
    ASSERT_TRUE (c.onPong(2100, 2110, 1002110, 0));   // lone rtt 10 -> adopt, err 5
    ASSERT_TRUE (c.onPong(2200, 2240, 1002220, 5));   // burst 5 rtt 40: burst best resets? m_clock_burst_id was 0 -> new bid -> candidate; rtt 40 vs ref 10: gate max(40,40+100)=140 -> adopt err 20
    ASSERT_EQ(c.errMs(2240), 20);
    return true;
}

// an absurd rtt is always rejected
static bool test_clock_sanity ()
{
    CEvClock c;
    ASSERT_FALSE(c.onPong(2000, 1000, 5000000, 0));   // negative rtt
    ASSERT_FALSE(c.onPong(0, 400000, 5000000, 0));    // rtt over the sane bound
    ASSERT_FALSE(c.synced());
    return true;
}


// R3: a path that got slower for a whole burst is the new normal - the
// next burst adopts it (no 10 min reject window, no tq flapping)
static bool test_clock_path_slows ()
{
    CEvClock c;
    c.onConnectPush(1000000, 0);
    ASSERT_TRUE (c.onPong(1000, 1020, 1001010, 1));   // burst 1: rtt 20
    ASSERT_FALSE(c.onPong(2000, 2400, 1002200, 2));   // burst 2: rtt 400 x3
    ASSERT_FALSE(c.onPong(2500, 2900, 1002700, 2));   //   all spikes vs 20
    ASSERT_FALSE(c.onPong(3000, 3410, 1003205, 2));
    ASSERT_TRUE (c.onPong(9000, 9400, 1009200, 3));   // burst 3: ref = 400
    ASSERT_EQ(c.errMs(9400), 200);
    ASSERT_EQ(c.clockQuality(9400), 2);
    return true;
}

// R7: a reconnect's coarse push does not override a fresh precise sync
static bool test_clock_push_keeps_fresh ()
{
    CEvClock c;
    c.onConnectPush(1000000, 0);
    ASSERT_TRUE(c.onPong(1000, 1020, 1001010, 1));    // err 10
    const int64_t off = c.offset();
    c.onConnectPush(5000000, 2000);                   // reconnect, coarse
    ASSERT_EQ(c.offset(), off);
    ASSERT_EQ(c.errMs(2000), 10);
    // in holdover the push is welcome again
    c.onConnectPush(5000000, 1020 + CEvClock::EV_CLOCK_FRESH_MS + 1);
    ASSERT_EQ(c.errMs(1020 + CEvClock::EV_CLOCK_FRESH_MS + 1),
              CEvClock::EV_CLOCK_COARSE_ERR_MS);
    return true;
}


// ------------------------------------------------------------- roster

static Json_de rosterMs (const std::string& src,
                         const std::string& run = "run-1",
                         const std::string& oh = "oh-1",
                         const std::string& role = "scout")
{
    return Json{{"v", 1}, {"op", "op1"}, {"oh", oh}, {"run", run},
                {"src", src}, {"role", role}, {"st", "RUNNING"},
                {"bat", 80}};
}

static bool hasTransition (const std::vector<EvRosterTransition>& ts,
                           const std::string& party,
                           const EvPeerState to)
{
    for (const auto& t : ts)
        if (t.party_id == party && t.to == to) return true;
    return false;
}

static bool test_roster_basic ()
{
    CEvRoster r;
    r.setScope("oh-1", "run-1", "me", false);
    r.setRates(1.0, 15000);
    auto t = r.note(rosterMs("u2"), "u2", 1000);
    ASSERT_TRUE(t.empty());                          // new peer: silent
    ASSERT_EQ(r.size(), 1u);
    ASSERT_EQ(r.state("u2"), EvPeerState::ALIVE);
    ASSERT_EQ(r.entry("u2")->value("bat", -1), 80);
    ASSERT_EQ(r.alive().size(), 1u);
    ASSERT_EQ(r.count("", EvPeerState::ALIVE), 1u);
    return true;
}

static bool test_roster_stale_lost_back ()
{
    CEvRoster r;
    r.setScope("oh-1", "run-1", "me", false);
    r.setRates(1.0, 15000);                          // stale at 3 s
    r.note(rosterMs("u2"), "u2", 0);

    ASSERT_TRUE(r.tick(2999).empty());
    auto t = r.tick(3000);                           // stale edge
    ASSERT_TRUE(hasTransition(t, "u2", EvPeerState::STALE));
    ASSERT_EQ(r.state("u2"), EvPeerState::STALE);
    ASSERT_TRUE(r.tick(4000).empty());               // no re-fire

    t = r.tick(15000);                               // lost edge
    ASSERT_TRUE(hasTransition(t, "u2", EvPeerState::LOST));
    ASSERT_TRUE(r.lost("u2"));
    ASSERT_EQ(r.alive().size(), 0u);                 // lost peers out
    ASSERT_EQ(r.count("", EvPeerState::LOST), 1u);
    ASSERT_TRUE(r.tick(16000).empty());              // no re-fire

    t = r.note(rosterMs("u2"), "u2", 20000);         // back
    ASSERT_TRUE(hasTransition(t, "u2", EvPeerState::ALIVE));
    ASSERT_EQ(t.back().from, EvPeerState::LOST);
    ASSERT_EQ(r.state("u2"), EvPeerState::ALIVE);
    ASSERT_FALSE(r.lost("u2"));
    return true;
}

static bool test_roster_filtering ()
{
    CEvRoster r;
    r.setScope("oh-1", "run-1", "me", false);
    r.note(rosterMs("u2", "run-2"), "u2", 0);        // wrong run
    ASSERT_EQ(r.size(), 0u);
    r.note(rosterMs("u2", "run-1", "oh-2"), "u2", 0);// wrong oh
    ASSERT_EQ(r.size(), 0u);
    r.note(rosterMs("me"), "me", 0);                 // own echo
    ASSERT_EQ(r.size(), 0u);
    r.note(rosterMs("u2"), "u3", 0);                 // sd mismatch
    ASSERT_EQ(r.size(), 0u);
    r.note(Json{{"v", 1}, {"oh", "oh-1"}, {"run", "run-1"}}, "", 0); // no src
    ASSERT_EQ(r.size(), 0u);
    r.note(Json{{"oh", "oh-1"}, {"run", "run-1"}, {"src", "u2"}}, "u2", 0); // no v
    ASSERT_EQ(r.size(), 0u);
    r.note(rosterMs("u2"), "u2", 0);                 // good
    ASSERT_EQ(r.size(), 1u);
    return true;
}

static bool test_roster_ready_any_run ()
{
    CEvRoster r;
    r.setScope("oh-1", "", "me", true);              // READY, no run yet
    r.note(rosterMs("u2", "run-a"), "u2", 0);        // any run accepted
    r.note(rosterMs("u3", "run-b"), "u3", 0);
    ASSERT_EQ(r.size(), 2u);
    // START flips us to run-1: the READY-window peers are KEPT (their
    // liveness carries across START) but are not alive in the run until
    // they report it; a foreign-run roster no longer refreshes them
    r.setScope("oh-1", "run-1", "me", false);
    ASSERT_EQ(r.size(), 2u);
    ASSERT_EQ(r.alive().size(), 0u);
    std::set<std::string> exp;
    r.expected("run-1", exp);
    ASSERT_EQ(exp.size(), 0u);
    r.note(rosterMs("u2", "run-a"), "u2", 1000);     // rejected: other run
    ASSERT_EQ(r.alive().size(), 0u);
    r.note(rosterMs("u2", "run-1"), "u2", 1000);     // u2 started too
    ASSERT_EQ(r.alive().size(), 1u);
    exp.clear();
    r.expected("run-1", exp);
    ASSERT_EQ(exp.count("u2"), 1u);
    return true;
}

// R4: lost is clamped past stale at slow roster rates
static bool test_roster_rate_clamp ()
{
    CEvRoster r;
    r.setRates(0.2, 15000);               // stale = 15 s
    ASSERT_EQ(r.lostMs(), 30000);
    CEvRoster q;
    q.setRates(1.0, 15000);               // stale = 3 s: 15 s stands
    ASSERT_EQ(q.lostMs(), 15000);
    return true;
}

// R6: a stale peer's next full roster reports the recovery
static bool test_roster_stale_recovery ()
{
    CEvRoster r;
    r.setRates(1.0, 15000);
    r.setScope("oh-1", "run-1", "me", false);
    r.note(rosterMs("u2"), "u2", 0);
    std::vector<EvRosterTransition> t = r.tick(3000);
    ASSERT_EQ(t.size(), 1u);
    ASSERT_TRUE(t[0].to == EvPeerState::STALE);
    t = r.note(rosterMs("u2"), "u2", 3500);
    ASSERT_EQ(t.size(), 1u);
    ASSERT_TRUE(t[0].from == EvPeerState::STALE);
    ASSERT_TRUE(t[0].to == EvPeerState::ALIVE);
    return true;
}

// a peer's advertised "hz" sets its thresholds: a 0.2 Hz sender is not
// stale at 3 s even when we roster at 1 Hz; default rate is 0.2 Hz
static bool test_roster_peer_hz ()
{
    CEvRoster r;
    r.setRates(1.0, 15000);
    r.setScope("oh-1", "run-1", "me", false);
    Json_de ms = rosterMs("u2");
    ms["hz"] = 0.2;
    r.note(ms, "u2", 0);
    ASSERT_TRUE(r.tick(14000).empty());               // 3/0.2 = 15 s
    std::vector<EvRosterTransition> t = r.tick(15000);
    ASSERT_EQ(t.size(), 1u);
    ASSERT_TRUE(t[0].to == EvPeerState::STALE);
    ASSERT_TRUE(r.tick(29000).empty());               // lost = 2 x 15 s
    t = r.tick(30000);
    ASSERT_EQ(t.size(), 1u);
    ASSERT_TRUE(t[0].to == EvPeerState::LOST);
    CEvRoster d;                                      // defaults
    ASSERT_EQ(d.lostMs(), 30000);
    return true;
}

// trimmed roster: the op hash travels as its 16-hex short form
static bool test_roster_short_oh ()
{
    const std::string full = "sha256:f67797dbedceeea4caeaf6de98bf1aa2bcb385019651da4da117936bed5221f0";
    ASSERT_TRUE(evOhShort(full) == "f67797dbedceeea4");
    ASSERT_TRUE(evOhMatches("f67797dbedceeea4", full));
    ASSERT_TRUE(evOhMatches(full, full));                 // older sender
    ASSERT_FALSE(evOhMatches("0000000000000000", full));
    ASSERT_FALSE(evOhMatches("", full));
    CEvRoster r;
    r.setRates(1.0, 15000);
    r.setScope(full, "run-1", "me", false);
    r.note(rosterMs("u2", "run-1", "f67797dbedceeea4"), "u2", 0);
    ASSERT_EQ(r.size(), 1u);
    r.note(rosterMs("u3", "run-1", "0123456789abcdef"), "u3", 0);
    ASSERT_EQ(r.size(), 1u);                             // other operation
    return true;
}

static bool test_roster_lost_across_start ()
{
    // R2: a peer that vanished just before START is still declared LOST
    // in the run (the table is not wiped by the run change)
    CEvRoster r;
    r.setRates(1.0, 15000);
    r.setScope("oh-1", "", "me", true);
    r.note(rosterMs("u2", "run-1"), "u2", 0);
    r.note(rosterMs("u3", "run-1"), "u3", 0);
    r.setScope("oh-1", "run-1", "me", false);       // START
    r.note(rosterMs("u2", "run-1"), "u2", 14000);   // u2 keeps talking
    std::vector<EvRosterTransition> tr = r.tick(15000);
    bool u3_lost = false;
    for (const auto& t : tr)
        if (t.party_id == "u3" && t.to == EvPeerState::LOST) u3_lost = true;
    ASSERT_TRUE(u3_lost);
    ASSERT_EQ(r.count("", EvPeerState::LOST), 1u);
    // another operation does wipe the table
    r.setScope("oh-2", "run-9", "me", false);
    ASSERT_EQ(r.size(), 0u);
    return true;
}

static bool test_roster_binding ()
{
    CEvRoster r;
    r.setScope("oh-1", "run-1", "me", false);
    r.setBinding({"u2", "u3"});
    r.note(rosterMs("u4"), "u4", 0);                 // outside the binding
    ASSERT_EQ(r.size(), 0u);
    r.note(rosterMs("u2"), "u2", 0);
    ASSERT_EQ(r.size(), 1u);
    // a new binding evicts unbound entries immediately
    r.setBinding({"u3"});
    ASSERT_EQ(r.size(), 0u);
    return true;
}

static bool test_roster_recipients_iface ()
{
    CEvRoster r;
    r.setScope("oh-1", "run-1", "me", false);
    r.setRates(1.0, 15000);
    r.note(rosterMs("u2"), "u2", 0);
    r.note(rosterMs("u3"), "u3", 0);
    r.note(rosterMs("u4", "run-2"), "u4", 0);        // wrong run - not stored

    std::set<std::string> exp;
    r.expected("run-1", exp);
    ASSERT_EQ(exp.size(), 2u);
    ASSERT_TRUE(exp.count("u2") && exp.count("u3"));

    r.tick(15000);                                   // both lost
    exp.clear();
    r.expected("run-1", exp);
    ASSERT_TRUE(exp.empty());                        // lost peers excluded
    ASSERT_TRUE(r.lost("u2"));
    return true;
}

// a stale (not yet lost) peer still counts as a recipient
static bool test_roster_stale_still_expected ()
{
    CEvRoster r;
    r.setScope("oh-1", "run-1", "me", false);
    r.setRates(1.0, 15000);
    r.note(rosterMs("u2"), "u2", 0);
    r.tick(5000);                                    // stale
    std::set<std::string> exp;
    r.expected("run-1", exp);
    ASSERT_EQ(exp.size(), 1u);
    ASSERT_FALSE(r.lost("u2"));
    return true;
}

// role queries
// a minimal beacon (no "st") keeps a stale peer stale - proof of life,
// not of an active sender - and still revives a lost one
static bool test_roster_beacon ()
{
    CEvRoster r;
    r.setScope("oh-1", "run-1", "me", false);
    r.setRates(1.0, 15000);                          // stale at 3 s
    const Json_de beacon = Json{{"v", 1}, {"op", "op1"}, {"oh", "oh-1"},
                                {"run", "run-1"}, {"src", "u2"},
                                {"role", "scout"}};

    r.note(rosterMs("u2"), "u2", 0);
    ASSERT_FALSE(r.tick(3000).empty());              // stale edge once
    ASSERT_TRUE(r.note(beacon, "u2", 6000).empty()); // beacon: stays stale
    ASSERT_EQ(r.state("u2"), EvPeerState::STALE);
    ASSERT_TRUE(r.tick(9000).empty());               // no stale re-fire
    ASSERT_TRUE(r.tick(20500).empty());              // beacons held rx: no lost

    ASSERT_FALSE(r.tick(21000).empty());             // 15 s after last beacon
    ASSERT_EQ(r.state("u2"), EvPeerState::LOST);
    auto t = r.note(beacon, "u2", 22000);            // beacon revives
    ASSERT_TRUE(hasTransition(t, "u2", EvPeerState::ALIVE));

    CEvRoster r2;                                    // first contact by beacon
    r2.setScope("oh-1", "run-1", "me", false);
    r2.setRates(1.0, 15000);
    ASSERT_TRUE(r2.note(beacon, "u2", 0).empty());
    ASSERT_EQ(r2.state("u2"), EvPeerState::STALE);
    return true;
}

static bool test_roster_roles ()
{
    CEvRoster r;
    r.setScope("oh-1", "run-1", "me", false);
    r.note(rosterMs("s1", "run-1", "oh-1", "searcher"), "s1", 0);
    r.note(rosterMs("s2", "run-1", "oh-1", "searcher"), "s2", 0);
    r.note(rosterMs("r1", "run-1", "oh-1", "relay"),   "r1", 0);
    ASSERT_EQ(r.alive("searcher").size(), 2u);
    ASSERT_EQ(r.count("relay", EvPeerState::ALIVE), 1u);
    ASSERT_EQ(r.count("searcher", EvPeerState::ALIVE), 2u);
    return true;
}


// ----------------------------------------------------- TASK-07.1 rate

// band selection: the per-level scale applies, the level clamps 0-3
static bool test_roster_effective_hz ()
{
    const std::array<double,4> scale = de::mission_supervisor::SV_ROSTER_CONGESTION_SCALE_DEFAULT;
    ASSERT_EQ(de::mission_supervisor::svRosterEffectiveHz(0.2, scale, 0), 0.2);
    ASSERT_EQ(de::mission_supervisor::svRosterEffectiveHz(0.2, scale, 1), 0.2);
    ASSERT_EQ(de::mission_supervisor::svRosterEffectiveHz(0.2, scale, 2), 0.1);
    ASSERT_EQ(de::mission_supervisor::svRosterEffectiveHz(0.2, scale, 3), 0.1);
    // out-of-range levels clamp
    ASSERT_EQ(de::mission_supervisor::svRosterEffectiveHz(0.2, scale, -1), 0.2);
    ASSERT_EQ(de::mission_supervisor::svRosterEffectiveHz(0.2, scale, 9), 0.1);
    // a configured base is scaled, not snapped to the default
    const std::array<double,4> half = {1.0, 1.0, 0.5, 0.25};
    ASSERT_EQ(de::mission_supervisor::svRosterEffectiveHz(1.0, half, 3), 0.25);
    // floor: the rate never drops below 0.05 Hz
    const std::array<double,4> tiny = {0.01, 0.01, 0.01, 0.01};
    ASSERT_EQ(de::mission_supervisor::svRosterEffectiveHz(0.2, tiny, 0),
              de::mission_supervisor::SV_ROSTER_HZ_MIN);
    // [1,1,1,1] disables the feature byte-identically
    const std::array<double,4> off = {1.0, 1.0, 1.0, 1.0};
    ASSERT_EQ(de::mission_supervisor::svRosterEffectiveHz(0.2, off, 3), 0.2);
    return true;
}

// config parse: 4 numbers in (0,1] or the default stands
static bool test_roster_congestion_scale_parse ()
{
    using de::mission_supervisor::svParseRosterCongestionScale;
    using de::mission_supervisor::SV_ROSTER_CONGESTION_SCALE_DEFAULT;
    std::array<double,4> out;
    // absent -> default, no error
    ASSERT_TRUE(svParseRosterCongestionScale(Json::object(), out));
    ASSERT_TRUE(out == SV_ROSTER_CONGESTION_SCALE_DEFAULT);
    // valid array kept
    ASSERT_TRUE(svParseRosterCongestionScale(
        Json{{"sv_roster_congestion_scale", {1.0, 0.75, 0.5, 0.25}}}, out));
    ASSERT_TRUE((out == std::array<double,4>{1.0, 0.75, 0.5, 0.25}));
    // wrong length / type / range -> false, default kept
    ASSERT_FALSE(svParseRosterCongestionScale(
        Json{{"sv_roster_congestion_scale", {1.0, 0.5}}}, out));
    ASSERT_TRUE(out == SV_ROSTER_CONGESTION_SCALE_DEFAULT);
    ASSERT_FALSE(svParseRosterCongestionScale(
        Json{{"sv_roster_congestion_scale", "fast"}}, out));
    ASSERT_FALSE(svParseRosterCongestionScale(
        Json{{"sv_roster_congestion_scale", {1.0, 0.0, 0.5, 0.5}}}, out));
    ASSERT_FALSE(svParseRosterCongestionScale(
        Json{{"sv_roster_congestion_scale", {1.0, 1.5, 0.5, 0.5}}}, out));
    return true;
}

// receiver side: a peer that goes 0.2 -> 0.1 Hz with an immediate
// roster is not marked stale over the following 25 s gap
static bool test_roster_rate_change ()
{
    CEvRoster r;
    r.setScope("oh-1", "run-1", "me", false);
    r.setRates(0.2, 15000);                  // own rate; lost = 30 s
    Json_de ms = rosterMs("u2");
    ms["hz"] = 0.2;
    r.note(ms, "u2", 0);                     // stale at 15 s
    ASSERT_TRUE(r.tick(14000).empty());

    ms["hz"] = 0.1;                          // congestion: rate halves,
    r.note(ms, "u2", 5000);                  // one roster goes out at once
    // new stale = 3/0.1 = 30 s from the last note: the next 25 s stay ALIVE
    ASSERT_TRUE(r.tick(5000 + 25000).empty());
    ASSERT_EQ(r.state("u2"), EvPeerState::ALIVE);
    std::vector<EvRosterTransition> t = r.tick(5000 + 30000);
    ASSERT_TRUE(hasTransition(t, "u2", EvPeerState::STALE));
    // lost = max(15 s, 2 x 30 s) = 60 s from the last note
    ASSERT_TRUE(r.tick(5000 + 59999).empty());
    t = r.tick(5000 + 60000);
    ASSERT_TRUE(hasTransition(t, "u2", EvPeerState::LOST));
    // back at full rate the thresholds tighten with the next roster
    ms["hz"] = 0.2;
    r.note(ms, "u2", 70000);
    ASSERT_EQ(r.state("u2"), EvPeerState::ALIVE);
    t = r.tick(70000 + 15000);
    ASSERT_TRUE(hasTransition(t, "u2", EvPeerState::STALE));
    return true;
}


// ------------------------------------------------------------- main

int main ()
{
    struct { const char* name; bool (*fn)(); } tests[] = {
        {"clock connect push",        test_clock_connect_push},
        {"clock min-rtt burst",       test_clock_min_rtt_burst},
        {"clock lone pings",          test_clock_lone_pings},
        {"clock spike rejection",     test_clock_spike_rejection},
        {"clock tq transitions",      test_clock_tq_transitions},
        {"clock holdover drift",      test_clock_holdover_drift},
        {"clock never synced",        test_clock_never_synced},
        {"clock burst interleave",    test_clock_burst_interleave},
        {"clock sanity",              test_clock_sanity},
        {"clock path slows",          test_clock_path_slows},
        {"clock push keeps fresh",    test_clock_push_keeps_fresh},
        {"roster basic",              test_roster_basic},
        {"roster stale/lost/back",    test_roster_stale_lost_back},
        {"roster filtering",          test_roster_filtering},
        {"roster ready any run",      test_roster_ready_any_run},
        {"roster lost across start",  test_roster_lost_across_start},
        {"roster rate clamp",         test_roster_rate_clamp},
        {"roster peer hz",            test_roster_peer_hz},
        {"roster short oh",           test_roster_short_oh},
        {"roster stale recovery",     test_roster_stale_recovery},
        {"roster binding",            test_roster_binding},
        {"roster recipients iface",   test_roster_recipients_iface},
        {"roster stale still expected", test_roster_stale_still_expected},
        {"roster beacon",               test_roster_beacon},
        {"roster roles",              test_roster_roles},
        {"roster effective hz",       test_roster_effective_hz},
        {"roster congestion scale",   test_roster_congestion_scale_parse},
        {"roster rate change",        test_roster_rate_change},
    };
    int failed = 0;
    for (const auto& t : tests)
    {
        const bool ok = t.fn();
        std::cout << (ok ? "PASS  " : "FAIL  ") << t.name << std::endl;
        if (!ok) ++failed;
    }
    std::cout << (failed ? "FAILED " : "OK ") << (failed ? failed : 0)
              << "/" << (int) (sizeof(tests) / sizeof(tests[0]))
              << std::endl;
    return failed ? 1 : 0;
}
