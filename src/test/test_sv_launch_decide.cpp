/**
 * @file test_sv_launch_decide.cpp
 * @brief P4F-05 step 2 - the pure launch decision: provenance matrix
 *        (every trigger row), the pre-approval verdict (grant +
 *        provenance + mission + battery) and the route check against
 *        the envelope (area/frame/alt/range, refused commands, loiter
 *        terms, return leg, the 1.2x flight-time margin).
 *
 * Build & run:  make -C src/test run-sv-launch-decide
 */
#include <cmath>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "../de_mission_supervisor/launch/sv_launch_decide.hpp"

using namespace de::mission_supervisor;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))


static SvLaunchEnvelope env ()
{
    SvLaunchEnvelope e;
    e.sources = {"ambulance", "gcs"};
    e.missions = {"med_drop", "med_relay"};
    e.area = {{24.0000, 46.0000}, {24.0100, 46.0000},
              {24.0100, 46.0100}, {24.0000, 46.0100}};
    e.max_alt_m    = 120;
    e.max_range_m  = 1500;
    e.max_flight_s = 600;
    e.min_bat      = 60;
    e.speed_mps    = 10;
    e.valid_for_s  = 14400;
    e.max_launches = 2;
    return e;
}

static SvFcItem item (const int cmd, const double lat, const double lng,
                      const double alt, const int frame = 3)
{
    SvFcItem it;
    it.command  = cmd;
    it.frame    = frame;
    it.params[4] = lat; it.params[5] = lng; it.params[6] = alt;
    return it;
}

static bool hasReason (const std::vector<std::string>& v, const std::string& r)
{
    for (const auto& s : v) if (s == r) return true;
    return false;
}

static bool hasPrefix (const std::vector<std::string>& v, const std::string& p)
{
    for (const auto& s : v)
        if (s.compare(0, p.size(), p) == 0) return true;
    return false;
}


// ---------------------------------------------------------------- envelope

bool test_envelope_parse ()
{
    SvLaunchEnvelope e;
    ASSERT_TRUE(svLaunchEnvelopeFromJson(Json_de::parse(R"({
        "sources":["ambulance","gcs"], "missions":["m1"],
        "area":[[24.0,46.0],[24.01,46.0],[24.01,46.01],[24.0,46.01]],
        "max_alt_m":120,"max_range_m":1500,"max_flight_s":600,
        "min_bat":60,"speed_mps":10,"valid_for_s":14400,"max_launches":2
    })"), e));
    ASSERT_EQ(e.sources.size(), 2u);
    ASSERT_EQ(e.missions.count("m1"), 1u);
    ASSERT_EQ(e.area.size(), 4u);
    ASSERT_EQ(e.max_alt_m, 120);
    // degenerate / missing polygon fails - the package counts as
    // "no launch envelope"
    SvLaunchEnvelope bad;
    ASSERT_FALSE(svLaunchEnvelopeFromJson(Json_de::parse(
        R"({"area":[[1.0,2.0]]})"), bad));
    ASSERT_FALSE(svLaunchEnvelopeFromJson(Json_de::parse("{}"), bad));
    ASSERT_FALSE(svLaunchEnvelopeFromJson(Json_de::parse("42"), bad));
    return true;
}


// --------------------------------------------------------------- provenance

bool test_prov_bus ()
{
    const auto e = env();
    const std::map<std::string, std::string> binding = {
        {"u_amb", "ambulance"}, {"u_wrk", "worker"}, {"u_gcs1", "gcs"}};
    SvLaunchTrigger t;
    t.kind = SvTrigKind::BUS;
    // a bound member whose role is allow-listed -> pass
    t.src = "u_amb";
    ASSERT_TRUE(svLaunchProvenance(t, e, binding).empty());
    // a bound member whose role is not listed -> refused
    t.src = "u_wrk";
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e, binding),
                          "trigger src role worker"));
    // an unbound party -> refused
    t.src = "u_stray";
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e, binding),
                          "trigger src unbound u_stray"));
    // the live GCS needs the "gcs" token
    t.src = "u_gcs1"; t.src_is_gcs = true;
    ASSERT_TRUE(svLaunchProvenance(t, e, binding).empty());
    SvLaunchEnvelope e2 = e; e2.sources.erase("gcs");
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e2, binding),
                          "trigger gcs"));
    return true;
}

bool test_prov_bus_relay ()
{
    const auto e = env();
    const std::map<std::string, std::string> binding = {
        {"u_amb", "ambulance"}, {"u_wrk", "worker"}};
    SvLaunchTrigger t;
    t.kind = SvTrigKind::BUS_RELAY;
    // an allowed source relayed by an allowed role -> pass
    t.src = "u_amb"; t.rl = "u_amb";
    ASSERT_TRUE(svLaunchProvenance(t, e, binding).empty());
    // relayed by "worker" -> refused even though the source is allowed
    t.rl = "u_wrk";
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e, binding),
                          "trigger relay role worker"));
    // a forged rl has no effect - the bound role is what counts; a
    // relay party that is not bound at all is refused too
    t.rl = "u_ghost";
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e, binding),
                          "trigger relay unbound u_ghost"));
    // the GCS relays via the "gcs" token
    t.rl.clear(); t.rl_is_gcs = true;
    ASSERT_TRUE(svLaunchProvenance(t, e, binding).empty());
    SvLaunchEnvelope e2 = e; e2.sources.erase("gcs");
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e2, binding),
                          "trigger relay gcs"));
    return true;
}

bool test_prov_gcs_kinds ()
{
    const auto e = env();
    const std::map<std::string, std::string> binding;
    for (const SvTrigKind k : {SvTrigKind::GCS_FIRE, SvTrigKind::GCS_BUS,
                               SvTrigKind::MANUAL})
    {
        SvLaunchTrigger t;
        t.kind = k;
        ASSERT_TRUE(svLaunchProvenance(t, e, binding).empty());
        SvLaunchEnvelope e2 = e; e2.sources.erase("gcs");
        ASSERT_TRUE(hasReason(svLaunchProvenance(t, e2, binding),
                              "trigger gcs"));
    }
    return true;
}

bool test_prov_world ()
{
    const auto e = env();
    const std::map<std::string, std::string> binding = {
        {"u_amb", "ambulance"}, {"u_for", "foreign"}};
    // an operator-authored world event -> the "gcs" token suffices
    SvLaunchTrigger t;
    t.kind = SvTrigKind::WORLD;
    t.wm_state_by = "operator";
    ASSERT_TRUE(svLaunchProvenance(t, e, binding).empty());
    SvLaunchEnvelope e2 = e; e2.sources.erase("gcs");
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e2, binding),
                          "trigger gcs"));
    // a state event -> every member event source must be allowed
    t.wm_state_by = "state";
    t.wm_member_sources = {"u_amb", "u_amb"};
    ASSERT_TRUE(svLaunchProvenance(t, e, binding).empty());
    // one foreign member fails the whole trigger
    t.wm_member_sources = {"u_amb", "u_for"};
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e, binding),
                          "trigger wm role foreign"));
    // a member source that is not bound at all fails too
    t.wm_member_sources = {"u_amb", "u_ghost"};
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e, binding),
                          "trigger wm unbound u_ghost"));
    // no member sources (serves/unknown target) -> refused
    t.wm_member_sources.clear();
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e, binding),
                          "trigger wm members"));
    return true;
}

bool test_prov_self_and_legacy ()
{
    const auto e = env();
    const std::map<std::string, std::string> binding;
    SvLaunchTrigger t;
    t.kind = SvTrigKind::SELF;
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e, binding),
                          "trigger self"));
    SvLaunchEnvelope e2 = e; e2.sources.insert("self");
    ASSERT_TRUE(svLaunchProvenance(t, e2, binding).empty());
    // a bare `launch` outside a mission is never grant-able
    t.kind = SvTrigKind::LEGACY;
    ASSERT_TRUE(hasReason(svLaunchProvenance(t, e2, binding),
                          "trigger legacy"));
    return true;
}


// --------------------------------------------------------- trigger verdict

bool test_verdict_states ()
{
    const auto e = env();
    // no grant -> NO_GRANT (the live path runs byte-identical)
    ASSERT_EQ(svLaunchTriggerDecision(SvGrantState::NONE, e, "med_drop",
                                      {}, 80).decision,
              SvLaunchDecision::NO_GRANT);
    ASSERT_EQ(svLaunchTriggerDecision(SvGrantState::VOID, e, "med_drop",
                                      {}, 80).decision,
              SvLaunchDecision::NO_GRANT);
    ASSERT_EQ(svLaunchTriggerDecision(SvGrantState::USED, e, "med_drop",
                                      {}, 80).decision,
              SvLaunchDecision::NO_GRANT);
    // everything passes -> GRANTED
    ASSERT_EQ(svLaunchTriggerDecision(SvGrantState::VALID, e, "med_drop",
                                      {}, 80).decision,
              SvLaunchDecision::GRANTED);
    return true;
}

bool test_verdict_refused_reasons_order ()
{
    const auto e = env();
    // provenance first, then mission, then battery - deterministic order
    const auto v = svLaunchTriggerDecision(
        SvGrantState::VALID, e, "other_mission",
        {"trigger gcs", "trigger src role worker"}, 40);
    ASSERT_EQ(v.decision, SvLaunchDecision::REFUSED);
    ASSERT_EQ(v.reasons.size(), 4u);
    ASSERT_EQ(v.reasons[0], "trigger gcs");
    ASSERT_EQ(v.reasons[1], "trigger src role worker");
    ASSERT_EQ(v.reasons[2], "mission other_mission");
    ASSERT_EQ(v.reasons[3], "battery 40");
    // unknown battery refuses
    const auto v2 = svLaunchTriggerDecision(SvGrantState::VALID, e,
                                            "med_drop", {}, -1);
    ASSERT_TRUE(hasReason(v2.reasons, "battery unknown"));
    // the site minimum raises the envelope's floor
    const auto v3 = svLaunchTriggerDecision(SvGrantState::VALID, e,
                                            "med_drop", {}, 65, 70);
    ASSERT_TRUE(hasReason(v3.reasons, "battery 65"));
    const auto v4 = svLaunchTriggerDecision(SvGrantState::VALID, e,
                                            "med_drop", {}, 75, 70);
    ASSERT_EQ(v4.decision, SvLaunchDecision::GRANTED);
    return true;
}


// -------------------------------------------------------------- route check

bool test_route_happy ()
{
    const auto e = env();
    const geo::GeoLla home{24.0050, 46.0050};
    const std::vector<SvFcItem> items = {
        item(22, 0, 0, 30),                        // takeoff here
        item(16, 24.0050, 46.0060, 50),            // wp inside
        item(21, 24.0050, 46.0055, 0),             // land inside
    };
    const auto r = svLaunchRouteCheck(e, items, home);
    ASSERT_TRUE(r.ok);
    ASSERT_TRUE(r.reasons.empty());
    // climb 30/2 + leg ~112m/10 + climb-adj 20/2 + leg ~56m/10,
    // LAND ends home (no return leg, descent 0), *1.2 -> ~50 s
    ASSERT_TRUE(r.est_s > 40 && r.est_s < 60);
    return true;
}

bool test_route_area_boundary_and_outside ()
{
    const auto e = env();
    const geo::GeoLla home{24.0050, 46.0050};
    // a waypoint exactly on the polygon vertex counts inside
    std::vector<SvFcItem> items = {
        item(22, 0, 0, 20),
        item(16, 24.0100, 46.0100, 40),
        item(20, 0, 0, 0),
    };
    auto r = svLaunchRouteCheck(e, items, home);
    ASSERT_FALSE(hasPrefix(r.reasons, "area"));
    // one vertex outside -> area seq <n>
    items[1] = item(16, 24.0200, 46.0050, 40);
    r = svLaunchRouteCheck(e, items, home);
    ASSERT_FALSE(r.ok);
    ASSERT_TRUE(hasReason(r.reasons, "area seq 2"));
    return true;
}

bool test_route_alt_frame_range ()
{
    const auto e = env();
    const geo::GeoLla home{24.0050, 46.0050};
    // altitude over the cap
    std::vector<SvFcItem> items = {
        item(22, 0, 0, 20),
        item(16, 24.0050, 46.0060, 150),
        item(20, 0, 0, 0),
    };
    auto r = svLaunchRouteCheck(e, items, home);
    ASSERT_FALSE(r.ok);
    ASSERT_TRUE(hasReason(r.reasons, "alt seq 2"));
    // a local frame rejects
    items[1] = item(16, 24.0050, 46.0060, 50, /*frame*/7);
    r = svLaunchRouteCheck(e, items, home);
    ASSERT_FALSE(r.ok);
    ASSERT_TRUE(hasReason(r.reasons, "alt frame seq 2"));
    // range: ~2200 m from home exceeds max_range_m 1500
    items[1] = item(16, 24.0050, 46.0250, 50);
    r = svLaunchRouteCheck(e, items, home);
    ASSERT_FALSE(r.ok);
    ASSERT_TRUE(hasReason(r.reasons, "range seq 2"));
    return true;
}

bool test_route_refused_commands ()
{
    const auto e = env();
    const geo::GeoLla home{24.0050, 46.0050};
    const std::vector<SvFcItem> loiter_unlim = {
        item(22, 0, 0, 20), item(17, 24.005, 46.006, 40), item(20,0,0,0)};
    auto r = svLaunchRouteCheck(e, loiter_unlim, home);
    ASSERT_FALSE(r.ok);
    ASSERT_TRUE(hasReason(r.reasons, "unbounded loiter seq 2"));
    const std::vector<SvFcItem> jump = {
        item(22, 0, 0, 20), item(177, 0, 0, 0), item(20,0,0,0)};
    r = svLaunchRouteCheck(e, jump, home);
    ASSERT_FALSE(r.ok);
    ASSERT_TRUE(hasReason(r.reasons, "jump seq 2"));
    const std::vector<SvFcItem> vtoll = {
        item(22, 0, 0, 20), item(84, 24.005, 46.006, 40), item(20,0,0,0)};
    r = svLaunchRouteCheck(e, vtoll, home);
    ASSERT_FALSE(r.ok);
    ASSERT_TRUE(hasReason(r.reasons, "nav cmd 84 seq 2"));
    return true;
}

bool test_route_loiter_terms_and_rtl ()
{
    const auto e = env();
    const geo::GeoLla home{24.0050, 46.0050};
    // LOITER_TIME adds param1 seconds
    std::vector<SvFcItem> items = {
        item(22, 0, 0, 20),
        item(19, 24.005, 46.006, 40),    // loiter_time
        item(20, 0, 0, 0),               // RTL - the return leg is the
                                         // leg to home, not added twice
    };
    items[1].params[0] = 30;             // 30 s loiter
    const auto r = svLaunchRouteCheck(e, items, home);
    ASSERT_TRUE(r.ok);
    const double base = 20 / 2.0 + geo::geoDist(home, {24.005, 46.006}) / 10.0
                      + (40 - 20) / 2.0          // climb to the loiter alt
                      + 30.0 + geo::geoDist({24.005, 46.006}, home) / 10.0
                      + 40 / 1.5;
    ASSERT_TRUE(std::fabs(r.est_s - base * 1.2) < 0.001);
    // LOITER_TURNS adds turns * circumference / speed
    std::vector<SvFcItem> turns = {
        item(22, 0, 0, 20),
        item(18, 24.005, 46.006, 40),
        item(20, 0, 0, 0),
    };
    turns[1].params[0] = 3;              // 3 turns
    turns[1].params[2] = 50;             // 50 m radius
    const auto r2 = svLaunchRouteCheck(e, turns, home);
    ASSERT_TRUE(r2.ok);
    ASSERT_TRUE(r2.est_s > r.est_s);     // 3*2*pi*50/10 = ~94 s > 30 s
    return true;
}

bool test_route_return_leg_and_speed ()
{
    const auto e = env();
    const geo::GeoLla home{24.0050, 46.0050};
    // no RTL/LAND -> the return leg is added to the estimate
    std::vector<SvFcItem> items = {
        item(22, 0, 0, 20),
        item(16, 24.005, 46.008, 40),
    };
    const auto r = svLaunchRouteCheck(e, items, home);
    ASSERT_TRUE(r.ok);
    const double leg = geo::geoDist(home, {24.005, 46.008});
    const double expect = (20 / 2.0 + leg / 10.0 + (40 - 20) / 2.0
                           + leg / 10.0 + 40 / 1.5) * 1.2;
    ASSERT_TRUE(std::fabs(r.est_s - expect) < 0.001);
    // DO_CHANGE_SPEED lowers the leg speed for following legs
    std::vector<SvFcItem> slower = items;
    SvFcItem spd; spd.command = 178; spd.params[1] = 2;  // 2 m/s
    slower.insert(slower.begin() + 1, spd);
    const auto r2 = svLaunchRouteCheck(e, slower, home);
    ASSERT_TRUE(r2.ok);
    ASSERT_TRUE(r2.est_s > r.est_s);
    // param2 <= 0 leaves the speed alone
    std::vector<SvFcItem> same = items;
    SvFcItem spd0; spd0.command = 178; spd0.params[1] = 0;
    same.insert(same.begin() + 1, spd0);
    ASSERT_TRUE(std::fabs(svLaunchRouteCheck(e, same, home).est_s -
                          r.est_s) < 0.001);
    return true;
}

bool test_route_time_margin ()
{
    auto e = env();
    e.max_flight_s = 60;
    const geo::GeoLla home{24.0050, 46.0050};
    const std::vector<SvFcItem> items = {
        item(22, 0, 0, 10),               // climb 5 s
        item(20, 0, 0, 0),                // rtl ~0 m
    };
    // est = (10/2 + 0 + 10/1.5) * 1.2 = (5+6.67)*1.2 = 14 <= 60 -> ok
    ASSERT_TRUE(svLaunchRouteCheck(e, items, home).ok);
    // shrink the cap under est*1.2 -> "time <est>s"
    e.max_flight_s = 10;
    const auto r = svLaunchRouteCheck(e, items, home);
    ASSERT_FALSE(r.ok);
    ASSERT_TRUE(hasPrefix(r.reasons, "time "));
    // the boundary is inclusive: exactly est*1.2 still passes
    e.max_flight_s = svLaunchRouteCheck(e, items, home).est_s;
    // wait - recompute against the shrunk cap: set the cap to the
    // est the un-capped route produces
    SvLaunchEnvelope big = env();
    const double exact = svLaunchRouteCheck(big, items, home).est_s;
    e.max_flight_s = exact;
    ASSERT_TRUE(svLaunchRouteCheck(e, items, home).ok);
    return true;
}


int main ()
{
    struct { const char* name; bool (*fn)(); } tests[] = {
        {"envelope_parse",               test_envelope_parse},
        {"prov_bus",                     test_prov_bus},
        {"prov_bus_relay",               test_prov_bus_relay},
        {"prov_gcs_kinds",               test_prov_gcs_kinds},
        {"prov_world",                   test_prov_world},
        {"prov_self_and_legacy",         test_prov_self_and_legacy},
        {"verdict_states",               test_verdict_states},
        {"verdict_refused_reasons_order",test_verdict_refused_reasons_order},
        {"route_happy",                  test_route_happy},
        {"route_area_boundary_and_outside", test_route_area_boundary_and_outside},
        {"route_alt_frame_range",        test_route_alt_frame_range},
        {"route_refused_commands",       test_route_refused_commands},
        {"route_loiter_terms_and_rtl",   test_route_loiter_terms_and_rtl},
        {"route_return_leg_and_speed",   test_route_return_leg_and_speed},
        {"route_time_margin",            test_route_time_margin},
    };
    int passed = 0, total = 0;
    for (const auto& t : tests)
    {
        ++total;
        const bool ok = t.fn();
        std::cout << (ok ? "PASS " : "FAIL ") << t.name << std::endl;
        if (ok) ++passed;
    }
    std::cout << std::endl << passed << "/" << total << " tests passed" << std::endl;
    return passed == total ? 0 : 1;
}
