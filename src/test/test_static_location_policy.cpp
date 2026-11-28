/**
 * @file test_static_location_policy.cpp
 * @brief tests for the static-location policy unit (TASK-SU-06 / B7).
 *
 * Commit-1 behaviour (the rules the extractor preserved): a configured
 * "location" publishes whenever no module 9102 arrived for 3 s, the
 * static projector runs while no fcb is alive, and "static" class is
 * inferred from no-alive-fcb.
 */
#include <iostream>
#include "../de_broker/de_static_location_policy.hpp"
#include "../comm_server/andruav_unit.hpp"   // ANDRUAV_UNIT_TYPE, TelemetryProtocol_*

using namespace de::comm;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))

static const uint64_t T0 = 10000000ULL; // 10 s in usec

static StaticLocationInputs makeInputs (const StaticLocationCfg& cfg)
{
    StaticLocationInputs in;
    in.cfg = cfg;
    in.now_us = T0;
    in.timeout_us = 3000000;
    return in;
}

static bool test_parse_canonical ()
{
    const StaticLocationCfg cfg = svParseStaticLocation(Json_de{
        {"location", {{"lat", -353632622}, {"lng", 1491652375},
                      {"alt_abs", 584000}, {"alt_rel", 0},
                      {"acc_mm", 300}, {"heading", 90.0},
                      {"static", true}}}});

    ASSERT_TRUE(cfg.valid);
    ASSERT_TRUE(cfg.declared_static);
    ASSERT_TRUE(cfg.latitude == -353632622);
    ASSERT_TRUE(cfg.longitude == 1491652375);
    ASSERT_TRUE(cfg.alt_abs == 584000);
    ASSERT_TRUE(cfg.alt_rel == 0);
    ASSERT_TRUE(cfg.acc_mm == 300);
    ASSERT_TRUE(cfg.yaw_cdeg == 9000);
    return true;
}

static bool test_parse_legacy ()
{
    // baselocation feeds both alt fields from "alt"
    const StaticLocationCfg cfg = svParseStaticLocation(Json_de{
        {"baselocation", {{"lat", 100}, {"lng", 200}, {"alt", 5000},
                          {"heading", 45.0}, {"static", true}}}});

    ASSERT_TRUE(cfg.valid);
    ASSERT_TRUE(cfg.declared_static);
    ASSERT_TRUE(cfg.alt_abs == 5000 && cfg.alt_rel == 5000);
    ASSERT_TRUE(cfg.yaw_cdeg == 4500);
    return true;
}

static bool test_parse_defaults ()
{
    ASSERT_FALSE(svParseStaticLocation(Json_de::object()).valid);
    ASSERT_FALSE(svParseStaticLocation(Json_de{{"location", {{"lat", 1}}}}).valid);
    const StaticLocationCfg cfg = svParseStaticLocation(Json_de{
        {"location", {{"lat", 1}, {"lng", 2}}}});
    ASSERT_TRUE(cfg.valid);
    ASSERT_FALSE(cfg.declared_static);   // default: not a static object
    ASSERT_TRUE(cfg.alt_rel == cfg.alt_abs);
    return true;
}

static bool test_publish_after_timeout ()
{
    StaticLocationInputs in = makeInputs(svParseStaticLocation(Json_de{
        {"location", {{"lat", 1}, {"lng", 2}, {"static", true}}}}));
    in.last_module_fix_us = 0;   // never had a module fix

    // declared static: publishes after 3 s of silence
    ASSERT_TRUE(svStaticLocationDecide(in).publish_static);

    in.last_module_fix_us = T0 - 1000000; // fresh module fix 1 s ago
    ASSERT_FALSE(svStaticLocationDecide(in).publish_static);
    return true;
}

static bool test_module_fix_wins ()
{
    StaticLocationInputs in = makeInputs(svParseStaticLocation(Json_de{
        {"location", {{"lat", 1}, {"lng", 2}, {"static", true}}}}));
    in.last_module_fix_us = T0 - 2999999;
    ASSERT_FALSE(svStaticLocationDecide(in).publish_static);
    in.last_module_fix_us = T0 - 3000001;
    ASSERT_TRUE(svStaticLocationDecide(in).publish_static);
    return true;
}

static bool test_projector_gate ()
{
    StaticLocationInputs in = makeInputs(svParseStaticLocation(Json_de{
        {"location", {{"lat", 1}, {"lng", 2}, {"static", true}}}}));
    in.projector_configured = true;
    in.fcb_alive = false;
    ASSERT_TRUE(svStaticLocationDecide(in).projector_on);
    in.fcb_alive = true;
    ASSERT_FALSE(svStaticLocationDecide(in).projector_on);
    in.fcb_alive = false; in.projector_configured = false;
    ASSERT_FALSE(svStaticLocationDecide(in).projector_on);
    return true;
}

static bool test_class_declared_and_seen ()
{
    // VT unknown + no FC type ever known -> "static"
    ASSERT_TRUE(svStaticClass(0, false, false, false, "") == "static");
    ASSERT_TRUE(svStaticClass(10001, false, false, false, "") == "static");
    // AN-0229: a phone runs de_mavlink (fcb alive) with no FC - no FC type
    // was ever known, so it is still static
    ASSERT_TRUE(svStaticClass(0, false, false, true, "") == "static");
    // an FC type was known (FC alive or not) -> not static
    ASSERT_TRUE(svStaticClass(0, false, true, true, "").empty());
    ASSERT_TRUE(svStaticClass(0, false, true, false, "").empty());
    // a real VT keeps its class
    ASSERT_TRUE(svStaticClass(2, false, false, false, "copter") == "copter");
    return true;
}

// ---------------- target semantics (B7 owner decision: Option A) ----------------

static bool test_flyable_fcb_lost_no_static_fallback ()
{
    // location configured but NOT declared, fcb seen, 5 s of silence:
    // no publish, the last fix is held, age reported
    StaticLocationInputs in = makeInputs(svParseStaticLocation(Json_de{
        {"location", {{"lat", -353400000}, {"lng", 1491500000}}}}));
    in.fcb_ever_seen = true;
    in.last_module_fix_us = T0 - 5000000; // fix 5 s ago

    const StaticLocationDecision d = svStaticLocationDecide(in);
    ASSERT_FALSE(d.publish_static);
    ASSERT_TRUE(d.source_lost);
    ASSERT_TRUE(d.pos_age_s == 5);
    return true;
}

static bool test_boot_undeclared_no_seed ()
{
    // no fcb yet, t = 0: an undeclared configured location is ignored
    StaticLocationInputs in = makeInputs(svParseStaticLocation(Json_de{
        {"location", {{"lat", -353400000}, {"lng", 1491500000}}}}));
    in.now_us = 0;
    in.last_module_fix_us = 0;

    const StaticLocationDecision d = svStaticLocationDecide(in);
    ASSERT_FALSE(d.publish_static);
    ASSERT_FALSE(d.source_lost);  // nothing was ever had, nothing lost
    return true;
}

static bool test_projector_needs_declaration ()
{
    // projector configured, no fcb, location present but not declared
    StaticLocationInputs in = makeInputs(svParseStaticLocation(Json_de{
        {"location", {{"lat", 1}, {"lng", 2}}}}));
    in.projector_configured = true;
    in.fcb_alive = false;

    ASSERT_FALSE(svStaticLocationDecide(in).projector_on);
    return true;
}

static bool test_class_never_flips_after_fcb_seen ()
{
    // VT CONTROL_UNIT, fcb seen then dead -> still not "static"
    ASSERT_FALSE(svStaticClass(10001, false, true, false, "") == "static");
    ASSERT_TRUE(svStaticClass(10001, false, true, false, "").empty());
    // never-seen stays "static" (a de_comm-only control unit)
    ASSERT_TRUE(svStaticClass(10001, false, false, false, "") == "static");
    return true;
}

static bool test_declared_static_unchanged ()
{
    StaticLocationInputs in = makeInputs(svParseStaticLocation(Json_de{
        {"location", {{"lat", 1}, {"lng", 2}, {"static", true}}}}));
    in.last_module_fix_us = T0 - 4000000;

    StaticLocationDecision d = svStaticLocationDecide(in);
    ASSERT_TRUE(d.publish_static);            // 3 s fallback fires as today
    ASSERT_FALSE(d.source_lost);              // not "lost" - publishing static
    in.projector_configured = true;
    in.fcb_alive = false;
    ASSERT_TRUE(svStaticLocationDecide(in).projector_on);
    ASSERT_TRUE(svStaticClass(0, true, false, false, "") == "static");
    ASSERT_TRUE(svStaticClass(2, true, false, false, "copter") == "static"); // declared wins
    return true;
}

// DE-0145: who sends the unit GPS (1002) to the GCS
static bool test_unit_gps_send_decision ()
{
    const int CU   = de::ANDRUAV_UNIT_TYPE::CONTROL_UNIT;
    const int UNK  = de::ANDRUAV_UNIT_TYPE::VEHICLE_TYPE_UNKNOWN;
    const int QUAD = 2;   // any flyable FC type
    const int NO_TP = TelemetryProtocol_No_Telemetry;
    const int FC_TP = TelemetryProtocol_DroneKit_Telemetry;

    // no valid location -> never
    ASSERT_FALSE(svDeCommSendsUnitGps(CU, false, false, false, NO_TP));
    // control unit (de_comm config default) -> yes
    ASSERT_TRUE (svDeCommSendsUnitGps(CU, true, false, false, NO_TP));
    // configured static position -> yes, even with an FC type
    ASSERT_TRUE (svDeCommSendsUnitGps(QUAD, true, true, true, FC_TP));
    // de_mavlink up, no FC ever (ID VT=0, TP=none) -> yes (was the bug)
    ASSERT_TRUE (svDeCommSendsUnitGps(UNK, true, false, true, NO_TP));
    // FC linked then lost (VT stays the FC type, TP=none) -> yes (was the bug)
    ASSERT_TRUE (svDeCommSendsUnitGps(QUAD, true, false, true, NO_TP));
    // de_mavlink dead, last TP still says FC -> yes
    ASSERT_TRUE (svDeCommSendsUnitGps(QUAD, true, false, false, FC_TP));
    // live FC with heartbeat -> no: de_mavlink owns the 1002 stream
    ASSERT_FALSE(svDeCommSendsUnitGps(QUAD, true, false, true, FC_TP));
    ASSERT_FALSE(svDeCommSendsUnitGps(UNK,  true, false, true, FC_TP));
    return true;
}

int main ()
{
    int failed = 0;
    failed += test_parse_canonical()      ? 0 : 1;
    failed += test_parse_legacy()         ? 0 : 1;
    failed += test_parse_defaults()       ? 0 : 1;
    failed += test_publish_after_timeout()? 0 : 1;
    failed += test_module_fix_wins()      ? 0 : 1;
    failed += test_projector_gate()       ? 0 : 1;
    failed += test_class_declared_and_seen() ? 0 : 1;
    failed += test_flyable_fcb_lost_no_static_fallback() ? 0 : 1;
    failed += test_boot_undeclared_no_seed()             ? 0 : 1;
    failed += test_projector_needs_declaration()         ? 0 : 1;
    failed += test_class_never_flips_after_fcb_seen()    ? 0 : 1;
    failed += test_declared_static_unchanged()           ? 0 : 1;
    failed += test_unit_gps_send_decision()              ? 0 : 1;

    if (failed == 0)
    {
        std::cout << "test_static_location_policy: all passed" << std::endl;
        return 0;
    }
    std::cerr << failed << " test(s) failed" << std::endl;
    return 1;
}
