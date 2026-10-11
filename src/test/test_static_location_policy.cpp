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
        {"location", {{"lat", 1}, {"lng", 2}}}}));
    in.last_module_fix_us = 0;   // never had a module fix

    // today's rule: configured location publishes after 3 s of silence
    ASSERT_TRUE(svStaticLocationDecide(in).publish_static);

    in.last_module_fix_us = T0 - 1000000; // fresh module fix 1 s ago
    ASSERT_FALSE(svStaticLocationDecide(in).publish_static);
    return true;
}

static bool test_module_fix_wins ()
{
    StaticLocationInputs in = makeInputs(svParseStaticLocation(Json_de{
        {"location", {{"lat", 1}, {"lng", 2}}}}));
    in.last_module_fix_us = T0 - 2999999;
    ASSERT_FALSE(svStaticLocationDecide(in).publish_static);
    in.last_module_fix_us = T0 - 3000001;
    ASSERT_TRUE(svStaticLocationDecide(in).publish_static);
    return true;
}

static bool test_projector_gate ()
{
    StaticLocationInputs in = makeInputs(svParseStaticLocation(Json_de{
        {"location", {{"lat", 1}, {"lng", 2}}}}));
    in.projector_configured = true;
    in.fcb_alive = false;
    ASSERT_TRUE(svStaticLocationDecide(in).projector_on);
    in.fcb_alive = true;
    ASSERT_FALSE(svStaticLocationDecide(in).projector_on);
    in.fcb_alive = false; in.projector_configured = false;
    ASSERT_FALSE(svStaticLocationDecide(in).projector_on);
    return true;
}

static bool test_class_today ()
{
    // VT unknown + no alive fcb -> "static" (today's rule)
    ASSERT_TRUE(svStaticClass(0, false, false, false, "") == "static");
    ASSERT_TRUE(svStaticClass(10001, false, false, false, "") == "static");
    // fcb alive -> not static
    ASSERT_TRUE(svStaticClass(0, false, false, true, "").empty());
    // a real VT keeps its class
    ASSERT_TRUE(svStaticClass(2, false, false, false, "copter") == "copter");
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
    failed += test_class_today()          ? 0 : 1;

    if (failed == 0)
    {
        std::cout << "test_static_location_policy: all passed" << std::endl;
        return 0;
    }
    std::cerr << failed << " test(s) failed" << std::endl;
    return 1;
}
