/**
 * @file test_static_geo_projection.cpp
 * @brief tests for the de_comm static geo projector (TASK-SU-04).
 *
 * Spec scenario: a mast at a known point, 10 m high, mount pitch -30 deg,
 * heading 90 deg, box centre -> pos ~17.3 m east of the mast (+-0.5 m).
 * Plus: gimbal override, horizon guard, conf/rate/moved throttle, invoke
 * idempotency and class name resolution - all through the injected
 * callbacks, no bus.
 */
#include <cmath>
#include <iostream>
#include <vector>
#include "../de_geo/de_geo_projector.hpp"

using namespace de::comm;
using namespace de::geo;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_NEAR(val1, val2, tol) ASSERT_TRUE(std::fabs((val1) - (val2)) <= (tol))

static const double LAT = 30.0444;
static const double LNG = 31.2357;

/// captured outbound traffic + manual clock
struct Harness
{
    std::vector<Json_de> events;
    std::vector<Json_de> states;
    uint64_t now_us = 1000000;
    Json_de  gimbal_state = Json_de();

    void wire (CStaticGeoProjector& p)
    {
        p.fn_fire_event = [this](const std::string& d, const Json_de& payload)
        {
            events.push_back({{"d", d}, {"ed", payload}});
        };
        p.fn_publish_state = [this](const std::string& ns, const Json_de& s)
        {
            states.push_back({{"ns", ns}, {"s", s}});
        };
        p.fn_gimbal_state = [this]() { return gimbal_state; };
        p.fn_now_us = [this]() { return now_us; };
    }
};

static Json_de box (const double x, const double y, const double w,
                    const double h, const double conf)
{
    return Json_de{{"b", {{"x", x}, {"y", y}, {"w", w}, {"h", h},
                          {"conf", conf}}}};
}

/// TASK-B4-01 box: geometry + the detector's own class metadata
static Json_de classedBox (const double x, const double y, const double w,
                           const double h, const double conf,
                           const int class_id, const std::string& class_name)
{
    return Json_de{{"b", {{"x", x}, {"y", y}, {"w", w}, {"h", h},
                          {"conf", conf},
                          {"class_id", class_id},
                          {"class_name", class_name}}}};
}

static CStaticGeoProjector& freshProjector (Harness& h,
                                            const Json_de& config)
{
    CStaticGeoProjector& p = CStaticGeoProjector::getInstance();
    p.reset();
    h.wire(p);
    p.init(config);
    return p;
}

static Json_de mastConfig (const double pitch, const double height = 10.0)
{
    return Json_de{
        {"enabled", true},
        {"mount_height_m", height},
        {"mount_pitch_deg", pitch},
        {"mount_yaw_deg", 0.0},
        {"mount_roll_deg", 0.0},
        {"hfov_deg", 62.2},
        {"vfov_deg", 48.8},
        {"min_conf", 0.6},
        {"rate_hz", 1.0},
        {"sigma_att_deg", 2.0},
        {"sigma_alt_m", 2.0}
    };
}

/**
 * Spec scenario: 10 m mast, pitch -30 deg, heading 90 deg, box centre.
 * The optical axis hits the ground 10/tan(30) = 17.32 m ahead; heading 90
 * makes "ahead" due east.
 */
bool test_mast_scenario ()
{
    std::cout << "Testing: 10 m mast, pitch -30, heading 90 -> ~17.3 m east" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    ASSERT_TRUE(p.isConfigured());
    p.setPose(LAT, LNG, 90.0);
    p.onAdvertised(true);

    // centred box: corner (0.45,0.45) size (0.1,0.1) -> centre (0.5,0.5)
    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));

    ASSERT_TRUE(h.events.size() == 1);
    const Json_de& ev = h.events[0];
    ASSERT_TRUE(ev["d"].get<std::string>() == "detect.detected");

    const Json_de& ed = ev["ed"];
    ASSERT_TRUE(ed["pos"].is_array() && ed["pos"].size() == 3);
    const double lat = ed["pos"][0].get<double>();
    const double lng = ed["pos"][1].get<double>();

    const double expected = 10.0 / std::tan(geoDeg2Rad(30.0));   // 17.32 m
    ASSERT_NEAR(ed["range_m"].get<double>(), expected, 0.5);
    ASSERT_NEAR(geoDistanceM(LAT, LNG, lat, lng), expected, 0.5);
    ASSERT_TRUE(lng > LNG);              // east of the mast
    ASSERT_NEAR(lat, LAT, 2e-5);         // ~no north/south drift
    ASSERT_TRUE(ed["unc_m"].get<double>() > 0.0);
    ASSERT_TRUE(ed["src"].get<std::string>() == "ai");
    ASSERT_TRUE(ed["class"].is_null());
    ASSERT_NEAR(ed["conf"].get<double>(), 0.9, 1e-9);

    std::cout << "  range=" << ed["range_m"].get<double>()
              << " unc=" << ed["unc_m"].get<double>()
              << " pos=" << lat << "," << lng << std::endl;
    std::cout << "passed" << std::endl;
    return true;
}

bool test_gimbal_overrides_mount ()
{
    std::cout << "Testing: live gimbal state overrides mount pitch/yaw" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    p.setPose(LAT, LNG, 0.0);          // heading north
    p.onAdvertised(true);

    // gimbal pitched to -60: 10/tan(60) = 5.77 m ahead (north)
    h.gimbal_state = Json_de{{"pitch_deg", -60.0}};
    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 1);
    const Json_de& ed = h.events[0]["ed"];
    ASSERT_NEAR(ed["range_m"].get<double>(), 10.0 / std::tan(geoDeg2Rad(60.0)), 0.3);
    ASSERT_TRUE(ed["pos"][0].get<double>() > LAT);   // north
    ASSERT_NEAR(ed["pos"][1].get<double>(), LNG, 2e-5);

    // gimbal yawed +90 while heading stays 0: the point swings east.
    // past the 1 s rate period, a moved fix re-emits immediately.
    h.events.clear();
    h.now_us += 1500000;
    h.gimbal_state = Json_de{{"pitch_deg", -60.0}, {"yaw_deg", 90.0}};
    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 1);
    ASSERT_TRUE(h.events[0]["ed"]["pos"][1].get<double>() > LNG);  // east
    ASSERT_NEAR(h.events[0]["ed"]["pos"][0].get<double>(), LAT, 2e-5);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_horizon_guard ()
{
    std::cout << "Testing: ray at/above the horizon -> no event" << std::endl;

    Harness h;
    // mount nearly level (-2 deg < the 5 deg minimum below the horizon)
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-2.0));
    p.setPose(LAT, LNG, 0.0);
    p.onAdvertised(true);

    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.empty());

    std::cout << "passed" << std::endl;
    return true;
}

bool test_conf_and_throttle ()
{
    std::cout << "Testing: min_conf gate + rate/moved/5s throttle" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    p.setPose(LAT, LNG, 90.0);
    p.onAdvertised(true);

    // conf below min_conf -> nothing
    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.3));
    ASSERT_TRUE(h.events.empty());

    // first good box -> event
    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 1);

    // same spot within rate period -> throttled
    h.now_us += 200000;   // +0.2 s (< 1 s rate_hz)
    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 1);

    // past the rate period but unmoved < 5 s -> still throttled
    h.now_us += 1500000;  // +1.5 s
    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 1);

    // past the rate period, a box moved beyond the previous
    // uncertainty re-emits (1.7 s > 1 s period)
    p.onAITargetLocation(box(0.0, 0.0, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 2);

    // steady for > 5 s re-reports
    h.now_us += 6000000;
    p.onAITargetLocation(box(0.0, 0.0, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 3);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_inactive_means_no_events ()
{
    std::cout << "Testing: not advertised -> AI stream ignored" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    p.setPose(LAT, LNG, 90.0);
    // no onAdvertised(true): fcb is present / not activated

    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.empty());

    // missing mount_height_m -> not configured -> the manager never activates
    CStaticGeoProjector& p2 = freshProjector(h, Json_de{{"enabled", true}});
    ASSERT_FALSE(p2.isConfigured());

    std::cout << "passed" << std::endl;
    return true;
}

bool test_invoke_enable_disable_idempotent ()
{
    std::cout << "Testing: local invoke enable/disable + idempotent replay" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    p.setPose(LAT, LNG, 90.0);
    p.onAdvertised(true);

    const Json_de disable = p.onLocalInvoke(
        Json_de{{"id", "inv-1"}, {"ns", "detect"}, {"act", "disable"}});
    ASSERT_TRUE(disable["ok"].get<bool>());
    ASSERT_TRUE(disable["data"]["enabled"].get<bool>() == false);
    ASSERT_TRUE(h.states.size() == 1);
    ASSERT_TRUE(h.states[0]["s"]["enabled"].get<bool>() == false);

    // disabled -> no events
    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.empty());

    // same id replays the cached result, handler does not run again
    const Json_de replay = p.onLocalInvoke(
        Json_de{{"id", "inv-1"}, {"ns", "detect"}, {"act", "disable"}});
    ASSERT_TRUE(replay == disable);
    ASSERT_TRUE(h.states.size() == 1);

    // a different id runs again; enable resumes
    const Json_de enable = p.onLocalInvoke(
        Json_de{{"id", "inv-2"}, {"ns", "detect"}, {"act", "enable"}});
    ASSERT_TRUE(enable["ok"].get<bool>());
    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 1);

    // unknown ns / action -> ok=false
    const Json_de bad_ns = p.onLocalInvoke(
        Json_de{{"id", "inv-3"}, {"ns", "sdr"}, {"act", "scan"}});
    ASSERT_FALSE(bad_ns["ok"].get<bool>());
    const Json_de bad_act = p.onLocalInvoke(
        Json_de{{"id", "inv-4"}, {"ns", "detect"}, {"act", "scan"}});
    ASSERT_FALSE(bad_act["ok"].get<bool>());

    std::cout << "passed" << std::endl;
    return true;
}

bool test_class_name_and_advert ()
{
    std::cout << "Testing: class name from 1076/1077 + advert shape" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    p.setPose(LAT, LNG, 90.0);
    p.onAdvertised(true);

    // advert: ns detect, enable/disable actions, detected event
    const Json_de advert = p.buildAdvert();
    ASSERT_TRUE(advert["ns"].get<std::string>() == "detect");
    ASSERT_TRUE(advert["schema"].get<std::string>() == "de.cap/1");
    ASSERT_TRUE(advert["actions"].contains("enable"));
    ASSERT_TRUE(advert["actions"].contains("disable"));
    ASSERT_TRUE(advert["events"].contains("detected"));

    // class list then a single selected class -> "class" resolves
    p.onAIStatus(Json_de{{"a", 4}, {"c", {"person", "car"}}});
    p.onAIAction(Json_de{{"a", 1}, {"i", {1}}});
    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 1);
    ASSERT_TRUE(h.events[0]["ed"]["class"].get<std::string>() == "car");

    // two selected classes -> class is null again
    h.events.clear();
    p.onAIAction(Json_de{{"a", 1}, {"i", {0, 1}}});
    p.onAITargetLocation(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 1);
    ASSERT_TRUE(h.events[0]["ed"]["class"].is_null());

    std::cout << "passed" << std::endl;
    return true;
}

/**
 * TASK-B4-01: the box's own class beats the 1076-selected class, a
 * classed box honours min_conf, a legacy class-less box keeps the
 * selected-class behaviour, and the throttle is keyed per detected class.
 */
bool test_box_class_wins ()
{
    std::cout << "Testing: B4-01 box class overrides the selected class" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    p.setPose(LAT, LNG, 90.0);
    p.onAdvertised(true);

    // class list + a single selected class: "person"
    p.onAIStatus(Json_de{{"a", 4}, {"c", {"person", "bicycle", "car"}}});
    p.onAIAction(Json_de{{"a", 1}, {"i", {0}}});

    // (a) the detector says "car" while the selected class is "person"
    p.onAITargetLocation(classedBox(0.45, 0.45, 0.1, 0.1, 0.9, 2, "car"));
    ASSERT_TRUE(h.events.size() == 1);
    ASSERT_TRUE(h.events[0]["ed"]["class"].get<std::string>() == "car");
    ASSERT_NEAR(h.events[0]["ed"]["conf"].get<double>(), 0.9, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_box_confidence_gates ()
{
    std::cout << "Testing: B4-01 box confidence gates min_conf" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    p.setPose(LAT, LNG, 90.0);
    p.onAdvertised(true);

    // (b) a classed box below min_conf is dropped
    p.onAITargetLocation(classedBox(0.45, 0.45, 0.1, 0.1, 0.3, 2, "car"));
    ASSERT_TRUE(h.events.empty());

    // the generic producer's "confidence" alias is gated the same way
    p.onAITargetLocation(Json_de{{"b", {{"x", 0.45}, {"y", 0.45},
        {"w", 0.1}, {"h", 0.1}, {"confidence", 0.3},
        {"class_id", 2}, {"class_name", "car"}}}});
    ASSERT_TRUE(h.events.empty());

    // over min_conf -> event with the detector's confidence + class
    p.onAITargetLocation(Json_de{{"b", {{"x", 0.45}, {"y", 0.45},
        {"w", 0.1}, {"h", 0.1}, {"confidence", 0.95},
        {"class_id", 2}, {"class_name", "car"}}}});
    ASSERT_TRUE(h.events.size() == 1);
    ASSERT_NEAR(h.events[0]["ed"]["conf"].get<double>(), 0.95, 1e-9);
    ASSERT_TRUE(h.events[0]["ed"]["class"].get<std::string>() == "car");

    std::cout << "passed" << std::endl;
    return true;
}

bool test_legacy_box_fallback ()
{
    std::cout << "Testing: B4-01 legacy box keeps selected-class behaviour" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    p.setPose(LAT, LNG, 90.0);
    p.onAdvertised(true);

    p.onAIStatus(Json_de{{"a", 4}, {"c", {"person", "bicycle", "car"}}});
    p.onAIAction(Json_de{{"a", 1}, {"i", {0}}});

    // (c) a geometry-only box still reports the selected class and the
    // legacy 1.0 confidence
    p.onAITargetLocation(Json_de{{"b", {{"x", 0.45}, {"y", 0.45},
                                        {"w", 0.1}, {"h", 0.1}}}});
    ASSERT_TRUE(h.events.size() == 1);
    ASSERT_TRUE(h.events[0]["ed"]["class"].get<std::string>() == "person");
    ASSERT_NEAR(h.events[0]["ed"]["conf"].get<double>(), 1.0, 1e-9);

    // a class_id without a name resolves through the 1077 class list
    h.events.clear();
    h.now_us += 6000000;   // clear the same-class throttle
    p.onAITargetLocation(Json_de{{"b", {{"x", 0.45}, {"y", 0.45},
        {"w", 0.1}, {"h", 0.1}, {"conf", 0.9}, {"class_id", 2}}}});
    ASSERT_TRUE(h.events.size() == 1);
    ASSERT_TRUE(h.events[0]["ed"]["class"].get<std::string>() == "car");

    std::cout << "passed" << std::endl;
    return true;
}

bool test_throttle_is_per_detected_class ()
{
    std::cout << "Testing: B4-01 throttle keyed by detected class" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    p.setPose(LAT, LNG, 90.0);
    p.onAdvertised(true);

    p.onAIStatus(Json_de{{"a", 4}, {"c", {"person", "bicycle", "car"}}});
    p.onAIAction(Json_de{{"a", 1}, {"i", {0}}});    // selected: person

    // (d) a "person" box then a "car" box in the same spot and rate
    // window: the detected class differs, so nothing is throttled away
    p.onAITargetLocation(classedBox(0.45, 0.45, 0.1, 0.1, 0.9, 0, "person"));
    ASSERT_TRUE(h.events.size() == 1);
    ASSERT_TRUE(h.events[0]["ed"]["class"].get<std::string>() == "person");

    h.now_us += 200000;   // +0.2 s, inside the 1 s rate window, unmoved
    p.onAITargetLocation(classedBox(0.45, 0.45, 0.1, 0.1, 0.9, 2, "car"));
    ASSERT_TRUE(h.events.size() == 2);
    ASSERT_TRUE(h.events[1]["ed"]["class"].get<std::string>() == "car");

    // a second unmoved "car" in the same window IS throttled
    h.now_us += 200000;
    p.onAITargetLocation(classedBox(0.45, 0.45, 0.1, 0.1, 0.9, 2, "car"));
    ASSERT_TRUE(h.events.size() == 2);

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    int failed = 0;
    if (!test_mast_scenario())                    failed++;
    if (!test_gimbal_overrides_mount())           failed++;
    if (!test_horizon_guard())                    failed++;
    if (!test_conf_and_throttle())                failed++;
    if (!test_inactive_means_no_events())         failed++;
    if (!test_invoke_enable_disable_idempotent()) failed++;
    if (!test_class_name_and_advert())            failed++;
    if (!test_box_class_wins())                   failed++;
    if (!test_box_confidence_gates())             failed++;
    if (!test_legacy_box_fallback())              failed++;
    if (!test_throttle_is_per_detected_class())   failed++;

    if (failed == 0) {
        std::cout << "All static geo-projection tests PASSED!" << std::endl;
        return 0;
    }
    std::cerr << failed << " test(s) FAILED!" << std::endl;
    return 1;
}
