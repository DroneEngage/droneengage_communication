/**
 * @file test_static_geo_projection.cpp
 * @brief tests for the de_comm static geo projector (TASK-SU-04).
 *
 * Spec scenario: a mast at a known point, 10 m high, mount pitch -30 deg,
 * heading 90 deg, box centre -> pos ~17.3 m east of the mast (+-0.5 m).
 * Plus: gimbal override, horizon guard, conf/rate/moved throttle, invoke
 * idempotency, class from obs.cls and per-track throttle - all through the
 * injected callbacks, no bus. Input is the obs (6546) frame; the projection,
 * throttle and advert logic is the shared core (de_common
 * helpers/geo_projector_core.hpp, covered by its own test too).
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

/// one observation frame; the pose is fixed so the frame time does not matter
static Json_de frame (const std::vector<Json_de>& obs)
{
    return Json_de{{"cam_id", "DE-CAM1"}, {"tm_capture", 1000000}, {"obs", obs}};
}

static Json_de ob (const double x, const double y, const double w, const double h,
                   const double conf, const std::string& cls = "person", const int trk = -1)
{
    Json_de o = {{"cls", cls}, {"conf", conf}, {"box", {x, y, w, h}}};
    if (trk >= 0) o["trk"] = trk;
    return o;
}

static Json_de box (const double x, const double y, const double w,
                    const double h, const double conf)
{
    return frame({ob(x, y, w, h, conf)});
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
    p.onObservations(box(0.45, 0.45, 0.1, 0.1, 0.9));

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
    ASSERT_TRUE(ed["class"].get<std::string>() == "person");
    ASSERT_TRUE(ed["cam_id"].get<std::string>() == "DE-CAM1");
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
    p.onObservations(box(0.45, 0.45, 0.1, 0.1, 0.9));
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
    p.onObservations(box(0.45, 0.45, 0.1, 0.1, 0.9));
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

    p.onObservations(box(0.45, 0.45, 0.1, 0.1, 0.9));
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
    p.onObservations(box(0.45, 0.45, 0.1, 0.1, 0.3));
    ASSERT_TRUE(h.events.empty());

    // first good box -> event
    p.onObservations(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 1);

    // same spot within rate period -> throttled
    h.now_us += 200000;   // +0.2 s (< 1 s rate_hz)
    p.onObservations(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 1);

    // past the rate period but unmoved < 5 s -> still throttled
    h.now_us += 1500000;  // +1.5 s
    p.onObservations(box(0.45, 0.45, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 1);

    // past the rate period, a box moved beyond the previous
    // uncertainty re-emits (1.7 s > 1 s period)
    p.onObservations(box(0.0, 0.0, 0.1, 0.1, 0.9));
    ASSERT_TRUE(h.events.size() == 2);

    // steady for > 5 s re-reports
    h.now_us += 6000000;
    p.onObservations(box(0.0, 0.0, 0.1, 0.1, 0.9));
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

    p.onObservations(box(0.45, 0.45, 0.1, 0.1, 0.9));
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
    p.onObservations(box(0.45, 0.45, 0.1, 0.1, 0.9));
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
    p.onObservations(box(0.45, 0.45, 0.1, 0.1, 0.9));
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

bool test_advert_shape ()
{
    std::cout << "Testing: advert shape (ns detect, trk + cam_id in the event)" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));

    const Json_de advert = p.buildAdvert();
    ASSERT_TRUE(advert["ns"].get<std::string>() == "detect");
    ASSERT_TRUE(advert["schema"].get<std::string>() == "de.cap/1");
    ASSERT_TRUE(advert["module"].get<std::string>() == "droneengage_communication");
    ASSERT_TRUE(advert["actions"].contains("enable"));
    ASSERT_TRUE(advert["actions"].contains("disable"));
    ASSERT_TRUE(advert["events"].contains("detected"));
    ASSERT_TRUE(advert["events"]["detected"]["payload"].contains("trk"));
    ASSERT_TRUE(advert["events"]["detected"]["payload"].contains("cam_id"));

    std::cout << "passed" << std::endl;
    return true;
}

/**
 * The class is exactly the observation's: a 1076 selection or a 1077 class
 * list changes nothing (the class-from-selection fallback is gone).
 */
bool test_class_comes_from_obs ()
{
    std::cout << "Testing: class from obs.cls, 1076/1077 do not influence it" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    p.setPose(LAT, LNG, 90.0);
    p.onAdvertised(true);

    p.onAIStatus(Json_de{{"a", 4}, {"c", {"person", "bicycle", "car"}}});

    p.onObservations(frame({ob(0.45, 0.45, 0.1, 0.1, 0.9, "car")}));
    ASSERT_TRUE(h.events.size() == 1);
    ASSERT_TRUE(h.events[0]["ed"]["class"].get<std::string>() == "car");
    ASSERT_NEAR(h.events[0]["ed"]["conf"].get<double>(), 0.9, 1e-9);

    // a frame in the removed 1078 shape is not an observation frame
    h.events.clear();
    p.onObservations(Json_de{{"b", {{"x", 0.45}, {"y", 0.45}, {"w", 0.1}, {"h", 0.1}, {"conf", 0.9}}}});
    ASSERT_TRUE(h.events.empty());

    std::cout << "passed" << std::endl;
    return true;
}

bool test_two_tracks_in_one_frame ()
{
    std::cout << "Testing: two persons (trk 1, trk 2) in one frame -> two events, throttled per track" << std::endl;

    Harness h;
    CStaticGeoProjector& p = freshProjector(h, mastConfig(-30.0));
    p.setPose(LAT, LNG, 90.0);
    p.onAdvertised(true);

    p.onObservations(frame({ob(0.45, 0.45, 0.1, 0.1, 0.9, "person", 1),
                            ob(0.20, 0.45, 0.1, 0.1, 0.9, "person", 2)}));
    ASSERT_TRUE(h.events.size() == 2);
    ASSERT_TRUE(h.events[0]["ed"]["trk"].get<int>() == 1);
    ASSERT_TRUE(h.events[1]["ed"]["trk"].get<int>() == 2);

    // same tracks, same spots, inside the 5 s steady window: throttled
    h.now_us += 1500000;
    p.onObservations(frame({ob(0.45, 0.45, 0.1, 0.1, 0.9, "person", 1),
                            ob(0.20, 0.45, 0.1, 0.1, 0.9, "person", 2)}));
    ASSERT_TRUE(h.events.size() == 2);

    // a new track of the same class is not suppressed by the others
    p.onObservations(frame({ob(0.45, 0.45, 0.1, 0.1, 0.9, "person", 3)}));
    ASSERT_TRUE(h.events.size() == 3);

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
    if (!test_advert_shape())                     failed++;
    if (!test_class_comes_from_obs())             failed++;
    if (!test_two_tracks_in_one_frame())          failed++;

    if (failed == 0) {
        std::cout << "All static geo-projection tests PASSED!" << std::endl;
        return 0;
    }
    std::cerr << failed << " test(s) FAILED!" << std::endl;
    return 1;
}
