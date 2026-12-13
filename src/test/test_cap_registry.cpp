/**
 * @file test_cap_registry.cpp
 * @brief standalone tests for CCapabilityRegistry (P3-02).
 *
 * The registry's outbound traffic is injected (fn_sendRequest / fn_sendGcs /
 * fn_warnGcs), so this test needs no sockets or de_comm objects.
 *
 * Build & run:  make -C src/test cap-registry   &&   ./src/test/test_cap_registry
 */
#include <iostream>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_databus/cap_schema.hpp"
#include "../de_broker/de_capability_registry.hpp"
#include "../de_mission_supervisor/sv_package_model.hpp"

using Json = nlohmann::json;
using de::comm::CCapabilityRegistry;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))


// captured outbound traffic
static std::vector<std::string> g_requests;      // module ids fetched
static std::vector<Json>        g_gcs;           // 1089 reports
static std::vector<std::string> g_warnings;

static void wire (CCapabilityRegistry& reg)
{
    reg.reset();
    g_requests.clear();
    g_gcs.clear();
    g_warnings.clear();
    reg.fn_sendRequest = [](const std::string& m) { g_requests.push_back(m); };
    reg.fn_sendGcs     = [](const std::string& t, const Json& j) { g_gcs.push_back({{"t", t}, {"ms", j}}); };
    reg.fn_warnGcs     = [](const std::string& w) { g_warnings.push_back(w); };
}


static std::string advertOf (const std::string& ns, const std::string& module)
{
    Json advert = {
        {"schema", "de.cap/1"},
        {"ns",     ns},
        {"module", module},
        {"ver",    "1.0"},
        {"actions", {
            {"do_it", {
                {"params", {
                    {"count", {{"type","int"},{"min",1},{"max",5}}}
                }}
            }}
        }}
    };
    return advert.dump();
}

static Json idMsg (const std::string& ch)
{
    return Json{{"ch", ch}};
}


/**
 * @brief camera-module advert shape (CA-0030): one <channel> action per
 * camera carrying the configured camera_list "cam_id" machine field; an
 * empty string entry produces a channel with no cam_id field.
 */
static std::string cameraAdvert (const std::string& ns, const std::string& module,
                                 std::initializer_list<std::string> cam_ids)
{
    Json actions = Json::object();
    int i = 0;
    for (const std::string& cam_id : cam_ids)
    {
        Json channel = {{"params", {{"record", {{"type", "bool"}}}}}};
        if (!cam_id.empty()) channel["cam_id"] = cam_id;
        actions["cam_" + std::to_string(i++)] = channel;
    }
    return Json{{"schema", "de.cap/1"}, {"ns", ns}, {"module", module},
                {"ver", "1.0"}, {"actions", actions}}.dump();
}


bool test_fetch_on_registration ()
{
    std::cout << "Testing: registration ch triggers a fetch..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    reg.onModuleId("mod1", idMsg("abc123"), 1000);
    ASSERT_EQ(g_requests.size(), 1u);
    ASSERT_EQ(g_requests[0], "mod1");

    // same ch on a re-registration: no second fetch
    reg.onModuleId("mod1", idMsg("abc123"), 2000);
    ASSERT_EQ(g_requests.size(), 1u);

    // legacy module (no ch): no fetch
    reg.onModuleId("mod2", Json::object(), 2000);
    ASSERT_EQ(g_requests.size(), 1u);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_fetch_retries ()
{
    std::cout << "Testing: fetch retry - 3 tries, 5 s apart..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    reg.onModuleId("mod1", idMsg("abc123"), 0);      // try 1 (immediate)
    ASSERT_EQ(g_requests.size(), 1u);

    reg.tick(4000);                                 // too early
    ASSERT_EQ(g_requests.size(), 1u);
    reg.tick(5001);                                 // try 2
    ASSERT_EQ(g_requests.size(), 2u);
    reg.tick(10001);                                // try 3
    ASSERT_EQ(g_requests.size(), 3u);
    reg.tick(15001);                                // exhausted -> warning
    ASSERT_EQ(g_requests.size(), 3u);
    ASSERT_EQ(g_warnings.size(), 1u);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_advert_ingest ()
{
    std::cout << "Testing: advert ingest, hash check, deltas..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    const std::string adv = advertOf("camera", "mod1");
    // wrong ch -> dropped + warning, nothing registered
    reg.onModuleCaps("mod1", Json{{"caps", Json::array({adv})}, {"ch", "deadbeef"}}, 1000);
    ASSERT_TRUE(reg.namespaces().empty());
    ASSERT_EQ(g_warnings.size(), 1u);

    // correct ch -> registered + caps delta
    Json push = Json{{"caps", Json::array({adv})}};
    const std::string real_ch = de::comm::capAdvertHash({adv});
    push["ch"] = real_ch;
    reg.onModuleCaps("mod1", push, 1000);

    ASSERT_EQ(reg.namespaces().size(), 1u);
    ASSERT_TRUE(reg.hasAction("camera", "do_it"));
    ASSERT_EQ(reg.ownerModule("camera"), "mod1");
    ASSERT_FALSE(reg.advertOf("camera").is_null());
    ASSERT_TRUE(reg.advertOf("camera")["ns"] == "camera");
    ASSERT_EQ(g_gcs.size(), 1u);
    ASSERT_TRUE(g_gcs[0]["ms"]["caps"]["camera"]["ch"] == real_ch);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_namespace_conflict ()
{
    std::cout << "Testing: namespace conflict rejected, same-module adverts kept..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    const std::string adv_cam = advertOf("camera", "mod1");
    const std::string adv_sdr = advertOf("sdr", "mod1");
    const std::string ch1 = de::comm::capAdvertHash({adv_cam, adv_sdr});
    reg.onModuleCaps("mod1", Json{{"caps", {adv_cam, adv_sdr}}, {"ch", ch1}}, 0);
    ASSERT_EQ(reg.namespaces().size(), 2u);

    // mod2 claims camera -> refused; its other advert still lands
    g_warnings.clear();
    const std::string adv_cam2 = advertOf("camera", "mod2");
    const std::string adv_gpio = advertOf("gpio", "mod2");
    const std::string ch2 = de::comm::capAdvertHash({adv_cam2, adv_gpio});
    reg.onModuleCaps("mod2", Json{{"caps", {adv_cam2, adv_gpio}}, {"ch", ch2}}, 0);

    ASSERT_EQ(reg.ownerModule("camera"), "mod1");   // conflict refused
    ASSERT_EQ(reg.ownerModule("gpio"), "mod2");     // other advert accepted
    ASSERT_FALSE(g_warnings.empty());
    ASSERT_TRUE(g_warnings[0].find("already used by") != std::string::npos);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_module_death ()
{
    std::cout << "Testing: module death removes entries + state..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    const std::string adv = advertOf("camera", "mod1");
    reg.onModuleCaps("mod1", Json{{"caps", {adv}}, {"ch", de::comm::capAdvertHash({adv})}}, 0);
    reg.onModuleState("mod1", Json{{"ns","camera"},{"s",{{"recording",true}}}});
    ASSERT_FALSE(reg.stateOf("camera").is_null());

    g_gcs.clear();
    reg.onModuleRemoved("mod1");
    ASSERT_TRUE(reg.namespaces().empty());
    ASSERT_TRUE(reg.stateOf("camera").is_null());
    // delta: caps.camera == null AND state.camera == null
    ASSERT_EQ(g_gcs.size(), 1u);
    ASSERT_TRUE(g_gcs[0]["ms"]["caps"]["camera"].is_null());
    ASSERT_TRUE(g_gcs[0]["ms"]["state"]["camera"].is_null());

    std::cout << "passed" << std::endl;
    return true;
}


bool test_state_ownership_and_merge ()
{
    std::cout << "Testing: state ownership + merge vs full..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    const std::string adv = advertOf("camera", "mod1");
    reg.onModuleCaps("mod1", Json{{"caps", {adv}}, {"ch", de::comm::capAdvertHash({adv})}}, 0);

    // owner merges keys
    reg.onModuleState("mod1", Json{{"ns","camera"},{"s",{{"a",1}}}});
    reg.onModuleState("mod1", Json{{"ns","camera"},{"s",{{"b",2}}}});
    Json st = reg.stateOf("camera");
    ASSERT_EQ(st["a"], 1);
    ASSERT_EQ(st["b"], 2);

    // full replaces
    reg.onModuleState("mod1", Json{{"ns","camera"},{"s",{{"c",3}}},{"full",true}});
    st = reg.stateOf("camera");
    ASSERT_FALSE(st.contains("a"));
    ASSERT_EQ(st["c"], 3);

    // non-owner is dropped
    reg.onModuleState("mod2", Json{{"ns","camera"},{"s",{{"c",9}}}});
    ASSERT_EQ(reg.stateOf("camera")["c"], 3);

    // unknown ns is dropped
    reg.onModuleState("mod2", Json{{"ns","other"},{"s",{{"x",1}}}});
    ASSERT_TRUE(reg.stateOf("other").is_null());

    // state delta flush: coalesced, sent on tick (<= 2/s)
    g_gcs.clear();
    reg.onModuleState("mod1", Json{{"ns","camera"},{"s",{{"c",4}}}});
    reg.tick(600);                                   // first flush goes
    ASSERT_EQ(g_gcs.size(), 1u);
    reg.onModuleState("mod1", Json{{"ns","camera"},{"s",{{"c",5}}}});
    reg.tick(700);                                   // < 500 ms: no send
    ASSERT_EQ(g_gcs.size(), 1u);
    reg.tick(1200);                                  // >= 500 ms: flush
    ASSERT_EQ(g_gcs.size(), 2u);
    ASSERT_EQ(g_gcs.back()["ms"]["state"]["camera"]["c"], 5);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_gcs_full_snapshot ()
{
    std::cout << "Testing: 1089 {r:true} full snapshot + bridge stubs..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    const std::string adv = advertOf("camera", "mod1");
    reg.onModuleCaps("mod1", Json{{"caps", {adv}}, {"ch", de::comm::capAdvertHash({adv})}}, 0);
    reg.onModuleState("mod1", Json{{"ns","camera"},{"s",{{"recording",true}}}});
    g_gcs.clear();

    reg.onGcsRequest("gcs_42");
    ASSERT_EQ(g_gcs.size(), 1u);
    const Json& ms = g_gcs[0]["ms"];
    ASSERT_EQ(g_gcs[0]["t"], "gcs_42");
    ASSERT_TRUE(ms["full"] == true);
    ASSERT_TRUE(ms["caps"]["camera"]["advert"]["ns"] == "camera");
    ASSERT_EQ(ms["state"]["camera"]["recording"], true);
    // bridge-only namespaces present with src:bridge and no advert
    ASSERT_TRUE(ms["caps"]["telemetry"]["src"] == "bridge");
    ASSERT_FALSE(ms["caps"]["telemetry"].contains("advert"));
    // swarm left the bridge stubs in DE-0147 - de_mavlink advertises it
    ASSERT_FALSE(ms["caps"].contains("swarm"));

    // MP-0510: de_comm's own comm state - the accepted package schemas
    // verbatim (the list js_opDeploy.js reads as state.comm.pkg_schemas)
    // plus this build's version string
    ASSERT_TRUE(ms["state"]["comm"]["pkg_schemas"].is_array());
    ASSERT_EQ(ms["state"]["comm"]["pkg_schemas"].size(),
              de::mission_supervisor::SV_ACCEPTED_PACKAGE_SCHEMAS.size());
    for (size_t i = 0; i < de::mission_supervisor::SV_ACCEPTED_PACKAGE_SCHEMAS.size(); ++i)
    {
        ASSERT_EQ(ms["state"]["comm"]["pkg_schemas"][i],
                  de::mission_supervisor::SV_ACCEPTED_PACKAGE_SCHEMAS[i]);
    }
    ASSERT_TRUE(ms["state"]["comm"]["de_version"].is_string());

    std::cout << "passed" << std::endl;
    return true;
}


bool test_refused_advert_not_refetched ()
{
    std::cout << "Testing: a refused advert is not re-fetched per ID; owner death frees the ns..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    const std::string adv1 = advertOf("camera", "mod1");
    reg.onModuleCaps("mod1", Json{{"caps", {adv1}}, {"ch", de::comm::capAdvertHash({adv1})}}, 0);

    // mod2 advertises the same ns: fetched once, refused, warned once
    const std::string adv2 = advertOf("camera", "mod2");
    const std::string ch2 = de::comm::capAdvertHash({adv2});
    reg.onModuleId("mod2", idMsg(ch2), 0);
    ASSERT_EQ(g_requests.size(), 1u);
    reg.onModuleCaps("mod2", Json{{"caps", {adv2}}, {"ch", ch2}}, 0);
    const size_t warns = g_warnings.size();

    // periodic ID refreshes with the same ch: no new fetch, no new warning
    reg.onModuleId("mod2", idMsg(ch2), 1000);
    reg.onModuleId("mod2", idMsg(ch2), 2000);
    ASSERT_EQ(g_requests.size(), 1u);
    ASSERT_EQ(g_warnings.size(), warns);

    // the owner dies: mod2's next ID fetches again and it takes the ns
    reg.onModuleRemoved("mod1");
    reg.onModuleId("mod2", idMsg(ch2), 3000);
    ASSERT_EQ(g_requests.size(), 2u);
    reg.onModuleCaps("mod2", Json{{"caps", {adv2}}, {"ch", ch2}}, 3000);
    ASSERT_EQ(reg.ownerModule("camera"), "mod2");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_owner_death_refetches_only_clashed ()
{
    std::cout << "Testing: owner death re-fetches only modules refused one of its namespaces..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    // mod1 owns camera; mod2 was refused camera; mod3 owns gpio (no clash);
    // mod4 was refused sdr (owned by mod5, which stays alive)
    const std::string a1 = advertOf("camera", "mod1");
    const std::string a2 = advertOf("camera", "mod2");
    const std::string a3 = advertOf("gpio", "mod3");
    const std::string a5 = advertOf("sdr", "mod5");
    const std::string a4 = advertOf("sdr", "mod4");
    const std::string c2 = de::comm::capAdvertHash({a2});
    const std::string c3 = de::comm::capAdvertHash({a3});
    const std::string c4 = de::comm::capAdvertHash({a4});
    reg.onModuleCaps("mod1", Json{{"caps", {a1}}, {"ch", de::comm::capAdvertHash({a1})}}, 0);
    reg.onModuleCaps("mod2", Json{{"caps", {a2}}, {"ch", c2}}, 0);
    reg.onModuleCaps("mod3", Json{{"caps", {a3}}, {"ch", c3}}, 0);
    reg.onModuleCaps("mod5", Json{{"caps", {a5}}, {"ch", de::comm::capAdvertHash({a5})}}, 0);
    reg.onModuleCaps("mod4", Json{{"caps", {a4}}, {"ch", c4}}, 0);
    ASSERT_EQ(reg.ownerModule("camera"), "mod1");
    ASSERT_EQ(reg.ownerModule("sdr"), "mod5");

    reg.onModuleRemoved("mod1");
    g_requests.clear();
    reg.onModuleId("mod2", idMsg(c2), 1000);
    reg.onModuleId("mod3", idMsg(c3), 1000);
    reg.onModuleId("mod4", idMsg(c4), 1000);
    ASSERT_EQ(g_requests.size(), 1u);          // only mod2
    ASSERT_EQ(g_requests[0], "mod2");

    // mod2 takes camera; a second death of an unrelated owner re-fetches nobody
    reg.onModuleCaps("mod2", Json{{"caps", {a2}}, {"ch", c2}}, 1000);
    ASSERT_EQ(reg.ownerModule("camera"), "mod2");
    reg.onModuleRemoved("mod3");
    g_requests.clear();
    reg.onModuleId("mod2", idMsg(c2), 2000);
    reg.onModuleId("mod4", idMsg(c4), 2000);
    ASSERT_EQ(g_requests.size(), 0u);

    // the sdr owner dies: mod4 is re-fetched and takes sdr
    reg.onModuleRemoved("mod5");
    reg.onModuleId("mod4", idMsg(c4), 3000);
    ASSERT_EQ(g_requests.size(), 1u);
    reg.onModuleCaps("mod4", Json{{"caps", {a4}}, {"ch", c4}}, 3000);
    ASSERT_EQ(reg.ownerModule("sdr"), "mod4");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_has_action_deprecated_alias ()
{
    std::cout << "Testing: hasAction resolves deprecated_alias..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    const std::string adv = Json{{"schema","de.cap/1"},{"ns","camera"},{"module","m"},{"ver","1"},
        {"actions", {{"capture", {{"deprecated_alias","take_photo"}}}}}}.dump();
    reg.onModuleCaps("mod1", Json{{"caps", {adv}}, {"ch", de::comm::capAdvertHash({adv})}}, 0);
    ASSERT_TRUE(reg.hasAction("camera", "capture"));
    ASSERT_TRUE(reg.hasAction("camera", "take_photo"));
    ASSERT_FALSE(reg.hasAction("camera", "record"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_perceive_advert ()
{
    std::cout << "Testing: perceive adverts (de_perceive/de_ir_camera records) register per cam_id + state..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    // same shape de_perceive and de_ir_camera advertise: one namespace per
    // cam_id (perceive_<cam_id>) carrying the {backend, classes[], cam_id,
    // fps, hfov} record as declared state defaults
    const std::string adv = Json{{"schema","de.cap/1"},{"ns","perceive_de_trk"},{"module","de_perceive"},{"ver","1.0"},
        {"state", {
            {"cam_id",  {{"type","string"},{"default","DE-TRK"},{"desc","obs cam_id"}}},
            {"backend", {{"type","string"},{"default","onnx"}}},
            {"classes", {{"type","array"},{"items",{{"type","string"}}},{"default",{"car","person"}}}},
            {"fps",     {{"type","number"},{"min",0.0},{"default",15.0}}},
            {"hfov",    {{"type","number"},{"min",0.0},{"default",62.2}}}
        }}}.dump();
    reg.onModuleCaps("mod1", Json{{"caps", {adv}}, {"ch", de::comm::capAdvertHash({adv})}}, 0);

    ASSERT_EQ(reg.ownerModule("perceive_de_trk"), "mod1");
    const Json a = reg.advertOf("perceive_de_trk");
    ASSERT_TRUE(a["state"]["classes"]["default"].is_array());
    ASSERT_EQ(a["state"]["classes"]["default"].size(), 2u);
    ASSERT_TRUE(a["state"]["cam_id"]["default"] == "DE-TRK");

    // a second perceiver on another cam_id (thermal) owns its own namespace
    // alongside — both stay visible to the validator and the AI list
    const std::string adv2 = Json{{"schema","de.cap/1"},{"ns","perceive_de_thermal"},{"module","de_ir_camera"},{"ver","0.9"},
        {"state", {
            {"cam_id",  {{"type","string"},{"default","DE-THERMAL"}}},
            {"classes", {{"type","array"},{"items",{{"type","string"}}},{"default",{"hotspot"}}}}
        }}}.dump();
    g_warnings.clear();
    reg.onModuleCaps("mod2", Json{{"caps", {adv2}}, {"ch", de::comm::capAdvertHash({adv2})}}, 0);
    ASSERT_TRUE(g_warnings.empty());
    ASSERT_EQ(reg.ownerModule("perceive_de_trk"), "mod1");
    ASSERT_EQ(reg.ownerModule("perceive_de_thermal"), "mod2");
    ASSERT_TRUE(reg.advertOf("perceive_de_thermal")["state"]["classes"]["default"][0] == "hotspot");

    // a second perceiver on the SAME cam_id may not steal that namespace
    const std::string adv3 = Json{{"schema","de.cap/1"},{"ns","perceive_de_trk"},{"module","de_perceive"},{"ver","1.1"},
        {"state", {
            {"cam_id",  {{"type","string"},{"default","DE-TRK"}}},
            {"classes", {{"type","array"},{"items",{{"type","string"}}},{"default",{"boat"}}}}
        }}}.dump();
    g_warnings.clear();
    reg.onModuleCaps("mod3", Json{{"caps", {adv3}}, {"ch", de::comm::capAdvertHash({adv3})}}, 0);
    ASSERT_FALSE(g_warnings.empty());
    ASSERT_EQ(reg.ownerModule("perceive_de_trk"), "mod1");
    ASSERT_EQ(reg.advertOf("perceive_de_trk")["state"]["classes"]["default"].size(), 2u);

    // each published record lands as live state under its own owner
    reg.onModuleState("mod1", Json{{"ns","perceive_de_trk"},{"s",{
        {"cam_id","DE-TRK"},{"backend","onnx"},{"classes",{"car","person"}},{"fps",15.0},{"hfov",62.2}}}});
    reg.onModuleState("mod2", Json{{"ns","perceive_de_thermal"},{"s",{
        {"cam_id","DE-THERMAL"},{"backend","thermal"},{"classes",{"hotspot"}},{"fps",9.0},{"hfov",0.0}}}});
    const Json s = reg.stateOf("perceive_de_trk");
    ASSERT_TRUE(s["cam_id"] == "DE-TRK");
    ASSERT_EQ(s["classes"].size(), 2u);
    ASSERT_TRUE(s["classes"][1] == "person");
    ASSERT_TRUE(reg.stateOf("perceive_de_thermal")["classes"][0] == "hotspot");

    // and non-owners cannot write another perceiver's state
    reg.onModuleState("mod2", Json{{"ns","perceive_de_trk"},{"s",{{"cam_id","X"}}}});
    reg.onModuleState("mod3", Json{{"ns","perceive_de_trk"},{"s",{{"cam_id","Y"}}}});
    ASSERT_TRUE(reg.stateOf("perceive_de_trk")["cam_id"] == "DE-TRK");
    reg.onModuleState("mod1", Json{{"ns","perceive_de_thermal"},{"s",{{"cam_id","Z"}}}});
    ASSERT_TRUE(reg.stateOf("perceive_de_thermal")["cam_id"] == "DE-THERMAL");

    std::cout << "passed" << std::endl;
    return true;
}


static std::string perceiveAdvert (const std::string& ns, const std::string& cam_id)
{
    Json state = {{"classes", {{"type","array"},{"items",{{"type","string"}}},{"default",{"car"}}}}};
    if (!cam_id.empty()) state["cam_id"] = {{"type","string"},{"default",cam_id}};
    return Json{{"schema","de.cap/1"},{"ns",ns},{"module","de_perceive"},{"ver","1.0"},
                {"state", state}}.dump();
}


static void addPerceiver (CCapabilityRegistry& reg, const std::string& module,
                          const std::string& ns, const std::string& cam_id)
{
    const std::string adv = perceiveAdvert(ns, cam_id);
    reg.onModuleCaps(module, Json{{"caps", {adv}}, {"ch", de::comm::capAdvertHash({adv})}}, 0);
}


bool test_perceive_cam_routing ()
{
    std::cout << "Testing: MP-0215 cam-scoped perceive event routing (resolveCamNamespace / eventOwnerModule)..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();

    // empty registry: nothing resolves
    wire(reg);
    ASSERT_TRUE(reg.resolveCamNamespace("perceive", "").empty());
    ASSERT_TRUE(reg.resolveCamNamespace("perceive", "DE-TRK").empty());
    ASSERT_TRUE(reg.eventOwnerModule("perceive", "DE-TRK").empty());

    // single member: no pin -> the sole member; matching pin -> it;
    // a miss -> none (never the sole member by default)
    addPerceiver(reg, "mod1", "perceive_de_trk", "DE-TRK");
    ASSERT_EQ(reg.resolveCamNamespace("perceive", ""), "perceive_de_trk");
    ASSERT_EQ(reg.eventOwnerModule("perceive", ""), "mod1");
    ASSERT_EQ(reg.resolveCamNamespace("perceive", "DE-TRK"), "perceive_de_trk");
    ASSERT_EQ(reg.eventOwnerModule("perceive", "DE-TRK"), "mod1");
    ASSERT_TRUE(reg.resolveCamNamespace("perceive", "cam9").empty());
    ASSERT_TRUE(reg.eventOwnerModule("perceive", "cam9").empty());

    // pin normalized like perceiveNamespace(): case, '.'/'-' forms and the
    // namespace suffix all reach the same member
    ASSERT_EQ(reg.eventOwnerModule("perceive", "de-trk"), "mod1");
    ASSERT_EQ(reg.eventOwnerModule("perceive", "De.Trk"), "mod1");
    ASSERT_EQ(reg.eventOwnerModule("perceive", "de_trk"), "mod1");

    // several members: the pin picks its member; no pin is ambiguous ->
    // deterministic drop, never fan-out
    addPerceiver(reg, "mod2", "perceive_de_thermal", "DE-THERMAL");
    ASSERT_EQ(reg.eventOwnerModule("perceive", "DE-TRK"), "mod1");
    ASSERT_EQ(reg.eventOwnerModule("perceive", "DE-THERMAL"), "mod2");
    ASSERT_EQ(reg.eventOwnerModule("perceive", "de.thermal"), "mod2");
    ASSERT_TRUE(reg.resolveCamNamespace("perceive", "").empty());
    ASSERT_TRUE(reg.eventOwnerModule("perceive", "").empty());
    ASSERT_TRUE(reg.eventOwnerModule("perceive", "cam9").empty());

    // live state cam_id wins over the namespace name: a member re-pointed
    // at another camera is matched by its published cam_id
    reg.onModuleState("mod2", Json{{"ns","perceive_de_thermal"},{"s",{{"cam_id","IR-2"}}}});
    ASSERT_EQ(reg.eventOwnerModule("perceive", "ir-2"), "mod2");

    // nor by its advert default: a member publishing a live cam_id serves
    // that camera only - the declared cam_id is stale once live state
    // re-points the member elsewhere
    addPerceiver(reg, "mod5", "perceive_aux", "FRONT-CAM");
    ASSERT_EQ(reg.eventOwnerModule("perceive", "front-cam"), "mod5");
    reg.onModuleState("mod5", Json{{"ns","perceive_aux"},{"s",{{"cam_id","BACK-CAM"}}}});
    ASSERT_TRUE(reg.eventOwnerModule("perceive", "front-cam").empty());
    ASSERT_EQ(reg.eventOwnerModule("perceive", "back-cam"), "mod5");

    // bare plus member: no pin -> the bare owner; a pin -> only the
    // cam-matched member, never the bare owner; a miss -> none
    addPerceiver(reg, "mod3", "perceive", "");
    ASSERT_EQ(reg.eventOwnerModule("perceive", ""), "mod3");
    ASSERT_EQ(reg.eventOwnerModule("perceive", "DE-TRK"), "mod1");
    ASSERT_EQ(reg.eventOwnerModule("perceive", "DE-THERMAL"), "mod2");
    ASSERT_TRUE(reg.eventOwnerModule("perceive", "cam9").empty());

    // a cam-scoped namespace named directly routes to its owner; other
    // namespaces route exactly as before, the cam ignored
    ASSERT_EQ(reg.eventOwnerModule("perceive_de_trk", ""), "mod1");
    ASSERT_EQ(reg.eventOwnerModule("perceive_de_trk", "DE-THERMAL"), "mod1");
    const std::string adv = advertOf("tracker", "mod4");
    reg.onModuleCaps("mod4", Json{{"caps", {adv}}, {"ch", de::comm::capAdvertHash({adv})}}, 0);
    ASSERT_EQ(reg.eventOwnerModule("tracker", ""), "mod4");
    ASSERT_EQ(reg.eventOwnerModule("tracker", "DE-TRK"), "mod4");
    ASSERT_TRUE(reg.eventOwnerModule("nosuch", "DE-TRK").empty());

    std::cout << "passed" << std::endl;
    return true;
}


bool test_event_pattern_adverts ()
{
    std::cout << "Testing: PF-02 adverts (resources + event_patterns) register..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    // an advert carrying ONLY the new keys registers like any other
    const std::string adv = Json{{"schema","de.cap/1"},{"ns","gpio"},{"module","m"},{"ver","1"},
        {"resources", {{"led","out"},{"btn","in"}}},
        {"event_patterns", {
            {"*.went_on", {{"kind","fact"},{"payload",{{"v",{{"type","int"}}},{"src",{{"type","string"}}}}}}},
            {"*.on",      {{"kind","command"},{"res",{"out"}}}}
        }}}.dump();
    reg.onModuleCaps("mod1", Json{{"caps", {adv}}, {"ch", de::comm::capAdvertHash({adv})}}, 0);
    ASSERT_EQ(reg.ownerModule("gpio"), "mod1");

    // the matcher resolves <key>.<verb> against the registered advert
    const Json a = reg.advertOf("gpio");
    using de::comm::capMatchEventPattern;
    ASSERT_TRUE(capMatchEventPattern(a, "led", "went_on", "fact") != nullptr);
    ASSERT_TRUE(capMatchEventPattern(a, "led", "on", "command") != nullptr);
    ASSERT_TRUE(capMatchEventPattern(a, "btn", "on", "command") == nullptr);
    ASSERT_TRUE(capMatchEventPattern(a, "led", "on", "fact") == nullptr);

    // the pre-PF-02 fake stays rejected: a dotted/wildcard events key
    // drops the whole advert
    g_warnings.clear();
    const std::string bad = Json{{"schema","de.cap/1"},{"ns","sdr"},{"module","m2"},{"ver","1"},
        {"events", {{"*.went_on", Json::object()}}}}.dump();
    reg.onModuleCaps("mod2", Json{{"caps", {bad}}, {"ch", de::comm::capAdvertHash({bad})}}, 0);
    ASSERT_TRUE(reg.advertOf("sdr").is_null());

    // a malformed PF-02 key also drops the whole advert
    const std::string bad2 = Json{{"schema","de.cap/1"},{"ns","sdr"},{"module","m2"},{"ver","1"},
        {"event_patterns", {{"went_on", Json::object()}}}}.dump();
    reg.onModuleCaps("mod2", Json{{"caps", {bad2}}, {"ch", de::comm::capAdvertHash({bad2})}}, 0);
    ASSERT_TRUE(reg.advertOf("sdr").is_null());

    std::cout << "passed" << std::endl;
    return true;
}


bool test_camera_cam_id_map ()
{
    std::cout << "Testing: per-unit cam_id map - distinct ids silent, duplicates warned..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    // two camera modules with distinct cam_ids: map has both, no warning
    const std::string adv_cam  = cameraAdvert("camera",  "mod1", {"cam0"});
    const std::string adv_cam2 = cameraAdvert("camera2", "mod2", {"cam1", ""});
    reg.onModuleCaps("mod1", Json{{"caps", {adv_cam}},
                     {"ch", de::comm::capAdvertHash({adv_cam})}}, 0);
    reg.onModuleCaps("mod2", Json{{"caps", {adv_cam2}},
                     {"ch", de::comm::capAdvertHash({adv_cam2})}}, 0);

    std::map<std::string, std::set<std::string>> owners = reg.cameraIdOwners();
    ASSERT_EQ(owners.size(), 2u);
    ASSERT_TRUE(owners["cam0"].count("mod1") == 1u);
    ASSERT_TRUE(owners["cam1"].count("mod2") == 1u);
    ASSERT_TRUE(g_warnings.empty());

    // same cam_id in camera and camera2: one warning naming both modules,
    // the advert still lands (unlike the namespace clash nothing refused)
    wire(reg);
    reg.onModuleCaps("mod1", Json{{"caps", {adv_cam}},
                     {"ch", de::comm::capAdvertHash({adv_cam})}}, 0);
    const std::string adv_dup = cameraAdvert("camera2", "mod2", {"cam0"});
    reg.onModuleCaps("mod2", Json{{"caps", {adv_dup}},
                     {"ch", de::comm::capAdvertHash({adv_dup})}}, 0);
    ASSERT_EQ(g_warnings.size(), 1u);
    ASSERT_TRUE(g_warnings[0].find("cam0") != std::string::npos);
    ASSERT_TRUE(g_warnings[0].find("mod1") != std::string::npos);
    ASSERT_TRUE(g_warnings[0].find("mod2") != std::string::npos);
    ASSERT_EQ(reg.ownerModule("camera2"), "mod2");   // the advert still landed
    owners = reg.cameraIdOwners();
    ASSERT_EQ(owners["cam0"].size(), 2u);

    // a cam_id claimed twice inside one module's advert set warns too
    g_warnings.clear();
    const std::string adv_self = cameraAdvert("camera3", "mod3", {"cam9", "cam9"});
    reg.onModuleCaps("mod3", Json{{"caps", {adv_self}},
                     {"ch", de::comm::capAdvertHash({adv_self})}}, 0);
    ASSERT_EQ(g_warnings.size(), 1u);
    ASSERT_TRUE(g_warnings[0].find("cam9") != std::string::npos);
    ASSERT_TRUE(g_warnings[0].find("mod3") != std::string::npos);
    ASSERT_EQ(reg.cameraIdOwners()["cam9"].size(), 1u);

    // a re-advertised set drops cam_ids the module no longer claims;
    // a dead module frees its claims
    const std::string adv_none = cameraAdvert("camera2", "mod2", {""});
    reg.onModuleCaps("mod2", Json{{"caps", {adv_none}},
                     {"ch", de::comm::capAdvertHash({adv_none})}}, 1000);
    ASSERT_EQ(reg.cameraIdOwners()["cam0"].size(), 1u);
    reg.onModuleRemoved("mod1");
    ASSERT_TRUE(reg.cameraIdOwners().count("cam0") == 0u);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_camera_overlay_route ()
{
    std::cout << "Testing: overlay t routes to the sole cam_id owner, else fan-out..." << std::endl;
    CCapabilityRegistry& reg = CCapabilityRegistry::getInstance();
    wire(reg);

    // two camera modules owning cam0 / cam1: a module-sourced overlay
    // targets the owning module only
    const std::string adv_cam  = cameraAdvert("camera",  "mod1", {"cam0"});
    const std::string adv_cam2 = cameraAdvert("camera2", "mod2", {"cam1", ""});
    reg.onModuleCaps("mod1", Json{{"caps", {adv_cam}},
                     {"ch", de::comm::capAdvertHash({adv_cam})}}, 0);
    reg.onModuleCaps("mod2", Json{{"caps", {adv_cam2}},
                     {"ch", de::comm::capAdvertHash({adv_cam2})}}, 0);

    ASSERT_EQ(reg.cameraOverlayRouteModule("cam0", true), "mod1");
    ASSERT_EQ(reg.cameraOverlayRouteModule("cam1", true), "mod2");

    // fallbacks that keep fan-out: empty t, unknown t (e.g. advert not
    // arrived yet, or a device-name target), GCS-originated overlays
    ASSERT_TRUE(reg.cameraOverlayRouteModule("", true).empty());
    ASSERT_TRUE(reg.cameraOverlayRouteModule("cam9", true).empty());
    ASSERT_TRUE(reg.cameraOverlayRouteModule("DE-TRK", true).empty());
    ASSERT_TRUE(reg.cameraOverlayRouteModule("cam0", false).empty());

    // a cam_id claimed by two modules is ambiguous - no arbitrary pick
    const std::string adv_dup = cameraAdvert("camera3", "mod3", {"cam0"});
    reg.onModuleCaps("mod3", Json{{"caps", {adv_dup}},
                     {"ch", de::comm::capAdvertHash({adv_dup})}}, 0);
    ASSERT_TRUE(reg.cameraOverlayRouteModule("cam0", true).empty());
    ASSERT_EQ(reg.cameraOverlayRouteModule("cam1", true), "mod2");

    // routing follows the map: once the duplicate claim drops the
    // remaining owner wins, and a dead owner releases the route
    const std::string adv_none = cameraAdvert("camera3", "mod3", {""});
    reg.onModuleCaps("mod3", Json{{"caps", {adv_none}},
                     {"ch", de::comm::capAdvertHash({adv_none})}}, 1000);
    ASSERT_EQ(reg.cameraOverlayRouteModule("cam0", true), "mod1");
    reg.onModuleRemoved("mod1");
    ASSERT_TRUE(reg.cameraOverlayRouteModule("cam0", true).empty());

    std::cout << "passed" << std::endl;
    return true;
}


int main ()
{
    std::cout << "=== Capability registry tests (P3-02) ===" << std::endl;

    if (!test_fetch_on_registration())      return 1;
    if (!test_fetch_retries())              return 1;
    if (!test_advert_ingest())              return 1;
    if (!test_namespace_conflict())         return 1;
    if (!test_module_death())               return 1;
    if (!test_state_ownership_and_merge())  return 1;
    if (!test_gcs_full_snapshot())          return 1;
    if (!test_refused_advert_not_refetched()) return 1;
    if (!test_has_action_deprecated_alias())  return 1;
    if (!test_owner_death_refetches_only_clashed()) return 1;
    if (!test_perceive_advert())            return 1;
    if (!test_perceive_cam_routing())       return 1;
    if (!test_event_pattern_adverts())      return 1;
    if (!test_camera_cam_id_map())          return 1;
    if (!test_camera_overlay_route())       return 1;

    std::cout << "=== all tests passed ===" << std::endl;
    return 0;
}
