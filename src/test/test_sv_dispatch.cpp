/**
 * @file test_sv_dispatch.cpp
 * @brief standalone test for the P3-03 action dispatch planner and the
 *        pending-invoke tracker (sv_action_dispatch - pure, no IO).
 *
 * Covers the task's standalone cases:
 *   - advertised invoke path        (registry has ns.act -> INVOKE/6543)
 *   - legacy bridge fallback        (no advert, bridge builder exists)
 *   - unavailable action            (neither advert nor bridge)
 *   - timeout -> one same-id resend -> ACTION_TIMEOUT
 *   - late result                   (result after the timeout)
 *   - restart-unknown result        (result for an id never sent)
 */

#include <cstdio>
#include <map>
#include <string>

#include "../de_mission_supervisor/sv_action_dispatch.hpp"
#include "../de_common/de_databus/cap_schema.hpp"
#include "../de_mission_supervisor/sv_action_bridge.hpp"
#include "../de_common/de_databus/messages.hpp"

using namespace de::mission_supervisor;

static int g_fails = 0;
static int g_checks = 0;

#define CHECK(cond, name) do { \
    ++g_checks; \
    if (!(cond)) { ++g_fails; \
        std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, name); } \
} while (0)


// fake registry view - adverts keyed by ns, each owned by one module
class FakeRegistry : public ISvCapRegistryView
{
    public:
        std::map<std::string, Json_de>    adverts;   // ns -> advert
        std::map<std::string, std::string> owners;   // ns -> module_id

        bool hasAction (const std::string& ns, const std::string& act) const override
        {
            auto it = adverts.find(ns);
            if (it == adverts.end() || !it->second.is_object()) return false;
            // same lookup as the real registry: by name or deprecated_alias
            return de::comm::capFindAction(it->second, act) != nullptr;
        }
        std::string ownerModule (const std::string& ns) const override
        {
            auto it = owners.find(ns);
            return (it == owners.end()) ? std::string() : it->second;
        }
        Json_de advertOf (const std::string& ns) const override
        {
            auto it = adverts.find(ns);
            return (it == adverts.end()) ? Json_de() : it->second;
        }
        std::vector<std::string> namespaces () const override
        {
            std::vector<std::string> out;
            for (const auto& kv : adverts) out.push_back(kv.first);
            for (const auto& kv : owners)
                if (adverts.find(kv.first) == adverts.end()) out.push_back(kv.first);
            return out;
        }
};


static SvRow actionRow (const std::string& what, const Json_de& with)
{
    SvRow r;
    r.kind = "action";
    r.at_seq = 5;
    r.anchor_on = "reached";
    r.extra = {{"do", what}, {"with", with}};
    return r;
}


static void test_invoke_plan ()
{
    FakeRegistry reg;
    reg.adverts["camera"] = {
        {"schema", "de.cap/1"},
        {"ns", "camera"},
        {"module", "CAM1"},
        {"actions", {
            {"capture", {
                {"desc", "Take photos"},
                {"params", Json_de::object()},
                {"timeout_s", 15}
            }}
        }}
    };
    reg.owners["camera"] = "CAM1";

    const SvRow row = actionRow("camera.capture", {{"count", 3}});
    const SvDispatchPlan p = svPlanActionDispatch(row, "run1:2:7", reg);

    CHECK(p.kind == SvDispatchPlanKind::INVOKE, "invoke: plan kind");
    CHECK(p.module_id == "CAM1",                 "invoke: owner module");
    CHECK(p.timeout_s == 15,                     "invoke: advert timeout_s");
    CHECK(p.invoke_ms.value("id", "") == "run1:2:7",  "invoke: id");
    CHECK(p.invoke_ms.value("ns", "") == "camera",    "invoke: ns");
    CHECK(p.invoke_ms.value("act", "") == "capture",  "invoke: act");
    CHECK(p.invoke_ms["p"].value("count", 0) == 3,    "invoke: params verbatim");
    CHECK(p.invoke_ms.value("dl", 0.0) == 15.0,       "invoke: dl = timeout_s");
}


static void test_invoke_default_timeout ()
{
    FakeRegistry reg;
    reg.adverts["gpio"] = {
        {"ns", "gpio"},
        {"module", "GPIO1"},
        {"actions", {{"write", {{"params", Json_de::object()}}}}}  // no timeout_s
    };
    reg.owners["gpio"] = "GPIO1";

    const SvRow row = actionRow("gpio.write", {{"pin", 4}, {"value", 1}});
    const SvDispatchPlan p = svPlanActionDispatch(row, "r:1:0", reg);

    CHECK(p.kind == SvDispatchPlanKind::INVOKE, "default dl: kind");
    CHECK(p.timeout_s == 10,                    "default dl: 10 s");
    CHECK(p.invoke_ms.value("dl", 0.0) == 10.0, "default dl: dl field");
}


static void test_invoke_timeout_rounding_and_alias ()
{
    FakeRegistry reg;
    reg.adverts["camera"] = {
        {"ns", "camera"}, {"module", "CAM1"},
        {"actions", {{"capture", {{"timeout_s", 0.5}, {"deprecated_alias", "take_photo"}}}}}
    };
    reg.owners["camera"] = "CAM1";

    // 0.5 s rounds UP to 1 s - never a 0 s deadline
    SvDispatchPlan p = svPlanActionDispatch(actionRow("camera.capture", Json_de::object()), "r:1:1", reg);
    CHECK(p.timeout_s == 1,                    "timeout: 0.5 s -> 1 s");
    CHECK(p.invoke_ms.value("dl", 0.0) == 1.0, "timeout: dl 1");

    // the old (alias) name finds the same action and its timeout
    p = svPlanActionDispatch(actionRow("camera.take_photo", Json_de::object()), "r:1:2", reg);
    CHECK(p.kind == SvDispatchPlanKind::INVOKE, "alias: invoke");
    CHECK(p.timeout_s == 1,                     "alias: advert timeout found");
}


static void test_bridge_fallback ()
{
    FakeRegistry reg;   // empty - nothing advertised

    // gpio.write has a legacy bridge builder
    const SvRow row = actionRow("gpio.write", {{"pin", 4}, {"value", 1}});
    const SvDispatchPlan p = svPlanActionDispatch(row, "r:1:1", reg);

    CHECK(p.kind == SvDispatchPlanKind::BRIDGE,        "bridge: kind");
    CHECK(p.bridge.msg_type == TYPE_AndruavMessage_GPIO_ACTION,
                                                       "bridge: msg type");
    CHECK(p.bridge.cmd.value("p", -1) == 4,            "bridge: pin");
    CHECK(p.bridge.cmd.value("v", -1) == 1,            "bridge: value");
}


static void test_bridge_only_stub_namespaces ()
{
    // bridge-only namespaces (telemetry/comm/p2p) carry no real
    // advert - even if a module advertised the ns stub-style, an action
    // the advert does not list must fall back to the bridge
    FakeRegistry reg;
    reg.adverts["telemetry"] = {{"ns", "telemetry"},
                                {"module", "NAV"},
                                {"actions", Json_de::object()}};  // no "pause"
    reg.owners["telemetry"] = "NAV";

    const SvRow row = actionRow("telemetry.pause", Json_de::object());
    const SvDispatchPlan p = svPlanActionDispatch(row, "r:1:2", reg);

    CHECK(p.kind == SvDispatchPlanKind::BRIDGE, "stub ns: bridge fallback");
    CHECK(p.bridge.msg_type == TYPE_AndruavMessage_RemoteExecute,
                                                "stub ns: RemoteExecute");

    // GL-0436: the pre-P1F p2p alias still reaches the same telemetry bridge
    const SvRow legacy_row = actionRow("p2p.pause_telemetry", Json_de::object());
    const SvDispatchPlan legacy_plan = svPlanActionDispatch(legacy_row, "r:1:3", reg);
    CHECK(legacy_plan.kind == SvDispatchPlanKind::BRIDGE, "p2p alias: bridge fallback");
    CHECK(legacy_plan.bridge.msg_type == TYPE_AndruavMessage_RemoteExecute,
                                                "p2p alias: RemoteExecute");
    CHECK(legacy_plan.bridge.cmd.value("Act", 0u) == (unsigned int) CONST_TELEMETRY_REQUEST_PAUSE,
                                                "p2p alias: pause action");
}


static void test_unavailable ()
{
    FakeRegistry reg;   // empty

    // sdr.* is a known-but-unsupported bridge stub -> UNAVAILABLE
    const SvRow stub = actionRow("sdr.sweep", {{"freq", 433}});
    const SvDispatchPlan p1 = svPlanActionDispatch(stub, "r:1:3", reg);
    CHECK(p1.kind == SvDispatchPlanKind::UNAVAILABLE, "unavailable: sdr stub");
    CHECK(!p1.note.empty(),                           "unavailable: note set");

    // a completely unknown namespace -> UNAVAILABLE
    const SvRow unknown = actionRow("warp.engage", Json_de::object());
    const SvDispatchPlan p2 = svPlanActionDispatch(unknown, "r:1:4", reg);
    CHECK(p2.kind == SvDispatchPlanKind::UNAVAILABLE, "unavailable: unknown ns");

    // bad bridge args -> UNAVAILABLE with the bridge's note
    const SvRow bad = actionRow("gpio.write", Json_de::object());
    const SvDispatchPlan p3 = svPlanActionDispatch(bad, "r:1:5", reg);
    CHECK(p3.kind == SvDispatchPlanKind::UNAVAILABLE, "unavailable: bad args");
    CHECK(p3.note.find("gpio.write") != std::string::npos,
                                                    "unavailable: bad-args note");
}


static void test_capability_satisfied ()
{
    // the "requires" check: a registry-owned namespace satisfies directly;
    // the legacy class callback counts only non-advertising modules
    FakeRegistry reg;
    reg.adverts["camera"] = {{"ns", "camera"}, {"module", "CAM1"},
                             {"actions", Json_de::object()}};
    reg.owners["camera"] = "CAM1";

    auto legacy_yes = [](const std::string&) { return true;  };
    auto legacy_no  = [](const std::string&) { return false; };

    // registry-owned -> satisfied even with no class mapping
    CHECK(svCapabilitySatisfied("camera", reg, {}, legacy_no),
                                                "caps: registry owns ns");

    // registry miss, mapped class has a legacy module -> satisfied
    CHECK(svCapabilitySatisfied("gpio", reg, {"gpio"}, legacy_yes),
                                                "caps: legacy class hit");

    // registry miss, mapped class holds only a Phase-3 module that did
    // NOT advertise the ns (callback reports false) -> missing
    CHECK(!svCapabilitySatisfied("gpio", reg, {"gpio"}, legacy_no),
                                                "caps: Phase-3 module != advert");

    // no advert, no module -> missing
    CHECK(!svCapabilitySatisfied("sound", reg, {"snd"}, legacy_no),
                                                "caps: nothing -> missing");

    // "comm"-style always-present is the callback's business, not the pure
    // checker's: an empty class list can never satisfy
    CHECK(!svCapabilitySatisfied("comm", reg, {}, nullptr),
                                                "caps: empty mapping missing");

    // bridge-only namespace: de_mavlink (fcb) advertises OTHER namespaces
    // (legacy callback says no) yet still serves telemetry -> satisfied
    const auto any_yes = [](const std::string&) { return true; };
    const auto any_no  = [](const std::string&) { return false; };
    CHECK(svCapabilitySatisfied("telemetry", reg, {"fcb"}, legacy_no, any_yes),
                                                "caps: bridge-only, advertising fcb ok");
    CHECK(!svCapabilitySatisfied("telemetry", reg, {"fcb"}, legacy_no, any_no),
                                                "caps: bridge-only, no fcb missing");
    // a non-bridge namespace ignores the any-class callback
    CHECK(!svCapabilitySatisfied("gpio", reg, {"gpio"}, legacy_no, any_yes),
                                                "caps: advert ns needs advert or legacy");
}


static void test_tracker_resend_timeout ()
{
    SvInvokeTracker t;
    const Json_de invoke = {{"id", "r:1:0"}, {"ns", "camera"},
                            {"act", "capture"}, {"p", Json_de::object()},
                            {"dl", 10.0}};
    t.add("r:1:0", "CAM1", "camera.capture", invoke, 10, 1000);

    std::vector<std::string> resend, timed_out;

    // inside the window: nothing
    t.tick(11000, resend, timed_out);
    CHECK(resend.empty() && timed_out.empty(), "tick: before deadline quiet");

    // deadline = 1000 + 10s + 2s = 13000
    t.tick(13001, resend, timed_out);
    CHECK(resend.size() == 1 && resend[0] == "r:1:0", "tick: first deadline resend");
    CHECK(timed_out.empty(),                          "tick: no timeout yet");

    // the resend carries the invoke verbatim (same id) via find()
    const SvPendingInvoke* p = t.find("r:1:0");
    CHECK(p != nullptr && p->invoke_ms == invoke && p->module_id == "CAM1",
                                                "tick: resend payload verbatim");

    // second window ends: timeout
    resend.clear(); timed_out.clear();
    t.tick(13001 + 12001, resend, timed_out);
    CHECK(resend.empty(),                             "tick: only one resend");
    CHECK(timed_out.size() == 1 && timed_out[0] == "r:1:0",
                                                    "tick: timed out once");
    CHECK(t.empty(),                                  "tick: pending dropped");
}


static void test_tracker_result_paths ()
{
    SvInvokeTracker t;
    const Json_de invoke = {{"id", "r:1:0"}};
    t.add("r:1:0", "CAM1", "camera.capture", invoke, 10, 0);

    // normal result -> FOUND, pending gone
    CHECK(t.onResult("r:1:0") == SvInvokeResult::FOUND, "result: FOUND");

    // a second result for the same id -> LATE
    CHECK(t.onResult("r:1:0") == SvInvokeResult::LATE, "result: dup is LATE");

    // a result for an id never sent (pre-restart) -> LATE
    CHECK(t.onResult("old:9:9") == SvInvokeResult::LATE, "result: unknown is LATE");

    // result after the timeout boundary -> the tracker already dropped it;
    // the caller's timed_out set classifies it as "late", the tracker just
    // reports LATE here
    t.add("r:1:1", "CAM1", "gpio.write", invoke, 10, 0);
    std::vector<std::string> resend, timed_out;
    t.tick(13000, resend, timed_out);          // resend
    t.tick(26000, resend, timed_out);          // timeout, dropped
    CHECK(t.onResult("r:1:1") == SvInvokeResult::LATE,
                                                "result: post-timeout is LATE");
}


static void test_perceive_cam_namespace_resolution ()
{
    // MP-0215: perceive adverts are per-camera (perceive_<cam_id>,
    // MP-0214). A bare "perceive.configure" resolves to the with.cam
    // member or the sole family member.
    const auto perceiveAdvert = [](const std::string& ns, const std::string& cam_id)
    {
        return Json_de {
            {"ns", ns}, {"module", "AI1"},
            {"state", {{"cam_id", {{"type", "string"}, {"default", cam_id}}}}},
            {"actions", {{"configure", {{"params", Json_de::object()}}},
                         {"restore",   {{"params", Json_de::object()}}}}}
        };
    };

    // sole member: no cam pin still routes
    {
        FakeRegistry reg;
        reg.adverts["perceive_front"] = perceiveAdvert("perceive_front", "front");
        reg.owners["perceive_front"] = "AI1";

        const SvRow row = actionRow("perceive.configure",
            {{"classes", {"person"}}, {"min_conf", 0.6}});
        const SvDispatchPlan p = svPlanActionDispatch(row, "r:1:0", reg);
        CHECK(p.kind == SvDispatchPlanKind::INVOKE, "cam-ns: sole member invoke");
        CHECK(p.module_id == "AI1",                 "cam-ns: sole owner");
        CHECK(p.invoke_ms.value("ns", "") == "perceive_front",
                                                  "cam-ns: invoke carries resolved ns");
        CHECK(p.invoke_ms["p"].value("min_conf", 0.0) == 0.6,
                                                  "cam-ns: params verbatim");
    }

    // two members: the cam pin picks; no pin is ambiguous -> UNAVAILABLE
    {
        FakeRegistry reg;
        reg.adverts["perceive_front"] = perceiveAdvert("perceive_front", "front");
        reg.adverts["perceive_ir"]    = perceiveAdvert("perceive_ir", "ir");
        reg.owners["perceive_front"] = "AI_RGB";
        reg.owners["perceive_ir"]    = "AI_IR";

        SvDispatchPlan p = svPlanActionDispatch(
            actionRow("perceive.configure",
                {{"classes", {"person"}}, {"min_conf", 0.6}, {"cam", "ir"}}),
            "r:1:1", reg);
        CHECK(p.kind == SvDispatchPlanKind::INVOKE, "cam-ns: pin invokes");
        CHECK(p.module_id == "AI_IR",               "cam-ns: pin picks ir owner");
        CHECK(p.invoke_ms.value("ns", "") == "perceive_ir",
                                                  "cam-ns: resolved ns");

        p = svPlanActionDispatch(
            actionRow("perceive.configure",
                {{"classes", {"person"}}, {"min_conf", 0.6}}),
            "r:1:2", reg);
        CHECK(p.kind == SvDispatchPlanKind::UNAVAILABLE,
                                                  "cam-ns: ambiguous without cam");

        // an unknown cam resolves nowhere
        p = svPlanActionDispatch(
            actionRow("perceive.configure",
                {{"classes", {"person"}}, {"min_conf", 0.6}, {"cam", "rear"}}),
            "r:1:3", reg);
        CHECK(p.kind == SvDispatchPlanKind::UNAVAILABLE,
                                                  "cam-ns: unknown cam");

        // an explicit perceive_<cam> name still resolves exactly
        p = svPlanActionDispatch(
            actionRow("perceive_front.configure", Json_de::object()),
            "r:1:4", reg);
        CHECK(p.kind == SvDispatchPlanKind::INVOKE
              && p.invoke_ms.value("ns", "") == "perceive_front",
                                                  "cam-ns: explicit member exact");
    }

    // the bare namespace itself still wins when a module owns it
    {
        FakeRegistry reg;
        reg.adverts["perceive"]       = perceiveAdvert("perceive", "");
        reg.adverts["perceive_front"] = perceiveAdvert("perceive_front", "front");
        reg.owners["perceive"]       = "AI0";
        reg.owners["perceive_front"] = "AI1";

        const SvDispatchPlan p = svPlanActionDispatch(
            actionRow("perceive.configure", Json_de::object()), "r:1:5", reg);
        CHECK(p.kind == SvDispatchPlanKind::INVOKE
              && p.invoke_ms.value("ns", "") == "perceive",
                                                  "cam-ns: bare ns wins no-pin");

        // capability check: a family member satisfies the bare claim
        auto legacy_no = [](const std::string&) { return false; };
        CHECK(svCapabilitySatisfied("perceive", reg, {}, legacy_no),
                                                  "cam-ns: family satisfies claim");
    }

    // claim check: only a family member satisfies bare "perceive"
    {
        FakeRegistry reg;
        reg.adverts["perceive_front"] = perceiveAdvert("perceive_front", "front");
        reg.owners["perceive_front"] = "AI1";
        auto legacy_no = [](const std::string&) { return false; };
        CHECK(svCapabilitySatisfied("perceive", reg, {}, legacy_no),
                                                  "cam-ns: member satisfies bare");
        CHECK(!svCapabilitySatisfied("gpio", reg, {}, legacy_no),
                                                  "cam-ns: unrelated ns missing");
    }
}


static void test_track_cam_namespace_resolution ()
{
    // MP-0217: a unit can carry several tracker instances
    // (visual_tracker_<cam_id>). A mission lock resolved to camera B
    // must reach only tracker B - the with.cam pin picks the family
    // member whose advertised cam_id matches.
    const auto trackerAdvert = [](const std::string& ns, const std::string& cam_id)
    {
        return Json_de {
            {"ns", ns}, {"module", "TRK"},
            {"state", {{"cam_id", {{"type", "string"}, {"default", cam_id}}},
                       {"locked", {{"type", "bool"}, {"default", false}}}}},
            {"actions", {{"lock",   {{"params", Json_de::object()}}},
                         {"unlock", {{"params", Json_de::object()}}}}}
        };
    };

    // two trackers on one unit: cam_b pin -> only tracker B
    {
        FakeRegistry reg;
        reg.adverts["visual_tracker_cam_a"] = trackerAdvert("visual_tracker_cam_a", "cam_a");
        reg.adverts["visual_tracker_cam_b"] = trackerAdvert("visual_tracker_cam_b", "cam_b");
        reg.owners["visual_tracker_cam_a"] = "TRK_A";
        reg.owners["visual_tracker_cam_b"] = "TRK_B";

        SvDispatchPlan p = svPlanActionDispatch(
            actionRow("visual_tracker.lock", {{"trk", 7}, {"cam", "cam_b"}}),
            "r:2:0", reg);
        CHECK(p.kind == SvDispatchPlanKind::INVOKE,  "track: cam_b pin invokes");
        CHECK(p.module_id == "TRK_B",                "track: lock goes to tracker B");
        CHECK(p.invoke_ms.value("ns", "") == "visual_tracker_cam_b",
                                                     "track: resolved ns is cam_b's");
        CHECK(p.invoke_ms["p"].value("trk", 0) == 7, "track: trk verbatim");
        CHECK(p.invoke_ms["p"].value("cam", "") == "cam_b",
                                                     "track: cam param verbatim");

        // the unlock pins the same member
        p = svPlanActionDispatch(
            actionRow("visual_tracker.unlock", {{"cam", "cam_b"}}),
            "r:2:1", reg);
        CHECK(p.kind == SvDispatchPlanKind::INVOKE && p.module_id == "TRK_B",
                                                     "track: unlock goes to tracker B");

        // camera A's pin never touches tracker B
        p = svPlanActionDispatch(
            actionRow("visual_tracker.lock", {{"trk", 7}, {"cam", "cam_a"}}),
            "r:2:2", reg);
        CHECK(p.kind == SvDispatchPlanKind::INVOKE && p.module_id == "TRK_A",
                                                     "track: cam_a pin -> tracker A");

        // no pin with two members is ambiguous, never a wrong-camera guess
        p = svPlanActionDispatch(
            actionRow("visual_tracker.lock", {{"trk", 7}}),
            "r:2:3", reg);
        CHECK(p.kind == SvDispatchPlanKind::UNAVAILABLE,
                                                     "track: ambiguous without cam");
    }

    // a sole tracker still routes without a cam pin
    {
        FakeRegistry reg;
        reg.adverts["visual_tracker_cam_a"] = trackerAdvert("visual_tracker_cam_a", "cam_a");
        reg.owners["visual_tracker_cam_a"] = "TRK_A";

        const SvDispatchPlan p = svPlanActionDispatch(
            actionRow("visual_tracker.lock", {{"trk", 3}}), "r:2:4", reg);
        CHECK(p.kind == SvDispatchPlanKind::INVOKE && p.module_id == "TRK_A",
                                                     "track: sole member no-pin");
    }

    // capability check: a family member satisfies the bare claim
    {
        FakeRegistry reg;
        reg.adverts["visual_tracker_cam_b"] = trackerAdvert("visual_tracker_cam_b", "cam_b");
        reg.owners["visual_tracker_cam_b"] = "TRK_B";
        auto legacy_no = [](const std::string&) { return false; };
        CHECK(svCapabilitySatisfied("visual_tracker", reg, {}, legacy_no),
                                                     "track: member satisfies bare");
    }
}


int main ()
{
    test_invoke_plan();
    test_invoke_default_timeout();
    test_invoke_timeout_rounding_and_alias();
    test_bridge_fallback();
    test_bridge_only_stub_namespaces();
    test_unavailable();
    test_capability_satisfied();
    test_perceive_cam_namespace_resolution();
    test_track_cam_namespace_resolution();
    test_tracker_resend_timeout();
    test_tracker_result_paths();

    std::printf("%s: %d checks, %d failed\n",
                (g_fails == 0) ? "PASS" : "FAIL", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}
