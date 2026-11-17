/**
 * @file test_approval.cpp
 * @brief P4B-09 - the approval state machine (pure module).
 */

#include <cassert>
#include <iostream>
#include <string>

#include "../de_mission_supervisor/approval/sv_approval.hpp"
#include "../de_mission_supervisor/sv_supervisor_parts/sv_restore_downtime.hpp"

using namespace de::mission_supervisor;
using namespace de::mission_supervisor::approval;

#define CHECK(cond) do { if (!(cond)) { \
    std::cerr << "CHECK failed: " << #cond << " @" << __LINE__ << "\n"; \
    return false; } } while (0)


static SvApprovalRequest mkReq (const std::string& req,
                                const SvApprovalKind kind,
                                const SvApprovalPolicy pol,
                                const int64_t raised,
                                const int64_t timeout_or_veto_s = 120,
                                const std::string& dedup = "")
{
    SvApprovalRequest r;
    r.req        = req;
    r.kind       = kind;
    r.policy     = pol;
    r.raised_ms  = raised;
    r.timeout_s  = (pol == SvApprovalPolicy::OPERATOR) ? timeout_or_veto_s : 120;
    r.veto_s     = (pol == SvApprovalPolicy::AUTO_VETO) ? timeout_or_veto_s : 0;
    r.dedup      = dedup;
    r.mission    = "m1";
    r.summary    = "sum";
    return r;
}


static bool test_parse_spec ()
{
    // "auto" - never raises a request
    const SvApprovalSpec a1 = svParseApprovalSpec("auto");
    CHECK(a1.is_auto);
    // "operator" - request, GCS answers
    const SvApprovalSpec a2 = svParseApprovalSpec("operator");
    CHECK(!a2.is_auto && a2.policy == SvApprovalPolicy::OPERATOR);
    // veto object
    const SvApprovalSpec a3 = svParseApprovalSpec(Json_de::parse(
        "{\"auto_with_veto\":30}"));
    CHECK(!a3.is_auto && a3.policy == SvApprovalPolicy::AUTO_VETO &&
          a3.veto_s == 30);
    // zero/negative veto clamps to 0 (grants on the next tick)
    const SvApprovalSpec a4 = svParseApprovalSpec(Json_de::parse(
        "{\"auto_with_veto\":0}"));
    CHECK(a4.policy == SvApprovalPolicy::AUTO_VETO && a4.veto_s == 0);
    // malformed values fail closed to OPERATOR
    CHECK(svParseApprovalSpec(Json_de::parse("5")).policy ==
          SvApprovalPolicy::OPERATOR);
    CHECK(svParseApprovalSpec(Json_de::parse("\"weird\"")).policy ==
          SvApprovalPolicy::OPERATOR);
    CHECK(svParseApprovalSpec(Json_de::parse("{}")).policy ==
          SvApprovalPolicy::OPERATOR);
    CHECK(!svParseApprovalSpec(Json_de::parse("5")).is_auto);
    CHECK(svParseApprovalSpec(Json_de()).policy == SvApprovalPolicy::OPERATOR);
    // a float veto truncates to whole seconds
    const SvApprovalSpec a5 = svParseApprovalSpec(Json_de::parse(
        "{\"auto_with_veto\":12.9}"));
    CHECK(a5.veto_s == 12);
    return true;
}


static bool test_operator_lifecycle ()
{
    CSvApproval q;
    bool is_new = false;
    const SvApprovalRequest* r =
        q.raise(mkReq("req-1", SvApprovalKind::ACTIVATE,
                      SvApprovalPolicy::OPERATOR, 1000), is_new);
    CHECK(is_new && r != nullptr && r->req == "req-1");
    CHECK(!q.empty() && q.find("req-1") != nullptr);

    // a decision with a junk verb does nothing
    SvApprovalResolution res;
    CHECK(!q.decide("req-1", "maybe", "gcs1", res));
    CHECK(q.find("req-1") != nullptr);

    // approve resolves GRANTED with the decider recorded
    CHECK(q.decide("req-1", "approve", "gcs1", res));
    CHECK(res.outcome == SvApprovalOutcome::GRANTED);
    CHECK(res.by == "gcs1" && res.req.req == "req-1");
    CHECK(q.empty());
    CHECK(q.resolvedRecently("req-1"));
    // a resent decision for the resolved id is a duplicate - no result
    CHECK(!q.decide("req-1", "deny", "gcs2", res));
    return true;
}


static bool test_deny ()
{
    CSvApproval q;
    bool is_new = false;
    q.raise(mkReq("r", SvApprovalKind::ACTION, SvApprovalPolicy::OPERATOR,
                  0, 60), is_new);
    SvApprovalResolution res;
    CHECK(q.decide("r", "deny", "ops", res));
    CHECK(res.outcome == SvApprovalOutcome::DENIED && res.by == "ops");
    return true;
}


static bool test_operator_timeout ()
{
    CSvApproval q;
    bool is_new = false;
    q.raise(mkReq("r", SvApprovalKind::ACTIVATE, SvApprovalPolicy::OPERATOR,
                  1000, 30), is_new);
    std::vector<SvApprovalResolution> out;
    // just before the deadline: nothing
    q.tick(1000 + 30 * 1000 - 1, out);
    CHECK(out.empty() && !q.empty());
    // exactly at the deadline: denied-by-timeout
    q.tick(1000 + 30 * 1000, out);
    CHECK(out.size() == 1);
    CHECK(out[0].outcome == SvApprovalOutcome::TIMEOUT);
    CHECK(out[0].by == "timeout" && out[0].req.req == "r");
    CHECK(q.empty());
    return true;
}


static bool test_veto ()
{
    CSvApproval q;
    bool is_new = false;
    q.raise(mkReq("r", SvApprovalKind::ACTIVATE, SvApprovalPolicy::AUTO_VETO,
                  5000, 10), is_new);
    std::vector<SvApprovalResolution> out;
    // inside the window: nothing
    q.tick(5000 + 10 * 1000 - 1, out);
    CHECK(out.empty());
    // a deny inside the window wins
    SvApprovalResolution res;
    CHECK(q.decide("r", "deny", "ops", res));
    CHECK(res.outcome == SvApprovalOutcome::DENIED);
    // and the window no longer fires
    q.tick(5000 + 10 * 1000 + 1, out);
    CHECK(out.empty());
    return true;
}


static bool test_veto_grant_at_deadline ()
{
    CSvApproval q;
    bool is_new = false;
    q.raise(mkReq("r", SvApprovalKind::LAUNCH, SvApprovalPolicy::AUTO_VETO,
                  0, 5), is_new);
    std::vector<SvApprovalResolution> out;
    q.tick(5000, out);
    CHECK(out.size() == 1);
    CHECK(out[0].outcome == SvApprovalOutcome::GRANTED &&
          out[0].by == "auto_with_veto");
    return true;
}


static bool test_dedup ()
{
    CSvApproval q;
    bool is_new = false;
    const SvApprovalRequest* r1 =
        q.raise(mkReq("req-a", SvApprovalKind::ACTIVATE,
                      SvApprovalPolicy::OPERATOR, 0, 120, "key:1"), is_new);
    CHECK(is_new);
    const SvApprovalRequest* r2 =
        q.raise(mkReq("req-b", SvApprovalKind::ACTIVATE,
                      SvApprovalPolicy::OPERATOR, 500, 120, "key:1"), is_new);
    CHECK(!is_new && r2 == r1);           // same logical request reused
    CHECK(q.find("req-b") == nullptr);    // the new id was never stored
    // an empty dedup never merges
    CHECK(q.raise(mkReq("req-c", SvApprovalKind::ACTION,
                        SvApprovalPolicy::OPERATOR, 600), is_new) != r1);
    CHECK(is_new);
    return true;
}


static bool test_status_json ()
{
    CSvApproval q;
    bool is_new = false;
    SvApprovalRequest r1 = mkReq("req-1", SvApprovalKind::ACTIVATE,
                                 SvApprovalPolicy::OPERATOR, 0, 120);
    r1.tid = "TGT-4";
    q.raise(r1, is_new);
    SvApprovalRequest r2 = mkReq("req-2", SvApprovalKind::ACTION,
                                 SvApprovalPolicy::AUTO_VETO, 0, 30);
    r2.action = "gripper.release";
    r2.mission = "m2";
    q.raise(r2, is_new);

    const Json_de arr = q.pendingJson(10 * 1000);
    CHECK(arr.is_array() && arr.size() == 2);
    CHECK(arr[0]["req"] == "req-1");      // raise order preserved
    CHECK(arr[0]["kind"] == "activate");
    CHECK(arr[0]["tid"] == "TGT-4");
    CHECK(arr[0]["policy"] == "operator");
    CHECK(arr[0]["timeout_s"] == 120);
    CHECK(arr[0]["left_s"].get<double>() == 110.0);
    CHECK(arr[1]["kind"] == "action");
    CHECK(arr[1]["action"] == "gripper.release");
    CHECK(arr[1]["policy"] == "auto_with_veto");
    CHECK(arr[1]["timeout_s"] == 30);     // the veto window is reported
    CHECK(arr[1]["left_s"].get<double>() == 20.0);
    CHECK(!arr[1].contains("tid"));
    // left_s floors at 0 past the deadline
    const Json_de arr2 = q.pendingJson(999 * 1000);
    CHECK(arr2[0]["left_s"].get<double>() == 0.0);
    return true;
}


static bool test_persist_roundtrip ()
{
    // MP-0440 (D13): the pending rows + the resolved set ride the run
    // file - a restart keeps the raise order, the deadlines and the
    // dedup answers
    CSvApproval q;
    bool is_new = false;
    SvApprovalRequest r1 = mkReq("req-1", SvApprovalKind::ACTIVATE,
                                 SvApprovalPolicy::OPERATOR, 1000, 120);
    r1.mission = "survey";
    r1.ctx     = Json_de{{"cont", Json_de{{"mis", "survey"}, {"act", 4}}}};
    q.raise(r1, is_new);
    SvApprovalRequest r2 = mkReq("req-2", SvApprovalKind::ACTION,
                                 SvApprovalPolicy::AUTO_VETO, 2000, 30);
    r2.action = "gripper.release";
    r2.mission = "m2";
    q.raise(r2, is_new);
    // a third row already answered - its id stays in the resolved set
    SvApprovalResolution res;
    SvApprovalRequest r3 = mkReq("req-3", SvApprovalKind::LAUNCH,
                                 SvApprovalPolicy::OPERATOR, 2500, 60);
    r3.mission = "m3";
    q.raise(r3, is_new);
    CHECK(q.decide("req-3", "approve", "gcs", res));

    const Json_de saved = q.stateJson(3000);
    CHECK(saved["pend"].is_array() && saved["pend"].size() == 2);
    CHECK(saved["resolved"].is_array() && saved["resolved"].size() == 1);

    // the restart: a new boot's mono clock is at 10 s - r1's deadline
    // (raised at 1 s + 120 s) must still read ~119 s left at the same
    // logical instant... ages re-base, so restore at now=3000 gives
    // left_s identical to the source queue's
    CSvApproval back;
    back.restoreState(saved, 3000);
    const Json_de pend = back.pendingJson(3000);
    CHECK(pend.is_array() && pend.size() == 2);
    CHECK(pend[0]["req"] == "req-1");        // raise order preserved
    CHECK(pend[0]["kind"] == "activate");
    CHECK(pend[0]["mission"] == "survey");
    CHECK(pend[0]["left_s"].get<double>() == 118.0);
    CHECK(pend[1]["req"] == "req-2");
    CHECK(pend[1]["kind"] == "action");
    CHECK(pend[1]["action"] == "gripper.release");
    CHECK(pend[1]["left_s"].get<double>() == 29.0);
    CHECK(back.resolvedRecently("req-3"));
    CHECK(!back.resolvedRecently("req-1"));
    // the restored ctx lets the wiring re-enter the continuation
    const SvApprovalRequest* br1 = back.find("req-1");
    CHECK(br1 != nullptr);
    CHECK(br1->ctx["cont"]["act"] == 4);
    // a decision on a restored row resolves it
    CHECK(back.decide("req-1", "deny", "gcs", res));
    CHECK(res.outcome == SvApprovalOutcome::DENIED);
    CHECK(back.resolvedRecently("req-1"));
    // fail-closed: malformed payloads leave an empty table
    CSvApproval bad;
    bad.restoreState(Json_de::parse("[1,2]"), 5000);
    CHECK(bad.empty());
    bad.restoreState(Json_de::parse("{\"pend\":[{\"kind\":\"activate\"}]}"),
                     5000);
    CHECK(bad.empty());                      // no req - row skipped
    return true;
}

// DE-0195: the reboot downtime counts toward the deadlines - a request
// whose timeout passed while down self-resolves on the first tick
static bool test_persist_downtime ()
{
    CSvApproval q;
    bool is_new = false;
    // raised at mono 1000, serialized at 3000 -> r_age = 2000
    q.raise(mkReq("req-1", SvApprovalKind::ACTIVATE,
                  SvApprovalPolicy::OPERATOR, 1000, 120), is_new);
    const Json_de saved = q.stateJson(3000);

    // 119 s of downtime: the stamp is 121 s old at the restore, so the
    // 120 s timeout already passed - the first tick denies by timeout
    CSvApproval back;
    back.restoreState(saved, 200000, 119000);
    const SvApprovalRequest* br = back.find("req-1");
    CHECK(br != nullptr);
    CHECK(br->raised_ms == 79000);        // 200000 - (2000 + 119000)
    std::vector<SvApprovalResolution> out;
    back.tick(200000, out);
    CHECK(out.size() == 1);
    CHECK(out[0].outcome == SvApprovalOutcome::TIMEOUT);

    // an AUTO_VETO row the same: the veto window that lapsed while down
    // grants at once
    CSvApproval v;
    v.raise(mkReq("req-2", SvApprovalKind::LAUNCH,
                  SvApprovalPolicy::AUTO_VETO, 2000, 30), is_new);
    const Json_de vsaved = v.stateJson(3000);      // r_age = 1000
    CSvApproval vback;
    vback.restoreState(vsaved, 50000, 32000);      // stamp: 17000,
    std::vector<SvApprovalResolution> vout;        // deadline 47000
    vback.tick(50000, vout);
    CHECK(vout.size() == 1);
    CHECK(vout[0].outcome == SvApprovalOutcome::GRANTED);
    CHECK(vout[0].by == "auto_with_veto");

    // DE-0205: a wall-clock jump (no RTC) gives a huge raw down_ms. The
    // supervisor clamps it through restoreDowntimeMs
    // (sv_restore_downtime.hpp) before the call. A 1 h timer with
    // time left must then survive
    {
        const int64_t now_s = 40000LL * 24 * 3600;
        const int64_t down = restoreDowntimeMs(now_s, now_s - 40LL * 24 * 3600);   // 40 days down
        CHECK(down == SV_RESTORE_DOWNTIME_CAP_MS);
        CSvApproval lq;
        bool nw = false;
        lq.raise(mkReq("req-long", SvApprovalKind::ACTIVATE,
                       SvApprovalPolicy::OPERATOR, 1000, 3600), nw);
        const Json_de ls = lq.stateJson(3000);
        CSvApproval lb;
        lb.restoreState(ls, 10000000, down);
        std::vector<SvApprovalResolution> lo;
        lb.tick(10000000, lo);
        CHECK(lo.empty());                    // still pending
        CHECK(lb.find("req-long") != nullptr);
    }

    // without the downtime the same file restores fresh - deadline
    // 120 s ahead, nothing resolves
    CSvApproval back2;
    back2.restoreState(saved, 200000);
    const SvApprovalRequest* br2 = back2.find("req-1");
    CHECK(br2 != nullptr && br2->raised_ms == 198000);
    std::vector<SvApprovalResolution> out2;
    back2.tick(200000, out2);
    CHECK(out2.empty());
    return true;
}

static bool test_find_and_clear ()
{
    CSvApproval q;
    bool is_new = false;
    q.raise(mkReq("a", SvApprovalKind::ACTIVATE,
                  SvApprovalPolicy::OPERATOR, 0), is_new);
    q.raise(mkReq("b", SvApprovalKind::LAUNCH,
                  SvApprovalPolicy::OPERATOR, 0), is_new);
    CHECK(q.find("a") != nullptr && q.find("b") != nullptr &&
          q.find("c") == nullptr);
    q.clear();
    CHECK(q.empty() && q.find("a") == nullptr &&
          !q.resolvedRecently("a"));
    return true;
}


int main ()
{
    int fails = 0;
    const struct { const char* n; bool (*f)(); } tests[] = {
        {"parse spec",          test_parse_spec},
        {"operator lifecycle",  test_operator_lifecycle},
        {"deny",                test_deny},
        {"operator timeout",    test_operator_timeout},
        {"veto deny wins",      test_veto},
        {"veto grant deadline", test_veto_grant_at_deadline},
        {"dedup",               test_dedup},
        {"status json",         test_status_json},
        {"persist roundtrip",   test_persist_roundtrip},
        {"persist downtime",    test_persist_downtime},
        {"find + clear",        test_find_and_clear},
    };
    for (const auto& t : tests)
    {
        if (!t.f())
        {
            ++fails;
            std::cout << "FAIL " << t.n << "\n";
        }
    }
    if (fails == 0)
        std::cout << "approval tests: all " <<
                     (sizeof(tests) / sizeof(tests[0])) << " passed\n";
    return fails;
}
