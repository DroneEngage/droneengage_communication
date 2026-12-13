/**
 * @file test_sv_op_control.cpp
 * @brief TASK-P4A-09 - the pure 1094 op-control helpers: PREPARE parse +
 *        role/oh checks, START parse + the schedule decision (fleet time,
 *        relative fallback, past/too-far rejection) and the reply shapes.
 *
 * Build & run:  make -C src/test run-sv-op-control
 */
#include <iostream>
#include <string>

#include "../de_mission_supervisor/sv_op_control.hpp"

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


// --------------------------------------------------------------- PREPARE

bool test_prepare_parse ()
{
    const Json_de cmd = Json_de::parse(R"({
        "a":"prepare", "op":"rescue", "oh":"sha256:op", "run":"r1",
        "bind":{"U1":"scout","U2":"cam"}, "pkg":"{}", "hash":"sha256:p"})");
    const SvOpPrepare p = svOpParsePrepare(cmd);
    ASSERT_TRUE(p.ok);
    ASSERT_EQ(p.operation_name, "rescue");
    ASSERT_EQ(p.operation_hash, "sha256:op");
    ASSERT_EQ(p.run_id, "r1");
    ASSERT_EQ(p.party_roles.size(), 2u);
    ASSERT_EQ(p.party_roles.at("U2"), "cam");
    ASSERT_EQ(p.package_hash, "sha256:p");
    return true;
}

bool test_prepare_parse_rejects_incomplete ()
{
    // missing bind / pkg / hash -> not ok, a why for the FAIL reply
    ASSERT_FALSE(svOpParsePrepare(Json_de::parse(R"({"a":"prepare","op":"x"})")).ok);
    ASSERT_FALSE(svOpParsePrepare(Json_de::parse(
        R"({"a":"prepare","op":"x","oh":"h","run":"r","bind":{},"pkg":"{}","hash":"h"})")).ok);
    // non-string fields are skipped, never crash
    const SvOpPrepare p = svOpParsePrepare(Json_de::parse(
        R"({"a":"prepare","op":"x","oh":"h","run":"r","bind":{"U1":42},"pkg":"{}","hash":"h"})"));
    ASSERT_FALSE(p.ok);   // bind ends up empty
    return true;
}

bool test_prepare_check ()
{
    SvOpPrepare p;
    p.ok = true; p.run_id = "r1"; p.operation_hash = "sha256:op";
    p.party_roles = {{"U1","scout"},{"U2","cam"}};

    // happy path
    ASSERT_EQ(svOpCheckPrepare(p, "U1", "scout", "sha256:op", true), "");
    // missing party
    ASSERT_EQ(svOpCheckPrepare(p, "U9", "scout", "sha256:op", true), "not bound");
    // wrong role (bound as cam but the package is scout's)
    ASSERT_EQ(svOpCheckPrepare(p, "U2", "scout", "sha256:op", true), "wrong role");
    // operation hash mismatch (a stale op compile)
    ASSERT_EQ(svOpCheckPrepare(p, "U1", "scout", "sha256:other", true), "operation hash mismatch");
    // a non-fleet package on the 1094 channel
    ASSERT_EQ(svOpCheckPrepare(p, "U1", "scout", "", false), "not a fleet package");
    return true;
}

// --------------------------------------------------------------- START

bool test_start_parse ()
{
    const SvOpStart s = svOpParseStart(Json_de::parse(
        R"({"a":"start","run":"r1","t_start":50000,"start_in_ms":5000,
            "start":{"scout":"m2"}})"));
    ASSERT_TRUE(s.ok);
    ASSERT_EQ(s.run_id, "r1");
    ASSERT_TRUE(s.has_start_fleet_ms);
    ASSERT_EQ(s.start_fleet_ms, 50000);
    ASSERT_EQ(s.start_in_ms, 5000);
    ASSERT_EQ(svOpStartMission(s, "scout"), "m2");
    ASSERT_EQ(svOpStartMission(s, "cam"), "");   // missing role -> package default
    return true;
}

bool test_schedule_fleet_time ()
{
    SvOpStart s; s.ok = true; s.run_id = "r1"; s.has_start_fleet_ms = true; s.start_fleet_ms = 50000;

    // tq 2, 5 s ahead -> wait 5 s
    SvOpStartDecision d = svOpScheduleStart(2, 45000, s);
    ASSERT_TRUE(d.kind == SvOpStartKind::LATER);
    ASSERT_EQ(d.wait_ms, 5000);

    // t_start just reached / barely past (clock jitter) -> NOW
    d = svOpScheduleStart(2, 50000, s);
    ASSERT_TRUE(d.kind == SvOpStartKind::NOW);
    d = svOpScheduleStart(2, 50500, s);
    ASSERT_TRUE(d.kind == SvOpStartKind::NOW);

    // more than 30 s ahead -> FAIL
    d = svOpScheduleStart(2, 10000, s);
    ASSERT_TRUE(d.kind == SvOpStartKind::FAIL);
    ASSERT_EQ(d.why, "t_start too far ahead");

    // more than 1 s in the past -> FAIL (a stale START)
    d = svOpScheduleStart(2, 52000, s);
    ASSERT_TRUE(d.kind == SvOpStartKind::FAIL);
    ASSERT_EQ(d.why, "t_start in the past");
    return true;
}

bool test_schedule_relative ()
{
    SvOpStart s; s.ok = true; s.run_id = "r1";
    s.has_start_fleet_ms = true; s.start_fleet_ms = 50000; s.start_in_ms = 4000;

    // tq 0 -> relative wait, the "start relative" journal note
    SvOpStartDecision d = svOpScheduleStart(0, 0, s);
    ASSERT_TRUE(d.kind == SvOpStartKind::LATER);
    ASSERT_EQ(d.wait_ms, 4000);
    ASSERT_EQ(d.why, "start relative (no fleet time)");

    // no t_start at all -> relative even with fleet time
    SvOpStart s2; s2.ok = true; s2.run_id = "r1"; s2.start_in_ms = 2000;
    d = svOpScheduleStart(2, 45000, s2);
    ASSERT_TRUE(d.kind == SvOpStartKind::LATER);
    ASSERT_EQ(d.wait_ms, 2000);

    // start_in_ms out of range -> FAIL
    SvOpStart s3; s3.ok = true; s3.run_id = "r1"; s3.start_in_ms = 99999;
    d = svOpScheduleStart(0, 0, s3);
    ASSERT_TRUE(d.kind == SvOpStartKind::FAIL);

    // nothing at all -> the 5 s default
    SvOpStart s4; s4.ok = true; s4.run_id = "r1";
    d = svOpScheduleStart(0, 0, s4);
    ASSERT_TRUE(d.kind == SvOpStartKind::LATER);
    ASSERT_EQ(d.wait_ms, SV_OP_START_DEFAULT_IN_MS);
    return true;
}

// --------------------------------------------------------------- restore (DE-0194)

bool test_restore_schedule ()
{
    // relative arm, deadline still ahead after the downtime -> kept,
    // left_ms shrinks by the downtime
    SvOpSchedRestore r = svOpRestoreSched(true, 5000, 0, 0, 2000);
    ASSERT_TRUE(r.keep);
    ASSERT_TRUE(r.relative);
    ASSERT_EQ(r.left_ms, 3000);

    // deadline passed during the downtime by less than MAX_PAST ->
    // fires now, same as a live START inside the 1 s grace
    r = svOpRestoreSched(true, 1000, 0, 0, 1500);
    ASSERT_TRUE(r.keep);
    ASSERT_EQ(r.left_ms, 0);

    // deadline passed by more than MAX_PAST -> stale, dropped
    r = svOpRestoreSched(true, 1000, 0, 0, 2500);
    ASSERT_TRUE(!r.keep);
    ASSERT_EQ(r.why, "restored t_start stale");

    // absolute arm with a synced fleet stamp ("fat"): deadline ahead
    // of fleet_now ~ fat + downtime -> kept
    r = svOpRestoreSched(false, 0, 100000, 99000, 500);
    ASSERT_TRUE(r.keep);
    ASSERT_EQ(r.fleet_ms, 100000);

    // inside the grace: fat + down passed the deadline by 500 ms -> keep
    r = svOpRestoreSched(false, 0, 100000, 99000, 1500);
    ASSERT_TRUE(r.keep);

    // past it by 1500 ms > MAX_PAST -> stale, dropped
    r = svOpRestoreSched(false, 0, 100000, 99000, 2500);
    ASSERT_TRUE(!r.keep);

    // no fleet stamp (unsynced save or a pre-fix file) -> unbounded,
    // kept as before the fix
    r = svOpRestoreSched(false, 0, 100000, 0, 999999999);
    ASSERT_TRUE(r.keep);
    ASSERT_EQ(r.fleet_ms, 100000);

    // an absolute arm with no deadline -> dropped
    r = svOpRestoreSched(false, 0, 0, 99000, 0);
    ASSERT_TRUE(!r.keep);
    return true;
}

// --------------------------------------------------------------- replies

bool test_reply_shapes ()
{
    ASSERT_EQ(svOpReplyReady("r1","sha256:x").dump(),
              "{\"a\":\"ready\",\"hash\":\"sha256:x\",\"run\":\"r1\"}");
    ASSERT_EQ(svOpReplyFail("r1","bad package").dump(),
              "{\"a\":\"fail\",\"run\":\"r1\",\"why\":\"bad package\"}");
    ASSERT_EQ(svOpReplyStarted("r1").dump(),
              "{\"a\":\"started\",\"run\":\"r1\"}");
    const Json_de st = svOpReplyStatus("r1", "READY", "scout", "sha256:x", true);
    ASSERT_EQ(st["a"], "status");
    ASSERT_EQ(st["st"], "READY");
    ASSERT_EQ(st["armed"], true);
    return true;
}

// --------------------------------------------------------------- release (P6-07)

bool test_release_reply_shape ()
{
    // {a:"release", run, aid, index} is answered by {a:"released"} -
    // the accept means "released locally" on the owner and "fed to the
    // takeover machinery" on every other unit
    const Json_de r = svOpReplyReleased("r1", "a1", 3);
    ASSERT_EQ(r["a"], "released");
    ASSERT_EQ(r["run"], "r1");
    ASSERT_EQ(r["aid"], "a1");
    ASSERT_EQ(r["index"], 3);
    ASSERT_EQ(r.dump(),
              "{\"a\":\"released\",\"aid\":\"a1\",\"index\":3,\"run\":\"r1\"}");
    return true;
}


// --------------------------------------------------------------- rebind (MP-0496)

bool test_rebind_parse ()
{
    const SvOpRebind r = svOpParseRebind(Json_de::parse(
        R"({"a":"rebind","run":"r1","role":"cam","from":"U2","to":"U9"})"));
    ASSERT_TRUE(r.ok);
    ASSERT_EQ(r.run_id, "r1");
    ASSERT_EQ(r.role, "cam");
    ASSERT_EQ(r.from_party, "U2");
    ASSERT_EQ(r.to_party, "U9");
    // every field is required - a partial rebind is a FAIL reply
    ASSERT_FALSE(svOpParseRebind(Json_de::parse(
        R"({"a":"rebind","run":"r1","role":"cam","from":"U2"})")).ok);
    ASSERT_FALSE(svOpParseRebind(Json_de::parse(
        R"({"a":"rebind","run":"r1","role":"cam","from":"U2","to":7})")).ok);
    return true;
}

bool test_rebind_reply_shape ()
{
    const Json_de r = svOpReplyRebound("r1", "cam", "U2", "U9");
    ASSERT_EQ(r["a"], "rebound");
    ASSERT_EQ(r.dump(),
              "{\"a\":\"rebound\",\"from\":\"U2\",\"role\":\"cam\","
              "\"run\":\"r1\",\"to\":\"U9\"}");
    return true;
}


// --------------------------------------------------------------- amend/commit (MP-0492)

bool test_amend_parse ()
{
    const SvOpAmend a = svOpParseAmend(Json_de::parse(
        R"({"a":"amend","run":"r1","oh":"sha256:op2","base":"sha256:old",
            "pkg":"{}","hash":"sha256:new"})"));
    ASSERT_TRUE(a.ok);
    ASSERT_EQ(a.run_id, "r1");
    ASSERT_EQ(a.operation_hash, "sha256:op2");
    ASSERT_EQ(a.base_hash, "sha256:old");
    ASSERT_EQ(a.package_json, "{}");
    ASSERT_EQ(a.package_hash, "sha256:new");
    // every field is required - a partial amend is a FAIL reply
    ASSERT_FALSE(svOpParseAmend(Json_de::parse(
        R"({"a":"amend","run":"r1","oh":"h","base":"b","pkg":"{}"})")).ok);
    ASSERT_FALSE(svOpParseAmend(Json_de::parse(
        R"({"a":"amend","run":"r1","oh":"h","base":"b","pkg":"{}","hash":7})")).ok);
    return true;
}

bool test_commit_parse ()
{
    const SvOpCommit c = svOpParseCommit(Json_de::parse(
        R"({"a":"commit","run":"r1","hash":"sha256:merged"})"));
    ASSERT_TRUE(c.ok);
    ASSERT_EQ(c.run_id, "r1");
    ASSERT_EQ(c.hash, "sha256:merged");
    ASSERT_FALSE(svOpParseCommit(Json_de::parse(
        R"({"a":"commit","run":"r1"})")).ok);
    ASSERT_FALSE(svOpParseCommit(Json_de::parse(
        R"({"a":"commit","hash":"h"})")).ok);
    return true;
}

bool test_amend_reply_shapes ()
{
    ASSERT_EQ(svOpReplyAmended("r1", "sha256:m").dump(),
              "{\"a\":\"amended\",\"hash\":\"sha256:m\",\"run\":\"r1\"}");
    ASSERT_EQ(svOpReplyCommitted("r1", "sha256:m").dump(),
              "{\"a\":\"committed\",\"hash\":\"sha256:m\",\"run\":\"r1\"}");
    return true;
}

// ---- the safe-subset merge fixtures --------------------------------------
//
// old: two segment missions - "alpha" owns fc_items 1-2, "beta" owns 3-4.
// The candidate "nw" grows alpha's segment to 3 items (its first two
// items identical) and shifts beta's range to 4-5 in NEW-doc space -
// the merge must append alpha's new items after the base layout and
// re-anchor beta's rows back into the held seq space.

static Json_de amendOldDoc ()
{
    return Json_de::parse(R"({
        "schema":"de.package/2","op":"rescue","role":"scout",
        "hash":"sha256:old","vehicle":{"type":"copter"},
        "requires":[],
        "fc_items":[{"x":1},{"x":2},{"x":3},{"x":4}],
        "missions":{
            "alpha":{"trigger":{"type":"op.start"},"priority":0,
                     "segment":{"start":1,"end":2},"end_state":"rtl"},
            "beta":{"trigger":{"type":"event","event":"ev.b"},"priority":1,
                    "segment":{"start":3,"end":4},"end_state":"hold"}
        },
        "manifest":[
            {"seq":1,"mission":"alpha","step":"w","kind":"nav.wp"},
            {"seq":3,"mission":"beta","step":"w","kind":"nav.wp"}
        ],
        "events":{},"handlers":{}})");
}

// the candidate: alpha's items changed (3 items now), beta identical -
// in the candidate's own seq space alpha is 1-3 and beta is 4-5
static Json_de amendNewDoc ()
{
    return Json_de::parse(R"({
        "schema":"de.package/2","op":"rescue","role":"scout",
        "hash":"sha256:new","vehicle":{"type":"copter"},
        "requires":[],
        "fc_items":[{"x":1},{"x":2},{"x":9},{"x":3},{"x":4}],
        "missions":{
            "alpha":{"trigger":{"type":"op.start"},"priority":0,
                     "segment":{"start":1,"end":3},"end_state":"rtl",
                     "end_backstop":{"timeout":60,"then":"rtl"}},
            "beta":{"trigger":{"type":"event","event":"ev.b"},"priority":1,
                    "segment":{"start":4,"end":5},"end_state":"hold"}
        },
        "manifest":[
            {"seq":1,"mission":"alpha","step":"w","kind":"nav.wp"},
            {"seq":4,"mission":"beta","step":"w","kind":"nav.wp"}
        ],
        "events":{},"handlers":{}})");
}

bool test_amend_merge_appends_and_reanchors ()
{
    const SvAmendMerge m = svAmendMergePackages(amendOldDoc(), amendNewDoc());
    ASSERT_TRUE(m.ok);
    ASSERT_EQ(m.amended.size(), 1u);
    ASSERT_TRUE(m.amended.count("alpha") == 1);
    ASSERT_EQ(m.appended.size(), 1u);
    ASSERT_TRUE(m.appended.count("alpha") == 1);

    // merged fc_items = the base layout verbatim + alpha's new items
    ASSERT_EQ(m.doc["fc_items"].size(), 7u);
    ASSERT_EQ(m.doc["fc_items"][0]["x"], 1);
    ASSERT_EQ(m.doc["fc_items"][4]["x"], 1);   // appended alpha item 1
    ASSERT_EQ(m.doc["fc_items"][6]["x"], 9);   // appended alpha item 3

    // alpha's segment re-points at the appended range; beta keeps the
    // base-layout range even though the candidate moved it
    ASSERT_EQ(m.doc["missions"]["alpha"]["segment"]["start"], 5);
    ASSERT_EQ(m.doc["missions"]["alpha"]["segment"]["end"], 7);
    ASSERT_EQ(m.doc["missions"]["beta"]["segment"]["start"], 3);
    ASSERT_EQ(m.doc["missions"]["beta"]["segment"]["end"], 4);
    // the mutable body field came through
    ASSERT_EQ(m.doc["missions"]["alpha"]["end_backstop"]["timeout"], 60);

    // manifest rows: alpha's stayed (seq 1 -> +4 = 5? no - the row's seq
    // is 1 which is inside alpha's NEW range 1-3 -> +4 -> 5), beta's row
    // shifted -1 back into base space (4 -> 3)
    ASSERT_EQ(m.doc["manifest"][0]["seq"], 5);
    ASSERT_EQ(m.doc["manifest"][1]["seq"], 3);

    // top-level mutable passthrough
    ASSERT_EQ(m.doc["hash"], "sha256:new");
    return true;
}

bool test_amend_merge_body_only_not_appended ()
{
    // only end_state moves - the mission is "amended" but gains no FC
    // items, so nothing is appended and its segment is untouched
    Json_de nw = amendNewDoc();
    nw["fc_items"] = Json_de::array(
        {Json_de::object({{"x",1}}), Json_de::object({{"x",2}}),
         Json_de::object({{"x",3}}), Json_de::object({{"x",4}})});
    nw["missions"]["alpha"]["segment"] = Json_de{{"start",1},{"end",2}};
    nw["missions"]["alpha"].erase("end_backstop");
    nw["missions"]["alpha"]["end_state"] = "hold";
    nw["missions"]["beta"]["segment"] = Json_de{{"start",3},{"end",4}};
    nw["manifest"] = amendOldDoc()["manifest"];
    const SvAmendMerge m = svAmendMergePackages(amendOldDoc(), nw);
    ASSERT_TRUE(m.ok);
    ASSERT_TRUE(m.amended.count("alpha") == 1);
    ASSERT_TRUE(m.appended.empty());
    ASSERT_EQ(m.doc["fc_items"].size(), 4u);
    ASSERT_EQ(m.doc["missions"]["alpha"]["end_state"], "hold");
    ASSERT_EQ(m.doc["missions"]["alpha"]["segment"]["start"], 1);
    return true;
}

bool test_amend_merge_refusals ()
{
    // an immutable top-level field changed
    {
        Json_de nw = amendNewDoc();
        nw["vehicle"]["type"] = "plane";
        const SvAmendMerge m = svAmendMergePackages(amendOldDoc(), nw);
        ASSERT_FALSE(m.ok);
        ASSERT_EQ(m.why, "field 'vehicle' cannot be amended");
    }
    // a mission removed
    {
        Json_de nw = amendNewDoc();
        nw["missions"].erase("beta");
        const SvAmendMerge m = svAmendMergePackages(amendOldDoc(), nw);
        ASSERT_FALSE(m.ok);
        ASSERT_EQ(m.why, "mission 'beta' removed");
    }
    // a mission added
    {
        Json_de nw = amendNewDoc();
        nw["missions"]["gamma"] = nw["missions"]["beta"];
        const SvAmendMerge m = svAmendMergePackages(amendOldDoc(), nw);
        ASSERT_FALSE(m.ok);
        ASSERT_EQ(m.why, "mission 'gamma' added");
    }
    // an identity mission field changed (trigger is not amendable)
    {
        Json_de nw = amendNewDoc();
        nw["missions"]["beta"]["trigger"]["event"] = "ev.other";
        const SvAmendMerge m = svAmendMergePackages(amendOldDoc(), nw);
        ASSERT_FALSE(m.ok);
        ASSERT_EQ(m.why,
                  "mission 'beta' field 'trigger' cannot be amended");
    }
    // gaining an FC segment is structural - old alpha is the candidate
    // mission minus its segment (every other field identical, so the
    // identity diff passes and the segment check is what refuses)
    {
        Json_de old = amendOldDoc();
        old["missions"]["alpha"] = amendNewDoc()["missions"]["alpha"];
        old["missions"]["alpha"].erase("segment");
        const SvAmendMerge m = svAmendMergePackages(old, amendNewDoc());
        ASSERT_FALSE(m.ok);
        ASSERT_EQ(m.why,
                  "mission 'alpha' cannot gain or lose its segment");
    }
    // nothing changed at all
    {
        const SvAmendMerge m =
            svAmendMergePackages(amendOldDoc(), amendOldDoc());
        ASSERT_FALSE(m.ok);
        ASSERT_EQ(m.why, "amend changes nothing");
    }
    return true;
}

// MP-0492 section 3/4: a live dynamic instance refuses the amend even
// though merge.amended can never name it - the commit would erase and
// re-inject every dynamic segment under the run
bool test_amend_live_dynamic_id ()
{
    std::map<std::string, SvMission> missions;
    SvMission dyn;
    dyn.id = "orbit_track|e1";
    dyn.is_dynamic = true;
    missions[dyn.id] = dyn;
    SvMission stat;
    stat.id = "main";
    missions[stat.id] = stat;

    // live static ids and unknown ids pass; a live dynamic one refuses
    ASSERT_EQ(svAmendLiveDynamicId(missions, {"main"}), "");
    ASSERT_EQ(svAmendLiveDynamicId(missions, {}), "");
    ASSERT_EQ(svAmendLiveDynamicId(missions, {"ghost"}), "");
    ASSERT_EQ(svAmendLiveDynamicId(missions, {"orbit_track|e1"}),
              "orbit_track|e1");
    ASSERT_EQ(svAmendLiveDynamicId(missions, {"main", "orbit_track|e1"}),
              "orbit_track|e1");
    return true;
}


int main ()
{
    struct { const char* name; bool (*fn)(); } tests[] = {
        {"prepare_parse",              test_prepare_parse},
        {"prepare_parse_rejects",      test_prepare_parse_rejects_incomplete},
        {"prepare_check",              test_prepare_check},
        {"start_parse",                test_start_parse},
        {"schedule_fleet_time",        test_schedule_fleet_time},
        {"schedule_relative",          test_schedule_relative},
        {"restore_schedule",           test_restore_schedule},
        {"reply_shapes",               test_reply_shapes},
        {"release_reply_shape",        test_release_reply_shape},
        {"rebind_parse",               test_rebind_parse},
        {"rebind_reply_shape",         test_rebind_reply_shape},
        {"amend_parse",                test_amend_parse},
        {"commit_parse",               test_commit_parse},
        {"amend_reply_shapes",         test_amend_reply_shapes},
        {"amend_merge_appends",        test_amend_merge_appends_and_reanchors},
        {"amend_merge_body_only",      test_amend_merge_body_only_not_appended},
        {"amend_merge_refusals",       test_amend_merge_refusals},
        {"amend_live_dynamic",         test_amend_live_dynamic_id},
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
