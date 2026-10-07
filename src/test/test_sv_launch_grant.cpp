/**
 * @file test_sv_launch_grant.cpp
 * @brief P4F-05 step 1 - the pure launch-grant store: accept matrix,
 *        expiry (fake clock), revoke, replacement, used-up, and the
 *        de_launch_grant.json serialize/restore rules (same-boot decay,
 *        new_boot / package_changed voids).
 *
 * Build & run:  make -C src/test run-sv-launch-grant
 */
#include <iostream>
#include <string>

#include "../de_mission_supervisor/launch/sv_launch_grant.hpp"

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


static SvGrantCtx goodCtx ()
{
    SvGrantCtx c;
    c.bound               = true;
    c.run                 = "r1";
    c.self_party          = "u_amb";
    c.pkg_role            = "ambulance";
    c.has_envelope        = true;
    c.pkg_envelope_hash   = "sha256:env";
    c.env_valid_for_s     = 14400;
    c.env_max_launches    = 2;
    c.allow_auto_launch   = true;
    return c;
}

static SvLaunchGrantRecord goodGrant ()
{
    SvLaunchGrantRecord g;
    g.id            = "abcd1234-0000-4000-8000-000000000000";
    g.role          = "ambulance";
    g.party         = "u_amb";
    g.envelope_hash = "sha256:env";
    g.valid_for_s   = 3600;
    g.max_launches  = 1;
    g.by            = "op@web";
    g.gcs           = "gcs1";
    g.sender        = "gcs1";
    return g;
}


// ------------------------------------------------------------- accept matrix

bool test_accept_happy ()
{
    CSvLaunchGrant s;
    const auto r = s.accept(goodGrant(), goodCtx(), 1000);
    ASSERT_TRUE(r.ok);
    ASSERT_TRUE(r.changed);
    ASSERT_EQ(s.state(), SvGrantState::VALID);
    ASSERT_EQ(s.stateName(), "valid");
    ASSERT_TRUE(r.journal.find("LAUNCH_GRANT abcd1234") != std::string::npos);
    ASSERT_TRUE(r.journal.find("by=gcs1") != std::string::npos);
    ASSERT_EQ(s.leftS(1000), 3600);
    ASSERT_EQ(s.usesLeft(), 1);
    ASSERT_EQ(s.id8(), "abcd1234");
    return true;
}

bool test_accept_reject_matrix ()
{
    // every row of the spec's accept matrix, in order
    struct Case { const char* why; void (*tweak)(SvGrantCtx&, SvLaunchGrantRecord&); };
    const Case cases[] = {
        {"no_envelope",        [](SvGrantCtx& c, SvLaunchGrantRecord&){ c.has_envelope = false; }},
        {"wrong_run",          [](SvGrantCtx& c, SvLaunchGrantRecord&){ c.bound = false; }},
        {"wrong_party",        [](SvGrantCtx& c, SvLaunchGrantRecord& g){ g.party = "other"; }},
        {"wrong_role",         [](SvGrantCtx& c, SvLaunchGrantRecord& g){ g.role = "scout"; }},
        {"envelope_mismatch",  [](SvGrantCtx& c, SvLaunchGrantRecord& g){ g.envelope_hash = "sha256:x"; }},
        {"bounds",             [](SvGrantCtx& c, SvLaunchGrantRecord& g){ g.valid_for_s = 0; }},
        {"bounds",             [](SvGrantCtx& c, SvLaunchGrantRecord& g){ g.valid_for_s = 99999; }},
        {"bounds",             [](SvGrantCtx& c, SvLaunchGrantRecord& g){ g.max_launches = 3; }},
        {"site_config",        [](SvGrantCtx& c, SvLaunchGrantRecord&){ c.allow_auto_launch = false; }},
        {"bad_grant",          [](SvGrantCtx& c, SvLaunchGrantRecord& g){ g.id.clear(); }},
    };
    for (const auto& cs : cases)
    {
        CSvLaunchGrant s;
        SvGrantCtx c = goodCtx();
        SvLaunchGrantRecord g = goodGrant();
        cs.tweak(c, g);
        const auto r = s.accept(g, c, 1000);
        ASSERT_FALSE(r.ok);
        ASSERT_EQ(r.why, cs.why);
        ASSERT_TRUE(r.journal.find("LAUNCH_GRANT_REJECT") != std::string::npos);
        ASSERT_EQ(s.state(), SvGrantState::NONE);
    }
    return true;
}


// -------------------------------------------------------------- expiry / use

bool test_expiry_fake_clock ()
{
    CSvLaunchGrant s;
    s.accept(goodGrant(), goodCtx(), 1000);
    // before the deadline: tick is a no-op, leftS decays
    ASSERT_FALSE(s.tick(1000 + 3599 * 1000).changed);
    ASSERT_EQ(s.leftS(1000 + 3599 * 1000), 1);
    // at/past the deadline: void expired
    const auto r = s.tick(1000 + 3600 * 1000);
    ASSERT_TRUE(r.changed);
    ASSERT_EQ(r.why, "expired");
    ASSERT_EQ(r.journal, "LAUNCH_GRANT_VOID expired");
    ASSERT_EQ(s.state(), SvGrantState::VOID);
    ASSERT_EQ(s.leftS(1000 + 3600 * 1000), 0);
    return true;
}

bool test_used_up ()
{
    CSvLaunchGrant s;
    SvGrantCtx c = goodCtx();
    SvLaunchGrantRecord g = goodGrant();
    g.max_launches = 2;
    s.accept(g, c, 1000);
    const auto u1 = s.use(2000);
    ASSERT_TRUE(u1.changed);
    ASSERT_EQ(s.state(), SvGrantState::VALID);
    ASSERT_EQ(s.usesLeft(), 1);
    const auto u2 = s.use(3000);
    ASSERT_TRUE(u2.changed);
    ASSERT_EQ(s.state(), SvGrantState::USED);
    ASSERT_EQ(s.stateName(), "used");
    ASSERT_EQ(s.usesLeft(), 0);
    // a used grant no longer expires
    ASSERT_FALSE(s.tick(99999999).changed);
    // a used grant still voids on run_end
    ASSERT_TRUE(s.voidGrant("run_end").changed);
    ASSERT_EQ(s.state(), SvGrantState::VOID);
    return true;
}


// ------------------------------------------------------------ revoke matrix

bool test_revoke ()
{
    CSvLaunchGrant s;
    s.accept(goodGrant(), goodCtx(), 1000);
    // unknown id -> rejected unknown_grant, the grant stays valid
    const auto bad = s.revoke("ffffeeee-0000-4000-8000-000000000000");
    ASSERT_FALSE(bad.ok);
    ASSERT_EQ(bad.why, "unknown_grant");
    ASSERT_EQ(s.state(), SvGrantState::VALID);
    // the right id -> void revoked
    const auto r = s.revoke("abcd1234-0000-4000-8000-000000000000");
    ASSERT_TRUE(r.ok);
    ASSERT_TRUE(r.changed);
    ASSERT_EQ(r.why, "revoked");
    ASSERT_EQ(r.journal, "LAUNCH_GRANT_VOID revoked");
    ASSERT_EQ(s.state(), SvGrantState::VOID);
    ASSERT_EQ(s.voidWhy(), "revoked");
    // void again is a no-op
    ASSERT_FALSE(s.voidGrant("abort").changed);
    return true;
}

// P4F-06 — the wire broadcasts id8 only; a reloaded GCS revokes by it
bool test_revoke_id8 ()
{
    CSvLaunchGrant s;
    s.accept(goodGrant(), goodCtx(), 1000);
    // a short prefix (< 8 chars) never matches
    ASSERT_FALSE(s.revoke("abcd123").ok);
    // a wrong id8 rejects as unknown_grant
    ASSERT_FALSE(s.revoke("ffffeeee").ok);
    ASSERT_EQ(s.state(), SvGrantState::VALID);
    // the broadcast id8 revokes
    const auto r = s.revoke("abcd1234");
    ASSERT_TRUE(r.ok);
    ASSERT_EQ(s.state(), SvGrantState::VOID);
    ASSERT_EQ(s.voidWhy(), "revoked");
    return true;
}

bool test_replace_resets_uses ()
{
    CSvLaunchGrant s;
    SvGrantCtx c = goodCtx();
    SvLaunchGrantRecord g = goodGrant();
    g.max_launches = 2;
    s.accept(g, c, 1000);
    s.use(1500);
    ASSERT_EQ(s.usesLeft(), 1);
    // a fresh grant replaces the live one - the old goes void replaced
    SvLaunchGrantRecord g2 = goodGrant();
    g2.id = "ffffeeee-0000-4000-8000-000000000000";
    g2.max_launches = 2;
    const auto r = s.accept(g2, c, 2000);
    ASSERT_TRUE(r.ok);
    ASSERT_TRUE(r.journal.find("LAUNCH_GRANT_VOID replaced") != std::string::npos);
    ASSERT_TRUE(r.journal.find("LAUNCH_GRANT ffffeeee") != std::string::npos);
    ASSERT_EQ(s.id8(), "ffffeeee");
    ASSERT_EQ(s.usesLeft(), 2);          // uses reset
    ASSERT_EQ(s.leftS(2000), 3600);
    return true;
}


// ----------------------------------------------------------------- persist

bool test_serialize_restore_same_boot ()
{
    CSvLaunchGrant s;
    SvGrantCtx c = goodCtx();
    SvLaunchGrantRecord g = goodGrant();
    g.max_launches = 2;
    s.accept(g, c, 10000);
    s.use(15000);                                 // one launch consumed
    const Json_de j = s.serialize(40000, "boot-A", "sha256:pkg", "r1");
    ASSERT_EQ(j.value("st", ""), "valid");
    ASSERT_EQ(j.value("uses", 0), 1);
    ASSERT_EQ(j.value("boot", ""), "boot-A");
    ASSERT_EQ(j.value("run", ""), "r1");
    ASSERT_EQ(j.value("pkg_hash", ""), "sha256:pkg");
    ASSERT_EQ(j.value("left_ms", 0), 3600 * 1000 - 30000);
    ASSERT_EQ(j["grant"].value("id", ""), g.id);

    // same boot, 30 s of mono elapsed since the write -> left decays
    CSvLaunchGrant t;
    const auto r = t.restore(j, "boot-A", "sha256:pkg", "r1", 70000);
    ASSERT_TRUE(r.ok);
    ASSERT_TRUE(r.changed);
    ASSERT_EQ(t.state(), SvGrantState::VALID);
    ASSERT_EQ(t.id8(), "abcd1234");
    ASSERT_EQ(t.usesLeft(), 1);                   // uses survive restore
    ASSERT_EQ(t.leftS(70000), 3540);              // 3600 - 60 elapsed total
    // the deadline is anchored, not re-extended: expiry still lands at
    // accept + valid_for_s worth of wall time
    ASSERT_FALSE(t.tick(70000 + 3539 * 1000).changed);
    ASSERT_TRUE(t.tick(70000 + 3540 * 1000).changed);
    ASSERT_EQ(t.voidWhy(), "expired");
    return true;
}

bool test_restore_new_boot ()
{
    CSvLaunchGrant s;
    s.accept(goodGrant(), goodCtx(), 10000);
    const Json_de j = s.serialize(10000, "boot-A", "sha256:pkg", "r1");
    CSvLaunchGrant t;
    const auto r = t.restore(j, "boot-B", "sha256:pkg", "r1", 20000);
    ASSERT_TRUE(r.changed);
    ASSERT_EQ(t.state(), SvGrantState::VOID);
    ASSERT_EQ(t.voidWhy(), "new_boot");
    ASSERT_EQ(r.journal, "LAUNCH_GRANT_VOID new_boot");
    return true;
}

bool test_restore_package_changed ()
{
    CSvLaunchGrant s;
    s.accept(goodGrant(), goodCtx(), 10000);
    const Json_de j = s.serialize(10000, "boot-A", "sha256:pkg", "r1");
    // package hash changed
    {
        CSvLaunchGrant t;
        ASSERT_TRUE(t.restore(j, "boot-A", "sha256:other", "r1", 20000).changed);
        ASSERT_EQ(t.voidWhy(), "package_changed");
    }
    // run changed
    {
        CSvLaunchGrant t;
        ASSERT_TRUE(t.restore(j, "boot-A", "sha256:pkg", "r2", 20000).changed);
        ASSERT_EQ(t.voidWhy(), "package_changed");
    }
    // envelope hash in the file no longer matches the record's
    {
        Json_de j2 = j;
        j2["envelope_hash"] = "sha256:env2";
        CSvLaunchGrant t;
        ASSERT_TRUE(t.restore(j2, "boot-A", "sha256:pkg", "r1", 20000).changed);
        ASSERT_EQ(t.voidWhy(), "package_changed");
    }
    return true;
}

bool test_restore_expired_and_nonvalid ()
{
    CSvLaunchGrant s;
    s.accept(goodGrant(), goodCtx(), 10000);
    // written with 30 s left, read 31 s later -> expired
    const Json_de j = s.serialize(10000 + 3570 * 1000, "boot-A", "sha256:pkg", "r1");
    CSvLaunchGrant t;
    ASSERT_TRUE(t.restore(j, "boot-A", "sha256:pkg", "r1",
                          10000 + 3601 * 1000).changed);
    ASSERT_EQ(t.state(), SvGrantState::VOID);
    ASSERT_EQ(t.voidWhy(), "expired");
    // a st:"void" file restores as none, no journal
    Json_de v = s.serialize(10000, "boot-A", "sha256:pkg", "r1");
    v["st"] = "void";
    CSvLaunchGrant u;
    ASSERT_FALSE(u.restore(v, "boot-A", "sha256:pkg", "r1", 20000).changed);
    ASSERT_EQ(u.state(), SvGrantState::NONE);
    // junk input restores as none, never crashes
    CSvLaunchGrant w;
    ASSERT_FALSE(w.restore(Json_de::parse("\"x\""), "b", "p", "r", 0).changed);
    return true;
}


int main ()
{
    struct { const char* name; bool (*fn)(); } tests[] = {
        {"accept_happy",               test_accept_happy},
        {"accept_reject_matrix",       test_accept_reject_matrix},
        {"expiry_fake_clock",          test_expiry_fake_clock},
        {"used_up",                    test_used_up},
        {"revoke",                     test_revoke},
        {"revoke_id8",                 test_revoke_id8},
        {"replace_resets_uses",        test_replace_resets_uses},
        {"serialize_restore_same_boot",test_serialize_restore_same_boot},
        {"restore_new_boot",           test_restore_new_boot},
        {"restore_package_changed",    test_restore_package_changed},
        {"restore_expired_and_nonvalid", test_restore_expired_and_nonvalid},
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
