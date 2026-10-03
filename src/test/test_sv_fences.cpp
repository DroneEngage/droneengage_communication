/**
 * @file test_sv_fences.cpp
 * @brief TASK-P4A-12 - the pure fence-install plan: erase-first ordering,
 *        verbatim ExternalGeoFence payloads, count for the 1087 status.
 *
 * Build & run:  make -C src/test run-sv-fences
 */
#include <iostream>

#include "../de_common/de_databus/messages.hpp"
#include "../de_mission_supervisor/sv_fences.hpp"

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


// two v1 wire fence objects (polygon + circle), shrunk
static const Json_de TEST_FENCES = Json_de::parse(R"([
    {"n":"keep_out","a":0,"o":1,"r":200,"t":2,"c":3,
     "0":{"a":30.0,"g":31.0},"1":{"a":30.1,"g":31.0},"2":{"a":30.0,"g":31.1}},
    {"n":"home","a":1,"o":0,"r":50,"t":3,"c":1,
     "0":{"a":30.05,"g":31.05,"l":0}}
])");


bool test_erase_only ()
{
    const SvFencePlan plan = svPlanFenceInstall(true, Json_de::array());
    ASSERT_TRUE(plan.do_erase);
    ASSERT_EQ(plan.fence_count, 0);
    ASSERT_EQ(plan.messages.size(), (size_t)1);
    ASSERT_EQ(plan.messages[0].msg_type, TYPE_AndruavMessage_RemoteExecute);
    ASSERT_EQ(plan.messages[0].ms["C"].get<int>(), RemoteCommand_CLEAR_FENCE_DATA);
    return true;
}


bool test_install_only ()
{
    const SvFencePlan plan = svPlanFenceInstall(false, TEST_FENCES);
    ASSERT_FALSE(plan.do_erase);
    ASSERT_EQ(plan.fence_count, 2);
    ASSERT_EQ(plan.messages.size(), (size_t)2);
    for (size_t i = 0; i < plan.messages.size(); ++i)
    {
        ASSERT_EQ(plan.messages[i].msg_type, TYPE_AndruavMessage_ExternalGeoFence);
        ASSERT_EQ(plan.messages[i].ms, TEST_FENCES[i]);   // verbatim
    }
    return true;
}


bool test_erase_then_install_order ()
{
    const SvFencePlan plan = svPlanFenceInstall(true, TEST_FENCES);
    ASSERT_TRUE(plan.do_erase);
    ASSERT_EQ(plan.fence_count, 2);
    ASSERT_EQ(plan.messages.size(), (size_t)3);
    // the erase leads - stale fences never shadow the package's
    ASSERT_EQ(plan.messages[0].msg_type, TYPE_AndruavMessage_RemoteExecute);
    ASSERT_EQ(plan.messages[0].ms["C"].get<int>(), RemoteCommand_CLEAR_FENCE_DATA);
    ASSERT_EQ(plan.messages[1].msg_type, TYPE_AndruavMessage_ExternalGeoFence);
    ASSERT_EQ(plan.messages[2].msg_type, TYPE_AndruavMessage_ExternalGeoFence);
    ASSERT_EQ(plan.messages[1].ms, TEST_FENCES[0]);
    ASSERT_EQ(plan.messages[2].ms, TEST_FENCES[1]);
    return true;
}


bool test_empty_and_bad_shapes ()
{
    // nothing to do: no erase, no fences -> an empty plan (the shell
    // returns without sending or journaling)
    const SvFencePlan none = svPlanFenceInstall(false, Json_de::array());
    ASSERT_FALSE(none.do_erase);
    ASSERT_EQ(none.fence_count, 0);
    ASSERT_TRUE(none.messages.empty());

    // a missing/absent field arrives as null or a non-array - same as empty
    ASSERT_TRUE(svPlanFenceInstall(false, Json_de()).messages.empty());
    ASSERT_TRUE(svPlanFenceInstall(false, Json_de::object()).messages.empty());

    // non-object entries are skipped, never counted or sent
    const SvFencePlan mixed = svPlanFenceInstall(
        false, Json_de::parse(R"([{"n":"f","t":3,"c":1},42,"x"])"));
    ASSERT_EQ(mixed.fence_count, 1);
    ASSERT_EQ(mixed.messages.size(), (size_t)1);
    return true;
}


int main ()
{
    struct { const char* name; bool (*fn)(); } tests[] = {
        {"erase_only",                test_erase_only},
        {"install_only",              test_install_only},
        {"erase_then_install_order",  test_erase_then_install_order},
        {"empty_and_bad_shapes",      test_empty_and_bad_shapes},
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
