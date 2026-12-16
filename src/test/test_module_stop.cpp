#include <iostream>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../de_broker/de_module_stop.hpp"

using Json = nlohmann::json;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))

static bool test_stop_field_decode ()
{
    std::cout << "Testing: stop field decode..." << std::endl;

    ASSERT_FALSE(de::comm::moduleAdvertRequestsStop(Json::object()));
    ASSERT_FALSE(de::comm::moduleAdvertRequestsStop(Json{{JSON_INTERMODULE_STOP, false}}));
    ASSERT_FALSE(de::comm::moduleAdvertRequestsStop(Json{{JSON_INTERMODULE_STOP, "true"}}));
    ASSERT_TRUE(de::comm::moduleAdvertRequestsStop(Json{{JSON_INTERMODULE_STOP, true}}));
    return true;
}

static bool test_first_stop_notice_once ()
{
    std::cout << "Testing: first online stop sends one notice..." << std::endl;

    de::comm::ModuleStopState state;
    de::comm::ModuleStopDecision decision = de::comm::decideModuleStop(state, true);
    ASSERT_TRUE(decision.first_stop);
    ASSERT_TRUE(decision.send_notice);
    ASSERT_TRUE(state.stopped_cleanly);
    ASSERT_TRUE(state.clean_stop_notice_sent);
    ASSERT_TRUE(de::comm::moduleStopKeepsDead(state));

    decision = de::comm::decideModuleStop(state, true);
    ASSERT_FALSE(decision.first_stop);
    ASSERT_FALSE(decision.send_notice);
    return true;
}

static bool test_offline_stop_notice_waits_for_online_duplicate ()
{
    std::cout << "Testing: offline stop does not consume the notice..." << std::endl;

    de::comm::ModuleStopState state;
    de::comm::ModuleStopDecision decision = de::comm::decideModuleStop(state, false);
    ASSERT_TRUE(decision.first_stop);
    ASSERT_FALSE(decision.send_notice);
    ASSERT_FALSE(state.clean_stop_notice_sent);

    decision = de::comm::decideModuleStop(state, true);
    ASSERT_FALSE(decision.first_stop);
    ASSERT_TRUE(decision.send_notice);

    decision = de::comm::decideModuleStop(state, true);
    ASSERT_FALSE(decision.send_notice);
    return true;
}

static bool test_unknown_module_is_ignored ()
{
    std::cout << "Testing: an unknown module is ignored..." << std::endl;

    de::comm::ModuleStopState state;
    const Json advert{{JSON_INTERMODULE_STOP, true}, {JSON_INTERMODULE_TIMESTAMP_INSTANCE, 100}};
    const de::comm::ModuleStopEvaluation evaluation = de::comm::evaluateModuleStop(
        false, 0, advert, state, true);

    ASSERT_FALSE(evaluation.known_module);
    ASSERT_FALSE(evaluation.apply_stop);
    ASSERT_FALSE(evaluation.stale_instance);
    ASSERT_FALSE(state.stopped_cleanly);
    return true;
}

static bool test_stale_instance_stop_is_ignored ()
{
    std::cout << "Testing: a stop advert from a previous instance is ignored..." << std::endl;

    de::comm::ModuleStopState state;
    const Json stale_advert{{JSON_INTERMODULE_STOP, true}, {JSON_INTERMODULE_TIMESTAMP_INSTANCE, 100}};
    de::comm::ModuleStopEvaluation evaluation = de::comm::evaluateModuleStop(
        true, 200, stale_advert, state, true);
    ASSERT_TRUE(evaluation.stale_instance);
    ASSERT_FALSE(evaluation.apply_stop);
    ASSERT_FALSE(state.stopped_cleanly);

    const Json same_instance_advert{{JSON_INTERMODULE_STOP, true}, {JSON_INTERMODULE_TIMESTAMP_INSTANCE, 200}};
    evaluation = de::comm::evaluateModuleStop(
        true, 200, same_instance_advert, state, true);
    ASSERT_FALSE(evaluation.stale_instance);
    ASSERT_TRUE(evaluation.apply_stop);
    ASSERT_TRUE(state.stopped_cleanly);
    return true;
}

static bool test_normal_advert_clears_stop_state ()
{
    std::cout << "Testing: a normal registration clears the clean-stop state..." << std::endl;

    de::comm::ModuleStopState state;
    de::comm::decideModuleStop(state, true);
    ASSERT_TRUE(de::comm::moduleStopKeepsDead(state));

    de::comm::clearModuleStopState(state);
    ASSERT_FALSE(state.stopped_cleanly);
    ASSERT_FALSE(state.clean_stop_notice_sent);
    ASSERT_FALSE(de::comm::moduleStopKeepsDead(state));
    return true;
}

int main ()
{
    int passed = 0;
    int total = 0;

    #define RUN_TEST(fn) \
        do { \
            ++total; \
            if (fn()) ++passed; \
            else std::cerr << "FAILED: " << #fn << std::endl; \
        } while(0)

    RUN_TEST(test_stop_field_decode);
    RUN_TEST(test_first_stop_notice_once);
    RUN_TEST(test_offline_stop_notice_waits_for_online_duplicate);
    RUN_TEST(test_unknown_module_is_ignored);
    RUN_TEST(test_stale_instance_stop_is_ignored);
    RUN_TEST(test_normal_advert_clears_stop_state);

    std::cout << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
