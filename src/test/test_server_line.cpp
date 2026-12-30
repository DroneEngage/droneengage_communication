#include <iostream>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../comm_server/server_line.hpp"

using Json = nlohmann::json;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))

using de::andruav_servers::serverLineEnabled;

static bool test_default_is_on ()
{
    std::cout << "Testing: server line defaults on..." << std::endl;
    ASSERT_TRUE(serverLineEnabled(Json::object()));
    ASSERT_TRUE(serverLineEnabled(Json{{"unitID", "u1"}}));
    // not an object (a broken config) keeps the old behaviour
    ASSERT_TRUE(serverLineEnabled(Json::array()));
    return true;
}

static bool test_explicit_values ()
{
    std::cout << "Testing: server line true/false..." << std::endl;
    ASSERT_TRUE(serverLineEnabled(Json{{"server_line", true}}));
    ASSERT_FALSE(serverLineEnabled(Json{{"server_line", false}}));
    return true;
}

static bool test_non_boolean_is_on ()
{
    std::cout << "Testing: a non-boolean server_line is ignored..." << std::endl;
    ASSERT_TRUE(serverLineEnabled(Json{{"server_line", "false"}}));
    ASSERT_TRUE(serverLineEnabled(Json{{"server_line", 0}}));
    ASSERT_TRUE(serverLineEnabled(Json{{"server_line", nullptr}}));
    return true;
}

int main ()
{
    int failed = 0;
    if (!test_default_is_on()) ++failed;
    if (!test_explicit_values()) ++failed;
    if (!test_non_boolean_is_on()) ++failed;

    if (failed == 0)
    {
        std::cout << "All server line tests passed." << std::endl;
        return 0;
    }
    std::cerr << failed << " server line test(s) failed." << std::endl;
    return 1;
}
