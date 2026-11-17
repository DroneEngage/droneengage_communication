/**
 * @file test_module_advert.cpp
 * @brief standalone tests for moduleAdvertWellFormed (DE-0203).
 *
 * A malformed module advert used to abort de_comm in
 * handleModuleRegistration (const operator[] assert on a missing key,
 * get<T>() throw on a mistyped one). The validator drops it instead.
 * Pure header - no sockets or de_comm objects needed.
 *
 * Build & run:  make -C src/test module-advert   &&   ./src/test/test_module_advert
 */
#include <iostream>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../de_broker/de_module_advert.hpp"

using Json = nlohmann::json;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))


static Json goodAdvert ()
{
    return Json{
        {"a", "gpio000001"},
        {"b", "gpio"},
        {"c", Json::array({1061, 9100})},
        {"d", Json::array()},
        {"e", "key123"},
        {"u", 1794957381.6},
        {"v", "1.2.3"},
        {"z", true}
    };
}

bool test_good_advert ()
{
    std::cout << "Testing: a well-formed advert passes..." << std::endl;
    ASSERT_TRUE(de::comm::moduleAdvertWellFormed(goodAdvert()));
    return true;
}

bool test_missing_module_id ()
{
    std::cout << "Testing: missing module id is dropped..." << std::endl;
    // the recorded repro: {"b":"x"} aborted de_comm on the const
    // operator[] assert
    ASSERT_FALSE(de::comm::moduleAdvertWellFormed(Json{{"b", "x"}}));
    Json adv = goodAdvert(); adv.erase("a");
    ASSERT_FALSE(de::comm::moduleAdvertWellFormed(adv));
    return true;
}

bool test_empty_module_id ()
{
    std::cout << "Testing: an empty module id is dropped..." << std::endl;
    Json adv = goodAdvert(); adv["a"] = "";
    ASSERT_FALSE(de::comm::moduleAdvertWellFormed(adv));
    return true;
}

bool test_mistyped_id ()
{
    std::cout << "Testing: a mistyped module id is dropped..." << std::endl;
    Json adv = goodAdvert(); adv["a"] = 5;
    ASSERT_FALSE(de::comm::moduleAdvertWellFormed(adv));
    return true;
}

bool test_missing_key_or_class ()
{
    std::cout << "Testing: missing module key or class is dropped..." << std::endl;
    Json adv = goodAdvert(); adv.erase("e");
    ASSERT_FALSE(de::comm::moduleAdvertWellFormed(adv));
    adv = goodAdvert(); adv.erase("b");
    ASSERT_FALSE(de::comm::moduleAdvertWellFormed(adv));
    adv = goodAdvert(); adv["b"] = 7;
    ASSERT_FALSE(de::comm::moduleAdvertWellFormed(adv));
    return true;
}

bool test_messages_list ()
{
    std::cout << "Testing: messages list must be structured..." << std::endl;
    Json adv = goodAdvert(); adv.erase("c");
    ASSERT_FALSE(de::comm::moduleAdvertWellFormed(adv));
    adv["c"] = 5;
    ASSERT_FALSE(de::comm::moduleAdvertWellFormed(adv));
    adv["c"] = "x";
    ASSERT_FALSE(de::comm::moduleAdvertWellFormed(adv));
    // real traffic sends both shapes: the python bus agent sends an
    // object, the C++ modules send an array
    adv["c"] = Json::object();
    ASSERT_TRUE(de::comm::moduleAdvertWellFormed(adv));
    adv["c"] = Json::array();
    ASSERT_TRUE(de::comm::moduleAdvertWellFormed(adv));
    return true;
}


int main ()
{
    int passed = 0, total = 0;

    #define RUN_TEST(fn) \
        do { \
            ++total; \
            if (fn()) { ++passed; } \
            else { std::cerr << "FAILED: " << #fn << std::endl; } \
        } while(0)

    RUN_TEST(test_good_advert);
    RUN_TEST(test_missing_module_id);
    RUN_TEST(test_empty_module_id);
    RUN_TEST(test_mistyped_id);
    RUN_TEST(test_missing_key_or_class);
    RUN_TEST(test_messages_list);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
