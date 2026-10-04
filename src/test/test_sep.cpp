/**
 * @file test_sep.cpp
 * @brief standalone conformance test for the TASK-P4B-07 separation
 * monitor (de::mission_supervisor::sep): the shared vectors in
 * fixtures/sep_vectors.json pin the identical result the TS twin
 * (webclient separation.ts) produces — the violation set `sep`, the
 * journal set `notify` and `block_until_ms` compare exactly.
 *
 * Each case is `call: "check"|"near"` with an `input` object; `expect`
 * holds the exact result.
 *
 * Refresh the fixture with ./sync_fixtures.sh after the TS vectors
 * change.
 *
 * Build & run:  make -C src/test sep   &&   ./src/test/test_sep
 */
#include <fstream>
#include <iostream>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/sv_sep.hpp"

using Json = nlohmann::json;
namespace sep = de::mission_supervisor::sep;

static int g_failures = 0;

#define CHECK_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "CHECK FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            ++g_failures; \
        } \
    } while(0)


/// run one vector case; returns the raw result the TS suite's fn_run
/// hands to `expect`
static Json runCase (const Json& c)
{
    const std::string call = c.value("call", "");
    const Json& input = c["input"];
    if (call == "near")
        return sep::svSepNearHorizontal(
            input.value("self_pos", Json()),
            input.value("self_party", ""),
            input.value("peers", Json()),
            input.value("hsep_m", Json()));
    return sep::svSepCheck(input);
}


int main (int argc, char** argv)
{
    const char* path = argc > 1 ? argv[1] : "fixtures/sep_vectors.json";
    std::ifstream f (path);
    if (!f)
    {
        std::cerr << "cannot open " << path
                  << " (run ./sync_fixtures.sh first)" << std::endl;
        return 1;
    }
    Json vectors = Json::parse(f, nullptr, false);
    if (vectors.is_discarded())
    {
        std::cerr << "bad json in " << path << std::endl;
        return 1;
    }

    int passed = 0;
    for (const auto& c : vectors["cases"])
    {
        const std::string name = c.value("name", "?");
        const int before = g_failures;

        const Json actual = runCase(c);
        const Json wanted = c["expect"];
        CHECK_TRUE(actual == wanted);
        if (actual != wanted)
            std::cerr << "    actual:   " << actual.dump() << "\n"
                      << "    expected: " << wanted.dump() << std::endl;

        if (g_failures == before) { ++passed; }
        else std::cerr << "  ^ in case: " << name << std::endl;
    }

    std::cout << (g_failures == 0 ? "PASS" : "FAIL")
              << " sep: " << passed << " cases, "
              << g_failures << " failed checks" << std::endl;
    return g_failures == 0 ? 0 : 1;
}
