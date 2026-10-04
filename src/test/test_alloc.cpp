/**
 * @file test_alloc.cpp
 * @brief standalone conformance test for TASK-P4B-05 allocation
 * assignment (de::mission_supervisor::alloc): the shared vectors in
 * fixtures/alloc_vectors.json pin the identical result — bidset,
 * bidset_hash, region and the sector/party/layer rows — the TS twin
 * (webclient src/js/core/mission/alloc/assign.ts) produces.
 *
 * Each case carries the evaluated `allocate` input ({bids, region,
 * clip?, split, max_n, alt_layers?}) and `expect` — either the assign
 * body or a stable `error` message.
 *
 * Refresh the fixture with ./sync_fixtures.sh after the TS vectors
 * change.
 *
 * Build & run:  make -C src/test alloc   &&   ./src/test/test_alloc
 */
#include <fstream>
#include <iostream>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/alloc/alloc_assign.hpp"

using Json = nlohmann::json;
using namespace de::mission_supervisor;

static int g_failures = 0;

#define CHECK_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "CHECK FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            ++g_failures; \
        } \
    } while(0)


int main (int argc, char** argv)
{
    const char* path = argc > 1 ? argv[1] : "fixtures/alloc_vectors.json";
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

        const alloc::SvAllocResult r = alloc::svAllocAssign(c);

        if (c.contains("error"))
        {
            CHECK_TRUE(!r.ok);
            CHECK_TRUE(r.error == c["error"].get<std::string>());
        }
        else
        {
            CHECK_TRUE(r.ok);
            if (r.ok)
            {
                const Json& expect = c["expect"];
                CHECK_TRUE(r.assign["bidset"] == expect["bidset"]);
                CHECK_TRUE(r.assign["bidset_hash"] == expect["bidset_hash"]);
                CHECK_TRUE(r.assign["region"] == expect["region"]);
                CHECK_TRUE(r.assign["sectors"] == expect["sectors"]);
                if (r.assign != expect)
                {
                    std::cerr << "  assign mismatch in case: " << name << std::endl
                              << "  got:    " << r.assign.dump() << std::endl
                              << "  wanted: " << expect.dump() << std::endl;
                    ++g_failures;
                }
            }
        }

        if (g_failures == before) ++passed;
    }

    std::cout << (g_failures == 0 ? "PASS" : "FAIL")
              << " " << passed << "/" << vectors["cases"].size()
              << " alloc vectors" << std::endl;
    return g_failures == 0 ? 0 : 1;
}
