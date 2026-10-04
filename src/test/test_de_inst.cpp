/**
 * @file test_de_inst.cpp
 * @brief standalone conformance test for TASK-P4B-04 template
 * instantiation (de::mission_supervisor::inst): the shared vectors in
 * fixtures/inst_vectors.json pin the identical result — items, rows,
 * hash, skip reason, error text — the TS twin
 * (webclient src/js/core/mission/instantiate.ts) produces.
 *
 * Each case carries a compiled `template` object (the same JSON a
 * de.package/2.3 "templates.<id>" entry holds), the evaluation `ctx`
 * ({event,target,self,op}) and `expect` — either a skip ({skip, index?,
 * error?, once_key?}), a hard error ({error}), or the instantiated
 * segment ({items, rows, hash, once_key?}).
 *
 * Refresh the fixture with ./sync_fixtures.sh after the TS vectors
 * change.
 *
 * Build & run:  make -C src/test de-inst   &&   ./src/test/test_de_inst
 */
#include <fstream>
#include <iostream>
#include <set>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/sv_package_model.hpp"
#include "../de_mission_supervisor/inst/de_inst.hpp"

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


/// wrap the case's compiled template in a minimal de.package/2.3 so the
/// test exercises the real parse path (templates.<id>)
static SvTemplate templateOf (const Json& tmpl_json, const std::string& id)
{
    const Json pkg_json = {
        {"schema", "de.package/2.3"},
        {"op", "inst_vectors"},
        {"role", "scout"},
        {"vehicle", {{"type", "copter"}}},
        {"fc_items", Json::array()},
        {"missions", Json::object()},
        {"manifest", Json::array()},
        {"templates", {{id, tmpl_json}}}};
    SvPackage pkg = svPackageFromJson(pkg_json);
    const auto it = pkg.templates.find(id);
    return (it != pkg.templates.end()) ? it->second : SvTemplate{};
}


int main (int argc, char** argv)
{
    const char* path = argc > 1 ? argv[1] : "fixtures/inst_vectors.json";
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

        const std::string mission = c.value("mission", "");
        SvTemplate tmpl;
        try
        {
            tmpl = templateOf(c["template"], mission);
        }
        catch (const std::exception& e)
        {
            std::cerr << "  template parse threw: " << e.what()
                      << " in case: " << name << std::endl;
            ++g_failures;
            continue;
        }

        std::set<std::string> used_once;
        if (c.contains("used_once") && c["used_once"].is_array())
            for (const Json& k : c["used_once"])
                if (k.is_string()) used_once.insert(k.get<std::string>());

        const inst::SvInstResult r =
            inst::svInstantiate(mission, tmpl, c["ctx"], used_once);
        const Json& expect = c["expect"];

        if (expect.contains("skip"))
        {
            // a gated candidate: skip reason (+ optional index/error/key)
            CHECK_TRUE(!r.ok);
            CHECK_TRUE(r.skip == expect["skip"].get<std::string>());
            if (expect.contains("index"))
                CHECK_TRUE(r.index == expect["index"].get<int>());
            if (expect.contains("once_key"))
                CHECK_TRUE(r.once_key == expect["once_key"].get<std::string>());
            if (expect.contains("error"))
                CHECK_TRUE(r.error == expect["error"].get<std::string>());
            if (r.error != expect.value("error", r.error))
                std::cerr << "    actual error:   " << r.error << std::endl;
        }
        else if (expect.contains("error") && !expect.contains("items"))
        {
            // a hard error result (gen/param failure) - no skip reason
            CHECK_TRUE(!r.ok);
            CHECK_TRUE(r.skip.empty());
            CHECK_TRUE(r.error == expect["error"].get<std::string>());
            if (r.error != expect["error"].get<std::string>())
                std::cerr << "    actual error:   " << r.error << std::endl;
        }
        else
        {
            // an instantiated segment
            CHECK_TRUE(r.ok);
            Json items = Json::array();
            for (const SvFcItem& it : r.segment.items)
                items.push_back(inst::svFcItemToJson(it));
            CHECK_TRUE(items == expect["items"]);
            if (items != expect["items"])
                std::cerr << "    actual items:   " << items.dump() << "\n"
                          << "    expected items: " << expect["items"].dump()
                          << std::endl;

            Json rows = Json::array();
            for (const SvRow& row : r.segment.rows) rows.push_back(row.extra);
            CHECK_TRUE(rows == expect["rows"]);
            if (rows != expect["rows"])
                std::cerr << "    actual rows:   " << rows.dump() << "\n"
                          << "    expected rows: " << expect["rows"].dump()
                          << std::endl;

            CHECK_TRUE(r.segment.hash == expect["hash"].get<std::string>());
            if (r.segment.hash != expect["hash"].get<std::string>())
                std::cerr << "    actual hash:   " << r.segment.hash << "\n"
                          << "    expected hash: " << expect["hash"]
                          << std::endl;
            if (expect.contains("once_key"))
                CHECK_TRUE(r.once_key == expect["once_key"].get<std::string>());

            // P4B-07: SEP_NEAR_AT_CLIMB peers (absent expect = none)
            Json near = Json::array();
            for (const std::string& p : r.near_at_climb) near.push_back(p);
            CHECK_TRUE(near == expect.value("near_at_climb",
                                            Json::array()));
        }

        if (g_failures == before) { ++passed; }
        else std::cerr << "  ^ in case: " << name << std::endl;
    }

    std::cout << (g_failures == 0 ? "PASS" : "FAIL")
              << " inst: " << passed << " cases, "
              << g_failures << " failed checks" << std::endl;
    return g_failures == 0 ? 0 : 1;
}
