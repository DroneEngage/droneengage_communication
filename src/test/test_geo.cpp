/**
 * @file test_geo.cpp
 * @brief standalone conformance test for the TASK-P4B-03 geo core +
 * generators (de::mission_supervisor::geo): the shared vectors in
 * fixtures/geo_vectors.json pin the identical result — value or error
 * message — the TS twin (webclient geoCore.ts / generators.ts)
 * produces.
 *
 * Each case is either a core `call` (named function + args) or a `gen`
 * (generator name + params); `expect` holds the exact result and
 * `error` the exact thrown message. lat/lng is rounded to 1e-7 deg,
 * metres to 0.01 — outputs compare exactly.
 *
 * Refresh the fixture with ./sync_fixtures.sh after the TS vectors
 * change.
 *
 * Build & run:  make -C src/test geo-core   &&   ./src/test/test_geo
 */
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/geo/geo_core.hpp"
#include "../de_mission_supervisor/geo/geo_generators.hpp"

using Json = nlohmann::json;
namespace geo = de::mission_supervisor::geo;

static int g_failures = 0;

#define CHECK_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "CHECK FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            ++g_failures; \
        } \
    } while(0)


static geo::GeoLla argLla (const Json& args, const char* key)
{
    return {args[key][0].get<double>(), args[key][1].get<double>()};
}

static geo::GeoPolygon argPoly (const Json& args, const char* key)
{
    geo::GeoPolygon out;
    for (const auto& p : args[key])
        out.push_back({p[0].get<double>(), p[1].get<double>()});
    return out;
}

static Json xyJson (const geo::GeoXy& p)
{
    return Json::array({p[0], p[1]});
}

static Json polyJson (const geo::GeoPolygon& poly)
{
    Json out = Json::array();
    for (const auto& p : poly) out.push_back(xyJson(p));
    return out;
}

/// run one vector case; returns {"expect": result} or {"error": msg}
/// exactly like the TS suite's fn_run
static Json runCase (const Json& c)
{
    try
    {
        if (c.contains("gen"))
        {
            const geo::GeoGenResult r =
                geo::geoGenerate(c["gen"].get<std::string>(),
                                 c.value("params", Json::object()));
            return r.ok ? Json{{"expect", r.result}}
                        : Json{{"error", r.error}};
        }

        const Json& args = c["args"];
        const std::string call = c.value("call", "");
        Json result;
        if (call == "to_enu")
            result = xyJson(geo::geoToEnu(argLla(args, "p"), argLla(args, "ref")));
        else if (call == "to_lla")
            result = xyJson(geo::geoToLla(args["x"].get<double>(),
                                          args["y"].get<double>(),
                                          argLla(args, "ref")));
        else if (call == "roundtrip")
        {
            const geo::GeoProjection proj = geo::geoProject(argLla(args, "ref"));
            result = xyJson(proj.toLla(proj.toEnu(argLla(args, "p"))));
        }
        else if (call == "dist")
            result = geo::geoDist(argLla(args, "a"), argLla(args, "b"));
        else if (call == "bearing")
            result = geo::geoBearing(argLla(args, "a"), argLla(args, "b"));
        else if (call == "offset")
            result = xyJson(geo::geoOffset(argLla(args, "p"),
                                           args["brg"].get<double>(),
                                           args["d"].get<double>()));
        else if (call == "area_m2")
            result = geo::geoAreaM2(argPoly(args, "poly"));
        else if (call == "centroid")
            result = xyJson(geo::geoCentroid(argPoly(args, "poly")));
        else if (call == "contains")
            result = geo::geoContains(argPoly(args, "poly"), argLla(args, "p"));
        else if (call == "clip_convex")
            result = polyJson(geo::geoClipConvex(argPoly(args, "a"),
                                                 argPoly(args, "b")));
        else if (call == "square_around")
            result = polyJson(geo::geoSquareAround(argLla(args, "p"),
                                                   args["side"].get<double>()));
        else if (call == "circle_poly")
            result = polyJson(geo::geoCirclePoly(argLla(args, "p"),
                                                 args["r"].get<double>(),
                                                 args["n"].get<double>()));
        else if (call == "is_convex")
            result = geo::geoIsConvex(argPoly(args, "poly"));
        else if (call == "footprint_spacing")
            result = geo::geoFootprintSpacing(args["alt"].get<double>(),
                                              args["hfov"].get<double>(),
                                              args["ov"].get<double>());
        else
            return Json{{"error", "test dispatch: unknown call '" + call + "'"}};
        return Json{{"expect", result}};
    }
    catch (const geo::GeoError& e)
    {
        return Json{{"error", e.what()}};
    }
    catch (const std::exception& e)
    {
        return Json{{"error", std::string("internal: ") + e.what()}};
    }
}


int main (int argc, char** argv)
{
    const char* path = argc > 1 ? argv[1] : "fixtures/geo_vectors.json";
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
        const Json wanted = c.contains("error")
            ? Json{{"error", c["error"]}}
            : Json{{"expect", c["expect"]}};
        CHECK_TRUE(actual == wanted);
        if (actual != wanted)
            std::cerr << "    actual:   " << actual.dump() << "\n"
                      << "    expected: " << wanted.dump() << std::endl;

        if (g_failures == before) { ++passed; }
        else std::cerr << "  ^ in case: " << name << std::endl;
    }

    std::cout << (g_failures == 0 ? "PASS" : "FAIL")
              << " geo: " << passed << " cases, "
              << g_failures << " failed checks" << std::endl;
    return g_failures == 0 ? 0 : 1;
}
