/**
 * @file test_expr.cpp
 * @brief standalone conformance test for the P4B-02 DE-EXPR/1
 * expression language (de::expr): the shared vectors in
 * fixtures/expr_vectors.json pin the identical result — value or error
 * code — the TS twin (webclient expr.ts) must produce.
 *
 * The geo built-ins are wired to the P4B-03 geo core
 * (de_mission_supervisor/geo/); the geo wiring layer (de_expr_geo.cpp)
 * is also checked by the hardcoded block below.
 *
 * Refresh the fixture with ./sync_fixtures.sh after the TS vectors
 * change.
 *
 * Build & run:  make -C src/test expr   &&   ./src/test/test_expr
 */
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/expr/de_expr.hpp"

using Json = nlohmann::json;

static int g_failures = 0;

#define CHECK_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "CHECK FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            ++g_failures; \
        } \
    } while(0)

#define CHECK_EQ(val1, val2) CHECK_TRUE((val1) == (val2))


static void checkRoots (const de::expr::ExprNode& ast, const Json& c)
{
    std::vector<std::string> want;
    for (const auto& r : c["roots"]) want.push_back(r.get<std::string>());
    CHECK_TRUE(de::expr::roots(ast) == want);
}


int main (int argc, char** argv)
{
    const char* path = argc > 1 ? argv[1] : "fixtures/expr_vectors.json";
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

    int passed = 0, skipped = 0;
    for (const auto& c : vectors["cases"])
    {
        const std::string name = c.value("name", "?");
        if (c.contains("skip")) { ++skipped; continue; }

        const int before = g_failures;
        const std::string src = c.value("src", "");
        const Json ctx = c.contains("ctx") ? c["ctx"] : Json::object();
        const de::expr::ExprParseResult pr = de::expr::parse(src);

        if (c.contains("error"))
        {
            // the case pins an error code: either the parse fails with
            // it, or the parse succeeds and the eval fails with it
            const std::string want = c["error"].get<std::string>();
            if (!pr.ok)
            {
                CHECK_EQ(pr.error, want);
            }
            else
            {
                const de::expr::ExprResult r = de::expr::eval(pr.ast, ctx);
                CHECK_TRUE(!r.ok);
                if (!r.ok) CHECK_EQ(r.error, want);
            }
        }
        else
        {
            CHECK_TRUE(pr.ok);
            if (pr.ok)
            {
                const de::expr::ExprResult r = de::expr::eval(pr.ast, ctx);
                CHECK_TRUE(r.ok);
                if (r.ok && c.contains("expect"))
                    CHECK_TRUE(r.value == c["expect"]);
                if (c.contains("roots")) checkRoots(pr.ast, c);
            }
        }

        if (g_failures == before) { ++passed; }
        else std::cerr << "  ^ in case: " << name << std::endl;
    }

    // geo wiring layer (P4B-03): geo builtins evaluate into the mission
    // geo core - real values, type errors and arity are all exercised
    {
        const int before = g_failures;
        const de::expr::ExprParseResult pr =
            de::expr::parse("dist([31, 35], [31, 35.1])");
        CHECK_TRUE(pr.ok);
        if (pr.ok)
        {
            const de::expr::ExprResult r = de::expr::eval(pr.ast, Json::object());
            CHECK_TRUE(r.ok);
            if (r.ok) CHECK_TRUE(r.value.is_number() && r.value.get<double>() > 0);
        }
        const de::expr::ExprParseResult pa = de::expr::parse("dist(a)");
        CHECK_TRUE(pa.ok);
        if (pa.ok)
        {
            const de::expr::ExprResult r = de::expr::eval(pa.ast, Json::object());
            CHECK_TRUE(!r.ok);
            if (!r.ok) CHECK_EQ(r.error, "arity");
        }
        const de::expr::ExprParseResult pt = de::expr::parse("dist(a, b)");
        CHECK_TRUE(pt.ok);
        if (pt.ok)
        {
            const de::expr::ExprResult r = de::expr::eval(pt.ast, Json::object());
            CHECK_TRUE(!r.ok);
            if (!r.ok) CHECK_EQ(r.error, "type");
        }
        if (g_failures == before) ++passed;
        else std::cerr << "  ^ in case: geo wiring layer" << std::endl;
    }

    // the ${...} surface form
    {
        const int before = g_failures;
        CHECK_TRUE(de::expr::isExpr(Json("${1 + 2}")));
        CHECK_TRUE(de::expr::isExpr(Json("${}")));
        CHECK_TRUE(de::expr::isExpr(Json("${a}b}")));   // greedy, like the regex
        CHECK_TRUE(!de::expr::isExpr(Json("x${1}")));
        CHECK_TRUE(!de::expr::isExpr(Json("${1")));
        CHECK_TRUE(!de::expr::isExpr(Json(42)));
        CHECK_TRUE(!de::expr::isExpr(Json(nullptr)));
        if (g_failures == before) ++passed;
        else std::cerr << "  ^ in case: isExpr" << std::endl;
    }

    // roots(): sorted unique bare identifiers - member keys and call
    // names are not roots
    {
        const int before = g_failures;
        const de::expr::ExprParseResult pr =
            de::expr::parse("min(a.b, max(c.d, 1)) + e");
        CHECK_TRUE(pr.ok);
        if (pr.ok)
            CHECK_TRUE((de::expr::roots(pr.ast) ==
                        std::vector<std::string>{"a", "c", "e"}));
        if (g_failures == before) ++passed;
        else std::cerr << "  ^ in case: roots" << std::endl;
    }

    std::cout << (g_failures == 0 ? "PASS" : "FAIL")
              << " expr: " << passed << " cases, " << skipped
              << " skipped, "
              << g_failures << " failed checks" << std::endl;
    return g_failures == 0 ? 0 : 1;
}
