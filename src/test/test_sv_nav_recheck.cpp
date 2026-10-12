/**
 * @file test_sv_nav_recheck.cpp
 * @brief MP-0212: the de_mavlink-restart re-check decision
 *        (svHelloNeedsRecheck in sv_types.hpp - pure, no IO).
 *
 * Covers the task's standalone cases:
 *   - hello{v2:false} while RUNNING            -> one check
 *   - a second hello while that check pends    -> no extra check
 *   - hello{v2:true}, no v2 field, no package,
 *     non-live engine, active boot re-sync      -> no check
 */

#include <cstdio>

#include "../de_mission_supervisor/sv_types.hpp"

using namespace de::mission_supervisor;

static int g_fails = 0;
static int g_checks = 0;

#define CHECK(cond, name) do { \
    ++g_checks; \
    if (!(cond)) { ++g_fails; \
        std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, name); } \
} while (0)


int main ()
{
    // the supervisor-side pieces navRestartRecheck feeds the predicate
    bool recheck_active = false;
    const bool resync_active = false;

    // RUNNING + package + v2:false -> check (and the gate latches)
    CHECK(svHelloNeedsRecheck({{"e", "hello"}, {"v2", false}}, true,
                              SvEngineState::RUNNING, resync_active,
                              recheck_active),
          "v2:false RUNNING needs a check");
    recheck_active = true;   // navRestartRecheck armed m_nav_recheck

    // a second hello while the check pends -> no extra check
    CHECK(!svHelloNeedsRecheck({{"e", "hello"}, {"v2", false}}, true,
                               SvEngineState::RUNNING, resync_active,
                               recheck_active),
          "second hello while pending: no extra check");
    recheck_active = false;

    // PAUSED counts as live too
    CHECK(svHelloNeedsRecheck({{"e", "hello"}, {"v2", false}}, true,
                              SvEngineState::PAUSED, resync_active,
                              recheck_active),
          "v2:false PAUSED needs a check");

    // v2:true / absent / non-bool -> nothing
    CHECK(!svHelloNeedsRecheck({{"e", "hello"}, {"v2", true}}, true,
                               SvEngineState::RUNNING, resync_active,
                               recheck_active),
          "v2:true: no check");
    CHECK(!svHelloNeedsRecheck({{"e", "hello"}}, true,
                               SvEngineState::RUNNING, resync_active,
                               recheck_active),
          "no v2 field (older de_mavlink): no check");
    CHECK(!svHelloNeedsRecheck({{"e", "hello"}, {"v2", "false"}}, true,
                               SvEngineState::RUNNING, resync_active,
                               recheck_active),
          "non-bool v2: no check");

    // no package -> nothing (and it must not look at the v2 flag first)
    CHECK(!svHelloNeedsRecheck({{"e", "hello"}, {"v2", false}}, false,
                               SvEngineState::RUNNING, resync_active,
                               recheck_active),
          "no package: no check");

    // a non-live engine -> nothing
    CHECK(!svHelloNeedsRecheck({{"e", "hello"}, {"v2", false}}, true,
                               SvEngineState::READY, resync_active,
                               recheck_active),
          "READY: no check");
    CHECK(!svHelloNeedsRecheck({{"e", "hello"}, {"v2", false}}, true,
                               SvEngineState::COMPLETED, resync_active,
                               recheck_active),
          "COMPLETED: no check");

    // the boot re-sync owns the hello while it runs
    CHECK(!svHelloNeedsRecheck({{"e", "hello"}, {"v2", false}}, true,
                               SvEngineState::RUNNING, true,
                               recheck_active),
          "boot resync active: no check");

    if (g_fails == 0)
        std::printf("%d/%d checks passed\n", g_checks, g_checks);
    return g_fails;
}
