/**
 * @file test_sv_patterns.cpp
 * @brief TASK-P4B-03A — the supervisor drives a pattern-compiled package
 *        with zero production changes.
 *
 * The webclient compiler expands de.operation/2 `pattern` steps into
 * ordinary nav/set manifest rows; this test pins the supervisor's
 * behaviour on that output (fixtures/pattern_survey_concave_terrain
 * .pkg.json — the compiler golden, byte-identical):
 *
 *   - the whole layout walks with onFcCurrent/onFcReached and no fault
 *   - `set.cam_trigg` rows (MAV_CMD_DO_SET_CAM_TRIGG_DIST per lane) are
 *     skipped for cursor targeting exactly like set.speed — a current
 *     report landing on one re-anchors at the preceding nav row
 *   - a mid-lane pause/resume navigates back to that lane's nav item
 *   - lane_actions fire exactly once each at their geometric _a/_b
 *     anchors (step = the pattern id, sub = the lane tag)
 *
 * Build & run:  make -C src/test sv-patterns   &&   ./src/test/test_sv_patterns
 */
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/sv_types.hpp"
#include "../de_mission_supervisor/sv_commands.hpp"
#include "../de_mission_supervisor/sv_package_model.hpp"
#include "../de_mission_supervisor/sv_core.hpp"

using namespace de::mission_supervisor;
using Json = nlohmann::json;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))


static SvPackage loadFixturePackage ()
{
    const char* path = "fixtures/pattern_survey_concave_terrain.pkg.json";
    std::ifstream f (path);
    if (!f.good())
    {
        std::cerr << "cannot open " << path
                  << " (run ./sync_fixtures.sh first)" << std::endl;
        throw std::runtime_error("fixture missing");
    }
    std::stringstream ss; ss << f.rdbuf();
    return svPackageFromJson(Json::parse(ss.str()));
}


static int countKind (const std::vector<SvCommand>& cmds, const SvCmdKind k)
{
    int n = 0;
    for (const SvCommand& c : cmds) if (c.kind == k) ++n;
    return n;
}


/// load + start + confirm the activation; the caller drives fc seqs after
static void startRun (CSupervisorCore& sv, const SvPackage& pkg)
{
    sv.onPackageLoaded(pkg);
    std::vector<SvCommand> cmds = sv.onStart("run-pat", 1000);
    int nav_id = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) nav_id = c.nav_id;
    sv.onNavResult(nav_id, true, "", 1000);
}


// ---------------------------------------------------------------- tests

bool test_fixture_loads ()
{
    std::cout << "Testing: the pattern golden package loads as a de.package/2..." << std::endl;

    SvPackage pkg = loadFixturePackage();
    ASSERT_EQ(pkg.operation_name, "pattern_survey_concave_terrain");
    ASSERT_EQ(pkg.vehicle_type, "copter");
    ASSERT_EQ(pkg.fc_items.size(), 38u);
    ASSERT_EQ(pkg.missions.at("main").seg_start, 1);
    ASSERT_EQ(pkg.missions.at("main").seg_end, 38);

    // 8 lanes x (arm + disarm) = 16 set.cam_trigg rows, all on even seqs,
    // all carrying step=<pattern id> + sub=<lane tag>
    int cam_rows = 0;
    for (const SvRow& r : pkg.rows)
    {
        if (r.kind != "set.cam_trigg") continue;
        ++cam_rows;
        ASSERT_EQ(r.step, "survey_l");
        ASSERT_TRUE(r.hasExtra("sub"));
    }
    ASSERT_EQ(cam_rows, 16);

    // the FC items behind them are DO_SET_CAM_TRIGG_DIST (206): p1=dist,
    // p3=1 to arm, all-zero to disarm
    int do_items = 0;
    for (const SvFcItem& it : pkg.fc_items)
        if (it.command == 206) ++do_items;
    ASSERT_EQ(do_items, 16);
    ASSERT_TRUE(pkg.fc_items[3].params[0] > 0);   // seq 4 arms at 11.97 m
    ASSERT_EQ(pkg.fc_items[5].params[0], 0);      // seq 6 disarms

    // 8 lanes x (start + end) lane actions + the pattern's own action
    int action_rows = 0;
    for (const SvRow& r : pkg.rows)
        if (r.kind == "action") ++action_rows;
    ASSERT_EQ(action_rows, 17);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_full_walk_no_fault ()
{
    std::cout << "Testing: walking every sequence of the pattern package..." << std::endl;

    SvPackage pkg = loadFixturePackage();
    CSupervisorCore sv;
    startRun(sv, pkg);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);
    ASSERT_TRUE(sv.missionState() == SvMissionState::ACTIVE);

    std::set<int> fired_rows;
    int dispatch_count = 0;
    for (int seq = 1; seq <= (int) pkg.fc_items.size(); ++seq)
    {
        std::vector<SvCommand> a = sv.onFcCurrent(seq, 1000 + seq);
        std::vector<SvCommand> b = sv.onFcReached(seq, 1000 + seq);
        // a duplicated MISSION_ITEM_REACHED must not refire the anchors
        if (seq == 9)
        {
            std::vector<SvCommand> dup = sv.onFcReached(seq, 1500);
            ASSERT_EQ(countKind(dup, SvCmdKind::DISPATCH_ACTION), 0);
        }
        a.insert(a.end(), b.begin(), b.end());
        // no fault, no error, walking a cam_trigg seq is a non-event
        ASSERT_EQ(countKind(a, SvCmdKind::ERROR_CMD), 0);
        ASSERT_TRUE(sv.engineState() != SvEngineState::FAULT);
        for (const SvCommand& c : a)
            if (c.kind == SvCmdKind::DISPATCH_ACTION)
            {
                ++dispatch_count;
                ASSERT_TRUE(fired_rows.insert(c.row_index).second);  // once each
            }
    }

    // end.hold completed the mission; the run idles until disarm
    ASSERT_TRUE(sv.missionState() == SvMissionState::NONE);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    // every lane action fired exactly once: 16 camera.record + 1 camera.capture
    ASSERT_EQ(dispatch_count, 17);
    int record_on = 0, record_off = 0, capture = 0;
    for (const int index : fired_rows)
    {
        const SvRow* r = pkg.rowAt(index);
        ASSERT_TRUE(r != nullptr);
        ASSERT_EQ(r->step, "survey_l");
        const std::string action = r->extraString("do");
        if (action == "camera.capture") ++capture;
        else if (action == "camera.record" &&
                 r->extra["with"].value("on", -1) == 1) ++record_on;
        else if (action == "camera.record" &&
                 r->extra["with"].value("on", -1) == 0) ++record_off;
        else ASSERT_TRUE(false);
    }
    ASSERT_EQ(capture, 1);
    ASSERT_EQ(record_on, 8);
    ASSERT_EQ(record_off, 8);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_cam_trigg_cursor_targeting ()
{
    std::cout << "Testing: set.cam_trigg rows are skipped for targeting like set.speed..." << std::endl;

    SvPackage pkg = loadFixturePackage();

    // a current report on a DO row re-anchors at the preceding NAV row —
    // the same path set.speed takes (svResumeTarget)
    ASSERT_EQ(svResumeTarget(pkg, 4), 3);    // lane0 arm -> lane0 first wp
    ASSERT_EQ(svResumeTarget(pkg, 6), 5);    // lane0 disarm -> lane0 last wp
    ASSERT_EQ(svResumeTarget(pkg, 34), 33);  // last lane disarm
    // and a NAV row resumes at itself (re-fly the leg -> re-arms the lane)
    ASSERT_EQ(svResumeTarget(pkg, 13), 13);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_resume_mid_lane ()
{
    std::cout << "Testing: pause mid-lane, resume navigates to the lane's nav item..." << std::endl;

    SvPackage pkg = loadFixturePackage();
    CSupervisorCore sv;
    startRun(sv, pkg);

    // fly to a mid-lane waypoint, pause, then resume armed+flying
    for (int seq = 1; seq <= 13; ++seq)
    {
        sv.onFcCurrent(seq, 1000 + seq);
        sv.onFcReached(seq, 1000 + seq);
    }
    sv.onPause();
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);

    sv.onFcMode("auto", true, true, 2000);
    std::vector<SvCommand> cmds = sv.onResume(2000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    int goto_seq = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) goto_seq = c.seq;
    ASSERT_EQ(goto_seq, 13);   // re-fly the lane leg - its arm DO re-fires

    std::cout << "passed" << std::endl;
    return true;
}


bool test_resume_from_cam_trigg_seq ()
{
    std::cout << "Testing: pause while a cam_trigg row is current resumes at the lane nav item..." << std::endl;

    SvPackage pkg = loadFixturePackage();
    CSupervisorCore sv;
    startRun(sv, pkg);

    // seq 4 is the lane0 arm DO row - if a report ever lands there the
    // pause takes the seq and the resume re-anchors at seq 3
    for (int seq = 1; seq <= 4; ++seq)
    {
        sv.onFcCurrent(seq, 1000 + seq);
        sv.onFcReached(seq, 1000 + seq);
    }
    sv.onPause();
    ASSERT_TRUE(sv.engineState() == SvEngineState::PAUSED);

    sv.onFcMode("auto", true, true, 2000);
    std::vector<SvCommand> cmds = sv.onResume(2000);
    ASSERT_TRUE(sv.engineState() == SvEngineState::RUNNING);

    ASSERT_EQ(countKind(cmds, SvCmdKind::NAV_GOTO), 1);
    int goto_seq = -1;
    for (const SvCommand& c : cmds)
        if (c.kind == SvCmdKind::NAV_GOTO) goto_seq = c.seq;
    ASSERT_EQ(goto_seq, 3);   // lane0's first wp - the DO arm re-fires after it

    std::cout << "passed" << std::endl;
    return true;
}


int main ()
{
    bool ok = true;
    try {
        ok = test_fixture_loads()               && ok;
        ok = test_full_walk_no_fault()          && ok;
        ok = test_cam_trigg_cursor_targeting()  && ok;
        ok = test_resume_mid_lane()             && ok;
        ok = test_resume_from_cam_trigg_seq()   && ok;
    } catch (const std::exception& e) {
        std::cerr << "EXCEPTION: " << e.what() << std::endl;
        return 1;
    }
    if (!ok)
    {
        std::cerr << "test_sv_patterns: FAILED" << std::endl;
        return 1;
    }
    std::cout << "test_sv_patterns: all tests passed" << std::endl;
    return 0;
}
