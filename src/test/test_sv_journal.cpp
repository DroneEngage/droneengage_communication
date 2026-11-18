/**
 * @file test_sv_journal.cpp
 * @brief TASK-SG-10 - the retained journal store: {a:"journal", run}
 *        file paging of a non-current run, the {a:"journals"} retained
 *        listing, run-id safety and the de_journal_keep rotation.
 *
 * Build & run:  make -C src/test run-sv-journal
 */
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>
#include <unistd.h>

#include "../de_mission_supervisor/sv_journal_store.hpp"
#include "../de_mission_supervisor/sv_journal_line.hpp"

using namespace de::mission_supervisor;
namespace fs = std::filesystem;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))

static fs::path g_dir;

// one formatted journal line: "<unix_ms> <engine> <mission> <seq> <KIND> <text>"
static std::string journalLine (const int64_t ts, const std::string& text)
{
    return std::to_string(ts) + " RUNNING main 1 NOTE " + text;
}

static void writeJournal (const std::string& name,
                          const std::vector<std::string>& lines,
                          const int mtime_offset_s = 0)
{
    const fs::path path = g_dir / name;
    std::ofstream f(path, std::ios::trunc);
    for (const std::string& l : lines) f << l << "\n";
    f.close();
    if (mtime_offset_s != 0)
    {
        std::error_code ec;
        fs::last_write_time(path,
            fs::file_time_type::clock::now() +
                std::chrono::seconds(mtime_offset_s), ec);
    }
}

// ---------------------------------------------------------------------------
// {a:"journal", run, from}: a non-current run's retained file pages by
// line index with the same contract the in-memory buffer serves
// ---------------------------------------------------------------------------
bool test_page_retained_run ()
{
    std::vector<std::string> lines;
    for (int i = 0; i < 10; ++i)
        lines.push_back(journalLine(1000 + i * 100, "run-a line " + std::to_string(i)));
    writeJournal("run-a.log", lines);
    writeJournal("run-b.log", {journalLine(5000, "run-b current")});

    // first page with a tight byte cap -> more:true
    SvJournalFilePage p1 = svJournalPageFile(g_dir.string(), "run-a", 0, 128);
    ASSERT_TRUE(p1.found);
    ASSERT_EQ(p1.from, 0);
    ASSERT_TRUE(p1.lines.size() > 0u);
    ASSERT_TRUE(p1.lines.size() < 10u);
    ASSERT_EQ(p1.lines[0], lines[0]);
    ASSERT_TRUE(p1.more);

    // continue from page.from + lines.length until more:false
    SvJournalFilePage p2 = svJournalPageFile(g_dir.string(), "run-a",
                                             p1.from + (int64_t) p1.lines.size(),
                                             128);
    ASSERT_TRUE(p2.found);
    ASSERT_EQ(p2.from, (int64_t) p1.lines.size());
    ASSERT_EQ(p2.lines[0], lines[p1.lines.size()]);

    // one uncapped page returns the whole file
    SvJournalFilePage all = svJournalPageFile(g_dir.string(), "run-a", 0,
                                              1 << 20);
    ASSERT_TRUE(all.found);
    ASSERT_EQ(all.lines.size(), 10u);
    ASSERT_FALSE(all.more);
    ASSERT_EQ(all.lines[9], lines[9]);

    // the other run's file is untouched / pages independently
    SvJournalFilePage pb = svJournalPageFile(g_dir.string(), "run-b", 0,
                                             1 << 20);
    ASSERT_TRUE(pb.found);
    ASSERT_EQ(pb.lines.size(), 1u);
    ASSERT_EQ(pb.lines[0], std::string("5000 RUNNING main 1 NOTE run-b current"));
    return true;
}

// ---------------------------------------------------------------------------
// {a:"journals"}: retained runs (run id, size, t0/t1), *.pre.log excluded,
// newest write first
// ---------------------------------------------------------------------------
bool test_list_retained_runs ()
{
    writeJournal("run-a.log",
                 {journalLine(1000, "a0"), journalLine(1100, "a1")}, -100);
    writeJournal("run-b.log",
                 {journalLine(2000, "b0"), journalLine(2100, "b1"),
                  journalLine(2200, "b2")}, -50);
    writeJournal("fedcba987654.pre.log", {journalLine(500, "pre-run")});
    writeJournal("not-a-log.txt", {"junk"});

    const std::vector<SvJournalFile> runs = svJournalList(g_dir.string());
    ASSERT_EQ(runs.size(), 2u);
    // newest write first
    ASSERT_EQ(runs[0].run, "run-b");
    ASSERT_EQ(runs[1].run, "run-a");
    ASSERT_EQ(runs[0].size, (int64_t) fs::file_size(g_dir / "run-b.log"));
    ASSERT_EQ(runs[0].t0, 2000);
    ASSERT_EQ(runs[0].t1, 2200);
    ASSERT_EQ(runs[1].t0, 1000);
    ASSERT_EQ(runs[1].t1, 1100);
    return true;
}

// ---------------------------------------------------------------------------
// a pruned or unknown run pages nothing - the supervisor answers
// "not_retained" on found:false (and hostile ids never reach the fs)
// ---------------------------------------------------------------------------
bool test_pruned_or_unknown_run ()
{
    writeJournal("run-a.log", {journalLine(1000, "a0")});

    ASSERT_FALSE(svJournalPageFile(g_dir.string(), "run-gone", 0, 4096).found);
    ASSERT_FALSE(svJournalPageFile(g_dir.string(), "../escape", 0, 4096).found);
    ASSERT_FALSE(svJournalPageFile(g_dir.string(), "a/b", 0, 4096).found);
    ASSERT_FALSE(svJournalPageFile(g_dir.string(), "", 0, 4096).found);

    ASSERT_TRUE(svJournalRunIdSafe("run-a"));
    ASSERT_FALSE(svJournalRunIdSafe("../run-a"));
    ASSERT_FALSE(svJournalRunIdSafe("run/../a"));
    ASSERT_FALSE(svJournalRunIdSafe("run\\a"));
    ASSERT_FALSE(svJournalRunIdSafe(""));
    return true;
}

// ---------------------------------------------------------------------------
// de_journal_keep: the prune keeps the newest N *.log files (the .pre.log
// sink counts toward the window like before)
// ---------------------------------------------------------------------------
bool test_prune_keeps_newest ()
{
    writeJournal("r1.log", {journalLine(100, "1")}, -400);
    writeJournal("r2.log", {journalLine(200, "2")}, -300);
    writeJournal("r3.log", {journalLine(300, "3")}, -200);
    writeJournal("r4.log", {journalLine(400, "4")}, -100);
    writeJournal("hsh.pre.log", {journalLine(50, "pre")}, -500);

    svJournalPrune(g_dir.string(), 2);
    ASSERT_FALSE(fs::exists(g_dir / "r1.log"));
    ASSERT_FALSE(fs::exists(g_dir / "r2.log"));
    ASSERT_FALSE(fs::exists(g_dir / "hsh.pre.log"));
    ASSERT_TRUE(fs::exists(g_dir / "r3.log"));
    ASSERT_TRUE(fs::exists(g_dir / "r4.log"));

    // a keep above the count is a no-op
    svJournalPrune(g_dir.string(), 20);
    ASSERT_TRUE(fs::exists(g_dir / "r3.log"));
    ASSERT_TRUE(fs::exists(g_dir / "r4.log"));
    return true;
}

// an out-of-range from is an empty final page, never an error
bool test_page_beyond_end ()
{
    writeJournal("run-a.log", {journalLine(1000, "a0")});
    const SvJournalFilePage p = svJournalPageFile(g_dir.string(), "run-a",
                                                  99, 4096);
    ASSERT_TRUE(p.found);
    ASSERT_EQ(p.from, 99);
    ASSERT_EQ(p.lines.size(), 0u);
    ASSERT_FALSE(p.more);
    return true;
}

// DE-0023: a result carrying data journals it as compact JSON on the
// ACTION_RESULT line - {text:'hi'} shows as {"text":"hi"}
static bool test_action_result_line_with_data ()
{
    const Json_de data = Json_de::parse(R"({"text":"hi"})");
    const std::string line = svActionResultLine("a1", true, "", "echo", &data);
    ASSERT_TRUE(line.find("ACTION_RESULT a1 ok (echo)") != std::string::npos);
    ASSERT_TRUE(line.find(R"({"text":"hi"})") != std::string::npos);
    return true;
}

// DE-0023: a result with no data keeps the pre-DE-0023 line unchanged
static bool test_action_result_line_without_data ()
{
    ASSERT_EQ(svActionResultLine("a1", true, "", "echo", nullptr),
              "ACTION_RESULT a1 ok (echo)");
    ASSERT_EQ(svActionResultLine("a2", false, "denied", "", nullptr),
              "ACTION_RESULT a2 err: denied");
    return true;
}

// DE-0023: oversized data is cut, not dropped, so a bad module cannot
// flood the journal
static bool test_action_result_line_truncates ()
{
    const Json_de data = Json_de::parse(
        R"({"text":")" + std::string(SV_JOURNAL_DATA_MAX + 50, 'x') + R"("})");
    const std::string line = svActionResultLine("a1", true, "", "", &data);
    ASSERT_TRUE(line.find("...") != std::string::npos);
    ASSERT_TRUE(line.size() < std::string("ACTION_RESULT a1 ok ").size() +
                            SV_JOURNAL_DATA_MAX + 8);
    return true;
}

int main ()
{
    g_dir = fs::temp_directory_path() / ("sv_journal_test_" + std::to_string(::getpid()));

    struct { const char* name; bool (*fn)(); } tests[] = {
        {"page a retained run's journal file",  test_page_retained_run},
        {"list retained runs (run,size,t0,t1)", test_list_retained_runs},
        {"pruned/unknown run -> not_retained",  test_pruned_or_unknown_run},
        {"de_journal_keep prune keeps newest",  test_prune_keeps_newest},
        {"page beyond end is an empty page",    test_page_beyond_end},
        {"ACTION_RESULT line carries data",     test_action_result_line_with_data},
        {"ACTION_RESULT line unchanged w/o data", test_action_result_line_without_data},
        {"ACTION_RESULT data is truncated",     test_action_result_line_truncates},
    };

    int passed = 0, total = 0;
    for (const auto& t : tests)
    {
        fs::remove_all(g_dir);
        fs::create_directories(g_dir);
        ++total;
        const bool ok = t.fn();
        std::cout << (ok ? "PASS " : "FAIL ") << t.name << std::endl;
        if (ok) ++passed;
    }
    fs::remove_all(g_dir);
    std::cout << std::endl << passed << "/" << total << " tests passed" << std::endl;
    return passed == total ? 0 : 1;
}
