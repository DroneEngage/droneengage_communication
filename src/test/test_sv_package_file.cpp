/**
 * @file test_sv_package_file.cpp
 * @brief de_package_file across a package load (review P2/P3 section 6.1):
 *        a failed load restores the previous READY package's file instead
 *        of deleting it; with no previous package the file is deleted.
 *
 * Build & run:  make -C src/test run-sv-package-file
 */
#include <cerrno>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <unistd.h>

#include "../de_mission_supervisor/sv_package_file.hpp"
#include "../de_mission_supervisor/sv_package_io.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"

using namespace de::mission_supervisor;
namespace fs = std::filesystem;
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

static std::string g_path;

static void writeFile (const std::string& text)
{
    std::ofstream f(g_path, std::ios::trunc);
    f << text;
}

static std::string readFile ()
{
    std::ifstream f(g_path);
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

static const std::string OLD_PKG = R"({"hash":"aaaa","pkg":"old"})";
static const std::string NEW_PKG = R"({"hash":"bbbb","pkg":"new"})";

// previous package READY, new load fails -> old file back
bool test_failed_load_restores_previous ()
{
    writeFile(OLD_PKG);
    SvPackageFileGuard g;
    g.setPath(g_path);
    g.begin(true);
    writeFile(NEW_PKG);                  // persistPackage
    ASSERT_TRUE(g.rollback());
    ASSERT_EQ(readFile(), OLD_PKG);
    ASSERT_FALSE(fs::exists(g_path + ".tmp"));
    return true;
}

// no previous package, new load fails -> file deleted (old behaviour)
bool test_failed_first_load_deletes ()
{
    fs::remove(g_path);
    SvPackageFileGuard g;
    g.setPath(g_path);
    g.begin(false);
    writeFile(NEW_PKG);
    ASSERT_FALSE(g.rollback());
    ASSERT_FALSE(fs::exists(g_path));
    return true;
}

// a stale file with no package in the core is not resurrected
bool test_stale_file_without_active_package_deleted ()
{
    writeFile(OLD_PKG);
    SvPackageFileGuard g;
    g.setPath(g_path);
    g.begin(false);
    writeFile(NEW_PKG);
    ASSERT_FALSE(g.rollback());
    ASSERT_FALSE(fs::exists(g_path));
    return true;
}

// successful load keeps the new file; a later rollback call is harmless
// only in the sense that it has nothing to restore
bool test_success_keeps_new ()
{
    writeFile(OLD_PKG);
    SvPackageFileGuard g;
    g.setPath(g_path);
    g.begin(true);
    writeFile(NEW_PKG);
    g.commit();
    ASSERT_EQ(readFile(), NEW_PKG);
    return true;
}

// paged retry (ack:4 -> segment load) then the segment load fails:
// still one begin, so the old file comes back
bool test_retry_then_fail_restores ()
{
    writeFile(OLD_PKG);
    SvPackageFileGuard g;
    g.setPath(g_path);
    g.begin(true);
    writeFile(NEW_PKG);
    // ... full layout rejected, sendSegmentLoad, then that fails
    ASSERT_TRUE(g.rollback());
    ASSERT_EQ(readFile(), OLD_PKG);
    return true;
}

// the core unloaded its package while the new load was pending: a failed
// load must not bring the unloaded package back
bool test_unload_during_pending_load ()
{
    writeFile(OLD_PKG);
    SvPackageFileGuard g;
    g.setPath(g_path);
    g.begin(true);
    writeFile(NEW_PKG);
    fs::remove(g_path);                  // deletePackageFile (clear / v1 upload)
    g.forgetPrevious();
    ASSERT_FALSE(g.rollback());
    ASSERT_FALSE(fs::exists(g_path));
    return true;
}

// previous package active but its file is missing -> nothing to restore
bool test_previous_active_file_missing ()
{
    fs::remove(g_path);
    SvPackageFileGuard g;
    g.setPath(g_path);
    g.begin(true);
    writeFile(NEW_PKG);
    ASSERT_FALSE(g.rollback());
    ASSERT_FALSE(fs::exists(g_path));
    return true;
}

// two loads in a row: the second snapshot is the committed first package
bool test_second_load_snapshots_committed ()
{
    writeFile(OLD_PKG);
    SvPackageFileGuard g;
    g.setPath(g_path);
    g.begin(true);
    writeFile(NEW_PKG);
    g.commit();
    g.begin(true);
    writeFile(R"({"hash":"cccc","pkg":"third"})");
    ASSERT_TRUE(g.rollback());
    ASSERT_EQ(readFile(), NEW_PKG);
    return true;
}

// ----------------------------------------------------- D3 durability

// D3: the write fsyncs the file before the rename and the directory
// after it - the injected counter sees both calls
bool test_d3_atomic_write_fsyncs ()
{
    int syncs = 0;
    const auto counting_sync = [&syncs](int) -> int { ++syncs; return 0; };
    ASSERT_TRUE(svAtomicWriteFile(g_path, NEW_PKG, counting_sync));
    ASSERT_EQ(syncs, 2);                     // file + directory
    ASSERT_EQ(readFile(), NEW_PKG);
    ASSERT_FALSE(fs::exists(g_path + ".tmp"));
    return true;
}

// D3: a failed write keeps the previous file intact - the sync failure
// lands before the install, so nothing is rotated or renamed
bool test_d3_failed_write_keeps_previous ()
{
    ASSERT_TRUE(svAtomicWriteFile(g_path, OLD_PKG));
    int calls = 0;
    const auto failing_sync = [&calls](int) -> int
    {
        ++calls;
        return calls == 1 ? -1 : 0;        // fail the file fsync
    };
    errno = EIO;
    ASSERT_FALSE(svAtomicWriteFile(g_path, NEW_PKG, failing_sync));
    ASSERT_EQ(readFile(), OLD_PKG);
    ASSERT_FALSE(fs::exists(g_path + ".tmp"));
    return true;
}

// D3: a truncated or empty current file falls back to the .prev
// generation that the atomic write kept
bool test_d3_corrupt_falls_back_to_prev ()
{
    ASSERT_TRUE(svAtomicWriteFile(g_path, OLD_PKG));
    ASSERT_TRUE(svAtomicWriteFile(g_path, NEW_PKG));
    ASSERT_EQ(readFile(), NEW_PKG);

    const auto is_json = [](const std::string& s) -> bool
    {
        try { Json::parse(s); return true; }
        catch (...) { return false; }
    };

    std::string out;
    writeFile("{\"hash\":\"trun");           // truncated JSON
    ASSERT_TRUE(svReadFileWithFallback(g_path, out, is_json));
    ASSERT_EQ(out, OLD_PKG);

    writeFile("");                           // empty file
    ASSERT_TRUE(svReadFileWithFallback(g_path, out, is_json));
    ASSERT_EQ(out, OLD_PKG);

    fs::remove(g_path);                      // missing file
    ASSERT_TRUE(svReadFileWithFallback(g_path, out, is_json));
    ASSERT_EQ(out, OLD_PKG);

    fs::remove(g_path + ".prev");            // nothing left to read
    ASSERT_FALSE(svReadFileWithFallback(g_path, out, is_json));
    return true;
}

// DE-0185: when current and .prev both fail the check, the corrupt
// current file moves aside to .bad so a later persist never rotates it
// into .prev
bool test_de0185_corrupt_moves_to_bad ()
{
    const auto is_json = [](const std::string& s) -> bool
    {
        try { Json::parse(s); return true; }
        catch (...) { return false; }
    };

    // corrupt current + corrupt prev (nothing usable anywhere)
    writeFile("{\"hash\":\"trun");
    std::ofstream prev(g_path + ".prev", std::ios::trunc);
    prev << "also-corrupt";
    prev.close();

    ASSERT_TRUE(svMoveUnacceptableFileAside(g_path, is_json));
    ASSERT_FALSE(fs::exists(g_path));                 // current moved away
    ASSERT_TRUE(fs::exists(g_path + ".bad"));         // kept for forensics
    ASSERT_EQ(readFile(), "");                        // nothing at current
    {
        std::ifstream bad(g_path + ".bad");
        const std::string bad_text((std::istreambuf_iterator<char>(bad)),
                                   std::istreambuf_iterator<char>());
        ASSERT_EQ(bad_text, "{\"hash\":\"trun");      // corrupt content kept
    }

    // an acceptable file is left alone
    writeFile(NEW_PKG);
    ASSERT_FALSE(svMoveUnacceptableFileAside(g_path, is_json));
    ASSERT_TRUE(fs::exists(g_path));
    ASSERT_EQ(readFile(), NEW_PKG);

    // a missing file needs no cleanup
    fs::remove(g_path);
    fs::remove(g_path + ".bad");
    ASSERT_FALSE(svMoveUnacceptableFileAside(g_path, is_json));
    ASSERT_FALSE(fs::exists(g_path + ".bad"));

    fs::remove(g_path + ".prev");
    return true;
}


int main ()
{
    const fs::path dir = fs::temp_directory_path() / ("sv_pkg_file_test_" + std::to_string(::getpid()));
    fs::create_directories(dir);
    g_path = (dir / "de_package.json").string();

    struct { const char* name; bool (*fn)(); } tests[] = {
        {"failed load restores previous",            test_failed_load_restores_previous},
        {"failed first load deletes",                test_failed_first_load_deletes},
        {"stale file without active package deleted", test_stale_file_without_active_package_deleted},
        {"success keeps new",                        test_success_keeps_new},
        {"paged retry then fail restores",           test_retry_then_fail_restores},
        {"unload during pending load",               test_unload_during_pending_load},
        {"previous active, file missing",            test_previous_active_file_missing},
        {"second load snapshots committed",          test_second_load_snapshots_committed},
        {"D3 atomic write fsyncs file + dir",        test_d3_atomic_write_fsyncs},
        {"D3 failed write keeps previous",           test_d3_failed_write_keeps_previous},
        {"D3 corrupt file falls back to prev",       test_d3_corrupt_falls_back_to_prev},
        {"DE-0185 corrupt file moves to .bad",       test_de0185_corrupt_moves_to_bad},
    };

    int passed = 0, total = 0;
    for (const auto& t : tests)
    {
        ++total;
        const bool ok = t.fn();
        std::cout << (ok ? "PASS " : "FAIL ") << t.name << std::endl;
        if (ok) ++passed;
    }
    fs::remove_all(dir);
    std::cout << std::endl << passed << "/" << total << " tests passed" << std::endl;
    return passed == total ? 0 : 1;
}
