#ifndef SV_JOURNAL_STORE_HPP_
#define SV_JOURNAL_STORE_HPP_

/**
 * @file sv_journal_store.hpp
 * @brief TASK-SG-10 - the retained run-journal files (pure).
 *
 * The supervisor appends one journal file per run into de_journal_dir
 * (<run_id>.log; <pkg-hash-prefix>.pre.log before the first run). These
 * helpers read that directory back: the {a:"journals"} retained-run
 * listing, the {a:"journal", run, from} file page and the retention
 * prune. No sockets, no locks - tested in src/test/test_sv_journal.cpp.
 *
 * Wire (de_comm -> GCS, both on 1088):
 *   {a:"journals"}         -> {"journals":[{"run","size","t0","t1"}, ...]}
 *   {a:"journal",run,from} -> {"run","from","lines":[..],"more":bool}
 *                             or {"run","err":"not_retained"}
 */

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace de
{
namespace mission_supervisor
{

/// default journal-file retention - config de_journal_keep overrides it
constexpr std::size_t SV_JOURNAL_KEEP_FILES = 20;

/// one retained run journal - an {a:"journals"} reply entry
struct SvJournalFile
{
    std::string run;        // run id (the <run>.log stem)
    int64_t     size = 0;   // file size in bytes
    int64_t     t0 = -1;    // first line's unix_ms (-1 when unreadable)
    int64_t     t1 = -1;    // last line's unix_ms
};

/// a page of a retained journal file - the {a:"journal",run,from} reply
struct SvJournalFilePage
{
    bool        found = false;  // the run's file exists (else not_retained)
    int64_t     from = 0;       // index of the first returned line
    std::vector<std::string> lines;
    bool        more = false;   // lines remain past this page
};

/**
 * @brief a run id becomes a file name - reject anything that could
 *  escape the journal dir (separators, parent refs).
 */
inline bool svJournalRunIdSafe (const std::string& run)
{
    if (run.empty()) return false;
    if (run.find('/') != std::string::npos) return false;
    if (run.find('\\') != std::string::npos) return false;
    if (run.find("..") != std::string::npos) return false;
    return true;
}

/// the leading "<unix_ms>" stamp of a journal line (-1 when absent)
inline int64_t svJournalLineTime (const std::string& line)
{
    if (line.empty()) return -1;
    char* end = nullptr;
    const long long v = std::strtoll(line.c_str(), &end, 10);
    return (end != line.c_str()) ? (int64_t) v : -1;
}

/// the first + last non-empty line of a journal file (a bounded tail
/// read - a journal line is far under 16 KB)
inline bool svJournalFirstLast (const std::filesystem::path& path,
                                std::string& first, std::string& last)
{
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    if (!std::getline(in, first)) return false;   // empty file
    if (!first.empty() && first.back() == '\r') first.pop_back();
    in.seekg(0, std::ios::end);
    const std::streamoff size = in.tellg();
    constexpr std::streamoff TAIL = 16384;
    in.seekg(size > TAIL ? size - TAIL : (std::streamoff) 0, std::ios::beg);
    std::string line;
    if (size > TAIL) std::getline(in, line);      // drop the partial line
    last.clear();
    while (std::getline(in, line))
    {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (!line.empty()) last = line;
    }
    if (last.empty()) last = first;               // single-line file
    return true;
}

/**
 * @brief the retained runs of a journal dir: every *.log file except the
 *  *.pre.log pre-run sinks, newest write first (the rotation order).
 */
inline std::vector<SvJournalFile> svJournalList (const std::string& dir)
{
    std::vector<std::filesystem::directory_entry> logs;
    std::error_code ec;
    for (const auto& e : std::filesystem::directory_iterator(dir, ec))
        if (e.path().extension() == ".log" &&
            e.path().stem().extension() != ".pre")
            logs.push_back(e);
    std::sort(logs.begin(), logs.end(),
        [](const auto& a, const auto& b)
        { return a.last_write_time() > b.last_write_time(); });
    std::vector<SvJournalFile> out;
    for (const auto& e : logs)
    {
        SvJournalFile f;
        f.run = e.path().stem().string();
        std::error_code es;
        f.size = (int64_t) e.file_size(es);
        if (es) f.size = 0;
        std::string first, last;
        if (svJournalFirstLast(e.path(), first, last))
        {
            f.t0 = svJournalLineTime(first);
            f.t1 = svJournalLineTime(last);
        }
        out.push_back(std::move(f));
    }
    return out;
}

/**
 * @brief page <dir>/<run>.log by line index: lines[from..] capped at
 *  max_bytes of payload - the same contract the in-memory buffer serves
 *  (a dropped/oob `from` yields an empty final page). found=false marks
 *  a pruned or unknown run - the caller answers "not_retained".
 */
inline SvJournalFilePage svJournalPageFile (const std::string& dir,
                                            const std::string& run,
                                            const int64_t from,
                                            const std::size_t max_bytes)
{
    SvJournalFilePage page;
    if (!svJournalRunIdSafe(run)) return page;
    std::string path = dir;
    if (!path.empty() && path.back() != '/') path.push_back('/');
    path += run + ".log";
    std::ifstream in(path, std::ios::binary);
    if (!in) return page;
    page.found = true;
    page.from = from < 0 ? 0 : from;
    std::size_t bytes = 0;
    std::string line;
    int64_t i = 0;
    while (std::getline(in, line))
    {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (i >= page.from)
        {
            if (bytes + line.size() + 4 > max_bytes)
            {
                page.more = true;
                break;
            }
            page.lines.push_back(line);
            bytes += line.size() + 4;
        }
        ++i;
    }
    return page;
}

/**
 * @brief retention: keep the newest `keep` *.log files in dir - the
 *  *.pre.log sinks count toward the window like before.
 */
inline void svJournalPrune (const std::string& dir, const std::size_t keep)
{
    std::error_code ec;
    std::vector<std::filesystem::directory_entry> logs;
    for (const auto& e : std::filesystem::directory_iterator(dir, ec))
        if (e.path().extension() == ".log") logs.push_back(e);
    if (logs.size() <= keep) return;
    std::sort(logs.begin(), logs.end(),
        [](const auto& a, const auto& b)
        { return a.last_write_time() > b.last_write_time(); });
    for (std::size_t i = keep; i < logs.size(); ++i)
        std::filesystem::remove(logs[i].path(), ec);
}

} // namespace mission_supervisor
} // namespace de

#endif // SV_JOURNAL_STORE_HPP_
