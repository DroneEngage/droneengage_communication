/**
 * @file sv_package_io.hpp
 * @brief pure helpers for the mission supervisor IO layer (TASK-P2-03).
 *
 * No de_comm objects, no sockets - just canonical rules used by CSupervisor
 * and the standalone tests:
 *  - package sha256 ("sha256:<hex>" over the canonical pkg string)
 *  - capability namespace -> module class map
 *  - Andruav vehicle type -> package vehicle class string
 *  - event-name wire mapping ("v1.<n>" rows <-> v1 event ids "<n>")
 */
#ifndef SV_PACKAGE_IO_H_
#define SV_PACKAGE_IO_H_

#include <cerrno>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <string>
#include <system_error>
#include <vector>

#include <fcntl.h>
#include <unistd.h>

namespace de {
namespace mission_supervisor {

/// "sha256:<hex>" over `bytes` (OpenSSL EVP).
std::string svSha256Hex (const std::string& bytes);

/// capability namespace -> module classes that can serve it ("payload" is
/// served by the gpio class OR the FC itself - handled by the caller which
/// checks "gpio" presence OR the mavlink module).
std::vector<std::string> svModuleClassesForCapability (const std::string& capability);

/// ANDRUAV_UNIT_TYPE_* -> "copter" | "plane" | "rover" ; "" when the unit
/// type has no v2 vehicle class (gcs/tracker/...).
std::string svVehicleClassName (const int andruav_vehicle_type);

/// MP-0508: true for the classes that fly with an FC ("copter", "plane",
/// "rover", and "vtol" once MP-0514 lands it). A "static" unit has no FC
/// and never gets the autopilot check.
bool svVehicleClassIsFlying (const std::string& vehicle_class);

/// MP-0508: the v2 nav path is ArduPilot only. MAV_AUTOPILOT_GENERIC (0)
/// stays allowed - de_mavlink treats it as ArduPilot.
bool svAutopilotSupportsMissionV2 (const int autopilot);

/// MP-0508: display name for the refusal text ("PX4", "ArduPilot",
/// "generic", else "id <n>").
std::string svAutopilotName (const int autopilot);

/// emit wire name: "v1.7" -> "7" ; any other name passes through unchanged.
std::string svEventWireName (const std::string& event_name);

/// incoming name -> latch name: "7" -> "v1.7" ; non-numeric passes through.
std::string svEventLatchName (const std::string& wire_name);

/// P2-11: write `text` to `path` atomically and durably (tmp file +
/// fsync + rename + directory fsync) - a kill mid-write or a power cut
/// can never leave a truncated run/package file behind (D3). The old
/// file is rotated to `path + ".prev"` before the install so a corrupt
/// new file can fall back to the previous generation
/// (svReadFileWithFallback).
/// `sync_fd` is ::fsync in production; tests pass a counting stub.
/// Header-inline so the standalone sv-core tests exercise the same path.
inline bool svAtomicWriteFile (const std::string& path, const std::string& text,
                               const std::function<int(int)>& sync_fd = nullptr)
{
    const std::function<int(int)> flush_fd =
        sync_fd ? sync_fd : std::function<int(int)>(::fsync);
    const std::string tmp  = path + ".tmp";
    const std::string prev = path + ".prev";

    // write + fsync the tmp file before it is installed
    const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return false;
    const char* p = text.data();
    size_t left = text.size();
    bool ok = true;
    while (left > 0)
    {
        const ssize_t w = ::write(fd, p, left);
        if (w < 0)
        {
            if (errno == EINTR) continue;
            ok = false;
            break;
        }
        p += w;
        left -= (size_t) w;
    }
    if (ok && flush_fd(fd) != 0) ok = false;
    if (::close(fd) != 0) ok = false;
    if (!ok)
    {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        return false;
    }

    std::error_code ec;
    // rotate the last good file aside for the fallback reader - a crash
    // between the two renames loses `path` but keeps `prev`
    if (std::filesystem::exists(path, ec))
        std::filesystem::rename(path, prev, ec);
    if (!ec) std::filesystem::rename(tmp, path, ec);
    if (ec)
    {
        // install failed - put the previous file back when it moved
        std::error_code ec2;
        std::filesystem::rename(prev, path, ec2);
        std::filesystem::remove(tmp, ec2);
        return false;
    }

    // fsync the directory so the renames survive a power cut - the data
    // is already installed, so a failure here is not worth failing over
    const std::string dir = std::filesystem::path(path).parent_path().string();
    const int dir_fd = ::open(dir.empty() ? "." : dir.c_str(),
                              O_RDONLY | O_DIRECTORY);
    if (dir_fd >= 0)
    {
        flush_fd(dir_fd);
        ::close(dir_fd);
    }
    return true;
}


/// D3: read `path`; when it is missing, empty, or rejected by
/// `acceptable` (e.g. a JSON parse that throws), fall back to
/// `path + ".prev"` - the previous durable generation kept by
/// svAtomicWriteFile. Returns true with `out` set on success.
inline bool svReadFileWithFallback (const std::string& path, std::string& out,
                                    const std::function<bool(const std::string&)>& acceptable = nullptr)
{
    const auto try_read = [&](const std::string& p) -> bool
    {
        std::ifstream f(p, std::ios::binary);
        if (!f.is_open()) return false;
        std::string s((std::istreambuf_iterator<char>(f)),
                      std::istreambuf_iterator<char>());
        if (s.empty()) return false;
        if (acceptable && !acceptable(s)) return false;
        out = std::move(s);
        return true;
    };
    return try_read(path) || try_read(path + ".prev");
}

/// DE-0185: when `path` holds a file `acceptable` rejects (or cannot
/// read), rename it to `path + ".bad"` so a later persist never rotates
/// the corrupt content into ".prev". Returns true when a move happened.
/// A missing file or an acceptable one is left alone.
inline bool svMoveUnacceptableFileAside (const std::string& path,
                                        const std::function<bool(const std::string&)>& acceptable)
{
    std::error_code ec;
    if (!std::filesystem::exists(path, ec)) return false;
    std::ifstream f(path, std::ios::binary);
    const std::string s((std::istreambuf_iterator<char>(f)),
                        std::istreambuf_iterator<char>());
    if (acceptable(s)) return false;
    std::filesystem::rename(path, path + ".bad", ec);
    return !ec;
}

} // namespace mission_supervisor
} // namespace de

#endif // SV_PACKAGE_IO_H_
