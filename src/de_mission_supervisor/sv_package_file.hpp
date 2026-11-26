#ifndef SV_PACKAGE_FILE_HPP_
#define SV_PACKAGE_FILE_HPP_

/**
 * @file sv_package_file.hpp
 * @brief keeps de_package_file consistent with the core across a package
 * load. The new package is persisted before the FC write; if that load
 * fails the core still holds the previous READY package, so the file must
 * go back to that package (not be deleted) or the vehicle comes up with no package after
 * a reboot. Pure (std only) - tested in src/test/test_sv_package_file.cpp.
 */

#include <cerrno>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include <fcntl.h>
#include <unistd.h>

namespace de
{
namespace mission_supervisor
{

class SvPackageFileGuard
{
    public:

        void setPath (const std::string& path) { m_path = path; }

        /**
         * @brief call right before persisting a new package. When the core
         * holds a package (previous_active), its file is snapshotted so a
         * failed load can put it back.
         */
        void begin (const bool previous_active)
        {
            m_active = true;
            m_has_previous = false;
            m_previous.clear();
            if (!previous_active) return;

            std::ifstream f(m_path, std::ios::binary);
            if (!f.is_open()) return;
            m_previous.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
            m_has_previous = !m_previous.empty();
        }

        /**
         * @brief the core dropped its package (clear, FC mission
         * replaced) while a load may still be pending: nothing to restore
         * any more - a later rollback just deletes the file.
         */
        void forgetPrevious ()
        {
            m_has_previous = false;
            m_previous.clear();
        }

        /// the load succeeded: the new file stays
        void commit ()
        {
            m_active = false;
            m_has_previous = false;
            m_previous.clear();
        }

        /**
         * @brief the load failed: restore the previous package's file
         * (atomic tmp + rename), or delete the file when there was none.
         * @return true when a previous package file was restored
         */
        bool rollback ()
        {
            const bool restore = m_active && m_has_previous;
            m_active = false;
            std::error_code ec;
            if (!restore)
            {
                std::filesystem::remove(m_path, ec);
                m_previous.clear();
                return false;
            }

            const std::string tmp = m_path + ".tmp";
            // DE-0186: same durability as svAtomicWriteFile - fsync the
            // restored file before the rename and the directory after it,
            // or a power cut can resurrect the failed package
            const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
            bool ok = fd >= 0;
            if (ok)
            {
                const char* p = m_previous.data();
                size_t left = m_previous.size();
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
                if (ok && ::fsync(fd) != 0) ok = false;
                if (::close(fd) != 0) ok = false;
            }
            if (!ok)
            {
                std::filesystem::remove(tmp, ec);
                m_has_previous = false;
                m_previous.clear();
                return false;
            }
            std::filesystem::rename(tmp, m_path, ec);
            if (!ec)
            {
                const std::string dir = std::filesystem::path(m_path).parent_path().string();
                const int dir_fd = ::open(dir.empty() ? "." : dir.c_str(),
                                          O_RDONLY | O_DIRECTORY);
                if (dir_fd >= 0)
                {
                    ::fsync(dir_fd);
                    ::close(dir_fd);
                }
            }
            m_has_previous = false;
            m_previous.clear();
            return !ec;
        }

    private:

        std::string m_path;
        bool        m_active = false;
        bool        m_has_previous = false;
        std::string m_previous;
};

}
}

#endif
