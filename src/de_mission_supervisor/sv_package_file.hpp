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

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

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
            {
                std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
                f << m_previous;
            }
            std::filesystem::rename(tmp, m_path, ec);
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
