#ifndef SV_JOURNAL_LINE_H_
#define SV_JOURNAL_LINE_H_

/**
 * @file sv_journal_line.hpp
 * @brief DE-0023 - formats the ACTION_RESULT journal line. The result
 *        data rides on the line as compact JSON so a run journal shows
 *        what an action returned, not only ok/err. Pure - no IO.
 */

#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{

// a result payload longer than this is cut - one bad module must not
// flood the journal line
constexpr size_t SV_JOURNAL_DATA_MAX = 200;

inline std::string svActionResultLine (const std::string& id,
                                       const bool ok,
                                       const std::string& err,
                                       const std::string& label,
                                       const Json_de* data)
{
    std::string line = "ACTION_RESULT " + id +
                       (ok ? " ok" : " err: " + err) +
                       (label.empty() ? "" : " (" + label + ")");
    if (data != nullptr)
    {
        std::string dumped = data->dump();
        if (dumped.size() > SV_JOURNAL_DATA_MAX)
            dumped = dumped.substr(0, SV_JOURNAL_DATA_MAX - 3) + "...";
        line += " " + dumped;
    }
    return line;
}

} // namespace mission_supervisor
} // namespace de

#endif
