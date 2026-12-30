#ifndef DE_SERVER_LINE_H_
#define DE_SERVER_LINE_H_

/**
 * @brief AN-0301: the "server line" start switch.
 *
 * "server_line": false (config field, or the --server_line CLI override that
 * the Andruav app sets while its Mission Server is disconnected) keeps the
 * module bus up but never opens a server link: no Auth login, no comm-server
 * or local-comm-server socket. Modules (de_mavlink, the app module) still
 * talk to each other through the broker, so the phone shows the flight
 * controller with no server. Absent or not a boolean means true - every
 * existing config keeps connecting as before.
 *
 * Kept pure so the Makefile tests the rule without linking the broker.
 */

#include "../de_common/helpers/json_nlohmann.hpp"

namespace de
{
namespace andruav_servers
{

    inline constexpr const char* SERVER_LINE_FIELD = "server_line";

    inline bool serverLineEnabled (const nlohmann::json& config)
    {
        if (!config.is_object()) return true;
        const auto it = config.find(SERVER_LINE_FIELD);
        if (it == config.end() || !it->is_boolean()) return true;
        return it->get<bool>();
    }

} // namespace andruav_servers
} // namespace de

#endif // DE_SERVER_LINE_H_
