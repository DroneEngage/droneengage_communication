#ifndef DE_MODULE_ADVERT_H_
#define DE_MODULE_ADVERT_H_

/**
 * @brief pure advert validation for module registration (DE-0203).
 *
 * handleModuleRegistration reads the identity fields with const
 * operator[] and get<T>() - a missing key aborts de_comm on the assert,
 * a mistyped value throws. The required fields are checked here first;
 * a malformed advert is dropped instead of parsed. The messages list
 * "c" arrives as an object in some builds and as an array in others, so
 * only a structured value is required.
 */

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_common/de_databus/messages.hpp"

namespace de
{
namespace comm
{

inline bool moduleAdvertWellFormed (const nlohmann::json& msg_cmd)
{
    return
        msg_cmd.contains(JSON_INTERMODULE_MODULE_ID)
        && msg_cmd[JSON_INTERMODULE_MODULE_ID].is_string()
        && !msg_cmd[JSON_INTERMODULE_MODULE_ID].get<std::string>().empty()
        && msg_cmd.contains(JSON_INTERMODULE_MODULE_KEY)
        && msg_cmd[JSON_INTERMODULE_MODULE_KEY].is_string()
        && msg_cmd.contains(JSON_INTERMODULE_MODULE_CLASS)
        && msg_cmd[JSON_INTERMODULE_MODULE_CLASS].is_string()
        && msg_cmd.contains(JSON_INTERMODULE_MODULE_MESSAGES_LIST)
        && msg_cmd[JSON_INTERMODULE_MODULE_MESSAGES_LIST].is_structured();
}

} // namespace comm
} // namespace de

#endif
