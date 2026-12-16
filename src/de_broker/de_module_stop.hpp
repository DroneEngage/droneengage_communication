#ifndef DE_MODULE_STOP_H_
#define DE_MODULE_STOP_H_

/**
 * @brief pure decisions for a module's intentional-stop advert (GL-0476).
 *
 * The UDP and unix registration paths share these rules. Keeping them pure
 * lets the Makefile test the wire decision without linking the broker.
 */

#include <ctime>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_common/de_databus/messages.hpp"

namespace de
{
namespace comm
{

struct ModuleStopState
{
    bool stopped_cleanly = false;
    bool clean_stop_notice_sent = false;
};

struct ModuleStopDecision
{
    bool first_stop = false;
    bool send_notice = false;
};

struct ModuleStopEvaluation
{
    bool known_module = false;
    bool stale_instance = false;
    bool apply_stop = false;
    ModuleStopDecision decision;
};

inline bool moduleAdvertRequestsStop (const nlohmann::json& msg_cmd)
{
    return msg_cmd.contains(JSON_INTERMODULE_STOP)
        && msg_cmd[JSON_INTERMODULE_STOP].is_boolean()
        && msg_cmd[JSON_INTERMODULE_STOP].get<bool>();
}

inline ModuleStopDecision decideModuleStop (ModuleStopState& state, const bool broker_online)
{
    ModuleStopDecision decision;
    decision.first_stop = !state.stopped_cleanly;
    decision.send_notice = broker_online && !state.clean_stop_notice_sent;

    state.stopped_cleanly = true;
    if (decision.send_notice) state.clean_stop_notice_sent = true;

    return decision;
}

inline ModuleStopEvaluation evaluateModuleStop (
    const bool module_known,
    const std::time_t registered_instance_timestamp,
    const nlohmann::json& msg_cmd,
    ModuleStopState& state,
    const bool broker_online)
{
    ModuleStopEvaluation evaluation;
    evaluation.known_module = module_known;
    if (!module_known) return evaluation;

    if (msg_cmd.contains(JSON_INTERMODULE_TIMESTAMP_INSTANCE)
        && msg_cmd[JSON_INTERMODULE_TIMESTAMP_INSTANCE].is_number()
        && (registered_instance_timestamp != 0)
        && (registered_instance_timestamp != msg_cmd[JSON_INTERMODULE_TIMESTAMP_INSTANCE].get<std::time_t>()))
    {
        evaluation.stale_instance = true;
        return evaluation;
    }

    evaluation.apply_stop = true;
    evaluation.decision = decideModuleStop(state, broker_online);
    return evaluation;
}

inline void clearModuleStopState (ModuleStopState& state)
{
    state.stopped_cleanly = false;
    state.clean_stop_notice_sent = false;
}

inline bool moduleStopKeepsDead (const ModuleStopState& state)
{
    return state.stopped_cleanly;
}

} // namespace comm
} // namespace de

#endif
