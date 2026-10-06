#ifndef SV_ACTION_BRIDGE_H_
#define SV_ACTION_BRIDGE_H_

/**
 * @file sv_action_bridge.hpp
 * @brief legacy action bridge (TASK-P2-05, README D8) - pure, no IO.
 *
 * Maps a manifest "action" row (`do` + `with`) to an Andruav module
 * command using the same wire layouts the webclient CCommandAPI sends,
 * so existing modules (camera, gpio, sound) work unchanged. Actions are
 * fire-and-forget in Phase 2.
 *
 * Unsupported stub actions (sdr.*, visual_tracker.*, payload.*) return
 * UNSUPPORTED - the caller journals a "needs Phase 3" warning and the
 * mission continues.
 */

#include <string>

#include "sv_types.hpp"

namespace de
{
namespace mission_supervisor
{

enum class SvBridgeResult
{
    OK,             // msg_type + cmd are ready to dispatch
    UNSUPPORTED,    // known namespace but no Phase-2 backend (Phase 3)
    BAD_ARGS        // missing/mistyped row args
};

struct SvActionDispatch
{
    SvBridgeResult result = SvBridgeResult::UNSUPPORTED;
    int         msg_type = 0;       // ANDRUAV_PROTOCOL_MESSAGE_TYPE value
    Json_de     cmd;                // the "ms" payload to dispatch
    std::string note;               // UNSUPPORTED/BAD_ARGS explanation
};

/// row must be a manifest "action" row (`extra` holds "do" + "with")
SvActionDispatch svBuildActionCommand (const SvRow& row);

/**
 * @brief message types that are intermodule-only and must be dropped when
 * they arrive from the server side (README E7). The nav-adapter pair
 * (6540/6541) plus the Phase-3 capability block (6542-6545): letting a GCS
 * inject CAPABILITY_INVOKE straight to a module would bypass the
 * permission map and the Supervisor entirely.
 */
bool svIsIntermoduleOnlyMessageType (const int message_type);

/**
 * @brief a message type the comm server may never deliver into this
 * unit: the intermodule-only set plus Sync_EventFire (GF-01). 1061 is
 * unit-local now - events cross units only on the 1090 fleet bus, so a
 * server-sourced copy (another unit's legacy twin or a GCS fire) is
 * dropped at the server pre-gate before the parser or any module sees
 * it.
 *
 * Checked ONLY in CSupervisor::shouldBlockServerMessage - NOT in
 * CUavosModulesManager::processIncommingServerMessage, whose empty
 * sender-module-key leg is how the Supervisor's own emit
 * (forwardCommandsToModules) reaches local modules; that path keeps the
 * narrower intermodule-only list.
 */
bool svIsServerBlockedMessageType (const int message_type);

} // namespace mission_supervisor
} // namespace de

#endif // SV_ACTION_BRIDGE_H_
