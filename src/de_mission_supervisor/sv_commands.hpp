#ifndef SV_COMMANDS_H_
#define SV_COMMANDS_H_

/**
 * @file sv_commands.hpp
 * @brief commands returned by CSupervisorCore inputs (P2-02).
 *
 * The core never executes anything: every input method returns a
 * vector<SvCommand> and the IO layer (P2-03/05+) executes them - nav
 * commands become NAV_ADAPTER_ACTION intermodule messages (PROTOCOL.md),
 * DispatchAction runs the legacy action bridge (D8), EmitEvent goes out
 * as Sync_EventFire (D9), Journal/Status/Error are self-explanatory.
 */

#include <string>
#include <vector>

#include "sv_types.hpp"

namespace de
{
namespace mission_supervisor
{

enum class SvCmdKind
{
    NAV_LOAD,           // upload fc_items (whole package segment table)
    NAV_GOTO,           // jump to seq; auto_mode=true also asks for AUTO
    NAV_MODE,           // P2-10: explicit mode change, name in `name`
    NAV_HOLD,           // hold at current position
    NAV_UPLOAD_START,   // P2-08: upload items then start at start_seq
    NAV_GUIDED,         // P2-09: guided goto/orbit, params in payload
    NAV_GUIDED_LEASE,   // P2-09: lease renewal {a:"lease", id}
    NAV_GUIDED_END,     // P2-09: immediate end {a:"guided_end", id}
    NAV_UNLOAD,         // drop the v2 package from the nav adapter (to v1)
    DISPATCH_ACTION,    // run manifest "action" row via the legacy bridge
                        // (SU-02: `action`/`with` set + row_index<0 = a
                        // sensor-lane do/on_exit dispatch, no manifest row)
    EMIT_EVENT,         // Sync_EventFire with package scope + nonce
    NAV_ACTIVATE,       // SU-02: sensor branch -> flight mission (name=id)
    SENSOR_ACTIVATE,    // SU-02: nav lane/operator -> sensor mission
                        // (name=id, text=cause, payload=trigger payload)
    JOURNAL,            // append text to the run journal
    STATUS,             // emit a supervisor status report (1087)
    ERROR_CMD,          // report text to the GCS (Error message)
    PERSIST,            // P2-11: run state changed - rewrite de_run_file
    ALLOC_BEGIN,        // P4B-05: an allocated template's trigger won -
                        // name=template id, payload={aid,event,alloc,
                        // cur_prio,idle}; the IO layer's CSvAlloc owns
                        // bidding/assignment/claims from there
    NAV_LAUNCH,         // P4B-09: activation reached while disarmed on an
                        // eligible start:ground role - the shell runs the
                        // controlled launch sequence (upload segment ->
                        // preflight -> non-forced arm -> goto 1). seq is
                        // the mission segment start; nav_id correlates
                        // the final goto like NAV_GOTO does; name=mission
    APPROVAL_REQ,       // P4B-09: the core asks the shell to raise an
                        // approval request - payload={kind,mission,...
                        // (see sv_supervisor_approval.cpp)}; only emitted
                        // for approval fields != "auto"
    LAUNCH_REFUSAL,     // P4F-05: a launch refusal's joined reasons (the
                        // route-check fallback lives in the core and can
                        // not reach shell state) - the shell mirrors it
                        // into the 1087 launch.last_refusal field
    TRACK_LOCK,         // MP-0217: a track step's lock dispatch -
                        // name=observing party, with={trk,cam},
                        // action_id=the step's pending id. Self -> a
                        // local visual_tracker.lock invoke; a remote
                        // party -> a unicast sys.track.lock envelope
    TRACK_UNLOCK        // MP-0217: the pass-exit unlock - name=party,
                        // with={cam}; same self/remote split, never
                        // drives a step result
};

struct SvCommand
{
    SvCmdKind kind = SvCmdKind::JOURNAL;

    int         nav_id = 0;                 // NAV_* correlation id
    int         seq = -1;                   // NAV_GOTO target seq
    bool        auto_mode = false;          // NAV_GOTO: also request AUTO
    std::vector<SvFcItem> items;            // NAV_LOAD / NAV_UPLOAD_START
    std::string hash;                       // NAV_LOAD package hash
    int         start_seq = 1;              // NAV_UPLOAD_START

    int         row_index = -1;             // DISPATCH_ACTION manifest row
    std::string action_id;                  // DISPATCH_ACTION idempotency id
    std::string action;                     // SU-02 DISPATCH_ACTION "<ns>.<act>"
    Json_de     with;                       // SU-02 DISPATCH_ACTION params

    std::string name;                       // EMIT_EVENT event name
    Json_de     payload;                    // EMIT_EVENT / NAV_GUIDED params
    std::string nonce;                      // EMIT_EVENT dedupe nonce
    int         on_end_seq = -1;            // NAV_GUIDED: resume target
                                            // (package seq; <1 = "rtl")

    std::string text;                       // JOURNAL / ERROR_CMD text
    int         severity = 3;               // ERROR_CMD: NOTIFICATION_TYPE_*


    static SvCommand journal (const std::string& text)
    {
        SvCommand c; c.kind = SvCmdKind::JOURNAL; c.text = text; return c;
    }

    static SvCommand status ()
    {
        SvCommand c; c.kind = SvCmdKind::STATUS; return c;
    }

    static SvCommand launch_refusal (const std::string& reasons)
    {
        SvCommand c; c.kind = SvCmdKind::LAUNCH_REFUSAL; c.text = reasons;
        return c;
    }

    static SvCommand error (const std::string& text)
    {
        SvCommand c; c.kind = SvCmdKind::ERROR_CMD; c.text = text; return c;
    }
};

}
}

#endif
