/**
 * @file sv_action_bridge.cpp
 * @brief legacy action bridge (TASK-P2-05) - pure builders.
 *
 * Field layouts mirror the webclient senders so the existing modules keep
 * working unchanged:
 *  - camera.capture -> Ctrl_Cameras (1041)            js_andruav_facade API_CONST_RemoteCommand_takeImage2
 *  - camera.record  -> RemoteExecute/RECORDVIDEO      js_andruav_facade API_CONST_RemoteCommand_recordVideo
 *  - gpio.write     -> GPIO_ACTION/PORT_WRITE (6519)  js_commands_api API_writeGPIO_Mission
 *  - sound.say      -> SOUND_TEXT_TO_SPEECH (6511)    js_commands_api API_soundTextToSpeech
 *  - telemetry.pause / telemetry.resume
 *                   -> RemoteExecute/TELEMETRYCTRL    js_commands_api API_pauseTelemetry / API_resumeTelemetry
 *                                                     (handled by de_mavlink's UDP proxy)
 *  - comm.set       -> Communication_Line_Set (6509) js_commands_api API_SetCommunicationChannel
 *                                                     (handled by de_comm itself)
 *  - swarm.make     -> Make_Swarm (1056)             js_commands_api API_makeSwarm
 *  - swarm.follow   -> FollowHim_Request (1054)       js_commands_api API_requestFromDroneToFollowAnother
 *                                                     (both handled by de_mavlink's swarm manager)
 *
 * Legacy aliases: pre-P1F files wrote the telemetry/swarm commands under a
 * "p2p.*" namespace even though no p2p module serves them - the p2p.* names
 * below are kept as aliases so old packages still run.
 */

#include "sv_action_bridge.hpp"
#include "../de_common/de_databus/messages.hpp"

// obs (6546) is defined in de_common 83adad8+; the vendored copy predates it
#ifndef TYPE_AndruavMessage_AI_OBSERVATIONS
#define TYPE_AndruavMessage_AI_OBSERVATIONS                  6546
#endif

using namespace de::mission_supervisor;

// mirrors js_andruavMessages.js CONST_GPIO_ACTION_PORT_WRITE /
// CONST_RemoteCommand_RECORDVIDEO - the bridge output is dispatched as the
// "ms" payload of the given Andruav message type.
constexpr int SV_GPIO_ACTION_PORT_WRITE      = 2;
constexpr int SV_RemoteCommand_RECORDVIDEO   = 111;


SvActionDispatch de::mission_supervisor::svBuildActionCommand (const SvRow& row)
{
    SvActionDispatch out;

    const std::string action = row.extraString("do");
    // "with" holds the action args (capabilities.stub.ts params); absent
    // means "no args" - fine for actions with all-optional params.
    const Json_de args = (row.hasExtra("with") && row.extra["with"].is_object())
                       ? row.extra["with"]
                       : Json_de::object();

    if (action == "camera.capture")
    {
        // {a: channel ("" = first camera), b: images, c: ms between shots}
        out.msg_type = TYPE_AndruavMessage_Ctrl_Cameras;
        out.cmd = {
            {"a", args.contains("channel") && args["channel"].is_string()
                      ? args["channel"].get<std::string>() : std::string()},
            {"b", args.contains("count") && args["count"].is_number()
                      ? args["count"].get<int>() : 1},
            {"c", 0}
        };
        out.result = SvBridgeResult::OK;
        return out;
    }

    if (action == "camera.record")
    {
        if (!args.contains("on") || !args["on"].is_boolean())
        {
            out.note = "camera.record needs boolean 'with.on'";
            out.result = SvBridgeResult::BAD_ARGS;
            return out;
        }
        out.msg_type = TYPE_AndruavMessage_RemoteExecute;
        out.cmd = {
            {"C", SV_RemoteCommand_RECORDVIDEO},
            {"Act", args["on"].get<bool>()}
        };
        if (args.contains("track") && args["track"].is_string())
            out.cmd["T"] = args["track"].get<std::string>();
        out.result = SvBridgeResult::OK;
        return out;
    }

    if (action == "gpio.write")
    {
        // API_writeGPIO_Mission layout: {a:PORT_WRITE, n|p: pin, v: value,
        // d: pwm duty cycle}
        const bool pin_is_name   = args.contains("pin") && args["pin"].is_string();
        const bool pin_is_number = args.contains("pin") && args["pin"].is_number();
        if ((!pin_is_name && !pin_is_number)
            || !args.contains("value") || !args["value"].is_number())
        {
            out.note = "gpio.write needs 'with.pin' (name or number) and numeric 'with.value'";
            out.result = SvBridgeResult::BAD_ARGS;
            return out;
        }
        out.msg_type = TYPE_AndruavMessage_GPIO_ACTION;
        out.cmd = {
            {"a", SV_GPIO_ACTION_PORT_WRITE},
            {"v", args["value"].get<int>()}
        };
        if (pin_is_name) out.cmd["n"] = args["pin"].get<std::string>();
        else             out.cmd["p"] = args["pin"].get<int>();
        if (args.contains("pwm") && args["pwm"].is_number())
            out.cmd["d"] = args["pwm"].get<int>();
        out.result = SvBridgeResult::OK;
        return out;
    }

    if (action == "sound.say")
    {
        if (!args.contains("text") || !args["text"].is_string()
            || args["text"].get<std::string>().empty())
        {
            out.note = "sound.say needs non-empty 'with.text'";
            out.result = SvBridgeResult::BAD_ARGS;
            return out;
        }
        out.msg_type = TYPE_AndruavMessage_SOUND_TEXT_TO_SPEECH;
        out.cmd = {{"t", args["text"].get<std::string>()}};
        if (args.contains("language") && args["language"].is_string())
            out.cmd["l"] = args["language"].get<std::string>();
        if (args.contains("pitch") && args["pitch"].is_number())
            out.cmd["p"] = args["pitch"].get<int>();
        if (args.contains("volume") && args["volume"].is_number())
            out.cmd["v"] = args["volume"].get<int>();
        out.result = SvBridgeResult::OK;
        return out;
    }

    if (action == "telemetry.pause" || action == "telemetry.resume"
        || action == "p2p.pause_telemetry" || action == "p2p.resume_telemetry")
    {
        // API_pauseTelemetry/API_resumeTelemetry layout {C:TELEMETRYCTRL,
        // Act:PAUSE|RESUME} - de_mavlink owns the UDP proxy. Act is stored
        // unsigned so the payload survives is_number_unsigned checks even
        // before it is re-parsed from the dumped wire text.
        const bool pause = (action == "telemetry.pause" || action == "p2p.pause_telemetry");
        out.msg_type = TYPE_AndruavMessage_RemoteExecute;
        out.cmd = {
            {"C", static_cast<unsigned int>(RemoteCommand_TELEMETRYCTRL)},
            {"Act", static_cast<unsigned int>(
                pause ? CONST_TELEMETRY_REQUEST_PAUSE
                      : CONST_TELEMETRY_REQUEST_RESUME)}
        };
        out.result = SvBridgeResult::OK;
        return out;
    }

    if (action == "comm.set")
    {
        // API_SetCommunicationChannel layout {ws,wsd,w2,wd2} - served by
        // de_comm's own parser (turnOnOff / turnOnOffLocal). The p2p/p2pd
        // wire fields have no drone-side handler and are not bridged.
        bool has_line = false;
        out.msg_type = TYPE_AndruavMessage_Communication_Line_Set;
        out.cmd = Json_de::object();
        if (args.contains("ws") && args["ws"].is_boolean())
        {
            out.cmd["ws"] = args["ws"].get<bool>();
            if (args.contains("wsd") && args["wsd"].is_number())
                out.cmd["wsd"] = args["wsd"].get<unsigned int>();
            has_line = true;
        }
        if (args.contains("w2") && args["w2"].is_boolean())
        {
            out.cmd["w2"] = args["w2"].get<bool>();
            if (args.contains("wd2") && args["wd2"].is_number())
                out.cmd["wd2"] = args["wd2"].get<unsigned int>();
            has_line = true;
        }
        if (!has_line)
        {
            out.note = "comm.set needs boolean 'with.ws' and/or 'with.w2'";
            out.result = SvBridgeResult::BAD_ARGS;
            return out;
        }
        out.result = SvBridgeResult::OK;
        return out;
    }

    if (action == "swarm.make")
    {
        // API_makeSwarm layout {a: formation, b: leader party id, h, v}
        if (!args.contains("a") || !args["a"].is_number())
        {
            out.note = "swarm.make needs numeric 'with.a' (formation)";
            out.result = SvBridgeResult::BAD_ARGS;
            return out;
        }
        out.msg_type = TYPE_AndruavMessage_Make_Swarm;
        out.cmd = {{"a", args["a"].get<int>()}};
        if (args.contains("b") && (args["b"].is_string() || args["b"].is_number()))
            out.cmd["b"] = args["b"];
        if (args.contains("h") && args["h"].is_number())
            out.cmd["h"] = args["h"].get<int>();
        if (args.contains("v") && args["v"].is_number())
            out.cmd["v"] = args["v"].get<int>();
        out.result = SvBridgeResult::OK;
        return out;
    }

    if (action == "swarm.follow")
    {
        // API_requestFromDroneToFollowAnother layout
        // {a: slot index, b: leader party id, c: slave party id, f: mode}
        if (!args.contains("a") || !args["a"].is_number()
            || !args.contains("f") || !args["f"].is_number())
        {
            out.note = "swarm.follow needs numeric 'with.a' and 'with.f'";
            out.result = SvBridgeResult::BAD_ARGS;
            return out;
        }
        out.msg_type = TYPE_AndruavMessage_FollowHim_Request;
        out.cmd = {
            {"a", args["a"].get<int>()},
            {"f", args["f"].get<int>()}
        };
        if (args.contains("b") && (args["b"].is_string() || args["b"].is_number()))
            out.cmd["b"] = args["b"];
        if (args.contains("c") && (args["c"].is_string() || args["c"].is_number()))
            out.cmd["c"] = args["c"];
        out.result = SvBridgeResult::OK;
        return out;
    }

    // known Phase-1 stub namespaces with no Phase-2 backend
    const std::string ns = action.substr(0, action.find('.'));
    if (ns == "sdr" || ns == "visual_tracker" || ns == "payload" || ns == "p2p")
        out.note = "action " + action + " needs Phase 3";
    else
        out.note = "unknown action " + action;
    out.result = SvBridgeResult::UNSUPPORTED;
    return out;
}


bool de::mission_supervisor::svIsIntermoduleOnlyMessageType (const int message_type)
{
    // nav-adapter pair (Phase 2) + the capability block (Phase 3, E7)
    // + obs (6546): a GCS must not inject observations into de_tracker.
    // + 6547 (TASK-33): board CPU reports are module -> de_comm only;
    // a server-side copy is a spoofed board report.
    // UNIT_CAPABILITIES (1089) is deliberately NOT here: it is the only
    // Phase-3 message a GCS may send (a read-only request).
    return message_type == TYPE_AndruavMessage_NAV_ADAPTER_ACTION
        || message_type == TYPE_AndruavMessage_NAV_ADAPTER_STATUS
        || message_type == TYPE_AndruavMessage_MODULE_CAPABILITIES
        || message_type == TYPE_AndruavMessage_CAPABILITY_INVOKE
        || message_type == TYPE_AndruavMessage_CAPABILITY_RESULT
        || message_type == TYPE_AndruavMessage_MODULE_STATE
        || message_type == TYPE_AndruavMessage_MODULE_CPU_STATUS
        || message_type == TYPE_AndruavMessage_AI_OBSERVATIONS;
}


bool de::mission_supervisor::svIsServerBlockedMessageType (const int message_type)
{
    // GF-01: Sync_EventFire joins the server-side block ONLY. It stays
    // out of the intermodule-only list so the unit-local emit leg
    // (forwardCommandsToModules -> processIncommingServerMessage with an
    // empty sender module key) keeps working.
    return svIsIntermoduleOnlyMessageType(message_type)
        || message_type == TYPE_AndruavMessage_Sync_EventFire;
}
