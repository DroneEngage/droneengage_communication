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
 */

#include "sv_action_bridge.hpp"
#include "../de_common/de_databus/messages.hpp"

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

    // known Phase-1 stub namespaces with no Phase-2 backend
    const std::string ns = action.substr(0, action.find('.'));
    if (ns == "sdr" || ns == "visual_tracker" || ns == "payload")
        out.note = "action " + action + " needs Phase 3";
    else
        out.note = "unknown action " + action;
    out.result = SvBridgeResult::UNSUPPORTED;
    return out;
}
