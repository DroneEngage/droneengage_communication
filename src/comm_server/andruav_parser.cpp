#include "plog/Initializers/RollingFileInitializer.h"
#include <fstream>
#include <plog/Log.h>

#include "../de_general_mission_planner/mission_manager_base.hpp"
#include "../de_mission_supervisor/sv_supervisor.hpp"
#include "../global.hpp"
#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../de_common/de_databus/localConfigFile.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../status.hpp"
#include "andruav_comm_server_manager.hpp"
#include "andruav_facade.hpp"
#include "andruav_parser.hpp"
#include "andruav_permission_map.hpp"
#include "../de_broker/de_capability_registry.hpp"

void de::andruav_servers::CAndruavParser::parseCommand(
    const std::string &sender_party_id, const int &command_type,
    const Json_de &jsonMessage) {
#ifdef DDEBUG_PARSER
  std::cout << __PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "
            << _LOG_CONSOLE_TEXT << "DEBUG: parseCommand "
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

  // Permission is checked by the comm server (fn_checkMessagePermission)
  // before this function is called, so denied messages never reach here.

  // Defense-in-depth: a view-mode sender (bit 29 AND no category/action bits)
  // may only send ID messages.  fn_checkMessagePermission already enforces
  // this, but if a message somehow reaches here from a view-mode sender,
  // drop it.  A full-control account (0xffffffff) has category bits set so
  // it is NOT treated as view-mode.
  if (command_type != TYPE_AndruavMessage_ID)
  {
    uint32_t sender_perm = 0;
    if (validateField(jsonMessage, ANDRUAV_PROTOCOL_MESSAGE_PERMISSION,
                      Json_de::value_t::number_unsigned))
    {
      sender_perm = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_PERMISSION].get<int>();
    }
    if (((sender_perm & PERMISSION_ALLOW_VIEW_MODE) == PERMISSION_ALLOW_VIEW_MODE)
        && ((sender_perm & PERMISSION_CATEGORY_ACTION_MASK) == 0))
    {
      return;
    }
  }

  // retreive unit or create a new one
  de::CAndruavUnit *unit = m_andruav_units.getUnitByName(sender_party_id);
  ANDRUAV_UNIT_INFO &unit_info = unit->getUnitInfo();

  // get message command details
  const Json_de &msg_cmd = jsonMessage.contains(ANDRUAV_PROTOCOL_MESSAGE_CMD)
                               ? jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD]
                               : Json_de();

  // if unit is new then ask for details.
  if ((command_type != TYPE_AndruavMessage_ID) && (unit_info.is_new == true)) {
    de::andruav_servers::CAndruavFacade::getInstance().API_requestID(
        sender_party_id);

    /*
        DONOT add return here unless system requires more security.
        You cannot receive messages except via Communication Server from units
       that are logged into the system so it should be secure. if you enable the
       return the following issue may happen: 1- GCS receives ID messages from
       the unit. 2- GCS send asking for mission & other info 3- unit will ignore
       these messages until it receives a MSG_ID from the WEB. 4- WebClient
       sending messages is stateless in general.
    */

    // return;
  }

  switch (command_type) {
  case TYPE_AndruavMessage_ID: {
    /*
        TYPE_AndruavMessage_ID
        GS:bool: is gcs
        UD:string: unit name
        DS:string: description
        VT:int: vehicle type

        FI:bool: useFCBIMU (optional default:false)

    */
    const Json_de command = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];
    unit_info.vehicle_type = command["VT"].get<int>();
    unit_info.is_gcs = command["GS"].get<bool>();

    unit_info.party_id = sender_party_id;

    if (!validateField(command, "UD", Json_de::value_t::string))
      return;
    if (!validateField(command, "DS", Json_de::value_t::string))
      return;

    unit_info.unit_name = command["UD"].get<std::string>();
    unit_info.description = command["DS"].get<std::string>();
    if (command.contains("VR") == true)
      unit_info.is_video_recording = command["VR"].get<int>();
    if (command.contains("FI") == true)
      unit_info.use_fcb = command["FI"].get<bool>();
    if (command.contains("SD") == true)
      unit_info.is_shutdown = command["SD"].get<bool>();
    if (command.contains("GM") == true)
      unit_info.gps_mode = command["GM"].get<int>();
    if (command.contains("AR") == true)
      unit_info.armed_status = command["AR"].get<int>();
    if (command.contains("FL") == true)
      unit_info.is_flying = command["FL"].get<bool>();
    if (command.contains("AP") == true)
      unit_info.autopilot = command["AP"].get<int>();
    if (command.contains("FM") == true)
      unit_info.flying_mode = command["FM"].get<int>();
    if (command.contains("B") == true)
      unit_info.is_gcs_blocked = command["B"].get<bool>();
    if (command.contains("x") == true)
      unit_info.is_flashing = command["x"].get<bool>();
    if (command.contains("y") == true)
      unit_info.is_whisling = command["y"].get<bool>();
    if (command.contains("b") == true)
      unit_info.is_tracking_mode = command["b"].get<bool>();
    if (command.contains("z") == true)
      unit_info.flying_last_start_time = command["z"].get<long long>();
    if (command.contains("a") == true)
      unit_info.flying_total_duration = command["a"].get<long long>();
    if (command.contains("p") == true)
      unit_info.permission = command["p"].get<std::string>();

    if (command.contains("C") == true)
      unit_info.manual_TX_blocked_mode = command["C"].get<int>();

    if (command.contains("n") == true)
      unit_info.swarm_follower_formation = command["n"].get<int>();
    if (command.contains("o") == true)
      unit_info.swarm_leader_formation = command["o"].get<int>();
    if (command.contains("q") == true)
      unit_info.swarm_leader_I_am_following = command["q"].get<std::string>();

    // if is for backward compatibility
    if (command.contains("T") == true)
      unit_info.unit_sync_time = command["T"];
    unit_info.last_access_time = get_time_usec_monotonic();

    // std::string res = unit_info.is_new?"New":"OLD" ;
    // std::cout << _INFO_CONSOLE_TEXT << "TYPE_AndruavMessage_ID: " <<
    // unit_info.is_new << _SUCCESS_CONSOLE_TEXT_ <<  msg_cmd.dump() <<
    // _NORMAL_CONSOLE_TEXT_ << std::endl;

    unit_info.is_new = false;
  } break;

  case TYPE_AndruavMessage_Unit_Name: {
    /*
        Set Unit Name
        TYPE_AndruavMessage_Unit_Name
        UN:string: unit name
        DS:string: unit description
        PR: true/false [optional]
    */

    const Json_de command = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    if (!validateField(command, "UN", Json_de::value_t::string))
      return;
    if (!validateField(command, "DS", Json_de::value_t::string))
      return;

    de::CAndruavUnitMe &m_andruavMe = de::CAndruavUnitMe::getInstance();
    de::ANDRUAV_UNIT_INFO &unit_info = m_andruavMe.getUnitInfo();

    unit_info.unit_name = command["UN"].get<std::string>();
    unit_info.description = command["DS"].get<std::string>();

    de::CLocalConfigFile &cLocalConfigFile =
        de::CLocalConfigFile::getInstance();
    cLocalConfigFile.addStringField("unitID", unit_info.unit_name.c_str());
    cLocalConfigFile.apply();
    cLocalConfigFile.addStringField("unitDescription",
                                    unit_info.description.c_str());
    cLocalConfigFile.apply();
    if ((command.contains("PR") == true) &&
        (command["PR"].get<bool>() == true)) {
      const std::time_t instance_time_stamp = std::time(nullptr);
      const std::string party_id = std::to_string(instance_time_stamp);
      cLocalConfigFile.addStringField("party_id", party_id.c_str());
      cLocalConfigFile.apply();
      /*
        Do not change party_id this will make it unstable because
        CommunicationServer expects current partyID Change will take effective
        after reboot or server disconnection. Also if server is asking for fixed
        UDP port then communication server will allocate the port for the old
        one.
      */
      // unit_info.party_id = party_id;   << do not uncomment.
    }
    de::andruav_servers::CAndruavFacade::getInstance().API_sendID(
        sender_party_id);
    // P2-12: a GCS announcing itself gets the v2 supervisor status too
    if (unit_info.is_gcs)
      mission_supervisor::CSupervisor::getInstance().onGcsSeen();
  } break;

  case TYPE_AndruavMessage_CONFIG_ACTION: {

    const Json_de cmd = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];
    std::string module_key = "";

    if (!validateField(cmd, "a", Json_de::value_t::number_unsigned))
      return;

    if (validateField(cmd, "b", Json_de::value_t::string)) {
      return; // this is an internal message.
    }

    int action = cmd["a"].get<int>();
    switch (action) {
    case CONFIG_ACTION_SHUT_DOWN_HW: {
      // Launch a detached thread to run the script
      std::thread([=]() {
        const std::string cmdStr = "./scripts/sh_shutdown.sh ";
        int result = std::system(cmdStr.c_str());
        if (result != 0) {
          PLOG(plog::error)
              << "Failed to execute sh_shutdown.sh, return code: " << result;
          std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                    << "Failed to execute sh_shutdown.sh, return code: "
                    << result << _NORMAL_CONSOLE_TEXT_ << std::endl;
        } else {
          std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
                    << "Shutdown script executed successfully"
                    << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
      }).detach();

      std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
                << "Shutdown script launched in background"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
    } break;
    case CONFIG_ACTION_RESTART_HW: {
      // Launch a detached thread to run the script
      std::thread([=]() {
        const std::string cmdStr = "./scripts/sh_reboot.sh ";
        int result = std::system(cmdStr.c_str());
        if (result != 0) {
          PLOG(plog::error)
              << "Failed to execute sh_reboot.sh, return code: " << result;
          std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                    << "Failed to execute sh_reboot.sh, return code: " << result
                    << _NORMAL_CONSOLE_TEXT_ << std::endl;
        } else {
          std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
                    << "Reboot script executed successfully"
                    << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
      }).detach();

      std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
                << "Reboot script launched in background"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
    } break;
    case CONFIG_ACTION_Restart: { /* code */
      exit(0);
    } break;

    case CONFIG_ACTION_APPLY_CONFIG:
      break;

    case CONFIG_REQUEST_FETCH_CONFIG_TEMPLATE: {
      if (!jsonMessage.contains(ANDRUAV_PROTOCOL_SENDER))
        return;
      std::string sender =
          jsonMessage[ANDRUAV_PROTOCOL_SENDER].get<std::string>();

#ifdef DEBUG
      std::cout << std::endl
                << _INFO_CONSOLE_TEXT << "CONFIG_REQUEST_FETCH_CONFIG_TEMPLATE"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

      // Read file content
      std::ifstream file("template.json");
      if (!file.is_open()) {
        // ERROR FILE NOT FOUND
        std::cout << std::endl
                  << _ERROR_CONSOLE_BOLD_TEXT_ << "cannot read template.json"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        de::andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(
            std::string(), 0, ERROR_3DR, NOTIFICATION_TYPE_ERROR,
            "cannot read template.json");
        Json_de empty_file_content_json = {};
        de::andruav_servers::CAndruavFacade::getInstance()
            .API_sendConfigTemplate(sender, module_key, empty_file_content_json,
                                    true);
        return;
      }

      // Read file into string
      std::string file_content((std::istreambuf_iterator<char>(file)),
                               std::istreambuf_iterator<char>());
      file.close();

      // Parse string to JSON
      Json_de file_content_json = Json_de::parse(file_content);

      de::andruav_servers::CAndruavFacade::getInstance().API_sendConfigTemplate(
          sender, module_key, file_content_json, true);
    } break;

    default:
      break;
    }
  } break;

  case TYPE_AndruavMessage_DE_EVENT: {
    // P4A-04: a fleet event envelope (de.package/2.2). The supervisor's
    // bus validates v/oh/run/sd/ttl, dedupes, orders per source and
    // delivers through the shared event path; non-fleet packages drop it.
    mission_supervisor::CSupervisor::getInstance().onFleetEvent(
        msg_cmd, sender_party_id);
  } break;

  case TYPE_AndruavMessage_DE_EVENT_ACK: {
    // P4A-05: a fleet event ack batch {v,run,ids,from} - resolves the
    // sender's retry table; non-fleet packages drop it. (A GCS-sent
    // copy never reaches here - the permission gate drops it.)
    mission_supervisor::CSupervisor::getInstance().onFleetEventAck(
        msg_cmd, sender_party_id);
  } break;

  case TYPE_AndruavMessage_DE_ROSTER: {
    // P4A-05: the presence beacon {v,op,oh,run,src,role} - who is in the
    // operation run (learned recipients) and who is back after a link
    // loss; non-fleet packages drop it. P4A-07 adds the roster fields.
    mission_supervisor::CSupervisor::getInstance().onFleetRoster(
        msg_cmd, sender_party_id);
  } break;

  case TYPE_AndruavMessage_DE_WORLD: {
    // P4A-08: operator decisions {v,run,ops:[{o:"state",tid,st,t,by}]} -
    // the permission gate (GCS + WP_CONTROL) ran upstream; the
    // supervisor feeds the world model and recomputes the target table
    mission_supervisor::CSupervisor::getInstance().onWorldDecision(
        msg_cmd, sender_party_id);
  } break;

  case TYPE_AndruavMessage_Sync_EventFire: {
    // Events received from another units.

    const Json_de cmd = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    // P4A-04: the legacy twin of a 1090 envelope ("eid") is skipped on a
    // fleet package - the envelope itself delivers the event once.
    if (mission_supervisor::CSupervisor::getInstance().isFleetTwin(cmd)) break;

    if (validateField(cmd, "d", Json_de::value_t::string)) {
      // string droneengage event format.
      // acceptExternalEvent drops duplicates ("n") and out-of-scope ("sc") events.
      if (mission::CMissionManagerBase::getInstance().acceptExternalEvent(cmd, sender_party_id)) {
        std::string event_id = cmd["d"].get<std::string>();

        if (mission_supervisor::CSupervisor::getInstance().isV2()) {
          // v2 engine owns events: route to the supervisor instead of the
          // v1 fireWaitingCommands (P2-05).
          const Json_de payload =
              (cmd.contains("ed") && cmd["ed"].is_object()) ? cmd["ed"]
              : (cmd.contains("m")  && cmd["m"].is_object())  ? cmd["m"]
                                                              : Json_de::object();
          mission_supervisor::CSupervisor::getInstance().onExternalEvent(
              event_id, payload, sender_party_id);
        } else if (validateField(cmd, "m", Json_de::value_t::object)) {
          // Fire event with message data
          mission::CMissionManagerBase::getInstance().fireWaitingCommands(
              event_id, cmd["m"]);
        } else {
          // Fire event without message data
          mission::CMissionManagerBase::getInstance().fireWaitingCommands(
              event_id);
        }
      }
    }
  } break;

  case TYPE_AndruavMessage_Communication_Line_Set: {
    /**
     * @brief used to set communication channels on/off
     * current fields are:
     * [p2p]: for turning p2p on/off or leave as is.
     * [ws]: for turning communication server websocket on/off or leave as is.
     * [wsd]: duration of websocket off in seconds.
     * [w2]: for turning communication server LOCAL websocket on/off or leave as
     * is. [wd2]: duration of websocket off in seconds.
     */

    const Json_de command = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    if (validateField(command, "ws", Json_de::value_t::boolean)) {

      bool ws_on_off = command["ws"].get<bool>();
      uint32_t ws_duration = 0;
      if (validateField(command, "wsd", Json_de::value_t::number_unsigned)) {
        ws_duration = command["wsd"].get<int>();
      }
      de::andruav_servers::CAndruavCommServerManager::getInstance().turnOnOff(
          ws_on_off, ws_duration);
    }

    if (validateField(command, "w2", Json_de::value_t::boolean)) {

      bool ws_on_off = command["w2"].get<bool>();
      uint32_t ws_duration = 0;
      if (validateField(command, "wd2", Json_de::value_t::number_unsigned)) {
        ws_duration = command["wd2"].get<int>();
      }
      de::andruav_servers::CAndruavCommServerManager::getInstance()
          .turnOnOffLocal(ws_on_off, ws_duration);
    }
  } break;

  case TYPE_AndruavMessage_LocalServer_ACTION: {
    /**
     * @brief Set IP/Port of Local Communication Server.
     * current fields are:
     * [u]: url/ip
     * [p]: port
     */

    const Json_de command = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    if ((validateField(command, "u", Json_de::value_t::string)) &&
        (validateField(command, "p", Json_de::value_t::string))) {
      const std::string url = command["u"].get<std::string>();
      const std::string port = command["p"].get<std::string>();

      de::andruav_servers::CAndruavCommServer::getInstance().turnOnOff(false,
                                                                       0);
      de::andruav_servers::CAndruavCommServerLocal::getInstance()
          .reconnectToCommServer("192.168.1.144", "9967", "my_key");
    }
  } break;

  case TYPE_AndruavMessage_Upload_DE_Mission: {
    /**
     * @brief This is an important function that handles DE Mission.
     * TYPE_AndruavMessage_Upload_DE_Mission is handled by mavlink amd
     * can be handled by any module that wants to execute missions.
     *
     */

    de::CAndruavUnitMe &andruavMe = de::CAndruavUnitMe::getInstance();
    de::ANDRUAV_UNIT_INFO &unit_info = andruavMe.getUnitInfo();

    if (unit_info.is_gcs_blocked)
      break;

    const Json_de command = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    /*
        a : std::string serialized mission file
    */
    if (!validateField(command, "j", Json_de::value_t::object)) {
      andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(
          std::string(), 0, ERROR_3DR, NOTIFICATION_TYPE_ERROR,
          "Bad input plan file");

      break;
    }

    if (validateField(command, "e", Json_de::value_t::boolean)) {
      // de::mission::CMissionManagerBase::getInstance().clearModuleMissionItems();
    }

    const Json_de plan_object = command["j"];

    if (de::mission::CMissionManagerBase::getInstance().extractPlanModule(
        plan_object) == true)
    {
      // echo the applied plan_hash back to the GCS (TASK-16 consistency check)
      std::string plan_hash;
      int items_count = 0;
      if (de::mission::CMissionManagerBase::getInstance().takePendingPlanReport(plan_hash, items_count) == true)
      {
        andruav_servers::CAndruavFacade::getInstance().API_sendPlanApplied(
            std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), plan_hash, items_count);
      }
    }

#ifdef DDEBUG
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DroneEngage Mission-Upload: " << plan_object.dump()
              << std::endl;
#endif
  } break;

  case TYPE_AndruavMessage_DE_Package_Upload: {
    /**
     * @brief de.package/2 upload (P2-03). CSupervisor validates hash,
     *  vehicle class and engine state, persists the package and sends the
     *  nav-adapter load. The message is NOT forwarded to de_mavlink -
     *  the supervisor drives the FC through NAV_ADAPTER_ACTION (6540).
     */

    de::CAndruavUnitMe &andruavMe = de::CAndruavUnitMe::getInstance();
    de::ANDRUAV_UNIT_INFO &unit_info = andruavMe.getUnitInfo();

    if (unit_info.is_gcs_blocked)
      break;

    mission_supervisor::CSupervisor::getInstance().onPackageUpload(
        jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD]);
  } break;

  case TYPE_AndruavMessage_DE_Supervisor_Action: {
    /**
     * @brief run control (P2-05): start/stop/pause/resume/activate/fire/
     *  clear/status/journal.
     */

    de::CAndruavUnitMe &andruavMe = de::CAndruavUnitMe::getInstance();
    de::ANDRUAV_UNIT_INFO &unit_info = andruavMe.getUnitInfo();

    if (unit_info.is_gcs_blocked)
      break;

    mission_supervisor::CSupervisor::getInstance().onSupervisorAction(
        sender_party_id, jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD]);
  } break;

  case TYPE_AndruavMessage_DE_OP_CONTROL: {
    /**
     * @brief P4A-09: the two-phase fleet deploy - prepare/start/abort/
     *  status. The permission gate (GCS + WP_CONTROL) ran upstream; the
     *  supervisor validates the binding, loads the package on the
     *  Phase-2 path and answers READY/FAIL/STARTED on 1094.
     */

    de::CAndruavUnitMe &andruavMe = de::CAndruavUnitMe::getInstance();
    de::ANDRUAV_UNIT_INFO &unit_info = andruavMe.getUnitInfo();

    if (unit_info.is_gcs_blocked)
      break;

    mission_supervisor::CSupervisor::getInstance().onOpControl(
        sender_party_id, jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD]);
  } break;

  case TYPE_AndruavMessage_UNIT_CAPABILITIES: {
    /**
     * @brief P3-02: read-only request {r:true} - answer with the unit's
     *  capability registry snapshot. Not in the permission map (same as
     *  the status requests); a capability result never arrives this way
     *  because 6544 is intermodule-only.
     */

    de::CAndruavUnitMe &andruavMe = de::CAndruavUnitMe::getInstance();
    de::ANDRUAV_UNIT_INFO &unit_info = andruavMe.getUnitInfo();

    if (unit_info.is_gcs_blocked)
      break;

    const Json_de &cap_cmd = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];
    if (cap_cmd.is_object() && cap_cmd.value("r", false) == true)
    {
      de::comm::CCapabilityRegistry::getInstance().onGcsRequest(sender_party_id);
    }
  } break;
  }
}

void de::andruav_servers::CAndruavParser::parseRemoteExecuteCommand(
    const std::string &sender_party_id, const Json_de &jsonMessage) {
#ifdef DDEBUG_PARSER
  std::cout << __PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "
            << _LOG_CONSOLE_TEXT << "DEBUG: parseRemoteExecuteCommand "
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
  const Json_de &msg_cmd = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];

  // Permission is checked by the comm server (fn_checkMessagePermission)
  // before this function is called, so denied messages never reach here.

  if (!msg_cmd.contains("C"))
    return;

  int remote_execute_command = msg_cmd["C"];

  // Defense-in-depth: a view-mode sender (bit 29 AND no category/action bits)
  // may only send ID sub-commands via RemoteExecute.  fn_checkMessagePermission
  // already enforces this, but if a message somehow reaches here from a
  // view-mode sender, drop it.  A full-control account (0xffffffff) has
  // category bits set so it is NOT treated as view-mode.
  if (remote_execute_command != TYPE_AndruavMessage_ID)
  {
    uint32_t sender_perm = 0;
    if (validateField(jsonMessage, ANDRUAV_PROTOCOL_MESSAGE_PERMISSION,
                      Json_de::value_t::number_unsigned))
    {
      sender_perm = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_PERMISSION].get<int>();
    }
    if (((sender_perm & PERMISSION_ALLOW_VIEW_MODE) == PERMISSION_ALLOW_VIEW_MODE)
        && ((sender_perm & PERMISSION_CATEGORY_ACTION_MASK) == 0))
    {
      return;
    }
  }

  de::CAndruavUnit *unit = m_andruav_units.getUnitByName(sender_party_id);
  ANDRUAV_UNIT_INFO &unit_info = unit->getUnitInfo();

  if ((unit_info.is_new == true) &&
      (remote_execute_command != TYPE_AndruavMessage_ID)) {
    // the sender is a new unit so we ask for identification. ...

    de::andruav_servers::CAndruavFacade::getInstance().API_requestID(
        sender_party_id); // ask for identification in return.
    // !IF YOU ADD RETURN HERE THEN API_requestID will MAKE PING PONG

    /*
        !DONOT add return here unless system requires more security.

        You cannot receive messages except via Communication Server from units
       that are logged into the system so it should be secure. ?If you enable
       the return the following issues may happen: 1- GCS receives ID messages
       from the unit. 2- GCS send asking for mission & other info 3- unit will
       ignore these messages until it receives a MSG_ID from the WEB. 4-
       WebClient sending messages is stateless in general.
    */
    // return ;
  }

  switch (remote_execute_command) {
  case TYPE_AndruavMessage_ID: {
    de::andruav_servers::CAndruavFacade::getInstance().API_sendID(
        sender_party_id);
    // P2-12: a GCS (re)connecting asks for IDs - also push the v2
    // supervisor status so its panel populates while the engine is idle
    mission_supervisor::CSupervisor::getInstance().onGcsSeen();
  } break;

  case RemoteCommand_CLEAR_WAY_POINTS:

    if (unit_info.is_gcs_blocked)
      break;

    de::mission::CMissionManagerBase::getInstance().clearModuleMissionItems();
    break;

  case TYPE_AndruavMessage_CameraList: {
    de::andruav_servers::CAndruavFacade::getInstance().API_sendCameraList(
        true, sender_party_id);
  } break;

  case RemoteCommand_STREAMVIDEO: {
    if (!validateField(msg_cmd, "Act", Json_de::value_t::boolean)) {
      // bad message format
      return;
    }
    if (msg_cmd["Act"].get<bool>() == true) {
      de::andruav_servers::CAndruavFacade::getInstance().API_sendCameraList(
          true, sender_party_id);
    }
  } break;

  case RemoteCommand_TELEMETRYCTRL: {
    if (!validateField(msg_cmd, "Act", Json_de::value_t::number_unsigned)) {
      // bad message format
      return;
    }
    const int request_type = msg_cmd["Act"].get<int>();
    if (request_type != CONST_TELEMETRY_ADJUST_RATE)
      return;

    int streaming_level = -1;
    if (!validateField(msg_cmd, "LVL", Json_de::value_t::number_unsigned)) {
      // bad message format
      return;
    }
    streaming_level = msg_cmd["LVL"].get<int>();
    de::STATUS &status = de::STATUS::getInstance();
    status.streaming_level(streaming_level);
  } break;
  }
}