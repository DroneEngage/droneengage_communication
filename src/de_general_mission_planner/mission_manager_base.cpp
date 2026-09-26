
#include <plog/Log.h>
#include <chrono>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../global.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "mission_manager_base.hpp"
#include "../de_broker/de_modules_manager.hpp"
#include "../comm_server/andruav_parser.hpp"
#include "../comm_server/andruav_facade.hpp"
#include "../comm_server/andruav_comm_server_manager.hpp"
#include "./mission_file.hpp"

using namespace de::mission;

/**
 * @brief fresh nonce for a new Sync_EventFire occurrence:
 * "<ms-since-epoch>-<counter>".
 */
static std::string fn_makeEventNonce ()
{
    static uint64_t s_counter = 0;
    const uint64_t ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    return std::to_string(ms) + "-" + std::to_string(++s_counter);
}


void CMissionManagerBase::clearModuleMissionItems ()
{
    m_last_executed_mission_id = "";
    m_last_reached_mission_id = "";
    m_events_being_fired.clear();
    m_module_missions.clear();
    m_module_missions_by_de_events.clear();
    m_module_missions_on_reached.clear();
    m_event_scope.clear();
    m_applied_plan_hash.clear();
    m_applied_plan_items = 0;
    m_plan_report_pending = false;
    CMissionFile::getInstance().deleteMissionFile(CMissionFile::getInstance().getMissionFilePath());
}


/**
 * @brief Read plan file as JSON object and extract DE mission items from it.
 * You need to read DE-Mission and link them with Mavlink Mission Item if exists.
 * The plan is parsed into local maps first and only swapped into the live
 * state on full success, so a bad plan keeps the previous module plan.
 * The file is written after a successful parse; a write failure is reported
 * but does not discard the parsed plan.
 * @param plan Plan as JSON object.
 */
bool CMissionManagerBase::extractPlanModule (const Json_de& plan)
{
    std::map <std::string, std::vector<Json_de>> new_module_missions;
    std::map <std::string, std::vector<Json_de>> new_module_missions_by_de_events;
    std::map <std::string, std::vector<Json_de>> new_module_missions_on_reached;
    std::string new_event_scope;
    int new_items_count = 0;
    bool is_de_plan = false;

    try
    {
        if (std::string(plan["fileType"]).find("de_plan") != std::string::npos)
        {
            is_de_plan = true;
            if (plan.contains("de_mission"))
            {
                // there is a waypoint data
                const Json_de de_mission = plan["de_mission"];

                // optional event scope of this plan ("de_mission.event_scope")
                if (validateField(de_mission, "event_scope", Json_de::value_t::string))
                {
                    new_event_scope = de_mission["event_scope"].get<std::string>();
                }

                Json_de modules;
                if (validateField(de_mission, "modules",Json_de::value_t::array))
                {
                    const Json_de modules = de_mission["modules"];
                    
                    for (const auto& module_mission_item : modules) {
                        
                        ++new_items_count;
                        
                        #ifdef DDEBUG
                        std::cout << "module_mission_item:" << module_mission_item << std::endl; 
                        #endif
                        
                        // const operator[] on a missing key is undefined behaviour: validate first
                        if (validateField(module_mission_item, "c", Json_de::value_t::array) == false)
                        {
                            throw std::runtime_error("module item " + std::to_string(new_items_count) + ": expected 'c' array");
                        }
                        Json_de module_mission_item_commands = module_mission_item["c"];

                        std::string module_linked = "";
                        
                        
                        const bool ls_avail = validateField(module_mission_item, "ls", Json_de::value_t::string);
                        
                        if (ls_avail)
                        {
                            module_linked = module_mission_item["ls"];
                        }

                        for (auto& module_mission_item_single_command : module_mission_item_commands) {

                            // dispatch reads "mt" as int during flight: reject bad commands at upload
                            if ((module_mission_item_single_command.is_object() == false)
                                || (validateField(module_mission_item_single_command, ANDRUAV_PROTOCOL_MESSAGE_TYPE, Json_de::value_t::number_unsigned) == false
                                    && validateField(module_mission_item_single_command, ANDRUAV_PROTOCOL_MESSAGE_TYPE, Json_de::value_t::number_integer) == false))
                            {
                                throw std::runtime_error("module item " + std::to_string(new_items_count) + ": command without integer 'mt'");
                            }

                            /// module_mission_item_single_command[LINKED_TO_STEP] = module_linked;
                            module_mission_item_single_command[INTERMODULE_ROUTING_TYPE] = CMD_TYPE_INTERMODULE; 
                            // check if I am waiting for event.
                            if (validateField(module_mission_item,WAITING_EVENT,Json_de::value_t::string))
                            {
                                std::string de_event_id = module_mission_item[WAITING_EVENT].get<std::string>();
                                new_module_missions_by_de_events[de_event_id].push_back(module_mission_item_single_command);
                            }

                            if (validateField(module_mission_item, FIRE_EVENT, Json_de::value_t::string))
                            {
                                module_mission_item_single_command[FIRE_EVENT] = module_mission_item[FIRE_EVENT].get<std::string>();
                            }

                            #ifdef DDEBUG
                            std::cout << "module_mission_item_single_command:" << module_mission_item_single_command.dump() << std::endl; 
                            #endif

                            if (ls_avail)
                            {
                                // "tr": "reached" items fire on MISSION_ITEM_REACHED(ls)
                                // instead of at leg start (Mission_Item_Sequence s == ls).
                                const bool on_reached =
                                    validateField(module_mission_item, "tr", Json_de::value_t::string)
                                    && (module_mission_item["tr"].get<std::string>() == "reached");

                                if (on_reached)
                                {
                                    new_module_missions_on_reached[module_linked].push_back(module_mission_item_single_command);
                                }
                                else
                                {
                                    new_module_missions[module_linked].push_back(module_mission_item_single_command); 
                                }
                            }
                        }   
                    }
                }
            }
        }
        
    }
    catch(const std::exception& e)
    {
        // keep the previous module plan in memory
        PLOG(plog::error) << "extractPlanModule: " << e.what();
        std::cerr << "extractPlanModule: " << e.what() << '\n';
        de::andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(std::string(), 0, ERROR_3DR, NOTIFICATION_TYPE_ERROR, std::string("DE plan (modules) rejected: ") + e.what());
        return false;
    }

    if (is_de_plan == false)
    {
        // a non-DE plan replaces the mission: the previous module plan no longer applies
        clearModuleMissionItems();
        return false;
    }

    // parse succeeded: swap into live state (same reset as clearModuleMissionItems)
    m_last_executed_mission_id = "";
    m_last_reached_mission_id = "";
    m_events_being_fired.clear();
    m_module_missions = std::move(new_module_missions);
    m_module_missions_by_de_events = std::move(new_module_missions_by_de_events);
    m_module_missions_on_reached = std::move(new_module_missions_on_reached);
    m_event_scope = std::move(new_event_scope);

    // remember the applied plan_hash for the GCS consistency echo: uploads
    // report right away via takePendingPlanReport(); a boot reload reports on
    // the first server registration. No hash -> no report.
    m_applied_plan_items = new_items_count;
    m_applied_plan_hash = validateField(plan, "plan_hash", Json_de::value_t::string)
        ? plan["plan_hash"].get<std::string>() : "";
    m_plan_report_pending = (m_applied_plan_hash.empty() == false);

    #ifdef DDEBUG
    std::cout << "m_module_missions:" << m_module_missions.size() << "  m_module_missions_by_de_events:" << m_module_missions_by_de_events.size() << std::endl;
    #endif

    try
    {
        CMissionFile::getInstance().writeMissionFile(CMissionFile::getInstance().getMissionFilePath(), plan.dump());
    }
    catch(const std::exception& e)
    {
        // plan stays active in memory; only the persisted copy is missing
        PLOG(plog::error) << "extractPlanModule: could not write mission file: " << e.what();
        std::cerr << "extractPlanModule: could not write mission file: " << e.what() << '\n';
        de::andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(std::string(), 0, ERROR_3DR, NOTIFICATION_TYPE_ERROR, std::string("DE plan (modules) saved but could not persist mission file: ") + e.what());
    }

    return true;
}

/**
 * @brief shared dispatch loop for stored module commands: each command goes
 *  through the comm parser and is forwarded to local modules. When
 *  event_data is a non-empty object each dispatched command is a COPY with
 *  top-level "ed" = event_data ("ms" untouched, so existing parsers are
 *  unaffected); otherwise the command is dispatched unchanged.
 * 
 * @param cmds stored module commands
 * @param event_data optional Sync_EventFire "m" payload (default empty)
 */
void CMissionManagerBase::dispatchModuleCommands (const std::vector<Json_de>& cmds, const Json_de& event_data)
{
    const bool has_event_data = event_data.is_object() && (event_data.empty() == false);

    // execute each command by sending it to comm-parser and other modules.
    for (const auto& stored_cmd : cmds)
    {
        const Json_de cmd = has_event_data
            ? [&]() { Json_de copy = stored_cmd; copy[EVENT_DATA] = event_data; return copy; }()
            : stored_cmd;

        const int command_type = cmd[ANDRUAV_PROTOCOL_MESSAGE_TYPE].get<int>();
        
        
        const std::string sender = de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;
        
        
        #ifdef DEBUG
        std::cout << _LOG_CONSOLE_TEXT << "fireWaitingCommands:" << cmd.dump() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        #endif

        const std::string cmd_text = cmd.dump();

        
        // here we process the internal commands waiting for the fired event.
        // not the fired event itself.
        // the fired event is forwarded to module in the andruav_parser... not here.
        switch (command_type)
        {
            case TYPE_AndruavMessage_RemoteExecute:
            {
                de::andruav_servers::CAndruavParser::getInstance().parseRemoteExecuteCommand(sender, cmd);
            }
            break;

            default:
            {
                de::andruav_servers::CAndruavParser::getInstance().parseCommand(sender, command_type, cmd);
            }
            break;
        }
        
        // here we forward the internal commands waiting for the fired event.
        // not the fired event itself.
        // the fired event is forwarded to module in the andruav_parser... not here.
        de::comm::CUavosModulesManager::getInstance().processIncommingServerMessage(sender, command_type, cmd_text.c_str(), cmd_text.length(), std::string());
    }
}

void CMissionManagerBase::fireWaitingCommands (const std::string de_event_sid)
{
    fireWaitingCommands(de_event_sid, Json_de());
}

void CMissionManagerBase::fireWaitingCommands (const std::string de_event_sid, const Json_de& event_data)
{
    // get list of commands std::vector that are attached to this event if exists
    if (m_module_missions_by_de_events.find(de_event_sid) != m_module_missions_by_de_events.end()) 
    {
        const std::vector<Json_de> cmds = m_module_missions_by_de_events[de_event_sid];

        dispatchModuleCommands(cmds, event_data);

        // Fire ef (eventFire) events chained from executed commands.
        // This enables logical waypoints with ef to trigger other logical waypoints waiting on that event.
        std::set<std::string> events_to_fire;
        for (const auto& cmd : cmds)
        {
            if (validateField(cmd, FIRE_EVENT, Json_de::value_t::string))
            {
                events_to_fire.insert(cmd[FIRE_EVENT].get<std::string>());
            }
        }
        for (const auto& ef : events_to_fire)
        {
            if (m_events_being_fired.find(ef) == m_events_being_fired.end())
            {
                m_events_being_fired.insert(ef);

                // Broadcast to other units so they can trigger their own waiting logical waypoints.
                // "n" is a fresh nonce so receivers can drop duplicate deliveries;
                // "sc" carries the plan event scope when one is set.
                Json_de event_msg = {{"d", ef}, {"n", fn_makeEventNonce()}};
                if (m_event_scope.empty() == false)
                {
                    event_msg["sc"] = m_event_scope;
                }
                de::andruav_servers::CAndruavCommServerManager::getInstance().API_sendCMD(
                    std::string(ANDRUAV_PROTOCOL_SENDER_ALL_AGENTS), TYPE_AndruavMessage_Sync_EventFire, event_msg);

                // Also trigger local logical waypoints waiting on this event.
                fireWaitingCommands(ef);
                m_events_being_fired.erase(ef);
            }
        }
    }

    return ; 
}

/**
 * @brief E4/E5 hygiene for an incoming Sync_EventFire before
 *  fireWaitingCommands: drops duplicate deliveries (bounded FIFO of
 *  sender|d|n keys; events without "n" are always accepted) and events whose
 *  "sc" differs from this unit's plan scope (when both are non-empty).
 * 
 * @param cmd message "ms" object
 * @param sender ANDRUAV_PROTOCOL_SENDER value, "" if unknown
 * @return true when the event should be processed
 */
bool CMissionManagerBase::acceptExternalEvent (const Json_de& cmd, const std::string& sender)
{
    // scope filter: drop only when both sides carry a scope and they differ.
    // events without "sc" (e.g. from the GCS) are accepted by all.
    if ((m_event_scope.empty() == false)
        && validateField(cmd, "sc", Json_de::value_t::string)
        && (cmd["sc"].get<std::string>() != m_event_scope))
    {
        return false;
    }

    // nonce de-dup: drop a duplicated delivery of the same fire.
    if (validateField(cmd, "d", Json_de::value_t::string)
        && validateField(cmd, "n", Json_de::value_t::string))
    {
        const std::string key = sender + "|" + cmd["d"].get<std::string>() + "|" + cmd["n"].get<std::string>();
        if (m_received_event_keys.find(key) != m_received_event_keys.end())
        {
            return false; // duplicate delivery
        }
        m_received_event_keys.insert(key);
        m_received_event_keys_fifo.push_back(key);
        while (m_received_event_keys_fifo.size() > 64)
        {
            m_received_event_keys.erase(m_received_event_keys_fifo.front());
            m_received_event_keys_fifo.pop_front();
        }
    }

    return true;
}


/**
 * @brief called when de_mavlink reports a mission restart/rewind
 *  ("rs": true on TYPE_AndruavMessage_Mission_Item_Sequence).
 *  Resets the per-seq de-duplication so commands of a re-flown leg fire again.
 */
void CMissionManagerBase::onMavlinkMissionRestart()
{
    m_last_executed_mission_id = "";
    m_last_reached_mission_id = "";

    #ifdef DDEBUG
    std::cout << _LOG_CONSOLE_TEXT << "onMavlinkMissionRestart: seq de-dup reset" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
}


/**
 * @brief called when the LOCAL de_mavlink reports MISSION_ITEM_REACHED
 *  ("d_f_ms" Sync_EventFire with m.sequence on the intermodule bus).
 *  Dispatches module commands whose module item carries "tr": "reached"
 *  and ls == seq. De-duplicated by m_last_reached_mission_id: a repeat of
 *  the same seq is ignored; cleared on mission restart and plan upload.
 * 
 * @param mission_i reached FC mission item seq as string (ls key format)
 */
void CMissionManagerBase::onMavlinkMissionItemReached (const std::string mission_i)
{
    if (mission_i == m_last_reached_mission_id) return ;

    m_last_reached_mission_id = "";
    if (m_module_missions_on_reached.find(mission_i) != m_module_missions_on_reached.end())
    {
        m_last_reached_mission_id = mission_i;

        #ifdef DEBUG
        std::cout << _LOG_CONSOLE_TEXT << "onMavlinkMissionItemReached:" << mission_i << _NORMAL_CONSOLE_TEXT_ << std::endl;
        #endif

        dispatchModuleCommands(m_module_missions_on_reached[mission_i], Json_de());
    }

    return ;
}


void CMissionManagerBase::getCommandsAttachedToMavlinkMission(const std::string mission_i)
{
    
    if (mission_i == m_last_executed_mission_id) return ;
    
    m_last_executed_mission_id = ""; // reset so that if we are back to previous mission attached module missions will be re-triggered. 
    // get list of commands std::vector that are attached to this event if exists
    if (m_module_missions.find(mission_i) != m_module_missions.end()) 
    {
        m_last_executed_mission_id = mission_i;
        
        dispatchModuleCommands(m_module_missions[mission_i], Json_de());
    }

    return ; 
}





