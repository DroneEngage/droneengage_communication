
#include <plog/Log.h>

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


void CMissionManagerBase::clearModuleMissionItems ()
{
    m_last_executed_mission_id = "";
    m_events_being_fired.clear();
    m_module_missions.clear();
    m_module_missions_by_de_events.clear();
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
void CMissionManagerBase::extractPlanModule (const Json_de& plan)
{
    std::map <std::string, std::vector<Json_de>> new_module_missions;
    std::map <std::string, std::vector<Json_de>> new_module_missions_by_de_events;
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

                Json_de modules;
                if (validateField(de_mission, "modules",Json_de::value_t::array))
                {
                    const Json_de modules = de_mission["modules"];
                    
                    for (const auto& module_mission_item : modules) {
                        
                        #ifdef DDEBUG
                        std::cout << "module_mission_item:" << module_mission_item << std::endl; 
                        #endif
                        
                        Json_de module_mission_item_commands = module_mission_item["c"];
                        
                        std::string module_linked = "";
                        
                        
                        const bool ls_avail = validateField(module_mission_item, "ls", Json_de::value_t::string);
                        
                        if (ls_avail)
                        {
                            module_linked = module_mission_item["ls"];
                        }

                        for (auto& module_mission_item_single_command : module_mission_item_commands) {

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
                                new_module_missions[module_linked].push_back(module_mission_item_single_command); 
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
        return ;
    }

    if (is_de_plan == false)
    {
        // a non-DE plan replaces the mission: the previous module plan no longer applies
        clearModuleMissionItems();
        return ;
    }

    // parse succeeded: swap into live state (same reset as clearModuleMissionItems)
    m_last_executed_mission_id = "";
    m_events_being_fired.clear();
    m_module_missions = std::move(new_module_missions);
    m_module_missions_by_de_events = std::move(new_module_missions_by_de_events);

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

}

void CMissionManagerBase::fireWaitingCommands (const std::string de_event_sid)
{
    // get list of commands std::vector that are attached to this event if exists
    if (m_module_missions_by_de_events.find(de_event_sid) != m_module_missions_by_de_events.end()) 
    {
        std::vector<Json_de> cmds = m_module_missions_by_de_events[de_event_sid];
        
        // execute each command by sending it to comm-parser and other modules.
        for (const auto cmd : cmds)
        {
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
                Json_de event_msg = {{"d", ef}};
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

void CMissionManagerBase::fireWaitingCommands (const std::string de_event_sid, const Json_de& event_data)
{
    // Store the event data for potential use by mission commands
    // For now, delegate to the original method
    // Future enhancement: make event_data available to commands that need it
    fireWaitingCommands(de_event_sid);
}

/**
 * @brief called when de_mavlink reports a mission restart/rewind
 *  ("rs": true on TYPE_AndruavMessage_Mission_Item_Sequence).
 *  Resets the per-seq de-duplication so commands of a re-flown leg fire again.
 */
void CMissionManagerBase::onMavlinkMissionRestart()
{
    m_last_executed_mission_id = "";

    #ifdef DDEBUG
    std::cout << _LOG_CONSOLE_TEXT << "onMavlinkMissionRestart: seq de-dup reset" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
}


void CMissionManagerBase::getCommandsAttachedToMavlinkMission(const std::string mission_i)
{
    
    if (mission_i == m_last_executed_mission_id) return ;
    
    m_last_executed_mission_id = ""; // reset so that if we are back to previous mission attached module missions will be re-triggered. 
    // get list of commands std::vector that are attached to this event if exists
    if (m_module_missions.find(mission_i) != m_module_missions.end()) 
    {
        m_last_executed_mission_id = mission_i;
        std::vector<Json_de> cmds = m_module_missions[mission_i];
        
        // execute each command by sending it to comm-parser and other modules.
        for (const auto cmd : cmds)
        {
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

    return ; 
}





