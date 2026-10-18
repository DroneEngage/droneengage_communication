
#include <cstdlib>
#include <string>
#include <iostream>
#include <fstream>
#include <plog/Log.h> 
#include "plog/Initializers/RollingFileInitializer.h"


#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../de_common/helpers/util_rpi.hpp"

#include "../version.h"
#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_broker/de_modules_manager.hpp"
#include "../status.hpp"

#include "andruav_comm_server_manager.hpp"
#include "andruav_facade.hpp"

#include "../de_common/de_databus/de_module_health.hpp"

using namespace de::andruav_servers;


void CAndruavFacade::API_requestID (const std::string& target_party_id) const  
{
    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: API_requestID " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    Json_de jMsg = {{"C", TYPE_AndruavMessage_ID}};
    
    CAndruavCommServerManager::getInstance().API_sendCMD (target_party_id, TYPE_AndruavMessage_RemoteExecute, jMsg);
}


/**
 * @brief send @see TYPE_AndruavMessage_ID identification message.
 * 
 * @param target_party_id 
 */
void CAndruavFacade::API_sendID (const std::string& target_party_id) const 
{
    de::CAndruavUnitMe& andruavMe = de::CAndruavUnitMe::getInstance();
    de::ANDRUAV_UNIT_INFO&  unit_info = andruavMe.getUnitInfo();
   

    Json_de jMsg = 
    {   
        {"VT", unit_info.vehicle_type},                     // vehicle type
        {"GS", unit_info.is_gcs},                           // is gcs
        {"VR", unit_info.is_video_recording},               // is video recording
        {"B",  unit_info.is_gcs_blocked},                   // is gcs blocked
        {"FM", unit_info.flying_mode},                      // Flying mode
        {"GM", unit_info.gps_mode},                         // gps mode
        {"TP", unit_info.telemetry_protocol},               // m_telemetry_protocol
        {"C",  unit_info.manual_TX_blocked_mode},           // Remote Control RX Mode
        {"UD", unit_info.unit_name},                        // unit Name
        {"DS", unit_info.description},                      // unit Description
        {"p",  unit_info.permission},                       // permissions
        {"dv", version_string},                             // de version
        {"DE", unit_info.m_de_pilot_enabled},                 //DE Pilot Mode
        {"DO", unit_info.m_de_pilot_operation},               //DE Pilot Mode Operation
        {"m1", de::comm::CUavosModulesManager::getInstance().getModuleListAsJSON()},
        {"T", get_time_usec()}                              // This is a time sync so that any time difference sent by this module can be compared.    
    };
 
    if (unit_info.is_tracking_mode)
    {
        jMsg["b"] = unit_info.is_tracking_mode;
    }
    if (unit_info.use_fcb)
    {
        jMsg["FI"] = unit_info.use_fcb;
        jMsg["AP"] = unit_info.autopilot;
    }
    if (unit_info.is_flying)
    {
        jMsg["FL"] = unit_info.is_flying;   // is flying or sinking
    }
    if (unit_info.armed_status)
    {
        jMsg["AR"] = unit_info.armed_status;    // is armed - ready to arm
    }
    if (unit_info.is_shutdown)
    {
        jMsg["SD"] = unit_info.is_shutdown;    // is armed
    }
    if (unit_info.is_flashing)
    {
        jMsg["x"] = unit_info.is_flashing;    // is flashing
    }
    if (unit_info.is_whisling)
    {
        jMsg["y"] = unit_info.is_whisling;    // is whisling
    }
    
    if (unit_info.swarm_follower_formation != TASHKEEL_SERB_NO_SWARM) // NO Formation
    {
        jMsg["n"] = unit_info.swarm_follower_formation;    
    }

    if (unit_info.swarm_leader_formation != TASHKEEL_SERB_NO_SWARM) // NO Formation
    {
        jMsg["o"] = unit_info.swarm_leader_formation;    
    }

    if ((!unit_info.swarm_leader_I_am_following.empty()) && (!unit_info.swarm_leader_I_am_following.length()==0))
    {
        jMsg["q"] = unit_info.swarm_leader_I_am_following;    
    }
    
    if (unit_info.flying_last_start_time > 0)
    {
        jMsg["z"] = unit_info.flying_last_start_time;    
    }
    if (unit_info.flying_total_duration > 0)
    {
        jMsg["a"] = unit_info.flying_total_duration;    
    }
    
    
    #ifdef DEBUG
        std::cout << "API_sendID:" <<  jMsg.dump() << std::endl;
    #endif
    // !TODO Enhance logic here
    const std::string data = CAndruavCommServerManager::getInstance().API_sendCMDDummy(target_party_id, TYPE_AndruavMessage_ID, jMsg);
    de::comm::CUavosModulesManager::getInstance().processIncommingServerMessage(unit_info.party_id, TYPE_AndruavMessage_ID,  data.c_str(), data.length(), std::string());
    
    CAndruavCommServerManager::getInstance().API_sendCMD (target_party_id, TYPE_AndruavMessage_ID, jMsg);
}


void CAndruavFacade::API_sendCameraList(const bool reply, const std::string& target_party_id) const 
{
    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: API_requestID " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    de::comm::CUavosModulesManager& module_manager = de::comm::CUavosModulesManager::getInstance();
    
    Json_de camera_list = module_manager.getCameraList();

    const Json_de jMsg = 
    {
        {"R", reply},
        {"T", camera_list}
    };
        
    CAndruavCommServerManager::getInstance().API_sendCMD (target_party_id, TYPE_AndruavMessage_CameraList, jMsg);
}




void CAndruavFacade::API_sendErrorMessage (const std::string& target_party_id, const int& error_number, const int& info_type, const int& notification_type, const std::string& description) const 
{
    /*
        EN : error number  "not currently processed".
        IT : info type indicate what component is reporting the error.
        NT : sevirity and com,pliant with ardupilot.
        DS : description message.
    */
    Json_de message =
        {
            {"EN", error_number},
            {"IT", info_type},
            {"NT", notification_type},
            {"DS", description}
        };

    
    CAndruavCommServerManager::getInstance().API_sendCMD (target_party_id, TYPE_AndruavMessage_Error, message);

    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ << "sendErrorMessage " << _NORMAL_CONSOLE_TEXT_ << description << std::endl;
    
    PLOG(plog::info) << "API_sendErrorMessage: error_number:" << std::to_string(error_number) << " info_type:" << std::to_string(info_type) << " notification_type:" << std::to_string(notification_type) << " description:" << description; 
        
    return ;
}

/**
 * @brief TYPE_AndruavMessage_Error INFO report that a DE plan's module part
 *  was applied. Echoes plan_hash ("ph") with source "comm" ("pm") so the
 *  GCS can verify both modules applied the same plan.
 */
void CAndruavFacade::API_sendPlanApplied (const std::string& target_party_id, const std::string& plan_hash, const int& items_count) const 
{
    const std::string description = "DE plan modules applied (" + std::to_string(items_count) + " items)";

    Json_de message =
        {
            {"EN", 0},
            {"IT", ERROR_3DR},
            {"NT", NOTIFICATION_TYPE_INFO},
            {"DS", description},
            {"ph", plan_hash},
            {"pm", "comm"}
        };

    CAndruavCommServerManager::getInstance().API_sendCMD (target_party_id, TYPE_AndruavMessage_Error, message);

    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ << "sendPlanApplied " << _NORMAL_CONSOLE_TEXT_ << description << std::endl;
    
    PLOG(plog::info) << "API_sendPlanApplied: " << description << " hash:" << plan_hash; 
        
    return ;
}

void CAndruavFacade::API_loadTasksByScope(const ENUM_TASK_SCOPE scope, const int task_type) const
{
    
    PLOG(plog::info) << "LoadTasksByScope called"; 
    
    switch (scope)
    {
        case SCOPE_GLOBAL:
            API_loadTasksByScopeGlobal(task_type);
        break;
        case SCOPE_ACCOUNT:
            API_loadTasksByScopeAccount(task_type);
        break;
        case SCOPE_GROUP:
            API_loadTasksByScopeGroup(task_type);
        break;
        case SCOPE_PARTY_ID:
            API_loadTasksByScopePartyID(task_type);
        break;
    }
    return ;
}
    

void CAndruavFacade::API_loadTasksByScopeGlobal(const int task_type) const
{
    PLOG(plog::info) << "API_loadTasksByScopeGlobal called"; 
    
    API_loadTask(0,
        SPECIAL_NAME_ANY,
        SPECIAL_NAME_ANY,
        SPECIAL_NAME_ANY,
        std::string(),
        SPECIAL_NAME_VEHICLE_RECEIVERS,
        task_type,
        true
        );
}


void CAndruavFacade::API_loadTasksByScopeAccount(const int task_type) const
{
    
    PLOG(plog::info) << "API_loadTasksByScopeAccount called"; 
    
    API_loadTask(0,
        de::CAndruavUnitMe::getInstance().getUnitInfo().unit_name,
        SPECIAL_NAME_ANY,
        SPECIAL_NAME_ANY,
        std::string(),
        SPECIAL_NAME_VEHICLE_RECEIVERS,
        task_type,
        true
        );
}


void CAndruavFacade::API_loadTasksByScopeGroup(const int task_type) const
{
    PLOG(plog::info) << "API_loadTasksByScopeGroup called"; 
    
    API_loadTask(0,
        de::CAndruavUnitMe::getInstance().getUnitInfo().unit_name,
        SPECIAL_NAME_ANY,
        de::CAndruavUnitMe::getInstance().getUnitInfo().group_name,
        std::string(),
        SPECIAL_NAME_VEHICLE_RECEIVERS,
        task_type,
        true
        );
}


void CAndruavFacade::API_loadTasksByScopePartyID(const int task_type) const
{
    PLOG(plog::info) << "API_loadTasksByScopePartyID called"; 
    
    API_loadTask(0,
        de::CAndruavUnitMe::getInstance().getUnitInfo().unit_name,
        de::CAndruavUnitMe::getInstance().getUnitInfo().party_id,
        de::CAndruavUnitMe::getInstance().getUnitInfo().group_name,
        std::string(),
        SPECIAL_NAME_VEHICLE_RECEIVERS,
        task_type,
        true
        );
}


void CAndruavFacade::API_loadTask(const int larger_than_SID, const std::string& account_id, const std::string& party_sid, const std::string& group_name, const std::string& sender, const std::string& receiver, const int msg_type, bool is_permanent ) const
{

    PLOG(plog::info) << "API_loadTask called"; 
    
    Json_de message =
        {
            {"lts", larger_than_SID},
            {"ps", party_sid},
            {"ai", account_id},
            {"gn", group_name},
            {"s", sender},
            {"r", receiver},
            {"mt", msg_type},
            {"ip", is_permanent}
        };

    
    CAndruavCommServer::getInstance().API_sendSystemMessage (TYPE_AndruavSystem_LoadTasks, message);

    #ifdef DEBUG
    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ << "API_sendSystemMessage " << _NORMAL_CONSOLE_TEXT_ << message.dump() << std::endl;
    #endif
    
    return ;
}

// NOT USED .... ENABLE IT
void CAndruavFacade::API_sendPrepherals (const std::string& target_party_id) const 
{
    

    de::CAndruavUnitMe& andruavMe = de::CAndruavUnitMe::getInstance();
    de::ANDRUAV_UNIT_INFO&  unit_info = andruavMe.getUnitInfo();
   

    Json_de jMsg = {  };
 
    if (unit_info.is_tracking_mode)
    {
        jMsg["a"] = unit_info.is_tracking_mode;
    }
    if (unit_info.use_fcb)
    {
        jMsg["b"] = unit_info.use_fcb;
    }
    if (unit_info.is_flying)
    {
        jMsg["FL"] = unit_info.is_flying;   // is flying or sinking
    }
    if (unit_info.armed_status)
    {
        jMsg["AR"] = unit_info.armed_status;    // is armed
    }
    if (unit_info.is_shutdown)
    {
        jMsg["SD"] = unit_info.is_shutdown;    // is armed
    }
    if (unit_info.is_flashing)
    {
        jMsg["x"] = unit_info.is_flashing;    // is flashing
    }
    if (unit_info.is_whisling)
    {
        jMsg["y"] = unit_info.is_whisling;    // is whisling
    }
    if (unit_info.swarm_follower_formation != TASHKEEL_SERB_NO_SWARM) // NO Formation
    {
        jMsg["n"] = unit_info.swarm_follower_formation;    
    }

    if (unit_info.swarm_leader_formation != TASHKEEL_SERB_NO_SWARM) // NO Formation
    {
        jMsg["o"] = unit_info.swarm_leader_formation;    
    }

    if ((!unit_info.swarm_leader_I_am_following.empty()) && (!unit_info.swarm_leader_I_am_following.length()==0))
    {
        jMsg["q"] = unit_info.swarm_leader_I_am_following;    
    }
    
    CAndruavCommServerManager::getInstance().API_sendCMD (target_party_id, TYPE_AndruavMessage_Prepherials, jMsg);
}



void CAndruavFacade::API_sendCommunicationLineStatus(const std::string&  target_party_id, const bool on_off) const
{
    /*
        [ws]: bool
        [p2p]: bool
    */
    
    Json_de jMsg = {
        {
            "ws", on_off
        }
      };
 

    CAndruavCommServerManager::getInstance().API_sendCMD (target_party_id, TYPE_AndruavMessage_Communication_Line_Status, jMsg);
}



void CAndruavFacade::API_sendConfigTemplate(const std::string& target_party_id, const std::string& module_key, const Json_de& json_file_content_json, const bool reply)
{
   // Create JSON message
    Json_de jMsg = {
        {"a", CONFIG_STATUS_FETCH_CONFIG_TEMPLATE},
        {"b", json_file_content_json},
        {"k", module_key},
        {"R", reply}
    };

    // Send command
    CAndruavCommServerManager::getInstance().API_sendCMD (target_party_id, TYPE_AndruavMessage_CONFIG_STATUS, jMsg);

    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ << " -- Config Status " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    return ;
}


void CAndruavFacade::sendLocationInfo (const std::string& target_party_id) const
{
    /*
        la          : latitude   [degE7]
        ln          : longitude  [degE7]
        a           : absolute altitude
        r           : relative altitude
    */
    
    de::CAndruavUnitMe& andruavMe = de::CAndruavUnitMe::getInstance();
    ANDRUAV_UNIT_LOCATION& location_info = andruavMe.getUnitLocationInfo();
    ANDRUAV_UNIT_INFO& unit_info = andruavMe.getUnitInfo();
    
    // Only send location if this is a control unit and location is valid.
    // is_static: de_comm is itself the source (TASK-SU-03) — a unit with no
    // module reporting a position still reports its configured static
    // "location" even when it is not a control unit.
    if ((unit_info.vehicle_type != de::ANDRUAV_UNIT_TYPE::CONTROL_UNIT)
            && (!location_info.is_static)) return ;
    if (!location_info.is_valid) return ;

    Json_de message=
    {
        {"la", location_info.latitude * 1e-7},          // latitude   [degE7]
        {"ln", location_info.longitude * 1e-7},         // longitude  [degE7]
        {"a",  location_info.altitude==INT32_MIN?0:location_info.altitude * 0.001},         // absolute altitude in mm to meter
        {"r",  location_info.altitude_relative==INT32_MIN?0:location_info.altitude_relative * 0.001},         // relative altitude in mm to meter
        {"y", 0},                                       // yaw in cdeg
        {"3D",0},
        {"SC",0},
        {"p",0}
    };

    CAndruavCommServerManager::getInstance().API_sendCMD (target_party_id, TYPE_AndruavMessage_GPS, message);
}


void CAndruavFacade::sendMemoryStatus (const std::string& target_party_id)
{
    de::comm::CModuleHealthMonitor& monitor = de::comm::CModuleHealthMonitor::getInstance();
    const de::comm::MODULE_HEALTH_SAMPLE s = monitor.sample();
    if (!s.valid) return; // /proc/self/status not available

    Json_de jMsg = {
        {"a",  MODULE_HEALTH_ACTION_STATUS},
        {"k",  "comm"},
        {"rs", s.rss_mb},
        {"pk", s.peak_rss_mb},
        {"sw", s.vmswap_mb},
        {"th", s.threads},
        {"sl", s.slope_mb_h},
        {"tr", s.trend},
        {"hs", s.status},
        {"up", s.uptime_sec}
    };

    CAndruavCommServerManager::getInstance().API_sendCMD (target_party_id, TYPE_AndruavMessage_MODULE_HEALTH_STATUS, jMsg);
}


void CAndruavFacade::sendCpuBusyState (const std::string& target_party_id, const bool super_busy, const double usage_percent)
{
    /*
        EN : ERROR_SYSTEM_LOAD - unit system-load event.
        IT : NOTIFICATION_TYPE_TELEMETRY - reported by the comm/system channel.
        NT : WARNING on super busy, NOTICE on free.
        DS : human text with the measured usage %.
        MI : MESSAGE_ID_CPU_SUPER_BUSY / MESSAGE_ID_CPU_FREE (optional field,
             older GCS builds ignore it and still show DS).
    */
    const int usage_rounded = static_cast<int>(usage_percent + 0.5);
    const std::string description = super_busy
        ? ("CPU super busy " + std::to_string(usage_rounded) + "%")
        : ("CPU free " + std::to_string(usage_rounded) + "%");

    Json_de message =
        {
            {"EN", ERROR_SYSTEM_LOAD},
            {"IT", NOTIFICATION_TYPE_TELEMETRY},
            {"NT", super_busy ? NOTIFICATION_TYPE_WARNING : NOTIFICATION_TYPE_NOTICE},
            {"DS", description},
            {"MI", super_busy ? MESSAGE_ID_CPU_SUPER_BUSY : MESSAGE_ID_CPU_FREE}
        };

    CAndruavCommServerManager::getInstance().API_sendCMD (target_party_id, TYPE_AndruavMessage_Error, message);

    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ << "sendCpuBusyState " << _NORMAL_CONSOLE_TEXT_ << description << std::endl;

    PLOG(plog::info) << "sendCpuBusyState: " << description;

    return ;
}