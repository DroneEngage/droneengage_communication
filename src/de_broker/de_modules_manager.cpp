
#include <chrono>
#include <iostream>
#include <memory>
#include <algorithm>
#include <vector>

#include <exception>
#include <typeinfo>
#include <stdexcept>
#ifdef DE_ANDROID
#include <cxxabi.h>
#endif

#include <sys/socket.h> 
#include <arpa/inet.h> 
#include <netinet/in.h> 

#include <plog/Log.h> 
#include "plog/Initializers/RollingFileInitializer.h"

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../de_common/helpers/de_sim_gate.hpp"


#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_databus/cap_schema.hpp"
#include "./udpCommunicator.hpp"
#include "./unixDgramCommunicator.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_databus/localConfigFile.hpp"
#include "../comm_server/andruav_unit.hpp"
#include "../comm_server/andruav_comm_server_manager.hpp"
#include "../comm_server/andruav_facade.hpp"
#include "../comm_server/andruav_auth.hpp"
#include "../de_broker/de_modules_manager.hpp"
#include "../de_general_mission_planner/mission_manager_base.hpp"
#include "../de_mission_supervisor/sv_supervisor.hpp"
#include "../de_mission_supervisor/sv_action_bridge.hpp"
#include "../de_common/de_databus/sync_fire_events.hpp"
#include "andruav_message.hpp"
#include "de_capability_registry.hpp"
#include "de_module_advert.hpp"
#include "de_static_location_policy.hpp"
#include "../comm_server/andruav_permission_map.hpp"




static std::recursive_mutex g_i_mutex;
// leaf lock for m_modules_list inserts vs. the lock-free readers the
// Supervisor calls from its own thread (hasAliveModuleOfClass,
// aliveModuleIdsOfClass). Never held while calling out, so it cannot
// invert with g_i_mutex / the Supervisor lock (taking g_i_mutex there
// would: handleOnAndruavServerConnection holds g_i_mutex and enters the
// Supervisor, while the Supervisor holds its lock in missingCapabilities).
static std::mutex g_modules_list_mutex;
static std::mutex g_i_mutex_process;
static std::mutex g_i_mutex_process2;

// DE-0097: the "module has been restarted" GCS alert is sent at most once
// per module_id per MODULE_RESTART_ALERT_INTERVAL_US. Restarts inside the
// interval are counted and named in the next allowed alert, so a
// crash-looping module cannot flood the client.
#define MODULE_RESTART_ALERT_INTERVAL_US  60000000

typedef struct MODULE_RESTART_ALERT_THROTTLE_TAG
{
    uint64_t last_alert_sent_time = 0;  // monotonic usec; 0 = no alert sent yet
    unsigned suppressed_restart_count = 0;
} MODULE_RESTART_ALERT_THROTTLE;

static std::map<std::string, MODULE_RESTART_ALERT_THROTTLE> g_restart_alert_throttle;
// guards g_restart_alert_throttle: the UDP and Unix-socket registration
// handlers can run on different threads, so a parallel insert can race.
static std::mutex g_restart_alert_throttle_mutex;

/**
 * @brief Decides if the "module has been restarted" GCS alert may be sent.
 * @details Suppressed restarts are counted per module_id; on a send the
 * count is returned in @p suppressed_count so the alert text can name it.
 * @return true send the alert, false suppress it.
 */
static bool shouldSendRestartAlert (const std::string& module_id, const uint64_t& now, unsigned& suppressed_count)
{
    const std::lock_guard<std::mutex> throttle_lock(g_restart_alert_throttle_mutex);
    MODULE_RESTART_ALERT_THROTTLE& throttle = g_restart_alert_throttle[module_id];
    if ((throttle.last_alert_sent_time != 0)
        && ((now - throttle.last_alert_sent_time) < MODULE_RESTART_ALERT_INTERVAL_US))
    {
        ++throttle.suppressed_restart_count;
        return false;
    }

    suppressed_count = throttle.suppressed_restart_count;
    throttle.suppressed_restart_count = 0;
    throttle.last_alert_sent_time = now;
    return true;
}


/**
 * @brief DE-0016: wire/log name of a module bus transport - the value
 * reported as "tb" in the module-info (m1) payload and in journal lines.
 */
static const char * transportName (const TRANSPORT_TYPE& transport)
{
    return (transport == TRANSPORT_TYPE::UNIX_DGRAM) ? "unix" : "udp";
}


/**
 * @brief the configured static unit position: the merged "location"
 * (legacy alias "baselocation") parsed by the pure
 * de_static_location_policy unit - see StaticLocationCfg there.
 */


void de::comm::CUavosModulesManager::onReceive (const char * message, int len, struct sockaddr_in * sock)
{
    #ifdef DDEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "#####DEBUG:" << message << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    // Use std::make_unique to create the object and transfer ownership to a smart pointer.
    auto msgWithSocket = std::make_unique<MessageWithSocket>();
    
    // Use std::move to efficiently transfer the string data.
    msgWithSocket->message = std::string(message, len);
    msgWithSocket->transport = TRANSPORT_TYPE::UDP;
    msgWithSocket->socket_in = *sock; // Copy the socket information

    // Enqueue the unique_ptr. The buffer now owns the message.
    m_buffer.enqueue(std::move(msgWithSocket));

}


void de::comm::CUavosModulesManager::onReceive (const char * message, int len, struct sockaddr_un * sock)
{
    #ifdef DDEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "#####DEBUG:" << message << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    auto msgWithSocket = std::make_unique<MessageWithSocket>();

    msgWithSocket->message = std::string(message, len);
    msgWithSocket->transport = TRANSPORT_TYPE::UNIX_DGRAM;
    msgWithSocket->socket_un = *sock;

    m_buffer.enqueue(std::move(msgWithSocket));

}


bool de::comm::CUavosModulesManager::init (const std::string host, int listenningPort, int chunkSize, bool use_unix_socket, const std::string unix_socket_dir)
{
#ifdef DEBUG
    std::cout << _INFO_CONSOLE_TEXT << "CUavosModulesManager::init - use_unix_socket:" << use_unix_socket << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
    // Auto-detect mode: chunkSize <= 0 means s2s_udp_packet_size was not set
    // in config. The broker will pick per-destination chunk sizes in
    // forwardMessageToModule() based on each module's IP.
    // The communicators still need a valid base chunkSize for their init guard.
    if (chunkSize <= 0) {
        m_auto_chunk_size = true;
        chunkSize = DEFAULT_UDP_DATABUS_PACKET_SIZE;
        std::cout << _INFO_CONSOLE_TEXT << "Auto chunk size mode enabled (per-destination)" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    m_consumerThread = std::thread(&CUavosModulesManager::consumerThreadFunc, this);

    cUDPClient.init (host.c_str(), listenningPort, chunkSize);
    cUDPClient.start();

    // Start Unix socket listener if enabled
    if (use_unix_socket) {
#ifdef DEBUG
        std::cout << _INFO_CONSOLE_TEXT << "CUavosModulesManager::init - Initializing Unix socket" << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
        // Base dir resolution: the "unix_socket_dir" config key, then the
        // DE_UNIX_SOCKET_DIR env var, then /run/de_comm (root, secure) or
        // /tmp/de_comm (non-root fallback). An empty return means the
        // configured/env dir was rejected. See helpers::getUnixSocketBaseDir().
        std::string baseDir = getUnixSocketBaseDir(unix_socket_dir);
        std::string brokerSocketPath = baseDir.empty() ? "" : baseDir + "/de_comm_broker.sock";

        // AF_UNIX sun_path holds 108 bytes including the terminating NUL;
        // a longer broker path could never bind, so reject it here and
        // keep the module bus on UDP instead of failing silently.
        if (brokerSocketPath.empty())
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "CUavosModulesManager::init - unix socket dir rejected; module bus stays on UDP" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
        else if (brokerSocketPath.size() >= sizeof(((struct sockaddr_un*)0)->sun_path))
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "CUavosModulesManager::init - unix socket path exceeds sun_path ("
                      << sizeof(((struct sockaddr_un*)0)->sun_path) << " bytes): " << brokerSocketPath
                      << " - module bus stays on UDP" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
        else
        {
            cUnixClient.init(brokerSocketPath.c_str(), chunkSize);
            cUnixClient.start();
        }
    }

    // P3-02: wire the capability registry to the real transports
    CCapabilityRegistry& cap_registry = CCapabilityRegistry::getInstance();
    cap_registry.fn_sendRequest = [this](const std::string& module_id)
    {
        sendIntermoduleToModule(module_id, TYPE_AndruavMessage_MODULE_CAPABILITIES,
                                Json_de{{"r", true}});
    };
    cap_registry.fn_sendGcs = [](const std::string& target_party_id, const Json_de& ms)
    {
        de::andruav_servers::CAndruavCommServerManager::getInstance().API_sendCMD(
            target_party_id.empty() ? std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS)
                                    : target_party_id,
            TYPE_AndruavMessage_UNIT_CAPABILITIES, ms);
    };
    cap_registry.fn_warnGcs = [](const std::string& text)
    {
        andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(
            std::string(), 0, ERROR_TYPE_ERROR_MODULE, NOTIFICATION_TYPE_WARNING, text);
    };

    // TASK-SU-04: static "detect" projector - on an FC-less unit de_comm
    // projects 1078 itself; see updateStaticGeoProjection() for the
    // activation rule. All its outbound traffic rides the injected
    // callbacks onto the same paths module traffic takes.
    CStaticGeoProjector& geo_projector = CStaticGeoProjector::getInstance();
    geo_projector.fn_publish_state = [this](const std::string& ns, const Json_de& s)
    {
        // same handling a module's MODULE_STATE (6545) gets: the registry
        // accepts it only from the ns owner, the supervisor journals it.
        const Json_de ms = {{"ns", ns}, {"s", s}};
        CCapabilityRegistry::getInstance().onModuleState(m_module_id, ms);
        mission_supervisor::CSupervisor::getInstance().onModuleState(m_module_id, ms);
    };
    geo_projector.fn_fire_event = [this](const std::string& d, const Json_de& payload)
    {
        fireUnitEvent(d, payload);
    };
    geo_projector.fn_gimbal_state = []()
    {
        // a gimbal module's live angles arrive as its advertised state
        return CCapabilityRegistry::getInstance().stateOf("gimbal");
    };

    {
        de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
        const Json_de& jsonConfig = cConfigFile.GetConfigJSON();
        const Json_de geo_cfg =
            jsonConfig.contains("geo_projection") ? jsonConfig["geo_projection"]
                                                  : Json_de::object();
        geo_projector.init(geo_cfg);
    }

    return true;
}


void de::comm::CUavosModulesManager::uninit ()
{
    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: Stop Threads Killed" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    m_exit = true;
    cUDPClient.stop();
    cUnixClient.stop();

    // Create a new unique_ptr for the wake-up message.
    // The message itself doesn't need to be meaningful, just non-null.
    auto wakeUpMessage = std::make_unique<MessageWithSocket>();
    wakeUpMessage->message = "WAKE_UP";
    wakeUpMessage->transport = TRANSPORT_TYPE::UDP;
    wakeUpMessage->socket_in = sockaddr_in();

    // Enqueue the unique_ptr to wake up the consumer thread.
    m_buffer.enqueue(std::move(wakeUpMessage));

    // Wait for the consumer thread to finish.
    if (m_consumerThread.joinable()) {
        m_consumerThread.join();
    }
}

            
void de::comm::CUavosModulesManager::consumerThreadFunc() 
{
    while (!m_exit) {
        // Dequeue a unique_ptr. The ownership is transferred to msgWithSocket.
        std::unique_ptr<MessageWithSocket> msgWithSocket = m_buffer.dequeue();

        // Check if the received pointer is valid.
        if (!msgWithSocket) {
            continue;
        }

        try
        {
            // Access the members using the arrow operator.
            const std::size_t len = msgWithSocket->message.length();
            const char* c_str = msgWithSocket->message.c_str();

            // Route based on transport type
            if (msgWithSocket->transport == TRANSPORT_TYPE::UDP) {
                parseIntermoduleMessage(c_str, len, &msgWithSocket->socket_in);
            } else if (msgWithSocket->transport == TRANSPORT_TYPE::UNIX_DGRAM) {
                // For Unix socket, use the same parsing logic but with Unix address
                parseIntermoduleMessageUnix(c_str, len, &msgWithSocket->socket_un);
            }

            if (m_OnReceive!= nullptr) m_OnReceive(c_str, len);
        }
        catch(const std::exception& e)
        {
            // Do not let a single malformed/failed message kill the consumer thread.
            std::cerr << "consumerThreadFunc:" << e.what() << '\n';
        }
    }
}

void de::comm::CUavosModulesManager::defineModule (
                 std::string module_class,
                 std::string module_id,
                 std::string module_key,
                 std::string module_version,
                 std::string party_id,
                 std::string group_id
            ) 
{
    m_module_class = module_class;
    m_module_id = module_id;
    m_module_key = module_key;
    m_module_version = module_version;
    m_party_id = party_id;
    m_group_id = group_id;
    
    return ;
}

/**
 * @brief creates JSON message that identifies Module
 * @details generates JSON message that identifies module
 * 'a': module_id
 * 'b': module_class. fixed "comm"
 * 'c': module_messages. can be updated from config file.
 * 'd': module_features. empty as it is communicator. extra can be added.
 * 'e': module_key. uniqueley identifies this instance and can be set in config file.
 * 'f': ONLY SENT BY UAVOS_COMMUNICATOR which contains partyID & GroupID
 * 'z': resend request flag
 * @param reSend if true then module should reply with module JSONID
 * @return const Json 
 */
Json de::comm::CUavosModulesManager::createJSONID (const bool& reSend)
{
    try
    {
    
        
        Json jsonID;        
        
        jsonID[INTERMODULE_ROUTING_TYPE]        =  CMD_TYPE_INTERMODULE;
        jsonID[ANDRUAV_PROTOCOL_MESSAGE_TYPE]   =  TYPE_AndruavModule_ID;
        
        Json ms;
        
        ms[JSON_INTERMODULE_MODULE_ID]              = m_module_id;
        ms[JSON_INTERMODULE_MODULE_CLASS]           = m_module_class;
        ms[JSON_INTERMODULE_MODULE_MESSAGES_LIST]   = ""; // module_messages
        ms[JSON_INTERMODULE_MODULE_FEATURES]        = Json();
        ms[JSON_INTERMODULE_MODULE_KEY]             = m_module_key; 
        ms[JSON_INTERMODULE_PARTY_RECORD]           = 
                    {
                        {"sd", m_party_id},
                        {"gr", m_group_id}
                    };
        
        // this is NEW in communicator and could be ignored by current DroneEngage modules.
        ms[JSON_INTERMODULE_SOCKET_STATUS]          = andruav_servers::CAndruavCommServerManager::getInstance().getStatus();
        ms[JSON_INTERMODULE_RESEND]                 = reSend;

        ms[JSON_INTERMODULE_TIMESTAMP_INSTANCE]     = m_instance_time_stamp;
        jsonID[ANDRUAV_PROTOCOL_MESSAGE_CMD]        = ms;
        
        return jsonID;
    }
    catch (...)
    {
        //https://stackoverflow.com/questions/315948/c-catching-all-exceptions/24142104
        std::exception_ptr p = std::current_exception();
        const char * ex_type_name = "null";
#ifdef DE_ANDROID
        const std::type_info * ex_type_info = abi::__cxa_current_exception_type();
        if (p && ex_type_info)
            ex_type_name = ex_type_info->name();
#else
        if (p)
            ex_type_name = p.__cxa_exception_type()->name();
#endif
        std::clog << ex_type_name << std::endl;

        PLOG(plog::error) << ex_type_name ;

        return Json();
    }
}


/**
* @brief update DroneEngage vehicle feature based on module features.
* ex: "d" : [ "C", "V" ]
* @param module_features 
* 
* @return true if a feature has been updated
* @return false if features are the samme
*/
bool de::comm::CUavosModulesManager::updateUavosPermission (const Json& module_features)
{
    CAndruavUnitMe& andruav_unit_me = CAndruavUnitMe::getInstance();
    bool updated = false;
    //const int&  len = module_features.size();
    for (const auto feature : module_features)
    {
        const std::string& feature_item = feature.get<std::string>(); //module_features[i].get<std::string>();
        ANDRUAV_UNIT_INFO& andruav_unit_info = andruav_unit_me.getUnitInfo();
        if (feature_item.compare("T") ==0)
        {
            if (andruav_unit_info.permission[4]=='T') break;
            andruav_unit_info.permission[4] = 'T';
            updated = true;
        }
        else if (feature_item.compare("R") ==0)
        {
            if (andruav_unit_info.permission[6]=='R') break;
            andruav_unit_info.permission[6] = 'R';
            updated = true;
        }
        else if (feature_item.compare("V") ==0)
        {
            if (andruav_unit_info.permission[8]=='V') break;
            andruav_unit_info.permission[8] = 'V';
            updated = true;
        }
        else if (feature_item.compare("C") ==0)
        {
            if (andruav_unit_info.permission[10]=='C') break;
            andruav_unit_info.permission[10] = 'C';
            updated = true;
        }
        
    }

    return updated;
}



/**
* @details Camera module should send a complete list of camera devices.
* Any missing camera is one disappeared most likely the module restarted 
* and generated new camera device ids
* 
* @param module_id 
*/
void de::comm::CUavosModulesManager::cleanOrphanCameraEntries (const std::string& module_id, const uint64_t time_now)
{
    auto camera_module = m_camera_list.find(module_id);
    if (camera_module == m_camera_list.end()) {
        return; // Module not found, nothing to do
    }

    // Get the camera entry list for the module
    auto* camera_entry_list = camera_module->second.get();
    if (!camera_entry_list) {
        return; // Null pointer, nothing to do
    }

    // Collect orphaned entries and remove them
    for (auto it = camera_entry_list->begin(); it != camera_entry_list->end(); ) {
        const auto& camera_entry = it->second;
        if (camera_entry->module_last_access_time < time_now) {
            // Erase the orphaned entry and update the iterator
            it = camera_entry_list->erase(it);
        } else {
            ++it; // Move to the next entry
        }
    }
}


/**
* @brief Update camera list.
* Adding available camera devices exists in different camera modules.
* 
* @details Update camera list.
* Adding available camera devices exists in different camera modules.
* RX MSG: {
*    "ms" : {
*        "a" : "HorusEye1",
*        "b" : "camera",
*        "c" : [ 1005, 1041, 1021 ],
*        "d" : [ "C", "V" ],
*        "e" : "E289FEE7-FDAD-44EF-A257-C9A36DDD6BE7",
*        "m" : [
*            {
*                "active" : 0,
*                "id" : "G59d8d78965966a1a449b44b1",
*                "ln" : "Droidcam#0",
*                "p" : 2,
*                "r" : false,
*                "v" : true
*            },
*            {
*                "active" : 0,
*                "id" : "G207ac06d13bf7f2756f2fc51",
*                "ln" : "Dummy video device (0x0000)#1",
*                "p" : 2,
*                "r" : false,
*                "v" : true
*            },
*            {
*                "active" : 0,
*                "id" : "G69058c165ac352104cef76d9",
*                "ln" : "Dummy video device (0x0001)#2",
*                "p" : 2,
*                "r" : false,
*                "v" : true
*            },
*            {
*                "active" : 0,
*                "id" : "G65a44b9276d1e51e59658bc",
*                "ln" : "Dummy video device (0x0002)#3",
*                "p" : 2,
*                "r" : false,
*                "v" : true
*            }
*            ],
*        "z" : false
*        },
*    "message_type" : 9100,
*    "ty" : "uv"
* }
* @param msg_cmd 
*/
void de::comm::CUavosModulesManager::updateCameraList(const std::string& module_id, const Json& msg_cmd)
{

    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: updateCameraList " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    // Check if Module "Camera_ModuleName" is listed.
    auto camera_module = m_camera_list.find(module_id);
    if (camera_module == m_camera_list.end()) 
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_VIDEO << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        // Module Not found in camera list
        #ifdef DEBUG
            std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: updateCameraList // Module Not found in camera list" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        #endif

        auto pcamera_entries = std::make_unique<std::map<std::string, std::unique_ptr<MODULE_CAMERA_ENTRY>>>();
        m_camera_list.emplace(module_id, std::move(pcamera_entries));
    }

    // Retrieve list of camera entries of this module.
    camera_module = m_camera_list.find(module_id);

    auto& camera_entry_list = *camera_module->second;

    // List of camera devices in a camera module recieved by intermodule message.
    const uint64_t now_time = get_time_usec_monotonic();
    
    // Check if camera list is available
    if (msg_cmd.contains("m"))
    {

        const Json& camera_array = msg_cmd["m"];

        // iterate over camera devices in recieved json message.
        int camera_order = 0;
        for (const auto& jcamera_entry : camera_array)
        {
            const int entry_order = camera_order++;
            
            // camera device id
            const std::string& camera_entry_id = jcamera_entry["id"].get<std::string>();
            
            
            // Check if the camera entry already exists
            auto camera_entry_record = camera_entry_list.find(camera_entry_id);
            if (camera_entry_record == camera_entry_list.end()) 
            {
                // camera entry not listed in cameras list of submodule
                MODULE_CAMERA_ENTRY * camera_entry = new MODULE_CAMERA_ENTRY();
                camera_entry->module_id  = module_id;
                camera_entry->global_index = camera_entry_id;
                camera_entry->logical_name = jcamera_entry["ln"].get<std::string>();
                camera_entry->is_recording = jcamera_entry["r"].get<bool>();
                camera_entry->is_camera_avail = jcamera_entry["v"].get<bool>();
                camera_entry->is_camera_streaming = jcamera_entry["active"].get<int>();
                camera_entry->camera_type = jcamera_entry["p"].get<int>();
                camera_entry->camera_specification = jcamera_entry["s"].get<int>();
                camera_entry->actual_FPS = jcamera_entry.contains("a")?jcamera_entry["a"].get<int>():0;
                camera_entry->order = entry_order;
                
                camera_entry->module_last_access_time = now_time;
                camera_entry->updates = true;
                
                // Insert the new camera entry into the list
                camera_entry_list.emplace(camera_entry_id, std::move(camera_entry));
            
            }
            else
            {
                //camera listed
                
                MODULE_CAMERA_ENTRY * camera_entry = camera_entry_record->second.get();
                camera_entry->module_id  = module_id;
                camera_entry->global_index = camera_entry_id;
                camera_entry->logical_name = jcamera_entry["ln"].get<std::string>();
                camera_entry->is_recording = jcamera_entry["r"].get<bool>();
                camera_entry->is_camera_avail = jcamera_entry["v"].get<bool>();
                camera_entry->is_camera_streaming = jcamera_entry["active"].get<int>();
                camera_entry->camera_type = jcamera_entry["p"].get<int>();
                camera_entry->camera_specification = jcamera_entry["s"].get<int>();
                camera_entry->actual_FPS = jcamera_entry.contains("a")?jcamera_entry["a"].get<int>():0;
                camera_entry->order = entry_order;
                
                camera_entry->module_last_access_time = now_time;
                camera_entry->updates = true;

            }
        }
    }

    cleanOrphanCameraEntries(module_id, now_time);
}


Json de::comm::CUavosModulesManager::getCameraList() const
{
    Json camera_list = Json::array();

    // Iterate over each camera module
    for (const auto& [module_id, camera_entry_list_ptr] : m_camera_list) {
        // Check if the camera entry list is valid
        if (!camera_entry_list_ptr) {
            continue; // Skip invalid entries
        }

        // Emit cameras in the order the module reported them, NOT in map-key
        // order: the key is the camera's random per-boot GUID, so map order
        // differs from the module's own CameraList and the GCS (which
        // addresses tracks by position) ends up pointing at the wrong camera.
        std::vector<const MODULE_CAMERA_ENTRY*> ordered_entries;
        for (const auto& [entry_id, camera_entry_ptr] : *camera_entry_list_ptr) {
            if (camera_entry_ptr) ordered_entries.push_back(camera_entry_ptr.get());
        }
        std::stable_sort(ordered_entries.begin(), ordered_entries.end(),
            [](const MODULE_CAMERA_ENTRY* a, const MODULE_CAMERA_ENTRY* b) { return a->order < b->order; });

        // Iterate over each camera entry in the module
        for (const MODULE_CAMERA_ENTRY* camera_entry_ptr : ordered_entries) {

            // Create a JSON object for the camera entry
            Json json_camera_entry = {
                {"v", camera_entry_ptr->is_camera_avail},
                {"ln", camera_entry_ptr->logical_name},
                {"id", camera_entry_ptr->global_index},
                {"active", camera_entry_ptr->is_camera_streaming},
                {"a", camera_entry_ptr->actual_FPS},
                {"r", camera_entry_ptr->is_recording},
                {"p", camera_entry_ptr->camera_type},
                {"s", camera_entry_ptr->camera_specification}
            };

            // Add the JSON object to the list
            camera_list.push_back(std::move(json_camera_entry));
        }
    }

    return camera_list;

}


bool de::comm::CUavosModulesManager::updateModuleSubscribedMessages(const std::string& module_id, const Json& message_array)
{
    bool new_module = false;

    // Iterate over each message ID in the JSON array
    for (const auto& message : message_array) {
        // Get the message ID and ensure it's an integer
        const int message_id = message.get<int>();

        // Get the list of modules subscribed to this message
        std::vector<std::string>& module_list = m_module_messages[message_id];

        // Check if the module is already in the list
        if (std::find(module_list.begin(), module_list.end(), module_id) == module_list.end()) {
            // Add the module to the list
            module_list.push_back(module_id);
            new_module = true;
        }
    }

    return new_module;
}


/**
 * @brief  Communicate with @link andruav_servers::CAndruavAuthenticator @endlink to validate hardware status
 * 
 * @param module_item 
 */
void de::comm::CUavosModulesManager::checkLicenseStatus (MODULE_ITEM_TYPE * module_item)
{
    andruav_servers::CAndruavAuthenticator &auth = andruav_servers::CAndruavAuthenticator::getInstance();

    if (auth.isAuthenticationOK())
    {
        if (auth.doValidateHardware(module_item->hardware_serial, module_item->hardware_type))
        {
            std::cout << std::endl << _LOG_CONSOLE_BOLD_TEXT << "Module License " << _SUCCESS_CONSOLE_TEXT_ << "OK " <<  _INFO_CONSOLE_TEXT << module_item->module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
            PLOG(plog::info)<< "Module License OK: " << module_item->module_id ;

            module_item->licence_status = ENUM_LICENCE::LICENSE_VERIFIED_OK;
        }
        else
        {
            std::cout << std::endl << _LOG_CONSOLE_BOLD_TEXT << "Module License " << _ERROR_CONSOLE_BOLD_TEXT_ <<  "INVALID " << module_item->module_id<< _NORMAL_CONSOLE_TEXT_ << std::endl;
            PLOG(plog::error)<< "Module License Invalid: " << module_item->module_id ;

            module_item->licence_status = ENUM_LICENCE::LICENSE_VERIFIED_BAD;
            andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(std::string(), 0, ERROR_TYPE_ERROR_MODULE, NOTIFICATION_TYPE_ALERT, std::string("Module " + module_item->module_id + " is not allowed to run."));
        }
    }
    else
    {
        PLOG(plog::warning)<< "Module License " << module_item->module_id << " could not been verified";
        
        module_item->licence_status = ENUM_LICENCE::LICENSE_NOT_VERIFIED;
    }
}

/**
 * @brief Check if any module of a given class is still alive.
 * @details Used to determine if status flags should be set to false when a module dies.
 *          For example, with multiple camera modules, we only set is_camera_module_connected(false)
 *          if ALL camera modules are dead.
 * @param module_class The module class to check (e.g., MODULE_CLASS_VIDEO)
 * @param exclude_module_id Module ID to exclude from check (the one being marked dead)
 * @return true if at least one alive module of the class exists (excluding the specified one)
 */
bool de::comm::CUavosModulesManager::hasAliveModuleOfClass(const std::string& module_class, const std::string& exclude_module_id) const
{
    const std::lock_guard<std::mutex> list_lock(g_modules_list_mutex);
    for (const auto& [module_id, module_ptr] : m_modules_list)
    {
        if (module_id == exclude_module_id)
        {
            continue; // Skip the module being marked dead
        }
        
        if (module_ptr->module_class.find(module_class) == 0 && !module_ptr->is_dead)
        {
            return true; // Found another alive module of this class
        }
    }
    return false;
}

/**
* @brief ids of alive modules of a class (P3-03: supervisor legacy fallback).
*/
std::vector<std::string> de::comm::CUavosModulesManager::aliveModuleIdsOfClass(const std::string& module_class) const
{
    std::vector<std::string> ids;
    const std::lock_guard<std::mutex> list_lock(g_modules_list_mutex);
    for (const auto& [module_id, module_ptr] : m_modules_list)
    {
        if (module_ptr->module_class.find(module_class) == 0 && !module_ptr->is_dead)
        {
            ids.push_back(module_id);
        }
    }
    return ids;
}

/**
* @brief handle TYPE_AndruavModule_ID messages.
* Add/Update module definitions.
* @param msg_cmd 
* @param ssock 
* 
* @return true module has been added.
* @return false no new modules.
*/
/**
* @brief GL-0072: a second fcb (nav adapter) module on one unit means a
* stray or misbound module - refuse its registration so the first
* registrant keeps FC routing, and warn the operator.
*/
bool de::comm::CUavosModulesManager::refuseDuplicateNavAdapter (const std::string& module_id, const std::string& src, const uint64_t& now)
{
    const std::vector<std::string> fcb_ids = aliveModuleIdsOfClass(MODULE_CLASS_FCB);
    if (fcb_ids.empty()) return false;

    uint64_t &last_warned = m_dup_fcb_warned[module_id];
    if ((now - last_warned) > 30000000ULL)
    {
        last_warned = now;
        const std::string warn_text = std::string("duplicate nav adapter refused: ") + module_id
            + " from " + src + " - unit already has " + fcb_ids.front();
        PLOG(plog::warning) << warn_text;
        mission_supervisor::CSupervisor::getInstance().journalUnit(warn_text);
        andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(
            std::string(), 0, ERROR_TYPE_ERROR_MODULE,
            NOTIFICATION_TYPE_ALERT, warn_text);
    }
    return true;
}

/**
* @brief GL-0135: true when the advert carries the GL-0133 sim flag and
* this is a production build - a _sim binary on a real bench must not
* register. Always false in a sim build, so de_comm_sim accepts them.
*/
bool de::comm::CUavosModulesManager::shouldRefuseSimAdvert (const Json& msg_cmd) const
{
#if DE_SIM_BUILD
    (void)msg_cmd;
    return false;
#else
    return msg_cmd.contains(JSON_INTERMODULE_SIM)
        && msg_cmd[JSON_INTERMODULE_SIM].is_boolean()
        && msg_cmd[JSON_INTERMODULE_SIM].get<bool>();
#endif
}

/**
* @brief GL-0135: refuse a sim module on a production build - log,
* journal and warn the operator once for each module id, so repeat
* adverts cannot flood the GCS (the DE-0097 lesson).
*/
void de::comm::CUavosModulesManager::refuseSimModule (const std::string& module_id, const std::string& src)
{
    if (!m_sim_refused.insert(module_id).second) return;

    const std::string warn_text = std::string("sim module refused: ") + module_id
        + " from " + src + " - production de_comm does not accept sim builds";
    PLOG(plog::warning) << warn_text;
    mission_supervisor::CSupervisor::getInstance().journalUnit(warn_text);
    andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(
        std::string(), 0, ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_ALERT, warn_text);
}

bool de::comm::CUavosModulesManager::handleModuleRegistration (const Json& msg_cmd, const struct sockaddr_in* ssock, TRANSPORT_TYPE transport)
{

    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: handleModuleRegistration: " << msg_cmd.dump() << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);

    bool updated = false;

    const uint64_t &now = get_time_usec_monotonic();

    // DE-0203: a missing or mistyped identity field used to abort
    // de_comm (const operator[] assert / get<T>() throw) - drop the
    // advert instead of parsing it.
    if (!moduleAdvertWellFormed(msg_cmd))
    {
        PLOG(plog::warning) << "malformed module advert dropped: "
            << msg_cmd.dump().substr(0, 200);
        return updated;
    }

    // array of message IDs

    MODULE_ITEM_TYPE * module_item;
    const std::string& module_id = std::string(msg_cmd[JSON_INTERMODULE_MODULE_ID].get<std::string>());
    /**
    * @brief insert module in @param m_modules_list
    * this is the main list of modules.
    */

    const Json& message_array = msg_cmd[JSON_INTERMODULE_MODULE_MESSAGES_LIST];

    // GL-0135: a production de_comm refuses a sim module advert; check
    // every advert so a module cannot switch after registering.
    if (shouldRefuseSimAdvert(msg_cmd))
    {
        char src[96];
        snprintf(src, sizeof(src), "%s:%u",
                 inet_ntoa(ssock->sin_addr), ntohs(ssock->sin_port));
        refuseSimModule(module_id, src);
        return updated;
    }

    auto module_entry = m_modules_list.find(module_id);
    if (module_entry == m_modules_list.end())
    {
        // New Module not registered in m_modules_list

        module_item = new MODULE_ITEM_TYPE();
        module_item->module_key         = msg_cmd[JSON_INTERMODULE_MODULE_KEY].get<std::string>();
        module_item->module_id          = module_id;
        module_item->module_class       = msg_cmd[JSON_INTERMODULE_MODULE_CLASS].get<std::string>(); // fcb, video, ...etc.
        module_item->modules_features   = msg_cmd.value(JSON_INTERMODULE_MODULE_FEATURES, Json::array());
        module_item->transport          = transport;

        // GL-0072: a second nav adapter must not steal FC routing
        if (module_item->module_class == MODULE_CLASS_FCB)
        {
            char src[96];
            snprintf(src, sizeof(src), "%s:%u",
                     inet_ntoa(ssock->sin_addr), ntohs(ssock->sin_port));
            if (refuseDuplicateNavAdapter(module_id, src, now))
            {
                delete module_item;
                return updated;
            }
        }

        if (msg_cmd.contains(JSON_INTERMODULE_TIMESTAMP_INSTANCE)
            && msg_cmd[JSON_INTERMODULE_TIMESTAMP_INSTANCE].is_number())
        {
            module_item->time_stamp         = msg_cmd[JSON_INTERMODULE_TIMESTAMP_INSTANCE].get<std::time_t>();
        }
        // DE-0203: either hardware field missing or mistyped means "no
        // licence data" - a bad advert must not throw mid-registration
        if (validateField(msg_cmd, JSON_INTERMODULE_HARDWARE_ID, Json::value_t::string)
            && validateField(msg_cmd, JSON_INTERMODULE_HARDWARE_TYPE, Json::value_t::number_integer))
        {
            module_item->hardware_serial    = msg_cmd[JSON_INTERMODULE_HARDWARE_ID].get<std::string>();
            module_item->hardware_type      = msg_cmd[JSON_INTERMODULE_HARDWARE_TYPE].get<int>();

            checkLicenseStatus(module_item);
        }
        else
        {
            module_item->licence_status = ENUM_LICENCE::LICENSE_NO_DATA;
        }

        if (validateField(msg_cmd, JSON_INTERMODULE_VERSION, Json::value_t::string))
        {
            module_item->version = msg_cmd[JSON_INTERMODULE_VERSION].get<std::string>();
        }
        else
        {
            module_item->version = std::string("na");
        }

        struct sockaddr_in * module_address = new (struct sockaddr_in)();  
        memcpy(module_address, ssock, sizeof(struct sockaddr_in)); 
                
        module_item->m_module_address = std::unique_ptr<struct sockaddr_in>(module_address);
                
        {
            const std::lock_guard<std::mutex> list_lock(g_modules_list_mutex);
            m_modules_list.insert(std::make_pair(module_item->module_id, std::unique_ptr<MODULE_ITEM_TYPE>(module_item)));
        }
        
        // insert message callback ... Module cannot update messages ids during running.
        updated |= updateModuleSubscribedMessages(module_id, message_array);

        PLOG(plog::info)<<"Module Adding: " << module_item->module_id << " bus=" << transportName(module_item->transport) ; 
        
    }
    else
    {
        // Module exists - update transport and address (handles transport switching)
        module_item = module_entry->second.get();
        module_item->is_dead = false;
        if (module_item->transport != transport)
        {
            PLOG(plog::info)<<"Module " << module_item->module_id << " bus: " << transportName(module_item->transport) << " -> " << transportName(transport) ;
        }
        module_item->transport = transport;

        // Update UDP socket address
        if (!module_item->m_module_address) {
            module_item->m_module_address = std::make_unique<struct sockaddr_in>();
        }
        struct sockaddr_in *module_address = module_item->m_module_address.get();
        memcpy(module_address, ssock, sizeof(struct sockaddr_in)); 

        // Update Module Info

        if ((msg_cmd.contains(JSON_INTERMODULE_TIMESTAMP_INSTANCE)) && (module_item->time_stamp != msg_cmd[JSON_INTERMODULE_TIMESTAMP_INSTANCE].get<std::time_t>()))
        {
            // module restarted
            
            if (msg_cmd.contains(JSON_INTERMODULE_VERSION))
            {
                module_item->version = msg_cmd[JSON_INTERMODULE_VERSION].get<std::string>();;
            }
            else
            {
                module_item->version = std::string("na");
            }

            //MODULE HAS BEEN RESTARTED
            module_item->time_stamp = msg_cmd[JSON_INTERMODULE_TIMESTAMP_INSTANCE].get<std::time_t>();

            unsigned suppressed_restart_count = 0;
            if (shouldSendRestartAlert (module_item->module_id, now, suppressed_restart_count))
            {
                std::string alert_text = std::string("Module " + module_item->module_id + " has been restarted.");
                if (suppressed_restart_count > 0)
                {
                    alert_text += " (" + std::to_string(suppressed_restart_count) + " earlier restarts not shown.)";
                }
                andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(std::string(), 0, ERROR_TYPE_ERROR_MODULE, NOTIFICATION_TYPE_ALERT, alert_text);
            }
            else
            {
                PLOG(plog::info)<<"Restart alert suppressed for module: " << module_item->module_id ;
            }

            PLOG(plog::warning)<<"Module has been restarted: " << module_item->module_id ;
        }
        
        if (module_item->licence_status == ENUM_LICENCE::LICENSE_NOT_VERIFIED)
        {  // module has not been tested last time maybe because Auth was not ready
            checkLicenseStatus(module_item);
        }

        // A re-registering module may advertise a wider subscription list
        // than it carried at first registration (e.g. a module that
        // enables features at runtime). updateModuleSubscribedMessages is
        // additive only - a type once subscribed stays subscribed.
        updated |= updateModuleSubscribedMessages(module_id, message_array);
    }

    module_item->module_last_access_time = now;

            
    
    const std::string module_class = module_item->module_class; 
    if (module_class.find(MODULE_CLASS_VIDEO)==0)
    { //TODO: use anotehr message to update updateCameraList and use && (module_class.find(MODULE_CLASS_VIDEO)==0))
        // update camera list
        updateCameraList(module_id, msg_cmd);
        m_status.is_camera_module_connected (true);
    }
    else if ((!m_status.is_fcb_module_connected()) && (module_class.find(MODULE_CLASS_FCB)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_FCB << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        CAndruavUnitMe& andruav_unit_me = CAndruavUnitMe::getInstance();
        ANDRUAV_UNIT_INFO& andruav_unit_info = andruav_unit_me.getUnitInfo();
        andruav_unit_info.use_fcb = true;
        m_status.is_fcb_module_connected (true);
        m_fcb_ever_seen = true;   // TASK-SU-06 latch: only rises
    }
    else if ((!m_status.is_p2p_module_connected()) && (module_class.find(MODULE_CLASS_P2P)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_P2P << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_p2p_module_connected(true);
    }
    else if ((!m_status.is_sdr_module_connected()) && (module_class.find(MODULE_CLASS_SDR)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_SDR << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_sdr_module_connected(true);
    }
    else if ((!m_status.is_gpio_module_connected()) && (module_class.find(MODULE_CLASS_GPIO)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_GPIO << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_gpio_module_connected(true);
    }
    
    else if ((!m_status.is_tracking_module_connected()) && (module_class.find(MODULE_CLASS_TRACKING)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_TRACKING << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_tracking_module_connected(true);
    }
    
    else if ((!m_status.is_ai_identification_module_connected()) && (module_class.find(MODULE_CLASS_A_RECOGNITION)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_A_RECOGNITION << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_ai_identification_module_connected(true);
    }
    
    else if ((!m_status.is_sound_module_connected()) && (module_class.find(MODULE_CLASS_SOUND)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_SOUND << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_sound_module_connected(true);
    }

    updated |= updateUavosPermission(module_item->modules_features); 

    // reply with identification if required by module - or when the
    // module is new to THIS process (a de_comm restart empties the list
    // while the module still believes it is registered and sends
    // z:false; without our ID it never re-learns the party record and
    // never re-sends its nav-adapter hello)
    const bool module_is_new = (module_entry == m_modules_list.end());
    const bool module_asks_resend =
        (validateField(msg_cmd, JSON_INTERMODULE_RESEND, Json::value_t::boolean) &&
         msg_cmd[JSON_INTERMODULE_RESEND].get<bool>() == true);

    // DE-0145: a fresh fcb module process (resend=true until our first
    // reply) has no FC link yet - drop the last process's "FC telemetry"
    // so svDeCommSendsUnitGps lets a module-reported position (phone)
    // reach the GCS now, not ~10 s later at de_mavlink's first ID.
    if (module_asks_resend && (module_item->module_class.find(MODULE_CLASS_FCB)==0))
    {
        CAndruavUnitMe::getInstance().getUnitInfo().telemetry_protocol = TelemetryProtocol_No_Telemetry;
    }

    if (module_is_new || module_asks_resend)
    {
        const Json &msg = createJSONID(false);
        std::string msg_dump = msg.dump();
        forwardMessageToModule(msg_dump.c_str(), msg_dump.length() ,module_item);
    }

    // P3-02: the ID message may carry the advert hash "ch" - the registry
    // fetches the adverts over 6542 when it is new or changed
    CCapabilityRegistry::getInstance().onModuleId(
        module_item->module_id, msg_cmd, get_time_usec_monotonic() / 1000);

    // TASK-SU-04: an fcb module (de_mavlink) arriving withdraws de_comm's
    // static "detect" advert before the fetched advert can clash - never
    // two "detect" owners on a unit.
    updateStaticGeoProjection();

    return updated;
}

bool de::comm::CUavosModulesManager::handleModuleRegistration (const Json& msg_cmd, const struct sockaddr_un* ssock, TRANSPORT_TYPE transport)
{
    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: handleModuleRegistration (Unix): " << msg_cmd.dump() << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);

    bool updated = false;

    const uint64_t &now = get_time_usec_monotonic();

    // DE-0203: a missing or mistyped identity field used to abort
    // de_comm (const operator[] assert / get<T>() throw) - drop the
    // advert instead of parsing it.
    if (!moduleAdvertWellFormed(msg_cmd))
    {
        PLOG(plog::warning) << "malformed module advert dropped: "
            << msg_cmd.dump().substr(0, 200);
        return updated;
    }

    MODULE_ITEM_TYPE * module_item;
    const std::string& module_id = std::string(msg_cmd[JSON_INTERMODULE_MODULE_ID].get<std::string>());

    const Json& message_array = msg_cmd[JSON_INTERMODULE_MODULE_MESSAGES_LIST];

    // GL-0135: a production de_comm refuses a sim module advert; check
    // every advert so a module cannot switch after registering.
    if (shouldRefuseSimAdvert(msg_cmd))
    {
        const std::string src = std::string("unix:") + ssock->sun_path;
        refuseSimModule(module_id, src);
        return updated;
    }

    auto module_entry = m_modules_list.find(module_id);
    if (module_entry == m_modules_list.end())
    {
        // New Module not registered in m_modules_list

        module_item = new MODULE_ITEM_TYPE();
        module_item->module_key         = msg_cmd[JSON_INTERMODULE_MODULE_KEY].get<std::string>();
        module_item->module_id          = module_id;
        module_item->module_class       = msg_cmd[JSON_INTERMODULE_MODULE_CLASS].get<std::string>();
        module_item->modules_features   = msg_cmd.value(JSON_INTERMODULE_MODULE_FEATURES, Json::array());
        module_item->transport          = transport;

        // GL-0072: a second nav adapter must not steal FC routing
        if (module_item->module_class == MODULE_CLASS_FCB)
        {
            const std::string src = std::string("unix:") + ssock->sun_path;
            if (refuseDuplicateNavAdapter(module_id, src, now))
            {
                delete module_item;
                return updated;
            }
        }

        if (msg_cmd.contains(JSON_INTERMODULE_TIMESTAMP_INSTANCE)
            && msg_cmd[JSON_INTERMODULE_TIMESTAMP_INSTANCE].is_number())
        {
            module_item->time_stamp         = msg_cmd[JSON_INTERMODULE_TIMESTAMP_INSTANCE].get<std::time_t>();
        }
        // DE-0203: either hardware field missing or mistyped means "no
        // licence data" - a bad advert must not throw mid-registration
        if (validateField(msg_cmd, JSON_INTERMODULE_HARDWARE_ID, Json::value_t::string)
            && validateField(msg_cmd, JSON_INTERMODULE_HARDWARE_TYPE, Json::value_t::number_integer))
        {
            module_item->hardware_serial    = msg_cmd[JSON_INTERMODULE_HARDWARE_ID].get<std::string>();
            module_item->hardware_type      = msg_cmd[JSON_INTERMODULE_HARDWARE_TYPE].get<int>();

            checkLicenseStatus(module_item);
        }
        else
        {
            module_item->licence_status = ENUM_LICENCE::LICENSE_NO_DATA;
        }

        if (validateField(msg_cmd, JSON_INTERMODULE_VERSION, Json::value_t::string))
        {
            module_item->version = msg_cmd[JSON_INTERMODULE_VERSION].get<std::string>();
        }
        else
        {
            module_item->version = std::string("na");
        }

        struct sockaddr_un * module_address = new (struct sockaddr_un)();  
        memcpy(module_address, ssock, sizeof(struct sockaddr_un)); 
                
        module_item->m_module_unix_address = std::unique_ptr<struct sockaddr_un>(module_address);
                
        {
            const std::lock_guard<std::mutex> list_lock(g_modules_list_mutex);
            m_modules_list.insert(std::make_pair(module_item->module_id, std::unique_ptr<MODULE_ITEM_TYPE>(module_item)));
        }
        
        updated |= updateModuleSubscribedMessages(module_id, message_array);

        PLOG(plog::info)<<"Module Adding (Unix): " << module_item->module_id << " bus=" << transportName(module_item->transport) ; 
        
    }
    else
    {
        // Module exists - update transport and address (handles transport switching)
        module_item = module_entry->second.get();
        module_item->is_dead = false;
        if (module_item->transport != transport)
        {
            PLOG(plog::info)<<"Module " << module_item->module_id << " bus: " << transportName(module_item->transport) << " -> " << transportName(transport) ;
        }
        module_item->transport = transport;

        // Update Unix socket address
        if (!module_item->m_module_unix_address) {
            module_item->m_module_unix_address = std::make_unique<struct sockaddr_un>();
        }
        struct sockaddr_un *module_address = module_item->m_module_unix_address.get();
        memcpy(module_address, ssock, sizeof(struct sockaddr_un)); 

        if ((msg_cmd.contains(JSON_INTERMODULE_TIMESTAMP_INSTANCE)) && (module_item->time_stamp != msg_cmd[JSON_INTERMODULE_TIMESTAMP_INSTANCE].get<std::time_t>()))
        {
            if (msg_cmd.contains(JSON_INTERMODULE_VERSION))
            {
                module_item->version = msg_cmd[JSON_INTERMODULE_VERSION].get<std::string>();;
            }
            else
            {
                module_item->version = std::string("na");
            }

            module_item->time_stamp = msg_cmd[JSON_INTERMODULE_TIMESTAMP_INSTANCE].get<std::time_t>();

            unsigned suppressed_restart_count = 0;
            if (shouldSendRestartAlert (module_item->module_id, now, suppressed_restart_count))
            {
                std::string alert_text = std::string("Module " + module_item->module_id + " has been restarted.");
                if (suppressed_restart_count > 0)
                {
                    alert_text += " (" + std::to_string(suppressed_restart_count) + " earlier restarts not shown.)";
                }
                andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(std::string(), 0, ERROR_TYPE_ERROR_MODULE, NOTIFICATION_TYPE_ALERT, alert_text);
            }
            else
            {
                PLOG(plog::info)<<"Restart alert suppressed for module: " << module_item->module_id ;
            }

            PLOG(plog::warning)<<"Module has been restarted: " << module_item->module_id ;
        }
        
        if (module_item->licence_status == ENUM_LICENCE::LICENSE_NOT_VERIFIED)
        {
            checkLicenseStatus(module_item);
        }

        // A re-registering module may advertise a wider subscription list
        // than it carried at first registration (e.g. a module that
        // enables features at runtime). updateModuleSubscribedMessages is
        // additive only - a type once subscribed stays subscribed.
        updated |= updateModuleSubscribedMessages(module_id, message_array);
    }

    module_item->module_last_access_time = now;

    const std::string module_class = module_item->module_class; 
    if (module_class.find(MODULE_CLASS_VIDEO)==0)
    {
        updateCameraList(module_id, msg_cmd);
        m_status.is_camera_module_connected (true);
    }
    else if ((!m_status.is_fcb_module_connected()) && (module_class.find(MODULE_CLASS_FCB)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_FCB << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        CAndruavUnitMe& andruav_unit_me = CAndruavUnitMe::getInstance();
        ANDRUAV_UNIT_INFO& andruav_unit_info = andruav_unit_me.getUnitInfo();
        andruav_unit_info.use_fcb = true;
        m_status.is_fcb_module_connected (true);
        m_fcb_ever_seen = true;   // TASK-SU-06 latch: only rises
    }
    else if ((!m_status.is_p2p_module_connected()) && (module_class.find(MODULE_CLASS_P2P)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_P2P << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_p2p_module_connected(true);
    }
    else if ((!m_status.is_sdr_module_connected()) && (module_class.find(MODULE_CLASS_SDR)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_SDR << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_sdr_module_connected(true);
    }
    else if ((!m_status.is_gpio_module_connected()) && (module_class.find(MODULE_CLASS_GPIO)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_GPIO << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_gpio_module_connected(true);
    }
    
    else if ((!m_status.is_tracking_module_connected()) && (module_class.find(MODULE_CLASS_TRACKING)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_TRACKING << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_tracking_module_connected(true);
    }
    
    else if ((!m_status.is_ai_identification_module_connected()) && (module_class.find(MODULE_CLASS_A_RECOGNITION)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_A_RECOGNITION << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_ai_identification_module_connected(true);
    }
    
    else if ((!m_status.is_sound_module_connected()) && (module_class.find(MODULE_CLASS_SOUND)==0))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Found: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << MODULE_CLASS_SOUND << _INFO_CONSOLE_TEXT << "  id-" << module_id << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        m_status.is_sound_module_connected(true);
    }

    updated |= updateUavosPermission(module_item->modules_features);

    // reply with identification if required by module - or when the
    // module is new to THIS process (a de_comm restart empties the list
    // while the module still believes it is registered and sends
    // z:false; without our ID it never re-learns the party record and
    // never re-sends its nav-adapter hello)
    const bool module_is_new = (module_entry == m_modules_list.end());
    const bool module_asks_resend =
        (validateField(msg_cmd, JSON_INTERMODULE_RESEND, Json::value_t::boolean) &&
         msg_cmd[JSON_INTERMODULE_RESEND].get<bool>() == true);

    // DE-0145: a fresh fcb module process (resend=true until our first
    // reply) has no FC link yet - drop the last process's "FC telemetry"
    // so svDeCommSendsUnitGps lets a module-reported position (phone)
    // reach the GCS now, not ~10 s later at de_mavlink's first ID.
    if (module_asks_resend && (module_item->module_class.find(MODULE_CLASS_FCB)==0))
    {
        CAndruavUnitMe::getInstance().getUnitInfo().telemetry_protocol = TelemetryProtocol_No_Telemetry;
    }

    if (module_is_new || module_asks_resend)
    {
        const Json &msg = createJSONID(false);
        std::string msg_dump = msg.dump();
        forwardMessageToModule(msg_dump.c_str(), msg_dump.length() ,module_item);
    }

    // P3-02: the ID message may carry the advert hash "ch" - the registry
    // fetches the adverts over 6542 when it is new or changed
    CCapabilityRegistry::getInstance().onModuleId(
        module_item->module_id, msg_cmd, get_time_usec_monotonic() / 1000);

    // TASK-SU-04: an fcb module (de_mavlink) arriving withdraws de_comm's
    // static "detect" advert before the fetched advert can clash - never
    // two "detect" owners on a unit.
    updateStaticGeoProjection();

    return updated;
}

/**
 * @brief 
 * Process messages received from module via Unix socket and may forward to DroneEngage Communication server.
 * @details 
 * @param full_message 
 * @param full_message_length 
 * @param ssock sender module Unix socket address
 */
void de::comm::CUavosModulesManager::parseIntermoduleMessageUnix (const char * full_message, const std::size_t full_message_length, const struct sockaddr_un* ssock)
{
    if (m_exit) return ;

    Json jsonMessage;
    try
    {
        jsonMessage = Json::parse(full_message);
    }
    catch (...)
    {
        // corrupted message.
        #ifdef DEBUG
            std::cout<< _ERROR_CONSOLE_BOLD_TEXT_ << "CORRUPTED" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        #endif
        return ;
    }

    
    const std::size_t first_string_length = strlen (full_message);

    // IMPORTANT
    // criteria: end of string part (json) is not end of the whole received data.
    // -1 is used because there is always '/0' after the string.
    // so if message is binary then you need to remobe the last character from the message
    const bool is_binary =  !(first_string_length == full_message_length-1);
    std::size_t actual_useful_size = is_binary?full_message_length-1:full_message_length;
    
    #ifdef DEBUG
    #ifdef DEBUG_MSG        
        std::cout<< jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_TYPE] << std::endl;
    #endif
    #endif

    if ((!validateField(jsonMessage, INTERMODULE_ROUTING_TYPE, Json::value_t::string))
        || (!validateField(jsonMessage, ANDRUAV_PROTOCOL_MESSAGE_TYPE, Json::value_t::number_unsigned))
        || !jsonMessage.contains(ANDRUAV_PROTOCOL_MESSAGE_CMD)
        )
    {
        #ifdef DEBUG
            std::cout<< _ERROR_CONSOLE_BOLD_TEXT_ << "BAD MESSAGE FORMAT" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        #endif
        return ;
    }
    
    std::string target_id = std::string();
    std::string msg_routing_type = jsonMessage[INTERMODULE_ROUTING_TYPE].get<std::string>();
    
    const bool is_system = (msg_routing_type.find(CMD_COMM_SYSTEM) != std::string::npos);
    
    if ((msg_routing_type.find(CMD_COMM_GROUP) == std::string::npos)
        && (!is_system)
        && jsonMessage.contains(ANDRUAV_PROTOCOL_TARGET_ID)
        )
    {   //CMD_COMM_GROUP  does not exist and a single target id is mentioned.
        target_id =jsonMessage[ANDRUAV_PROTOCOL_TARGET_ID].get<std::string>();
    }

    // Intermodule Message
    const bool intermodule_msg = (jsonMessage[INTERMODULE_ROUTING_TYPE].get<std::string>().find(CMD_TYPE_INTERMODULE) != std::string::npos);

    const int message_type = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_TYPE].get<int>();
    const Json ms = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    std::string module_key = "";
    
    if (jsonMessage.contains(INTERMODULE_MODULE_KEY))
    {
        module_key = jsonMessage[INTERMODULE_MODULE_KEY];
    }
                        
    switch (message_type)
    {
        case TYPE_AndruavModule_ID:
        {
            const bool updated = handleModuleRegistration (ms, ssock);
            
            if (updated == true)
            {
                andruav_servers::CAndruavFacade::getInstance().API_sendID(target_id);
            }
            
        }
        break;

        case TYPE_AndruavMessage_Mission_Item_Sequence:
        {

            // events received from other modules.
            const Json cmd = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];


            if (validateField(cmd, "rs", Json_de::value_t::boolean) && (cmd["rs"] == true))
            {
                // mission restarted/rewound: reset seq de-duplication
                mission::CMissionManagerBase::getInstance().onMavlinkMissionRestart();
            }

            if (validateField(cmd, "s", Json_de::value_t::string))
            {
                // string droneengage event format.
                mission::CMissionManagerBase::getInstance().getCommandsAttachedToMavlinkMission(cmd["s"].get<std::string>());
            }
        }
        break;

        case TYPE_AndruavMessage_Sync_EventFire:
        {
            /**
             * @brief Logic:
             *  This message is sent from other modules.
             * GF-02: an event is always unit-local now - it never rides
             * the comm server to other units (the 1090 fleet bus is the
             * only inter-unit leg).
             *
             */


            // events received from other modules.
            const Json cmd = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];


            // acceptExternalEvent drops duplicates ("n") and out-of-scope ("sc") events.
            std::string sender;
            if (validateField(jsonMessage, ANDRUAV_PROTOCOL_SENDER, Json_de::value_t::string))
            {
                sender = jsonMessage[ANDRUAV_PROTOCOL_SENDER].get<std::string>();
            }
            // an untargeted module event ("uv" with no tg) is addressed
            // to the unit, not a module - a package-declared one may
            // republish to the fleet bus (P4A-04). A module-targeted
            // event stays unit-local.
            const bool event_accepted = dispatchDroneEvent(cmd, sender, !intermodule_msg || target_id.empty());

            if (event_accepted)
            {
                // GE-06: a locally accepted event is also forwarded to
                // the ONE module owning its namespace in the capability
                // registry - never back to the sender, never to remote
                // units. The original bytes keep "n", "ed", the sender
                // key and the permission field.
                const MODULE_ITEM_TYPE* sender_module = findModuleByAddress(ssock);
                forwardEventToNamespaceOwner (cmd["d"].get<std::string>(),
                    sender_module != nullptr ? sender_module->module_id : std::string(),
                    full_message, full_message_length,
                    (cmd.contains("ed") && cmd["ed"].is_object() &&
                     cmd["ed"].contains("cam") && cmd["ed"]["cam"].is_string())
                        ? cmd["ed"]["cam"].get<std::string>() : std::string());
            }
        }
        break;

        case TYPE_AndruavMessage_NAV_ADAPTER_STATUS:
        {
            // intermodule-only (P2-03/04): feed the mission supervisor and
            // forward to other subscribed modules; never relay to the
            // comm server.
            mission_supervisor::CSupervisor::getInstance().onNavStatus(ms);
            if (jsonMessage.contains(INTERMODULE_MODULE_KEY) != false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }
        }
        break;

        case TYPE_AndruavMessage_MODULE_CAPABILITIES:
        {
            // P3-02: advert push / fetch reply. Feed the capability
            // registry, then forward to subscribed modules like the nav
            // status above; never relayed to the comm server.
            const MODULE_ITEM_TYPE* sender = findModuleByAddress(ssock);
            if (sender != nullptr)
            {
                CCapabilityRegistry::getInstance().onModuleCaps(
                    sender->module_id, ms, get_time_usec_monotonic() / 1000);
            }
            if (jsonMessage.contains(INTERMODULE_MODULE_KEY) != false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }
        }
        break;

        case TYPE_AndruavMessage_CAPABILITY_RESULT:
        {
            // P3-03: invoke result - route to the mission supervisor,
            // forward to subscribed modules like the nav status above;
            // never relayed to the comm server.
            const MODULE_ITEM_TYPE* sender = findModuleByAddress(ssock);
            mission_supervisor::CSupervisor::getInstance().onCapabilityResult(
                sender ? sender->module_id : std::string(), ms);
            if (jsonMessage.contains(INTERMODULE_MODULE_KEY) != false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }
        }
        break;

        case TYPE_AndruavMessage_MODULE_STATE:
        {
            // P3-02: namespace state update; the registry accepts it only
            // from the owning module. P3-03: the supervisor journals state
            // changes of required namespaces.
            const MODULE_ITEM_TYPE* sender = findModuleByAddress(ssock);
            if (sender != nullptr)
            {
                CCapabilityRegistry::getInstance().onModuleState(sender->module_id, ms);
                mission_supervisor::CSupervisor::getInstance().onModuleState(sender->module_id, ms);
            }
            if (jsonMessage.contains(INTERMODULE_MODULE_KEY) != false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }
        }
        break;

        case TYPE_AndruavMessage_MODULE_CPU_STATUS:
        {
            // TASK-33 (GL-0040): a module's board CPU report feeds the
            // unit CPU aggregator keyed by the sender's module key (the
            // "k" the GCS uses). Intermodule only: never relayed to the
            // comm server, never forwarded to other modules; a
            // server-side copy is blocked by svIsIntermoduleOnlyMessageType.
            const MODULE_ITEM_TYPE* sender = findModuleByAddress(ssock);
            const std::string reporter = (sender != nullptr) ? sender->module_key
                                                             : module_key;
            if (!reporter.empty())
            {
                onModuleCpuReport(reporter, ms);
            }
        }
        break;

        case TYPE_AndruavModule_RemoteExecute:
        {   // this is an inter-module message.
            processModuleRemoteExecute(ms);
        }
        break;

        case TYPE_AndruavModule_Location_Info:
        {
            /*
              IMPORTANT
              This is an inter-module message to make communicator-module aware of vehicle location.
              This message can be sent from any module who owns any information about location and motion.
            */
            
            updateUnitLocationFromModule (ms);

            if (jsonMessage.contains(INTERMODULE_MODULE_KEY)!=false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }
        }
        break;

        case TYPE_AndruavMessage_ID:
        {
            /*
                This message is always internal message sent to communicator-module CM.
                CM updates fields of the original TYPE_AndruavMessage_ID and 
                forwards a complete copy to Andruav-Server.
            */
            CAndruavUnitMe& m_andruavMe = CAndruavUnitMe::getInstance();
            ANDRUAV_UNIT_INFO&  unit_info = m_andruavMe.getUnitInfo();
            
            unit_info.vehicle_type                  = ms["VT"].get<int>();
            unit_info.flying_mode                   = ms["FM"].get<int>();
            unit_info.gps_mode                      = ms["GM"].get<int>();
            unit_info.use_fcb                       = ms["FI"].get<bool>();
            unit_info.autopilot                     = ms["AP"].get<int>();
            unit_info.armed_status                  = ms["AR"].get<int>();
            unit_info.is_flying                     = ms["FL"].get<bool>();
            unit_info.telemetry_protocol            = ms["TP"].get<int>();
            unit_info.flying_last_start_time        = ms["z"].get<long long>();
            unit_info.flying_total_duration         = ms["a"].get<long long>();
            unit_info.is_tracking_mode              = ms["b"].get<bool>();
            unit_info.manual_TX_blocked_mode        = ms["C"].get<int>();
            unit_info.is_gcs_blocked                = ms["B"].get<bool>();
            unit_info.swarm_follower_formation      = ms["n"].get<int>();
            unit_info.swarm_leader_formation        = ms["o"].get<int>();
            unit_info.swarm_leader_I_am_following   = ms["q"].get<std::string>();
            if (ms.contains("DE"))
            {
            unit_info.m_de_pilot_enabled              = ms["DE"].get<bool>();
            unit_info.m_de_pilot_operation            = ms["DO"].get<int>();
            }

            andruav_servers::CAndruavFacade::getInstance().API_sendID(std::string());
        }
        break;

        case TYPE_AndruavMessage_IMG:
        { 
                
            /**
             * @brief The message could be internal or not.
             * if it is not internal then forward it directly to server.
             * if it is INTERNAL MESSAGE then communicator module should 
             * ADD LOCATION information to image if exists.
             *
             */
            if (!intermodule_msg)
            {
                de::andruav_servers::CAndruavCommServerManager::getInstance().sendMessageToCommunicationServer (full_message, actual_useful_size, is_system, is_binary, target_id, message_type, ms);
        
                break;
            }
            
            Json msg_cmd = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];
            
            de::andruav_servers::CAndruavCommServerManager::getInstance().sendMessageToCommunicationServer (full_message, full_message_length, is_system, is_binary, target_id, message_type, msg_cmd);
        }
        break;

        case TYPE_AndruavMessage_TrackingTarget_STATUS:
        {
            // TYPE_AndruavMessage_TargetTracking_STATUS is internal but also broadcast it.
            processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            de::andruav_servers::CAndruavCommServerManager::getInstance().sendMessageToCommunicationServer (full_message, actual_useful_size, is_system, is_binary, target_id, message_type, ms);
        }
        break;

        case TYPE_AndruavMessage_SWARM_MAVLINK:
        {
            // !BUG HERE WILL NOT WORK
            // forward SWARM_MAVLINK traffic to P2P by default.
            // if there is no connection then use Communication Server.
            //      Intermodule_msg is used here because p2p module may fail to forward the message 
            //      so it resends it with internal_flag=false
            de::STATUS &m_status = de::STATUS::getInstance();
            if ((intermodule_msg)&&(m_status.is_p2p_module_connected()))
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
                break;
            }
            else
            {
                // forward the messages normally through the server.
                de::andruav_servers::CAndruavCommServerManager::getInstance().sendMessageToCommunicationServer (full_message, full_message_length, is_system, is_binary, target_id, message_type, ms);

                // TODO: IMPORTANT: There is no gurantee that P2P is working fine.... so we need a confirmation from P2P
                // or P2P can resend SWARM_MAVLINK again and request forward to server directly.
            }
        }
        break;


        case TYPE_AndruavMessage_GEOFenceHit:
            // P2-10: the v2 supervisor's geofence handler counts DE fence
            // hits; routing is unchanged (default still forwards it)
            if (mission_supervisor::CSupervisor::getInstance().isV2())
                mission_supervisor::CSupervisor::getInstance().onGeofenceHit();
            [[fallthrough]];

        case TYPE_AndruavMessage_AI_Recognition_STATUS:
        case TYPE_AndruavMessage_AI_OBSERVATIONS:
        {
            // TASK-SU-04: while the static projector owns "detect" (no fcb
            // module), de_comm consumes the perception stream itself - the
            // AI status (1077) and the observation frames (6546). Routing
            // is unchanged: default still forwards to the subscribed
            // modules (de_tracker, de_mavlink, ...).
            CStaticGeoProjector& geo_projector = CStaticGeoProjector::getInstance();
            if (geo_projector.isActive())
            {
                if (message_type == TYPE_AndruavMessage_AI_OBSERVATIONS)
                    geo_projector.onObservations(ms);
                else
                    geo_projector.onAIStatus(ms);
            }
            [[fallthrough]];
        }

        default:
        {
            /**
             * @brief
             *      The default section uses the concept of [intermodule_msg] where messages are not forwarded to server
             *  if it is marked intermodule_msg=true as it should be processed by other modules only.
             *  if (intermodule_msg = false) then it will NOT be processed internally UNLESS it is catched before in previous "cases"
             *
             */


            if (jsonMessage.contains(INTERMODULE_MODULE_KEY)!=false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }

            // AN-0102: a routed single-target frame (tg naming a GCS
            // session or another unit) must ride upstream even when the
            // sending module stamped it intermodule - 'i' marks
            // module-to-module traffic, not "suppress a routed
            // message". Untargeted and self-addressed frames keep the
            // intermodule-only rule (no server round trip, no echo).
            if (!intermodule_msg
                || (!target_id.empty() && (target_id != m_party_id)))
            {
                de::andruav_servers::CAndruavCommServerManager::getInstance().sendMessageToCommunicationServer (full_message, actual_useful_size, is_system, is_binary, target_id, message_type, ms);
            }
            else
            {
                #ifdef DDEBUG_PARSER
                    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "ERROR:" << _TEXT_BOLD_HIGHTLITED_ << "Unhandeled internal event:" << std::to_string(message_type) <<  _NORMAL_CONSOLE_TEXT_ << std::endl;
                #endif

            }
        }
        break;
    }
}


/**
 * @brief 
 * Process messages received from module and may forward to DroneEngage Communication server.
 * @details 
 * @param full_message 
 * @param full_message_length 
 * @param ssock sender module ip & port
 */
void de::comm::CUavosModulesManager::parseIntermoduleMessage (const char * full_message, const std::size_t full_message_length, const struct sockaddr_in* ssock)
{
    if (m_exit) return ;

    Json jsonMessage;
    try
    {
        jsonMessage = Json::parse(full_message);
    }
    catch (...)
    {
        // corrupted message.
        #ifdef DEBUG
            std::cout<< _ERROR_CONSOLE_BOLD_TEXT_ << "CORRUPTED" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        #endif
        return ;
    }

    
    const std::size_t first_string_length = strlen (full_message);

    // IMPORTANT
    // criteria: end of string part (json) is not end of the whole received data.
    // -1 is used because there is always '/0' after the string.
    // so if message is binary then you need to remobe the last character from the message
    const bool is_binary =  !(first_string_length == full_message_length-1);
    std::size_t actual_useful_size = is_binary?full_message_length-1:full_message_length;
    
    #ifdef DEBUG
    #ifdef DEBUG_MSG        
        std::cout<< jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_TYPE] << std::endl;
    #endif
    #endif

    if ((!validateField(jsonMessage, INTERMODULE_ROUTING_TYPE, Json::value_t::string))
        || (!validateField(jsonMessage, ANDRUAV_PROTOCOL_MESSAGE_TYPE, Json::value_t::number_unsigned))
        || !jsonMessage.contains(ANDRUAV_PROTOCOL_MESSAGE_CMD)
        )
    {
        #ifdef DEBUG
            std::cout<< _ERROR_CONSOLE_BOLD_TEXT_ << "BAD MESSAGE FORMAT" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        #endif
        return ;
    }
    
    std::string target_id = std::string();
    std::string msg_routing_type = jsonMessage[INTERMODULE_ROUTING_TYPE].get<std::string>();
    
    const bool is_system = (msg_routing_type.find(CMD_COMM_SYSTEM) != std::string::npos);
    
    if ((msg_routing_type.find(CMD_COMM_GROUP) == std::string::npos)
        && (!is_system)
        && jsonMessage.contains(ANDRUAV_PROTOCOL_TARGET_ID)
        )
    {   //CMD_COMM_GROUP  does not exist and a single target id is mentioned.
        target_id =jsonMessage[ANDRUAV_PROTOCOL_TARGET_ID].get<std::string>();
    }

    // Intermodule Message
    const bool intermodule_msg = (jsonMessage[INTERMODULE_ROUTING_TYPE].get<std::string>().find(CMD_TYPE_INTERMODULE) != std::string::npos);

    const int message_type = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_TYPE].get<int>();
    const Json ms = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    /*
        The logic below is as follows:

        case .... MSG ....:
            regardless of the value of [intermodule_msg] of these messages, these messages are captured by 
            case statements and handled in a way predefined my communicator module.


        The default section uses the concept of [intermodule_msg] where messages are not forwarded to server
        if it is marked intermodule_msg=true as it should be processed by other modules ONLY.
        
        the other default section forwards the message normally to andruav communication server.
    */    
    std::string module_key = "";
    
    if (jsonMessage.contains(INTERMODULE_MODULE_KEY))
    {
        module_key = jsonMessage[INTERMODULE_MODULE_KEY];
    }
                        
    switch (message_type)
    {
        case TYPE_AndruavModule_ID:
        {
            const bool updated = handleModuleRegistration (ms, ssock);
            
            if (updated == true)
            {
                andruav_servers::CAndruavFacade::getInstance().API_sendID(target_id);
            }
            
        }
        break;

        case TYPE_AndruavMessage_Mission_Item_Sequence:
        {

            // events received from other modules.
            const Json cmd = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];


            if (validateField(cmd, "rs", Json_de::value_t::boolean) && (cmd["rs"] == true))
            {
                // mission restarted/rewound: reset seq de-duplication
                mission::CMissionManagerBase::getInstance().onMavlinkMissionRestart();
            }

            if (validateField(cmd, "s", Json_de::value_t::string))
            {
                // string droneengage event format.
                mission::CMissionManagerBase::getInstance().getCommandsAttachedToMavlinkMission(cmd["s"].get<std::string>());
            }
        }
        break;

        case TYPE_AndruavMessage_Sync_EventFire:
        {
            /**
             * @brief Logic:
             *  This message is sent from other modules.
             * GF-02: an event is always unit-local now - it never rides
             * the comm server to other units (the 1090 fleet bus is the
             * only inter-unit leg).
             *
             */


            // events received from other modules.
            const Json cmd = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];


            // acceptExternalEvent drops duplicates ("n") and out-of-scope ("sc") events.
            std::string sender;
            if (validateField(jsonMessage, ANDRUAV_PROTOCOL_SENDER, Json_de::value_t::string))
            {
                sender = jsonMessage[ANDRUAV_PROTOCOL_SENDER].get<std::string>();
            }
            // an untargeted module event ("uv" with no tg) is addressed
            // to the unit, not a module - a package-declared one may
            // republish to the fleet bus (P4A-04). A module-targeted
            // event stays unit-local.
            const bool event_accepted = dispatchDroneEvent(cmd, sender, !intermodule_msg || target_id.empty());

            if (event_accepted)
            {
                // GE-06: a locally accepted event is also forwarded to
                // the ONE module owning its namespace in the capability
                // registry - never back to the sender, never to remote
                // units. The original bytes keep "n", "ed", the sender
                // key and the permission field.
                const MODULE_ITEM_TYPE* sender_module = findModuleByAddress(ssock);
                forwardEventToNamespaceOwner (cmd["d"].get<std::string>(),
                    sender_module != nullptr ? sender_module->module_id : std::string(),
                    full_message, full_message_length,
                    (cmd.contains("ed") && cmd["ed"].is_object() &&
                     cmd["ed"].contains("cam") && cmd["ed"]["cam"].is_string())
                        ? cmd["ed"]["cam"].get<std::string>() : std::string());
            }
        }
        break;

        case TYPE_AndruavMessage_NAV_ADAPTER_STATUS:
        {
            // intermodule-only (P2-03/04): feed the mission supervisor and
            // forward to other subscribed modules; never relay to the
            // comm server.
            mission_supervisor::CSupervisor::getInstance().onNavStatus(ms);
            if (jsonMessage.contains(INTERMODULE_MODULE_KEY) != false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }
        }
        break;

        case TYPE_AndruavMessage_MODULE_CAPABILITIES:
        {
            // P3-02: advert push / fetch reply. Feed the capability
            // registry, then forward to subscribed modules like the nav
            // status above; never relayed to the comm server.
            const MODULE_ITEM_TYPE* sender = findModuleByAddress(ssock);
            if (sender != nullptr)
            {
                CCapabilityRegistry::getInstance().onModuleCaps(
                    sender->module_id, ms, get_time_usec_monotonic() / 1000);
            }
            if (jsonMessage.contains(INTERMODULE_MODULE_KEY) != false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }
        }
        break;

        case TYPE_AndruavMessage_CAPABILITY_RESULT:
        {
            // P3-03: invoke result - route to the mission supervisor,
            // forward to subscribed modules like the nav status above;
            // never relayed to the comm server.
            const MODULE_ITEM_TYPE* sender = findModuleByAddress(ssock);
            mission_supervisor::CSupervisor::getInstance().onCapabilityResult(
                sender ? sender->module_id : std::string(), ms);
            if (jsonMessage.contains(INTERMODULE_MODULE_KEY) != false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }
        }
        break;

        case TYPE_AndruavMessage_MODULE_STATE:
        {
            // P3-02: namespace state update; the registry accepts it only
            // from the owning module. P3-03: the supervisor journals state
            // changes of required namespaces.
            const MODULE_ITEM_TYPE* sender = findModuleByAddress(ssock);
            if (sender != nullptr)
            {
                CCapabilityRegistry::getInstance().onModuleState(sender->module_id, ms);
                mission_supervisor::CSupervisor::getInstance().onModuleState(sender->module_id, ms);
            }
            if (jsonMessage.contains(INTERMODULE_MODULE_KEY) != false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }
        }
        break;

        case TYPE_AndruavMessage_MODULE_CPU_STATUS:
        {
            // TASK-33 (GL-0040): a module's board CPU report feeds the
            // unit CPU aggregator keyed by the sender's module key (the
            // "k" the GCS uses). Intermodule only: never relayed to the
            // comm server, never forwarded to other modules; a
            // server-side copy is blocked by svIsIntermoduleOnlyMessageType.
            const MODULE_ITEM_TYPE* sender = findModuleByAddress(ssock);
            const std::string reporter = (sender != nullptr) ? sender->module_key
                                                             : module_key;
            if (!reporter.empty())
            {
                onModuleCpuReport(reporter, ms);
            }
        }
        break;

        case TYPE_AndruavModule_RemoteExecute:
        {   // this is an inter-module message.
            processModuleRemoteExecute(ms);
        }
        break;

        case TYPE_AndruavModule_Location_Info:
        {
            /*
              IMPORTANT
              This is an inter-module message to make communicator-module aware of vehicle location.
              This message can be sent from any module who owns any information about location and motion.
            */
            
            updateUnitLocationFromModule (ms);

            if (jsonMessage.contains(INTERMODULE_MODULE_KEY)!=false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }
        }
        break;

        case TYPE_AndruavMessage_ID:
        {
            /*
                This message is always internal message sent to communicator-module CM.
                CM updates fields of the original TYPE_AndruavMessage_ID and 
                forwards a complete copy to Andruav-Server.
            */
            CAndruavUnitMe& m_andruavMe = CAndruavUnitMe::getInstance();
            ANDRUAV_UNIT_INFO&  unit_info = m_andruavMe.getUnitInfo();
            
            unit_info.vehicle_type                  = ms["VT"].get<int>();
            unit_info.flying_mode                   = ms["FM"].get<int>();
            unit_info.gps_mode                      = ms["GM"].get<int>();
            unit_info.use_fcb                       = ms["FI"].get<bool>();
            unit_info.autopilot                     = ms["AP"].get<int>();
            unit_info.armed_status                  = ms["AR"].get<int>();
            unit_info.is_flying                     = ms["FL"].get<bool>();
            unit_info.telemetry_protocol            = ms["TP"].get<int>();
            unit_info.flying_last_start_time        = ms["z"].get<long long>();
            unit_info.flying_total_duration         = ms["a"].get<long long>();
            unit_info.is_tracking_mode              = ms["b"].get<bool>();
            unit_info.manual_TX_blocked_mode        = ms["C"].get<int>();
            unit_info.is_gcs_blocked                = ms["B"].get<bool>();
            unit_info.swarm_follower_formation      = ms["n"].get<int>();
            unit_info.swarm_leader_formation        = ms["o"].get<int>();
            unit_info.swarm_leader_I_am_following   = ms["q"].get<std::string>();
            if (ms.contains("DE"))
            {
            unit_info.m_de_pilot_enabled              = ms["DE"].get<bool>();
            unit_info.m_de_pilot_operation            = ms["DO"].get<int>();
            }

            andruav_servers::CAndruavFacade::getInstance().API_sendID(std::string());
        }
        break;

        case TYPE_AndruavMessage_IMG:
        { 
                
            /**
             * @brief The message could be internal or not.
             * if it is not internal then forward it directly to server.
             * if it is INTERNAL MESSAGE then communicator module should 
             * ADD LOCATION information to image if exists.
             *
             */
            if (!intermodule_msg)
            {
                de::andruav_servers::CAndruavCommServerManager::getInstance().sendMessageToCommunicationServer (full_message, actual_useful_size, is_system, is_binary, target_id, message_type, ms);
        
                break;
            }
            
            Json msg_cmd = jsonMessage[ANDRUAV_PROTOCOL_MESSAGE_CMD];
            
            de::andruav_servers::CAndruavCommServerManager::getInstance().sendMessageToCommunicationServer (full_message, full_message_length, is_system, is_binary, target_id, message_type, msg_cmd);
        }
        break;

        case TYPE_AndruavMessage_TrackingTarget_STATUS:
        {
            // TYPE_AndruavMessage_TargetTracking_STATUS is internal but also broadcast it.
            processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            de::andruav_servers::CAndruavCommServerManager::getInstance().sendMessageToCommunicationServer (full_message, actual_useful_size, is_system, is_binary, target_id, message_type, ms);
        }
        break;

        case TYPE_AndruavMessage_SWARM_MAVLINK:
        {
            // !BUG HERE WILL NOT WORK
            // forward SWARM_MAVLINK traffic to P2P by default.
            // if there is no connection then use Communication Server.
            //      Intermodule_msg is used here because p2p module may fail to forward the message 
            //      so it resends it with internal_flag=false
            de::STATUS &m_status = de::STATUS::getInstance();
            if ((intermodule_msg)&&(m_status.is_p2p_module_connected()))
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
                break;
            }
            else
            {
                // forward the messages normally through the server.
                de::andruav_servers::CAndruavCommServerManager::getInstance().sendMessageToCommunicationServer (full_message, full_message_length, is_system, is_binary, target_id, message_type, ms);

                // TODO: IMPORTANT: There is no gurantee that P2P is working fine.... so we need a confirmation from P2P
                // or P2P can resend SWARM_MAVLINK again and request forward to server directly.
            }
        }
        break;


        case TYPE_AndruavMessage_GEOFenceHit:
            // P2-10: the v2 supervisor's geofence handler counts DE fence
            // hits; routing is unchanged (default still forwards it)
            if (mission_supervisor::CSupervisor::getInstance().isV2())
                mission_supervisor::CSupervisor::getInstance().onGeofenceHit();
            [[fallthrough]];

        case TYPE_AndruavMessage_AI_Recognition_STATUS:
        case TYPE_AndruavMessage_AI_OBSERVATIONS:
        {
            // TASK-SU-04: while the static projector owns "detect" (no fcb
            // module), de_comm consumes the perception stream itself - the
            // AI status (1077) and the observation frames (6546). Routing
            // is unchanged: default still forwards to the subscribed
            // modules (de_tracker, de_mavlink, ...).
            CStaticGeoProjector& geo_projector = CStaticGeoProjector::getInstance();
            if (geo_projector.isActive())
            {
                if (message_type == TYPE_AndruavMessage_AI_OBSERVATIONS)
                    geo_projector.onObservations(ms);
                else
                    geo_projector.onAIStatus(ms);
            }
            [[fallthrough]];
        }

        default:
        {
            /**
             * @brief 
             *      The default section uses the concept of [intermodule_msg] where messages are not forwarded to server
             *  if it is marked intermodule_msg=true as it should be processed by other modules only.
             *  if (intermodule_msg = false) then it will NOT be processed internally UNLESS it is catched before in previous "cases"
             * 
             */
            

            if (jsonMessage.contains(INTERMODULE_MODULE_KEY)!=false) // backward compatibility
            {
                processIncommingServerMessage (target_id, message_type, full_message, actual_useful_size, module_key);
            }

            // AN-0102: a routed single-target frame (tg naming a GCS
            // session or another unit) must ride upstream even when the
            // sending module stamped it intermodule - 'i' marks
            // module-to-module traffic, not "suppress a routed
            // message". Untargeted and self-addressed frames keep the
            // intermodule-only rule (no server round trip, no echo).
            if (!intermodule_msg
                || (!target_id.empty() && (target_id != m_party_id)))
            {   
                de::andruav_servers::CAndruavCommServerManager::getInstance().sendMessageToCommunicationServer (full_message, actual_useful_size, is_system, is_binary, target_id, message_type, ms);
            }
            else
            {
                #ifdef DDEBUG_PARSER
                    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "ERROR:" << _TEXT_BOLD_HIGHTLITED_ << "Unhandeled internal event:" << std::to_string(message_type) <<  _NORMAL_CONSOLE_TEXT_ << std::endl;
                #endif

            }
        }
        break;
    }
    
}

/**
 * @brief process requests from module to comm module.
 * 
 * @param ms 
 */
void de::comm::CUavosModulesManager::processModuleRemoteExecute (const Json ms)
{
    if (!validateField(ms, "C", Json::value_t::number_unsigned)) return ;
    const int cmd = ms["C"].get<int>();
    
    switch (cmd)
    {
        case TYPE_AndruavSystem_LoadTasks:
        {
            andruav_servers::CAndruavFacade::getInstance().API_loadTasksByScope(andruav_servers::ENUM_TASK_SCOPE::SCOPE_GROUP, TYPE_AndruavMessage_ExternalGeoFence);
            andruav_servers::CAndruavFacade::getInstance().API_loadTasksByScope(andruav_servers::ENUM_TASK_SCOPE::SCOPE_GROUP, TYPE_AndruavMessage_UploadWayPoints);
        }
        break;
    }
   
}


/**
 * @brief Process messages comming from Communcation Server or other modules and forward it to subscribed modules.
 * 
 * @param sender_party_id  // not used
 * @param command_type 
 * @param jsonMessage 
 * @param sender_module_key when message is forwarded from another module then it is necessary not to send message back to the sender module. e.g. messages such as TYPE_AndruavMessage_RemoteExecute
 */
void de::comm::CUavosModulesManager::processIncommingServerMessage (const std::string& sender_party_id, const int& message_type, const char * message, const std::size_t datalength, const std::string& sender_module_key)
{
    const std::lock_guard<std::mutex> lock(g_i_mutex_process);
    #ifdef DEBUG
    #ifdef DEBUG_MSG        
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: processIncommingServerMessage " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    #endif

    // TASK-P2-04 / P3 (README E7): NAV_ADAPTER_ACTION/STATUS (6540/6541)
    // and the capability messages (6542-6545) are intermodule-only. A
    // server-sourced copy (no sender module key) must never reach a
    // subscribed module - a GCS cannot drive the nav adapter, invoke a
    // capability past the Supervisor, or inject status/adverts. The server
    // pre-gate (CSupervisor::shouldBlockServerMessage) blocks them first;
    // this is the module-bound second check on the same list.
    if (sender_module_key.empty()
        && de::mission_supervisor::svIsIntermoduleOnlyMessageType(message_type))
    {
        return;
    }

    // Defense-in-depth: a view-mode sender (bit 29 AND no category/action
    // bits) may only send ID messages.  fn_checkMessagePermission already
    // enforces this at the comm-server gate, but if a message somehow
    // reaches here from a view-mode sender, do not forward it to modules.
    // A full-control account (0xffffffff) has category bits set so it is
    // NOT treated as view-mode.
    if (message_type != TYPE_AndruavMessage_ID)
    {
        try
        {
            Json_de jMsg = Json_de::parse(message);
            const uint32_t sender_perm = fn_getSenderPermission(jMsg);
            if (((sender_perm & PERMISSION_ALLOW_VIEW_MODE) == PERMISSION_ALLOW_VIEW_MODE)
                && ((sender_perm & PERMISSION_CATEGORY_ACTION_MASK) == 0))
            {
                return;
            }
        }
        catch (...)
        {
            // Malformed JSON — let the existing flow handle it.
        }
    }

    // CA-0031: a module-sourced CAMERA_OVERLAY_ACTION whose ms.t is a
    // cam_id owned by exactly one camera module is forwarded to that
    // module only. Empty t, an unknown/ambiguous t, and GCS-originated
    // overlays (no sender module key) keep the legacy subscription
    // fan-out - de_camera still filters by t (CA-0021), so this is an
    // optimisation and a single place to see misrouting, never a
    // correctness dependency.
    std::string overlay_owner_module;
    if ((message_type == TYPE_AndruavMessage_CAMERA_OVERLAY_ACTION)
        && !sender_module_key.empty())
    {
        try
        {
            Json_de overlay_ms = Json_de::parse(message)[ANDRUAV_PROTOCOL_MESSAGE_CMD];
            if (overlay_ms.is_string())
            {
                overlay_ms = Json_de::parse(overlay_ms.get<std::string>(), nullptr, false);
            }
            if (overlay_ms.is_object() && overlay_ms.contains("t")
                && overlay_ms["t"].is_string())
            {
                const std::string overlay_target = overlay_ms["t"].get<std::string>();
                if (!overlay_target.empty())
                {
                    overlay_owner_module =
                        CCapabilityRegistry::getInstance().cameraOverlayRouteModule(
                            overlay_target, true);
                    if (overlay_owner_module.empty())
                    {
                        // target is not a uniquely owned cam_id - fan-out
                        // fallback; rate-limited debug so a misroute stays
                        // visible without spamming at overlay rates
                        static std::map<std::string, uint64_t> unrouted_target_count;
                        const uint64_t seen = ++unrouted_target_count[overlay_target];
                        if ((seen % 60) == 1)
                        {
                            PLOG(plog::debug) << "CAMERA_OVERLAY_ACTION t='"
                                << overlay_target << "' has no single cam_id owner"
                                << " (seen " << seen << "x) - fan-out";
                        }
                    }
                }
            }
        }
        catch (...)
        {
            // malformed message keeps fan-out
        }
    }

    std::vector<std::string> &v = m_module_messages[message_type];
    for(std::vector<std::string>::iterator it = v.begin(); it != v.end(); ++it) 
    {
        #ifdef DEBUG
        #ifdef DEBUG_MSG        
        std::cout << *it << std::endl;
        #endif
        #endif
        
        // overlay routed to a single cam_id owner (CA-0031)
        if (!overlay_owner_module.empty() && (*it != overlay_owner_module))
        {
            continue;
        }

        auto uavos_module = m_modules_list.find(*it);
        if (uavos_module == m_modules_list.end()) 
        {
            // no module is registered for this message.
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Module " << *it  << " for message " << message_type << " is not available" << _NORMAL_CONSOLE_TEXT_ << std::endl;
            
            continue;
        }
        else
        {
            
            MODULE_ITEM_TYPE * module_item = uavos_module->second.get();        
            if  (module_item->licence_status == LICENSE_VERIFIED_BAD)
            {
                andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(std::string(), 0, ERROR_TYPE_ERROR_MODULE, NOTIFICATION_TYPE_ALERT, std::string("Module " + module_item->module_id + " is not allowed to run."));
                continue; //skip this module.
            } else if ((module_item->is_dead == false) 
                  && ((sender_module_key.empty()) 
                    // Dont send message back to its sender module [INTERMODULE_MODULE_KEY]
                    || (module_item->module_key.find(sender_module_key)==std::string::npos))
                    )
            {
                // !BUG: if sender_module_key is empty message can be sent back to sender module.
                #ifdef DEBUG
                #ifdef DEBUG_MSG        
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Module " << *it  << " for message " << message_type << " is Available" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                #endif
                #endif 

                // clear to send
                forwardMessageToModule (message, datalength, module_item);
            }
        }
    }

    return ;
}


/**
* @brief The function is IMPORTANT it is used by DroneEngageCommunicator as a Main Module to forward messages
* to other modules.
* 
*/
void de::comm::CUavosModulesManager::forwardCommandsToModules(const int& message_type, const Json_de&  message)
{
    Json_de json_msg  = CAndruavMessage::getInstance().generateJSONMessage(CMD_COMM_INDIVIDUAL, std::string(""), std::string(""), message_type, message);
        
    std::string cmd = json_msg.dump();
    std::cout << "cmd:" << cmd.c_str() << " ::: len:" << cmd.length() << std::endl;

    de::comm::CUavosModulesManager::getInstance().processIncommingServerMessage(std::string(""), message_type, cmd.c_str(), cmd.length(), std::string(""));
}



/**
 * @brief forward a message from Communication Server inter-module to a module.
 * Normally this module is subscribed in this message id.
 * 
 * @param jsonMessage 
 * @param module_item 
 */
void de::comm::CUavosModulesManager::forwardMessageToModule ( const char * message, const std::size_t datalength, const MODULE_ITEM_TYPE * module_item)
{
    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);
    
    #ifdef DEBUG
    #ifdef DEBUG_MSG        
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: forwardMessageToModule: " << message << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    #endif
    
    // Send based on transport type
    if (module_item->transport == TRANSPORT_TYPE::UNIX_DGRAM) {
        // Unix DGRAM is always same-board (local) — no chunk size adjustment needed.
        struct sockaddr_un module_address = *module_item->m_module_unix_address.get();
        cUnixClient.SendMsg(message, datalength, &module_address);
    } else {
        struct sockaddr_in module_address = *module_item->m_module_address.get();
        // In auto mode, cap chunk size for remote (non-loopback) modules
        // to avoid IP fragmentation over standard Ethernet MTU.
        int chunkOverride = -1;
        if (m_auto_chunk_size) {
            char ipStr[INET_ADDRSTRLEN];
            inet_ntop(AF_INET, &module_address.sin_addr, ipStr, sizeof(ipStr));
            if (!isLocalhost(std::string(ipStr))) {
                chunkOverride = SAFE_REMOTE_UDP_PAYLOAD;
            }
        }
        cUDPClient.SendMsg(message, datalength, &module_address, chunkOverride);
    }

    return ;
}

/**
* @brief Check m_modules_list for dead modules that recieved no data.
* *Note: that restarted modules have the same ID not the same Key.... 
* * so restarted modules does overwrite old instances..
* 
* @return true found new dead modules.... already dead modules are not counted.
* @return false no dead modules.
*/
bool de::comm::CUavosModulesManager::handleDeadModules ()
{
    
    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);
    
    bool dead_found = false;

    const uint64_t now = get_time_usec_monotonic();
    
    MODULE_ITEM_LIST::iterator it;
    
    for (it = m_modules_list.begin(); it != m_modules_list.end(); it++)
    {
        MODULE_ITEM_TYPE * module_item = it->second.get();
        const uint64_t diff =  (now - module_item->module_last_access_time);

        if (diff > MODULE_TIME_OUT)
        {
            
            if (!module_item->is_dead)
            {
                //TODO Event Module Warning
                module_item->is_dead = true;
                dead_found = true;
                // P3-02: drop its capability registry entries + state
                CCapabilityRegistry::getInstance().onModuleRemoved(module_item->module_id);
                if (m_status.is_online())
                {
                    std::string log_msg = std::string("Module " + module_item->module_id + " is not responding.");
                    andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(std::string(), 0, ERROR_TYPE_ERROR_MODULE, NOTIFICATION_TYPE_EMERGENCY, log_msg);
                    PLOG(plog::error)<< log_msg ;
                }

                // Only set status to false if no other alive module of the same class exists
                if (module_item->module_class.find(MODULE_CLASS_FCB)==0)
                {
                    if (!hasAliveModuleOfClass(MODULE_CLASS_FCB, module_item->module_id))
                    {
                        CAndruavUnitMe& andruav_unit_me = CAndruavUnitMe::getInstance();
                        ANDRUAV_UNIT_INFO& andruav_unit_info = andruav_unit_me.getUnitInfo();
                        andruav_unit_info.use_fcb = false;
                        m_status.is_fcb_module_connected(false);
                        // DE-0145: no fcb module -> no FC telemetry owns the GPS report
                        andruav_unit_info.telemetry_protocol = TelemetryProtocol_No_Telemetry;
                    }
                }
                else if (module_item->module_class.find(MODULE_CLASS_VIDEO)==0)
                {
                    if (!hasAliveModuleOfClass(MODULE_CLASS_VIDEO, module_item->module_id))
                    {
                        m_status.is_camera_module_connected(false);
                    }
                }
                else if (module_item->module_class.find(MODULE_CLASS_P2P)==0)
                {
                    if (!hasAliveModuleOfClass(MODULE_CLASS_P2P, module_item->module_id))
                    {
                        m_status.is_p2p_module_connected(false);
                    }
                }
                else if (module_item->module_class.find(MODULE_CLASS_SDR)==0)
                {
                    if (!hasAliveModuleOfClass(MODULE_CLASS_SDR, module_item->module_id))
                    {
                        m_status.is_sdr_module_connected(false);
                    }
                }
                else if (module_item->module_class.find(MODULE_CLASS_SOUND)==0)
                {
                    if (!hasAliveModuleOfClass(MODULE_CLASS_SOUND, module_item->module_id))
                    {
                        m_status.is_sound_module_connected(false);
                    }
                }
            }
        }
        else
        {
            if (module_item->is_dead)
            {
                //This should not happen as is_dead = false is done when receiving any message from a module. 
                //because you dont want running consequence operation on a dead module.
                module_item->is_dead = false;
                if (m_status.is_online())
                {
                    std::string log_msg = std::string("Module " + module_item->module_id + " is back online.");
                    andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(std::string(), 0, ERROR_TYPE_ERROR_MODULE, NOTIFICATION_TYPE_NOTICE, log_msg);
                    PLOG(plog::warning) << log_msg ;
                }
            }
            
        }

    }
    
    return dead_found;
}

/**
 * @brief Called from @link CAndruavCommServer @endlink when connection status is updated.
 * @details all modules should be notified with status to take approbriate actions.
 * 
 * @param status 
 */
void de::comm::CUavosModulesManager::handleOnAndruavServerConnection (const int status)
{
    #ifdef DEBUG
    #ifdef DEBUG_MSG        
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: handleOnAndruavServerConnection " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    #endif

    if (m_exit) return ;
    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);
    
    // Fire sync events for comm line status changes.
    // SOCKET_STATUS_REGISTERED = online, SOCKET_STATUS_ERROR = offline due to error.
    std::string event_sid;
    if (status == SOCKET_STATUS_REGISTERED)
    {
        event_sid = DRONE_COMM_LINE_ONLINE;

        // P2-12: back online - re-announce the v2 supervisor state to GCSs
        mission_supervisor::CSupervisor::getInstance().onGcsSeen();

        // P3-02: push the capability registry snapshot to all GCS
        CCapabilityRegistry::getInstance().onServerConnected();

        // a plan reloaded from de_plan.json at boot could not be reported
        // while offline: echo its plan_hash on the first registration so the
        // GCS can detect it differs from the plan it last uploaded.
        std::string plan_hash;
        int items_count = 0;
        if (mission::CMissionManagerBase::getInstance().takePendingPlanReport(plan_hash, items_count) == true)
        {
            de::andruav_servers::CAndruavFacade::getInstance().API_sendPlanApplied(
                std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), plan_hash, items_count);
        }
    }
    else if (status == SOCKET_STATUS_ERROR)
    {
        event_sid = DRONE_COMM_LINE_OFFLINE_ERROR;
    }

    if (!event_sid.empty())
    {
        // GF-02: comm-line events stay on the unit - another unit's
        // online/offline is no longer an event here
        if (mission_supervisor::CSupervisor::getInstance().isV2())
        {
            // v2 engine owns events while a package is loaded (P2-05).
            mission_supervisor::CSupervisor::getInstance().onExternalEvent(
                event_sid, Json_de::object(), "self");
        }
        else
        {
            mission::CMissionManagerBase::getInstance().fireWaitingCommands(event_sid);
        }
    }
    
    MODULE_ITEM_LIST::iterator it;
    const Json &msg = createJSONID(false);
    std::string msg_dump = msg.dump();    
    
    
    for (it = m_modules_list.begin(); it != m_modules_list.end(); it++)
    {
        MODULE_ITEM_TYPE * module_item = it->second.get();

        forwardMessageToModule(msg_dump.c_str(), msg_dump.length(),module_item);
    }
}


Json de::comm::CUavosModulesManager::getModuleListAsJSON ()
{
    Json modules = Json::array();
    
    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);
    
    MODULE_ITEM_LIST::iterator it;
    
    
    for (it = m_modules_list.begin(); it != m_modules_list.end(); it++)
    {
        MODULE_ITEM_TYPE * module_item = it->second.get();

        Json json_module_entry =
        {
            // check uavos_camera_plugin
            {"v", module_item->version},
            {"i", module_item->module_id},
            {"c", module_item->module_class},
            {"t", module_item->time_stamp},
            {"d", module_item->is_dead},
            {"k", module_item->module_key}
        };
        // DE-0016: bus transport (udp|unix) for the module info card;
        // live modules only - the field is cleared while a module is dead.
        if (!module_item->is_dead)
        {
            json_module_entry["tb"] = transportName(module_item->transport);
        }
        modules.push_back(json_module_entry);
    }

    return modules;
}

/**
 * @brief send an intermodule message to ONE module by id (P3-02).
 * The envelope is ty:"uv" + our key so receiving modules treat it as
 * intermodule traffic (same shape the Phase-2 nav adapter uses).
 */
bool de::comm::CUavosModulesManager::sendIntermoduleToModule (const std::string& module_id, const int message_type, const Json_de& ms)
{
    // TASK-SU-04: a namespace owned by de_comm itself (the static "detect"
    // projector while no fcb module exists) runs in-process - the invoke
    // is handled locally and the 6544-shaped result is fed straight back
    // to the supervisor. Runs before the lock: the result path re-enters
    // the supervisor on this thread.
    if ((message_type == TYPE_AndruavMessage_CAPABILITY_INVOKE)
        && (module_id == m_module_id))
    {
        const Json_de result =
            CStaticGeoProjector::getInstance().onLocalInvoke(ms);
        mission_supervisor::CSupervisor::getInstance().onCapabilityResult(
            m_module_id, result);
        return true;
    }

    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);

    auto it = m_modules_list.find(module_id);
    if (it == m_modules_list.end() || it->second->is_dead)
    {
        return false;
    }

    Json_de json_msg = {
        {INTERMODULE_MODULE_KEY, std::string("de_comm")},
        {INTERMODULE_ROUTING_TYPE, CMD_TYPE_INTERMODULE},
        {ANDRUAV_PROTOCOL_MESSAGE_TYPE, message_type},
        {ANDRUAV_PROTOCOL_MESSAGE_CMD, ms}
    };
    const std::string text = json_msg.dump();
    forwardMessageToModule(text.c_str(), text.length(), it->second.get());
    return true;
}


/**
 * @brief GE-06: the namespace owner of @p d that may receive a locally
 * accepted event ("" = none). The owner must exist in the capability
 * registry, be alive and licensed, be subscribed to Sync_EventFire and
 * not be the sender; a de_comm-owned namespace (the static "detect"
 * projector) is not a module and never matches.
 */
std::string de::comm::CUavosModulesManager::eventForwardTarget (const std::string& d, const std::string& sender_module_id,
                                                                const std::string& cam)
{
    // caller holds g_i_mutex (or races a registration harmlessly)
    return mission_supervisor::bus::evLocalForwardTarget(
        d, sender_module_id,
        [cam](const std::string& ns)
        {
            return CCapabilityRegistry::getInstance().eventOwnerModule(ns, cam);
        },
        [this](const std::string& module_id)
        {
            if (module_id == m_module_id) return false;
            const std::vector<std::string>& subscribers =
                m_module_messages[TYPE_AndruavMessage_Sync_EventFire];
            if (std::find(subscribers.begin(), subscribers.end(), module_id) == subscribers.end())
            {
                return false;
            }
            const auto module_entry = m_modules_list.find(module_id);
            return (module_entry != m_modules_list.end())
                && !module_entry->second->is_dead
                && (module_entry->second->licence_status != LICENSE_VERIFIED_BAD);
        });
}


/**
 * @brief GE-06: forward a locally accepted event to the one module
 * owning its namespace - the shared leg of the module-bus
 * Sync_EventFire cases (the original message bytes, keeping "n", "ed",
 * the sender key and the permission) and the 1086 operator fire (a
 * fresh CMD_COMM_INDIVIDUAL envelope). DE-0307: an unqualified name
 * owns no namespace - it broadcasts to the Sync_EventFire subscribers
 * instead.
 */
void de::comm::CUavosModulesManager::forwardEventToNamespaceOwner (const std::string& d, const std::string& sender_module_id,
                                                                   const char * message, const std::size_t datalength,
                                                                   const std::string& cam)
{
    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);

    if (mission_supervisor::bus::evLocalBroadcast(d))
    {
        broadcastEventToSubscribers(d, sender_module_id, message, datalength);
        return;
    }

    const std::string target = eventForwardTarget(d, sender_module_id, cam);
    if (target.empty()) return ;

    if (forwardEventToModule(target, message, datalength))
    {
        PLOG(plog::debug) << "Sync_EventFire " << d << " forwarded to module " << target;
    }
}


/**
 * @brief DE-0307: broadcast a locally accepted unqualified event
 * (d_f_a, d_f_f, the DRONE_* vehicle-state set) to every module
 * subscribed to Sync_EventFire - the owner-forward gates applied per
 * subscriber: not de_comm itself, not the sender, alive and licensed.
 * The original bytes keep "n", "ed" and the sender's GU key, so a
 * receiver's sender-trust check (de_gpio's fcb_module_key, DE-0188)
 * works unchanged.
 */
void de::comm::CUavosModulesManager::broadcastEventToSubscribers (const std::string& d, const std::string& sender_module_id,
                                                                const char * message, const std::size_t datalength)
{
    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);

    const std::vector<std::string>& subscribers =
        m_module_messages[TYPE_AndruavMessage_Sync_EventFire];
    for (const std::string& module_id : subscribers)
    {
        if (module_id == m_module_id || module_id == sender_module_id) continue;
        const auto it = m_modules_list.find(module_id);
        if (it == m_modules_list.end() || it->second->is_dead
            || it->second->licence_status == LICENSE_VERIFIED_BAD) continue;
        if (forwardEventToModule(module_id, message, datalength))
        {
            PLOG(plog::debug) << "Sync_EventFire " << d << " broadcast to module " << module_id;
        }
    }
}


/**
 * @brief GE-06: send event bytes to ONE module by id - the forward
 * leg's last step over forwardMessageToModule.
 */
bool de::comm::CUavosModulesManager::forwardEventToModule (const std::string& module_id, const char * message, const std::size_t datalength)
{
    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);

    auto it = m_modules_list.find(module_id);
    if (it == m_modules_list.end() || it->second->is_dead)
    {
        return false;
    }

    forwardMessageToModule(message, datalength, it->second.get());
    return true;
}


/**
 * @brief GE-06: an operator 1086 "fire" is a locally accepted event -
 * forward it to the namespace owner module with a fresh nonce so
 * receivers can drop duplicate deliveries. Runs with or without a v2
 * package loaded; the 1086 permission gate already ran upstream.
 */
void de::comm::CUavosModulesManager::forwardOperatorEventToOwner (const std::string& d, const Json_de& payload)
{
    const Json_de event_msg = {{"d", d}, {"ed", payload},
                               {"n", mission::makeEventNonce()}};
    const Json_de json_msg = CAndruavMessage::getInstance().generateJSONMessage(
        CMD_COMM_INDIVIDUAL, std::string(), std::string(),
        TYPE_AndruavMessage_Sync_EventFire, event_msg);
    const std::string text = json_msg.dump();

    forwardEventToNamespaceOwner(d, std::string(), text.c_str(), text.length(),
        (payload.contains("cam") && payload["cam"].is_string())
            ? payload["cam"].get<std::string>() : std::string());
}


/**
 * @brief fills the unit location from a module-reported 9102 message.
 * Shared by parseIntermoduleMessage (UDP) and parseIntermoduleMessageUnix
 * (Unix dgram); also stamps m_last_module_location_time so
 * updateStaticLocation() knows a module is actively reporting.
 * A module report always wins: the configured "location" is only a
 * fallback source, never an override.
 */
void de::comm::CUavosModulesManager::updateUnitLocationFromModule (const Json_de& ms)
{
    CAndruavUnitMe& m_andruavMe = CAndruavUnitMe::getInstance();
    ANDRUAV_UNIT_LOCATION&  location_info = m_andruavMe.getUnitLocationInfo();

    location_info.latitude                      = ms["la"].get<int>();
    location_info.longitude                     = ms["ln"].get<int>();
    location_info.altitude                      = ms.contains("a")?ms["a"].get<int>():0;
    location_info.altitude_relative             = ms.contains("r")?ms["r"].get<int>():0;
    location_info.h_acc                         = ms.contains("ha")?ms["ha"].get<int>():0;
    location_info.yaw                           = ms.contains("y")?ms["y"].get<int>():0;
    location_info.last_access_time              = get_time_usec_monotonic();
    location_info.is_new                        = true;
    location_info.is_valid                      = true;
    location_info.is_static                     = false;

    m_last_module_location_time.store(location_info.last_access_time);
}


/**
 * @brief TASK-SU-03: when a unit has no module reporting its position
 * (e.g. an FC-less static unit with sdr/camera only), publish the
 * configured "location" (legacy alias: "baselocation") as the unit
 * location: fills location_info and broadcasts a module-shaped 9102 to
 * the subscribed modules once a second. The GCS side is covered by the
 * scheduler's sendLocationInfo() which reads the same location_info.
 * A module-reported 9102 within the last STATIC_LOCATION_TIMEOUT_US
 * suppresses this source.
 */
void de::comm::CUavosModulesManager::updateStaticLocation ()
{
    de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
    const StaticLocationCfg loc = svParseStaticLocation(cConfigFile.GetConfigJSON());

    const uint64_t now = get_time_usec_monotonic();
    if (m_process_start_us == 0) m_process_start_us = now;

    // TASK-SU-06: a configured-but-undeclared "location" is a config smell
    // (it used to silently stand in for the unit's position) - warn once,
    // 30 s after boot, when no fcb module has ever registered either
    if (loc.valid && !loc.declared_static && !m_fcb_ever_seen.load() &&
        !m_static_undeclared_warned &&
        (now - m_process_start_us >= 30000000ULL))
    {
        m_static_undeclared_warned = true;
        std::cout << _LOG_CONSOLE_BOLD_TEXT << "WARNING: 'location' is configured"
            << " but not declared static - it is NOT used as this unit's position."
            << " Add \"static\": true to the location block for a static unit."
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
        mission_supervisor::CSupervisor::getInstance().journalUnit(
            "POS_STATIC_UNDECLARED location configured but not declared static - not used");
    }

    StaticLocationInputs in;
    in.cfg                  = loc;
    in.now_us               = now;
    in.last_module_fix_us   = m_last_module_location_time.load();
    in.fcb_alive            = hasAliveModuleOfClass(MODULE_CLASS_FCB);
    in.timeout_us           = STATIC_LOCATION_TIMEOUT_US;

    const StaticLocationDecision decision = svStaticLocationDecide(in);

    // TASK-SU-06: position-source transitions journal once per episode;
    // "pa" (position age) rides the roster while the source is lost
    m_pos_age_s.store(decision.pos_age_s);
    if (decision.source_lost && !m_pos_source_lost)
    {
        m_pos_source_lost = true;
        m_pos_source_lost_since_us = now;
        mission_supervisor::CSupervisor::getInstance().journalUnit(
            "POS_SOURCE_LOST age=" + std::to_string(decision.pos_age_s));
    }
    else if (!decision.source_lost && m_pos_source_lost)
    {
        m_pos_source_lost = false;
        const uint64_t lost_us = now - m_pos_source_lost_since_us;
        mission_supervisor::CSupervisor::getInstance().journalUnit(
            "POS_SOURCE_BACK after=" + std::to_string(lost_us / 1000000ULL));
    }

    if (!decision.publish_static)
    {
        // a module (e.g. de_mavlink) reported a position recently, or the
        // configured location is not a declared static unit; in both cases
        // the last module-reported position stands.
        return ;
    }

    CAndruavUnitMe& m_andruavMe = CAndruavUnitMe::getInstance();
    ANDRUAV_UNIT_LOCATION& location_info = m_andruavMe.getUnitLocationInfo();

    location_info.latitude          = loc.latitude;
    location_info.longitude         = loc.longitude;
    location_info.altitude          = loc.alt_abs;
    location_info.altitude_relative = loc.alt_rel;
    location_info.h_acc             = loc.acc_mm;
    location_info.yaw               = loc.yaw_cdeg;
    location_info.last_access_time  = now;
    location_info.is_new            = true;
    location_info.is_valid          = true;
    location_info.is_static         = true;

    // same fields de_mavlink sends in fcb_facade.cpp::sendLocationInfo
    const Json_de message =
    {
        {"la", loc.latitude},           // latitude   [degE7]
        {"ln", loc.longitude},          // longitude  [degE7]
        {"a",  loc.alt_abs},            // absolute altitude in mm
        {"r",  loc.alt_rel},            // relative altitude in mm
        {"ha", loc.acc_mm},             // position uncertainty in mm
        {"y",  loc.yaw_cdeg}            // yaw in cdeg
    };

    // de_comm is the sender; same envelope the modules see for a
    // module-reported 9102 so receivers need no change.
    const Json_de json_msg =
    {
        {INTERMODULE_MODULE_KEY, std::string("de_comm")},
        {INTERMODULE_ROUTING_TYPE, CMD_COMM_GROUP},
        {ANDRUAV_PROTOCOL_MESSAGE_TYPE, TYPE_AndruavModule_Location_Info},
        {ANDRUAV_PROTOCOL_MESSAGE_CMD, message}
    };
    const std::string text = json_msg.dump();
    processIncommingServerMessage (std::string(), TYPE_AndruavModule_Location_Info,
                                   text.c_str(), text.length(), std::string("de_comm"));
}


/**
 * @brief TASK-SU-04: keep the static "detect" projector aligned with
 * reality. Pushed: geo_projection.enabled + mount_height_m, a configured
 * "location" and NO alive fcb module (de_mavlink owns "detect" when it is
 * present - README E5/S14, never two owners on a unit). The advert lives
 * in the capability registry under de_comm's own module id, so the GCS
 * sees it like any module advert and the supervisor's invokes route back
 * through sendIntermoduleToModule(m_module_id).
 */
void de::comm::CUavosModulesManager::updateStaticGeoProjection ()
{
    CStaticGeoProjector& geo_projector = CStaticGeoProjector::getInstance();

    bool want = false;
    if (geo_projector.isConfigured())
    {
        de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
        const StaticLocationCfg loc = svParseStaticLocation(cConfigFile.GetConfigJSON());

        StaticLocationInputs in;
        in.cfg                  = loc;
        in.now_us               = get_time_usec_monotonic();
        in.fcb_alive            = hasAliveModuleOfClass(MODULE_CLASS_FCB);
        in.projector_configured = geo_projector.isConfigured();
        in.timeout_us           = STATIC_LOCATION_TIMEOUT_US;

        if (svStaticLocationDecide(in).projector_on)
        {
            want = true;
            // fixed pose: configured location lat/lng + heading
            geo_projector.setPose(loc.latitude / 1e7, loc.longitude / 1e7,
                                  loc.yaw_cdeg / 100.0);
        }
    }

    if (want == geo_projector.isActive()) return;

    if (want)
    {
        const std::string advert_str = geo_projector.buildAdvert().dump();
        CCapabilityRegistry::getInstance().onModuleCaps(
            m_module_id,
            Json_de{
                {"caps", Json_de::array({advert_str})},
                {"ch",   de::comm::capAdvertHash({advert_str})}
            },
            get_time_usec_monotonic() / 1000);
        geo_projector.onAdvertised(true);

        // publish the initial state so the GCS sees "enabled" right away
        geo_projector.publishState(de::geo::GEO_CAP_NS,
                                 {{de::geo::GEO_CAP_ENABLED, geo_projector.isEnabled()}});
        std::cout << _LOG_CONSOLE_BOLD_TEXT << "Module Found: "
                  << _SUCCESS_CONSOLE_BOLD_TEXT_ << "detect (static geo projector)"
                  << _INFO_CONSOLE_TEXT << "  id-" << m_module_id
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    else
    {
        // withdraw: drops the entries + state and lets clash-refused
        // modules be re-fetched so de_mavlink takes "detect" cleanly
        CCapabilityRegistry::getInstance().onModuleRemoved(m_module_id);
        geo_projector.onAdvertised(false);

        std::cout << _LOG_CONSOLE_BOLD_TEXT << "Module Gone: "
                  << _ERROR_CONSOLE_BOLD_TEXT_ << "detect (static geo projector)"
                  << _INFO_CONSOLE_TEXT << " - an fcb module owns detect now"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}


/**
 * @brief droneengage event handling shared by the Sync_EventFire cases
 * and locally-generated unit events (TASK-SU-04). sender is the
 * envelope's sender for bus traffic and "de_comm" for local ones.
 */
bool de::comm::CUavosModulesManager::dispatchDroneEvent (const Json& cmd, const std::string& sender,
                                                        const bool allow_fleet)
{
    if (!validateField(cmd, "d", Json_de::value_t::string)) return false;

    // acceptExternalEvent drops duplicates ("n") and out-of-scope ("sc") events.
    if (!mission::CMissionManagerBase::getInstance().acceptExternalEvent(cmd, sender))
    {
        return false;
    }

    // string droneengage event format.
    const std::string d = cmd["d"].get<std::string>();

    if (mission_supervisor::CSupervisor::getInstance().isV2())
    {
        // v2 engine owns events while a package is loaded:
        // route to the supervisor instead of the v1
        // fireWaitingCommands (P2-05). reached/current still
        // arrive as NAV_ADAPTER_STATUS (6541).
        const Json_de payload =
            (cmd.contains("ed") && cmd["ed"].is_object()) ? cmd["ed"]
          : (cmd.contains("m")  && cmd["m"].is_object())  ? cmd["m"]
                                                          : Json_de::object();
        // P4A-04: module-bus events take the republish path - a
        // package-declared event on a fleet package goes back out as a
        // 1090 envelope sourced to this unit; anything else stays local.
        mission_supervisor::CSupervisor::getInstance().onModuleEvent(d, payload, sender,
                                                                   allow_fleet);
        return true;
    }
    else
    {
        // local MISSION_ITEM_REACHED arrives as d_f_ms + m.sequence:
        // dispatch "tr": "reached" module items. d_f_ms received via
        // the server path (andruav_parser) never reaches this code.
        if ((d == DRONE_MISSION_STARTED)
            && cmd.contains("m") && cmd["m"].is_object()
            && cmd["m"].contains("sequence") && cmd["m"]["sequence"].is_number_integer())
        {
            mission::CMissionManagerBase::getInstance().onMavlinkMissionItemReached(
                std::to_string(cmd["m"]["sequence"].get<int>()));
        }

        if (cmd.contains("m") && cmd["m"].is_object())
        {
            mission::CMissionManagerBase::getInstance().fireWaitingCommands(d, cmd["m"]);
        }
        else
        {
            mission::CMissionManagerBase::getInstance().fireWaitingCommands(d);
        }
    }
    return true;
}


/**
 * @brief fire a unit-local droneengage event exactly as if a module had
 * sent TYPE_AndruavMessage_Sync_EventFire: same dedupe ("n"), same
 * supervisor path. Used by the static geo projector (TASK-SU-04).
 */
void de::comm::CUavosModulesManager::fireUnitEvent (const std::string& d, const Json_de& payload)
{
    const uint64_t ms_epoch = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();

    static uint64_t s_event_counter = 0;
    const Json cmd =
    {
        {"d",  d},
        {"ed", payload},
        {"n",  std::to_string(ms_epoch) + "-" + std::to_string(++s_event_counter)}
    };

    dispatchDroneEvent(cmd, "de_comm");
}


void de::comm::CUavosModulesManager::onModuleCpuReport (const std::string& module_key, const Json_de& report)
{
    const std::lock_guard<std::mutex> lock(m_cpu_agg_lock);
    m_cpu_aggregator.onReport(module_key, report, get_time_usec_monotonic() / 1000);
}


int de::comm::CUavosModulesManager::tickUnitCpu (const uint64_t now_ms)
{
    const std::lock_guard<std::mutex> lock(m_cpu_agg_lock);
    return m_cpu_aggregator.tick(now_ms);
}


Json_de de::comm::CUavosModulesManager::buildUnitCpuWarning (const bool became_super_busy, const uint64_t now_ms)
{
    const std::lock_guard<std::mutex> lock(m_cpu_agg_lock);
    return m_cpu_aggregator.deBuildUnitCpuWarning(became_super_busy, now_ms);
}


Json_de de::comm::CUavosModulesManager::buildUnitCpuSummary (const uint64_t now_ms)
{
    const std::lock_guard<std::mutex> lock(m_cpu_agg_lock);
    return m_cpu_aggregator.deBuildUnitCpuSummary(now_ms);
}


void de::comm::CUavosModulesManager::configureUnitCpu (const de::comm::CpuMonitorConfig& config)
{
    const std::lock_guard<std::mutex> lock(m_cpu_agg_lock);
    m_cpu_aggregator.configure(config);
}


MODULE_ITEM_TYPE * de::comm::CUavosModulesManager::findModuleByAddress (const struct sockaddr_in* ssock) const
{
    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);

    for (const auto& kv : m_modules_list)
    {
        const MODULE_ITEM_TYPE* item = kv.second.get();
        if (item->transport != TRANSPORT_TYPE::UDP || !item->m_module_address) continue;
        const struct sockaddr_in* a = item->m_module_address.get();
        if (a->sin_port == ssock->sin_port
            && a->sin_addr.s_addr == ssock->sin_addr.s_addr)
        {
            return kv.second.get();
        }
    }
    return nullptr;
}


MODULE_ITEM_TYPE * de::comm::CUavosModulesManager::findModuleByAddress (const struct sockaddr_un* ssock) const
{
    const std::lock_guard<std::recursive_mutex> lock(g_i_mutex);

    for (const auto& kv : m_modules_list)
    {
        const MODULE_ITEM_TYPE* item = kv.second.get();
        if (item->transport != TRANSPORT_TYPE::UNIX_DGRAM || !item->m_module_unix_address) continue;
        if (strncmp(item->m_module_unix_address->sun_path, ssock->sun_path,
                    sizeof(ssock->sun_path)) == 0)
        {
            return kv.second.get();
        }
    }
    return nullptr;
}
