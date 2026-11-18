#include <algorithm>


#include <chrono>
#include <cstdlib>
#include <string>
#include <iostream>

#include <thread>
#define BOOST_BEAST_ALLOW_DEPRECATED

#include <plog/Log.h> 
#include "plog/Initializers/RollingFileInitializer.h"


#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../de_common/helpers/de_clock.hpp"
#include "../de_common/helpers/util_rpi.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "andruav_unit.hpp"
#include "../de_broker/de_modules_manager.hpp"
#include "../de_mission_supervisor/sv_supervisor.hpp"
#include "../de_mission_supervisor/bus/ev_routing.hpp"
#include "andruav_comm_server_local.hpp"
#include "andruav_facade.hpp"
#include "andruav_parser.hpp"
#include "andruav_permission_map.hpp"



// Based on Below Model
// https://www.boost.org/doc/libs/develop/libs/beast/example/websocket/client/async-ssl/websocket_client_async_ssl.cpp

// ------------------------------------------------------------------------------
//  Pthread Starter Helper Functions
// ------------------------------------------------------------------------------

using namespace de::andruav_servers;


void CAndruavCommServerLocal::startWatchDogThread()
{
    static uint32_t off_count = 0;

	de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();
    
    uint64_t ping_server_rate_in_us = DEFAULT_PING_RATE_US; 
    uint64_t reconnect_rate = MIN_RECONNECT_RATE_US;
    uint32_t max_offline_count = 5; // default value
    

    if (validateField(jsonConfig,"ping_server_rate_in_ms", Json_de::value_t::number_unsigned))
    {
        ping_server_rate_in_us = (uint64_t) jsonConfig["ping_server_rate_in_ms"].get<int>()  * 1000l;
    }

    if (validateField(jsonConfig,"max_allowed_ping_delay_in_ms", Json_de::value_t::number_unsigned))
    {
        reconnect_rate = jsonConfig["max_allowed_ping_delay_in_ms"].get<int>() * 1000l;
    }

    if (validateField(jsonConfig,"max_offline_count", Json_de::value_t::number_unsigned))
    {
        max_offline_count = jsonConfig["max_offline_count"].get<int>();
    }

    reconnect_rate = (reconnect_rate < MIN_RECONNECT_RATE_US)?MIN_RECONNECT_RATE_US:reconnect_rate;
  
    m_lasttime_access = de::clock::wallNowUsec();
    while (!m_exit)
    {
        const uint64_t diff =  de::clock::wallNowUsec() - m_lasttime_access;
        
        if (m_status == SOCKET_STATUS_REGISTERED)
        {
            off_count = 0;
            #ifdef DDEBUG
                std::cout << "Local Server: you are ok" << std::endl;
            #endif
            API_pingServer();
        }
        else
        {
            std::cout  << _LOG_CONSOLE_BOLD_TEXT <<  "Local Server: you are " << _ERROR_CONSOLE_BOLD_TEXT_  " OFFLINE " << _INFO_CONSOLE_TEXT << diff << _LOG_CONSOLE_BOLD_TEXT << " us" << _NORMAL_CONSOLE_TEXT_  << std::endl;
        }
        
        if (off_count > max_offline_count)
        {
#if defined(DE_ANDROID) || defined(DE_WATCHDOG_RESET_TEST)
            // Android has no systemd to restart de_comm, and an abort()
            // tombstone there takes the whole module stack down with it.
            // Heal in process instead: drop the live session (its shutdown()
            // also unwinds a connect attempt parked in waitForAuthAck,
            // DE-0106), then force the next connect() past its guards so
            // the main connect loop runs a full new attempt. connect() is
            // not called from this thread: it blocks inside
            // run()/waitForAuthAck and would park the watchdog. off_count
            // resets, so the fuse fires at most one reset per
            // max_offline_count windows.
            PLOG(plog::warning) << "watchdog reset (off_count=" << off_count << ")";
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Local Server: watchdog reset (off_count=" << off_count << ")" << _NORMAL_CONSOLE_TEXT_ << std::endl;
            {
                const auto cwsa = std::atomic_load(&_cwsa_session);
                if (cwsa)
                {
                    cwsa->shutdown();
                }
            }
            m_status = SOCKET_STATUS_ERROR;
            m_next_connect_time = 0;
            m_lasttime_access = de::clock::wallNowUsec();
            off_count = 0;
#else
            // Linux: abort so systemd restarts de_comm.
            abort();
#endif
        }
        if (diff > reconnect_rate)
        {          
            off_count++;
            m_lasttime_access = de::clock::wallNowUsec();
            std::cout << "BOFT:" << diff << std::endl;
            const auto cwsa = std::atomic_load(&_cwsa_session);
            if (cwsa) 
            {
                cwsa->shutdown();
                onSocketError();    
            }
        }
        std::this_thread::sleep_for(std::chrono::microseconds(ping_server_rate_in_us)); // wall-clock: the ping loop paces real sockets, not sim time
    }

	return ;
}

/**
 * @brief Entry function for Connection.
 * 
 */
void CAndruavCommServerLocal::start (const std::string comm_server_ip, const uint16_t comm_server_port, const std::string comm_server_key)
{
    
    m_host = comm_server_ip;
    m_port = std::to_string(comm_server_port);
    m_party_id = std::string(comm_server_key);

    if (m_exit) return ;

    if (!m_watch_dog)
    {
        m_watch_dog = std::make_unique<std::thread>([&](){ startWatchDogThread(); });
    }
    connect(); 
    
}

/**
 * @brief Entry function for Connection.
 * 
 */
void CAndruavCommServerLocal::start ()
{
    
    if (m_exit) return ;

    if (!m_watch_dog)
    {
        m_watch_dog = std::make_unique<std::thread>([&](){ startWatchDogThread(); });
    }
    
    connect(); 
    
}

/**
 * @brief Main function that connects to Andruav Authentication
 * 
 */
void CAndruavCommServerLocal::connect ()
{
    try
    {

        if (m_status == SOCKET_STATUS_CONNECTING)
        {
            PLOG(plog::info) << "Communicator Server Connection Status: SOCKET_STATUS_CONNECTING";
            return ;
        }

        if (m_status == SOCKET_STATUS_REGISTERED)
        {
            PLOG(plog::info) << "Communicator Server Connection Status: SOCKET_STATUS_REGISTERED";
            return ;
        }

        const uint64_t now_time = de::clock::wallNowUsec();
        
        
        
        if (m_next_connect_time > now_time)
        {   // this is to protect rapid calls to this function without waiting for server to response.
            return ;
        }

        m_next_connect_time = now_time + MIN_RECONNECT_RATE_US; // retry after 10 sec.

        m_status = SOCKET_STATUS_CONNECTING;
        
        std::string serial;
        if (helpers::CUtil_Rpi::getInstance().get_cpu_serial(serial)!= false)
        {
            std::cout << "Unique Key :" << serial << std::endl;
        }
        serial.append(get_linux_machine_id());

        connectToCommServer(m_host, m_port, m_key);

    }

    catch(std::exception const& e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        PLOG(plog::error) << "Communicator Server Connection Status: " << e.what(); 
        return ;
    }
}




/**
 * @brief Connects to Andruav Communication Server. 
 * This function uses information received form AuthServer.
 * 
 * @param server_ip 
 * @param server_port 
 * @param key 
 * @param party_id 
 */
void CAndruavCommServerLocal::connectToCommServer (const std::string& server_ip, const std::string &server_port, const std::string& key)
{
    try
    {
        
        m_host = std::string(server_ip);
        m_port = std::string(server_port);
        m_party_id = de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;
        m_key = key;

        // Security item 2.1: credentials are sent as a de_auth frame after
        // the WS handshake, not in the URL query string.
        m_url_param = "/";

        // Launch Synchronous Socket
        const auto old_session = std::atomic_load(&_cwsa_session);
        if (old_session)
        {
            old_session->shutdown();
            m_retired_sessions.push_back(old_session);
        }

        // DE-0106: build + publish the session BEFORE run(). run()
        // blocks inside waitForAuthAck until the server answers the
        // de_auth frame; only a session already stored in _cwsa_session
        // is reachable by the watchdog, whose shutdown() closes the
        // socket and unwinds that blocked read. run2() kept the session
        // private until run() returned, so a dropped auth frame parked
        // the connect thread forever and the watchdog only repeated
        // "Socket Status Error" on the retired session.
        auto new_session = std::make_shared<de::andruav_servers::CWSASession>(
            _cwsa_proxy.io_context_2, m_host, m_port, m_url_param, *this);
        new_session->m_auth_key = m_key;
        new_session->m_auth_party_id = m_party_id;
        new_session->m_auth_actor_type = "d";
        new_session->m_use_auth_frame = true;

        // TASK-07: the outbound queue config rides each new session
        new_session->setOutboundConfig(deParseOutboundConfig(
            de::CConfigFile::getInstance().GetConfigJSON()));

        std::atomic_store(&_cwsa_session, new_session);

        // To delay the auto retry
        m_lasttime_access = de::clock::wallNowUsec();

        new_session->run();

        // free the retired sessions nobody else holds any more (their io
        // thread was joined by shutdown) - here, on the reconnect thread
        m_retired_sessions.erase(
            std::remove_if(m_retired_sessions.begin(), m_retired_sessions.end(),
                [] (const std::shared_ptr<de::andruav_servers::CWSASession>& r)
                { return r.use_count() == 1; }),
            m_retired_sessions.end());
        
        // To delay the auto retry
        m_lasttime_access = de::clock::wallNowUsec();

        #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: connectToCommServer" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        #endif
    }
    catch(std::exception const& e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        PLOG(plog::error) << "Connecting to Communication Server IP (" << m_host << ") Port(" << m_port << ") PartyID (" << m_party_id << ") failed with error:" << e.what(); 
        m_status = SOCKET_STATUS_ERROR;
        const auto failed = std::atomic_exchange(&_cwsa_session,
            std::shared_ptr<de::andruav_servers::CWSASession>());
        if (failed) m_retired_sessions.push_back(failed);
        return ;
    }
}


void CAndruavCommServerLocal::onSocketError()
{
    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: onSocketError " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    if (m_exit)
    {
        std::cout << _INFO_CONSOLE_TEXT << "Communication Server Connection Terminated m_exit is TRUE"  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        m_status =  SOCKET_STATUS_DISCONNECTED;  
        PLOG(plog::warning) << "Communicator Server Connection Status: SOCKET_STATUS_DISCONNECTED with m_exit is TRUE"; 
    }
    else
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Communication Server: Socket Status Error "  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        m_status = SOCKET_STATUS_ERROR;
        PLOG(plog::error) << "Communicator Server: Socket Status Error"; 
    }

    de::comm::CUavosModulesManager::getInstance().handleOnAndruavServerConnection (m_status);

}

/**
 * @brief 
 * 
 * @param message first part until byte of value'0' should be XML header.
 * @param datalength 
 */
void CAndruavCommServerLocal::onBinaryMessageRecieved (const char * message, const std::size_t datalength)
{
    try
    {
        m_lasttime_access = de::clock::wallNowUsec();

        #ifdef DEBUG
            std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: onBinaryMessageRecieved " << _NORMAL_CONSOLE_TEXT_ << std::endl;
        #endif

        Json_de jMsg;
        jMsg = Json_de::parse(message);
        if (!validateField(jMsg, INTERMODULE_ROUTING_TYPE, Json_de::value_t::string))
        {
            // bad message format
            return ;
        }

        if (!validateField(jMsg, ANDRUAV_PROTOCOL_MESSAGE_TYPE, Json_de::value_t::number_unsigned))
        {
            // bad message format
            return ;
        }


        if (jMsg[INTERMODULE_ROUTING_TYPE].get<std::string>().compare(CMD_TYPE_SYSTEM_MSG)==0)
        {   // System Message
            
        }
        else
        {
            if (!validateField(jMsg, ANDRUAV_PROTOCOL_SENDER, Json_de::value_t::string))
            {
                // bad message format
                return ;
            }

            std::string sender = jMsg[ANDRUAV_PROTOCOL_SENDER];

            const int command_type = jMsg[ANDRUAV_PROTOCOL_MESSAGE_TYPE].get<int>();

            // Centralized permission gate — checked BEFORE parser and
            // module forwarding so denied messages are dropped entirely.
            if (!fn_checkMessagePermission(jMsg, command_type))
            {
                de::andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(
                    sender, 0, ERROR_3DR, NOTIFICATION_TYPE_ERROR,
                    "Permission Denied for message type " + std::to_string(command_type));
                return;
            }

            // P2-03/P2-05: the mission supervisor may claim or drop a server
            // message entirely (v1 mission uploads while a v2 package is
            // active, intermodule-only types). A pass-through v1 upload
            // unloads the v2 package inside the call, before forwarding.
            if (!de::mission_supervisor::CSupervisor::getInstance().shouldBlockServerMessage(command_type, sender, jMsg))
            {
                switch (command_type)
                {
                    case TYPE_AndruavMessage_RemoteExecute:
                    {
                        CAndruavParser::getInstance().parseRemoteExecuteCommand(sender, jMsg);
                    }
                    break;

                    default:
                    {
                        CAndruavParser::getInstance().parseCommand(sender, command_type, jMsg);
                    }
                    break;
                }

                de::comm::CUavosModulesManager::getInstance().processIncommingServerMessage(sender, command_type,  message, datalength, std::string());
            }
        }
    }

    catch(const std::exception& e)
    {
        #ifdef DEBUG
            std::cerr <<__PRETTY_FUNCTION__ <<  e.what() << '\n';
        #endif
    }
    
}
            

/**
 * @brief text message recieved from ANdruavServerComm.
 * 
 * @param jsonMessage string message in JSON format.
 */
void CAndruavCommServerLocal::onTextMessageRecieved(const std::string& jsonMessage)
{
    m_lasttime_access = de::clock::wallNowUsec();

    #if defined(DDEBUG) || defined(DDEBUG_PARSER)
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: onMessageRecieved " << jsonMessage << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    Json_de jMsg;
    jMsg = Json_de::parse(jsonMessage);
    if (!validateField(jMsg, INTERMODULE_ROUTING_TYPE, Json_de::value_t::string))
    {
        // bad message format
        return ;
    }

    if (!validateField(jMsg, ANDRUAV_PROTOCOL_MESSAGE_TYPE, Json_de::value_t::number_unsigned))
    {
        // bad message format
        return ;
    }

    // fix: CWSSession::writeText & CWSSession::on_read spmetimes fails but with a live socket
    // setting m_status to SOCKET_STATUS_ERROR will render this socket unuseful althougfh there is a valid connection
    // so this fix to return socket to Connected state when receiving message from server.
    if (m_status == SOCKET_STATUS_ERROR)
    { // if not OK then TYPE_AndruavSystem_ConnectedCommServer will have not OK and will set it back. 
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Communication Server ReConnected: Success "  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        m_status = SOCKET_STATUS_REGISTERED;
        m_lasttime_access = de::clock::wallNowUsec();
        de::comm::CUavosModulesManager::getInstance().handleOnAndruavServerConnection (m_status);
    }


    if (jMsg[INTERMODULE_ROUTING_TYPE].get<std::string>().compare(CMD_TYPE_SYSTEM_MSG)==0)
    {   // Handle Communication Server SYSTEM messages... this is communication establish message and not _SYS_ messages.
        const int command_type = jMsg[ANDRUAV_PROTOCOL_MESSAGE_TYPE].get<int>();
        switch (command_type)
        {
            // Server replied when connection  has been established.
            case TYPE_AndruavSystem_ConnectedCommServer:
            {   
                // example onMessageRecieved {"ty":"s","mt":9007,"ms":{"s":"OK:connected:tcp:192.168.1.144:37196"}}
                Json_de message_cmd = jMsg[ANDRUAV_PROTOCOL_MESSAGE_CMD];
                if (message_cmd["s"].get<std::string>().find("OK")==0)
                {
                    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Local Communication Server Connected: Success "  << _NORMAL_CONSOLE_TEXT_ << std::endl;
                    PLOG(plog::info) << "Local Communication Server Connected: Success ";
                    
                    m_status = SOCKET_STATUS_REGISTERED;
                    m_lasttime_access = de::clock::wallNowUsec();
                    CAndruavFacade::getInstance().API_requestID(std::string());
                    // P4A-07 (CLOCK.md T2.1): the server stamps "ts" -
                    // a coarse fleet sync + the immediate ping burst.
                    // use_local_comm_server makes THIS link the clock
                    // anchor (main and local never connect together).
                    if (message_cmd.contains("ts") && message_cmd["ts"].is_number())
                        de::mission_supervisor::CSupervisor::getInstance()
                            .onServerTimePush(message_cmd["ts"].get<int64_t>());
                }
                else
                {
                    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Local Communication Server Connected: Failed "  << _NORMAL_CONSOLE_TEXT_ << std::endl;
                    PLOG(plog::error) << "Local Communication Server Connected: Failed "; 

                    m_status = SOCKET_STATUS_ERROR;
                }
                de::comm::CUavosModulesManager::getInstance().handleOnAndruavServerConnection (m_status);
            }
            break;

            // P4A-07 (CLOCK.md T2.2): the pong echoes our ping ("tm" =
            // our mono tx ms, "b" the burst id) plus "ts" - the server
            // clock. Feed (tx, rx, ts) to the fleet clock.
            case TYPE_AndruavSystem_Ping:
            {
                const Json_de& pms = jMsg[ANDRUAV_PROTOCOL_MESSAGE_CMD];
                if (pms.is_object() &&
                    pms.contains("tm") && pms["tm"].is_number() &&
                    pms.contains("ts") && pms["ts"].is_number())
                {
                    de::mission_supervisor::CSupervisor::getInstance()
                        .onServerPong(pms["tm"].get<int64_t>(),
                                      pms["ts"].get<int64_t>(),
                                      pms.value("b", (int64_t) 0));
                }
            }
            break;

            default:
                
                break;
        }
    }
    else
    {
        if (!validateField(jMsg, ANDRUAV_PROTOCOL_SENDER, Json_de::value_t::string))
        {
            // bad message format
            return ;
        }

        std::string sender = jMsg[ANDRUAV_PROTOCOL_SENDER];

        const int command_type = jMsg[ANDRUAV_PROTOCOL_MESSAGE_TYPE].get<int>();

        // Centralized permission gate — checked BEFORE parser and
        // module forwarding so denied messages are dropped entirely.
        if (!fn_checkMessagePermission(jMsg, command_type))
        {
            de::andruav_servers::CAndruavFacade::getInstance().API_sendErrorMessage(
                sender, 0, ERROR_3DR, NOTIFICATION_TYPE_ERROR,
                "Permission Denied for message type " + std::to_string(command_type));
            return;
        }

        // P2-03/P2-05: the mission supervisor may claim or drop a server
        // message entirely (v1 mission uploads while a v2 package is
        // active, intermodule-only types). A pass-through v1 upload
        // unloads the v2 package inside the call, before forwarding.
        if (!de::mission_supervisor::CSupervisor::getInstance().shouldBlockServerMessage(command_type, sender, jMsg))
        {
            switch (command_type)
            {
                case TYPE_AndruavMessage_RemoteExecute:
                {
                    CAndruavParser::getInstance().parseRemoteExecuteCommand(sender, jMsg);
                }
                break;

                default:
                {
                    CAndruavParser::getInstance().parseCommand(sender, command_type, jMsg);
                }
                break;
            }

            de::comm::CUavosModulesManager::getInstance().processIncommingServerMessage(sender, command_type,  jsonMessage.c_str(), jsonMessage.length(), std::string());
        }
    }
}

            

void CAndruavCommServerLocal::uninit(const bool exit_mode)
{
    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: uninit " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    PLOG(plog::info) << "uninit initiated."; 
        
    m_exit = exit_mode;
    
    // Shutdown WebSocket session first
    try
    {
        const auto cwsa = std::atomic_exchange(&_cwsa_session,
            std::shared_ptr<de::andruav_servers::CWSASession>());
        if (cwsa) {
            cwsa->shutdown();
        } 
    }
    catch(const std::exception& e)
    {
        PLOG(plog::error) << "Exception during session shutdown: " << e.what();
        // Force reset even on exception
        std::atomic_store(&_cwsa_session,
            std::shared_ptr<de::andruav_servers::CWSASession>());
    }
    
    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line 2:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: uninit " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    // Wait for watchdog thread to exit
    try
    {
        if (m_watch_dog && m_watch_dog->joinable())
        {
            m_watch_dog->join();
        }
        m_watch_dog.reset();
    }
    catch(const std::exception& e)
    {
        PLOG(plog::error) << "Exception joining watchdog thread: " << e.what();
    }

    #ifdef DEBUG
        std::cout << __PRETTY_FUNCTION__ <<  _LOG_CONSOLE_TEXT << "DEBUG: m_watch_dog 1" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    #ifdef DEBUG
        std::cout << __PRETTY_FUNCTION__ <<  _LOG_CONSOLE_TEXT << "DEBUG: m_watch_dog 2" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    m_status = SOCKET_STATUS_FRESH;
	
    PLOG(plog::info) << "uninit finished."; 
    
    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: uninit OUT " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
}


void CAndruavCommServerLocal::API_pingServer()
{
    API_pingServer(0);
}


void CAndruavCommServerLocal::API_pingServer(const int64_t burst_id)
{
    // P4A-07: same ping envelope as the main link (tm + b). With
    // use_local_comm_server this link is the clock anchor (main and
    // local never connect together), so its pongs feed the fleet
    // clock the same way.
    Json_de message =  {
        {"t", get_time_usec()},
        // steady_clock: the same clock the supervisor's pong side reads
        // (and thread-safe - the pong side reads the same wall clock)
        {"tm", (int64_t) std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now().time_since_epoch()).count()}
    };
    if (burst_id != 0) message["b"] = burst_id;

    API_sendSystemMessage(TYPE_AndruavSystem_Ping, message);
}

void CAndruavCommServerLocal::API_sendSystemMessage(const int command_type, const Json_de& msg) const 
{
    if (m_status != SOCKET_STATUS_REGISTERED) return ;
    const auto cwsa = std::atomic_load(&_cwsa_session);
    if (!cwsa)  return ;


    Json_de json_msg  = m_andruav_message.generateJSONSystemMessage (command_type, msg);
    COutMeta meta;
    meta.mt = command_type;
    meta.is_system = true;              // ty:"s" -> critical class
    cwsa->writeText(json_msg.dump(), meta);
    
}
            


/// @details Sends Andruav Command to Communication Server
/// *_GCS_: broadcast to GCS.
/// *_AGN_: broadcast to vehicles only.
/// *_GD_: broadcast to all..
/// *null: means send to all units if sender is GCS, and if sender is drone means send to all GCS.
/// @param target_name party_id of a target or can be null or _GD_, _AGN_, _GCS_
/// @param command_type 
/// @param msg 
void CAndruavCommServerLocal::API_sendCMD (const std::string& target_name, const int command_type, const Json_de& msg)
{
    static std::mutex g_i_mutex; 

    const std::lock_guard<std::mutex> lock(g_i_mutex);
    
    if (m_status != SOCKET_STATUS_REGISTERED) return ;
    const auto cwsa = std::atomic_load(&_cwsa_session);
    if (!cwsa)  return ;

    
    std::string message_routing;
    if (target_name.empty() == false)
    {  // BUG HERE PLease ensure that it sends ind.
        message_routing = CMD_COMM_INDIVIDUAL;
    }
    else
    {
        message_routing = CMD_COMM_GROUP;
    }

    Json_de json_msg  = m_andruav_message.generateJSONMessage (message_routing, m_party_id, target_name, command_type, msg);
    COutMeta meta;
    meta.mt = command_type;
    meta.target = target_name;
    cwsa->writeText(json_msg.dump(), meta);

}

/**
 * TASK-07: the meta-carrying send - the bus's deferred build arrives
 * here (meta.deferred = the raw {tg,mt,ms,_cm} wire message; the wire
 * string is built on the io thread right before the write so its age
 * includes the queue sojourn and an expired event never leaves).
 */
void CAndruavCommServerLocal::API_sendCMD (const std::string& target_name, const int command_type, const Json_de& msg, const COutMeta& meta_in)
{
    static std::mutex g_i_mutex; 

    const std::lock_guard<std::mutex> lock(g_i_mutex);
    
    if (m_status != SOCKET_STATUS_REGISTERED) return ;
    const auto cwsa = std::atomic_load(&_cwsa_session);
    if (!cwsa)  return ;

    COutMeta meta = meta_in;
    meta.mt = command_type;
    meta.target = target_name;

    std::string data;
    if (meta.deferred.is_object())
    {
        const Json_de wire = meta.deferred;
        data = wire.dump();     // push-time size estimate only
        meta.finalize = deDeferredFinalize(wire,
            [] (Json_de& w, const int64_t now_ms)
            {
                return de::mission_supervisor::bus::evStampAge(w, now_ms);
            },
            [this] (Json_de& w)
            {
                const std::string tg = w.value("tg", std::string());
                return m_andruav_message.generateJSONMessage(
                    tg.empty() ? CMD_COMM_GROUP : CMD_COMM_INDIVIDUAL,
                    m_party_id, tg, w.value("mt", 0),
                    w.contains("ms") ? w["ms"] : Json_de::object()).dump();
            });
    }
    else
    {
        const std::string message_routing = target_name.empty()
            ? CMD_COMM_GROUP : CMD_COMM_INDIVIDUAL;
        data = m_andruav_message.generateJSONMessage(
            message_routing, m_party_id, target_name, command_type, msg).dump();
    }

    cwsa->writeText(data, meta);
}


int CAndruavCommServerLocal::getCongestionLevel () const
{
    if (m_status != SOCKET_STATUS_REGISTERED) return 0;
    const auto cwsa = std::atomic_load(&_cwsa_session);
    return cwsa ? cwsa->congestionLevel() : 0;
}


CWSASession::DeOutQueueStats CAndruavCommServerLocal::queueStats () const
{
    const auto cwsa = std::atomic_load(&_cwsa_session);
    return cwsa ? cwsa->queueStats() : CWSASession::DeOutQueueStats{};
}


void CAndruavCommServerLocal::tickOutbound (const int64_t now_ms)
{
    if (m_status != SOCKET_STATUS_REGISTERED) return;
    const auto cwsa = std::atomic_load(&_cwsa_session);
    if (cwsa) cwsa->tickOutbound(now_ms);
}


std::string CAndruavCommServerLocal::API_sendCMDDummy (const std::string& target_name, const int command_type, const Json_de& msg)
{

    static std::mutex g_i_mutex; 
    const std::lock_guard<std::mutex> lock(g_i_mutex);
    
    std::string message_routing;
    if (target_name.empty() == false)
    {  // BUG HERE PLease ensure that it sends ind.
        message_routing = CMD_COMM_INDIVIDUAL;
    }
    else
    {
        message_routing = CMD_COMM_GROUP;
    }

    if (m_status == SOCKET_STATUS_REGISTERED)  
    {
        Json_de json_msg  = m_andruav_message.generateJSONMessage (message_routing, m_party_id, target_name, command_type, msg);
        return json_msg.dump();
    } 

    return "";
}       


/**
 * @details Sends Andruav Command to Communication Server
 *  *_GCS_: broadcast to GCS.
 *  *_AGN_: broadcast to vehicles only.
 *  *_GD_: broadcast to all..
 *  *null: means send to all units if sender is GCS, and if sender is drone means send to all GCS.
 * @param target_party_id party_id of a target or can be null or _GD_, _AGN_, _GCS_
 * @param command_type 
 * @param bmsg 
 * @param bmsg_length
 */
void CAndruavCommServerLocal::API_sendBinaryCMD (const std::string& target_party_id, const int command_type, const char * bmsg, const uint64_t bmsg_length, const Json_de& message_cmd)
{
    static std::mutex g_i_mutex; 

    const std::lock_guard<std::mutex> lock(g_i_mutex);
    
    if (m_status != SOCKET_STATUS_REGISTERED) return ;
    const auto cwsa = std::atomic_load(&_cwsa_session);
    if (!cwsa)  return ;

    #ifdef DDEBUG_MSG        
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "API_sendCMD " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    std::string message_routing;
    if (target_party_id.empty() == false)
    {
        message_routing = CMD_COMM_INDIVIDUAL;
    }
    else
    {
        message_routing = CMD_COMM_GROUP;
    }

    
        
    Json_de json  = m_andruav_message.generateJSONMessage (message_routing, m_party_id, target_party_id, command_type, message_cmd);
    std::string json_msg = json.dump();
    char * msg_ptr = new char[json_msg.length() + 1 + bmsg_length];
    strcpy(msg_ptr,json_msg.c_str());
    msg_ptr[json_msg.length()] = 0;
    memcpy(&msg_ptr[json_msg.length()+1], bmsg, bmsg_length);
    if (cwsa) 
    {
        COutMeta meta;
        meta.mt = command_type;
        meta.target = target_party_id;
        cwsa->writeBinary(msg_ptr, json_msg.length() + 1 + bmsg_length, meta);
    }

    delete[] msg_ptr;
    
}


/**
* @brief 
*  Send  message to communication server by calling API_sendCMD or API_sendBinaryCMD
* 
* @param full_message : full message received from module including the header JSON part before the binary.
* @param full_message_length 
* @param is_system 
* @param is_binary 
* @param target_id 
* @param msg_type : i.e. Message ID
* @param msg_cmd : Message ID Parameters... i.e. JSOM command of the message
*/
void CAndruavCommServerLocal::sendMessageToCommunicationServer (const char * full_message, const std::size_t full_message_length, const bool &is_system, const bool &is_binary, const std::string &target_id, const int msg_type, const Json_de &msg_cmd )
{
    if (is_binary)
    {
        // Search for char '0' and then the binary message is the bytes after it.
        // i.e. remove the text header of the ogirinal message.
        // the command part already exists in msg_cmd.
        const std::size_t first_string_length = strlen (full_message);
        std::size_t binary_length = full_message_length - first_string_length;
            
        API_sendBinaryCMD(target_id, msg_type, &full_message[first_string_length+1], binary_length-1, msg_cmd);
    }
    else if (is_system)
    {
        // Send message to Communication Server to be processed by Communication Server as this is a system message.
        API_sendSystemMessage(msg_type, msg_cmd);    
    }
    else 
    {
        // Send message to other parties via Communication Server.
        API_sendCMD(target_id, msg_type, msg_cmd);            
    }
}




void CAndruavCommServerLocal::reconnectToCommServer(const std::string server_ip, const std::string server_port, const std::string key)
{
        
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "LWS Module:" << _LOG_CONSOLE_TEXT << "Set Communication Line " << _ERROR_CONSOLE_BOLD_TEXT_ <<  " Switched to Comm Server " << _LOG_CONSOLE_TEXT <<  " IP: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << server_ip << _NORMAL_CONSOLE_TEXT_ << std::endl;
            
    CAndruavFacade::getInstance().API_sendCommunicationLineStatus(std::string(), false);

    m_host = server_ip;
    m_port = server_port;
    m_party_id = de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;
    m_key = key;
    m_url_param = "/";
    m_exit = false;
    isLocalCommServer(true);        
    // Create detached thread - no need for global variable since we detach immediately
    std::thread([this]() { 
        try
        {
            std::this_thread::sleep_for(std::chrono::seconds(1)); // wall-clock: wait for the message to be sent on a real socket
                    
            //uninit(true);
                
            // if (m_on_off_delay != 0)
            // {
            //     std::this_thread::sleep_for(std::chrono::seconds(m_on_off_delay));
            //     std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "LWS Module:" << _LOG_CONSOLE_TEXT << "Set Communication Line " << _ERROR_CONSOLE_BOLD_TEXT_ <<  " Restart" <<  _NORMAL_CONSOLE_TEXT_ << std::endl;
                    
            //     // re-enable.
            //     m_exit = false;
            // }
        }
        catch (const std::system_error& e)
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "LWS Module:" << _LOG_CONSOLE_TEXT << "Set Communication Line " << _ERROR_CONSOLE_BOLD_TEXT_ <<  " EXCEPTION: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
    }).detach();
}
