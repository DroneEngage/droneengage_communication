#ifndef ANDRUAV_COMM_SERVER_MANAGER_H_
#define ANDRUAV_COMM_SERVER_MANAGER_H_

#include <functional>
#include <vector>

#include "andruav_comm_server_local.hpp"
#include "andruav_comm_server.hpp"

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;


namespace de
{
  
    
namespace andruav_servers
{
    class CAndruavCommServerManager
    {
        public:
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            
            static CAndruavCommServerManager& getInstance()
            {
                static CAndruavCommServerManager instance;

                return instance;
            };

        public:
            CAndruavCommServerManager(CAndruavCommServerManager const&) = delete;
            void operator=(CAndruavCommServerManager const&) = delete;

        private:

            CAndruavCommServerManager()
            {
               
            };
    
        public:
            
            ~CAndruavCommServerManager (){};
            
        public:
            
            void sendMessageToCommunicationServer (const char * full_message, const std::size_t full_message_length, const bool &is_system, const bool &is_binary, const std::string &target_id, const int msg_type, const Json_de &msg_cmd );
            bool isOnline();
            /// status of the link actually in use: the local instance in
            /// local-server mode, the remote (auth) instance otherwise.
            /// The inactive singleton stays SOCKET_STATUS_FRESH.
            int getStatus() const;
            void turnOnOff(const bool on_off, const uint32_t duration_seconds);
            void turnOnOffLocal(const bool on_off, const uint32_t duration_seconds);
            void uninit(bool exit_mode);
            void API_sendCMD (const std::string& target_party_id, const int command_type, const Json_de& msg) const;
            /// TASK-07: send with queue metadata - the bus's deferred
            /// build (class/key/finalize) arrives through this overload
            void API_sendCMD (const std::string& target_party_id, const int command_type, const Json_de& msg, const COutMeta& meta) const;
            const std::string API_sendCMDDummy (const std::string& target_party_id, const int command_type, const Json_de& msg) const;

            /// TASK-07: max congestion level across the two sessions
            int getCongestionLevel () const;
            /// listeners fire from the manager's 1 Hz tick (main thread,
            /// never the io thread) when the max level changes
            void addCongestionListener (const std::function<void(int)>& fn);
            /// aggregated queue snapshot for the 1087 status
            struct COutQueueSnapshot
            {
                size_t critical_len = 0;      // max across sessions
                int64_t critical_dropped = 0; // sum across sessions
                int level = 0;                // max congestion level
            };
            COutQueueSnapshot queueStats () const;
            /// called from the 1 Hz block in main.cpp: samples the
            /// session meters, fires listeners + logs on a level change
            void tick ();

    private:
            std::vector<std::function<void(int)>> m_congestion_listeners;
            int m_last_congestion_level = 0;

    };
}
}

#endif