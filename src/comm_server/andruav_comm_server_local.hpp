#ifndef ANDRUAV_COMM_SERVER_LOCAL_H_
#define ANDRUAV_COMM_SERVER_LOCAL_H_

#include <memory>
#include <vector>
#include "andruav_unit.hpp"
#include "andruav_comm_ws.hpp"
#include "andruav_comm_server_base.hpp" // Include the base class header
#include "../global.hpp"

namespace de
{
namespace andruav_servers
{
    class CAndruavCommServerLocal : public std::enable_shared_from_this<CAndruavCommServerLocal>, public CCallBack_WSASession, public CAndruavCommServerBase
    {
    public:
        static CAndruavCommServerLocal& getInstance()
        {
            static CAndruavCommServerLocal instance;
            return instance;
        };

    private:
        CAndruavCommServerLocal() : CAndruavCommServerBase() // Call the base class constructor
        {
        }

        CAndruavCommServerLocal(CAndruavCommServerLocal const&) = delete;
        void operator=(CAndruavCommServerLocal const&) = delete;

    public:
        ~CAndruavCommServerLocal() override = default;

    public:
        void start() override;
        void start(const std::string comm_server_ip, const uint16_t comm_server_port, const std::string comm_server_key) override;
        void connect() override;
        void uninit(const bool exit) override;
        
        void onSocketError() override;
        void onBinaryMessageRecieved(const char* message, const std::size_t datalength) override;
        void onTextMessageRecieved(const std::string& jsonMessage) override;


    public:
        // Class Methods - Not Inherited from CAndruavCommServerBase
        void reconnectToCommServer(const std::string server_ip, const std::string server_port, const std::string key);
        
    public:
        void API_pingServer() override;
        /// P4A-07: same ping envelope as the main connection (tm + b)
        /// - this link does NOT feed the fleet clock (one source only)
        void API_pingServer(const int64_t burst_id);
        void API_sendSystemMessage(const int command_type, const Json_de& msg) const override;
        void API_sendCMD(const std::string& target_name, const int command_type, const Json_de& msg) override;
        /// TASK-07: send with explicit queue metadata - class/key/finalize
        /// (the bus's deferred build arrives through this overload)
        void API_sendCMD(const std::string& target_name, const int command_type, const Json_de& msg, const COutMeta& meta);
        std::string API_sendCMDDummy(const std::string& target_name, const int command_type, const Json_de& msg) override;
        void API_sendBinaryCMD(const std::string& target_party_id, const int command_type, const char* bmsg, const uint64_t bmsg_length, const Json_de& message_cmd) override;
        void sendMessageToCommunicationServer(const char* full_message, const std::size_t full_message_length, const bool& is_system, const bool& is_binary, const std::string& target_id, const int msg_type, const Json_de& msg_cmd) override;

        /// TASK-07: the session's congestion level while REGISTERED, else 0
        int getCongestionLevel() const;
        /// TASK-07: queue snapshot for the 1087 status + the change log
        CWSASession::DeOutQueueStats queueStats() const;
        /// TASK-07: forward the manager's 1 Hz tick to the session meter
        void tickOutbound(const int64_t now_ms);

        bool isLocalCommServer() const
        {
            return m_is_local_comm_server;
        }
        void isLocalCommServer(const bool is_local)
        {
            m_is_local_comm_server = is_local;
        }

    private:
        void startWatchDogThread() override;
        void connectToCommServer(const std::string& server_ip, const std::string& server_port, const std::string& key) override;

        
    private:
        de::andruav_servers::CWSAProxy& _cwsa_proxy = de::andruav_servers::CWSAProxy::getInstance();
        // shared + accessed only through std::atomic_load/store: the
        // watchdog thread, the senders and the main loop's reconnect all
        // reach the session; replacing a unique_ptr under them freed it
        // while the watchdog was inside shutdown() (double free)
        std::shared_ptr<de::andruav_servers::CWSASession> _cwsa_session;
        // shut-down sessions kept until no other thread holds them
        std::vector<std::shared_ptr<de::andruav_servers::CWSASession>> m_retired_sessions;

        CAndruavUnits& m_andruav_units = CAndruavUnits::getInstance();
        de::comm::CAndruavMessage& m_andruav_message = de::comm::CAndruavMessage::getInstance();

        bool m_is_local_comm_server = false;
    };
}
}

#endif