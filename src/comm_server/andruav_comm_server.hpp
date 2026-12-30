#ifndef ANDRUAV_COMM_SERVER_H_
#define ANDRUAV_COMM_SERVER_H_

#include <memory>
#include <vector>
#include <atomic>

#include "andruav_unit.hpp"
#include "andruav_comm_ws.hpp"
#include "andruav_comm_server_base.hpp" // Include the base class header
#include "../global.hpp"

namespace de
{
namespace andruav_servers
{
    class CAndruavCommServer : public CCallBack_WSASession, public CAndruavCommServerBase
    {
    public:
        static CAndruavCommServer& getInstance()
        {
            static CAndruavCommServer instance;
            return instance;
        };

    private:
        CAndruavCommServer() : CAndruavCommServerBase() // Call the base class constructor
        {
        }

        CAndruavCommServer(CAndruavCommServer const&) = delete;
        void operator=(CAndruavCommServer const&) = delete;

    public:
        ~CAndruavCommServer() override = default;

    public:
        void start() override;
        void connect() override;
        void uninit(const bool exit) override;
        
        void onSocketError() override;
        void onBinaryMessageRecieved(const char* message, const std::size_t datalength) override;
        void onTextMessageRecieved(const std::string& jsonMessage) override;

    public:
        void API_pingServer() override;
        /// P4A-07 (CLOCK.md T2): a ping carrying the mono send stamp
        /// "tm" and the burst id "b" - the pong echoes both + the
        /// server's "ts" for the fleet clock's min-RTT sample pick
        void API_pingServer(const int64_t burst_id);
        void API_sendSystemMessage(const int command_type, const Json_de& msg) const override;
        void API_sendCMD(const std::string& target_name, const int command_type, const Json_de& msg) override;
        /// TASK-07: send with explicit queue metadata - class/key/finalize
        /// (the bus's deferred build arrives through this overload)
        void API_sendCMD(const std::string& target_name, const int command_type, const Json_de& msg, const COutMeta& meta);
        std::string API_sendCMDDummy(const std::string& target_name, const int command_type, const Json_de& msg) override;
        // AN-0301: the same frame for the module bus while no server link is
        // registered - stamped with the unit's own party id, which exists
        // before any login (de_comm.local).
        std::string API_sendCMDDummyBus(const std::string& target_name, const int command_type, const Json_de& msg);
        void API_sendBinaryCMD(const std::string& target_party_id, const int command_type, const char* bmsg, const uint64_t bmsg_length, const Json_de& message_cmd) override;
        void sendMessageToCommunicationServer(const char* full_message, const std::size_t full_message_length, const bool& is_system, const bool& is_binary, const std::string& target_id, const int msg_type, const Json_de& msg_cmd) override;

    public:
        /**
         * @brief monotonic timestamp (usec) of the last comm message written to the server.
         * Used by the scheduler to send the ID keepalive only when the link is idle.
         */
        uint64_t getLastSendTime() const { return m_last_send_time.load(); }
        /// TASK-07: the session's congestion level while REGISTERED, else 0
        int getCongestionLevel() const;
        /// TASK-07: queue snapshot for the 1087 status + the change log
        CWSASession::DeOutQueueStats queueStats() const;
        /// TASK-07: forward the manager's 1 Hz tick to the session meter
        void tickOutbound(const int64_t now_ms);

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
        std::atomic<uint64_t> m_last_send_time {0};
    };
}
}

#endif