#ifndef ANDRUAV_COMM_WS_H_
#define ANDRUAV_COMM_WS_H_

#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <thread>         // std::thread
#include <atomic>
#include <deque>

#include <boost/beast/core.hpp>
#include <boost/beast/ssl.hpp>
#include <boost/beast/websocket.hpp>
#include <boost/beast/websocket/ssl.hpp>
#include <boost/asio/connect.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/ssl/stream.hpp>

#include "de_outbound_queue.hpp"

namespace beast = boost::beast;         // from <boost/beast.hpp>
namespace http = beast::http;           // from <boost/beast/http.hpp>
namespace websocket = beast::websocket; // from <boost/beast/websocket.hpp>
namespace net = boost::asio;            // from <boost/asio.hpp>
namespace ssl = boost::asio::ssl;       // from <boost/asio/ssl.hpp>
using tcp = boost::asio::ip::tcp;       // from <boost/asio/ip/tcp.hpp>


namespace de
{
namespace andruav_servers
{


class CCallBack_WSASession
{
    public:

    virtual void onBinaryMessageRecieved(const char * message, const std::size_t datalength)   {};                                                          
    virtual void onTextMessageRecieved(const std::string& JsonMessage)   {};                                                          
    virtual void onSocketClosed()                                   {}; 
    virtual void onSocketError ()                                   {};
    
};


class CWSASession
{
        public:
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern


            CWSASession(boost::asio::io_context& io_context, const std::string& host, const std::string& port, const std::string& url_param, CCallBack_WSASession &callback): io_context_(io_context), host_(host), port_(port), url_param_(url_param), resolver_(m_ioc), ws_(m_ioc, ssl_ctx_), m_callback (callback)
            {

            };

        public:

            ~CWSASession (){
                shutdown();
                // destroyed from its own io thread (the last reference
                // dropped inside a callback): it cannot join itself
                if (m_thread_receiver.joinable()) m_thread_receiver.detach();
            };

        public:

            void run();
            DeOutPushResult writeText (const std::string& message);
            DeOutPushResult writeText (const std::string& message, const COutMeta& meta);
            DeOutPushResult writeBinary (const char * bmsg, const int& length);
            DeOutPushResult writeBinary (const char * bmsg, const int& length, const COutMeta& meta);
            void receive_message();
            void close();
            void close(beast::websocket::close_code code);
            void shutdown ();

            // TASK-07: the parsed "outbound_queue" block - set once
            // right after creation (before producers send)
            void setOutboundConfig (const DeOutboundConfig& cfg);
            int congestionLevel () const;
            /// aggregate snapshot for the 1087 status + the change log
            struct DeOutQueueStats
            {
                size_t size = 0;
                size_t bytes = 0;
                size_t critical_len = 0;
                int64_t dropped_critical = 0;
                int64_t dropped_must = 0;
                int64_t dropped_latest = 0;
                int64_t coalesced = 0;
                int64_t deduped = 0;
                int level = 0;
                double fill_pct = 0;
                int64_t sojourn_ms = 0;
            };
            DeOutQueueStats queueStats () const;
            /// posted from the manager's 1 Hz tick - samples the meter
            void tickOutbound (const int64_t now_ms);

        private:
            void sendAuthFrame();
            bool waitForAuthAck();
            // every stream operation after the handshake runs on m_ioc's
            // single thread (m_thread_receiver): a beast/OpenSSL stream is
            // not thread-safe, and a blocking write from a caller thread
            // racing the blocking read corrupted the TLS records
            void doRead();
            void doWrite();
            DeOutPushResult enqueue(std::string&& data, const bool binary, const COutMeta& meta);
            void stopIo();
            /// io thread only: feed fill% + head age into the meter
            void sampleCongestion (const int64_t now_ms);
            static int64_t monoNowMs ();

        public:
            // Security item 2.1: auth-frame credentials (sent as first WS
            // message after handshake instead of in the URL query string).
            // Public so CWSAProxy::run1/run2 can set them before calling run().
            std::string m_auth_key;
            std::string m_auth_party_id;
            std::string m_auth_actor_type;
            bool m_use_auth_frame = true;

        private:
            std::atomic<bool> m_connected{false};
            boost::asio::io_context& io_context_;
            boost::asio::io_context m_ioc;
            const std::string host_;
            const std::string port_;
            const std::string url_param_;
            tcp::resolver resolver_;
            ssl::context ssl_ctx_{ssl::context::tlsv12_client};
            websocket::stream<beast::ssl_stream<tcp::socket>> ws_;
            std::thread m_thread_receiver;
            de::andruav_servers::CCallBack_WSASession &m_callback;
            std::mutex g_i_mutex_writeText, g_i_mutex_on_read;
            std::mutex m_join_mutex;        // watchdog + reconnect may both shut down

            // TASK-07: bounded class-aware queue + congestion meter.
            // The queue is thread-safe (producers push, io thread pops);
            // the meter + m_inflight + m_writing are io thread only.
            // The config lives inside the queue (setConfig is locked) so
            // a snapshot never races the io thread.
            CDeOutboundQueue   m_outq;
            CDeCongestionMeter m_meter;
            DeOutEntry         m_inflight;
            std::atomic<int>    m_congestion_level {0};
            std::atomic<double> m_last_fill_pct {0};
            std::atomic<int64_t> m_last_sojourn_ms {0};
            bool m_writing = false;         // io thread only
            beast::flat_buffer m_rbuf;      // io thread only
            std::unique_ptr<net::executor_work_guard<net::io_context::executor_type>> m_work;
};

class CWSAProxy
{
    public:
        
        //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
        static CWSAProxy& getInstance()
        {
            static CWSAProxy instance;

            return instance;
        };

    public:
        CWSAProxy(CWSAProxy const&) = delete;
        void operator=(CWSAProxy const&) = delete;

    private:

        CWSAProxy() 
        {
        };
    
    public:
            
        ~CWSAProxy (){};

    public:
        std::unique_ptr<de::andruav_servers::CWSASession> run1(char const* host, char const* port, char const* url_param, CCallBack_WSASession &callback);
        std::unique_ptr<de::andruav_servers::CWSASession> run2(char const* host, char const* port, char const* url_param, CCallBack_WSASession &callback);
        std::unique_ptr<de::andruav_servers::CWSASession> run1(char const* host, char const* port, char const* url_param, const std::string& auth_key, const std::string& party_id, const std::string& actor_type, CCallBack_WSASession &callback);
        std::unique_ptr<de::andruav_servers::CWSASession> run2(char const* host, char const* port, char const* url_param, const std::string& auth_key, const std::string& party_id, const std::string& actor_type, CCallBack_WSASession &callback);
        boost::asio::io_context io_context_1;
        boost::asio::io_context io_context_2;


    
};
        
};
};


#endif
