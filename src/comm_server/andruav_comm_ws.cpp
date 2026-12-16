#include <memory>
#include <thread>
#include <openssl/ssl.h> // Include the OpenSSL header for SSL/TLS functions
#include <openssl/err.h>
#include "../global.hpp"
#include "../de_common/helpers/colors.hpp"
#include "andruav_comm_ws.hpp"
#include "../de_common/de_platform/de_clock.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"
#include <boost/beast/websocket.hpp>
#include <boost/asio.hpp>

#include <plog/Log.h>
#include "plog/Initializers/RollingFileInitializer.h"

using Json_de = nlohmann::json;


using tcp = boost::asio::ip::tcp;
namespace websocket = boost::beast::websocket;

void de::andruav_servers::CWSASession::run()
{
    try
    {
        // Resolve the host and port
        tcp::resolver::results_type endpoints = resolver_.resolve(host_, port_);
        if (endpoints.empty())
        {
            PLOG(plog::error) << "Failed to resolve endpoint: " << host_ << ":" << port_;
            m_connected.store(false);
            m_callback.onSocketError(); // Notify of initial connection failure
            return;
        }

        // Connect to the server
        auto ep = net::connect(get_lowest_layer(ws_), endpoints);
        m_connected.store(true);
        PLOG(plog::info) << "Connected to " << host_ << ":" << port_;

        // Perform the SSL handshake
        ws_.next_layer().handshake(ssl::stream_base::client);

        // Set SNI Hostname
        if (!SSL_set_tlsext_host_name(ws_.next_layer().native_handle(), host_.c_str()))
        {
            boost::system::error_code ec;
            int ssl_error = SSL_get_error(ws_.next_layer().native_handle(), 0);
            PLOG(plog::error) << "SSL error setting SNI: " << ERR_error_string(ssl_error, nullptr);
            m_connected.store(false);
            m_callback.onSocketError();
            return;
        }

        // Set WebSocket headers (User-Agent and permessage-deflate)
        ws_.set_option(websocket::stream_base::decorator(
            [](websocket::request_type& req)
            {
                req.set(http::field::user_agent,
                    std::string(BOOST_BEAST_VERSION_STRING) + " websocket-client");
                req.set(http::field::sec_websocket_extensions, "permessage-deflate");
            }));

        // Perform the WebSocket handshake
        beast::error_code ec;
        ws_.handshake(host_, url_param_, ec);
        if (ec)
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "WebSocket handshake failed: " << ec.message() << _NORMAL_CONSOLE_TEXT_ << std::endl;
            PLOG(plog::error) << "WebSocket handshake failed: " << ec.message();
            m_connected.store(false);
            m_callback.onSocketError();
            return;
        }
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "WebSocket handshake successful" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::info) << "WebSocket handshake successful, compression: " << (ws_.got_text() ? "text" : "binary");

        // Security item 2.1: if auth-frame mode is enabled, send the de_auth
        // frame as the first WS message and wait for the de_auth_ack before
        // starting the receiver thread. Credentials are kept out of the URL
        // query string (which leaks into proxy/access logs).
        if (m_use_auth_frame)
        {
            std::cout << _INFO_CONSOLE_TEXT << "Sending auth frame (party_id=" << m_auth_party_id << ")..." << _NORMAL_CONSOLE_TEXT_ << std::endl;
            sendAuthFrame();
            if (!waitForAuthAck())
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Auth frame rejected or timed out" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                PLOG(plog::error) << "Auth frame rejected or timed out";
                m_connected.store(false);
                m_callback.onSocketError();
                return;
            }
            std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Auth frame accepted by server" << _NORMAL_CONSOLE_TEXT_ << std::endl;
            PLOG(plog::info) << "Auth frame accepted by server";
        }

        // Start the io thread: it owns the stream from here on - the read
        // loop and the queued writes all run on it
        m_work = std::make_unique<net::executor_work_guard<net::io_context::executor_type>>(
            net::make_work_guard(m_ioc));
        net::post(m_ioc, [this]() { doRead(); });
        m_thread_receiver = std::thread{[this]() {
            receive_message();
        }};
    }
    catch (const std::exception& e)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Error during connection setup: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::error) << "Error during connection setup: " << e.what();
        m_connected.store(false);
        m_callback.onSocketError();
        return;
    }
}

void de::andruav_servers::CWSASession::receive_message()
{
    try
    {
        m_ioc.run();
    }
    catch (const std::exception& ex) {
        PLOG(plog::error) << "Exception in the websocket io loop: " << ex.what();
    }
    catch (...) {
        PLOG(plog::error) << "Unknown exception in the websocket io loop.";
    }
    m_connected.store(false);
    m_callback.onSocketClosed(); // Notify when the receive loop ends
}


void de::andruav_servers::CWSASession::doRead()
{
    ws_.async_read(m_rbuf, [this](beast::error_code ec, std::size_t)
    {
        if (ec) {
            if (ec == beast::websocket::error::closed) {
                PLOG(plog::info) << "WebSocket connection closed by the server.";
                std::cout <<  "WebSocket connection closed by the server." << std::endl;
            } else if (ec == boost::asio::error::timed_out) {
                PLOG(plog::warning) << "WebSocket read timeout.";
                std::cout <<  "WebSocket read timeout." << std::endl;
            } else if (ec == boost::asio::error::connection_reset) {
                PLOG(plog::warning) << "Connection reset by peer.";
                std::cout << "Connection reset by peer." << std::endl;
            } else if (ec == boost::asio::error::eof) {
                PLOG(plog::info) << "End of file reached on WebSocket.";
                std::cout << "WebSocket connection closed by the server." << std::endl;
            } else if (ec == boost::asio::error::operation_aborted) {
                PLOG(plog::info) << "WebSocket read operation aborted (likely due to closing).";
                std::cout << "WebSocket read operation aborted (likely due to closing)." << std::endl;
            } else {
                PLOG(plog::error) << "WebSocket read error: " << ec.message();
                std::cout <<  "WebSocket read error: " << ec.message() << std::endl;
            }
            stopIo();
            return;
        }

        try
        {
            std::ostringstream os;
            os << beast::make_printable(m_rbuf.data());
            std::string output = os.str();

            #ifdef DEBUG
            #ifdef DEBUG_MSG
            std::cout << "Received message: " << m_rbuf.size() << ":" << output << std::endl;
            #endif
            #endif

            if (ws_.got_binary())
            {
                m_callback.onBinaryMessageRecieved(output.c_str(), m_rbuf.size());
            }
            else
            {
                m_callback.onTextMessageRecieved(output);
            }
        }
        catch (const std::exception& ex) {
            PLOG(plog::error) << "Exception while handling a received message: " << ex.what();
        }
        catch (...) {
            PLOG(plog::error) << "Unknown exception while handling a received message.";
        }

        m_rbuf.consume(m_rbuf.size());
        if (m_connected.load()) doRead();
        else stopIo();
    });
}


int64_t de::andruav_servers::CWSASession::monoNowMs ()
{
    // GL-0192: the sim clock seam - same base as CSupervisor::nowMs.
    return static_cast<int64_t>(de::clock::simNowUsec() / 1000);
}


void de::andruav_servers::CWSASession::setOutboundConfig (const DeOutboundConfig& cfg)
{
    m_outq.setConfig(cfg);
    m_meter.setConfig(cfg);
}


void de::andruav_servers::CWSASession::sampleCongestion (const int64_t now_ms)
{
    const DeOutboundConfig cfg = m_outq.config();
    double fill = 0;
    if (cfg.max_bytes > 0 && cfg.max_messages > 0)
        fill = 100.0 * std::max(
            (double) m_outq.bytes() / (double) cfg.max_bytes,
            (double) m_outq.size() / (double) cfg.max_messages);
    const int lvl = m_meter.update(now_ms, fill, m_outq.headAge(now_ms));
    m_congestion_level.store(lvl);
    m_last_fill_pct.store(fill);
    m_last_sojourn_ms.store(m_meter.lastSojournMs());
}


int de::andruav_servers::CWSASession::congestionLevel () const
{
    return m_congestion_level.load();
}


de::andruav_servers::CWSASession::DeOutQueueStats
de::andruav_servers::CWSASession::queueStats () const
{
    DeOutQueueStats s;
    s.size = m_outq.size();
    s.bytes = m_outq.bytes();
    s.critical_len = m_outq.criticalSize();
    s.dropped_critical = m_outq.dropped(DeOutClass::CRITICAL);
    s.dropped_must = m_outq.dropped(DeOutClass::MUST_DELIVER);
    s.dropped_latest = m_outq.dropped(DeOutClass::LATEST_WINS);
    s.coalesced = m_outq.coalesced();
    s.deduped = m_outq.deduped();
    s.level = m_congestion_level.load();
    s.fill_pct = m_last_fill_pct.load();
    s.sojourn_ms = m_last_sojourn_ms.load();
    return s;
}


void de::andruav_servers::CWSASession::tickOutbound (const int64_t now_ms)
{
    if (!m_connected.load()) return;
    net::post(m_ioc, [this, now_ms]()
    {
        sampleCongestion(now_ms);
    });
}


/**
 * TASK-07: push the entry on the caller thread (the queue is
 * thread-safe), then kick the io thread. An entry pops later, runs its
 * deferred finalize and records the sojourn into the meter.
 */
de::andruav_servers::DeOutPushResult
de::andruav_servers::CWSASession::enqueue(std::string&& data, const bool binary, const COutMeta& meta)
{
    if (!m_connected.load()) return DeOutPushResult::DROPPED_SELF;
    const DeOutboundConfig cfg = m_outq.config();
    DeOutEntry e;
    e.data = std::move(data);
    e.binary = binary;
    e.mt = meta.mt;
    e.cls = meta.cls >= 0 ? (DeOutClass) meta.cls
                        : deClassify(meta.mt, meta.is_system, cfg);
    deResolveKeyMode(cfg, e.cls, meta, binary, e.key, e.mode);
    e.finalize = meta.finalize;
    e.enqueued_ms = monoNowMs();
    const DeOutPushResult r = m_outq.push(std::move(e));
    if (r != DeOutPushResult::ACCEPTED && r != DeOutPushResult::COALESCED)
        return r;
    net::post(m_ioc, [this]()
    {
        if (!m_connected.load()) return;
        sampleCongestion(monoNowMs());
        if (!m_writing) doWrite();
    });
    return r;
}


void de::andruav_servers::CWSASession::doWrite()
{
    for (;;)
    {
        int64_t sojourn_ms;
        if (!m_outq.pop(m_inflight, monoNowMs(), sojourn_ms))
        {
            m_writing = false;
            if (!m_connected.load()) m_outq.clear();
            return;
        }
        // late binding on the io thread: a 1090 past its TTL is dropped
        // here and never reaches the wire
        if (!m_inflight.finalize || m_inflight.finalize(m_inflight.data))
            break;
    }
    m_writing = true;
    const int64_t enqueued_ms = m_inflight.enqueued_ms;
    const bool was_binary = m_inflight.binary;
    ws_.binary(m_inflight.binary);
    ws_.async_write(net::buffer(m_inflight.data), [this, enqueued_ms, was_binary](beast::error_code ec, std::size_t)
    {
        if (ec)
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "WebSocket Disconnected with Communication Server on "
                      << (was_binary ? "writeBinary: " : "writeText: ") << ec.message() << _NORMAL_CONSOLE_TEXT_ << std::endl;
            PLOG(plog::error) << "WebSocket Disconnected with Communication Server on "
                              << (was_binary ? "writeBinary: " : "writeText: ") << ec.message();
            m_writing = false;
            const bool was_connected = m_connected.load();
            stopIo();
            if (was_connected) m_callback.onSocketError();
            return;
        }
        const int64_t now_ms = monoNowMs();
        const int64_t sojourn_ms = now_ms > enqueued_ms ? now_ms - enqueued_ms : 0;
        m_meter.noteWrite(now_ms, sojourn_ms);
        sampleCongestion(now_ms);
        if (m_connected.load() && m_outq.size() > 0) doWrite();
        else
        {
            m_writing = false;
            if (!m_connected.load()) m_outq.clear();
        }
    });
}


/**
 * io thread only: drop the link. Closing the TCP socket aborts the
 * pending async read/write (their handlers run with operation_aborted)
 * and, with the work guard gone, m_ioc.run() returns.
 */
void de::andruav_servers::CWSASession::stopIo()
{
    m_connected.store(false);
    beast::error_code ec;
    auto& sock = get_lowest_layer(ws_);
    if (sock.is_open())
    {
        sock.shutdown(tcp::socket::shutdown_both, ec);
        sock.close(ec);
    }
    // an async_write in flight still reads m_inflight.data - its handler
    // (aborted by the close) drops the queue; clearing it here freed the
    // buffer under the write
    if (!m_writing) m_outq.clear();
    m_meter.reset();
    m_congestion_level.store(0);
    m_last_fill_pct.store(0);
    m_last_sojourn_ms.store(0);
    m_work.reset();
}



/**
 * Security item 2.1: send the de_auth frame as the first WS message after
 * the handshake. The frame carries the session auth key (f), party ID (s)
 * and actor type (at) out of the URL query string.
 *
 * Frame format: {"ty":"s","mt":"de_auth","f":"<key>","s":"<partyID>","at":"<actorType>"}
 */
void de::andruav_servers::CWSASession::sendAuthFrame()
{
    Json_de authFrame = {
        {"ty", "s"},
        {"mt", "de_auth"},
        {"f", m_auth_key},
        {"s", m_auth_party_id},
        {"at", m_auth_actor_type}
    };
    const std::string frameText = authFrame.dump();

    beast::error_code ec;
    ws_.binary(false);
    ws_.write(boost::asio::buffer(frameText), ec);
    if (ec)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to send auth frame: " << ec.message() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::error) << "Failed to send auth frame: " << ec.message();
    }
    else
    {
        std::cout << _INFO_CONSOLE_TEXT << "Auth frame sent: " << frameText << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::info) << "Auth frame sent (party_id=" << m_auth_party_id << ")";
    }
}

/**
 * Security item 2.1: synchronously wait for the de_auth_ack frame from the
 * server. The server may send other messages (e.g. OK:connected) before or
 * after the ack. Non-auth messages are dispatched to the callback so they
 * are not lost. Returns true if the ack is "ok", false on rejection, read
 * error, or parse failure.
 *
 * Ack format: {"ty":"s","mt":"de_auth_ack","r":"ok"}
 *             {"ty":"s","mt":"de_auth_ack","r":"fail","em":"<reason>"}
 */
bool de::andruav_servers::CWSASession::waitForAuthAck()
{
    while (true)
    {
        beast::flat_buffer buffer;
        beast::error_code ec;
        ws_.read(buffer, ec);

        if (ec)
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Auth ack: read error: " << ec.message() << _NORMAL_CONSOLE_TEXT_ << std::endl;
            PLOG(plog::error) << "Auth ack read error: " << ec.message();
            return false;
        }

        std::ostringstream os;
        os << beast::make_printable(buffer.data());
        const std::string text = os.str();
        std::cout << _INFO_CONSOLE_TEXT << "Auth ack: message received: " << text << _NORMAL_CONSOLE_TEXT_ << std::endl;

        try
        {
            Json_de msg = Json_de::parse(text);
            // Check if this is the de_auth_ack we are waiting for.
            // mt can be a string ("de_auth_ack") or a number (system msgs),
            // so use is_string() before comparing.
            const bool isAck = msg.value("ty", "") == "s"
                && msg.contains("mt")
                && msg["mt"].is_string()
                && msg["mt"].get<std::string>() == "de_auth_ack";
            if (isAck)
            {
                const std::string result = msg.value("r", "");
                if (result == "ok")
                {
                    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Auth ack: OK" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                    return true;
                }
                const std::string reason = msg.value("em", "auth rejected");
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Auth ack: rejected: " << reason << _NORMAL_CONSOLE_TEXT_ << std::endl;
                PLOG(plog::error) << "Auth frame rejected: " << reason;
                return false;
            }

            std::cout << _INFO_CONSOLE_TEXT << "Auth ack: not ack, dispatching to callback" << _NORMAL_CONSOLE_TEXT_ << std::endl;
            // Not the auth ack — dispatch to the callback so the message
            // is not lost (e.g. OK:connected, which sets REGISTERED status).
            if (ws_.got_binary())
            {
                m_callback.onBinaryMessageRecieved(text.c_str(), text.size());
            }
            else
            {
                m_callback.onTextMessageRecieved(text);
            }
        }
        catch (const std::exception& e)
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Auth ack: JSON parse error: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
            PLOG(plog::error) << "Auth ack: JSON parse error: " << e.what();
            return false;
        }
    }
}



void de::andruav_servers::CWSASession::close(beast::websocket::close_code code)
{
    m_connected.store(false);
    try
    {
        // never touch the stream from a caller thread: hand the close to
        // the io thread (stopIo shuts the TCP socket, the pending read and
        // write abort and the io loop ends). Before the io thread exists
        // (a failed connect) nothing else uses the socket.
        if (m_thread_receiver.joinable() && !m_ioc.stopped())
        {
            net::post(m_ioc, [this]() { stopIo(); });
        }
        else
        {
            beast::error_code ec;
            auto& sock = get_lowest_layer(ws_);
            if (sock.is_open())
            {
                sock.shutdown(tcp::socket::shutdown_both, ec);
                sock.close(ec);
            }
        }
        PLOG(plog::info) << "WebSocket closed (socket shutdown, code "
                         << static_cast<int>(code) << ")";
    }
    catch (const std::exception& ex) {
        PLOG(plog::error) << "Caught std::exception during close: " << ex.what();
    }
    catch (...) {
        PLOG(plog::error) << "Caught unknown exception during close.";
    }
}

void de::andruav_servers::CWSASession::close()
{
    close(websocket::close_code::normal);
}

de::andruav_servers::DeOutPushResult
de::andruav_servers::CWSASession::writeText (const std::string& message)
{
    // legacy callers classify as must_deliver by default
    return enqueue(std::string(message), false, COutMeta{});
}

de::andruav_servers::DeOutPushResult
de::andruav_servers::CWSASession::writeText (const std::string& message, const COutMeta& meta)
{
    return enqueue(std::string(message), false, meta);
}

de::andruav_servers::DeOutPushResult
de::andruav_servers::CWSASession::writeBinary (const char * bmsg, const int& length)
{
    if (bmsg == nullptr || length <= 0) return DeOutPushResult::DROPPED_SELF;
    return enqueue(std::string(bmsg, (size_t) length), true, COutMeta{});
}

de::andruav_servers::DeOutPushResult
de::andruav_servers::CWSASession::writeBinary (const char * bmsg, const int& length, const COutMeta& meta)
{
    if (bmsg == nullptr || length <= 0) return DeOutPushResult::DROPPED_SELF;
    return enqueue(std::string(bmsg, (size_t) length), true, meta);
}

void de::andruav_servers::CWSASession::shutdown ()
{
    close(); // Initiate a graceful close
    try {
        const std::lock_guard<std::mutex> lock(m_join_mutex);
        // a callback running on the io thread may end up here - it cannot
        // join itself; the loop ends on its own once stopIo has run
        if (m_thread_receiver.joinable() &&
            m_thread_receiver.get_id() != std::this_thread::get_id()) {
            m_thread_receiver.join(); // Wait for the receiver thread to finish
            PLOG(plog::info) << "Receiver thread joined.";
        }
    }
    catch (const std::system_error& e) {
        PLOG(plog::error) << "Error joining thread during shutdown: " << e.what();
    }
}


std::unique_ptr<de::andruav_servers::CWSASession> de::andruav_servers::CWSAProxy::run1(char const* host, char const* port, char const* url_param, CCallBack_WSASession &callback)
{
    // Create a WebSocket client and connect to the server
    std::unique_ptr<de::andruav_servers::CWSASession> ptr = std::make_unique<de::andruav_servers::CWSASession>(io_context_1, std::string(host), std::string(port), std::string(url_param),callback);
    ptr.get()->run();
    return ptr;
}

std::unique_ptr<de::andruav_servers::CWSASession> de::andruav_servers::CWSAProxy::run2(char const* host, char const* port, char const* url_param, CCallBack_WSASession &callback)
{
    // Create a WebSocket client and connect to the server
    std::unique_ptr<de::andruav_servers::CWSASession> ptr = std::make_unique<de::andruav_servers::CWSASession>(io_context_2, std::string(host), std::string(port), std::string(url_param),callback);
    ptr.get()->run();
    return ptr;
}

/**
 * Security item 2.1: run1 with auth-frame support. Credentials are sent as
 * a de_auth frame after the WS handshake instead of in the URL query string.
 */
std::unique_ptr<de::andruav_servers::CWSASession> de::andruav_servers::CWSAProxy::run1(char const* host, char const* port, char const* url_param, const std::string& auth_key, const std::string& party_id, const std::string& actor_type, CCallBack_WSASession &callback)
{
    std::unique_ptr<de::andruav_servers::CWSASession> ptr = std::make_unique<de::andruav_servers::CWSASession>(io_context_1, std::string(host), std::string(port), std::string(url_param),callback);
    ptr.get()->m_auth_key = auth_key;
    ptr.get()->m_auth_party_id = party_id;
    ptr.get()->m_auth_actor_type = actor_type;
    ptr.get()->m_use_auth_frame = true;
    ptr.get()->run();
    return ptr;
}

/**
 * Security item 2.1: run2 with auth-frame support. Credentials are sent as
 * a de_auth frame after the WS handshake instead of in the URL query string.
 */
std::unique_ptr<de::andruav_servers::CWSASession> de::andruav_servers::CWSAProxy::run2(char const* host, char const* port, char const* url_param, const std::string& auth_key, const std::string& party_id, const std::string& actor_type, CCallBack_WSASession &callback)
{
    std::unique_ptr<de::andruav_servers::CWSASession> ptr = std::make_unique<de::andruav_servers::CWSASession>(io_context_2, std::string(host), std::string(port), std::string(url_param),callback);
    ptr.get()->m_auth_key = auth_key;
    ptr.get()->m_auth_party_id = party_id;
    ptr.get()->m_auth_actor_type = actor_type;
    ptr.get()->m_use_auth_frame = true;
    ptr.get()->run();
    return ptr;
}