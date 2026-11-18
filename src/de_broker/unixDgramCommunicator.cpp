#include "unixDgramCommunicator.hpp"
#include "../de_common/de_databus/chunk_protocol.hpp"
#include "../de_common/helpers/colors.hpp"
#include <cstring>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <chrono>
#include <plog/Log.h>
#include <iostream>
#include <map>
#include <vector>
#include <algorithm>
#include <stdexcept>
#include <string>

namespace de {
namespace comm {

CUnixDgramCommunicator::~CUnixDgramCommunicator() {
    stop();
}

void CUnixDgramCommunicator::init(const char* socketPath, int chunkSize) {
    if (chunkSize <= 0)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Invalid chunk size (must be > 0): " << chunkSize << _NORMAL_CONSOLE_TEXT_ << std::endl;
        exit(EXIT_FAILURE);
    }

    m_chunkSize = chunkSize;
    
#ifdef DEBUG_UNIX
    std::cout << _INFO_CONSOLE_TEXT << "UnixDgramCommunicator::init - socket:" << socketPath << " chunkSize:" << chunkSize << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
    
    // Create communicator socket address
    memset(m_CommunicatorModuleAddress.get(), 0, sizeof(struct sockaddr_un));
    m_CommunicatorModuleAddress->sun_family = AF_UNIX;
    strncpy(m_CommunicatorModuleAddress->sun_path, socketPath, sizeof(m_CommunicatorModuleAddress->sun_path) - 1);
    
    // Ensure the parent directory of the socket path exists (mkdir -p).
    // bind() on AF_UNIX requires the containing directory to already exist;
    // it will not create it. This lets de_comm run without a pre-created
    // /run/de_comm.
    //
    // The broker binds a single shared socket: /run/de_comm/de_comm_broker.sock
    // (path hard-coded in de_modules_manager.cpp). Each module binds its own
    // unique file /run/de_comm/de_comm_<module_id>_<module_key>.sock — see
    // unixDgramClient.cpp. The parent dir is shared; concurrent mkdir() is
    // race-safe (first wins, rest get EEXIST). This block only creates the
    // directory tree, never the socket file itself.
    {
        std::string path(socketPath);
        std::size_t pos = path.find_last_of('/');
        if (pos != std::string::npos && pos > 0) {
            std::string parent = path.substr(0, pos);
            // Walk the path components and mkdir each one (mkdir -p semantics).
            std::size_t start = 0;
            while (true) {
                std::size_t next = parent.find('/', start + 1);
                std::string sub = (next == std::string::npos) ? parent : parent.substr(0, next);
                if (!sub.empty()) {
                    if (mkdir(sub.c_str(), 0775) == 0) {
#ifdef DEBUG_UNIX
                        std::cout << _INFO_CONSOLE_TEXT << "UnixDgrmCommunicator::init - created dir: " << sub << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
                    } else if (errno != EEXIST) {
                        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create socket dir '" << sub << "': " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
                    }
                }
                if (next == std::string::npos) break;
                start = next;
            }
        }
    }
    
    // Remove stale socket file if exists
    unlink(socketPath);
}

void CUnixDgramCommunicator::start() {
#ifdef DEBUG_UNIX
    std::cout << _INFO_CONSOLE_TEXT << "UnixDgramCommunicator::start - creating socket" << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
    // Create Unix domain socket
    m_SocketFD = socket(AF_UNIX, SOCK_DGRAM, 0);
    if (m_SocketFD < 0) {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create Unix socket: " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return;
    }
    
    // Bind to socket path
    if (bind(m_SocketFD, (struct sockaddr*)m_CommunicatorModuleAddress.get(), sizeof(struct sockaddr_un)) < 0) {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to bind Unix socket: " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        close(m_SocketFD);
        m_SocketFD = -1;
        return;
    }
    
#ifdef DEBUG_UNIX
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "UnixDgramCommunicator::start - socket bound to " << m_CommunicatorModuleAddress->sun_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
    
    startReceiver();
    
    m_started = true;
}

void CUnixDgramCommunicator::stop() {
#ifdef DEBUG_UNIX
    std::cout << _INFO_CONSOLE_TEXT << "UnixDgramCommunicator::stop called" << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
    if (!m_started) return;
    
    m_stopped_called = true;
    
    // Shutdown socket to unblock recvfrom() in receiver thread
    if (m_SocketFD >= 0) {
#ifdef DEBUG_UNIX
        std::cout << _INFO_CONSOLE_TEXT << "UnixDgramCommunicator::stop - shutting down socket" << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
        shutdown(m_SocketFD, SHUT_RDWR);
    }
    
    if (m_threadCreateUnixSocket.joinable()) {
        m_threadCreateUnixSocket.join();
    }
    
    if (m_SocketFD >= 0) {
        close(m_SocketFD);
        m_SocketFD = -1;
    }
    
    // Remove socket file
    unlink(m_CommunicatorModuleAddress->sun_path);
    
    m_started = false;
#ifdef DEBUG_UNIX
    std::cout << _INFO_CONSOLE_TEXT << "UnixDgramCommunicator::stop completed" << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
}

void CUnixDgramCommunicator::SendMsg(const char* message, const std::size_t datalength, struct sockaddr_un* module_address, int chunkSizeOverride) {
#ifdef DEBUG_UNIX
    std::cout << _INFO_CONSOLE_TEXT << "UnixDgramCommunicator::SendMsg - length:" << datalength << " to:" << module_address->sun_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

    std::lock_guard<std::mutex> lock(m_lock);

    const int effectiveChunkSize = (chunkSizeOverride > 0) ? chunkSizeOverride : m_chunkSize;

    try {
        int remainingLength = datalength;
        int offset = 0;
        uint16_t chunk_number = 0;

        while (remainingLength > 0) {
            int chunkLength = std::min(effectiveChunkSize, remainingLength);
            remainingLength -= chunkLength;
            
            // Create a new message with the chunk size + 2 * sizeof(uint8_t)
            char chunkMsg[chunkLength + 2 * sizeof(uint8_t)];

            // Prepare chunk header using shared helper
            chunk_protocol::prepareChunkHeader(chunk_number, (remainingLength == 0), 
                                              reinterpret_cast<uint8_t*>(chunkMsg));

#ifdef DEBUG_UNIX
            std::cout << "chunkNumber:" << chunk_number << " :chunkLength :" << chunkLength << std::endl;
#endif

            // Copy the chunk data into the message
            std::memcpy(chunkMsg + 2 * sizeof(uint8_t), message + offset, chunkLength);

            const int sent = sendto(m_SocketFD, chunkMsg, chunkLength + 2 * sizeof(uint8_t),
                MSG_CONFIRM, (const struct sockaddr*) module_address,
                sizeof(struct sockaddr_un));

            if (sent < 0) {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "sendto failed: " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
                break;
            }

#ifdef DEBUG_UNIX
            std::cout << _INFO_CONSOLE_TEXT << "sent " << sent << " bytes" << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

            if (remainingLength != 0)
            {
                // fast sending causes packet loss even on Unix domain sockets
                // (bounded SO_RCVBUF can overflow just like UDP).
                std::this_thread::sleep_for(std::chrono::milliseconds(10)); // wall-clock: bus socket pacing between chunks
            }

            offset += chunkLength;
            chunk_number++;
        }
    }
    catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
    }
}

void CUnixDgramCommunicator::startReceiver() {
    m_threadCreateUnixSocket = std::thread(&CUnixDgramCommunicator::InternalReceiverEntry, this);
}

void CUnixDgramCommunicator::InternalReceiverEntry() {
#ifdef DDEBUG        
    std::cout << __PRETTY_FUNCTION__ << " line:" << __LINE__ << "  " << _LOG_CONSOLE_TEXT << "DEBUG: InternalReceiverEntry" << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
    
    struct timeval tv;
    tv.tv_sec = 1;
    tv.tv_usec = 0;
    setsockopt(m_SocketFD, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof tv);

    struct sockaddr_un cliaddr;
    int n;
   
    // Reassembly state per source path. Limits below bound memory for a peer that never sends the terminator.
    struct ChunkState
    {
        std::vector<std::vector<uint8_t>> chunks;
        size_t bytes = 0;
        std::chrono::steady_clock::time_point lastSeen;
    };
    constexpr size_t MAX_CHUNKS_PER_SOURCE = 4096;
    constexpr size_t MAX_BYTES_PER_SOURCE = 4u * 1024u * 1024u;
    constexpr size_t MAX_SOURCES = 256;
    const std::chrono::seconds CHUNK_IDLE_TTL(30);
    std::map<std::string, ChunkState> receivedChunksBySource;
    // wall-clock: chunk-reassembly TTL bookkeeping, not sim timing
    auto lastSweep = std::chrono::steady_clock::now();  // wall-clock: chunk-reassembly TTL bookkeeping, not sim timing

    while (!m_stopped_called) {
        __socklen_t sender_address_size = sizeof(cliaddr);
        n = recvfrom(m_SocketFD, (char*)m_buffer, MAXLINE,
                MSG_WAITALL, (struct sockaddr*) &cliaddr, &sender_address_size);
        
#ifdef DEBUG_UNIX
        std::cout << _INFO_CONSOLE_TEXT << "UnixDgramCommunicator::recvfrom - received " << n << " bytes from " << cliaddr.sun_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
        
        // Sweep idle entries (recvfrom times out every second, so this runs even without traffic).
        {
            const auto now = std::chrono::steady_clock::now();  // wall-clock: chunk-reassembly TTL bookkeeping, not sim timing
            if (now - lastSweep >= std::chrono::seconds(1)) {
                lastSweep = now;
                for (auto it = receivedChunksBySource.begin(); it != receivedChunksBySource.end();) {
                    if (now - it->second.lastSeen > CHUNK_IDLE_TTL) {
                        PLOG(plog::warning) << "CUnixDgramCommunicator: idle chunk entry swept: " << it->first;
                        it = receivedChunksBySource.erase(it);
                    }
                    else ++it;
                }
            }
        }

        if (n > 0) {
            if (n < 2) {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Received packet too small: " << n << " bytes" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                continue;
            }

            // Parse chunk number using shared helper
            const uint16_t chunkNumber = chunk_protocol::parseChunkNumber(reinterpret_cast<uint8_t*>(m_buffer));
#ifdef DEBUG_UNIX        
            std::cout << "chunkNumber:" << chunkNumber << " :len :" << n << std::endl;
#endif
            if (chunkNumber == 0) {
                // clear any corrupted/incomplete packets
                receivedChunksBySource.erase(cliaddr.sun_path);
            }
            
            // Last packet is always equal to 0xFFFF regardless of its actual number.
            const bool end = chunk_protocol::isEndChunk(chunkNumber);

#ifdef DEBUG_UNIX
            std::cout << _INFO_CONSOLE_TEXT << "chunkNumber:" << chunkNumber << " end:" << end << " size:" << n << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

            // Store the received chunk in the map
            if (receivedChunksBySource.find(cliaddr.sun_path) == receivedChunksBySource.end()
                && receivedChunksBySource.size() >= MAX_SOURCES) {
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Chunk source table full (" << MAX_SOURCES << "), packet dropped" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                PLOG(plog::error) << "CUnixDgramCommunicator: chunk source table full, packet dropped";
                continue;
            }
            ChunkState& state = receivedChunksBySource[cliaddr.sun_path];
            state.lastSeen = std::chrono::steady_clock::now();  // wall-clock: chunk-reassembly TTL bookkeeping, not sim timing
            std::vector<std::vector<uint8_t>>& chunkVector = state.chunks;
            if (chunkVector.size() >= MAX_CHUNKS_PER_SOURCE || state.bytes + (n - 2) > MAX_BYTES_PER_SOURCE) {
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Chunk cap exceeded for source " << cliaddr.sun_path << ", entry dropped" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                PLOG(plog::error) << "CUnixDgramCommunicator: chunk cap exceeded for " << cliaddr.sun_path << ", entry dropped";
                receivedChunksBySource.erase(cliaddr.sun_path);
                continue;
            }
            chunkVector.emplace_back(m_buffer + 2 * sizeof(uint8_t), m_buffer + n);
            state.bytes += (n - 2);

            // Check if we have received all the chunks
            if (end) {
#ifdef DEBUG_UNIX
                std::cout << _INFO_CONSOLE_TEXT << "Reassembling " << chunkVector.size() << " chunks from " << cliaddr.sun_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
                // Reassemble chunks using shared helper
                std::vector<uint8_t> concatenatedData = chunk_protocol::reassembleChunks(chunkVector);
                concatenatedData.push_back(0);

#ifdef DEBUG_UNIX
                std::cout << _INFO_CONSOLE_TEXT << "Calling callback with " << concatenatedData.size() << " bytes" << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
                // Call the onReceive callback with the concatenated data
                if (m_callback != nullptr) {
                    m_callback->onReceive((const char*) concatenatedData.data(), concatenatedData.size(), &cliaddr);
                }

                // Drop the entry for the next set of chunks
                receivedChunksBySource.erase(cliaddr.sun_path);
            }
        }
        else {
#ifdef DEBUG_UNIX
            if (errno != EAGAIN && errno != EWOULDBLOCK) {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "recvfrom failed: " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
#endif
            if (m_stopped_called)
                break;
        }
    }

#ifdef DEBUG_UNIX
    std::cout << __PRETTY_FUNCTION__ << " line:" << __LINE__ << "  " << _LOG_CONSOLE_TEXT << "DEBUG: InternalReceiverEntry EXIT" << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
}

} // namespace comm
} // namespace de
