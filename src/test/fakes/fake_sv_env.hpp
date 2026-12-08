#ifndef TEST_FAKES_FAKE_SV_ENV_HPP
#define TEST_FAKES_FAKE_SV_ENV_HPP

/**
 * @file fake_sv_env.hpp
 * @brief MP-0447: the observable surface of the test-only collaborators
 *        linked into the sv-shell harness. fake_sv_env.cpp defines the
 *        extern singleton methods CSupervisor calls (module bus, comm
 *        server, units, config, capabilities, mission store); this
 *        header is what the test program reads and steers.
 *
 *        No sockets, no FC, no config file on disk - every answer comes
 *        from the globals below. reset() puts them back to the default
 *        "one copter unit, no modules" environment between cases.
 */

#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

namespace sv_fake
{

/// one recorded outbound message (bus send, server send or module send)
struct RecordedSend
{
    int message_type = 0;          ///< ANDRUAV message type
    std::string routing;           ///< sender_module_key / target / owner key
    Json_de cmd;                   ///< the ms/cmd payload ({} when absent)
    std::string raw;               ///< the wire text for bus sends
};

struct RecordedTurnOff
{
    bool on_off = false;
    uint32_t duration_seconds = 0;
};

struct RecordedReconnect
{
    std::string server_ip;
    std::string server_port;
    std::string key;
};

/// guards every shared recorder + table below - the supervisor tick
/// thread pushes while the test thread reads
extern std::mutex g_lock;

extern std::vector<RecordedSend> bus_sends;      ///< processIncommingServerMessage
extern std::vector<RecordedSend> module_sends;   ///< sendIntermoduleToModule / forwardCommandsToModules
extern std::vector<RecordedSend> server_sends;   ///< CAndruavCommServerManager::API_sendCMD
extern std::vector<RecordedSend> operator_events;///< forwardOperatorEventToOwner
extern std::vector<std::string>  errors;         ///< API_sendErrorMessage descriptions
extern std::vector<std::string>  parses;         ///< CAndruavParser calls
extern std::vector<int64_t>      pings;          ///< API_pingServer burst ids
extern std::vector<RecordedTurnOff> comm_turn_offs;     ///< CAndruavCommServerBase::turnOnOff
extern std::vector<RecordedReconnect> local_reconnects; ///< reconnectToCommServer

extern Json_de config;                            ///< CConfigFile::GetConfigJSON
extern std::set<std::string> alive_classes;       ///< hasAliveModuleOfClass
extern std::map<std::string, std::vector<std::string>> alive_ids;
extern std::map<std::string, std::string> cap_owner;  ///< ns -> owning module
extern std::map<std::string, Json_de> cap_adverts;    ///< ns -> advert object
extern int congestion;                                ///< getCongestionLevel
extern std::vector<std::function<void(int)>> congestion_listeners;

/// back to the default environment (keeps the config paths the test set)
void reset ();

/// first bus send whose cmd["a"] == action - a copy under the lock
/// (nullopt when none; the vectors cannot dangle into the caller)
std::optional<RecordedSend> findBusAction (const std::string& action);

/// last server send carrying an "st" field - a copy under the lock
std::optional<Json_de> lastStatus ();

} // namespace sv_fake

#endif
