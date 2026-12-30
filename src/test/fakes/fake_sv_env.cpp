/**
 * @file fake_sv_env.cpp
 * @brief MP-0447: test-only collaborators for the CSupervisor shell.
 *
 *        The sv-shell test links the real supervisor TUs. Whatever the
 *        shell reaches outside its own code - the module bus, the comm
 *        servers, the unit registry, the config file, the capability
 *        registry and the mission store - is defined here as recording
 *        or stateless fakes. No socket is opened, no FC is needed and no
 *        config file is read; everything the shell sends lands in the
 *        sv_fake::* vectors for the test to assert on.
 *
 *        This file is TEST CODE ONLY - it never links into de_comm.
 */

#include "fake_sv_env.hpp"

#include "../../de_broker/de_modules_manager.hpp"
#include "../../de_broker/de_capability_registry.hpp"
#include "../../de_broker/udpCommunicator.hpp"
#include "../../de_broker/unixDgramCommunicator.hpp"
#include "../../comm_server/andruav_comm_server.hpp"
#include "../../comm_server/andruav_comm_server_local.hpp"
#include "../../comm_server/andruav_comm_server_manager.hpp"
#include "../../comm_server/andruav_facade.hpp"
#include "../../comm_server/andruav_parser.hpp"
#include "../../comm_server/andruav_unit.hpp"
#include "../../de_common/de_databus/configFile.hpp"
#include "../../de_common/de_databus/de_cpu_aggregator.hpp"

namespace sv_fake
{

std::mutex g_lock;

std::vector<RecordedSend> bus_sends;
std::vector<RecordedSend> module_sends;
std::vector<RecordedSend> server_sends;
std::vector<RecordedSend> operator_events;
std::vector<std::string>  errors;
std::vector<std::string>  parses;
std::vector<int64_t>      pings;
std::vector<RecordedTurnOff> comm_turn_offs;
std::vector<RecordedReconnect> local_reconnects;

Json_de config;
std::set<std::string> alive_classes;
std::map<std::string, std::vector<std::string>> alive_ids;
std::map<std::string, std::string> cap_owner;
std::map<std::string, Json_de> cap_adverts;
int congestion = 0;
std::vector<std::function<void(int)>> congestion_listeners;

void reset ()
{
    std::lock_guard<std::mutex> lock(g_lock);
    bus_sends.clear();
    module_sends.clear();
    server_sends.clear();
    operator_events.clear();
    errors.clear();
    parses.clear();
    pings.clear();
    comm_turn_offs.clear();
    local_reconnects.clear();
    alive_classes.clear();
    alive_ids.clear();
    cap_owner.clear();
    cap_adverts.clear();
    congestion = 0;
    congestion_listeners.clear();
}

std::optional<RecordedSend> findBusAction (const std::string& action)
{
    std::lock_guard<std::mutex> lock(g_lock);
    for (const RecordedSend& r : bus_sends)
        if (r.cmd.is_object() && r.cmd.value("a", "") == action)
            return r;
    return std::nullopt;
}

std::optional<Json_de> lastStatus ()
{
    std::lock_guard<std::mutex> lock(g_lock);
    for (auto it = server_sends.rbegin(); it != server_sends.rend(); ++it)
        if (it->cmd.is_object() && it->cmd.contains("st"))
            return it->cmd;
    return std::nullopt;
}

} // namespace sv_fake


// -------------------------------------------------------------- config

const Json_de& de::CConfigFile::GetConfigJSON ()
{
    return sv_fake::config;
}


// ---------------------------------------------------------------- unit

de::CAndruavUnitMe::CAndruavUnitMe ()
{
    // the base ctor seeds UNKNOWN; the test pokes getUnitInfo() fields
    // (vehicle_type, party_id) per case
}

de::CAndruavUnit* de::CAndruavUnits::getUnitByName (const std::string& party_id)
{
    // a parked unit per name - senders resolve without a registry
    static std::map<std::string, CAndruavUnit> units;
    auto it = units.find(party_id);
    if (it == units.end())
        it = units.emplace(party_id, CAndruavUnit(party_id)).first;
    return &it->second;
}


// --------------------------------------------------------- module bus

de::comm::CUDPCommunicator::~CUDPCommunicator () {}
de::comm::CUnixDgramCommunicator::~CUnixDgramCommunicator () {}

void de::comm::CUavosModulesManager::onReceive (const char*, int, struct sockaddr_in*) {}
void de::comm::CUavosModulesManager::onReceive (const char*, int, struct sockaddr_un*) {}

void de::comm::CUavosModulesManager::processIncommingServerMessage (
        const std::string& /*sender_party_id*/, const int& message_type,
        const char * message, const std::size_t datalength,
        const std::string& sender_module_key)
{
    sv_fake::RecordedSend r;
    r.message_type = message_type;
    r.routing = sender_module_key;
    r.raw.assign(message, datalength);
    try
    {
        const Json_de j = Json_de::parse(r.raw);
        r.cmd = j.contains(ANDRUAV_PROTOCOL_MESSAGE_CMD)
                    ? j[ANDRUAV_PROTOCOL_MESSAGE_CMD] : j;
    }
    catch (...) {}
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::bus_sends.push_back(std::move(r));
}

bool de::comm::CUavosModulesManager::sendIntermoduleToModule (
        const std::string& module_id, const int message_type,
        const Json_de& ms)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::module_sends.push_back(
        sv_fake::RecordedSend{message_type, module_id, ms, std::string()});
    return true;
}

void de::comm::CUavosModulesManager::forwardCommandsToModules (
        const int& message_type, const Json_de& message)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::module_sends.push_back(
        sv_fake::RecordedSend{message_type, "*", message, std::string()});
}

void de::comm::CUavosModulesManager::forwardOperatorEventToOwner (
        const std::string& d, const Json_de& payload)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::operator_events.push_back(
        sv_fake::RecordedSend{0, d, payload, std::string()});
}

bool de::comm::CUavosModulesManager::hasAliveModuleOfClass (
        const std::string& module_class,
        const std::string& exclude_module_id) const
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    const auto it = sv_fake::alive_ids.find(module_class);
    if (it == sv_fake::alive_ids.end())
        return sv_fake::alive_classes.count(module_class) != 0;
    if (exclude_module_id.empty()) return !it->second.empty();
    for (const std::string& id : it->second)
        if (id != exclude_module_id) return true;
    return false;
}

std::vector<std::string> de::comm::CUavosModulesManager::aliveModuleIdsOfClass (
        const std::string& module_class) const
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    const auto it = sv_fake::alive_ids.find(module_class);
    return it == sv_fake::alive_ids.end()
               ? std::vector<std::string>() : it->second;
}


// --------------------------------------------------------- capabilities

bool de::comm::CCapabilityRegistry::hasAction (const std::string& ns,
                                               const std::string& act) const
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    const auto it = sv_fake::cap_adverts.find(ns);
    return it != sv_fake::cap_adverts.end() &&
           it->second.contains("actions") &&
           it->second["actions"].contains(act);
}

Json_de de::comm::CCapabilityRegistry::advertOf (const std::string& ns) const
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    const auto it = sv_fake::cap_adverts.find(ns);
    return it == sv_fake::cap_adverts.end() ? Json_de() : it->second;
}

std::vector<std::string> de::comm::CCapabilityRegistry::namespaces () const
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    std::vector<std::string> out;
    for (const auto& kv : sv_fake::cap_adverts) out.push_back(kv.first);
    return out;
}

std::string de::comm::CCapabilityRegistry::ownerModule (const std::string& ns) const
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    const auto it = sv_fake::cap_owner.find(ns);
    return it == sv_fake::cap_owner.end() ? std::string() : it->second;
}

bool de::comm::CCapabilityRegistry::moduleAdvertised (const std::string& module_id) const
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    for (const auto& kv : sv_fake::cap_owner)
        if (kv.second == module_id) return true;
    return false;
}


// -------------------------------------------------------------- cpu agg

de::comm::CCpuAggregator::CCpuAggregator (const CpuMonitorConfig&) {}


// ----------------------------------------------------------- comm layer

de::andruav_servers::CAndruavCommServerManager::COutQueueSnapshot
de::andruav_servers::CAndruavCommServerManager::queueStats () const
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    COutQueueSnapshot s;
    s.level = sv_fake::congestion;
    return s;
}

int de::andruav_servers::CAndruavCommServerManager::getCongestionLevel () const
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    return sv_fake::congestion;
}

void de::andruav_servers::CAndruavCommServerManager::addCongestionListener (
        const std::function<void(int)>& fn)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::congestion_listeners.push_back(fn);
}

void de::andruav_servers::CAndruavCommServerManager::turnOnOff (
        const bool on_off, const uint32_t duration_seconds)
{
    CAndruavCommServer::getInstance().turnOnOff(on_off, duration_seconds);
}

void de::andruav_servers::CAndruavCommServerManager::turnOnOffLocal (
        const bool on_off, const uint32_t duration_seconds)
{
    CAndruavCommServerLocal::getInstance().turnOnOff(on_off, duration_seconds);
}

void de::andruav_servers::CAndruavCommServerManager::API_sendCMD (
        const std::string& target_party_id, const int command_type,
        const Json_de& msg) const
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::server_sends.push_back(
        sv_fake::RecordedSend{command_type, target_party_id, msg, std::string()});
}

void de::andruav_servers::CAndruavCommServerManager::API_sendCMD (
        const std::string& target_party_id, const int command_type,
        const Json_de& msg, const COutMeta&) const
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::server_sends.push_back(
        sv_fake::RecordedSend{command_type, target_party_id, msg, std::string()});
}

const std::string de::andruav_servers::CAndruavCommServerManager::API_sendCMDDummy (
        const std::string&, const int, const Json_de&) const
{
    return std::string();
}

void de::andruav_servers::CAndruavFacade::API_sendErrorMessage (
        const std::string& target_party_id, const int& error_number,
        const int& info_type, const int& notification_type,
        const std::string& description) const
{
    (void) target_party_id; (void) error_number;
    (void) info_type; (void) notification_type;
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::errors.push_back(description);
}

#ifndef FAKE_SV_ENV_WITH_PARSER_FAKE
#define FAKE_SV_ENV_WITH_PARSER_FAKE 1
#endif

#if FAKE_SV_ENV_WITH_PARSER_FAKE
void de::andruav_servers::CAndruavParser::parseCommand (
        const std::string& sender_party_id, const int& command_type,
        const Json_de&)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::parses.push_back("cmd:" + std::to_string(command_type) +
                              ":" + sender_party_id);
}

void de::andruav_servers::CAndruavParser::parseRemoteExecuteCommand (
        const std::string& sender_party_id, const Json_de&)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::parses.push_back("remote:" + sender_party_id);
}
#endif


// ------------------------------------------------- comm server sessions
// never connected - every virtual no-ops; the vtables exist so
// getInstance() can build the singletons on the ping path

void de::andruav_servers::CAndruavCommServerBase::turnOnOff (
        const bool on_off, const uint32_t duration_seconds)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::comm_turn_offs.push_back({on_off, duration_seconds});
}
void de::andruav_servers::CAndruavCommServerBase::switchOnline () {}
void de::andruav_servers::CAndruavCommServerBase::switchOffline () {}

void de::andruav_servers::CAndruavCommServer::start () {}
void de::andruav_servers::CAndruavCommServer::connect () {}
void de::andruav_servers::CAndruavCommServer::uninit (const bool) {}
void de::andruav_servers::CAndruavCommServer::onSocketError () {}
void de::andruav_servers::CAndruavCommServer::onBinaryMessageRecieved (const char*, const std::size_t) {}
void de::andruav_servers::CAndruavCommServer::onTextMessageRecieved (const std::string&) {}
void de::andruav_servers::CAndruavCommServer::API_pingServer () {}
void de::andruav_servers::CAndruavCommServer::API_pingServer (const int64_t burst_id)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::pings.push_back(burst_id);
}
void de::andruav_servers::CAndruavCommServer::API_sendSystemMessage (const int, const Json_de&) const {}
void de::andruav_servers::CAndruavCommServer::API_sendCMD (const std::string&, const int, const Json_de&) {}
std::string de::andruav_servers::CAndruavCommServer::API_sendCMDDummy (const std::string&, const int, const Json_de&)
{
    return std::string();
}
std::string de::andruav_servers::CAndruavCommServer::API_sendCMDDummyBus (const std::string&, const int, const Json_de&)
{
    return std::string();
}
void de::andruav_servers::CAndruavCommServer::API_sendBinaryCMD (const std::string&, const int, const char*, const uint64_t, const Json_de&) {}
void de::andruav_servers::CAndruavCommServer::sendMessageToCommunicationServer (const char*, const std::size_t, const bool&, const bool&, const std::string&, const int, const Json_de&) {}
void de::andruav_servers::CAndruavCommServer::startWatchDogThread () {}
void de::andruav_servers::CAndruavCommServer::connectToCommServer (const std::string&, const std::string&, const std::string&) {}

void de::andruav_servers::CAndruavCommServerLocal::start () {}
void de::andruav_servers::CAndruavCommServerLocal::start (const std::string, const uint16_t, const std::string) {}
void de::andruav_servers::CAndruavCommServerLocal::connect () {}
void de::andruav_servers::CAndruavCommServerLocal::uninit (const bool) {}
void de::andruav_servers::CAndruavCommServerLocal::onSocketError () {}
void de::andruav_servers::CAndruavCommServerLocal::onBinaryMessageRecieved (const char*, const std::size_t) {}
void de::andruav_servers::CAndruavCommServerLocal::onTextMessageRecieved (const std::string&) {}
void de::andruav_servers::CAndruavCommServerLocal::reconnectToCommServer (
        const std::string server_ip, const std::string server_port,
        const std::string key)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::local_reconnects.push_back({server_ip, server_port, key});
}

void de::andruav_servers::CAndruavCommServerLocal::API_pingServer () {}
void de::andruav_servers::CAndruavCommServerLocal::API_pingServer (const int64_t burst_id)
{
    std::lock_guard<std::mutex> lock(sv_fake::g_lock);
    sv_fake::pings.push_back(burst_id);
}
void de::andruav_servers::CAndruavCommServerLocal::API_sendSystemMessage (const int, const Json_de&) const {}
void de::andruav_servers::CAndruavCommServerLocal::API_sendCMD (const std::string&, const int, const Json_de&) {}
std::string de::andruav_servers::CAndruavCommServerLocal::API_sendCMDDummy (const std::string&, const int, const Json_de&)
{
    return std::string();
}
void de::andruav_servers::CAndruavCommServerLocal::API_sendBinaryCMD (const std::string&, const int, const char*, const uint64_t, const Json_de&) {}
void de::andruav_servers::CAndruavCommServerLocal::sendMessageToCommunicationServer (const char*, const std::size_t, const bool&, const bool&, const std::string&, const int, const Json_de&) {}
void de::andruav_servers::CAndruavCommServerLocal::startWatchDogThread () {}
void de::andruav_servers::CAndruavCommServerLocal::connectToCommServer (const std::string&, const std::string&, const std::string&) {}


