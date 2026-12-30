#include <algorithm>
#include <iostream>

#include <plog/Log.h>

#include "../de_common/helpers/colors.hpp"
#include "andruav_comm_server_manager.hpp"



using namespace de::andruav_servers;


void CAndruavCommServerManager::sendMessageToCommunicationServer (const char * full_message, const std::size_t full_message_length, const bool &is_system, const bool &is_binary, const std::string &target_id, const int msg_type, const Json_de &msg_cmd )
{
    CAndruavCommServer& andruav_server = andruav_servers::CAndruavCommServer::getInstance();
    CAndruavCommServerLocal& andruav_server_local = andruav_servers::CAndruavCommServerLocal::getInstance();

    andruav_server.sendMessageToCommunicationServer (full_message, full_message_length, is_system, is_binary, target_id, msg_type, msg_cmd);
    andruav_server_local.sendMessageToCommunicationServer (full_message, full_message_length, is_system, is_binary, target_id, msg_type, msg_cmd);
}


bool CAndruavCommServerManager::isOnline()
{
    const bool status_is_online = ((de::andruav_servers::CAndruavCommServer::getInstance().getStatus()==SOCKET_STATUS_REGISTERED)
                                        || (de::andruav_servers::CAndruavCommServerLocal::getInstance().getStatus()==SOCKET_STATUS_REGISTERED));

    return status_is_online;
}


int CAndruavCommServerManager::getStatus() const
{
    const CAndruavCommServerLocal& andruav_server_local = de::andruav_servers::CAndruavCommServerLocal::getInstance();

    // in local-server mode only the local instance connects; the remote
    // singleton is never started and would keep reporting SOCKET_STATUS_FRESH
    if (andruav_server_local.isLocalCommServer())
    {
        return andruav_server_local.getStatus();
    }

    return de::andruav_servers::CAndruavCommServer::getInstance().getStatus();
}


void CAndruavCommServerManager::uninit(bool exit_mode)
{
    CAndruavCommServer& andruav_server = andruav_servers::CAndruavCommServer::getInstance();
    CAndruavCommServerLocal& andruav_server_local = andruav_servers::CAndruavCommServerLocal::getInstance();

    andruav_server.uninit(true);
    andruav_server_local.uninit(true);
    
}


void CAndruavCommServerManager::API_sendCMD (const std::string& target_party_id, const int command_type, const Json_de& msg) const
{
    CAndruavCommServer::getInstance().API_sendCMD (target_party_id, command_type, msg);
    CAndruavCommServerLocal::getInstance().API_sendCMD (target_party_id, command_type, msg);
}



void CAndruavCommServerManager::API_sendCMD (const std::string& target_party_id, const int command_type, const Json_de& msg, const COutMeta& meta) const
{
    CAndruavCommServer::getInstance().API_sendCMD (target_party_id, command_type, msg, meta);
    CAndruavCommServerLocal::getInstance().API_sendCMD (target_party_id, command_type, msg, meta);
}


int CAndruavCommServerManager::getCongestionLevel () const
{
    return std::max(CAndruavCommServer::getInstance().getCongestionLevel(),
                    CAndruavCommServerLocal::getInstance().getCongestionLevel());
}


void CAndruavCommServerManager::addCongestionListener (const std::function<void(int)>& fn)
{
    m_congestion_listeners.push_back(fn);
}


CAndruavCommServerManager::COutQueueSnapshot
CAndruavCommServerManager::queueStats () const
{
    const CWSASession::DeOutQueueStats a = CAndruavCommServer::getInstance().queueStats();
    const CWSASession::DeOutQueueStats b = CAndruavCommServerLocal::getInstance().queueStats();
    COutQueueSnapshot s;
    s.critical_len = std::max(a.critical_len, b.critical_len);
    s.critical_dropped = a.dropped_critical + b.dropped_critical;
    s.level = getCongestionLevel();
    return s;
}


void CAndruavCommServerManager::tick ()
{
    const int64_t now_ms = deOutboundMonoNowMs();
    CAndruavCommServer::getInstance().tickOutbound(now_ms);
    CAndruavCommServerLocal::getInstance().tickOutbound(now_ms);

    const int level = getCongestionLevel();
    if (level != m_last_congestion_level)
    {
        const CWSASession::DeOutQueueStats a = CAndruavCommServer::getInstance().queueStats();
        const CWSASession::DeOutQueueStats b = CAndruavCommServerLocal::getInstance().queueStats();
        std::cout << _LOG_CONSOLE_BOLD_TEXT << "outbound congestion "
                  << m_last_congestion_level << " -> " << level
                  << " fill=" << a.fill_pct << "/" << b.fill_pct
                  << " sojourn=" << a.sojourn_ms << "/" << b.sojourn_ms
                  << " drops c/md/lw="
                  << (a.dropped_critical + b.dropped_critical) << "/"
                  << (a.dropped_must + b.dropped_must) << "/"
                  << (a.dropped_latest + b.dropped_latest)
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::info) << "outbound congestion " << m_last_congestion_level
                         << " -> " << level;
        for (const auto& fn : m_congestion_listeners)
            if (fn) fn(level);
        m_last_congestion_level = level;
    }
}


const std::string CAndruavCommServerManager::API_sendCMDDummy (const std::string& target_party_id, const int command_type, const Json_de& msg) const
{
    std::string str1 = CAndruavCommServer::getInstance().API_sendCMDDummy (target_party_id, command_type, msg);
    std::string str2 = CAndruavCommServerLocal::getInstance().API_sendCMDDummy (target_party_id, command_type, msg);
    
    if (str1.empty() && str2.empty())
    {
        // AN-0301: no link registered (server line off, or not logged in
        // yet) - the modules still need this unit's frame.
        return CAndruavCommServer::getInstance().API_sendCMDDummyBus (target_party_id, command_type, msg);
    }

    if (str1.empty() )
    {
        return str2;
    }

    return str1;
}


void CAndruavCommServerManager::turnOnOff(const bool on_off, const uint32_t duration_seconds)
{
    CAndruavCommServer::getInstance().turnOnOff (on_off, duration_seconds);
}

void CAndruavCommServerManager::turnOnOffLocal(const bool on_off, const uint32_t duration_seconds)
{
    CAndruavCommServerLocal::getInstance().turnOnOff (on_off, duration_seconds);
}