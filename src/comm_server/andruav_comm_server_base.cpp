#include <thread>



#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../de_common/helpers/util_rpi.hpp"
#include "../de_common/de_databus/messages.hpp"


#include "andruav_comm_server_base.hpp"

#include "andruav_facade.hpp"
#include "andruav_comm_server_manager.hpp"
#include "../de_common/de_databus/sync_fire_events.hpp"
#include "../de_general_mission_planner/mission_manager_base.hpp"
#include "../de_mission_supervisor/sv_supervisor.hpp"

using namespace de::andruav_servers;

/**
 * @brief Disconnect websocket for a time duration
 * 
 * @param on_off 
 * @param duration in seconds
 */
void CAndruavCommServerBase::turnOnOff(const bool on_off, const uint32_t duration_seconds)
{
    m_on_off_delay = duration_seconds;
    if (on_off)
    {
        std::cout << _INFO_CONSOLE_BOLD_TEXT << "WS Module:" << _LOG_CONSOLE_TEXT << " Set Communication Line " << _SUCCESS_CONSOLE_BOLD_TEXT_ <<  " Switched Online" << _LOG_CONSOLE_TEXT <<  " duration (sec): "  << _SUCCESS_CONSOLE_BOLD_TEXT_ << std::to_string(duration_seconds) << _NORMAL_CONSOLE_TEXT_ << std::endl;

        // Create detached thread - no need for global variable since we detach immediately
        std::thread([this]() { 
            try
            {
                // Switch online
                m_exit = false;
                if (m_on_off_delay != 0)
                {
                    std::this_thread::sleep_for(std::chrono::seconds(m_on_off_delay)); // wall-clock: the on/off cycle gates real connection attempts
                    // Switch offline again after delay
                    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "WS Module:" << _LOG_CONSOLE_TEXT << "Set Communication Line " << _ERROR_CONSOLE_BOLD_TEXT_ <<  " Switched Offline" <<  _NORMAL_CONSOLE_TEXT_ << std::endl;
                    uninit(true);
                }
            }
            catch (...)
            {
               std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "WS Module:" << _LOG_CONSOLE_TEXT << "Set Communication Line " << _ERROR_CONSOLE_BOLD_TEXT_ <<  " EXCEPTION" <<  _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
        }).detach();
    }
    else
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "WS Module:" << _LOG_CONSOLE_TEXT << "Set Communication Line " << _ERROR_CONSOLE_BOLD_TEXT_ <<  " Switched Offline" << _LOG_CONSOLE_TEXT <<  " duration (sec): " << _SUCCESS_CONSOLE_BOLD_TEXT_ << std::to_string(duration_seconds) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        CAndruavFacade::getInstance().API_sendCommunicationLineStatus(std::string(), false);
    
        // Fire OFFLINE_REQUEST event — this is a user-requested disconnect,
        // not an error. GF-02: unit-local only - it no longer rides the
        // comm server to other units.
        if (de::mission_supervisor::CSupervisor::getInstance().isV2())
        {
            // v2 engine owns events while a package is loaded (P2-10:
            // the comm_lost handler counts offline time from this edge)
            de::mission_supervisor::CSupervisor::getInstance().onExternalEvent(
                DRONE_COMM_LINE_OFFLINE_REQUEST, Json_de::object(), "self");
        }
        else
        {
            de::mission::CMissionManagerBase::getInstance().fireWaitingCommands(DRONE_COMM_LINE_OFFLINE_REQUEST);
        }
    
        // Create detached thread - no need for global variable since we detach immediately
        std::thread([this]() { 
            try
            {
                std::this_thread::sleep_for(std::chrono::seconds(1)); // wall-clock: wait for the message to be sent on a real socket
                        
                uninit(true);
                    
                if (m_on_off_delay != 0)
                {
                    std::this_thread::sleep_for(std::chrono::seconds(m_on_off_delay)); // wall-clock: the on/off cycle gates real connection attempts
                    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "WS Module:" << _LOG_CONSOLE_TEXT << "Set Communication Line " << _ERROR_CONSOLE_BOLD_TEXT_ <<  " Restart" <<  _NORMAL_CONSOLE_TEXT_ << std::endl;
                        
                    // re-enable.
                    m_exit = false;
                }
            }
            catch (...)
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "WS Module:" << _LOG_CONSOLE_TEXT << "Set Communication Line " << _ERROR_CONSOLE_BOLD_TEXT_ <<  " EXCEPTION" <<  _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
        }).detach();
    }
}






void CAndruavCommServerBase::switchOnline()
{
    m_exit = false;
}

void CAndruavCommServerBase::switchOffline()
{
    uninit(true);
}