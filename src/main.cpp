/*******************************************************************************************
 * 
 * U A V O S - C O M M U N I C A T I O N  Module
 * 
 *  
 * Author: Mohammad S. Hefny 
 * 
 * */

#include <iostream>
#include <fstream>
#include <sstream>
#include <signal.h>
#include <curl/curl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <arpa/inet.h>
#include <vector>
#include <thread>
#include <filesystem>

#include <getopt.h>

#include "status.hpp"

#include "version.h"
#include "./de_common/helpers/colors.hpp"
#include "./de_common/helpers/helpers.hpp"
#include "./de_common/helpers/de_clock.hpp"
#include "./de_common/helpers/shutdown_signal.hpp"
#include "./de_common/helpers/util_rpi.hpp"
#include "./de_common/helpers/getopt_cpp.hpp"
#include "./de_common/helpers/de_sim_gate.hpp"

#include "global.hpp"
#include "./de_common/de_databus/messages.hpp"
#include "./de_common/de_databus/configFile.hpp"
#include "./de_common/de_databus/localConfigFile.hpp"

#include "./comm_server/andruav_unit.hpp"
#include "./comm_server/andruav_comm_server_manager.hpp"
#include "./comm_server/andruav_facade.hpp"
#include "./de_broker/de_modules_manager.hpp"
#include "./de_common/de_databus/de_module_health.hpp"
#include "./hal/gpio.hpp"
#include "./notification_module/leds.hpp"
#include "./notification_module/buzzer.hpp"
#include "./de_general_mission_planner/mission_file.hpp"
#include "./de_general_mission_planner/mission_manager_base.hpp"
#include "./de_mission_supervisor/sv_supervisor.hpp"
#include "./de_broker/de_static_location_policy.hpp"
#include "./de_common/de_databus/de_cpu_monitor.hpp"
#include "./de_common/de_databus/de_cpu_aggregator.hpp"
#include <plog/Log.h> 
#include "plog/Initializers/RollingFileInitializer.h"

//using namespace boost;
using namespace std;


de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
de::CLocalConfigFile& cLocalConfigFile = de::CLocalConfigFile::getInstance();

de::comm::CUavosModulesManager& cUavosModulesManager = de::comm::CUavosModulesManager::getInstance();  
//hal_linux::CRPI_GPIO &cGPIO = hal_linux::CRPI_GPIO::getInstance();
notification::CLEDs &cLeds = notification::CLEDs::getInstance();
notification::CBuzzer &cBuzzer = notification::CBuzzer::getInstance();

std::thread m_scheduler;
bool exit_scheduler = false;

// TASK-33 (GL-0040): de_comm's own board CPU monitor - sampled once a
// second in the scheduler and fed to the unit CPU aggregator
// (CUavosModulesManager) as a local report in the same shape modules
// send on 6547; the aggregator's tick edges/summary go to the GCS as
// 1008 with MI/CP.
static de::comm::CCpuMonitor m_cpu_monitor;
static de::comm::CpuMonitorConfig m_cpu_monitor_config;
static de::comm::ProcCpuTimes m_prev_proc_times;
static uint64_t m_prev_proc_ms = 0;
static bool m_have_prev_proc = false;
static long m_clock_ticks_per_s = 100;
static std::string m_board_id;


    
static std::string configName = "de_comm.config.module.json";
static std::string localConfigName = "de_comm.local";
// Connection settings given on the command line. They are layered over the
// config file and the .local file (highest priority), so a host that owns the
// connection info (e.g. Andruav on Android) never has to write it to disk.
static Json_de cliOverrides = Json_de::object();

// This is a timestamp used as instance unique number. if changed then communicator module knows module has restarted.
std::time_t instance_time_stamp;

/**
 * @brief display version info
 * 
 */


void _version (void)
{
    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Drone-Engage Communicator Server version " << _INFO_CONSOLE_TEXT << version_string << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #ifdef DEBUG
    std::cout << _INFO_CONSOLE_TEXT << "BUILD DATE:" << _LOG_CONSOLE_BOLD_TEXT << __DATE__ << " --- " << __TIME__ << std::endl;
    #endif
}

void _versionOnly (void)
{ // used by script to autoupdate. Do Not change this function.
    std::cout << version_string << std::endl;
}

/**
 * @brief display help for -h command argument.
 * 
 */
void _usage(void)
{
    _version ();
    std::cout << std::endl << _INFO_CONSOLE_TEXT "Options" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--config:          -c ./config.json   default [./de_comm.config.module.json]" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--bconfig:         -b ./bconfig.json  default [./de_comm.local]" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--version:         -v" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "Connection overrides (take priority over both config files)" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--auth_ip HOST  --auth_port N  --auth_verify_ssl true|false" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--use_local_comm_server true|false  --local_comm_server_ip HOST  --local_comm_server_port N" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--userName EMAIL  --accessCode CODE  --unitID NAME  --groupID GROUP  --unitDescription TEXT" << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

static bool parseBoolArg(const char* v)
{
    const std::string s(v ? v : "");
    return (s == "true" || s == "1" || s == "yes");
}
int test_counter =0;

/**
 * @brief main loop function.
 * 
 */
void scheduler ()
{
    const int every_sec_1  =  10;
    const int every_sec_5  =  50;
    const int every_sec_15 = 150;

    de::andruav_servers::CAndruavFacade& andruav_facade = de::andruav_servers::CAndruavFacade::getInstance();
    
    uint64_t hz_10 = 0;
    de::STATUS &status = de::STATUS::getInstance();

    while (!exit_scheduler)
    {
        hz_10++;
        
        bool status_is_online = de::andruav_servers::CAndruavCommServerManager::getInstance().isOnline();
        status.is_online(status_is_online);

        cBuzzer.update();
        
        if (hz_10 % every_sec_1 == 0)
        {
            // TASK-07: sample the outbound congestion meters; fires
            // the change listeners (TASK-07.1) on the main thread
            de::andruav_servers::CAndruavCommServerManager::getInstance().tick();
            cLeds.update();
            if (test_counter % 10)
            {
                if (status.is_online())
                {

                }
                else
                {
                    
                }
            }

            // P3-02: capability registry housekeeping - 6542 fetch retries
            // (5 s apart, max 3) and the coalesced MODULE_STATE deltas
            de::comm::CCapabilityRegistry::getInstance().tick(
                get_time_usec_monotonic() / 1000);

            // Send ID keepalive only when the link has been quiet — any other
            // outbound traffic already proves liveness. WebClient marks a unit
            // offline after 20 seconds of silence, so keep the gap well below that.
            if (status.is_online())
            {
                const uint64_t idle_usec = de::clock::wallNowUsec() - de::andruav_servers::CAndruavCommServer::getInstance().getLastSendTime();
                if (idle_usec >= 10000000)
                {
                    andruav_facade.API_sendID("");
                }
            }

            // TASK-SU-03: when no module reports a 9102 for 3 s, publish
            // the configured "baselocation" as the unit position (own
            // location_info + a 9102 broadcast to subscribed modules).
            cUavosModulesManager.updateStaticLocation();

            // TASK-SU-04: keep the static "detect" projector's advert
            // aligned (active only while no fcb module is alive) and run
            // its ~1 Hz state housekeeping.
            cUavosModulesManager.updateStaticGeoProjection();
            de::comm::CStaticGeoProjector::getInstance().tick();

            // Send location info periodically if this is a control unit and location is valid
            de::CAndruavUnitMe& andruavMe = de::CAndruavUnitMe::getInstance();
            de::ANDRUAV_UNIT_INFO& unit_info = andruavMe.getUnitInfo();
            de::ANDRUAV_UNIT_LOCATION& location_info = andruavMe.getUnitLocationInfo();

            // DE-0145: also when no FC telemetry is linked - de_mavlink's ID
            // overwrites vehicle_type (VT=0 with no FC), and the old
            // CONTROL_UNIT-only gate then hid a phone-reported position.
            if (de::comm::svDeCommSendsUnitGps(unit_info.vehicle_type,
                    location_info.is_valid, location_info.is_static,
                    cUavosModulesManager.hasAliveModuleOfClass(MODULE_CLASS_FCB),
                    unit_info.telemetry_protocol))
            {
                andruav_facade.sendLocationInfo("");
            }

            // TASK-33 (GL-0040): sample de_comm's own board once a second
            // with the de_common sampler and report it to the unit CPU
            // aggregator as a local report; the aggregator's tick edges
            // become 1008 MI=1/2 warnings and its SUMMARY_DUE the MI=3
            // periodic summary (sent only while connected, never queued).
            if (m_cpu_monitor_config.enabled)
            {
                const uint64_t now_ms = get_time_usec_monotonic() / 1000;

                de::comm::CpuTimes cpu_times;
                if (de::comm::deReadProcStatCpu(cpu_times))
                {
                    const de::comm::CpuTransition transition =
                        m_cpu_monitor.updateFromTimes(cpu_times, now_ms);
                    const double usage = m_cpu_monitor.lastUsagePercent();
                    if (usage >= 0.0)
                    {
                        int process_usage = 0;
                        de::comm::ProcCpuTimes proc_times;
                        if (de::comm::deReadProcSelfStatCpu(proc_times))
                        {
                            if (m_have_prev_proc && (now_ms > m_prev_proc_ms))
                            {
                                const double proc_pct = de::comm::deProcessCpuUsagePercent(
                                    m_prev_proc_times, proc_times,
                                    now_ms - m_prev_proc_ms, m_clock_ticks_per_s);
                                if (proc_pct >= 0.0) process_usage = static_cast<int>(proc_pct + 0.5);
                            }
                            m_prev_proc_times = proc_times;
                            m_prev_proc_ms    = now_ms;
                            m_have_prev_proc  = true;
                        }

                        const int report_event =
                            (transition == de::comm::CpuTransition::BECAME_SUPER_BUSY)
                                ? CPU_REPORT_EVENT_BECAME_SUPER_BUSY
                                : (transition == de::comm::CpuTransition::BECAME_FREE)
                                    ? CPU_REPORT_EVENT_BECAME_FREE
                                    : CPU_REPORT_EVENT_PERIODIC;
                        cUavosModulesManager.onModuleCpuReport(MODULE_CLASS_COMM,
                            de::comm::deBuildCpuStatusJson(m_board_id,
                                static_cast<int>(usage + 0.5),
                                process_usage,
                                (m_cpu_monitor.state() == de::comm::CpuBusyState::SUPER_BUSY)
                                    ? CPU_BOARD_STATE_SUPER_BUSY : CPU_BOARD_STATE_FREE,
                                report_event));
                    }
                }

                const int unit_events = cUavosModulesManager.tickUnitCpu(now_ms);
                if ((unit_events & de::comm::UNIT_CPU_EVENT_BECAME_SUPER_BUSY) != 0)
                {
                    andruav_facade.sendUnitCpuWarning(
                        cUavosModulesManager.buildUnitCpuWarning(true, now_ms));
                }
                else if ((unit_events & de::comm::UNIT_CPU_EVENT_BECAME_FREE) != 0)
                {
                    andruav_facade.sendUnitCpuWarning(
                        cUavosModulesManager.buildUnitCpuWarning(false, now_ms));
                }
                if ((unit_events & de::comm::UNIT_CPU_EVENT_SUMMARY_DUE) != 0)
                {
                    andruav_facade.sendUnitCpuSummary(
                        cUavosModulesManager.buildUnitCpuSummary(now_ms));
                }
            }
        }

        if (hz_10 % every_sec_5 == 0)
        {
            cUavosModulesManager.handleDeadModules(); //TODO: Why when online only ??
            
            de::CConfigFile &cConfigFile = de::CConfigFile::getInstance();
            const bool updated = cConfigFile.fileUpdated();
            if (updated) {
                
            }

            if (helpers::CUtil_Rpi::getInstance().get_rpi_model() != -1)
            {
                uint32_t cpu_status=0;
                // check status https://www.raspberrypi.com/documentation/computers/os.html#vcgencmd    
                if (helpers::CUtil_Rpi::getInstance().get_throttled(cpu_status))
                {
                    #ifdef DEBUG
                        std::cout  << "get_cpu_throttled: " << std::to_string(cpu_status) << std::endl;
                    #endif
                }

                uint32_t cpu_temprature=0;
                if (helpers::CUtil_Rpi::getInstance().get_cpu_temprature(cpu_temprature))
                {
                    #ifdef DEBUG
                        std::cout  << "get_cpu_temprature: " << std::to_string(cpu_temprature) << std::endl;
                    #endif
                }
            }
            else
            {
                #ifdef DDEBUG
                    std::cout  << "get_throttled:" << "NOT RPI" << std::endl;
                #endif
            }
            
        }

        if (hz_10 % every_sec_15 == 0)
        {
            // Self-report de_comm memory health to the GCS via the comm server.
            if (status.is_online())
            {
                andruav_facade.sendMemoryStatus("");
            }
        }
        
        try {
            de::clock::sleepSimUsec(100000); // 10Hz on the sim clock
        } catch (const std::system_error& e) {
             std::cerr << "Error joining thread Schedule: " << e.what() << std::endl;
                return ; //exit 
        } 
    }

    return ;
}


void initScheduler()
{
    m_scheduler = std::thread (scheduler);
}

void initLogger()
{
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();
    
    if ((jsonConfig.contains("logger_enabled") == false) || (jsonConfig["logger_enabled"].get<bool>()==false))
    {
        std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Logging " << _ERROR_CONSOLE_BOLD_TEXT_ << "DISABLED" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        
        return ;
    }

    std::string log_filename = "log";
    bool debug_log = false; 
    if (jsonConfig.contains("logger_debug"))
    {
        debug_log = jsonConfig["logger_debug"].get<bool>();
    }

    std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Logging " << _SUCCESS_CONSOLE_BOLD_TEXT_ << "ENABLED" << _NORMAL_CONSOLE_TEXT_ <<  std::endl;

        

    auto t = std::time(nullptr);
    auto tm = *std::localtime(&t);
    std::ostringstream log_filename_final;
    log_filename_final <<  "./logs/log_" << std::put_time(&tm, "%d-%m-%Y_%H-%M-%S") << ".log";
    mkdir("./logs/",0777);

    std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Logging to " << _INFO_CONSOLE_TEXT << log_filename << _LOG_CONSOLE_BOLD_TEXT << " detailed:" << _INFO_CONSOLE_TEXT << log_filename_final.str() <<  _NORMAL_CONSOLE_TEXT_ << std::endl;
    auto log_level = debug_log==true?plog::debug:plog::info;

    plog::init(log_level, log_filename_final.str().c_str()); 

    PLOG(plog::info) << "Drone-Engage Communicator Server version " << version_string;
}

void defineMe()
{
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();
    de::CAndruavUnitMe& m_andruavMe = de::CAndruavUnitMe::getInstance();
    de::ANDRUAV_UNIT_INFO&  unit_info = m_andruavMe.getUnitInfo();
    
    std::string party_id = cLocalConfigFile.getStringField("party_id");
    if (party_id=="")
    {
        party_id = std::to_string((get_time_usec() & 0xFFFFFF));
        cLocalConfigFile.addStringField("party_id",party_id.c_str());
        cLocalConfigFile.apply();
    }
    std::string module_key = cLocalConfigFile.getStringField("module_key");
    if (module_key=="")
    {
        
        module_key = std::to_string(get_time_usec());
        cLocalConfigFile.addStringField("module_key",module_key.c_str());
        cLocalConfigFile.apply();
    }

    // a command-line value is the host's current setting: it wins over the
    // name remembered in the .local file.
    std::string unit_name = cliOverrides.contains("unitID")
        ? cliOverrides["unitID"].get<std::string>()
        : cLocalConfigFile.getStringField("unitID");
    if (unit_name=="") 
    {
        unit_name = jsonConfig["unitID"].get<std::string>();
        cLocalConfigFile.addStringField("unitID",unit_name.c_str());
        cLocalConfigFile.apply();
    }

    // a command-line value is the host's current setting: it wins over the
    // name remembered in the .local file.
    std::string unit_description = cliOverrides.contains("unitDescription")
        ? cliOverrides["unitDescription"].get<std::string>()
        : cLocalConfigFile.getStringField("unitDescription");
    if (unit_description=="") 
    {
        unit_description = jsonConfig["unitDescription"].get<std::string>();
        cLocalConfigFile.addStringField("unitDescription",unit_description.c_str());
        cLocalConfigFile.apply();
    }

    if (validateField(jsonConfig, "unit_type",Json_de::value_t::string))
    {
        std::string vehicle_type  = jsonConfig["unit_type"].get<std::string>();
        if (str_tolower(vehicle_type)=="control_unit")
        {
            unit_info.vehicle_type = de::ANDRUAV_UNIT_TYPE::CONTROL_UNIT;
        }
    }
    
    std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Party Id " << _INFO_CONSOLE_TEXT << party_id << _NORMAL_CONSOLE_TEXT_ <<  std::endl;
    std::cout  << _LOG_CONSOLE_BOLD_TEXT << "Module Key " << _INFO_CONSOLE_TEXT << module_key << _NORMAL_CONSOLE_TEXT_ <<  std::endl;
    
    
    unit_info.party_id = party_id;
    unit_info.unit_name = unit_name;
    unit_info.description = unit_description;
    unit_info.group_name = jsonConfig["groupID"].get<std::string>();
    
}






/**
 * @brief Initialize UDP connection with other modules.
 * 
 */
void initModuleManager()
{
    de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();
    de::CLocalConfigFile& cLocalConfigFile = de::CLocalConfigFile::getInstance();
    std::string module_key = cLocalConfigFile.getStringField("module_key");
    de::ANDRUAV_UNIT_INFO&  unit_info = de::CAndruavUnitMe::getInstance().getUnitInfo();
    
        
    // 0 = auto-detect: CUavosModulesManager::init() picks per-destination
    // chunk size (8192 for localhost, 1472 for remote) when the field is missing.
    int udp_chunk_size = 0;

    if (validateField(jsonConfig, "s2s_udp_packet_size",Json_de::value_t::string))
    {
        udp_chunk_size = std::stoi(jsonConfig["s2s_udp_packet_size"].get<std::string>());
    }
    else
    {
        std::cout << _LOG_CONSOLE_BOLD_TEXT << "WARNING:" << _INFO_CONSOLE_TEXT << " MISSING FIELD " << _ERROR_CONSOLE_BOLD_TEXT_ << "s2s_udp_packet_size " <<  _INFO_CONSOLE_TEXT << "is missing in config file. Auto-detect mode (per-destination) is used." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    bool use_unix_socket = false;
    if (validateField(jsonConfig, "use_unix_socket",Json_de::value_t::boolean)) 
    {
        use_unix_socket = jsonConfig["use_unix_socket"].get<bool>();
    }

    // Optional base dir for the unix-socket module bus (GL-0057). Empty =
    // DE_UNIX_SOCKET_DIR env, else /run/de_comm -> /tmp/de_comm.
    std::string unix_socket_dir;
    if (validateField(jsonConfig, "unix_socket_dir",Json_de::value_t::string)) 
    {
        unix_socket_dir = jsonConfig["unix_socket_dir"].get<std::string>();
    }

    cUavosModulesManager.defineModule( MODULE_CLASS_COMM, 
                        jsonConfig["module_id"],
                        cLocalConfigFile.getStringField("module_key"),
                        version_string,
                        unit_info.party_id,
                        jsonConfig["groupID"].get<std::string>());

    cUavosModulesManager.init(jsonConfig["s2s_udp_listening_ip"].get<std::string>().c_str() ,
                    std::stoi(jsonConfig["s2s_udp_listening_port"].get<std::string>().c_str()),
                    udp_chunk_size,
                    use_unix_socket,
                    unix_socket_dir);

    // de_comm is the communication broker (Boost, libcurl); tighten the
    // generic 500MB/20MB-h defaults to fit this module.
    de::comm::CModuleHealthMonitor::getInstance().configure(400, 20);

    // TASK-33 (GL-0040): optional "cpu_monitor" object - thresholds for
    // the 1 Hz board sample (super_busy 90 / free 70 / sustain 5 s),
    // report_s for the modules' 6547 cadence and summary_s for the unit
    // summary the aggregator emits (0 = off).
    m_cpu_monitor_config = de::comm::deParseCpuMonitorConfig(jsonConfig);
    m_cpu_monitor.configure(m_cpu_monitor_config);
    cUavosModulesManager.configureUnitCpu(m_cpu_monitor_config);
    m_board_id = de::comm::deBoardId();
    m_clock_ticks_per_s = sysconf(_SC_CLK_TCK);
    if (m_clock_ticks_per_s <= 0) m_clock_ticks_per_s = 100;
    m_have_prev_proc = false;
    m_prev_proc_ms = 0;

    // Log Unix socket path with color indicating permission level.
    // Green (root): socket is in /run/de_comm (secure, root-owned).
    // Yellow (non-root): socket fell back to /tmp/de_comm (world-writable).
    if (use_unix_socket)
    {
        const std::string socketBaseDir = getUnixSocketBaseDir(unix_socket_dir);
        const std::string socketPath = socketBaseDir.empty() ? "" : socketBaseDir + "/de_comm_broker.sock";
        if (socketPath.empty())
        {
            std::cout << _INFO_CONSOLE_BOLD_TEXT << "WARNING: unix socket dir rejected — module bus stays on UDP" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
        else if (socketPath.size() >= sizeof(((struct sockaddr_un*)0)->sun_path))
        {
            std::cout << _INFO_CONSOLE_BOLD_TEXT << "WARNING: unix socket path exceeds sun_path (" << sizeof(((struct sockaddr_un*)0)->sun_path) << " bytes) — module bus stays on UDP: " << socketPath << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
        else if (isRunningAsRoot())
        {
            std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Unix Socket: " << socketPath << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
        else
        {
            std::cout << _INFO_CONSOLE_BOLD_TEXT << "WARNING: running as non-root — Unix Socket: " << socketPath << (socketBaseDir == "/tmp/de_comm" ? " (using /tmp fallback)" : "") << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
    }
    
}


void initBaseLocation()
{
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();

    // TASK-SU-06: the configured "location" seeds the unit position only
    // for a declared static unit; a flyable unit never boots showing the
    // configured site as its own position
    const de::comm::StaticLocationCfg static_location =
        de::comm::svParseStaticLocation(jsonConfig);
    if (!(static_location.valid && static_location.declared_static)) return;

    de::CAndruavUnitMe& m_andruavMe = de::CAndruavUnitMe::getInstance();
    de::ANDRUAV_UNIT_LOCATION& location_info = m_andruavMe.getUnitLocationInfo();

    // Check if location is configured
    if (jsonConfig.contains("location") && jsonConfig["location"].is_object())
    {
        const auto& location = jsonConfig["location"];
        
        // Only initialize if values are meaningful (non-zero or properly configured)
        if (location.contains("lng") && location.contains("lat"))
        {
            try
            {
                location_info.longitude = location["lng"].get<int>();
                location_info.latitude = location["lat"].get<int>();
                location_info.altitude = INT32_MIN; // invalid by default
                location_info.altitude_relative = INT32_MIN; // invalid by default
                
                // Only set altitude values if they exist in config
                if (location.contains("alt_abs"))
                {
                    location_info.altitude = location["alt_abs"].get<int>();
                }
                
                if (location.contains("alt_rel"))
                {
                    location_info.altitude_relative = location["alt_rel"].get<int>();
                }

                // optional extras of the merged static location (TASK-SU-03):
                // heading in degrees -> yaw in cdeg, acc_mm -> h_acc.
                if (location.contains("heading"))
                {
                    location_info.yaw = static_cast<uint16_t>(location["heading"].get<double>() * 100.0);
                }
                if (location.contains("acc_mm"))
                {
                    location_info.h_acc = location["acc_mm"].get<uint32_t>();
                }

                location_info.is_new = true;
                location_info.is_valid = true;
                location_info.is_static = true;
                
                std::cout << _LOG_CONSOLE_BOLD_TEXT << "Static Location initialized: " 
                          << _INFO_CONSOLE_TEXT << "lat=" << location_info.latitude 
                          << ", lng=" << location_info.longitude 
                          << ", alt=" << location_info.altitude_relative << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
            catch (...)
            {
                std::cout << _INFO_CONSOLE_TEXT << "Warning " << _LOG_CONSOLE_BOLD_TEXT 
                          << " Invalid location format. No static location will be used." 
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
        }
        else
        {
            std::cout << _INFO_CONSOLE_TEXT << "Warning " << _LOG_CONSOLE_BOLD_TEXT 
                      << " No static location is defined for the unit (location)" 
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
    }
    else
    {
        std::cout << _INFO_CONSOLE_TEXT << "Warning " << _LOG_CONSOLE_BOLD_TEXT 
                  << " No static location is defined for the unit (location)" 
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}

void initGPIO()
{
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();

    if ((jsonConfig.contains("led_pins_enabled")) && (jsonConfig["led_pins_enabled"].get<bool>()==false))
    {
        std::cout  << _INFO_CONSOLE_TEXT << "LEDs pins \"led_pins\" are not defined. Notification will be " << _ERROR_CONSOLE_BOLD_TEXT_ << "DISABLED" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return ;
    }


    cLeds.init();
    
     

    if ((jsonConfig.contains("buzzer_pins_enabled")) && (jsonConfig["buzzer_pins_enabled"].get<bool>()==false))
    {
        std::cout  << _INFO_CONSOLE_TEXT << "Buzzer pins \"buzzer_pins\" are not defined. Notification will be " << _ERROR_CONSOLE_BOLD_TEXT_ << "DISABLED" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return ;
    }

    cBuzzer.init();
    
}

void initArguments (int argc, char *argv[])
{
    int opt;
    const struct GetOptLong::option options[] = {
        {"config",         true,   0, 'c'},
        {"bconfig",        true,   0, 'b'},
        {"version",        false,  0, 'v'},
        {"versiononly",    false,  0, 'o'},
        {"help",           false,  0, 'h'},
        {"auth_ip",                 true, 0, 'A'},
        {"auth_port",               true, 0, 'P'},
        {"auth_verify_ssl",         true, 0, 'S'},
        {"use_local_comm_server",   true, 0, 'L'},
        {"local_comm_server_ip",    true, 0, 'I'},
        {"local_comm_server_port",  true, 0, 'T'},
        {"userName",                true, 0, 'U'},
        {"accessCode",              true, 0, 'K'},
        {"unitID",                  true, 0, 'N'},
        {"groupID",                 true, 0, 'G'},
        {"unitDescription",         true, 0, 'D'},
        {0, false, 0, 0}
    };
    cliOverrides = Json_de::object();
    // adding ':' means there is extra parameter needed
    GetOptLong gopt(argc, argv, "c:b:vohA:P:S:L:I:T:U:K:N:G:D:",
                    options);

    /*
      parse command line options
     */
    while ((opt = gopt.getoption()) != -1) {
        switch (opt) {
        case 'c':
            configName = gopt.optarg;
            break;
        case 'b':
            localConfigName = gopt.optarg;
            break;
        case 'v':
            _version();
            exit(0);
            break;
        case 'o':
            _versionOnly();
            exit(0);
            break;
       case 'h':
            _usage();
            exit(0);
        case 'A': cliOverrides["auth_ip"] = std::string(gopt.optarg); break;
        case 'P': cliOverrides["auth_port"] = static_cast<unsigned int>(std::stoul(gopt.optarg)); break;
        case 'S': cliOverrides["auth_verify_ssl"] = parseBoolArg(gopt.optarg); break;
        case 'L': cliOverrides["use_local_comm_server"] = parseBoolArg(gopt.optarg); break;
        case 'I': cliOverrides["local_comm_server_ip"] = std::string(gopt.optarg); break;
        case 'T': cliOverrides["local_comm_server_port"] = static_cast<unsigned int>(std::stoul(gopt.optarg)); break;
        case 'U': cliOverrides["userName"] = std::string(gopt.optarg); break;
        case 'K': cliOverrides["accessCode"] = std::string(gopt.optarg); break;
        case 'N': cliOverrides["unitID"] = std::string(gopt.optarg); break;
        case 'G': cliOverrides["groupID"] = std::string(gopt.optarg); break;
        case 'D': cliOverrides["unitDescription"] = std::string(gopt.optarg); break;
        default:
            printf("Unknown option '%c'\n", (char)opt);
            exit(1);
        }
    }
}

void readSavedMission()
{
    const std::string mission_file_path = de::mission::CMissionFile::getInstance().getMissionFilePath();
    const std::string plan = de::mission::CMissionFile::getInstance().readMissionFile(mission_file_path);
    if (plan != "")
    {
        try
        {
            const Json_de json_plan = Json_de::parse(plan);
            de::mission::CMissionManagerBase::getInstance().extractPlanModule(json_plan);
        }
        catch(const std::exception& e)
        {
            // a corrupt saved plan must not abort de_comm: log it and move it
            // aside so it is not re-read on every boot.
            PLOG(plog::error) << "readSavedMission: bad mission file " << mission_file_path << ": " << e.what();
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "readSavedMission: bad mission file " << mission_file_path << ": " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
            std::error_code ec;
            std::filesystem::rename(mission_file_path, mission_file_path + ".bad", ec);
        }
    }   
    else
    {
        std::cout << _INFO_CONSOLE_TEXT << "No saved mission file found." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}

/**
 * initialize components
 **/
void init (int argc, char *argv[]) 
{

    instance_time_stamp = std::time(nullptr);

    // once per process, before any thread starts (not thread-safe).
    curl_global_init(CURL_GLOBAL_DEFAULT);

    initArguments (argc, argv);

    // Reading Configuration
    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ << "=================== " << "STARTING DroneEngage COMMUNICATOR ===================" << _NORMAL_CONSOLE_TEXT_ << std::endl;

    #ifndef DE_ANDROID
    de::shutdown::installHandlers();
    #endif
	
    
    cConfigFile.initConfigFile (configName.c_str());
    cLocalConfigFile.InitConfigFile (localConfigName.c_str());

    // Apply device-specific overrides from the gitignored *.local file on top
    // of the published config, in memory only. The published file stays clean.
    // Command-line connection settings win over both files; merging them into
    // the override set keeps them applied across config reloads.
    Json_de overrides = cLocalConfigFile.GetConfigJSON();
    if (!overrides.is_object()) overrides = Json_de::object();
    for (auto it = cliOverrides.begin(); it != cliOverrides.end(); ++it)
    {
        overrides[it.key()] = it.value();
    }
    cConfigFile.applyLocalOverrides(overrides);

    // GL-0134: stop here when the build mode and the sim block disagree -
    // a production de_comm must not run with sim.enabled true, and a sim
    // de_comm must not run without it.
    de::sim::verifyStartup(cConfigFile.GetConfigJSON());

    _version();
    
    std::cout << _INFO_CONSOLE_TEXT << std::asctime(std::localtime(&instance_time_stamp)) << instance_time_stamp << _LOG_CONSOLE_BOLD_TEXT << " seconds since the Epoch" << _NORMAL_CONSOLE_TEXT_  << std::endl;

    initLogger();

    defineMe();
    
    initBaseLocation();
    
    initGPIO();

    initScheduler();

    initModuleManager();

    // Optional "de_plan_file" config key overrides where the uploaded plan is
    // persisted; default stays "de_plan.json" in the process cwd.
    {
        const Json_de& jsonConfig = cConfigFile.GetConfigJSON();
        if (validateField(jsonConfig, "de_plan_file", Json_de::value_t::string))
        {
            de::mission::CMissionFile::getInstance().setMissionFilePath(jsonConfig["de_plan_file"].get<std::string>());
        }
        std::cout << _INFO_CONSOLE_TEXT << "Mission file: " << _LOG_CONSOLE_BOLD_TEXT << std::filesystem::absolute(de::mission::CMissionFile::getInstance().getMissionFilePath()) << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    // Mission supervisor (P2-03/05): restores a persisted de.package/2 into
    // READY when one verifies; the v1 plan file is skipped while v2 is active.
    de::mission_supervisor::CSupervisor::getInstance().init();
    if (!de::mission_supervisor::CSupervisor::getInstance().isV2())
    {
        readSavedMission();
    }

}


void loop() {
    de::andruav_servers::CAndruavCommServer& andruav_server = 
        de::andruav_servers::CAndruavCommServer::getInstance();

    de::andruav_servers::CAndruavCommServerLocal& andruav_server_local = 
        de::andruav_servers::CAndruavCommServerLocal::getInstance();

    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();

    std::string m_local_comm_server_ip = "";
    int m_local_comm_server_port = 0;

    // STRICT POLICY:
    // Connect to the local comm server ONLY if "use_local_comm_server" is true AND
    // both "local_comm_server_ip" and "local_comm_server_port" exist.
    // In every other case (flag false, flag absent, or local fields missing) the unit
    // authenticates against the Auth server and uses the main comm server.
    bool use_local_comm_server = false;
    if (validateField(jsonConfig,"use_local_comm_server", Json_de::value_t::boolean))
    {
        use_local_comm_server = jsonConfig["use_local_comm_server"].get<bool>();
    }

    const bool has_local_comm_fields =
           (validateField(jsonConfig,"local_comm_server_ip", Json_de::value_t::string))
        && (validateField(jsonConfig,"local_comm_server_port", Json_de::value_t::number_unsigned));

    const bool connect_local = use_local_comm_server && has_local_comm_fields;

    if (connect_local)
    {
        andruav_server_local.isLocalCommServer(true);
        m_local_comm_server_ip = jsonConfig["local_comm_server_ip"].get<std::string>();
        m_local_comm_server_port = jsonConfig["local_comm_server_port"].get<int>();

        andruav_server_local.start(m_local_comm_server_ip, m_local_comm_server_port, "my_key");
    }
    else if (use_local_comm_server && !has_local_comm_fields)
    {
        std::cout << _INFO_CONSOLE_BOLD_TEXT << "WARNING:: use_local_comm_server is true but \"local_comm_server_ip\"/\"local_comm_server_port\" are missing. Falling back to Auth server." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    while (!de::STATUS::getInstance().m_exit_me && !de::shutdown::requested()) {

        if (connect_local)
        {
            // Direct connection to the local comm server. Auth server is NOT used.
            andruav_server_local.start();
        }
        else
        {
            // Authenticate against the Auth server and use the main comm server.
            andruav_server.start();
        }

        try {
            std::this_thread::sleep_for(std::chrono::seconds(1)); // wall-clock: server reconnect pacing, not sim timing
        } catch (const std::system_error& e) {
            std::cerr << "Sleep interrupted by signal: " << e.what() << std::endl;
            return ; //exit
        }
        
    }
}


void uninit ()
{

    
    de::STATUS::getInstance().m_exit_me = true;
    exit_scheduler = true;
    

    cLeds.uninit();
    cUavosModulesManager.uninit();
    de::andruav_servers::CAndruavCommServerManager::getInstance().uninit(true);
    
    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: Unint" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    
    try {
    if (m_scheduler.joinable()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500)); // wall-clock: shutdown sequencing, not sim timing // Short wait
        m_scheduler.join();
    }
    } catch (const std::system_error& e) {
        std::cerr << "Error joining thread2: " << e.what() << std::endl;
        // Handle the exception gracefully (e.g., log the error, attempt recovery)
    }

    // after the scheduler and broker stop feeding it: joins the tick thread
    // (a joinable static std::thread aborts exit()) and syncs the journal.
    de::mission_supervisor::CSupervisor::getInstance().uninit();

    // all curl users (auth on this thread, hardware validation on the broker
    // thread) are stopped by now.
    curl_global_cleanup();

    #ifdef DEBUG
        std::cout <<__PRETTY_FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: Unint_after Stop" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    // end program here
	exit(0);
}






int moduleMain (int argc, char *argv[])
{
    #ifdef DDEBUG
        std::cout << _INFO_CONSOLE_BOLD_TEXT << " ========================== D-DEBUG ENABLED =========================="   << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
	
    init (argc, argv);

    loop();

    uninit();

    return 0;
}


#ifdef DE_ANDROID
extern "C" __attribute__((visibility("default"))) void de_module_request_stop(void)
{
    de::shutdown::request();
}

extern "C" __attribute__((visibility("default"))) int de_module_main(int argc, char *argv[])
{
    return moduleMain(argc, argv);
}
#elif !DE_SIM_BUILD
// The production entry point exists in a production build only. In a sim
// build this file still provides moduleMain(); main_sim.cpp holds main().
DE_EXPECT_SIM(false);
int main (int argc, char *argv[])
{
    return moduleMain(argc, argv);
}
#endif