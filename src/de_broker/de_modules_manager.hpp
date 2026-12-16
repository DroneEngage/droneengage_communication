#ifndef de_modules_manager_H_
#define de_modules_manager_H_

#include <iostream>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <atomic>
#include <ctime>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>
#include <sys/socket.h>


#include "../de_common/helpers/json_nlohmann.hpp"
using Json = nlohmann::json;

#include "../global.hpp"
#include "../status.hpp"
#include "udpCommunicator.hpp"
#include "unixDgramCommunicator.hpp"
#include "andruav_message_buffer.hpp"
#include "de_capability_registry.hpp"
#include "de_module_stop.hpp"
#include "../de_common/de_databus/de_cpu_aggregator.hpp"
#include "../de_geo/de_geo_projector.hpp"


#define MODULE_CLASS_COMM                       "comm"
#define MODULE_CLASS_FCB                        "fcb"
#define MODULE_CLASS_VIDEO                      "camera"
#define MODULE_CLASS_P2P                        "p2p"
#define MODULE_CLASS_SOUND                      "snd"
#define MODULE_CLASS_GPIO                       "gpio"
#define MODULE_CLASS_GENERIC                    "gen"
#define MODULE_CLASS_SDR                        "sdr"
#define MODULE_CLASS_A_RECOGNITION              "aiq"
#define MODULE_CLASS_TRACKING                   "trk"
#define MODULE_CLASS_TELNET                     "tel"

#define MODULE_FEATURE_RECEIVING_TELEMETRY      "R"
#define MODULE_FEATURE_SENDING_TELEMETRY        "T"
#define MODULE_FEATURE_CAPTURE_IMAGE            "C"
#define MODULE_FEATURE_CAPTURE_VIDEO            "V"
#define MODULE_FEATURE_GPIO                     "G"
#define MODULE_FEATURE_AI_RECOGNITION           "A"
#define MODULE_FEATURE_TRACKING                 "K"
#define MODULE_FEATURE_P2P                      "P"




// 5 seconds
#define MODULE_TIME_OUT  5000000

// 3 seconds without a module-reported 9102 before the configured
// static "location" is published as the unit position (TASK-SU-03).
#define STATIC_LOCATION_TIMEOUT_US  3000000

enum ENUM_LICENCE 
{
    // licence exists and verified
    LICENSE_VERIFIED_OK     = 0,
    // license exixts and rejected
    LICENSE_VERIFIED_BAD    = 1,
    // license exists but has not been verified yet
    LICENSE_NOT_VERIFIED    = 2,
    // no license for this module
    LICENSE_NO_DATA         = 3
};

/**
 * @brief Structure that defines Uavos modules.
 * 
 */
typedef struct MODULE_ITEM_TYPE_TAG
{
    std::string module_id;
    std::string module_class;
    Json modules_features = Json::array();
    std::string module_key;
    std::string hardware_serial;
    std::string version;
    int hardware_type;
    uint64_t module_last_access_time = 0;
    bool is_dead = false;
    de::comm::ModuleStopState stop_state;
    ENUM_LICENCE licence_status = ENUM_LICENCE::LICENSE_NO_DATA;
    TRANSPORT_TYPE transport = TRANSPORT_TYPE::UDP;
    std::unique_ptr<struct sockaddr_in> m_module_address;
    std::unique_ptr<struct sockaddr_un> m_module_unix_address;
    std::time_t time_stamp = 0;
} MODULE_ITEM_TYPE;


typedef struct MODULE_CAMERA_ENTRY_TAG
{
    std::string module_id;
    Json camera_entry;      //[Active, id, ln, p, r , v]
    std::string global_index;  // id
    std::string logical_name;
    bool is_recording;
    bool is_camera_avail;
    int is_camera_streaming;
    int camera_type; // Internal & External.... legacy ... always external now.
    int actual_FPS; // latest FPS actually read from camera. valid only if recording or streaming.
    uint64_t camera_specification =0; 
    uint64_t module_last_access_time = 0;
    bool updates;
    int order = 0; // position in the module's own "m" list - the GCS addresses tracks by this position, so it must survive aggregation.

} MODULE_CAMERA_ENTRY;

/**
 * @brief 
 * 
 */
typedef std::map <std::string, std::unique_ptr<MODULE_ITEM_TYPE>> MODULE_ITEM_LIST;


typedef std::map <std::string, std::unique_ptr<std::map 
                              <std::string,std::unique_ptr
                              <MODULE_CAMERA_ENTRY>>>> MODULE_CAMERA_LIST;




namespace de
{
namespace comm
{
    /**
     * @brief Handles different de modules registration, updating, message forwarding and calling back.
     * 
     */
    class CUavosModulesManager : public CCallBack_UDPCommunicator, public CCallBack_UnixDgramCommunicator
    {
        public:
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            static CUavosModulesManager& getInstance()
            {
                static CUavosModulesManager instance;

                return instance;
            }

            CUavosModulesManager(CUavosModulesManager const&)           = delete;
            void operator=(CUavosModulesManager const&)                 = delete;

        private:

            CUavosModulesManager():cUDPClient(this), cUnixClient(this)
            {
                m_instance_time_stamp = std::time(nullptr);
                
            }


        public:
            
            ~CUavosModulesManager (){};
           
         public:

            void defineModule (std::string module_class, 
                            std::string module_id, 
                            std::string module_key, 
                            std::string module_version, 
                            std::string party_id, 
                            std::string group_id
                        );
            
            bool init (const std::string host, int listenningPort, int chunkSize, bool use_unix_socket = false, const std::string unix_socket_dir = "");

            // When true, the broker auto-selects chunk size per destination:
            // loopback modules use DEFAULT_UDP_DATABUS_PACKET_SIZE,
            // remote modules use SAFE_REMOTE_UDP_PAYLOAD.
            // Set when s2s_udp_packet_size is missing from config (chunkSize <= 0).
            bool m_auto_chunk_size = false;
            void uninit();
         
            void parseIntermoduleMessage (const char * full_mesage, const std::size_t full_message_length, const struct sockaddr_in* ssock);
            void parseIntermoduleMessageUnix (const char * full_mesage, const std::size_t full_message_length, const struct sockaddr_un* ssock);
            Json createJSONID (const bool& reSend);
            
            void processModuleRemoteExecute (const Json ms);
            void processIncommingServerMessage (const std::string& sender_party_id, const int& message_type, const char * message, const std::size_t datalength, const std::string& sender_module_key);
            /**
             * @brief The function is IMPORTANT it is used by DroneEngageCommunicator as a Main Module to forward messages
             * to other modules.
             * 
             */
            void forwardCommandsToModules(const int& message_type, const Json_de& message);
            /**
             * @brief Get the Camera List object that defines all camera devices attached to all camera modules.
             * 
             * @return Json 
             */
            Json getCameraList() const;

            bool handleDeadModules();

            void handleOnAndruavServerConnection (const int status);
            
            Json getModuleListAsJSON();

            /**
             * @brief Check if any module of a given class is still alive (not dead).
             * @param module_class The module class to check (e.g., MODULE_CLASS_VIDEO)
             * @param exclude_module_id Optional module ID to exclude from the check
             * @return true if at least one alive module of the class exists
             */
            bool hasAliveModuleOfClass(const std::string& module_class, const std::string& exclude_module_id = "") const;

            /**
             * @brief ids of alive modules of a class (P3-03: the supervisor's
             * legacy module-class required-capability fallback).
             */
            std::vector<std::string> aliveModuleIdsOfClass (const std::string& module_class) const;

            /**
             * @brief send an intermodule ("uv") message to ONE module by id.
             * Used by the capability registry (6542 fetch) and the supervisor
             * (6543 invoke).
             * @return false when the module is unknown or dead.
             */
            bool sendIntermoduleToModule (const std::string& module_id, const int message_type, const Json_de& ms);

            /**
             * @brief TASK-SU-03: publish the configured static "location"
             * (legacy alias: "baselocation") as the unit location when no
             * module has reported a 9102 for STATIC_LOCATION_TIMEOUT_US.
             * Fills the unit's own location_info and broadcasts a 9102
             * (same shape de_mavlink sends) to the subscribed modules.
             * Called from the scheduler once a second; a module-reported
             * 9102 suppresses this source.
             */
            void updateStaticLocation ();

            /**
             * @brief an fcb module has registered at some point since boot
             * (latch; rises once, never falls). Used by the static-location
             * policy and by vehicleClassNow.
             */
            inline bool fcbEverSeen () const { return m_fcb_ever_seen.load(std::memory_order_relaxed); }

            /**
             * @brief AN-0229: a flight controller has reported a real vehicle
             * type (VT not unknown/control-unit) at some point since boot
             * (latch; rises once, never falls). vehicleClassNow uses it for
             * the "static" gate: a phone runs de_mavlink with no FC, so a
             * registered fcb module alone does not make a unit a vehicle.
             */
            inline bool fcTypeEverKnown () const { return m_fc_type_ever_known.load(std::memory_order_relaxed); }

            /**
             * @brief age in seconds of the held last-known position while the
             * unit's position source is stale and no declared static location
             * covers it; -1 when the position source is OK. Published to the
             * web client as roster field "pa".
             */
            inline int64_t positionAgeSeconds () const { return m_pos_age_s.load(std::memory_order_relaxed); }

            /**
             * @brief TASK-SU-04: keep the static "detect" projector's
             * advert aligned with reality. Active only while
             * geo_projection.enabled (+mount_height_m), a "location" is
             * configured AND no alive fcb module exists; an fcb
             * registration withdraws the advert immediately so de_mavlink
             * stays the sole "detect" owner (README E5). Called once a
             * second from the scheduler and at the end of
             * handleModuleRegistration.
             */
            void updateStaticGeoProjection ();

            /**
             * @brief feed a locally-generated droneengage event (e.g. the
             * static projector's detect.detected) through the exact same
             * path a module's TYPE_AndruavMessage_Sync_EventFire takes.
             */
            void fireUnitEvent (const std::string& d, const Json_de& payload);

            /**
             * @brief GE-06: an operator 1086 "fire" is a locally accepted
             * event - forward it to the one module owning the event's
             * namespace in the capability registry. Runs with or without
             * a v2 package; the 1086 permission gate already ran upstream.
             */
            void forwardOperatorEventToOwner (const std::string& d, const Json_de& payload);

            /**
             * @brief TASK-33 (GL-0040): merge one module's 6547 board CPU
             * report into the unit aggregator. @p module_key is the
             * sender's module key (the "k" the GCS uses for the module
             * list / health). Thread-safe - called from the consumer
             * thread (module reports) and the scheduler (de_comm's own
             * board report).
             */
            void onModuleCpuReport (const std::string& module_key, const Json_de& report);

            /**
             * @brief the aggregator's per-second tick; returns a
             * UNIT_CPU_EVENT_* bitmask (unit transition edges +
             * SUMMARY_DUE every cpu_monitor.summary_s).
             */
            int tickUnitCpu (const uint64_t now_ms);

            /**
             * @brief build the 1008 payloads tick() asked for:
             * MI=1/2 transition warning, MI=3 periodic summary.
             */
            Json_de buildUnitCpuWarning (const bool became_super_busy, const uint64_t now_ms);
            Json_de buildUnitCpuSummary (const uint64_t now_ms);

            /// apply the module's cpu_monitor config to the aggregator
            void configureUnitCpu (const de::comm::CpuMonitorConfig& config);

        public:

            void setMessageOnReceive (void (*onReceive)(const char *, int len))
            {
                m_OnReceive = onReceive;
            }
        
            void onReceive (const char * message, int len, struct sockaddr_in *  sock) override;
            void onReceive (const char * message, int len, struct sockaddr_un *  sock) override;
            void (*m_OnReceive)(const char *, int len) = nullptr;
        
        private:
            void consumerThreadFunc();
            void forwardMessageToModule (const char * message, const std::size_t datalength, const MODULE_ITEM_TYPE * module_item);
            bool handleModuleRegistration (const Json& msg_cmd, const struct sockaddr_in* ssock, TRANSPORT_TYPE transport = TRANSPORT_TYPE::UDP);
            bool handleModuleRegistration (const Json& msg_cmd, const struct sockaddr_un* ssock, TRANSPORT_TYPE transport = TRANSPORT_TYPE::UNIX_DGRAM);
            bool handleModuleStop (const Json& msg_cmd, const uint64_t& now);
            void applyModuleDeadCleanup (MODULE_ITEM_TYPE * module_item);

            /**
             * @brief called by handleModuleRegistration to update subscribed messages for a module.
             * 
             * @param module_id 
             * @param message_array 
             * 
             * @return true module has been added.
             * @return false no new modules.
             */
            bool updateModuleSubscribedMessages (const std::string& module_id, const Json& message_array);

            
            bool updateUavosPermission (const Json& module_permissions);


            
            void updateCameraList(const std::string& module_id, const Json& msg_cmd);

            
            void cleanOrphanCameraEntries (const std::string& module_id, const uint64_t time_now);

            
            void checkLicenseStatus(MODULE_ITEM_TYPE * module_item);

            /**
             * @brief map a sender socket address back to its registered
             * module (P3-02: the advert/state sender's identity).
             * @return nullptr when the sender is not a known module.
             */
            MODULE_ITEM_TYPE * findModuleByAddress (const struct sockaddr_in* ssock) const;
            MODULE_ITEM_TYPE * findModuleByAddress (const struct sockaddr_un* ssock) const;

            /**
             * @brief GL-0072: true when a live fcb (nav adapter) module is
             * already registered - the new registration is a duplicate and
             * must be refused so it cannot steal FC routing. Journals and
             * errorToGcs a warning (throttled 30 s per module_id).
             */
            bool refuseDuplicateNavAdapter (const std::string& module_id,
                                            const std::string& src,
                                            const uint64_t& now);

            /**
             * @brief GL-0135: true when the advert carries the GL-0133
             * sim flag and this is a production build. Always false in a
             * sim build, so de_comm_sim accepts sim modules.
             */
            bool shouldRefuseSimAdvert (const Json_de& msg_cmd) const;

            /**
             * @brief GL-0135: log + journal + GCS alert for a refused sim
             * module - once for each module id, not once per advert.
             */
            void refuseSimModule (const std::string& module_id,
                                  const std::string& src);

            /**
             * @brief fills the unit location from a module-reported 9102
             * message (la/ln degE7, a/r mm, ha mm, y cdeg) and stamps
             * m_last_module_location_time for updateStaticLocation().
             */
            void updateUnitLocationFromModule (const Json_de& ms);

            /**
             * @brief shared Sync_EventFire handling used by both
             * parseIntermoduleMessage variants and fireUnitEvent():
             * dedupe via acceptEventDelivery, then the v2 supervisor when
             * a package is loaded. allow_fleet=false (an
             * intermodule-only message) keeps the event off the fleet
             * bus; events never reach other units on Sync_EventFire
             * itself (GF-02).
             * @return true when the event was accepted - only an accepted
             * event may be forwarded to its namespace owner (GE-06).
             */
            bool dispatchDroneEvent (const Json& cmd, const std::string& sender,
                                     const bool allow_fleet = true);

            /// false for a duplicate delivery of the same fire (sender|d|n)
            bool acceptEventDelivery (const Json& cmd, const std::string& sender);

            // bounded FIFO of seen (sender|event|nonce) keys for duplicate drops
            std::deque<std::string>  m_received_event_keys_fifo;
            std::set<std::string>    m_received_event_keys;

            /**
             * @brief GE-06: forward a locally accepted Sync_EventFire to
             * the ONE module owning the event's namespace in the
             * capability registry - when that owner exists, is alive and
             * licensed, is subscribed to Sync_EventFire and is not the
             * sender. Anything else forwards nowhere; remote sources
             * never reach here. DE-0307: an unqualified name (no dot -
             * the DRONE_* vehicle-state set) owns no namespace and
             * broadcasts to every subscribed, live, licensed module but
             * the sender instead.
             * @param d event name "<ns>.<rest>", or an unqualified
             *        broadcast name
             * @param sender_module_id firing module's id ("" for an
             *        operator fire or an unknown sender)
             * @param message the wire bytes the receivers get
             * @param cam payload `ed.cam` when present - resolves a
             *        cam-scoped namespace family (perceive_<cam_id>,
             *        MP-0215) to the matching member
             */
            void forwardEventToNamespaceOwner (const std::string& d, const std::string& sender_module_id,
                                               const char * message, const std::size_t datalength,
                                               const std::string& cam = "");

            /**
             * @brief DE-0307: broadcast a locally accepted unqualified
             * event to every module subscribed to Sync_EventFire -
             * same gates as the owner-forward leg per subscriber (alive,
             * licensed, not the sender, never de_comm itself).
             */
            void broadcastEventToSubscribers (const std::string& d, const std::string& sender_module_id,
                                              const char * message, const std::size_t datalength);

            /**
             * @brief the namespace owner of @p d when it may receive the
             * event ("" = none) - GE-06 gate over the capability registry,
             * the Sync_EventFire subscription list and the module table.
             */
            std::string eventForwardTarget (const std::string& d, const std::string& sender_module_id,
                                            const std::string& cam = "");

            /**
             * @brief send the event bytes to ONE module by id - the
             * forward leg's last step over forwardMessageToModule.
             * @return false when the module is unknown or dead.
             */
            bool forwardEventToModule (const std::string& module_id, const char * message, const std::size_t datalength);

        private:

            /**
             * @brief Identifies the type of the module.
             * Modules of the same identical functions should have the same class
             * For example multiple camera modules should have same MODULE_CLASS_VIDEO.
             * 
             */
            std::string m_module_class;

            /**
             * @brief this id identifies this particular module. This can be 
             * FCB_Main, FCB_Secondary ....etc.
             * or CAM_MOD1, CAM_MOD2 ...etc.
             * 
             */
            std::string m_module_id;

            /**
             * @brief this is a GUID key for this module. the difference between
             * m_module_id & m_module_key is that m_module_key should be unique over
             * the whole system.
             * 
             */
            std::string m_module_key;
            
            
            std::string m_module_version;

            std::string m_party_id;
            std::string m_group_id;

            std::time_t m_instance_time_stamp;
    
            /**
             * @brief 
             * list of registered modules mapped by module id
             * 
             */
            MODULE_ITEM_LIST  m_modules_list ;

            
            /**
             * @brief map (message number, List of subscribed modules)
             * @details 
             * callback list mapped by message ids.
             * when this message is received from andruav-server it should be forwarded to 
             * modules listed in vector of this message id.
             * * You need to use @param m_modules_list to get ip & port.
             */
            std::map <int, std::vector<std::string>> m_module_messages;

            /**
             * @brief GL-0072: last duplicate-nav-adapter warning per
             * module_id (monotonic usec) - throttles the journal/GCS alert.
             */
            std::map <std::string, uint64_t> m_dup_fcb_warned;

            /**
             * @brief GL-0135: module ids already refused as sim modules -
             * one error message per module id, not one per advert.
             */
            std::set <std::string> m_sim_refused;

            /**
             * @brief monotonic usec of the last module-reported 9102.
             * Written on the consumer thread, read by the scheduler in
             * updateStaticLocation().
             */
            std::atomic<uint64_t> m_last_module_location_time {0};

            /**
             * @brief set when the first fcb module registers; never reset.
             * Drives the static-location policy's source-lost path and the
             * vehicleClassNow "static" gate.
             */
            std::atomic<bool> m_fcb_ever_seen {false};

            /// AN-0229: set when a module ID first carries a real vehicle type
            std::atomic<bool> m_fc_type_ever_known {false};

            /**
             * @brief seconds since the last module-reported position while
             * source is lost; -1 when position is fresh or nothing was ever
             * had. Written by the scheduler, read by rosterSendLocked ("pa").
             */
            std::atomic<int64_t> m_pos_age_s {-1};

            /**
             * @brief scheduler-thread state for the POS_SOURCE_LOST/BACK
             * transition journal and the one-shot undeclared-location warning.
             */
            bool m_pos_source_lost = false;
            uint64_t m_pos_source_lost_since_us = 0;
            uint64_t m_process_start_us = 0;
            bool m_static_undeclared_warned = false;


            MODULE_CAMERA_LIST m_camera_list;

            
            de::STATUS &m_status = de::STATUS::getInstance();
            
            CUDPCommunicator cUDPClient;
            CUnixDgramCommunicator cUnixClient;

            bool m_exit = false;

            de::comm::CMessageBuffer m_buffer;
            std::thread m_consumerThread;
            bool m_running = true;

            /**
             * @brief TASK-33 (GL-0040): unit CPU aggregator (de_common
             * CCpuAggregator) hosted here - de_comm is the one process
             * that sees every board's 6547 report and owns the GCS link.
             * Guarded by m_cpu_agg_lock (consumer + scheduler threads).
             */
            de::comm::CCpuAggregator m_cpu_aggregator;
            std::mutex m_cpu_agg_lock;
            
    };
}
}
#endif