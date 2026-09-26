#ifndef MISSION_MANAGER_BASE_H_
#define MISSION_MANAGER_BASE_H_


#include "../de_common/helpers/json_nlohmann.hpp"
#include <set>
#include <deque>
#include <string>
using Json_de = nlohmann::json;

namespace de
{
namespace mission
{
    class CMissionManagerBase
    {
        public:

            
            static CMissionManagerBase& getInstance()
            {
                static CMissionManagerBase instance;

                return instance;
            }

            CMissionManagerBase(CMissionManagerBase const&)       = delete;
            void operator=(CMissionManagerBase const&)            = delete;

        
            // Note: Scott Meyers mentions in his Effective Modern
            //       C++ book, that deleted functions should generally
            //       be public as it results in better error messages
            //       due to the compilers behavior to check accessibility
            //       before deleted status

        protected:

            CMissionManagerBase()
            {
                
            }

            
        public:
            
            ~CMissionManagerBase ()
            {

            }

        public:

            virtual void extractPlanModule (const Json_de& plan); 
        
            
            //virtual void mavlinkMissionItemStartedEvent (const int mission_id);
            virtual void fireWaitingCommands (const std::string de_event_sid);
            virtual void fireWaitingCommands (const std::string de_event_sid, const Json_de& event_data);
            virtual void getCommandsAttachedToMavlinkMission(const std::string mission_i);

            /**
             * @brief called when de_mavlink reports a mission restart/rewind
             *  ("rs": true on TYPE_AndruavMessage_Mission_Item_Sequence).
             *  Resets the per-seq de-duplication so re-flown legs re-fire.
             */
            virtual void onMavlinkMissionRestart();

            /**
             * @brief E4/E5 hygiene for an incoming Sync_EventFire before
             *  fireWaitingCommands: drops duplicate deliveries (bounded FIFO
             *  of sender|d|n keys; events without "n" are always accepted)
             *  and events whose "sc" differs from this unit's plan scope
             *  (when both are non-empty).
             * 
             * @param cmd message "ms" object
             * @param sender ANDRUAV_PROTOCOL_SENDER value, "" if unknown
             * @return true when the event should be processed
             */
            virtual bool acceptExternalEvent (const Json_de& cmd, const std::string& sender);

        protected:

            inline void addModuleMissionItem(std::string id, Json_de item) {
                // Move the unique_ptr into the map
                m_module_missions[id].push_back(item);
                
            }

            
            inline void addModuleMissionItemByEvent(std::string de_event_sid, Json_de item) {
                // Move the unique_ptr into the map
                m_module_missions_by_de_events[de_event_sid].push_back(item);
                
            }
            
            

        public:
            
                void clearModuleMissionItems ();
                
                

        protected:

            std::map <std::string, std::vector<Json_de>> m_module_missions; // = std::map <int, std::unique_ptr<Json_de>> (new std::map <int, std::unique_ptr<Json_de>>);
            std::map <std::string, std::vector<Json_de>> m_module_missions_by_de_events;

            std::string m_last_executed_mission_id = "";
            std::set<std::string> m_events_being_fired;

            // optional plan scope (de_mission.event_scope): filters incoming events
            std::string m_event_scope;
            // bounded FIFO of seen (sender|event|nonce) keys for duplicate drops
            std::deque<std::string>  m_received_event_keys_fifo;
            std::set<std::string>    m_received_event_keys;
    };

}
}


#endif