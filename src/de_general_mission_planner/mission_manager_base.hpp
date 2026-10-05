#ifndef MISSION_MANAGER_BASE_H_
#define MISSION_MANAGER_BASE_H_


#include "../de_common/helpers/json_nlohmann.hpp"
#include <set>
#include <deque>
#include <string>
using Json_de = nlohmann::json;

// top-level field on a dispatched module command carrying the event payload
#define EVENT_DATA "ed"

namespace de
{
namespace mission
{
    /**
     * @brief fresh nonce for a new Sync_EventFire occurrence:
     *  "<ms-since-epoch>-<counter>".
     */
    std::string makeEventNonce ();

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

            /**
             * @brief extract a DE plan's module items. 
             * @return true when a de_plan was parsed and applied successfully
             */
            virtual bool extractPlanModule (const Json_de& plan); 

            /**
             * @brief consumes the pending plan-applied report: returns true
             *  once per applied plan that carried a plan_hash. Uploads report
             *  immediately via the parser; a boot reload of de_plan.json is
             *  reported on the first server registration.
             * 
             * @param plan_hash out: applied plan's hash
             * @param items_count out: number of module items in the plan
             */
            inline bool takePendingPlanReport (std::string& plan_hash, int& items_count)
            {
                if (m_plan_report_pending == false) return false;
                m_plan_report_pending = false;
                plan_hash = m_applied_plan_hash;
                items_count = m_applied_plan_items;
                return true;
            }
        
            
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

            /**
             * @brief called when the LOCAL de_mavlink reports
             *  MISSION_ITEM_REACHED ("d_f_ms" with m.sequence on the
             *  intermodule bus). Dispatches module commands whose module item
             *  carries "tr": "reached" and ls == seq. De-duplicated by
             *  m_last_reached_mission_id; a repeat of the same seq is ignored.
             * 
             * @param seq reached FC mission item seq as string (ls key format)
             */
            virtual void onMavlinkMissionItemReached (const std::string seq);

        protected:

            /**
             * @brief shared dispatch loop: runs each command through the
             *  comm parser and forwards it to local modules. When event_data
             *  is a non-empty object each dispatched command is a COPY with
             *  top-level "ed" = event_data ("ms" untouched); otherwise the
             *  command is dispatched unchanged.
             * 
             * @param cmds stored module commands
             * @param event_data optional Sync_EventFire "m" payload
             */
            void dispatchModuleCommands (const std::vector<Json_de>& cmds, const Json_de& event_data);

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
            // module items with "tr": "reached" - fire on MISSION_ITEM_REACHED(ls)
            std::map <std::string, std::vector<Json_de>> m_module_missions_on_reached;

            std::string m_last_executed_mission_id = "";
            std::string m_last_reached_mission_id = "";
            std::set<std::string> m_events_being_fired;

            // plan_hash of the applied plan + a pending-report flag for the
            // once-per-plan GCS echo (survives until the server link is up)
            std::string m_applied_plan_hash;
            int  m_applied_plan_items = 0;
            bool m_plan_report_pending = false;

            // optional plan scope (de_mission.event_scope): filters incoming events
            std::string m_event_scope;
            // bounded FIFO of seen (sender|event|nonce) keys for duplicate drops
            std::deque<std::string>  m_received_event_keys_fifo;
            std::set<std::string>    m_received_event_keys;
    };

}
}


#endif