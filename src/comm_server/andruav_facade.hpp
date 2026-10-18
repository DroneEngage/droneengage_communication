#ifndef ANDRUAV_FACADE_H_
#define ANDRUAV_FACADE_H_

namespace de
{

namespace andruav_servers 
{
    enum ENUM_TASK_SCOPE
    {
        SCOPE_GLOBAL    =0,
        SCOPE_ACCOUNT   =1,
        SCOPE_GROUP     =2,
        SCOPE_PARTY_ID  =3
    };

    /**
     * @brief High level APIs sent to Andruav Communication Server
     * 
     */
    class CAndruavFacade
    {
        public:
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            
            static CAndruavFacade& getInstance()
            {
                static CAndruavFacade instance;

                return instance;
            };

        public:
            CAndruavFacade(CAndruavFacade const&) = delete;
            void operator=(CAndruavFacade const&) = delete;

        private:

            CAndruavFacade() 
            {
            };
    
        public:
            
            ~CAndruavFacade (){};
            
        
        public:
            void API_sendID (const std::string& target_party_id) const ;
            void API_requestID (const std::string& target_party_id) const ;
            void API_sendCameraList (const bool reply, const std::string& target_party_id) const ;
            void API_sendErrorMessage (const std::string& target_party_id, const int& error_number, const int& info_type, const int& notification_type, const std::string& description) const ;

            /**
             * @brief TYPE_AndruavMessage_Error INFO report that a DE plan's
             *  module part was applied, echoing its plan_hash ("ph") with
             *  source "comm" ("pm") so the GCS can verify consistency with
             *  the FC-side upload.
             */
            void API_sendPlanApplied (const std::string& target_party_id, const std::string& plan_hash, const int& items_count) const ;
     
            void API_loadTasksByScope (const ENUM_TASK_SCOPE scope, const int task_type) const;
            void API_loadTasksByScopeGlobal (const int task_type) const;
            void API_loadTasksByScopeAccount (const int task_type) const;
            void API_loadTasksByScopeGroup (const int task_type) const;
            void API_loadTasksByScopePartyID (const int task_type) const;

            void API_loadTask (const int larger_than_SID, const std::string& account_id, const std::string& party_sid, const std::string& group_name, const std::string& sender, const std::string& receiver, const int msg_type, bool is_permanent ) const;

            void API_sendPrepherals (const std::string& target_party_id) const ;
            void API_sendCommunicationLineStatus(const std::string&  target_party_id, const bool on_off) const;

            void API_sendConfigTemplate(const std::string& target_party_id, const std::string& module_key, const Json_de& json_file_content_json, const bool reply);
            
            void sendLocationInfo (const std::string& target_party_id) const;

            /**
             * @brief Send TYPE_AndruavMessage_MODULE_HEALTH_STATUS with this process's
             * current memory/trend/status. Called periodically from the scheduler.
             * Skips sending if /proc/self/status is unavailable.
             */
            void sendMemoryStatus (const std::string& target_party_id);

            /**
             * @brief TYPE_AndruavMessage_Error (1008) unit CPU transition
             * warning (TASK-33 / GL-0040): MI=CPU_SUPER_BUSY/CPU_FREE, CP
             * detail object. The payload is built by
             * CCpuAggregator::deBuildUnitCpuWarning(). Goes through the
             * normal outbound queue - delivered after a reconnect.
             */
            void sendUnitCpuWarning (const Json_de& payload);

            /**
             * @brief TYPE_AndruavMessage_Error (1008) periodic unit CPU
             * summary (MI=CPU_SUMMARY, NT=INFO), payload built by
             * CCpuAggregator::deBuildUnitCpuSummary(). Sent only while a
             * server is connected and NEVER queued offline - a stale
             * summary after reconnect would be worthless noise.
             */
            void sendUnitCpuSummary (const Json_de& payload);

        protected:

            void API_sendCMD (const std::string& target_party_id, const int command_type, const Json_de& msg) const;
            const std::string API_sendCMDDummy (const std::string& target_party_id, const int command_type, const Json_de& msg) const; 
    };

}

}

#endif
