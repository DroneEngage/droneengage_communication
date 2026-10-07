#ifndef DE_GEO_PROJECTOR_H_
#define DE_GEO_PROJECTOR_H_

/**
 * @brief Static geo-referenced AI detections (TASK-SU-04).
 *
 * On a unit WITHOUT an fcb module (de_mavlink), de_comm projects the AI
 * module's best-object stream
 * (TYPE_AndruavMessage_AI_Recognition_TargetLocation, 1078) onto the
 * ground using the same shared geo_projection.hpp and fires the same
 * capability event "detect.detected" as de_mavlink's CGeoProjector
 * (P3-07). The unit pose is fixed: the configured "location" lat/lng +
 * heading (SU-03) and "geo_projection.mount_height_m" as the height above
 * the ground plane; roll/pitch are 0 and yaw is the configured heading.
 *
 * The camera mount comes from config mount_pitch/yaw/roll_deg, overridden
 * by a gimbal module's live state (ns "gimbal", keys pitch_deg/yaw_deg)
 * read at receive time - not at the AI frame's "tm". While a gimbal is
 * moving this adds an error of up to (gimbal rate * AI latency) in the
 * pointing direction; the projected point lags where the camera actually
 * looked. Unlike de_mavlink there is no pose ring buffer and no
 * rangefinder (the flat ground sits mount_height_m below the camera).
 *
 * Ownership (README E5/S14): the "detect" advert is pushed into the
 * capability registry under de_comm's own module id ONLY while no alive
 * fcb module exists; CUavosModulesManager activates/withdraws it from
 * updateStaticGeoProjection() so there is never more than one "detect"
 * owner on a unit.
 *
 * The class is self-contained like CCapabilityRegistry: outbound traffic
 * goes through the injected fn_* callbacks so the standalone test can
 * record events/state without the bus.
 */

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "../de_common/helpers/geo_projection.hpp"

namespace de
{
namespace comm
{

    class CStaticGeoProjector
    {
        public:
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            static CStaticGeoProjector& getInstance()
            {
                static CStaticGeoProjector instance;
                return instance;
            }

            CStaticGeoProjector(CStaticGeoProjector const&)        = delete;
            void operator=(CStaticGeoProjector const&)             = delete;

        private:
            CStaticGeoProjector() {}

        public:
            ~CStaticGeoProjector() {}

        public:

            /// read the "geo_projection" config block; call once at init
            void init (const Json_de& config);

            /// ns "detect" advert - identical shape to de_mavlink's
            Json_de buildAdvert () const;

            /// mark the advert as pushed into the capability registry
            /// (enables state publishing); clear when it is withdrawn
            inline void onAdvertised (const bool advertised)
            {
                m_caps_advertised = advertised;
                if (!advertised) m_last_fix_us = 0;
            }

            /// "detect" is advertised and the projector consumes the AI bus
            inline bool isActive () const { return m_caps_advertised; }

            /// runtime flag toggled by the detect.enable/disable invokes
            inline bool isEnabled () const { return m_config.enabled; }

            /// config asks for the feature (enabled + a positive
            /// mount_height_m); the manager still decides activation
            /// (needs a "location" and no alive fcb module). The runtime
            /// enable/disable invoke does not affect this - a "disable"
            /// keeps the advert, it only stops the events (P3-07 parity).
            inline bool isConfigured () const
            {
                return m_cfg_enabled && (m_config.mount_height_m > 0.0);
            }

            /// CAPABILITY_INVOKE for ns "detect" arriving in-process
            /// (target module_id == de_comm's id). Returns the 6544-shaped
            /// result {id, ok, err|data}; idempotent by "id".
            Json_de onLocalInvoke (const Json_de& ms);

            /// fixed unit pose from the "location" config, pushed by the
            /// manager each activation tick (heading in degrees, 0 = north)
            void setPose (const double lat_deg, const double lng_deg,
                          const double heading_deg);

            /// ~1 Hz housekeeping; call from the scheduler
            void tick ();

            /// AI bus messages routed from parseIntermoduleMessage(*)
            void onAIAction         (const Json_de& cmd);   // 1076
            void onAIStatus         (const Json_de& cmd);   // 1077
            void onAITargetLocation (const Json_de& cmd);   // 1078

            /// MODULE_STATE for a ns we own; no-op unless advertised
            void publishState (const std::string& ns, const Json_de& changed);

            // ------------ injected plumbing (CUavosModulesManager wires,
            // tests replace) -------------------------------------------

            /// MODULE_STATE for a ns we own -> registry + supervisor
            std::function<void(const std::string& ns, const Json_de& s)>
                fn_publish_state;
            /// Sync_EventFire equivalent -> acceptExternalEvent + supervisor
            std::function<void(const std::string& d, const Json_de& payload)>
                fn_fire_event;
            /// merged 6545 state of ns "gimbal" (empty when none)
            std::function<Json_de()> fn_gimbal_state;
            /// monotonic clock in us - tests inject a manual clock
            std::function<uint64_t()> fn_now_us;

            /// drop all runtime state (tests)
            void reset ();

        private:

            Json_de onCapabilityInvoke (const std::string& id,
                                        const std::string& ns,
                                        const std::string& act,
                                        const Json_de& params,
                                        std::string& err);
            void emitDetection (const double u, const double v,
                                const double bw, const double bh,
                                const double conf,
                                const std::string& cls);
            void setEnabled (const bool enabled);
            std::string selectedClassName () const;
            uint64_t nowUs () const;
            void cacheInvokeResult (const std::string& id, const Json_de& result);
            static const char* aiStateName (const int status);

        private:

            struct StaticGeoProjectorConfig
            {
                bool   enabled         = false;
                double hfov_deg        = 62.2;
                double vfov_deg        = 48.8;
                double k1              = 0.0;
                double k2              = 0.0;
                double mount_pitch_deg = -90.0;
                double mount_yaw_deg   = 0.0;
                double mount_roll_deg  = 0.0;
                double mount_height_m  = 0.0;   ///< required when static
                double min_conf        = 0.6;
                double rate_hz         = 1.0;
                double sigma_att_deg   = 2.0;
                double sigma_alt_m     = 2.0;
            };

            StaticGeoProjectorConfig m_config;
            /// the configured "enabled" flag as read at init - m_config.enabled
            /// is the runtime flag that detect.enable/disable toggles
            bool m_cfg_enabled = false;

            /// fixed unit pose (setPose)
            double m_lat_deg     = 0.0;
            double m_lng_deg     = 0.0;
            double m_heading_deg = 0.0;
            bool   m_pose_set    = false;

            /// class list learned from AI_Recognition_STATUS (a=4, c=names)
            std::vector<std::string> m_class_names;
            /// indices selected by AI_Recognition_ACTION (a=1, i=indices)
            std::vector<int> m_selected_indices;
            int  m_ai_status = -1;

            /// per-class throttle: rate + moved-or-5s gate (same as P3-07)
            struct ThrottleEntry
            {
                uint64_t last_sent_us = 0;
                double   last_lat = 0.0;
                double   last_lng = 0.0;
                double   last_unc_m = 0.0;
            };
            std::map<std::string, ThrottleEntry> m_throttle;

            /// invoke idempotency cache (last 64 ids, same as CModule)
            std::map<std::string, Json_de> m_invoke_results;
            std::deque<std::string>        m_invoke_order;

            uint64_t m_last_fix_us = 0;
            uint64_t m_last_state_pub_us = 0;
            bool     m_caps_advertised = false;
    };

} // namespace comm
} // namespace de

#endif
