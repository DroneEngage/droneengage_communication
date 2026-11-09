#ifndef DE_GEO_PROJECTOR_H_
#define DE_GEO_PROJECTOR_H_

/**
 * @brief Static geo-referenced detections (TASK-SU-04), now a thin
 * PoseSource over the shared projector core (de_common
 * de_libs/geo_projector_core.hpp).
 *
 * On a unit WITHOUT an fcb module (de_mavlink), de_comm projects the
 * perceivers' observation frames (obs, 6546) onto the ground and fires the
 * same capability event "detect.detected" as de_mavlink. Everything about
 * HOW (throttle, class, camera by cam_id, advert, enable/disable) lives in
 * the core; this class only supplies the pose: the fixed unit location +
 * heading from the "location" config (SU-03), the mount height above flat
 * ground, and a gimbal module's live pitch/yaw (ns "gimbal") read at
 * receive time. No pose ring buffer and no rangefinder.
 *
 * Ownership (README E5/S14): the "detect" advert is pushed into the
 * capability registry under de_comm's own module id ONLY while no alive
 * fcb module exists; CUavosModulesManager activates/withdraws it from
 * updateStaticGeoProjection(), so there is never more than one "detect"
 * owner on a unit. Outbound traffic goes through the injected fn_*
 * callbacks so the standalone test can record it without the bus.
 */

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "../de_common/de_libs/geo_projector_core.hpp"

namespace de
{
namespace comm
{

    class CStaticGeoProjector : public de::geo::IPoseSource
    {
        public:
            static CStaticGeoProjector& getInstance()
            {
                static CStaticGeoProjector instance;
                return instance;
            }

            CStaticGeoProjector(CStaticGeoProjector const&)        = delete;
            void operator=(CStaticGeoProjector const&)             = delete;

        private:
            CStaticGeoProjector();

        public:
            ~CStaticGeoProjector() {}

        public:

            /// read the "geo_projection" config block; call once at init
            void init (const Json_de& config);

            Json_de buildAdvert () const;

            /// mark the advert as pushed into the capability registry
            /// (enables state publishing); clear when it is withdrawn
            void onAdvertised (const bool advertised) { m_core.onAdvertised(advertised); }

            /// "detect" is advertised and the projector consumes the AI bus
            bool isActive () const { return m_core.advertised(); }

            /// runtime flag toggled by the detect.enable/disable invokes
            bool isEnabled () const { return m_core.isEnabled(); }

            /// config asks for the feature (enabled + a positive
            /// mount_height_m); the manager still decides activation
            /// (needs a "location" and no alive fcb module). A runtime
            /// "disable" keeps the advert, it only stops the events.
            bool isConfigured () const
            {
                return m_cfg_enabled && (m_core.config().mount_height_m > 0.0);
            }

            /// CAPABILITY_INVOKE for ns "detect" arriving in-process;
            /// returns the 6544-shaped result {id, ok, err|data}, idempotent by "id"
            Json_de onLocalInvoke (const Json_de& ms);

            /// fixed unit pose from the "location" config (heading in degrees, 0 = north)
            void setPose (const double lat_deg, const double lng_deg, const double heading_deg);

            /// ~1 Hz housekeeping; call from the scheduler
            void tick () { m_core.tick(); }

            /// AI bus messages routed from parseIntermoduleMessage(*)
            void onAIStatus    (const Json_de& cmd) { m_core.onAIStatus(cmd); }       // 1077
            void onObservations(const Json_de& ms);                                   // 6546

            /// MODULE_STATE for a ns we own; no-op unless advertised
            void publishState (const std::string& ns, const Json_de& changed);

            // ------------ injected plumbing (CUavosModulesManager wires,
            // tests replace) -------------------------------------------

            /// MODULE_STATE for a ns we own -> registry + supervisor
            std::function<void(const std::string& ns, const Json_de& s)> fn_publish_state;
            /// Sync_EventFire equivalent -> acceptEventDelivery + supervisor
            std::function<void(const std::string& d, const Json_de& payload)> fn_fire_event;
            /// merged 6545 state of ns "gimbal" (empty when none)
            std::function<Json_de()> fn_gimbal_state;
            /// monotonic clock in us - tests inject a manual clock
            std::function<uint64_t()> fn_now_us;

            /// drop all runtime state (tests)
            void reset ();

            // de::geo::IPoseSource
            bool poseAt (const uint64_t t_frame_us, de::geo::GeoPoseFix& out) override;

        private:
            de::geo::CGeoProjectorCore m_core;
            bool   m_cfg_enabled = false;
            double m_lat_deg = 0.0, m_lng_deg = 0.0, m_heading_deg = 0.0;
            bool   m_pose_set = false;

            /// invoke idempotency cache (last 64 ids, same as CModule)
            std::map<std::string, Json_de> m_invoke_results;
            std::deque<std::string>        m_invoke_order;
    };

} // namespace comm
} // namespace de

#endif
