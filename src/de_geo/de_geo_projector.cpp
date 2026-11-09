#include <iostream>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../version.h"
#include "de_geo_projector.hpp"

using namespace de::comm;

static constexpr size_t INVOKE_CACHE_MAX = 64;   // same as CModule's helper


CStaticGeoProjector::CStaticGeoProjector ()
{
    m_core.fn_now_us       = [this]() { return fn_now_us ? fn_now_us() : get_time_usec_monotonic(); };
    m_core.fn_publish_state = [this](const Json_de& s) { publishState(de::geo::GEO_CAP_NS, s); };
    m_core.fn_fire_event   = [this](const Json_de& p) { if (fn_fire_event) fn_fire_event(std::string(de::geo::GEO_CAP_NS) + "." + de::geo::GEO_CAP_EVENT_DETECTED, p); };
    m_core.fn_log_error    = [](const std::string& line)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << line << _NORMAL_CONSOLE_TEXT_ << std::endl;
    };
}

void CStaticGeoProjector::init (const Json_de& config)
{
    m_core.init(config);
    m_cfg_enabled = m_core.isEnabled();

    if (m_cfg_enabled && (m_core.config().mount_height_m <= 0.0))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "geo_projection: enabled but mount_height_m is "
                     "missing or <= 0 - the static projector stays off" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}

Json_de CStaticGeoProjector::buildAdvert () const
{
    return m_core.buildAdvert("droneengage_communication", std::string(version_string));
}

void CStaticGeoProjector::setPose (const double lat_deg, const double lng_deg, const double heading_deg)
{
    m_lat_deg = lat_deg; m_lng_deg = lng_deg; m_heading_deg = heading_deg;
    m_pose_set = true;
}

bool CStaticGeoProjector::poseAt (const uint64_t, de::geo::GeoPoseFix& out)
{
    if (!m_pose_set) return false;

    // fixed pose: the camera looks from mount_height_m above the flat ground at the mount base
    out.att  = {0.0, 0.0, de::geo::geoDeg2Rad(m_heading_deg)};
    out.pose = {m_lat_deg, m_lng_deg, m_core.config().mount_height_m};
    out.rangefinder_m = -1.0;

    // a gimbal module's live state overrides the configured mount pitch/yaw (read at receive time)
    const Json_de gimbal = fn_gimbal_state ? fn_gimbal_state() : Json_de();
    if (gimbal.is_object())
    {
        if (gimbal.contains("pitch_deg") && gimbal["pitch_deg"].is_number())
        {
            out.has_mount_pitch = true; out.mount_pitch_deg = gimbal["pitch_deg"].get<double>();
        }
        if (gimbal.contains("yaw_deg") && gimbal["yaw_deg"].is_number())
        {
            out.has_mount_yaw = true; out.mount_yaw_deg = gimbal["yaw_deg"].get<double>();
        }
    }
    return true;
}

void CStaticGeoProjector::onObservations (const Json_de& ms)
{
    if (!m_core.advertised()) return;
    m_core.onObservations(ms, *this);
}

Json_de CStaticGeoProjector::onLocalInvoke (const Json_de& ms)
{
    const std::string id = ms.value("id", std::string());

    // a resent invoke replays the cached result (the supervisor resends a timed-out invoke once)
    const auto cached = m_invoke_results.find(id);
    if (!id.empty() && cached != m_invoke_results.end()) return cached->second;

    std::string err;
    const Json_de data = m_core.invoke(ms.value("ns", std::string()), ms.value("act", std::string()), err);
    const Json_de result = err.empty() ? Json_de{{"id", id}, {"ok", true}, {"data", data}}
                                       : Json_de{{"id", id}, {"ok", false}, {"err", err}};
    if (id.empty()) return result;

    m_invoke_order.push_back(id);
    m_invoke_results[id] = result;
    while (m_invoke_order.size() > INVOKE_CACHE_MAX)
    {
        m_invoke_results.erase(m_invoke_order.front());
        m_invoke_order.pop_front();
    }
    return result;
}

void CStaticGeoProjector::publishState (const std::string& ns, const Json_de& changed)
{
    if (m_core.advertised() && fn_publish_state) fn_publish_state(ns, changed);
}

void CStaticGeoProjector::reset ()
{
    m_core.reset();
    m_cfg_enabled = false;
    m_pose_set = false;
    m_invoke_results.clear();
    m_invoke_order.clear();
}
