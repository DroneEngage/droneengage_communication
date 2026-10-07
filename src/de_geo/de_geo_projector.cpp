#include <chrono>
#include <cmath>
#include <iostream>

#include "../de_common/de_databus/messages.hpp"
#include "../de_common/helpers/ai_box.hpp"
#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../version.h"
#include "de_geo_projector.hpp"

using namespace de::comm;
using namespace de::geo;

/// re-report a steady detection after this gap (us) - same as P3-07
static constexpr uint64_t STEADY_RESEND_US = 5000000;
/// invoke result cache depth - same as CModule's helper
static constexpr size_t INVOKE_CACHE_MAX = 64;


void CStaticGeoProjector::init (const Json_de& config)
{
    if (!config.is_object()) return;

    m_config.enabled         = config.value("enabled",         m_config.enabled);
    m_config.hfov_deg        = config.value("hfov_deg",        m_config.hfov_deg);
    m_config.vfov_deg        = config.value("vfov_deg",        m_config.vfov_deg);
    m_config.k1              = config.value("k1",              m_config.k1);
    m_config.k2              = config.value("k2",              m_config.k2);
    m_config.mount_pitch_deg = config.value("mount_pitch_deg", m_config.mount_pitch_deg);
    m_config.mount_yaw_deg   = config.value("mount_yaw_deg",   m_config.mount_yaw_deg);
    m_config.mount_roll_deg  = config.value("mount_roll_deg",  m_config.mount_roll_deg);
    m_config.mount_height_m  = config.value("mount_height_m",  m_config.mount_height_m);
    m_config.min_conf        = config.value("min_conf",        m_config.min_conf);
    m_config.rate_hz         = config.value("rate_hz",         m_config.rate_hz);
    m_config.sigma_att_deg   = config.value("sigma_att_deg",   m_config.sigma_att_deg);
    m_config.sigma_alt_m     = config.value("sigma_alt_m",     m_config.sigma_alt_m);
    m_cfg_enabled            = m_config.enabled;

    if (m_cfg_enabled && (m_config.mount_height_m <= 0.0))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "geo_projection: enabled but "
                     "mount_height_m is missing or <= 0 - the static projector "
                     "stays off" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}


Json_de CStaticGeoProjector::buildAdvert () const
{
    const Json_de actions =
    {
        {"enable",  {{"desc", "Turn the AI-detection ground projector on"}}},
        {"disable", {{"desc", "Turn the AI-detection ground projector off"}}}
    };

    const Json_de events =
    {
        {"detected", {
            {"desc", "An AI detection was projected to the ground"},
            {"payload", {
                {"class",   {{"type", "string"}, {"optional", true},
                             {"desc", "selected class name or null"}}},
                {"conf",    {{"type", "number"}}},
                {"pos",     {{"type", "geo"}, {"desc", "[lat,lng,0]"}}},
                {"unc_m",   {{"type", "number"}, {"desc", "~95% radius (m)"}}},
                {"range_m", {{"type", "number"}, {"desc", "horizontal distance (m)"}}},
                {"src",     {{"type", "enum"}, {"values", {"ai"}}}}
            }}
        }}
    };

    const Json_de state =
    {
        {"enabled",        {{"type", "bool"}}},
        {"ai",             {{"type", "enum"},
                            {"values", {"lost", "detected", "enabled", "disabled"}},
                            {"optional", true},
                            {"desc", "last AI_Recognition_STATUS seen"}}},
        {"last_fix_age_s", {{"type", "number"},
                            {"desc", "seconds since the last projected detection"}}}
    };

    return
    {
        {"schema",  "de.cap/1"},
        {"ns",      "detect"},
        {"module",  "droneengage_communication"},
        {"ver",     std::string(version_string)},
        {"actions", actions},
        {"events",  events},
        {"state",   state}
    };
}


Json_de CStaticGeoProjector::onLocalInvoke (const Json_de& ms)
{
    const std::string id = ms.value("id", std::string());

    // a resent invoke replays the cached result (the supervisor resends a
    // timed-out invoke verbatim once)
    if (!id.empty())
    {
        const auto it = m_invoke_results.find(id);
        if (it != m_invoke_results.end())
        {
            return it->second;
        }
    }

    std::string err;
    const Json_de params = ms.contains("p") && ms["p"].is_object()
                         ? ms["p"] : Json_de::object();
    const Json_de data = onCapabilityInvoke(id, ms.value("ns", std::string()),
                                            ms.value("act", std::string()),
                                            params, err);

    Json_de result;
    if (err.empty())
    {
        result = {{"id", id}, {"ok", true}, {"data", data}};
    }
    else
    {
        result = {{"id", id}, {"ok", false}, {"err", err}};
    }

    if (!id.empty()) cacheInvokeResult(id, result);
    return result;
}


Json_de CStaticGeoProjector::onCapabilityInvoke (const std::string& id,
                                               const std::string& ns,
                                               const std::string& act,
                                               const Json_de& params,
                                               std::string& err)
{
    (void) id; (void) params;

    if (ns != "detect")
    {
        err = "unknown namespace " + ns;
        return Json_de::object();
    }

    if (act == "enable")
    {
        setEnabled(true);
        return {{"enabled", true}};
    }

    if (act == "disable")
    {
        setEnabled(false);
        return {{"enabled", false}};
    }

    err = "unknown action " + ns + "." + act;
    return Json_de::object();
}


void CStaticGeoProjector::cacheInvokeResult (const std::string& id,
                                             const Json_de& result)
{
    if (!m_invoke_results.count(id)) m_invoke_order.push_back(id);
    m_invoke_results[id] = result;
    while (m_invoke_order.size() > INVOKE_CACHE_MAX)
    {
        m_invoke_results.erase(m_invoke_order.front());
        m_invoke_order.pop_front();
    }
}


void CStaticGeoProjector::setEnabled (const bool enabled)
{
    if (m_config.enabled == enabled) return;
    m_config.enabled = enabled;
    publishState("detect", {{"enabled", enabled}});

    std::cout << _INFO_CONSOLE_BOLD_TEXT << "geo_projection (static): "
              << (enabled ? "enabled" : "disabled") << _NORMAL_CONSOLE_TEXT_
              << std::endl;
}


void CStaticGeoProjector::setPose (const double lat_deg, const double lng_deg,
                                   const double heading_deg)
{
    m_lat_deg     = lat_deg;
    m_lng_deg     = lng_deg;
    m_heading_deg = heading_deg;
    m_pose_set    = true;
}


/**
 * ~1 Hz housekeeping from the scheduler: keep "last_fix_age_s" current so
 * the GCS sees the fix age growing between events (same as P3-07).
 */
void CStaticGeoProjector::tick ()
{
    if (!m_caps_advertised || !m_config.enabled) return;

    const uint64_t now = nowUs();
    if (now - m_last_state_pub_us < 1000000) return;
    m_last_state_pub_us = now;

    if (m_last_fix_us == 0) return;

    publishState("detect", {{"last_fix_age_s", (now - m_last_fix_us) / 1e6}});
}


const char* CStaticGeoProjector::aiStateName (const int status)
{
    switch (status)
    {
        case TrackingTarget_STATUS_AI_Recognition_LOST:      return "lost";
        case TrackingTarget_STATUS_AI_Recognition_DETECTED:  return "detected";
        case TrackingTarget_STATUS_AI_Recognition_ENABLED:   return "enabled";
        case TrackingTarget_STATUS_AI_Recognition_DISABLED:  return "disabled";
        default:                                             return "disabled";
    }
}


void CStaticGeoProjector::onAIAction (const Json_de& cmd)
{
    // learn the selected classes: AI_Recognition_ACTION a=SEARCH, i=[indices]
    if (!cmd.contains("a") || !cmd["a"].is_number_integer()) return;
    if (cmd["a"].get<int>() != TrackingTarget_ACTION_AI_Recognition_SEARCH) return;
    if (!cmd.contains("i") || !cmd["i"].is_array()) return;

    m_selected_indices.clear();
    for (const Json_de& idx : cmd["i"])
    {
        if (idx.is_number_integer()) m_selected_indices.push_back(idx.get<int>());
    }
}


void CStaticGeoProjector::onAIStatus (const Json_de& cmd)
{
    if (!cmd.contains("a") || !cmd["a"].is_number_integer()) return;
    const int a = cmd["a"].get<int>();

    if (a == TrackingTarget_STATUS_AI_Recognition_CLASS_LIST)
    {
        m_class_names.clear();
        if (cmd.contains("c") && cmd["c"].is_array())
        {
            for (const Json_de& n : cmd["c"])
            {
                if (n.is_string()) m_class_names.push_back(n.get<std::string>());
            }
        }
        return;
    }

    if (a == m_ai_status) return;
    m_ai_status = a;

    publishState("detect", {{"ai", aiStateName(a)}});
}


void CStaticGeoProjector::onAITargetLocation (const Json_de& cmd)
{
    if (!m_config.enabled || !m_caps_advertised) return;

    // best object box: b {x,y,w,h} 0..1 top-left corner; optional conf,
    // class_id/class_name (B4-01) and tm. "tm"/latency are ignored: the
    // pose is fixed, and a live gimbal angle is read at receive time (the
    // documented residual error).
    if (!cmd.contains("b") || !cmd["b"].is_object()) return;
    const Json_de& b = cmd["b"];

    de::ai::AiBox box;
    if (!de::ai::aiBoxParse(b, box)) return;

    if (box.confidence < m_config.min_conf) return;

    // B4-01: the detected class wins; a legacy box falls back to the
    // 1076-selected class
    const std::string cls = de::ai::aiBoxClassName(box, m_class_names,
                                                 selectedClassName());
    const double u = geoBoxToCentered(box.x) + box.w / 2.0;
    const double v = geoBoxToCentered(box.y) + box.h / 2.0;

    emitDetection(u, v, box.w, box.h, box.confidence, cls);
}


void CStaticGeoProjector::emitDetection (const double u, const double v,
                                         const double bw, const double bh,
                                         const double conf,
                                         const std::string& cls)
{
    if (!m_pose_set) return;

    // fixed pose: configured location + heading; the camera looks from
    // mount_height_m above the flat ground at the mount base.
    const GeoAttitude att = {0.0, 0.0, geoDeg2Rad(m_heading_deg)};
    const GeoPose pose    = {m_lat_deg, m_lng_deg, m_config.mount_height_m};

    GeoMountParams mount = {m_config.mount_pitch_deg,
                            m_config.mount_yaw_deg,
                            m_config.mount_roll_deg};

    // a gimbal module's live state overrides the configured mount angles
    // (ns "gimbal", keys pitch_deg/yaw_deg - read at receive time)
    if (fn_gimbal_state)
    {
        const Json_de gimbal = fn_gimbal_state();
        if (gimbal.is_object())
        {
            if (gimbal.contains("pitch_deg") && gimbal["pitch_deg"].is_number())
            {
                mount.pitch_deg = gimbal["pitch_deg"].get<double>();
            }
            if (gimbal.contains("yaw_deg") && gimbal["yaw_deg"].is_number())
            {
                mount.yaw_deg = gimbal["yaw_deg"].get<double>();
            }
        }
    }

    const GeoCameraParams cam = {m_config.hfov_deg, m_config.vfov_deg,
                                 m_config.k1, m_config.k2};

    // no rangefinder on a static mount
    const GeoProjectionResult r = geoProjectToGround(
        u, v, bw, bh, cam, mount, att, pose,
        m_config.sigma_att_deg, m_config.sigma_alt_m, -1.0);
    if (!r.ok) return;

    // a successful projection counts as a fix even if the event is throttled
    const uint64_t now = nowUs();
    m_last_fix_us = now;

    // per-class throttle on the DETECTED class (B4-01): rate_hz cap +
    // moved-or-5s gate (same as P3-07)
    ThrottleEntry& te = m_throttle[cls.empty() ? "*" : cls];

    const uint64_t period_us = (m_config.rate_hz > 0.0)
        ? (uint64_t) (1000000.0 / m_config.rate_hz) : 0;
    // re-emit when the fix moved by more than the PREVIOUS uncertainty
    const double move_gate_m = (te.last_unc_m > 0.0) ? te.last_unc_m : r.unc_m;
    const bool moved =
        geoDistanceM(te.last_lat, te.last_lng, r.lat, r.lng) > move_gate_m;
    const bool steady_timeout = (now - te.last_sent_us) >= STEADY_RESEND_US;

    if ((te.last_sent_us != 0) &&
        ((now - te.last_sent_us < period_us) || (!moved && !steady_timeout)))
    {
        return;
    }

    te.last_sent_us = now;
    te.last_lat = r.lat;
    te.last_lng = r.lng;
    te.last_unc_m = r.unc_m;

    Json_de payload =
    {
        {"conf",    conf},
        {"pos",     {r.lat, r.lng, 0}},
        {"unc_m",   r.unc_m},
        {"range_m", r.ground_range_m},
        {"src",     "ai"}
    };
    if (!cls.empty())
    {
        payload["class"] = cls;
    }
    else
    {
        payload["class"] = nullptr;
    }

    if (fn_fire_event)
    {
        fn_fire_event("detect.detected", payload);
    }
    m_last_state_pub_us = now;

    #ifdef DEBUG
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "detect.detected (static) "
              << (cls.empty() ? "?" : cls) << " @ " << r.lat << "," << r.lng
              << " range=" << r.ground_range_m << " unc=" << r.unc_m
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
}


std::string CStaticGeoProjector::selectedClassName () const
{
    // the class name only when exactly one class is selected and its name
    // is known from the class-list traffic
    if (m_selected_indices.size() != 1) return std::string();
    const int idx = m_selected_indices[0];
    if ((idx < 0) || (idx >= (int) m_class_names.size())) return std::string();
    return m_class_names[idx];
}


void CStaticGeoProjector::publishState (const std::string& ns, const Json_de& changed)
{
    if (m_caps_advertised && fn_publish_state)
    {
        fn_publish_state(ns, changed);
    }
}


uint64_t CStaticGeoProjector::nowUs () const
{
    if (fn_now_us) return fn_now_us();
    return get_time_usec_monotonic();
}


void CStaticGeoProjector::reset ()
{
    m_config = StaticGeoProjectorConfig();
    m_cfg_enabled = false;
    m_class_names.clear();
    m_selected_indices.clear();
    m_ai_status = -1;
    m_throttle.clear();
    m_invoke_results.clear();
    m_invoke_order.clear();
    m_last_fix_us = 0;
    m_last_state_pub_us = 0;
    m_caps_advertised = false;
    m_pose_set = false;
}
