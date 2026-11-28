#include "./de_static_location_policy.hpp"

#include "../comm_server/andruav_unit.hpp"   // ANDRUAV_UNIT_TYPE


/**
 * @brief the merged static position config: canonical "location", or the
 * legacy "baselocation" when "location" is absent.
 */
de::comm::StaticLocationCfg de::comm::svParseStaticLocation (const Json_de& config)
{
    StaticLocationCfg loc;

    const Json_de* src = nullptr;
    bool legacy = false;
    if (config.contains("location") && config["location"].is_object())
    {
        src = &config["location"];
    }
    else if (config.contains("baselocation") && config["baselocation"].is_object())
    {
        src = &config["baselocation"];
        legacy = true;
    }
    if (src == nullptr) return loc;
    if ((!src->contains("lat")) || (!src->contains("lng"))) return loc;

    loc.latitude  = (*src)["lat"].get<int32_t>();
    loc.longitude = (*src)["lng"].get<int32_t>();
    if (legacy)
    {
        loc.alt_abs = src->contains("alt") ? (*src)["alt"].get<int32_t>() : 0;
        loc.alt_rel = loc.alt_abs;
    }
    else
    {
        loc.alt_abs = src->contains("alt_abs") ? (*src)["alt_abs"].get<int32_t>() : 0;
        loc.alt_rel = src->contains("alt_rel") ? (*src)["alt_rel"].get<int32_t>() : loc.alt_abs;
    }
    loc.acc_mm   = src->contains("acc_mm") ? (*src)["acc_mm"].get<uint32_t>() : 0;
    // heading is in degrees (0 = north); the 9102 "y" field is cdeg.
    loc.yaw_cdeg = src->contains("heading")
                        ? static_cast<uint16_t>((*src)["heading"].get<double>() * 100.0)
                        : 0;
    // B7: "static": true declares a fixed object (mast, fixed camera).
    // Default false - a configured location alone does not make a unit static.
    loc.declared_static = src->contains("static") && (*src)["static"].is_boolean()
                            ? (*src)["static"].get<bool>()
                            : false;

    loc.valid = true;
    return loc;
}


de::comm::StaticLocationDecision de::comm::svStaticLocationDecide (const StaticLocationInputs& in)
{
    StaticLocationDecision decision;

    const uint64_t silence_us = in.now_us - in.last_module_fix_us;

    decision.publish_static =
        in.cfg.valid && in.cfg.declared_static && (silence_us >= in.timeout_us);

    decision.projector_on =
        in.projector_configured && in.cfg.valid && in.cfg.declared_static && !in.fcb_alive;

    // a module position fix existed, went stale, and the unit is not
    // covering with a declared static location: keep the last fix and
    // report its age - the drone is where it last reported, maybe in an
    // FC failsafe; it did not teleport to the configured site.
    decision.source_lost =
        (in.last_module_fix_us != 0) && (silence_us >= in.timeout_us) &&
        !decision.publish_static;

    decision.pos_age_s = decision.source_lost
        ? static_cast<int64_t>(silence_us / 1000000ULL)
        : -1;

    return decision;
}


std::string de::comm::svStaticClass (const int vehicle_type, const bool declared_static,
                                     const bool fc_type_ever_known, const bool /*fcb_alive*/,
                                     const std::string& vt_class)
{
    if (declared_static) return "static";

    // VT unknown/control-unit is "static" only while no FC has EVER
    // reported a vehicle type - a drone whose FC or de_mavlink dies stays
    // a drone; a phone with de_mavlink but no FC is static (AN-0229)
    if (vt_class.empty() &&
        (vehicle_type == de::ANDRUAV_UNIT_TYPE::VEHICLE_TYPE_UNKNOWN ||
         vehicle_type == de::ANDRUAV_UNIT_TYPE::CONTROL_UNIT) &&
        !fc_type_ever_known)
    {
        return "static";
    }

    return vt_class;
}


bool de::comm::svDeCommSendsUnitGps (const int vehicle_type, const bool location_valid,
                                     const bool location_static, const bool fcb_module_alive,
                                     const int telemetry_protocol)
{
    if (!location_valid) return false;
    if (location_static) return true;
    if (vehicle_type == de::ANDRUAV_UNIT_TYPE::CONTROL_UNIT) return true;

    // an FC with a heartbeat: de_mavlink owns the 1002 stream - do not
    // send a second, competing one
    const bool fc_reports_gps = fcb_module_alive
            && (telemetry_protocol != TelemetryProtocol_No_Telemetry);
    return !fc_reports_gps;
}
