#ifndef DE_STATIC_LOCATION_POLICY_H_
#define DE_STATIC_LOCATION_POLICY_H_

/**
 * @brief the static-location policy (TASK-SU-06 / memo B7).
 *
 * Pure, no singletons: the configured "location" (legacy alias
 * "baselocation") is a position source only for a unit that declares
 * itself static ("static": true). A flyable unit whose position module
 * (de_mavlink) goes silent keeps its last module fix instead of jumping
 * to the configured site; the silence is reported as a lost position
 * source (POS_SOURCE_LOST/BACK journal + the roster "pa" age field).
 *
 * The decision covers three things CUavosModulesManager/CSupervisor ask
 * every second: may the configured location be published as the unit
 * position, may the static "detect" projector advertise, and how stale
 * the position is for the roster. svStaticClass is the matching vehicle
 * class rule: a unit can only become "static" by declaration or by
 * never having had an fcb module at all.
 */

#include <cstdint>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace comm
{

/// the parsed static position config (merged "location"/"baselocation")
struct StaticLocationCfg
{
    bool     valid           = false; //< parse ok (lat + lng present)
    bool     declared_static = false; //< "static": true - a fixed object
    int32_t  latitude        = 0;     // [degE7]
    int32_t  longitude       = 0;     // [degE7]
    int32_t  alt_abs         = 0;     // [mm] AMSL
    int32_t  alt_rel         = 0;     // [mm] above home
    uint32_t acc_mm          = 0;     // [mm] position uncertainty
    uint16_t yaw_cdeg        = 0;     // [cdeg] heading * 100
};

/**
 * @brief parse the merged static position config out of the module
 * config root JSON. Canonical "location" {lat,lng (degE7); alt_abs,
 * alt_rel (mm); heading (deg); acc_mm (mm); static (bool)} wins; the
 * legacy "baselocation" {lat,lng,alt,heading,acc_mm,static} is accepted
 * when "location" is absent, with "alt" feeding both alt fields.
 * cfg.valid == false when no usable static position is configured.
 */
StaticLocationCfg svParseStaticLocation (const Json_de& config);

/// inputs for svStaticLocationDecide - all times are monotonic usec
struct StaticLocationInputs
{
    StaticLocationCfg cfg;
    uint64_t now_us              = 0; //< monotonic now
    uint64_t last_module_fix_us  = 0; //< last module-reported 9102 (0 = never)
    bool     fcb_ever_seen       = false; //< an fcb module registered since de_comm start
    bool     fcb_alive           = false; //< an fcb module is alive now
    bool     projector_configured= false; //< geo_projection enabled + mount height
    uint64_t timeout_us          = 3000000; //< module-fix freshness window
};

/// what the wiring should do this tick
struct StaticLocationDecision
{
    bool    publish_static = false; //< overwrite location_info + emit the static 9102
    bool    projector_on   = false; //< the static "detect" projector advert is active
    bool    source_lost    = false; //< a live module position source went silent
    int64_t pos_age_s      = -1;    //< whole seconds since the last module fix; -1 = fresh/none
};

/**
 * @brief the 1 Hz static-location decision.
 *
 * publish_static: the configured location may stand in for the unit
 * position (boot seed + fallback 9102 + static projector) only on a
 * unit DECLARED static; silence then means the module process is dead.
 *
 * source_lost: a module position fix existed and went stale and the
 * unit is not publishing its configured location - the wiring keeps the
 * last fix and reports the age (roster "pa", POS_SOURCE_* journal).
 */
StaticLocationDecision svStaticLocationDecide (const StaticLocationInputs& in);

/**
 * @brief the unit's vehicle class for the roster/supervisor.
 *
 * "static" iff (a) the unit is declared static, or (b) the vehicle type
 * is unknown/control-unit AND no flight controller has ever reported a
 * vehicle type since de_comm start (the caller's latch; AN-0229 - before
 * it was "no fcb module ever", which made a phone running de_mavlink with
 * no FC an unknown type) - a drone whose FC or de_mavlink dies mid-flight
 * does not turn into a static object. @p vt_class is the caller's mapped class
 * name (svVehicleClassName); vehicle_type is needed for the (b) rule.
 */
std::string svStaticClass (const int vehicle_type, const bool declared_static,
                           const bool fc_type_ever_known, const bool fcb_alive,
                           const std::string& vt_class);

/**
 * @brief DE-0145: must de_comm itself send the unit GPS message (1002)
 * to the GCS from its location_info this tick?
 *
 * de_mavlink sends its own 1002 while an FC with a heartbeat is linked
 * (its ID carries TP != No_Telemetry). In every other case nobody else
 * reports the unit position to the GCS, so de_comm must - whatever
 * vehicle type de_mavlink's ID put into unit_info (VT=0 with no FC, or
 * the FC type after an FC was lost). The old gate (vehicle_type ==
 * CONTROL_UNIT) stopped the phone position for good once de_mavlink
 * sent its first ID.
 *
 * @param vehicle_type        unit_info.vehicle_type
 * @param location_valid      location_info.is_valid
 * @param location_static     location_info.is_static (configured static position)
 * @param fcb_module_alive    an fcb-class module is alive on the bus
 * @param telemetry_protocol  unit_info.telemetry_protocol (from the fcb ID "TP")
 */
bool svDeCommSendsUnitGps (const int vehicle_type, const bool location_valid,
                           const bool location_static, const bool fcb_module_alive,
                           const int telemetry_protocol);

}
}

#endif // DE_STATIC_LOCATION_POLICY_H_
