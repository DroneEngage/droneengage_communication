#include <cctype>
#include <cstdio>
#include <openssl/evp.h>

#include "sv_package_io.hpp"

// mirrors de::ANDRUAV_UNIT_TYPE (comm_server/andruav_unit.hpp) - kept local
// so this module stays free of comm_server dependencies (same pattern as
// the webclient vehicleClass.ts).
constexpr int SV_VEHICLE_TYPE_TRI   = 1;
constexpr int SV_VEHICLE_TYPE_QUAD  = 2;
constexpr int SV_VEHICLE_TYPE_PLANE = 3;
constexpr int SV_VEHICLE_TYPE_ROVER = 4;
constexpr int SV_VEHICLE_TYPE_HELI  = 5;
constexpr int SV_VEHICLE_TYPE_BOAT  = 6;
constexpr int SV_VEHICLE_TYPE_GIMBAL = 15;   // SU-02: a fixed payload unit

// mirrors MAV_AUTOPILOT_* (mavlink common) - kept local so this module
// stays free of mavlink headers (same pattern as the vehicle types)
constexpr int SV_AUTOPILOT_GENERIC         = 0;   // MAV_AUTOPILOT_GENERIC
constexpr int SV_AUTOPILOT_ARDUPILOTMEGA   = 3;   // MAV_AUTOPILOT_ARDUPILOTMEGA
constexpr int SV_AUTOPILOT_PX4             = 12;  // MAV_AUTOPILOT_PX4

std::string de::mission_supervisor::svSha256Hex (const std::string& bytes)
{
    unsigned char digest[EVP_MAX_MD_SIZE] = {0};
    unsigned int digest_len = 0;

    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr);
    EVP_DigestUpdate(ctx, bytes.data(), bytes.size());
    EVP_DigestFinal_ex(ctx, digest, &digest_len);
    EVP_MD_CTX_free(ctx);

    char hex[EVP_MAX_MD_SIZE * 2 + 1];
    for (unsigned int i = 0; i < digest_len; ++i) std::sprintf(hex + i * 2, "%02x", digest[i]);
    hex[digest_len * 2] = 0;
    return std::string("sha256:") + hex;
}


std::vector<std::string> de::mission_supervisor::svModuleClassesForCapability (const std::string& capability)
{
    if (capability == "camera")         return {"camera"};
    if (capability == "gpio")           return {"gpio"};
    if (capability == "payload")        return {"gpio", "fcb"};
    // telemetry actions land in de_mavlink's UDP proxy - fcb is
    // mandatory for v2 runs anyway (it is the nav adapter)
    if (capability == "telemetry")      return {"fcb"};
    // comm.* is served by de_comm itself (Comm_Line_Set handler); de_comm
    // is not in its own module list, so missingCapabilities treats "comm"
    // as always present
    if (capability == "comm")           return {"comm"};
    // swarm commands are de_mavlink's swarm manager
    if (capability == "swarm")          return {"fcb"};
    // legacy namespace: pre-P1F files carried telemetry/swarm cmds under
    // "p2p" even though no p2p module serves them - accept either a real
    // p2p module or the fcb that actually serves the aliased actions
    if (capability == "p2p")            return {"p2p", "fcb"};
    if (capability == "sdr")            return {"sdr"};
    if (capability == "sound")          return {"snd"};
    if (capability == "visual_tracker") return {"trk"};
    // MP-0215: the 'perceive' namespace - de_perceive (ai_rec) or an
    // IR-camera module (ir) may own it
    if (capability == "perceive")       return {"ai_rec", "ir"};
    return {};
}


std::string de::mission_supervisor::svVehicleClassName (const int andruav_vehicle_type)
{
    switch (andruav_vehicle_type)
    {
        case SV_VEHICLE_TYPE_TRI:
        case SV_VEHICLE_TYPE_QUAD:
        case SV_VEHICLE_TYPE_HELI:
            return "copter";
        case SV_VEHICLE_TYPE_PLANE:
            return "plane";
        case SV_VEHICLE_TYPE_ROVER:
        case SV_VEHICLE_TYPE_BOAT:
            return "rover";
        // SU-02: gimbal units are static - UNKNOWN maps to "static" in
        // the caller (only when no de_mavlink is registered)
        case SV_VEHICLE_TYPE_GIMBAL:
            return "static";
        default:
            return std::string();
    }
}


bool de::mission_supervisor::svVehicleClassIsFlying (const std::string& vehicle_class)
{
    return vehicle_class == "copter" || vehicle_class == "plane" ||
           vehicle_class == "rover" || vehicle_class == "vtol";
}


bool de::mission_supervisor::svAutopilotSupportsMissionV2 (const int autopilot)
{
    // MP-0508: the v2 nav path selects modes with getArduPilotMode - only
    // ArduPilot (and GENERIC, which de_mavlink treats as ArduPilot) may
    // load a flying package until a PX4 nav path exists
    return autopilot == SV_AUTOPILOT_GENERIC ||
           autopilot == SV_AUTOPILOT_ARDUPILOTMEGA;
}


std::string de::mission_supervisor::svAutopilotName (const int autopilot)
{
    switch (autopilot)
    {
        case SV_AUTOPILOT_GENERIC:       return "generic";
        case SV_AUTOPILOT_ARDUPILOTMEGA: return "ArduPilot";
        case SV_AUTOPILOT_PX4:           return "PX4";
        default:                         return "id " + std::to_string(autopilot);
    }
}


std::string de::mission_supervisor::svEventWireName (const std::string& event_name)
{
    // "v1.<digits>" -> "<digits>"
    if (event_name.rfind("v1.", 0) == 0)
    {
        const std::string suffix = event_name.substr(3);
        if (!suffix.empty())
        {
            bool digits = true;
            for (const char c : suffix) if (!std::isdigit((unsigned char) c)) { digits = false; break; }
            if (digits) return suffix;
        }
    }
    return event_name;
}


std::string de::mission_supervisor::svEventLatchName (const std::string& wire_name)
{
    if (wire_name.empty()) return wire_name;
    bool digits = true;
    for (const char c : wire_name) if (!std::isdigit((unsigned char) c)) { digits = false; break; }
    if (digits) return "v1." + wire_name;
    return wire_name;
}
