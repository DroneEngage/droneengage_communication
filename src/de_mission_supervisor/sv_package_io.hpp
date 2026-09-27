/**
 * @file sv_package_io.hpp
 * @brief pure helpers for the mission supervisor IO layer (TASK-P2-03).
 *
 * No de_comm objects, no sockets - just canonical rules used by CSupervisor
 * and the standalone tests:
 *  - package sha256 ("sha256:<hex>" over the canonical pkg string)
 *  - capability namespace -> module class map
 *  - Andruav vehicle type -> package vehicle class string
 *  - event-name wire mapping ("v1.<n>" rows <-> v1 event ids "<n>")
 */
#ifndef SV_PACKAGE_IO_H_
#define SV_PACKAGE_IO_H_

#include <string>
#include <vector>

namespace de {
namespace mission_supervisor {

/// "sha256:<hex>" over `bytes` (OpenSSL EVP).
std::string svSha256Hex (const std::string& bytes);

/// capability namespace -> module classes that can serve it ("payload" is
/// served by the gpio class OR the FC itself - handled by the caller which
/// checks "gpio" presence OR the mavlink module).
std::vector<std::string> svModuleClassesForCapability (const std::string& capability);

/// ANDRUAV_UNIT_TYPE_* -> "copter" | "plane" | "rover" ; "" when the unit
/// type has no v2 vehicle class (gcs/tracker/...).
std::string svVehicleClassName (const int andruav_vehicle_type);

/// emit wire name: "v1.7" -> "7" ; any other name passes through unchanged.
std::string svEventWireName (const std::string& event_name);

/// incoming name -> latch name: "7" -> "v1.7" ; non-numeric passes through.
std::string svEventLatchName (const std::string& wire_name);

} // namespace mission_supervisor
} // namespace de

#endif // SV_PACKAGE_IO_H_
