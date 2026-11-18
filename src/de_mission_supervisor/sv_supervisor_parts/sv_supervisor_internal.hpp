#pragma once
/**
 * @file sv_supervisor_internal.hpp
 * @brief shared includes, constants and helpers of the sv_supervisor*.cpp files.
 */

#include <cmath>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <random>
#include <tuple>

#include <plog/Log.h>

#include "../sv_supervisor.hpp"
#include "../sv_package_io.hpp"
#include "../sv_package_model.hpp"
#include "../sv_fences.hpp"
#include "../sv_action_bridge.hpp"
#include "../sv_action_dispatch.hpp"
#include "../sv_journal_line.hpp"
#include "../sv_op_control.hpp"

#include "../../de_broker/de_capability_registry.hpp"

#include "../../de_common/de_databus/messages.hpp"
#include "../../de_common/de_databus/sync_fire_events.hpp"
#include "../../de_common/de_databus/configFile.hpp"
#include "../../de_common/helpers/helpers.hpp"
#include "../../de_common/helpers/de_clock.hpp"
#include "../../de_common/helpers/colors.hpp"
#include "../../de_broker/de_modules_manager.hpp"
#include "../../comm_server/andruav_facade.hpp"
#include "../../comm_server/andruav_comm_server_manager.hpp"
#include "../../comm_server/andruav_parser.hpp"
#include "../../comm_server/andruav_unit.hpp"

#include <fcntl.h>
#include <unistd.h>
#include "../../de_general_mission_planner/mission_file.hpp"
#include "../../de_general_mission_planner/mission_manager_base.hpp"

using namespace de::mission_supervisor;


// nav adapter load deadline (P2-03 step 8)
constexpr int64_t SV_LOAD_TIMEOUT_MS = 30000;
// journal page cap for 1088 (~4 KB of lines)
constexpr std::size_t SV_JOURNAL_PAGE_BYTES = 4000;
constexpr std::size_t SV_JOURNAL_MAX_LINES = 4096;

// sender module key the supervisor stamps on its intermodule messages -
// no real module registers under it, so it never suppresses forwarding.
constexpr const char* SV_MODULE_KEY = "de_comm_sv";

// P2-11: re-sync stage deadlines + run-file write pacing
constexpr int64_t SV_RESYNC_HELLO_MS = 30000;   // de_mavlink hello wait
constexpr int64_t SV_RESYNC_CHECK_MS = 35000;   // adapter check deadline (30) + slack
constexpr int64_t SV_RESYNC_FC_MS    = 10000;   // mode/current collection
constexpr int64_t SV_PERSIST_MIN_MS  = 200;     // max 5 run-file writes/s

// P2-12: journal file rotation, fsync pacing, page throttle, status
// pacing - SV_JOURNAL_KEEP_FILES lives in sv_journal_store.hpp now
// (SG-10: de_journal_keep overrides it)
constexpr int64_t     SV_JOURNAL_FSYNC_MS = 1000;
constexpr int64_t     SV_JOURNAL_REQ_MIN_MS = 200;
constexpr int64_t     SV_STATUS_MIN_MS = 200;      // max 5 status/s
constexpr int64_t     SV_STATUS_HEARTBEAT_MS = 5000;

// P4A-07 (CLOCK.md T2): a 3-ping burst right after the server connects
// and every 2 min keeps the fleet offset fresh; inside a burst the
// pings are spaced so their pongs land within the same tick window
constexpr int64_t     SV_PING_BURST_MS     = 120000;
constexpr int64_t     SV_PING_BURST_GAP_MS = 250;
constexpr int         SV_PING_BURST_N      = 3;
// P4A-07: roster change-sends are capped at 5/s (the periodic send runs
// at sv_roster_hz); the CLOCK line is journaled every 60 s while running
constexpr int64_t     SV_ROSTER_CHANGE_MS  = 200;
constexpr int64_t     SV_CLOCK_LOG_MS      = 60000;
// P4A-08 W8: the world-model append log is compacted once it holds more
// than twice the live records (and at least this many lines)
constexpr size_t      SV_WM_LOG_COMPACT_MIN = 4096;

// P4B-09: a controlled-launch step's result deadline - the adapter
// bounds each action itself, so past this the result was lost and the
// launch aborts softly (the vehicle stays grounded)
constexpr int64_t     SV_LAUNCH_STEP_TIMEOUT_MS = 30000;

// P4A-04: format bus journal fields as "k=v k=v" (compact single line)
inline std::string svBusFieldsLine (const Json_de& f)
{
    std::string out;
    for (auto it = f.begin(); it != f.end(); ++it)
    {
        if (!out.empty()) out += ' ';
        out += it.key() + "=";
        if (it.value().is_string())
            out += it.value().get<std::string>();
        else
            out += it.value().dump();
    }
    return out;
}


// P4A-05: the kernel boot id (read once - it never changes within a
// boot) - the bus persists it with the pending table so a de_comm
// restart resumes retries while a reboot drops them as UNDELIVERED
inline std::string svBootId ()
{
    static const std::string cached = [] ()
    {
        // P4F-03 harness hook: a test points DE_BOOT_ID_FILE at a file it
        // rewrites to simulate a reboot without rebooting the machine
        const char* path = ::getenv("DE_BOOT_ID_FILE");
        std::ifstream f((path != nullptr && path[0] != '\0')
                        ? path : "/proc/sys/kernel/random/boot_id");
        std::string id;
        std::getline(f, id);
        return id;
    }();
    return cached;
}


// DE-0210: the restart-downtime clamp lives in sv_restore_downtime.hpp
// (light header) so the standalone tests can call the same function
#include "sv_restore_downtime.hpp"


// P2-12: classify a journal line into the spec's KIND vocabulary
inline const char* svJournalKind (const std::string& l)
{
    const auto has = [&l](const char* s) { return l.find(s) != std::string::npos; };
    const auto pre = [&l](const char* s) { return l.rfind(s, 0) == 0; };
    // P4A-04/05: the 1090 bus writes its own KINDs verbatim
    if (pre("BUS_OUT"))     return "BUS_OUT";
    if (pre("BUS_IN"))      return "BUS_IN";
    if (pre("BUS_DROP"))    return "BUS_DROP";
    if (pre("BUS_GAP"))     return "BUS_GAP";
    if (pre("BUS_RETRY"))   return "BUS_RETRY";
    if (pre("BUS_ERR"))     return "BUS_ERR";
    if (pre("BUS_BLOCKED")) return "BUS_BLOCKED";
    if (pre("DELIVERED"))   return "DELIVERED";
    if (pre("UNDELIVERED")) return "UNDELIVERED";
    if (pre("NO_RECIPIENTS")) return "NO_RECIPIENTS";
    // P4A-07: clock quality + roster peer-state lines (CLOCK.md T4, X5)
    if (pre("CLOCK"))                                     return "CLOCK";
    if (pre("ROSTER"))                                    return "ROSTER";
    // P4A-11: the phase tracker + operation end
    if (pre("PHASE"))                                     return "PHASE";
    if (pre("OP_END"))                                    return "OP_END";
    // P4B-05: the allocation state machine (spec §5 claim rules)
    if (pre("ALLOC_BID"))                                 return "ALLOC_BID";
    if (pre("ALLOC_ASSIGN"))                              return "ALLOC_ASSIGN";
    if (pre("ALLOC_LAYER_LIMIT"))                         return "ALLOC_LAYER_LIMIT";
    if (pre("ALLOC_REPLACED"))                            return "ALLOC_REPLACED";
    if (pre("ALLOC_FALLBACK"))                            return "ALLOC_FALLBACK";
    if (pre("ALLOC_NOT_SELECTED"))                        return "ALLOC_NOT_SELECTED";
    if (pre("ALLOC_ERR"))                                 return "ALLOC_ERR";
    if (pre("CLAIM_LOST"))                                return "CLAIM_LOST";
    if (pre("CLAIM"))                                     return "CLAIM";
    // P4B-06: sector progress + takeover
    if (pre("SECTOR_TAKEN_OVER"))                         return "SECTOR_TAKEN_OVER";
    if (pre("ORPHAN"))                                    return "ORPHAN";
    if (pre("RELEASE"))                                   return "RELEASE";
    if (pre("TAKEOVER"))                                  return "TAKEOVER";
    if (pre("PROGRESS"))                                  return "PROGRESS";
    // P4B-07: the separation monitor + the climb-first near report
    if (pre("SEP_NEAR_AT_CLIMB"))                         return "SEP_NEAR_AT_CLIMB";
    if (pre("SEP_ALERT"))                                 return "SEP_ALERT";
    if (pre("SEP_BLOCK"))                                 return "SEP_BLOCK";
    // P4B-09: approvals + the controlled launch
    if (pre("APPROVAL_REQ"))                              return "APPROVAL_REQ";
    if (pre("APPROVAL_OK"))                               return "APPROVAL_OK";
    if (pre("APPROVAL_DENIED"))                           return "APPROVAL_DENIED";
    if (pre("APPROVAL_TIMEOUT"))                          return "APPROVAL_TIMEOUT";
    if (pre("APPROVAL_REFUSED") || pre("APPROVAL_REQUIRED"))
                                                        return "APPROVAL";
    // P4F-05: launch-grant lifecycle + decision + flight lines
    if (pre("LAUNCH_GRANT"))                              return "LAUNCH_GRANT";
    if (pre("LAUNCH_"))                                   return "LAUNCH";
    if (pre("STANDBY_"))                                  return "STANDBY";
    if (pre("OPERATOR"))                                  return "OPERATOR";
    // MP-0268: an action refusal - the replay rebuilds the panel's aerr
    // line from it, so it needs its own kind (the text alone may carry
    // no "rejected"/"failed" keyword)
    if (pre("REFUSED"))                                   return "REFUSED";
    if (pre("launch") || has(" launch "))                 return "LAUNCH";
    // P4A-12: package fence erase/install
    if (pre("FENCES"))                                    return "FENCES";
    if (pre("FAULT"))                                     return "FAULT";
    if (pre("action ") || pre("ACTION") || has(" action_id=")) return "ACTION";
    if (pre("emit "))                                     return "EMIT";
    if (has("gate") && has("timed out"))                  return "GATE_TIMEOUT";
    if (has("gate") && has("released"))                   return "GATE_RELEASE";
    if (pre("handler "))                                  return "HANDLER";
    if (pre("guided"))                                    return "GUIDED";
    if (pre("resync") || has(" restored as ") || has("resync:")) return "RESYNC";
    if (pre("paused"))                                    return "PAUSE";
    if (pre("resumed") || pre("resume ") || pre("resuming ")) return "RESUME";
    if (has("preempt"))                                   return "PREEMPT";
    if (pre("trigger"))                                   return "TRIGGER";
    if (has("suppress"))                                  return "SUPPRESS";
    if (pre("branch"))                                    return "BRANCH";
    if (has(" mode ") && (has("unexpected") || has("fc "))) return "MODE";
    if (pre("activating mission") || pre("activation") ||
        (pre("mission ") && has(" active (")))            return "ACTIVATE";
    if (pre("missed rows"))                               return "RESYNC";
    if (pre("run ") || has(" completed") || has(" started")
        || has(" stopped"))                               return "RUN";
    if (pre("event "))                                    return "EVENT_IN";
    if (pre("error") || pre("BUG") || has(" rejected")
        || has(" failed"))                                return "ERROR";
    return "NOTE";
}
