#ifndef SV_TYPES_H_
#define SV_TYPES_H_

/**
 * @file sv_types.hpp
 * @brief Mission Supervisor data model - pure structs/enums, no IO.
 *
 * Mirrors the Phase-1 package model (webclient
 * src/js/core/mission/types.ts): fc_items[] (seq = index+1), missions{},
 * manifest[] rows and the run-time engine/mission states.
 * Nothing here talks to sockets, files or the FC.
 */

#include <map>
#include <set>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{

// engine state machine: NO_PACKAGE -> READY -> RUNNING <-> PAUSED
//                       -> COMPLETED | STOPPED ; FAULT from any state
enum class SvEngineState
{
    NO_PACKAGE,
    READY,
    RUNNING,
    PAUSED,
    COMPLETED,
    STOPPED,
    FAULT
};

// mission state, meaningful only while RUNNING/PAUSED
enum class SvMissionState
{
    NONE,
    ACTIVATING,     // activation commanded, waiting for the nav result
    ACTIVE,
    ENDING,
    CONTINGENCY     // P2-06: gate/branch timed out into its FC contingency
                    // (rtl/land/hold) - the FC is driving; P2-10 owns policy
};

enum class SvTriggerType
{
    OP_START,
    MANUAL,
    EVENT
};

inline const char* svEngineStateName (const SvEngineState s)
{
    switch (s)
    {
        case SvEngineState::NO_PACKAGE: return "NO_PACKAGE";
        case SvEngineState::READY:      return "READY";
        case SvEngineState::RUNNING:    return "RUNNING";
        case SvEngineState::PAUSED:     return "PAUSED";
        case SvEngineState::COMPLETED:  return "COMPLETED";
        case SvEngineState::STOPPED:    return "STOPPED";
        case SvEngineState::FAULT:      return "FAULT";
    }
    return "?";
}

inline const char* svMissionStateName (const SvMissionState s)
{
    switch (s)
    {
        case SvMissionState::NONE:       return "NONE";
        case SvMissionState::ACTIVATING: return "ACTIVATING";
        case SvMissionState::ACTIVE:     return "ACTIVE";
        case SvMissionState::ENDING:     return "ENDING";
        case SvMissionState::CONTINGENCY: return "CONTINGENCY";
    }
    return "?";
}


struct SvTrigger
{
    SvTriggerType type = SvTriggerType::MANUAL;
    std::string event;      // EVENT only
};

// one ArduPilot mission item; its seq on the FC is (index + 1)
struct SvFcItem
{
    int c = 0;              // MAV_CMD
    int ft = 0;             // MAV_FRAME
    double mv[7] = {0,0,0,0,0,0,0};
};

/**
 * @brief one manifest row. Exactly one of seq / at_seq is set:
 *  seq    - the row describes a real FC item (its seq, >= 1)
 *  at_seq - supervisor directive (emit/action) anchored to the FC item
 *           that triggers it ("on" is "start" or "reached")
 */
struct SvRow
{
    int seq = -1;
    int at_seq = -1;
    std::string on;                 // at_seq rows only: "start" | "reached"
    std::string mission;
    std::string step;
    std::string kind;
    Json_de extra;                  // kind-specific extras, verbatim

    inline bool hasExtra (const char* key) const
    {
        return extra.is_object() && extra.contains(key);
    }

    inline std::string extraString (const char* key, const std::string& dflt = "") const
    {
        if (!hasExtra(key) || !extra[key].is_string()) return dflt;
        return extra[key].get<std::string>();
    }

    inline int64_t extraInt (const char* key, const int64_t dflt = 0) const
    {
        if (!hasExtra(key) || !extra[key].is_number()) return dflt;
        return extra[key].get<int64_t>();
    }

    inline double extraNumber (const char* key, const double dflt = 0.0) const
    {
        if (!hasExtra(key) || !extra[key].is_number()) return dflt;
        return extra[key].get<double>();
    }
};

// one library mission laid out on the FC
struct SvMission
{
    std::string id;
    SvTrigger trigger;
    int priority = 0;
    // inclusive seq range; -1/-1 when the mission has no FC segment
    // (upload-on-activate, P2-08)
    int seg_start = -1;
    int seg_end = -1;
    std::string end_state;          // "hold" | "rtl" | "land"
    int backstop_timeout = 300;     // seconds
    std::string backstop_then = "rtl";

    inline bool hasSegment() const { return seg_start >= 1; }
};

// one entry on the preemption stack (P2-07)
struct SvFrame
{
    std::string mission;
    int resume_seq = -1;            // NAV item to resume on (never a *.hold);
                                    // < 1 = the mission was already ending
                                    // (ended_kind) and is never resumed
    int activation_no = 0;
    // activation-scoped state restored on resume so anchored rows and
    // decided holds do not fire twice for the same activation
    std::set<int> fired_rows;
    std::set<int> hold_acted;
    int last_reached_seq = -1;      // reached-dedup is activation scoped
    std::string ended_kind;         // manifest kind of the seq at preemption
                                    // when resume_seq < 1
};

// max preemption depth; exceeding it is a FAULT
constexpr int SV_STACK_MAX = 8;

// max trigger events queued while PAUSED (P2-07)
constexpr size_t SV_PAUSED_QUEUE_MAX = 16;

// P2-05: max wait for an activation (nav result + current==segment.start)
constexpr int64_t SV_ACTIVATION_TIMEOUT_MS = 5000;

// P2-08: paged mode - an activation is an upload_start (20 s adapter
// budget) + slack for the current==start report
constexpr int64_t SV_PAGED_ACTIVATION_TIMEOUT_MS = 25000;

// P2-10: a mode report of the pre-command mode inside this window is the
// in-flight transition, not a pilot override
constexpr int64_t SV_MODE_TRANSITION_MS = 2000;

// P2-10: battery <= sv_battery_low_pct must persist this long before the
// battery_low handler fires
constexpr int64_t SV_BATTERY_LOW_MS = 5000;


/**
 * @brief the compiled per-vehicle package (de.package/2), already hash
 *  verified by the IO layer (P2-03). Indexes are built once at load.
 */
struct SvPackage
{
    std::string hash;
    std::string op;
    std::string role;
    std::string vehicle_type;       // "copter" | "plane" | "rover"
    std::vector<std::string> required_caps;     // package "requires" list
    std::vector<SvFcItem> fc_items;
    std::map<std::string, SvMission> missions;
    std::vector<SvRow> rows;
    Json_de events;
    Json_de handlers;

    SvPackage() = default;
    // the indexes hold pointers into missions/rows - a copy must rebuild
    // them or they dangle into the source object (found in P2-08: the
    // core stores its own copy of the uploaded package)
    SvPackage (const SvPackage& o);
    SvPackage& operator= (const SvPackage& o);

    void buildIndexes();

    // first manifest row that is the FC item seq (nullptr if none)
    const SvRow* rowBySeq (const int seq) const;

    // manifest row indices anchored at seq with on == "start"/"reached"
    std::vector<int> rowsAnchoredAt (const int seq, const std::string& on) const;

    // mission whose segment contains seq (nullptr outside all segments)
    const SvMission* missionOfSeq (const int seq) const;

    // manifest row by vector index (nullptr out of range)
    const SvRow* rowAt (const int index) const;

    private:
        // seq -> row indices (seq rows only)
        std::map<int, std::vector<int>> m_row_by_seq;
        // at_seq -> row indices, split by "on"
        std::map<int, std::vector<int>> m_anchored_start;
        std::map<int, std::vector<int>> m_anchored_reached;
        // ordered segment ranges for missionOfSeq
        std::vector<const SvMission*> m_segments;
};

}
}

#endif
