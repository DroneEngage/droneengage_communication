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

/// MP-0500: the package mission's optional on_busy field - what a
/// trigger for this mission does while the mission lane is busy
/// (the MP-0466 kept-trigger path). Absent parses as QUEUE.
enum class SvOnBusy
{
    QUEUE,      // keep it in the bounded FIFO (today's behaviour)
    DROP,       // discard it, journal the drop
    REPLACE     // keep only the newest kept trigger for this mission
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


/// MP-0212: does a nav-adapter hello that reports `v2:false` need an FC
///  mission re-check? A restarted de_mavlink loses its v2 arming (seq /
///  reached / health reporting is gated on it); a successful {a:"check"}
///  re-arms it. Only an explicit false triggers - a missing field (an
///  older de_mavlink) or true changes nothing - and only while a live
///  run depends on the nav lane (package loaded + RUNNING/PAUSED) with
///  no boot re-sync or earlier re-check still in flight.
inline bool svHelloNeedsRecheck (const Json_de& hello, const bool has_pkg,
                                 const SvEngineState st,
                                 const bool resync_active,
                                 const bool recheck_active)
{
    if (!hello.contains("v2") || !hello["v2"].is_boolean() ||
        hello["v2"].get<bool>()) return false;
    if (!has_pkg) return false;
    if (st != SvEngineState::RUNNING && st != SvEngineState::PAUSED)
        return false;
    return !resync_active && !recheck_active;
}


/// DE-0193: fold a nav-status {fs, warn} report into the cached pair.
/// "fs" is kept only when the field is present. When fs arrives, warn
/// is authoritative with it - de_mavlink leaves "warn" out when the
/// list is empty, so an absent or non-array warn clears the cached
/// list instead of keeping a stale one. A warn alone (no fs in the
/// same message) still updates the list.
inline void svNavFsFold (const Json_de& ms, Json_de& fs, Json_de& warn)
{
    if (ms.contains("fs"))
    {
        fs = ms["fs"];
        warn = (ms.contains("warn") && ms["warn"].is_array())
               ? ms["warn"] : Json_de::array();
        return;
    }
    if (ms.contains("warn") && ms["warn"].is_array())
    {
        warn = ms["warn"];
    }
}


/// P4B-01: the once_per dedup scope on an event trigger ("target" |
/// "event" | "run" in the package)
enum class SvOncePer
{
    NONE,
    TARGET,     // key "<mission>|target|<tid>"
    EVENT,      // key "<mission>|event|<envelope id>"
    RUN         // key "<mission>|run"
};

struct SvTrigger
{
    SvTriggerType type = SvTriggerType::MANUAL;
    std::string event;      // EVENT only
    // P4B-01: optional "${…}" gate (EVENT triggers) evaluated against the
    // instantiation ctx - false or an expression error skips the candidate
    std::string when;
    SvOncePer   once_per = SvOncePer::NONE;
};

// one ArduPilot mission item; its seq on the FC is (index + 1)
struct SvFcItem
{
    int command = 0;            // MAV_CMD (wire "c")
    int frame = 0;              // MAV_FRAME (wire "ft")
    double params[7] = {0,0,0,0,0,0,0}; // wire "mv"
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
    std::string anchor_on;          // at_seq rows only (wire "on"): "start" | "reached"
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

// ------------------------------------------------------------------ SU-02
// sensor missions (de.package/2.1): a mission with no nav/set steps runs in
// the sensor lane - up to SV_SENSOR_SLOTS concurrently, never an FC command

/// max concurrently active sensor missions (README S3)
constexpr int SV_SENSOR_SLOTS = 4;

/// restore skip-ahead for the run-scoped serials (emit nonce counter,
/// activation serial). The run file is written coalesced (<= 5/s), so a
/// reboot can lose the last few increments; re-using one would make a
/// receiver drop an emit as a duplicate (64-entry nonce cache) or the
/// idempotency store answer a fresh action id with a stale result.
constexpr int SV_RESTORE_SERIAL_SKIP = 64;

enum class SvSensorStepKind
{
    DO,         // {do:"ns.act", with, timeout, on_error} - capability invoke
    GATE,       // {event, timeout, on_timeout} - edge-triggered wait (S8)
    BRANCH,     // {event, timeout, then, else} - edge-triggered fork
    EMIT,       // {event, payload?, payload_from?} - report (S9)
    // MP-0215 (de.package/2.5): {k:"perceive", classes, min_conf, cam?,
    // timeout, on_error} - dispatches perceive.configure like a DO and
    // leaves a scope flag on the slot so the pass exit restores the
    // unit default once (perceive.restore)
    PERCEIVE,
    // MP-0217 (de.package/2.6): {k:"track", target?|trk?|cls?, timeout,
    // on_error} - resolves a confirmed world-model member detection to
    // its (src, trk, cam_id), sends visual_tracker.lock to that unit's
    // cam-matched tracker, and the pass exit unlocks it once
    TRACK
};

/**
 * @brief MP-0217: the lock destination a TRACK step resolves to - the
 *  world-model member detection's observing unit (party), detector
 *  track id and camera identity, plus the resolved target for the
 *  journal.
 */
struct SvTrackLockTarget
{
    std::string target_id;  // the confirmed world target (journal only)
    std::string party;      // the observing unit's party id
    std::string trk;        // the detection's track id (wm string form)
    std::string cls;        // a direct {cls} selector's class label -
                            // non-empty sends {class:} instead of {trk:}
    std::string cam;        // the observation's cam_id ("" = no pin)
};

// one sensor-mission step (compiler writes
// "k":"do"|"gate"|"branch"|"emit"|"perceive")
struct SvSensorStep
{
    std::string id;
    SvSensorStepKind kind = SvSensorStepKind::EMIT;   // wire "k"

    std::string action;             // DO: "<ns>.<act>" ; PERCEIVE:
                                    // "perceive.configure" (parsed from the
                                    // step's classes/min_conf/cam into `with`)
    Json_de     with;               // DO/PERCEIVE params; TRACK: the
                                    // {target|trk|cls} selector
    double      timeout_s = 10;     // DO/PERCEIVE/TRACK/GATE/BRANCH (S11: always bounded)
    std::string on_error;           // DO/PERCEIVE/TRACK: "continue" | "end" (default "end")
    std::string on_timeout;         // GATE: "continue" | "end" (default "continue")
    std::string event;              // GATE/BRANCH awaited event; EMIT event name
    std::string then_mission;       // BRANCH targets ("standby" = end pass)
    std::string else_mission;
    Json_de     payload;            // EMIT literal payload (overrides from)
    std::string payload_from;       // EMIT: "<step id>" | "trigger" (S9)
    Json_de     when;               // GATE optional condition (P4A-02, copied as-is)
    // GATE (P4A-10): the normalized condition {all_of|any_of|time_at} -
    // the same object a manifest gate.hold row carries. `arrive_at` is
    // invalid here (the validator rejects it; the lane ignores it).
    Json_de     cond;
    int64_t     max_age_s = -1;     // GATE/BRANCH (P4F-01): ignore a fact
                                    // older than this; -1 = unbounded
};

// one mission on_exit action (S7): best-effort {do, with} on mission end
struct SvExitAction
{
    std::string action;             // "<ns>.<act>"
    Json_de     with;
};

// one library mission laid out on the FC
struct SvMission
{
    std::string id;
    SvTrigger trigger;
    int priority = 0;
    SvOnBusy on_busy = SvOnBusy::QUEUE;   // MP-0500: busy-lane policy
    // inclusive seq range; -1/-1 when the mission has no FC segment
    // (upload-on-activate, P2-08)
    int seg_start = -1;
    int seg_end = -1;
    std::string end_state;          // "hold" | "rtl" | "land" ; + "repeat" (sensor, S10)
    int backstop_timeout = 300;     // seconds
    std::string backstop_then = "rtl";

    // SU-02 sensor mission fields (sensor:true in the package)
    bool        is_sensor = false;
    std::vector<SvSensorStep> steps;
    std::vector<std::string>  claims;       // capability namespaces held while active (S5)
    std::vector<SvExitAction> on_exit;      // best-effort exit actions (S7)
    double      repeat_min_s = 5;           // S10: min seconds between pass starts

    // P4B-04: a runtime-injected template instance (its items/rows were
    // appended to the package by the instantiator, not the compiler).
    // `id` is then the instance key ("<template>|<envelope id|0>") and
    // the mission sits in the map under it, so a template can have
    // several live instances; dynamic_* identify it for the loaded-
    // segment check and the run file
    bool        is_dynamic = false;
    std::string dynamic_instance_key;
    std::string dynamic_hash;

    inline bool hasSegment() const { return seg_start >= 1; }
};


// ------------------------------------------------------------------ P4B-01/04
// mission templates (de.package/2.3) and the dynamic segments they
// instantiate at trigger time

/// one each_point action on a template: anchored to every generated
/// wp/loiter item as an 'action' at_seq row (P4B-04)
struct SvTemplateAction
{
    std::string on;         // "start" | "reached" (as declared)
    std::string action;     // wire "do": "<ns>.<act>"
    Json_de     with;       // verbatim; "${…}" values evaluate at instantiation
    Json_de     approval;   // verbatim (P4B-09 action-level gating)
    // MP-0519: dispatch-time "${…}" guards, re-evaluated when the row fires
    std::vector<std::string> precheck;
};

/// a compiled template (package.templates.<id>): static metadata only -
/// the generated body does not exist until the supervisor instantiates it
struct SvTemplate
{
    std::string id;
    SvTrigger   trigger;            // event trigger (+when/once_per)
    int         priority = 0;
    SvOnBusy    on_busy = SvOnBusy::QUEUE;  // MP-0500: busy-lane policy
    std::vector<std::string> precheck;   // "${…}" expressions, all must be true
    Json_de     approval;           // "auto" | "operator" | {auto_with_veto}
    Json_de     allocate;           // verbatim (P4B-05 - unused here)
    bool        transit = false;    // P4B-07 climb-first; parse resolves
                                    // (explicit field, else on when allocated)
    std::string gen_type;           // gen.type (a P4B-03 generator name)
    Json_de     gen_params;         // gen.params verbatim; "${…}" evaluated per key
    std::vector<SvTemplateAction> each_actions;
    // the compiled position-independent end block: items appended behind
    // the generated ones, rows shifted by the generated count
    std::vector<SvFcItem> post_items;
    std::vector<SvRow>    post_rows;
    std::string end_state = "hold";
    int         backstop_timeout = 300;
    std::string backstop_then = "rtl";
};

/// one instantiated template: the FC items + manifest rows the package
/// gains when it is injected (P4B-04). `items` includes post_items;
/// `rows` carry package-relative seqs only AFTER injection - as created
/// they are segment-relative (1..n, at_seq anchored the same way).
struct SvDynamicSegment
{
    std::string mission;            // template id
    std::string instance_key;       // "<mission>|<envelope id|0>"
    int         seg_start = -1;     // package seq of item 1 once injected
    std::vector<SvFcItem> items;
    std::vector<SvRow>    rows;
    std::string hash;               // "sha256:<hex>" over canonical items JSON
    // the triggering envelope kept for the activation (ctx.event, P4B-04
    // review X2): persisted so preemption/restore keep it
    Json_de     trigger_event;
    Json_de     warnings;           // generator warnings (journal only)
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
    // P4B-04: the triggering envelope ({id,n,p,src,t,tgt}) the activation
    // keeps - ctx.event survives preemption and restore
    Json_de     trigger_event;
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
// P4B-10: the adapter's transfer budget grows by 500 ms per item past
// 20 (de_mavlink navActionDeadlineMs) - the paged deadline follows it so
// a long segment (a 54-item survey resume) is not cut off at 25 s
constexpr int64_t SV_PAGED_ITEM_ALLOWANCE_MS = 500;
constexpr int     SV_PAGED_ITEMS_IN_BASE     = 20;
inline int64_t svPagedActivationTimeoutMs (const int segment_items)
{
    const int extra = segment_items - SV_PAGED_ITEMS_IN_BASE;
    return SV_PAGED_ACTIVATION_TIMEOUT_MS +
           (extra > 0 ? (int64_t) extra * SV_PAGED_ITEM_ALLOWANCE_MS : 0);
}

// P4B-09: a controlled launch activation covers the load-only upload
// (30 s adapter budget) + preflight + a non-forced arm (8 s) + the
// goto and the first current==start report
constexpr int64_t SV_LAUNCH_ACTIVATION_TIMEOUT_MS = 45000;

// P2-10: a mode report of the pre-command mode inside this window is the
// in-flight transition, not a pilot override
constexpr int64_t SV_MODE_TRANSITION_MS = 2000;

// P2-10: battery <= sv_battery_low_pct must persist this long before the
// battery_low handler fires
constexpr int64_t SV_BATTERY_LOW_MS = 5000;

// P4A-04: latched events kept with their envelope meta (world-model seed)
constexpr size_t SV_EVENT_SEEN_MAX = 128;


/// P4A-04: fleet metadata that travels with a delivered event on the
/// supervisor event path (shared by the nav core and the sensor lane).
/// src is the originating party id (the wire "sd"), t the fleet ms
/// (0 before P4A-07), tgt the world-model target link (P4A-08).
struct SvEventMeta
{
    std::string source_party;   // wire "sd" (envelope src)
    std::string role;
    int64_t     fleet_time_ms = 0;  // wire "t"
    std::string target_id;      // wire "tgt"
    // P4F-02: envelope identity + freshness for the fact store. id is the
    // 1090 uuid ("" on legacy/local paths), age_ms the envelope "age"
    // (ms since the sender created the event, refreshed on resend).
    std::string id;
    int64_t     age_ms = 0;
    // P4F-03: the author's fact sequence (0 = not a fact / unknown)
    int64_t     fact_sequence = 0;  // wire "fq"
    // P4F-05: provenance for the launch-grant decision. rl is the 1090
    // fact-replay relay party ("" = direct); via is the transport that
    // delivered the trigger: "bus" (1090), "gcs" (1086 fire/manual),
    // "legacy" (1061 Sync_EventFire) or "local" (in-process/self).
    std::string rl;
    std::string via;
};

/// one latched occurrence of an event - the fleet world-model seed the
/// run file persists (P4A-04; consumed by P4A-10/P4B-04)
struct SvEventSeen
{
    std::string name;
    std::string source_party;
    std::string role;
    int64_t     at_ms = 0;          // receive mono ms
    int64_t     fleet_time_ms = 0;  // event fleet ms
    std::string target_id;
    Json_de     payload;
    // P4B-04: the 1090 envelope id ("" on legacy/local paths) - ctx.event
    // carries it for once_per:event keys and the instance_key
    std::string envelope_id;
    // P4F-05: relay + transport markers (same meaning as SvEventMeta) -
    // persisted with the trigger event so a restored run keeps the
    // launch-grant provenance
    std::string rl;
    std::string via;
};

/// P4A-04: one event-log row {n,src,role,at,t,tgt,p[,eid,rl,via]} -
/// shared by the run-file "seen" block and the 1087 "seen" push.
inline Json_de svEventSeenJson (const SvEventSeen& e)
{
    Json_de se = {{"n", e.name}, {"src", e.source_party},
                  {"role", e.role}, {"at", e.at_ms},
                  {"t", e.fleet_time_ms}, {"tgt", e.target_id},
                  {"p", e.payload}};
    // P4B-04: the envelope id feeds once_per:'event' + ctx.event.id
    if (!e.envelope_id.empty()) se["eid"] = e.envelope_id;
    // P4F-05: provenance restores with the trigger record
    if (!e.rl.empty())   se["rl"]  = e.rl;
    if (!e.via.empty())  se["via"] = e.via;
    return se;
}


// ------------------------------------------------------------------ SG-05

/// SG-05: the exact cause of the last gate/branch release. `by` is the
/// journal cause token (the event/fact name, or "cond"/"time_at"/
/// "arrive_at"); `id`/`src` are the firing envelope's 1090 uuid and
/// source party ("" on legacy/local paths and for non-event causes).
/// Journaled as "released by <by> id=<id> src=<src>" and mirrored into
/// the 1087 "rel" block {st,by,id,src,t}.
struct SvReleaseCause
{
    std::string step;            // released step id           (1087 "st")
    std::string by;              // cause token                (1087 "by")
    std::string id;              // cause envelope uuid        (1087 "id")
    std::string src;             // cause source party         (1087 "src")
    int64_t     t_ms    = 0;     // fleet ms of the release    (1087 "t")
    int64_t     mono_ms = 0;     // local mono ms - ordering only
    bool        valid   = false;
};

/// SG-05: journal suffix for an event/fact cause - " id=<id> src=<src>",
/// each field present only when known ("" when neither is - the bare
/// token keeps a legacy/local release byte-identical to before).
inline std::string svReleaseCauseSuffix (const std::string& id,
                                       const std::string& src)
{
    std::string s;
    if (!id.empty())  s += " id=" + id;
    if (!src.empty()) s += " src=" + src;
    return s;
}

/// SG-05: the 1087 "rel" block {st,by,id,src,t} for a release cause.
inline Json_de svReleaseStatusJson (const SvReleaseCause& r)
{
    return {{"st", r.step}, {"by", r.by}, {"id", r.id},
            {"src", r.src}, {"t", r.t_ms}};
}


// ------------------------------------------------------------------ MP-0268

/// MP-0268: the last refused supervisor action, mirrored into the 1087
/// "aerr" block {a,text,by,t} so the GCS panel shows a refusal where the
/// action was taken - not only in the global message log. Journaled as
/// "REFUSED <a>: <text> by <sender>". Cleared on any engine transition
/// and before each new mutating action (a fresh refusal re-sets it).
struct SvActionError
{
    std::string action;          // the refused action verb   (1087 "a")
    std::string text;            // the refusal text          (1087 "text")
    std::string by;              // requesting station        (1087 "by")
    int64_t     unix_s = 0;      // wall-clock of the refusal (1087 "t")
    bool        valid  = false;
};


// ------------------------------------------------------------------ P4A-11

/// one operation phase (fleet.phases[i]): entered when an event equal to
/// enter_on is first seen in the run; a phase without enter_on is a
/// grouping-only / start phase. The array order is display order only.
struct SvPhase
{
    std::string id;
    std::string enter_on;   // "" = no enter event
};

/// fleet.end: any event in `on` ends the operation once; `then` maps a
/// role ("*" = every unlisted role) to "rtl" | "land" | "hold"
struct SvOpEnd
{
    std::set<std::string>            ending_events;   // fleet.end.on
    std::map<std::string, std::string> role_end_actions; // fleet.end.then
};


/**
 * @brief the compiled per-vehicle package (de.package/2), already hash
 *  verified by the IO layer (P2-03). Indexes are built once at load.
 */
struct SvPackage
{
    std::string hash;
    std::string operation_name;     // package "op"
    std::string role;
    std::string vehicle_type;       // "copter" | "plane" | "rover"
    // P4A-01/04: de.package/2.2 fleet fields - op_hash is the operation
    // content hash the 1090 envelope carries as "oh"; fleet holds
    // roles/phases/event_ttl verbatim
    std::string operation_hash;             // wire "op_hash"
    bool        has_fleet = false;  // schema 2.2 -> the 1090 bus is up
    Json_de     fleet;
    // P4A-11: typed copies of fleet.phases / fleet.end (the raw JSON
    // stays in `fleet`; the peer_lost handler stays in `handlers`)
    std::vector<SvPhase> phases;
    SvOpEnd     op_end;
    std::vector<std::string> required_caps;     // package "requires" list
    std::vector<SvFcItem> fc_items;
    std::map<std::string, SvMission> missions;
    std::vector<SvRow> rows;
    Json_de events;
    Json_de handlers;
    // P4A-12: the package "fences" array - v1 wire fence objects
    // ({n,a,o,r,t,c,"0".."c-1"}), installed verbatim through the DE
    // fence path at load/PREPARE
    Json_de fences;

    // P4B-01: de.package/2.3 template missions + the op-level metadata
    // the instantiator/allocator reads at runtime. `templates` keys are
    // template ids; `area`/`params`/`alt_layers`/`confirm` stay verbatim
    // JSON (they feed the expression ctx op.{area,params}).
    std::map<std::string, SvTemplate> templates;
    Json_de     area;               // [[lat,lng],...] or null
    Json_de     alt_layers;         // {base,step,count} or null
    Json_de     confirm;            // ConfirmPolicy verbatim or null
    Json_de     params;             // op params verbatim or null
    std::string role_start;         // "air" | "ground" ("" = not a 2.3 pkg)
    bool        auto_launch = false;
    // P4F-04: the package "launch" block ({envelope, envelope_hash}) -
    // verbatim JSON; the launch-grant paths parse it once per load
    Json_de     launch;
    int         role_layer = -1;    // P4B-07 altitude-layer index (-1 none)
    Json_de     reserved_layers;    // P4B-07: every role's `layer` claim
                                    // (sorted unique ints) or absent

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

    // SU-02: at least one sensor mission -> the run needs the sensor lane
    bool hasSensorMissions () const;
    // SU-02: at least one mission with an FC segment / non-sensor mission
    bool hasFlightMissions () const;

    /// P4F-01/02: `name` is a fact (never expires in the run): listed in
    /// fleet.event_sticky, or a target detection (event_targets /
    /// events[name].target) - implicit facts even for a package compiled
    /// by a pre-P4F compiler.
    bool isStickyEvent (const std::string& name) const
    {
        if (isTargetEvent(name)) return true;
        if (fleet.is_object() && fleet.contains("event_sticky") &&
            fleet["event_sticky"].is_array())
            for (const Json_de& e : fleet["event_sticky"])
                if (e.is_string() && e.get<std::string>() == name)
                    return true;
        return false;
    }

    /// P4A-08/P4F-01: `name` is a target detection event
    bool isTargetEvent (const std::string& name) const
    {
        if (fleet.is_object() && fleet.contains("event_targets") &&
            fleet["event_targets"].is_object() &&
            fleet["event_targets"].contains(name))
            return true;
        if (events.is_object() && events.contains(name) &&
            events[name].is_object() && events[name].contains("target"))
            return true;
        return false;
    }

    /// P4A-04: TTL (s) for a fleet event: fleet.event_ttl[name], else `def`
    int64_t eventTtlS (const std::string& name, const int64_t def) const
    {
        if (fleet.is_object() && fleet.contains("event_ttl") &&
            fleet["event_ttl"].is_object() &&
            fleet["event_ttl"].contains(name) &&
            fleet["event_ttl"][name].is_number())
            return fleet["event_ttl"][name].get<int64_t>();
        return def;
    }

    /// P4A-04: `name` is a package-declared event (the "events" map, a
    /// mission trigger, or a sensor emit step) - a local module event
    /// matching one is republished as a fleet event; anything else
    /// stays local
    bool declaresEvent (const std::string& name) const
    {
        if (events.is_object() && events.contains(name)) return true;
        // a target event is implicitly declared: the op maps it to a
        // world-model class precisely so the detecting unit publishes
        // it to the fleet (module-emitted events like detect.detected
        // are not in any role's compiled events map). Same rule the
        // fact layer applies in isStickyEvent.
        if (isTargetEvent(name)) return true;
        for (const auto& kv : missions)
        {
            const SvMission& m = kv.second;
            if (m.trigger.type == SvTriggerType::EVENT &&
                m.trigger.event == name)
                return true;
            for (const SvSensorStep& s : m.steps)
                if (s.kind == SvSensorStepKind::EMIT && s.event == name)
                    return true;
        }
        // P4B-04: a template's trigger event is declared like any mission's
        for (const auto& kv : templates)
            if (kv.second.trigger.type == SvTriggerType::EVENT &&
                kv.second.trigger.event == name)
                return true;
        return false;
    }

    /// MP-0521: a declared event whose payload schema carries
    /// pos:"geo" gets the emitting unit's position stamped when the
    /// producer omits it - de_precland knows the deck-landing failure
    /// happened but has no fix of its own, so the supervisor fills pos
    /// with this unit's location before the event latches or rides the
    /// wire. A target detection is excluded: its pos is the target's,
    /// never the unit's. Returns payload unchanged when the schema has
    /// no geo pos, pos is already set, or pos is not a valid fix.
    Json_de stampEventPos (const std::string& name, const Json_de& payload,
                           const Json_de& pos) const
    {
        if (!payload.is_object()) return payload;
        if (payload.contains("pos") && !payload["pos"].is_null())
            return payload;
        if (!pos.is_array() || pos.size() < 2) return payload;
        if (isTargetEvent(name)) return payload;
        if (!events.is_object() || !events.contains(name)) return payload;
        const Json_de& ev = events[name];
        if (!ev.is_object() || !ev.contains("payload") ||
            !ev["payload"].is_object())
            return payload;
        const Json_de& schema = ev["payload"];
        if (!schema.contains("pos") || !schema["pos"].is_string() ||
            schema["pos"].get<std::string>() != "geo")
            return payload;
        Json_de out = payload;
        out["pos"] = pos;
        return out;
    }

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
