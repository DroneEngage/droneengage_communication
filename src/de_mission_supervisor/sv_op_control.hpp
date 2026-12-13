#ifndef SV_OP_CONTROL_HPP_
#define SV_OP_CONTROL_HPP_

/**
 * @file sv_op_control.hpp
 * @brief TASK-P4A-09 - pure helpers for the DE_OP_CONTROL (1094) two-phase
 * deploy: PREPARE -> READY/FAIL -> START/ABORT (+ STATUS).
 *
 * Everything here is pure (std + Json_de only): the wire messages are
 * parsed/validated and the start-schedule decision is made without touching
 * the supervisor's sockets, clock or locks - tested in
 * src/test/test_sv_op_control.cpp.
 *
 * Wire (GCS -> unit):
 *   {a:"prepare", op, oh, run, bind:{party:role,...}, pkg, hash}
 *   {a:"start",   run, t_start, start_in_ms, start?:{role:mission}}
 *   {a:"abort",   run, why}
 *   {a:"release", run, aid, index}                     (P6-07 sector reassign)
 *   {a:"status",  run}
 *   {a:"authorize", run, grant:{id,role,party,envelope_hash,
 *                               valid_for_s,max_launches,by,gcs}} (P4F-05)
 *   {a:"revoke_launch", run, grant:"<id>"}             (P4F-05)
 *   {a:"rebind",  run, role, from, to}                 (MP-0496 unit replace)
 *   {a:"amend",  run, oh, base, pkg, hash}             (MP-0492 stage)
 *   {a:"commit", run, hash}                            (MP-0492 apply)
 * Wire (unit -> GCS):
 *   {a:"ready", run, hash}   {a:"fail", run, why}   {a:"started", run}
 *   {a:"released", run, aid, index}                    (P6-07)
 *   {a:"rebound", run, role, from, to}                 (MP-0496)
 *   {a:"status", run, st, role, hash, armed}
 *   {a:"grant", run, grant:"<id>", st, why?, left_s?, uses_left?} (P4F-05)
 *   {a:"amended", run, hash}   {a:"committed", run, hash}        (MP-0492)
 */

#include <algorithm>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "launch/sv_launch_grant.hpp"        // SvLaunchGrantRecord (P4F-05)
#include "sv_types.hpp"                      // SvMission (MP-0492 amend)
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{

/// t_start more than this far ahead of fleet time is refused (CLOCK.md/
/// the task's "max 30 s ahead")
constexpr int64_t SV_OP_START_MAX_AHEAD_MS = 30000;
/// a start marginally in the past (clock jitter) still fires now; beyond
/// this it is a stale START and refused
constexpr int64_t SV_OP_START_MAX_PAST_MS  = 1000;
/// same bound for the relative fallback (start_in_ms), and its default
constexpr int64_t SV_OP_START_DEFAULT_IN_MS = 5000;

// ---------------------------------------------------------------------------
// PREPARE
// ---------------------------------------------------------------------------

struct SvOpPrepare
{
    bool        ok = false;
    std::string why;                                // parse failure reason
    std::string operation_name;                     // wire "op"
    std::string operation_hash;                     // wire "oh"
    std::string run_id;                             // wire "run"
    std::map<std::string, std::string> party_roles; // wire "bind": party -> role
    std::string package_json;                       // wire "pkg": canonical package string
    std::string package_hash;                       // wire "hash": "sha256:<hex>"
};

/**
 * Field-shape validation of a PREPARE payload. The semantic checks (hash,
 * schema, vehicle class, role) run in the supervisor where the package
 * model lives; here we only guarantee every needed field is present and
 * correctly typed.
 */
inline SvOpPrepare svOpParsePrepare (const Json_de& cmd)
{
    SvOpPrepare p;
    const auto req = [&](const char* k, Json_de::value_t t) -> bool {
        return cmd.contains(k) && cmd[k].type() == t;
    };
    if (!req("op",   Json_de::value_t::string) ||
        !req("oh",   Json_de::value_t::string) ||
        !req("run",  Json_de::value_t::string) ||
        !req("pkg",  Json_de::value_t::string) ||
        !req("hash", Json_de::value_t::string) ||
        !req("bind", Json_de::value_t::object))
    {
        p.why = "prepare needs op, oh, run, bind, pkg, hash";
        return p;
    }
    p.operation_name = cmd["op"].get<std::string>();
    p.operation_hash = cmd["oh"].get<std::string>();
    p.run_id         = cmd["run"].get<std::string>();
    p.package_json   = cmd["pkg"].get<std::string>();
    p.package_hash   = cmd["hash"].get<std::string>();
    for (auto it = cmd["bind"].begin(); it != cmd["bind"].end(); ++it)
        if (it.value().is_string())
            p.party_roles[it.key()] = it.value().get<std::string>();
    if (p.party_roles.empty())
    {
        p.why = "prepare bind map is empty";
        return p;
    }
    p.ok = true;
    return p;
}

/**
 * Prepare-time checks that need the parsed package + our own party id.
 * Returns "" on success, else the FAIL reason (sent to the GCS verbatim -
 * keep it short and actionable).
 */
inline std::string svOpCheckPrepare (
    const SvOpPrepare& p,
    const std::string& our_party,
    const std::string& pkg_role,
    const std::string& pkg_op_hash,
    const bool pkg_has_fleet)
{
    if (!pkg_has_fleet)
        return "not a fleet package";
    const auto it = p.party_roles.find(our_party);
    if (it == p.party_roles.end())
        return "not bound";
    if (it->second != pkg_role)
        return "wrong role";
    if (!pkg_op_hash.empty() && pkg_op_hash != p.operation_hash)
        return "operation hash mismatch";
    return "";
}

// ---------------------------------------------------------------------------
// START
// ---------------------------------------------------------------------------

struct SvOpStart
{
    bool        ok = false;
    std::string why;
    std::string run_id;                           // wire "run"
    bool        has_start_fleet_ms = false;       // wire "t_start" present
    int64_t     start_fleet_ms = 0;               // wire "t_start" (fleet ms)
    int64_t     start_in_ms = -1;                 // -1 = absent
    std::map<std::string, std::string> role_missions; // wire "start": role -> mission (A6)
};

inline SvOpStart svOpParseStart (const Json_de& cmd)
{
    SvOpStart s;
    if (!cmd.contains("run") || !cmd["run"].is_string())
    {
        s.why = "start needs run";
        return s;
    }
    s.run_id = cmd["run"].get<std::string>();
    if (cmd.contains("t_start") && cmd["t_start"].is_number())
    {
        s.has_start_fleet_ms = true;
        s.start_fleet_ms = cmd["t_start"].get<int64_t>();
    }
    if (cmd.contains("start_in_ms") && cmd["start_in_ms"].is_number())
        s.start_in_ms = cmd["start_in_ms"].get<int64_t>();
    if (cmd.contains("start") && cmd["start"].is_object())
        for (auto it = cmd["start"].begin(); it != cmd["start"].end(); ++it)
            if (it.value().is_string())
                s.role_missions[it.key()] = it.value().get<std::string>();
    s.ok = true;
    return s;
}

/** A6: our role's mission from the start map; "" = the package default. */
inline std::string svOpStartMission (const SvOpStart& s, const std::string& my_role)
{
    const auto it = s.role_missions.find(my_role);
    return (it == s.role_missions.end()) ? std::string() : it->second;
}

// ---------------------------------------------------------------------------
// the schedule decision (pure - the test pins every branch)
// ---------------------------------------------------------------------------

enum class SvOpStartKind { NOW, LATER, FAIL };

struct SvOpStartDecision
{
    SvOpStartKind kind = SvOpStartKind::FAIL;
    int64_t       wait_ms = 0;
    std::string   why;      // FAIL reason, or the journal note for relative
};

/**
 * Decide when a fleet START fires (task spec):
 *  - tq >= 1 and t_start ahead -> wait until now_fleet reaches it
 *    (up to SV_OP_START_MAX_AHEAD_MS; further -> FAIL)
 *  - t_start past by more than SV_OP_START_MAX_PAST_MS -> FAIL (stale)
 *  - tq == 0 (or no usable t_start) -> wait start_in_ms from receipt
 *    ("start relative (no fleet time)"); absent/oversized -> FAIL
 */
inline SvOpStartDecision svOpScheduleStart (
    const int tq,
    const int64_t now_fleet_ms,
    const SvOpStart& s)
{
    SvOpStartDecision d;
    if (tq >= 1 && s.has_start_fleet_ms)
    {
        const int64_t wait = s.start_fleet_ms - now_fleet_ms;
        if (wait < -SV_OP_START_MAX_PAST_MS)
        {
            d.why = "t_start in the past";
            return d;
        }
        if (wait > SV_OP_START_MAX_AHEAD_MS)
        {
            d.why = "t_start too far ahead";
            return d;
        }
        d.kind = (wait <= 0) ? SvOpStartKind::NOW : SvOpStartKind::LATER;
        d.wait_ms = wait > 0 ? wait : 0;
        return d;
    }
    // relative fallback: no fleet time (tq 0), or a start that lacks t_start
    const int64_t rel = (s.start_in_ms >= 0) ? s.start_in_ms
                                             : SV_OP_START_DEFAULT_IN_MS;
    if (rel < 0 || rel > SV_OP_START_MAX_AHEAD_MS)
    {
        d.why = "start_in_ms out of range";
        return d;
    }
    d.kind = (rel == 0) ? SvOpStartKind::NOW : SvOpStartKind::LATER;
    d.wait_ms = rel;
    d.why = "start relative (no fleet time)";
    return d;
}

// ---------------------------------------------------------------------------
// DE-0194: the boot-restore decision for a persisted schedule (pure - the
// test pins every branch)
// ---------------------------------------------------------------------------

struct SvOpSchedRestore
{
    bool        keep = false;
    bool        relative = false;
    int64_t     left_ms = 0;      // relative: remaining wait (0 = fire now)
    int64_t     fleet_ms = 0;     // absolute: the deadline to re-arm
    std::string   why;            // journal note when the restore is dropped
};

/**
 * Decide whether a persisted fleet START survives a restart (DE-0194).
 * A live START refuses a t_start more than SV_OP_START_MAX_PAST_MS in
 * the past - a restored one gets the same bound, measured across the
 * downtime:
 *  - relative arm: left_ms shrank by the wall-clock downtime; a deadline
 *    that passed by more than MAX_PAST is stale -> drop
 *  - absolute arm: boundable only when the save rode a synced fleet
 *    stamp (saved_fleet_ms > 0); fleet_now ~ saved + downtime, and a
 *    deadline more than MAX_PAST behind it is stale -> drop. Without a
 *    stamp the arm is kept, unbounded (pre-fix files, unsynced save)
 */
inline SvOpSchedRestore svOpRestoreSched (
    const bool     relative,
    const int64_t  saved_left_ms,
    const int64_t  fleet_ms,
    const int64_t  saved_fleet_ms,
    const int64_t  down_ms)
{
    SvOpSchedRestore r;
    if (relative)
    {
        if (down_ms - saved_left_ms > SV_OP_START_MAX_PAST_MS)
        {
            r.why = "restored t_start stale";
            return r;
        }
        r.keep     = true;
        r.relative = true;
        r.left_ms  = std::max<int64_t>(0, saved_left_ms - down_ms);
        return r;
    }
    if (fleet_ms <= 0) return r;
    if (saved_fleet_ms > 0 &&
        saved_fleet_ms + down_ms - fleet_ms > SV_OP_START_MAX_PAST_MS)
    {
        r.why = "restored t_start stale";
        return r;
    }
    r.keep     = true;
    r.fleet_ms = fleet_ms;
    return r;
}

// ---------------------------------------------------------------------------
// P4F-05: authorize / revoke_launch
// ---------------------------------------------------------------------------

/// the grant object an {a:"authorize"} carries - field-shape only; the
/// store applies the accept matrix (party/run/role/hash/bounds)
struct SvOpAuthorize
{
    bool        ok = false;
    std::string why;
    std::string run_id;
    SvLaunchGrantRecord grant;
};

inline SvOpAuthorize svOpParseAuthorize (const Json_de& cmd)
{
    SvOpAuthorize a;
    if (!cmd.contains("run") || !cmd["run"].is_string() ||
        !cmd.contains("grant") || !cmd["grant"].is_object())
    {
        a.why = "authorize needs run + grant object";
        return a;
    }
    a.run_id = cmd["run"].get<std::string>();
    const Json_de& g = cmd["grant"];
    a.grant.id            = g.value("id", std::string());
    a.grant.role          = g.value("role", std::string());
    a.grant.party         = g.value("party", std::string());
    a.grant.envelope_hash = g.value("envelope_hash", std::string());
    a.grant.valid_for_s   = g.value("valid_for_s", (int64_t) 0);
    a.grant.max_launches  = g.value("max_launches", 0);
    a.grant.by            = g.value("by", std::string());
    a.grant.gcs           = g.value("gcs", std::string());
    a.ok = true;
    return a;
}

struct SvOpRevoke
{
    bool        ok = false;
    std::string why;
    std::string run_id;
    std::string grant_id;
};

inline SvOpRevoke svOpParseRevoke (const Json_de& cmd)
{
    SvOpRevoke r;
    r.run_id    = cmd.value("run", "");
    r.grant_id  = cmd.value("grant", "");
    if (r.grant_id.empty())
    {
        r.why = "revoke_launch needs grant id";
        return r;
    }
    r.ok = true;
    return r;
}

// ---------------------------------------------------------------------------
// AMEND / COMMIT (MP-0492 - LIVE-OPERATIONS.md §1/§3/§5, D-0223)
// ---------------------------------------------------------------------------

/**
 * Two-phase live amend of a RUNNING/PAUSED run. `amend` validates the
 * candidate package against the loaded one and stages the merged result;
 * `commit` performs the swap. The wire `pkg` is a fresh compile of the
 * whole operation - the unit merges it onto the package it holds
 * (append-only fc_items/manifest, section 3) so every existing FC seq
 * stays valid.
 */
struct SvOpAmend
{
    bool        ok = false;
    std::string why;
    std::string run_id;              // wire "run" - the live run id
    std::string operation_hash;      // wire "oh" - the NEW op hash
    std::string base_hash;           // wire "base" - package hash held now
    std::string package_json;        // wire "pkg" - canonical package text
    std::string package_hash;        // wire "hash" - sha256 hex of pkg bytes
};

inline SvOpAmend svOpParseAmend (const Json_de& cmd)
{
    SvOpAmend r;
    const auto req = [&](const char* k) -> bool {
        return cmd.contains(k) && cmd[k].is_string() &&
               !cmd[k].get<std::string>().empty();
    };
    if (!req("run") || !req("oh") || !req("base") ||
        !req("pkg") || !req("hash"))
    {
        r.why = "amend needs run, oh, base, pkg and hash";
        return r;
    }
    r.run_id         = cmd["run"].get<std::string>();
    r.operation_hash = cmd["oh"].get<std::string>();
    r.base_hash      = cmd["base"].get<std::string>();
    r.package_json   = cmd["pkg"].get<std::string>();
    r.package_hash   = cmd["hash"].get<std::string>();
    r.ok = true;
    return r;
}

struct SvOpCommit
{
    bool        ok = false;
    std::string why;
    std::string run_id;              // wire "run"
    std::string hash;                // wire "hash" - the staged merged hash
};

inline SvOpCommit svOpParseCommit (const Json_de& cmd)
{
    SvOpCommit r;
    const auto req = [&](const char* k) -> bool {
        return cmd.contains(k) && cmd[k].is_string() &&
               !cmd[k].get<std::string>().empty();
    };
    if (!req("run") || !req("hash"))
    {
        r.why = "commit needs run and hash";
        return r;
    }
    r.run_id = cmd["run"].get<std::string>();
    r.hash   = cmd["hash"].get<std::string>();
    r.ok = true;
    return r;
}

// ---- the safe-subset merge (section 3) ------------------------------------
//
// Top-level keys an amend may differ on; every other key must be
// value-identical between the held package and the candidate.
inline bool svAmendTopKeyMutable (const std::string& k)
{
    return k == "op" || k == "hash" || k == "op_hash" ||
           k == "missions" || k == "manifest" || k == "fc_items";
}

// mission keys an amend may differ on (body/end_state/backstop/sensor
// steps); trigger/priority/once_per/sensor and anything unknown is
// identity - a change there is refused for EVERY mission, live or not.
inline bool svAmendMissionKeyMutable (const std::string& k)
{
    return k == "segment" || k == "end_state" || k == "end_backstop" ||
           k == "repeat_min_s" || k == "claims" || k == "on_exit" ||
           k == "steps";
}

inline const Json_de svAmendJsonMember (const Json_de& j, const std::string& k)
{
    return (j.is_object() && j.contains(k)) ? j[k] : Json_de(nullptr);
}

// a mission's FC segment as {start,end}; false when absent/malformed
inline bool svAmendSegRange (const Json_de& m, int& start, int& end)
{
    start = end = -1;
    if (!m.is_object()) return false;
    const Json_de s = svAmendJsonMember(m, "segment");
    if (!s.is_object()) return false;
    const Json_de js = svAmendJsonMember(s, "start");
    const Json_de je = svAmendJsonMember(s, "end");
    if (!js.is_number_integer() || !je.is_number_integer()) return false;
    start = js.get<int>();
    end   = je.get<int>();
    return start >= 1 && end >= start;
}

// fc_items are 0-based; package seq s is fc_items[s-1]
inline Json_de svAmendFcSlice (const Json_de& fc_items, const int start,
                              const int end)
{
    Json_de out = Json_de::array();
    if (!fc_items.is_array() || start < 1) return out;
    for (int s = start; s <= end && s <= (int) fc_items.size(); ++s)
        out.push_back(fc_items[s - 1]);
    return out;
}

struct SvAmendMerge
{
    bool        ok = false;
    std::string why;
    Json_de     doc;                       // the merged package document
    std::set<std::string> amended;         // missions whose content changed
    std::set<std::string> appended;        // subset that gained appended FC items
};

/**
 * Merge the candidate package `new_j` onto the held package `old_j`
 * (both already parsed package documents). The result keeps every
 * base-layout fc_items/manifest entry valid: unchanged missions keep
 * their segment range and rows are re-anchored, amended missions get
 * their new items appended at the tail with seg_start/seg_end repointed
 * and their manifest rows remapped. Anything outside the section-3 safe
 * subset is a refusal - the caller replies {a:"fail"} and nothing changes.
 */
inline SvAmendMerge svAmendMergePackages (const Json_de& old_j,
                                          const Json_de& new_j)
{
    SvAmendMerge r;
    auto refuse = [&r](const std::string& why) { r.why = why; return r; };

    if (!old_j.is_object() || !new_j.is_object())
        return refuse("packages must be JSON objects");
    const Json_de old_fc = svAmendJsonMember(old_j, "fc_items");
    const Json_de new_fc = svAmendJsonMember(new_j, "fc_items");
    const Json_de old_mf = svAmendJsonMember(old_j, "missions");
    const Json_de new_mf = svAmendJsonMember(new_j, "missions");
    const Json_de old_mn = svAmendJsonMember(old_j, "manifest");
    const Json_de new_mn = svAmendJsonMember(new_j, "manifest");
    if (!old_fc.is_array() || !new_fc.is_array() ||
        !old_mf.is_object() || !new_mf.is_object() ||
        !old_mn.is_array() || !new_mn.is_array())
        return refuse("package is missing fc_items/missions/manifest");

    // 1. refused top-level fields must be value-identical
    {
        std::set<std::string> keys;
        for (auto it = old_j.begin(); it != old_j.end(); ++it) keys.insert(it.key());
        for (auto it = new_j.begin(); it != new_j.end(); ++it) keys.insert(it.key());
        for (const std::string& k : keys)
        {
            if (svAmendTopKeyMutable(k)) continue;
            if (svAmendJsonMember(old_j, k) != svAmendJsonMember(new_j, k))
                return refuse("field '" + k + "' cannot be amended");
        }
    }

    // 2. the mission id set is fixed - add/remove/rename is refused
    for (auto it = old_mf.begin(); it != old_mf.end(); ++it)
        if (!new_mf.contains(it.key()))
            return refuse("mission '" + it.key() + "' removed");
    for (auto it = new_mf.begin(); it != new_mf.end(); ++it)
        if (!old_mf.contains(it.key()))
            return refuse("mission '" + it.key() + "' added");

    // 3. per-mission diff + appended-range assignment (new-doc order)
    struct MissionPlan
    {
        bool body_changed  = false;
        bool items_changed = false;
        int  new_seg_start = -1, new_seg_end = -1;    // range in new_j
        int  merged_seg_start = -1, merged_seg_end = -1;
    };
    std::map<std::string, MissionPlan> plans;
    int append_next = (int) old_fc.size() + 1;
    for (auto it = new_mf.begin(); it != new_mf.end(); ++it)
    {
        const std::string& id = it.key();
        const Json_de& om = old_mf[id];
        const Json_de& nm = it.value();
        if (!om.is_object() || !nm.is_object())
            return refuse("mission '" + id + "' is not an object");
        MissionPlan& pl = plans[id];

        // identity fields: every key but the amend-mutable ones
        {
            std::set<std::string> keys;
            for (auto k = om.begin(); k != om.end(); ++k) keys.insert(k.key());
            for (auto k = nm.begin(); k != nm.end(); ++k) keys.insert(k.key());
            for (const std::string& k : keys)
            {
                if (svAmendMissionKeyMutable(k)) continue;
                if (svAmendJsonMember(om, k) != svAmendJsonMember(nm, k))
                    return refuse("mission '" + id + "' field '" + k +
                                  "' cannot be amended");
            }
        }

        int os = -1, oe = -1, ns = -1, ne = -1;
        const bool oseg = svAmendSegRange(om, os, oe);
        const bool nseg = svAmendSegRange(nm, ns, ne);
        // gaining or losing the FC segment is structural - the safe
        // subset only re-points an existing segment's items
        if (oseg != nseg)
            return refuse("mission '" + id +
                          "' cannot gain or lose its segment");
        pl.new_seg_start = ns;
        pl.new_seg_end   = ne;
        const Json_de oitems = oseg ? svAmendFcSlice(old_fc, os, oe)
                                    : Json_de::array();
        const Json_de nitems = nseg ? svAmendFcSlice(new_fc, ns, ne)
                                    : Json_de::array();
        pl.items_changed = (oitems != nitems);
        for (const char* k : {"end_state", "end_backstop", "repeat_min_s",
                              "claims", "on_exit", "steps"})
        {
            if (svAmendJsonMember(om, k) != svAmendJsonMember(nm, k))
            {
                pl.body_changed = true;
                break;
            }
        }
        if (pl.items_changed && nseg)
        {
            pl.merged_seg_start = append_next;
            pl.merged_seg_end   = append_next + (int) nitems.size() - 1;
            append_next += (int) nitems.size();
        }
        else if (oseg)
        {
            // identical items keep the base-layout range
            pl.merged_seg_start = os;
            pl.merged_seg_end   = oe;
        }
        else if (nseg)
        {
            return refuse("mission '" + id + "' segment cannot be mapped");
        }
    }

    // 4. merged fc_items: the base layout verbatim, then each amended
    //    mission's new segment items in new-doc mission order
    Json_de merged_fc = old_fc;
    Json_de merged_missions = Json_de::object();
    for (auto it = new_mf.begin(); it != new_mf.end(); ++it)
    {
        const std::string& id = it.key();
        const Json_de& nm = it.value();
        const Json_de& om = old_mf[id];
        const MissionPlan& pl = plans[id];
        Json_de mm = nm;
        if (pl.items_changed && pl.merged_seg_start >= 1)
        {
            for (const Json_de& item :
                 svAmendFcSlice(new_fc, pl.new_seg_start, pl.new_seg_end))
                merged_fc.push_back(item);
            mm["segment"] = {{"start", pl.merged_seg_start},
                             {"end",   pl.merged_seg_end}};
        }
        else if (om.contains("segment"))
        {
            mm["segment"] = om["segment"];
        }
        else
        {
            mm.erase("segment");
        }
        merged_missions[id] = mm;
    }

    // 5. manifest rows: the candidate's rows re-anchored into merged seq
    //    space (new-doc seq -> merged-doc seq per owning mission)
    std::map<std::string, int> row_delta;
    for (const auto& kv : plans)
    {
        int d = 0;
        if (kv.second.merged_seg_start >= 1 && kv.second.new_seg_start >= 1)
            d = kv.second.merged_seg_start - kv.second.new_seg_start;
        row_delta[kv.first] = d;
    }
    Json_de merged_manifest = Json_de::array();
    for (const Json_de& row : new_mn)
    {
        if (!row.is_object()) { merged_manifest.push_back(row); continue; }
        Json_de rr = row;
        const int d = row_delta.count(rr.value("mission", ""))
                    ? row_delta[rr.value("mission", "")] : 0;
        if (d != 0)
        {
            if (rr.contains("seq") && rr["seq"].is_number_integer())
                rr["seq"] = rr["seq"].get<int>() + d;
            if (rr.contains("at_seq") && rr["at_seq"].is_number_integer())
                rr["at_seq"] = rr["at_seq"].get<int>() + d;
        }
        merged_manifest.push_back(rr);
    }

    // 6. a row-level change marks the mission amended too (gate timeouts
    //    and action rows live in the manifest, not the mission body)
    std::map<std::string, std::vector<std::string>> old_rows, new_rows;
    for (const Json_de& row : old_mn)
        if (row.is_object())
            old_rows[row.value("mission", "")].push_back(row.dump());
    for (const Json_de& row : merged_manifest)
        if (row.is_object())
            new_rows[row.value("mission", "")].push_back(row.dump());
    for (auto& kv : old_rows) std::sort(kv.second.begin(), kv.second.end());
    for (auto& kv : new_rows) std::sort(kv.second.begin(), kv.second.end());

    for (const auto& kv : plans)
    {
        const std::string& id = kv.first;
        const MissionPlan& pl = kv.second;
        if (!(pl.body_changed || pl.items_changed ||
              old_rows[id] != new_rows[id]))
            continue;
        r.amended.insert(id);
        if (pl.items_changed && pl.merged_seg_start >= 1)
            r.appended.insert(id);
    }
    if (r.amended.empty())
        return refuse("amend changes nothing");

    Json_de doc = new_j;
    doc["fc_items"] = merged_fc;
    doc["missions"] = merged_missions;
    doc["manifest"] = merged_manifest;
    r.doc = doc;
    r.ok = true;
    return r;
}

/**
 * MP-0492 section 3/4: the id of a live dynamic (runtime-injected)
 * instance inside `live_ids`, "" when none. Dynamic missions are never
 * part of the package document, so `merge.amended` cannot name them -
 * but a commit erases and re-creates every dynamic segment, which
 * breaks a live one (dangling sensor pointers, stale resume seqs).
 * Pending instances are not in `live_ids` and rebase harmlessly.
 */
inline std::string svAmendLiveDynamicId (
    const std::map<std::string, SvMission>& missions,
    const std::set<std::string>& live_ids)
{
    for (const std::string& id : live_ids)
    {
        const auto it = missions.find(id);
        if (it != missions.end() && it->second.is_dynamic) return id;
    }
    return std::string();
}

// ---------------------------------------------------------------------------
// MP-0496: rebind - replace one bound party inside a live run
// ---------------------------------------------------------------------------

/// the {a:"rebind"} payload - field-shape only; the run/engine/role/binding
/// checks run in the supervisor where the binding lives
struct SvOpRebind
{
    bool        ok = false;
    std::string why;
    std::string run_id;        // wire "run"
    std::string role;          // wire "role" - the role `from` is bound to
    std::string from_party;    // wire "from" - the party being replaced
    std::string to_party;      // wire "to"   - its replacement
};

inline SvOpRebind svOpParseRebind (const Json_de& cmd)
{
    SvOpRebind r;
    const auto req = [&](const char* k) -> bool {
        return cmd.contains(k) && cmd[k].is_string() &&
               !cmd[k].get<std::string>().empty();
    };
    if (!req("run") || !req("role") || !req("from") || !req("to"))
    {
        r.why = "rebind needs run, role, from, to";
        return r;
    }
    r.run_id      = cmd["run"].get<std::string>();
    r.role        = cmd["role"].get<std::string>();
    r.from_party  = cmd["from"].get<std::string>();
    r.to_party    = cmd["to"].get<std::string>();
    r.ok = true;
    return r;
}

// ---------------------------------------------------------------------------
// replies (unit -> GCS)
// ---------------------------------------------------------------------------

/**
 * P4F-05: `site_auto_launch` <0 keeps the field absent (legacy shape);
 * `launch` is the {has_envelope, envelope_hash} block for a role with a
 * launch envelope (null keeps it absent).
 * D4: `fs` is the FC failsafe report {gcs,thr,bl,bc} from the nav
 * adapter (null keeps it absent); `warn` carries degraded-but-not-
 * refusing warnings such as "gcs failsafe not verified" (empty keeps it
 * absent). A "clean" ready has `fs.gcs != 0` and no warn entries.
 */
inline Json_de svOpReplyReady (const std::string& run, const std::string& hash,
                               const int site_auto_launch = -1,
                               const Json_de& launch = Json_de(nullptr),
                               const Json_de& fs = Json_de(nullptr),
                               const Json_de& warn = Json_de(nullptr))
{
    Json_de j{{"a", "ready"}, {"run", run}, {"hash", hash}};
    if (site_auto_launch >= 0)
        j["site_auto_launch"] = (site_auto_launch != 0);
    if (launch.is_object())
        j["launch"] = launch;
    if (fs.is_object())
        j["fs"] = fs;
    if (warn.is_array() && !warn.empty())
        j["warn"] = warn;
    return j;
}

inline Json_de svOpReplyFail (const std::string& run, const std::string& why)
{
    return Json_de{{"a", "fail"}, {"run", run}, {"why", why}};
}

inline Json_de svOpReplyStarted (const std::string& run)
{
    return Json_de{{"a", "started"}, {"run", run}};
}

/// P6-07: the {a:"release"} accept - the sector was released locally or
/// the request was fed into the takeover machinery (by_gcs orphan)
inline Json_de svOpReplyReleased (const std::string& run,
                                  const std::string& aid, const int index)
{
    return Json_de{{"a", "released"}, {"run", run},
                   {"aid", aid}, {"index", index}};
}

/// MP-0496: the {a:"rebind"} accept - the binding swap is applied (or was
/// already applied by an earlier copy of this rebind)
inline Json_de svOpReplyRebound (const std::string& run,
                                 const std::string& role,
                                 const std::string& from,
                                 const std::string& to)
{
    return Json_de{{"a", "rebound"}, {"run", run}, {"role", role},
                   {"from", from}, {"to", to}};
}

/**
 * P4F-05: `launch` is the additive launch block (grant/ready/reasons/...);
 * null keeps it absent for roles without a launch envelope.
 */
inline Json_de svOpReplyStatus (const std::string& run, const std::string& st,
                                const std::string& role, const std::string& hash,
                                const bool armed,
                                const Json_de& launch = Json_de(nullptr))
{
    Json_de j{{"a", "status"}, {"run", run}, {"st", st},
              {"role", role}, {"hash", hash}, {"armed", armed}};
    if (launch.is_object()) j["launch"] = launch;
    return j;
}

/**
 * P4F-05: the {a:"grant"} reply - on every grant state change and as the
 * answer to authorize/revoke_launch. `why`/`left_s`/`uses_left` are
 * emitted only when meaningful (<0 leaves the field absent).
 */
inline Json_de svOpReplyGrant (const std::string& run,
                               const std::string& grant_id,
                               const std::string& st,
                               const std::string& why = std::string(),
                               const int64_t left_s = -1,
                               const int uses_left = -1)
{
    Json_de j{{"a", "grant"}, {"run", run}, {"grant", grant_id},
              {"st", st}};
    if (!why.empty()) j["why"] = why;
    if (left_s >= 0)  j["left_s"] = left_s;
    if (uses_left >= 0) j["uses_left"] = uses_left;
    return j;
}

/**
 * MP-0492: `hash` on "amended"/"committed" is the MERGED package hash
 * (sha256 of the merged document the unit will fly) - the GCS echoes it
 * back in {a:"commit", run, hash}.
 */
inline Json_de svOpReplyAmended (const std::string& run, const std::string& hash)
{
    return Json_de{{"a", "amended"}, {"run", run}, {"hash", hash}};
}

inline Json_de svOpReplyCommitted (const std::string& run, const std::string& hash)
{
    return Json_de{{"a", "committed"}, {"run", run}, {"hash", hash}};
}

} // namespace mission_supervisor
} // namespace de

#endif // SV_OP_CONTROL_HPP_
