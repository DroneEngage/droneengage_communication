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
 * Wire (unit -> GCS):
 *   {a:"ready", run, hash}   {a:"fail", run, why}   {a:"started", run}
 *   {a:"released", run, aid, index}                    (P6-07)
 *   {a:"rebound", run, role, from, to}                 (MP-0496)
 *   {a:"status", run, st, role, hash, armed}
 *   {a:"grant", run, grant:"<id>", st, why?, left_s?, uses_left?} (P4F-05)
 */

#include <algorithm>
#include <cstdint>
#include <map>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "launch/sv_launch_grant.hpp"        // SvLaunchGrantRecord (P4F-05)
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

} // namespace mission_supervisor
} // namespace de

#endif // SV_OP_CONTROL_HPP_
