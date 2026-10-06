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
 * Wire (unit -> GCS):
 *   {a:"ready", run, hash}   {a:"fail", run, why}   {a:"started", run}
 *   {a:"released", run, aid, index}                    (P6-07)
 *   {a:"status", run, st, role, hash, armed}
 */

#include <cstdint>
#include <map>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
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
// replies (unit -> GCS)
// ---------------------------------------------------------------------------

inline Json_de svOpReplyReady (const std::string& run, const std::string& hash)
{
    return Json_de{{"a", "ready"}, {"run", run}, {"hash", hash}};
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

inline Json_de svOpReplyStatus (const std::string& run, const std::string& st,
                                const std::string& role, const std::string& hash,
                                const bool armed)
{
    return Json_de{{"a", "status"}, {"run", run}, {"st", st},
                   {"role", role}, {"hash", hash}, {"armed", armed}};
}

} // namespace mission_supervisor
} // namespace de

#endif // SV_OP_CONTROL_HPP_
