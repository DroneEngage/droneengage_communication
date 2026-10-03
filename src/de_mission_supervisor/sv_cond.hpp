#ifndef SV_COND_H_
#define SV_COND_H_

/**
 * @file sv_cond.hpp
 * @brief TASK-P4A-10: the gate-condition evaluator (pure - no IO, no
 *  wall clock; the caller feeds monotonic ms and a fleet-clock snapshot).
 *
 * gate.hold rows and sensor gate steps carry "cond" - the normalized
 * condition the P4A-02 compiler writes:
 *   {all_of: [term, ...]}   every term true
 *   {any_of: [term, ...]}   at least one term true
 *   {time_at:   {after_start_s | at_ms}}  release at a time
 *   {arrive_at: {after_start_s | at_ms}}  release so the vehicle ARRIVES
 *        at the next positioned nav item at that time (the row's
 *        leg_m/leg_speed carry the timed leg)
 *
 * A term is an event name or {event, from?, n?, max_age_s?}:
 *   "x" / {event:"x"}              seen["x"] non-empty
 *   {event, from: role, n: k}      >= k distinct parties bound to `role`
 *                                  are in seen[event]
 *   {event, from: role, n:"all"}   every party bound to `role` is in
 *                                  seen[event]; parties the roster
 *                                  reports LOST are excluded unless the
 *                                  package handler peer_lost is
 *                                  "hold_gates" - at least 1 required
 *                                  party is always kept
 *
 * Time: after_start_s is relative to this unit's run start (local
 * monotonic - works while tq == 0); at_ms is absolute FLEET time and
 * stays UNARMED while tq == 0 (it arms later, mid-hold, once the clock
 * syncs). arrive_at computes T_release = T - leg_m/v - accel_s with
 * v = leg_speed else the vehicle default speed (6541 "spd"); when no
 * speed is known it falls back to time_at semantics (release at
 * T - accel_s) and the caller journals it.
 *
 * The sensor lane sets event_floor_ms = step_entered_ms (S8): plain
 * event terms then count only evidence received at/after the step
 * entry, while roster terms stay level-based.
 */

#include <algorithm>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include "sv_evidence.hpp"

namespace de
{
namespace mission_supervisor
{

/**
 * @brief the roster/binding view a {event, from, n} term consults.
 *  The supervisor implements it over CEvRoster + the P4A-09 deploy
 *  binding; the tests fake it. All calls happen under the caller's lock
 *  on the evaluating thread.
 */
class ISvGatePeers
{
    public:
        virtual ~ISvGatePeers() = default;
        /// every party bound to `role` (the deploy binding; the caller's
        /// fallback when no binding exists may be roster-known peers +
        /// self). Lost parties stay in the set - the caller filters.
        virtual std::vector<std::string> partiesOfRole (
            const std::string& role) const = 0;
        /// the roster reports this party LOST
        virtual bool lost (const std::string& party) const = 0;
        /// this unit's own party id (local events land in the store
        /// with src "self" - a roster term counts them as this party)
        virtual std::string selfParty () const { return ""; }
};


/// everything a condition evaluation needs beyond the row itself
struct SvCondCtx
{
    const CSvEvidence* evidence = nullptr;
    const ISvGatePeers* peers = nullptr;   // nullptr = no fleet view
    int     clock_quality = 0;             // fleet time quality (CLOCK.md T3, wire "tq")
    int64_t now_mono_ms = 0;
    int64_t now_fleet_ms = 0;              // meaningful only when clock_quality >= 1
    int64_t run_start_mono_ms = -1;        // this unit's run start (-1 none)
    std::string peer_lost_policy = "continue"; // handlers.peer_lost, raw value
    double  default_speed_mps = 0.0;       // 6541 "spd" (<= 0 = unknown)
    double  accel_s = 3.0;                 // sv_accel_s
    int64_t event_floor_ms = -1;           // sensor S8: event terms need
                                           // evidence rx at/after this (-1 off)
    std::string self_party_id;             // "self" facts map to this party
};


struct SvCondResult
{
    bool        released = false;
    std::string wait;                  // the "waiting for" text (status)
    bool        time_gate = false;     // a time_at/arrive_at form
    bool        unarmed = false;       // at_ms while tq == 0 (TIME_GATE_UNARMED)
    int64_t     release_mono_ms = -1;  // armed release time in local mono -
                                       // the 20 ms wake target
    bool        arrive = false;        // an arrive_at form
    bool        arrive_fallback = false; // no speed -> time_at semantics
    int64_t     arrive_target_ms = 0;  // T in its own base (mono or fleet)
    bool        arrive_fleet = false;  // T is fleet ms (else mono)
    int64_t     late_ms = 0;           // released && now - T_release
};


// ---------------------------------------------------------------- terms

namespace sv_cond_detail
{

/// one fresh-enough fact of `name` exists? A max_age_s bound degrades
/// exactly like CSvEvidence::isLatched(name, max_age_s, now) (sticky +
/// known-age entries only); a floor applies the S8 edge rule per entry.
inline bool eventSeen (const CSvEvidence& ev, const std::string& name,
                       const int64_t max_age_s, const SvCondCtx& ctx)
{
    if (ctx.event_floor_ms < 0)
        return ev.isLatched(name, max_age_s, ctx.now_mono_ms);
    for (const SvFact* f : ev.facts(name))
    {
        if (f->rx_mono_ms < ctx.event_floor_ms) continue;
        if (max_age_s <= 0) return true;
        if (!f->sticky || f->age_unknown) continue;
        if (f->age_at_rx_ms + (ctx.now_mono_ms - f->rx_mono_ms)
            <= max_age_s * 1000)
            return true;
    }
    return false;
}


/// does any entry of `name` fail only on freshness? (the "(stale)"
/// marker in the wait text)
inline bool eventStale (const CSvEvidence& ev, const std::string& name,
                        const int64_t max_age_s, const SvCondCtx& ctx)
{
    if (max_age_s <= 0) return false;
    if (!ev.hasFact(name)) return false;
    return !eventSeen(ev, name, max_age_s, ctx);
}


struct TermEval
{
    bool        ok = false;
    std::string wait;                  // fragment for the joined text
};

/// the parties bound to `role` that have (fresh-enough) evidence of
/// `name`, and the required set a "all" term demands
struct RosterTerm
{
    std::set<std::string> satisfied;   // bound parties with evidence
    std::vector<std::string> required; // "all": bound minus lost (+hold_gates)
};

inline RosterTerm rosterTerm (const CSvEvidence& ev,
                              const std::string& name,
                              const std::string& role,
                              const int64_t max_age_s,
                              const SvCondCtx& ctx)
{
    RosterTerm r;
    if (ctx.peers == nullptr) return r;
    const std::vector<std::string> bound = ctx.peers->partiesOfRole(role);
    const std::set<std::string> bound_set(bound.begin(), bound.end());

    // satisfied: bound parties carrying fresh-enough evidence of `name`
    // (level-based - no S8 floor; a lost peer's earlier report counts
    // for the n:k form)
    for (const SvFact* f : ev.facts(name))
    {
        if (max_age_s > 0)
        {
            if (!f->sticky || f->age_unknown) continue;
            if (f->age_at_rx_ms + (ctx.now_mono_ms - f->rx_mono_ms)
                > max_age_s * 1000)
                continue;
        }
        if (bound_set.count(f->source_party) != 0)
            r.satisfied.insert(f->source_party);
        else if (f->source_party == "self" && !ctx.self_party_id.empty() &&
                 bound_set.count(ctx.self_party_id) != 0)
            // a local emit counts as the unit's own bound party (own
            // emits count, src "self" - P4A-10 evidence table)
            r.satisfied.insert(ctx.self_party_id);
    }

    // required ("all"): every bound party except the ones the roster
    // reports LOST - kept only while peer_lost is "hold_gates". At
    // least 1 required party is always kept: an empty required set
    // falls back to the full bound set so the gate cannot release on
    // zero evidence.
    const bool keep_lost = (ctx.peer_lost_policy == "hold_gates");
    for (const std::string& p : bound)
        if (keep_lost || !ctx.peers->lost(p)) r.required.push_back(p);
    if (r.required.empty() && !bound.empty()) r.required = bound;
    return r;
}


inline std::string joinNames (const std::vector<std::string>& names,
                              const size_t cap = 3)
{
    std::string out;
    for (size_t i = 0; i < names.size() && i < cap; ++i)
    {
        if (i) out += ",";
        out += names[i];
    }
    if (names.size() > cap) out += ",+" + std::to_string(names.size() - cap);
    return out;
}


inline TermEval evalTerm (const Json_de& t, const SvCondCtx& ctx)
{
    TermEval r;
    std::string ev_name, role;
    int64_t max_age_s = -1;
    bool all = false;
    int  n = -1;

    if (t.is_string())
        ev_name = t.get<std::string>();
    else if (t.is_object() && t.contains("event") && t["event"].is_string())
    {
        ev_name = t["event"].get<std::string>();
        if (t.contains("from") && t["from"].is_string())
            role = t["from"].get<std::string>();
        if (t.contains("n"))
        {
            if (t["n"].is_string() && t["n"].get<std::string>() == "all")
                all = true;
            else if (t["n"].is_number_integer())
                n = t["n"].get<int>();
        }
        if (t.contains("max_age_s") && t["max_age_s"].is_number())
            max_age_s = t["max_age_s"].get<int64_t>();
    }
    else
    {
        r.wait = "?";               // malformed term never releases
        return r;
    }

    if (ctx.evidence == nullptr)
    {
        r.wait = ev_name;
        return r;
    }

    if (role.empty())
    {
        // plain event term: the Phase-2 latch (or the S8 edge rule)
        r.ok = eventSeen(*ctx.evidence, ev_name, max_age_s, ctx);
        r.wait = ev_name;
        if (!r.ok && eventStale(*ctx.evidence, ev_name, max_age_s, ctx))
            r.wait += " (stale)";
        return r;
    }

    // roster term: {event, from: role, n: k | "all"}
    const RosterTerm rt = rosterTerm(*ctx.evidence, ev_name, role,
                                     max_age_s, ctx);
    if (all)
    {
        // at least 1 required party is always kept - an empty bound
        // set can never satisfy the gate
        const int need = std::max<int>(1, (int) rt.required.size());
        int have = 0;
        std::vector<std::string> missing;
        for (const std::string& p : rt.required)
            if (rt.satisfied.count(p) != 0) ++have;
            else missing.push_back(p);
        r.ok = (have >= need);
        r.wait = ev_name + " from " + role + ": " + std::to_string(have) +
                 "/" + std::to_string(need);
        if (!missing.empty()) r.wait += " (missing " + joinNames(missing) + ")";
        return r;
    }

    if (n <= 0) n = 1;
    r.ok = ((int) rt.satisfied.size() >= n);
    r.wait = ev_name + " from " + role + ": " +
             std::to_string(rt.satisfied.size()) + "/" + std::to_string(n);
    if (!r.ok && ctx.peers != nullptr)
    {
        std::vector<std::string> missing;
        for (const std::string& p : ctx.peers->partiesOfRole(role))
            if (rt.satisfied.count(p) == 0) missing.push_back(p);
        if (!missing.empty())
            r.wait += " (missing " + joinNames(missing) + ")";
    }
    return r;
}


/// a {after_start_s | at_ms} time spec -> the release decision
inline void evalTimeSpec (const Json_de& spec, const SvCondCtx& ctx,
                          const bool arrive, const double leg_m,
                          const double leg_speed_mps, SvCondResult& r)
{
    r.time_gate = true;
    r.arrive    = arrive;

    if (!spec.is_object()) { r.wait = "?"; return; }

    int64_t T = 0;                  // in its own base (mono | fleet)
    if (spec.contains("at_ms") && spec["at_ms"].is_number())
    {
        // absolute fleet time: unarmed while the unit has no fleet time
        if (ctx.clock_quality < 1)
        {
            r.unarmed = true;
            r.wait = (arrive ? "arrive_at" : "time_at") +
                     std::string(" unarmed (tq=0)");
            return;
        }
        T = spec["at_ms"].get<int64_t>();
        r.arrive_fleet = true;
    }
    else if (spec.contains("after_start_s") && spec["after_start_s"].is_number())
    {
        if (ctx.run_start_mono_ms < 0)
        {
            r.unarmed = true;
            r.wait = "no run start";
            return;
        }
        T = ctx.run_start_mono_ms +
            (int64_t) (spec["after_start_s"].get<double>() * 1000.0);
    }
    else
    {
        r.wait = "?";               // neither form -> never releases
        return;
    }
    r.arrive_target_ms = T;

    // the release time: time_at releases AT T; arrive_at releases early
    // enough to fly leg_m at v with accel_s to accelerate
    int64_t release = T;
    if (arrive)
    {
        const double v = (leg_speed_mps > 0.0) ? leg_speed_mps
                                               : ctx.default_speed_mps;
        if (v <= 0.0 || leg_m < 0.0)
        {
            // no leg/no speed: time_at semantics at T - accel_s, the
            // caller journals the fallback
            r.arrive_fallback = true;
            release = T - (int64_t) (ctx.accel_s * 1000.0);
        }
        else
        {
            release = T - (int64_t) (leg_m / v * 1000.0) -
                      (int64_t) (ctx.accel_s * 1000.0);
        }
    }

    const int64_t now_base = r.arrive_fleet ? ctx.now_fleet_ms
                                            : ctx.now_mono_ms;
    if (now_base >= release)
    {
        r.released = true;
        r.late_ms = now_base - release;
        return;
    }
    // translate the deadline into local mono for the 20 ms wake timer
    // (fleet drift inside 1.5 s is negligible; the tick re-evaluates)
    r.release_mono_ms = ctx.now_mono_ms + (release - now_base);
    r.wait = (arrive ? "arrive_at" : "time_at") + std::string(" in ") +
             std::to_string((release - now_base + 999) / 1000) + " s";
}

} // namespace sv_cond_detail


/**
 * @brief evaluate a gate "cond" object. `leg_m`/`leg_speed_mps` are the
 *  row's arrive_at extras (-1/0 = absent). Pure: everything time-ish
 *  comes through ctx so a fake clock works in tests.
 */
inline SvCondResult svEvalCond (const Json_de& cond, const SvCondCtx& ctx,
                                const double leg_m = -1.0,
                                const double leg_speed_mps = -1.0)
{
    using namespace sv_cond_detail;
    SvCondResult r;
    if (!cond.is_object()) { r.wait = "?"; return r; }

    if (cond.contains("time_at"))
    {
        evalTimeSpec(cond["time_at"], ctx, false, leg_m, leg_speed_mps, r);
        return r;
    }
    if (cond.contains("arrive_at"))
    {
        evalTimeSpec(cond["arrive_at"], ctx, true, leg_m, leg_speed_mps, r);
        return r;
    }

    const bool all = cond.contains("all_of");
    const char* key = all ? "all_of"
                    : (cond.contains("any_of") ? "any_of" : nullptr);
    if (key == nullptr || !cond[key].is_array())
    {
        r.wait = "?";
        return r;
    }

    bool any_ok = false;
    std::vector<std::string> missing;
    for (const Json_de& t : cond[key])
    {
        const TermEval te = evalTerm(t, ctx);
        if (te.ok) any_ok = true;
        else missing.push_back(te.wait);
    }
    r.released = all ? missing.empty() : any_ok;
    if (!r.released)
    {
        // all_of lists what is still missing; any_of the alternatives
        const char* sep = all ? ", " : " | ";
        for (size_t i = 0; i < missing.size(); ++i)
        {
            if (i) r.wait += sep;
            r.wait += missing[i];
        }
    }
    return r;
}

} // namespace mission_supervisor
} // namespace de

#endif // SV_COND_H_
