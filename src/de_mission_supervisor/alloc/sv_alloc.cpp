/**
 * @file sv_alloc.cpp
 * @brief TASK-P4B-05 — the per-aid allocation state machine; see
 *  sv_alloc.hpp for the lifecycle and the wire contract.
 */

#include <algorithm>

#include "sv_alloc.hpp"
#include "alloc_assign.hpp"
#include "../inst/de_inst.hpp"

using de::mission_supervisor::SvCommand;
using de::mission_supervisor::alloc::CSvAlloc;
using de::mission_supervisor::alloc::SvAllocPhase;
using de::mission_supervisor::alloc::SvAllocState;

namespace
{

constexpr uint64_t C_COORD_DELAY_MS      = 1000;   // vehicle coordinator: window + 1 s
constexpr uint64_t C_FALLBACK_DELAY_MS   = 6000;   // deterministic fallback: window + 6 s
constexpr uint64_t C_REPLACE_WINDOW_MS   = 3000;   // a higher-prec assign may replace
constexpr int      C_MAX_ACTIVATE_TRIES  = 30;     // ~30 s of activation retries
constexpr size_t   C_MAX_STATES          = 32;     // live allocation instances
constexpr size_t   C_MAX_ORPHAN_AIDS     = 32;     // aids seen before their begin
constexpr size_t   C_MAX_ORPHAN_ENV      = 128;    // buffered orphan envelopes
constexpr uint64_t C_DONE_TTL_MS         = 600000; // keep terminal states 10 min

/// wire name helpers — the bus never prefixes sys.* names
bool isAllocName (const std::string& n)
{
    return n == "sys.alloc.bid"     || n == "sys.alloc.assign" ||
           n == "sys.alloc.claim"   || n == "sys.alloc.release" ||
           n == "sys.alloc.progress";
}

std::string strField (const Json_de& j, const char* key)
{
    if (!j.is_object() || !j.contains(key)) return std::string();
    const Json_de& v = j[key];
    return v.is_string() ? v.get<std::string>() : std::string();
}

double numField (const Json_de& j, const char* key, const double fallback)
{
    if (!j.is_object() || !j.contains(key)) return fallback;
    const Json_de& v = j[key];
    return v.is_number() ? v.get<double>() : fallback;
}

bool boolField (const Json_de& j, const char* key, const bool fallback)
{
    if (!j.is_object() || !j.contains(key)) return fallback;
    const Json_de& v = j[key];
    return v.is_boolean() ? v.get<bool>() : fallback;
}

/// a polygon literal: [[lat,lng]…] with >= 3 numeric pairs
bool isPoly (const Json_de& v)
{
    if (!v.is_array() || v.size() < 3) return false;
    for (const Json_de& pt : v)
        if (!pt.is_array() || pt.size() < 2 ||
            !pt[0].is_number() || !pt[1].is_number()) return false;
    return true;
}

} // anonymous namespace


/* ================================================================== *
 *  entry points                                                       *
 * ================================================================== */

void CSvAlloc::onBegin (const std::string& aid,
                        const std::string& mission_id,
                        const Json_de& event,
                        const Json_de& alloc_spec,
                        const int cur_prio, const bool idle,
                        const uint64_t now_ms,
                        std::vector<SvCommand>& cmds,
                        const std::string& approved_kind)
{
    SvAllocState* st = find(aid);
    const bool created = (st == nullptr);
    if (created)
    {
        if (m_states.size() >= C_MAX_STATES)
        {
            // D7: a full table sheds terminal states first - a fresh
            // allocation must never lose to a DONE row kept for
            // diagnostics. A table full of live states still refuses.
            for (auto it = m_states.begin(); it != m_states.end();)
            {
                if (it->second.phase == SvAllocPhase::DONE)
                    it = m_states.erase(it);
                else ++it;
            }
        }
        if (m_states.size() >= C_MAX_STATES)
        {
            journalLine("ALLOC_ERR", "alloc begin dropped (state cap): " + aid);
            return;
        }
        st = &m_states[aid];
        st->aid         = aid;
        st->mission_id  = mission_id;
        st->event       = event;
        st->spec        = alloc_spec;
        // "<mission>|<envelope id|0>" - the same derivation svInstantiate
        // uses for the dynamic segment key so activation tracking and
        // withdraw compare like with like
        std::string eid = "0";
        if (event.is_object() && event.contains("id") && event["id"].is_string())
            eid = event["id"].get<std::string>();
        if (eid.empty()) eid = "0";     // svInstantiate maps "" -> "0"
        st->instance_key = mission_id + "|" + eid;
        st->begin_ms = now_ms;
    }
    // P4F-05: the approval kind the begin carried ("" on the plain
    // trigger path) - a re-begin carrying one updates the state
    if (!approved_kind.empty()) st->ak = approved_kind;
    if (st->own_bid) return;    // a re-emitted begin never bids twice

    if (m_hooks.flight_capable && !m_hooks.flight_capable())
    {
        journalLine("ALLOC_BID", "skipped " + st->aid + " " + mission_id +
                    " (static unit / no flight missions)");
        st->phase   = SvAllocPhase::DONE;
        st->outcome = "not_selected";
        return;
    }
    sendOwnBid(*st, cur_prio, idle);
    // envelopes that arrived before this begin replay in arrival order now
    if (created) mergeOrphans(*st, now_ms, cmds);
}


void CSvAlloc::onEnvelope (const std::string& name, const Json_de& p,
                           const uint64_t now_ms,
                           std::vector<SvCommand>& cmds)
{
    if (!isAllocName(name) || !p.is_object()) return;
    const std::string aid = strField(p, "aid");
    if (aid.empty()) return;

    SvAllocState* st = find(aid);
    if (st == nullptr)
    {
        // the ALLOC_BEGIN may still be in flight (the bus delivers the
        // bid/assign before our own trigger round-trip) — buffer it.
        if (m_orphans.size() >= C_MAX_ORPHAN_AIDS &&
            m_orphans.find(aid) == m_orphans.end())
        {
            m_orphans.erase(m_orphans.begin());
        }
        std::vector<Json_de>& envs = m_orphans[aid];
        if (envs.size() < C_MAX_ORPHAN_ENV)
            envs.push_back(Json_de{{"n", name}, {"p", p}});
        return;
    }

    if (name == "sys.alloc.bid")            onBid(st, p);
    else if (name == "sys.alloc.assign")    onAssign(*st, p, now_ms, cmds);
    else if (name == "sys.alloc.claim")     onClaim(*st, p, now_ms, cmds);
    else if (name == "sys.alloc.release")   onRelease(*st, p);
    // sys.alloc.progress is reserved (P4B-06); never consumed here
}


void CSvAlloc::onTick (const uint64_t now_ms, std::vector<SvCommand>& cmds)
{
    const std::string self = m_hooks.self_party ? m_hooks.self_party() : "";
    for (auto& kv : m_states)
    {
        SvAllocState& st = kv.second;
        if (st.phase == SvAllocPhase::DONE) continue;
        const uint64_t window = (uint64_t) bidWindowMs(st);

        // GL-0029: while the spec expects more bidders than we have seen,
        // both decision deadlines defer from `window` to `bid_cap_s`
        // (absolute from begin). A copy crossing two lossy legs needs
        // many resend rounds to converge; publishing over the partial
        // set under-allocates with no repair path. The instant the set
        // completes the deadline collapses back to window + delay, so a
        // complete bid set never waits longer than before.
        const int  expected = expectedBidders(st);
        const bool waiting  = expected > 0 &&
                              (int) st.bids.size() < expected;
        const uint64_t decision_ms =
            st.begin_ms + (waiting ? (uint64_t) bidCapMs(st) : window);

        // --- the vehicle coordinator: lowest party id among the bids it
        //     has seen publishes prec:1 at window + 1 s after the first bid
        if (waiting && now_ms >= st.begin_ms + window + C_COORD_DELAY_MS &&
            st.wait_logged_n != (int) st.bids.size())
        {
            st.wait_logged_n = (int) st.bids.size();
            journalLine("ALLOC_WAIT", st.aid + " bids " +
                        std::to_string(st.bids.size()) + "/" +
                        std::to_string(expected));
        }

        if (!st.assign_seen && !st.coord_published &&
            now_ms >= decision_ms + C_COORD_DELAY_MS)
        {
            st.coord_published = true;
            bool lowest = true;
            for (const auto& b : st.bids)
                if (b.first < self) { lowest = false; break; }
            if (lowest && !self.empty())
            {
                std::string err;
                Json_de body = runAssign(st, err);
                if (body.is_null())
                {
                    journalLine("ALLOC_ERR", "coordinator assign failed " +
                                st.aid + ": " + err);
                }
                else
                {
                    Json_de p = body;
                    p["aid"]   = st.aid;
                    p["prec"]  = 1;
                    p["coord"] = self;
                    if (m_hooks.publish) m_hooks.publish("sys.alloc.assign", p);
                    acceptAssign(st, p, now_ms, cmds);
                }
            }
        }

        // --- the deterministic fallback: no assign by window + 6 s → run
        //     the same assignment over the bids we have and proceed as if
        //     it had arrived (claims repair divergent bid sets). Under an
        //     incomplete expected bid set it waits for the cap too - a
        //     local fallback over a partial set would diverge the same
        //     way a premature coordinator publish does.
        if (!st.assign_seen && now_ms >= decision_ms + C_FALLBACK_DELAY_MS)
        {
            journalLine("ALLOC_FALLBACK", st.aid + " " + st.mission_id);
            std::string err;
            Json_de body = runAssign(st, err);
            if (body.is_null())
            {
                journalLine("ALLOC_ERR", "fallback assign failed " + st.aid +
                            ": " + err);
                st.phase   = SvAllocPhase::DONE;
                st.outcome = "error";
            }
            else
            {
                Json_de p = body;
                p["aid"]   = st.aid;
                p["prec"]  = 1;
                p["coord"] = "fallback";
                acceptAssign(st, p, now_ms, cmds);
            }
            continue;
        }

        // --- activation tracking: detect the start, retry a stalled
        //     activation (an older ACTIVATING mission can pend the switch)
        if (st.phase == SvAllocPhase::CLAIMED)
        {
            const std::string active =
                m_hooks.active_mission ? m_hooks.active_mission() : "";
            if (active == st.instance_key)
            {
                st.sector_started = true;
                st.phase = SvAllocPhase::ACTIVE;
            }
            else if (m_hooks.approval_pending &&
                     m_hooks.approval_pending(st.mission_id))
            {
                // a launch/activation approval is pending: the operator
                // window (approval_timeout_s) outlives the retry budget,
                // so wait without spending attempts
            }
            else if (st.activate_attempts < C_MAX_ACTIVATE_TRIES &&
                     now_ms >= st.last_activate_ms + 1000)
            {
                st.activate_attempts++;
                st.last_activate_ms = now_ms;
                if (m_hooks.activate)
                {
                    std::vector<SvCommand> ac =
                        m_hooks.activate(st.mission_id, st.event,
                                         st.alloc_ctx, st.ak);
                    cmds.insert(cmds.end(), ac.begin(), ac.end());
                }
            }
            else if (st.activate_attempts >= C_MAX_ACTIVATE_TRIES)
            {
                journalLine("ALLOC_ERR", "activation stalled " + st.aid +
                            " " + st.mission_id + " key=" + st.instance_key +
                            " active=" + active);
                // free the sector: a held claim nobody flies orphans it
                if (st.claimed)
                {
                    publishRelease(st, "stalled");
                    st.claimed = false;
                }
                st.phase   = SvAllocPhase::DONE;
                st.outcome = "stalled";
            }
        }
        else if (st.phase == SvAllocPhase::ACTIVE)
        {
            const std::string active =
                m_hooks.active_mission ? m_hooks.active_mission() : "";
            if (active != st.instance_key)
            {
                st.phase   = SvAllocPhase::DONE;
                st.outcome = "done";
            }
        }
    }
    pruneStates(now_ms);
}


void CSvAlloc::reset ()
{
    m_states.clear();
    m_orphans.clear();
}


/* ================================================================== *
 *  MP-0440 (D13): run-file persistence                                *
 * ================================================================== */

namespace
{

const char* svAllocPhaseName (const SvAllocPhase p)
{
    switch (p)
    {
        case SvAllocPhase::BIDDING: return "bidding";
        case SvAllocPhase::CLAIMED: return "claimed";
        case SvAllocPhase::ACTIVE:  return "active";
        case SvAllocPhase::DONE:    return "done";
    }
    return "?";
}

SvAllocPhase svAllocPhaseFromName (const std::string& n, bool& ok)
{
    ok = true;
    if (n == "bidding") return SvAllocPhase::BIDDING;
    if (n == "claimed") return SvAllocPhase::CLAIMED;
    if (n == "active")  return SvAllocPhase::ACTIVE;
    if (n == "done")    return SvAllocPhase::DONE;
    ok = false;
    return SvAllocPhase::BIDDING;
}

/// mono t -> age in ms for the file (0 stays 0; a future stamp clamps)
uint64_t svAgeMs (const uint64_t t, const uint64_t now_ms)
{
    return (t == 0 || t >= now_ms) ? 0 : now_ms - t;
}

/// file age -> mono t on this boot's clock (0 age -> now; down_ms is
/// the reboot downtime folded into every real stamp - DE-0195)
uint64_t svFromAgeMs (const uint64_t age, const uint64_t now_ms,
                      const uint64_t down_ms = 0)
{
    const uint64_t a = (age == 0) ? 0 : age + down_ms;
    return (a >= now_ms) ? 0 : now_ms - a;
}

uint64_t svJsonAge (const Json_de& j, const char* key)
{
    return (j.contains(key) && j[key].is_number())
         ? (uint64_t) j[key].get<int64_t>() : 0;
}

} // namespace


Json_de CSvAlloc::stateJson (const uint64_t now_ms) const
{
    Json_de arr = Json_de::array();
    for (const auto& kv : m_states)
    {
        const SvAllocState& s = kv.second;
        Json_de j = {
            {"aid",   s.aid},
            {"mis",   s.mission_id},
            {"key",   s.instance_key},
            {"ev",    s.event},
            {"spec",  s.spec},
            {"b_age", svAgeMs(s.begin_ms, now_ms)},
            {"own",   s.own_bid},
            {"bids",  s.bids},
            {"asg_on",   s.assign_seen},
            {"asg",      s.assign},
            {"asg_prec", s.assign_prec},
            {"acc_age",   svAgeMs(s.assign_accept_ms, now_ms)},
            {"first_age", svAgeMs(s.assign_first_ms, now_ms)},
            {"coord",  s.coord_published},
            {"wait_n", s.wait_logged_n},
            {"sec",   s.my_sector},
            {"clm",   s.claimed},
            {"sec_on", s.sector_started},
            {"ctx",   s.alloc_ctx},
            {"ak",    s.ak},
            {"ph",    svAllocPhaseName(s.phase)},
            {"out",   s.outcome},
            {"tries", s.activate_attempts},
            {"act_age", svAgeMs(s.last_activate_ms, now_ms)},
        };
        // std::map<int,Json> serializes as an array of pairs - write the
        // object form so the file keeps the {index: claim} shape
        Json_de claims = Json_de::object();
        for (const auto& kv : s.claims)
            claims[std::to_string(kv.first)] = kv.second;
        j["claims"] = claims;
        arr.push_back(j);
    }
    return arr;
}


void CSvAlloc::restoreState (const Json_de& saved, const uint64_t now_ms,
                             const uint64_t down_ms)
{
    m_states.clear();
    m_orphans.clear();
    if (!saved.is_array()) return;
    for (const Json_de& j : saved)
    {
        if (!j.is_object()) continue;
        const std::string aid = strField(j, "aid");
        if (aid.empty()) continue;
        SvAllocState s;
        s.aid          = aid;
        s.mission_id   = strField(j, "mis");
        s.instance_key = strField(j, "key");
        s.event        = j.contains("ev")   ? j["ev"]   : Json_de();
        s.spec         = j.contains("spec") ? j["spec"] : Json_de();
        s.begin_ms     = svFromAgeMs(svJsonAge(j, "b_age"), now_ms,
                                     down_ms);
        s.own_bid      = j.value("own", false);
        if (j.contains("bids") && j["bids"].is_object())
            for (auto it = j["bids"].begin(); it != j["bids"].end(); ++it)
                s.bids[it.key()] = it.value();
        s.assign_seen  = j.value("asg_on", false);
        s.assign       = j.contains("asg") ? j["asg"] : Json_de();
        s.assign_prec  = j.value("asg_prec", -1);
        s.assign_accept_ms =
            svFromAgeMs(svJsonAge(j, "acc_age"), now_ms, down_ms);
        s.assign_first_ms =
            svFromAgeMs(svJsonAge(j, "first_age"), now_ms, down_ms);
        s.coord_published = j.value("coord", false);
        s.wait_logged_n   = j.value("wait_n", -1);
        if (j.contains("claims") && j["claims"].is_object())
            for (auto it = j["claims"].begin(); it != j["claims"].end(); ++it)
            {
                try { s.claims[std::stoi(it.key())] = it.value(); }
                catch (...) { /* a bad index key is skipped */ }
            }
        s.my_sector      = j.value("sec", -1);
        s.claimed        = j.value("clm", false);
        s.sector_started = j.value("sec_on", false);
        s.alloc_ctx      = j.contains("ctx") ? j["ctx"] : Json_de();
        s.ak             = strField(j, "ak");
        bool ok = false;
        s.phase = svAllocPhaseFromName(strField(j, "ph"), ok);
        if (!ok) continue;              // an unknown phase is not a state
        s.outcome           = strField(j, "out");
        s.activate_attempts = j.value("tries", 0);
        s.last_activate_ms  =
            svFromAgeMs(svJsonAge(j, "act_age"), now_ms, down_ms);
        if (m_states.size() >= C_MAX_STATES) break;
        m_states[aid] = s;
    }
}


int CSvAlloc::activeLayer () const
{
    for (const auto& kv : m_states)
    {
        const SvAllocState& st = kv.second;
        if (st.phase != SvAllocPhase::ACTIVE ||
            !st.alloc_ctx.is_object() ||
            !st.alloc_ctx.contains("layer") ||
            !st.alloc_ctx["layer"].is_number()) continue;
        return (int) st.alloc_ctx["layer"].get<double>();
    }
    return -1;
}


/* ================================================================== *
 *  envelope handlers                                                  *
 * ================================================================== */

SvAllocState* CSvAlloc::find (const std::string& aid)
{
    auto it = m_states.find(aid);
    return it == m_states.end() ? nullptr : &it->second;
}


void CSvAlloc::onBid (SvAllocState* st, const Json_de& p)
{
    const std::string party = strField(p, "party");
    if (party.empty()) return;
    // first bid wins: a duplicate or late re-send never changes the bid
    // set a coordinator already assigned over (own bid is inserted first)
    if (st->bids.count(party) != 0) return;
    st->bids[party] = {
        {"party",    party},
        {"pos",      p.contains("pos") ? p["pos"] : Json_de(nullptr)},
        {"bat",      p.contains("bat") ? p["bat"] : Json_de(nullptr)},
        {"cur_prio", p.contains("cur_prio") ? p["cur_prio"] : Json_de(nullptr)},
        {"idle",     boolField(p, "idle", false)},
        // P4B-07: the layers the bidder's roster snapshot sees in use -
        // verbatim so the assignment excludes them (P4B-07 step 5)
        {"al_used",  (p.contains("al_used") && p["al_used"].is_array())
                   ? p["al_used"] : Json_de::array()},
    };
}


void CSvAlloc::onAssign (SvAllocState& st, const Json_de& p,
                         const uint64_t now_ms, std::vector<SvCommand>& cmds)
{
    if (!p.contains("sectors") || !p["sectors"].is_array()) return;
    const int prec = (int) numField(p, "prec", 0.0);

    if (!st.assign_seen)
    {
        acceptAssign(st, p, now_ms, cmds);
        return;
    }
    // acceptance rule: a higher-prec assign may replace the accepted one
    // within 3 s and only before the sector mission has started
    // equal prec (several vehicle coordinators over different bid sets):
    // every vehicle picks the same winner - the larger bid set, then the
    // lower bidset_hash - so the fleet converges inside the window
    const size_t new_n = p.contains("bidset") && p["bidset"].is_array()
                       ? p["bidset"].size() : 0;
    const size_t old_n = st.assign.contains("bidset") && st.assign["bidset"].is_array()
                       ? st.assign["bidset"].size() : 0;
    const std::string new_h = strField(p, "bidset_hash");
    const std::string old_h = strField(st.assign, "bidset_hash");
    const bool better =
        prec > st.assign_prec ||
        (prec == st.assign_prec &&
         (new_n > old_n || (new_n == old_n && new_h < old_h)));
    if (better &&
        now_ms <= st.assign_first_ms + C_REPLACE_WINDOW_MS &&
        !st.sector_started && st.phase != SvAllocPhase::DONE)
    {
        journalLine("ALLOC_REPLACED", st.aid + " prec " +
                    std::to_string(st.assign_prec) + " -> " +
                    std::to_string(prec));
        if (st.claimed)
        {
            publishRelease(st, "replaced");
            st.claimed   = false;
            st.my_sector = -1;
        }
        acceptAssign(st, p, now_ms, cmds);
    }
}


void CSvAlloc::onClaim (SvAllocState& st, const Json_de& p,
                        const uint64_t now_ms, std::vector<SvCommand>& cmds)
{
    if (!p.contains("index") || !p["index"].is_number()) return;
    const int index = (int) numField(p, "index", -1.0);
    const std::string party = strField(p, "party");
    if (index < 0 || party.empty()) return;
    // the lower party id keeps a contested index: a later claim from a
    // higher id (or a re-delivered one) must not overwrite it. A
    // "remaining" takeover claim always wins (settled by the takeover layer)
    const bool takeover = strField(p, "part") == "remaining";
    const auto held = st.claims.find(index);
    const bool keep_held = !takeover && held != st.claims.end() &&
        strField(held->second, "party") != party &&
        strField(held->second, "part") != "remaining" &&
        strField(held->second, "party") < party;
    if (!keep_held) st.claims[index] = p;

    // P4B-06: a part:"remaining" takeover claim is settled by the
    // takeover layer (SECTOR_TAKEN_OVER / CLAIM_LOST), not by the
    // P4B-05 conflict rule - recording it is enough here
    if (strField(p, "part") == "remaining") return;

    if (!st.claimed || st.phase == SvAllocPhase::DONE ||
        index != st.my_sector) return;
    const std::string self = m_hooks.self_party ? m_hooks.self_party() : "";
    if (party == self) return;

    // flat deterministic rule: the lower party id holds the sector
    if (party < self)
        loseClaim(st, party, now_ms, cmds);
    else
        journalLine("CLAIM", "conflict " + st.aid + " index " +
                    std::to_string(index) + " held vs " + party);
}


void CSvAlloc::onRelease (SvAllocState& st, const Json_de& p)
{
    if (!p.contains("index") || !p["index"].is_number()) return;
    const int index = (int) numField(p, "index", -1.0);
    const std::string party = strField(p, "party");
    auto it = st.claims.find(index);
    if (it != st.claims.end() && strField(it->second, "party") == party)
        st.claims.erase(it);
}


/* ================================================================== *
 *  assignment acceptance + claims                                     *
 * ================================================================== */

void CSvAlloc::acceptAssign (SvAllocState& st, const Json_de& p,
                             const uint64_t now_ms,
                             std::vector<SvCommand>& cmds)
{
    const std::string self = m_hooks.self_party ? m_hooks.self_party() : "";
    if (!st.assign_seen) st.assign_first_ms = now_ms;
    st.assign_seen      = true;
    st.assign           = p;
    st.assign_prec      = (int) numField(p, "prec", 0.0);
    st.assign_accept_ms = now_ms;
    journalLine("ALLOC_ASSIGN", st.aid + " prec " +
                std::to_string(st.assign_prec) + " coord " +
                strField(p, "coord") + " sectors " +
                std::to_string(p["sectors"].size()));
    // P4B-07: the assignment shrank to the free altitude layers
    if (p.contains("layer_limit") && p["layer_limit"].is_object())
        journalLine("ALLOC_LAYER_LIMIT", st.aid + " wanted " +
            std::to_string((int) numField(p["layer_limit"], "wanted", 0.0)) +
            " free " +
            std::to_string((int) numField(p["layer_limit"], "free", 0.0)));

    const Json_de* mine = nullptr;
    for (const Json_de& s : p["sectors"])
        if (strField(s, "party") == self) { mine = &s; break; }

    if (mine == nullptr)
    {
        st.phase   = SvAllocPhase::DONE;
        st.outcome = "not_selected";
        journalLine("ALLOC_NOT_SELECTED", st.aid + " " + st.mission_id);
        return;
    }

    const int index = (int) numField(*mine, "index", -1.0);
    // a prior claim on our sector from a lower party id already owns
    // it - and a 'remaining' takeover claim owns it outright (P4B-06)
    auto prior = st.claims.find(index);
    if (prior != st.claims.end() &&
        (strField(prior->second, "part") == "remaining" ||
         strField(prior->second, "party") < self))
    {
        loseClaim(st, strField(prior->second, "party"), now_ms, cmds);
        return;
    }

    st.my_sector = index;
    st.claimed   = true;
    st.phase     = SvAllocPhase::CLAIMED;
    st.claims[index] = {
        {"aid", st.aid}, {"index", index}, {"party", self},
        {"bidset_hash", p.contains("bidset_hash") ? p["bidset_hash"] : Json_de("")},
    };
    if (m_hooks.publish)
        m_hooks.publish("sys.alloc.claim", st.claims[index]);
    journalLine("CLAIM", st.aid + " index " + std::to_string(index) +
                " of " + std::to_string(p["sectors"].size()));

    st.alloc_ctx = {
        {"sector",    (*mine)["poly"]},
        {"index",     index},
        {"n",         (int) p["sectors"].size()},
        {"layer",     (int) numField(*mine, "layer", 0.0)},
        {"layer_alt", numField(*mine, "layer_alt", 0.0)},
    };
    st.activate_attempts = 1;
    st.last_activate_ms  = now_ms;
    if (m_hooks.activate)
    {
        std::vector<SvCommand> ac =
            m_hooks.activate(st.mission_id, st.event,
                             st.alloc_ctx, st.ak);
        cmds.insert(cmds.end(), ac.begin(), ac.end());
    }
}


void CSvAlloc::publishRelease (const SvAllocState& st,
                               const std::string& reason) const
{
    if (!m_hooks.publish) return;
    Json_de rel = {
        {"aid",    st.aid},
        {"index",  st.my_sector},
        {"party",  m_hooks.self_party ? m_hooks.self_party() : ""},
        {"reason", reason},
        {"done",   Json_de::array()},
    };
    // P4B-06: the takeover layer's conservative unfinished-work state
    if (m_hooks.sector_done)
    {
        const Json_de d = m_hooks.sector_done(st.aid, st.my_sector);
        if (d.is_object() && d.contains("done") && d["done"].is_array())
            rel["done"] = d["done"];
    }
    m_hooks.publish("sys.alloc.release", rel);
}


void CSvAlloc::loseClaim (SvAllocState& st, const std::string& winner,
                          const uint64_t now_ms,
                          std::vector<SvCommand>& cmds)
{
    (void) now_ms;
    journalLine("CLAIM_LOST", st.aid + " index " + std::to_string(st.my_sector) +
                " to " + winner);
    publishRelease(st, "claim_lost");
    st.claimed = false;
    if (m_hooks.active_mission && m_hooks.withdraw &&
        m_hooks.active_mission() == st.instance_key)
    {
        std::vector<SvCommand> wc = m_hooks.withdraw(st.instance_key);
        cmds.insert(cmds.end(), wc.begin(), wc.end());
    }
    st.phase   = SvAllocPhase::DONE;
    st.outcome = "lost";
}


bool CSvAlloc::releaseSector (const std::string& aid, const int index,
                              const uint64_t now_ms,
                              std::vector<SvCommand>& cmds)
{
    (void) now_ms;
    SvAllocState* st = find(aid);
    if (st == nullptr || !st->claimed || st->my_sector != index ||
        st->phase == SvAllocPhase::DONE)
        return false;           // not ours - the caller orphans instead
    journalLine("RELEASE", st->aid + " index " + std::to_string(index) +
                " by operator");
    publishRelease(*st, "operator");
    st->claimed = false;
    if (m_hooks.active_mission && m_hooks.withdraw &&
        m_hooks.active_mission() == st->instance_key)
    {
        std::vector<SvCommand> wc = m_hooks.withdraw(st->instance_key);
        cmds.insert(cmds.end(), wc.begin(), wc.end());
    }
    st->phase   = SvAllocPhase::DONE;
    // P6-07: "released" tells the takeover's endReason this sector was
    // already released - a second sys.alloc.release must never go out
    st->outcome = "released";
    return true;
}


/* ================================================================== *
 *  coordinator helpers                                                *
 * ================================================================== */

Json_de CSvAlloc::runAssign (SvAllocState& st, std::string& error_out)
{
    Json_de region, clip;
    evalRegion(st, region, clip, error_out);
    if (!error_out.empty()) return Json_de(nullptr);

    Json_de bids = Json_de::array();
    for (const auto& kv : st.bids) bids.push_back(kv.second);

    Json_de input = {
        {"bids",       bids},
        {"region",     region},
        {"split",      strField(st.spec, "split")},
        {"max_n",      numField(st.spec, "max_n", 0.0)},
        {"alt_layers", m_hooks.alt_layers ? m_hooks.alt_layers()
                                          : Json_de::object()},
        // P4B-07: the op roles' reserved layers come from the package,
        // the in-use ones ride each bid's al_used
        {"reserved",   m_hooks.reserved ? m_hooks.reserved()
                                        : Json_de::array()},
    };
    if (!clip.is_null()) input["clip"] = clip;

    const SvAllocResult r = svAllocAssign(input);
    if (!r.ok) { error_out = r.error; return Json_de(nullptr); }
    return r.assign;
}


void CSvAlloc::evalRegion (SvAllocState& st, Json_de& region_out,
                           Json_de& clip_out, std::string& error_out) const
{
    region_out = Json_de(nullptr);
    clip_out   = Json_de(nullptr);
    const Json_de ctx = m_hooks.inst_ctx ? m_hooks.inst_ctx(st.event)
                                         : Json_de::object();
    // DE-0003: a string spec is 'op.area'/a template expression; any
    // other value is constant geometry - an inline [[lat,lng],...]
    // polygon (>= 3 points) evaluated once, no context
    const auto evalPoly =
        [&ctx](const Json_de& src, const char* what, bool allow_null,
               Json_de& out, std::string& err) -> bool
    {
        if (src.is_string())
        {
            const expr::ExprResult r =
                inst::svInstEvalTemplateExpr(src.get<std::string>(), ctx);
            if (!r.ok) { err = "EXPR_ERR " + r.error; return false; }
            if (r.value.is_null() && allow_null)
            {
                out = Json_de(nullptr); return true;
            }
            if (!isPoly(r.value))
            {
                err = std::string("alloc: ") + what + " is not a polygon";
                return false;
            }
            out = r.value;
            return true;
        }
        if (!isPoly(src))
        {
            err = std::string("alloc: ") + what + " is not a polygon";
            return false;
        }
        out = src;
        return true;
    };

    const Json_de region_spec = st.spec.contains("region")
        ? st.spec["region"] : Json_de(nullptr);
    if (region_spec.is_null() ||
        (region_spec.is_string() && region_spec.get<std::string>().empty()))
    {
        error_out = "alloc: no region"; return;
    }
    if (!evalPoly(region_spec, "region", false, region_out, error_out))
        return;

    const Json_de clip_spec = st.spec.contains("clip")
        ? st.spec["clip"] : Json_de(nullptr);
    if (clip_spec.is_null() ||
        (clip_spec.is_string() && clip_spec.get<std::string>().empty()))
        return;
    if (!evalPoly(clip_spec, "clip", true, clip_out, error_out)) return;
}


void CSvAlloc::sendOwnBid (SvAllocState& st, const int cur_prio, const bool idle)
{
    Json_de self = Json_de::object();
    if (m_hooks.inst_ctx)
    {
        const Json_de ctx = m_hooks.inst_ctx(st.event);
        if (ctx.is_object() && ctx.contains("self")) self = ctx["self"];
    }
    const std::string party = strField(self, "party").empty()
        ? (m_hooks.self_party ? m_hooks.self_party() : "")
        : strField(self, "party");
    const Json_de al_used = m_hooks.al_used ? m_hooks.al_used()
                                          : Json_de::array();
    Json_de bid = {
        {"aid",      st.aid},
        {"party",    party},
        {"pos",      self.contains("pos") ? self["pos"] : Json_de(nullptr)},
        {"bat",      self.contains("bat") ? self["bat"] : Json_de(nullptr)},
        {"cur_prio", cur_prio},
        {"idle",     idle},
        // P4B-07: the layers our roster snapshot sees in use - every
        // coordinator runs the assignment over the same claim set
        {"al_used",  al_used},
        {"t",        m_hooks.now_fleet_ms ? m_hooks.now_fleet_ms() : 0},
    };
    st.bids[party] = {
        {"party",    party},
        {"pos",      bid["pos"]},
        {"bat",      bid["bat"]},
        {"cur_prio", cur_prio},
        {"idle",     idle},
        {"al_used",  al_used},
    };
    st.own_bid = true;
    if (m_hooks.publish) m_hooks.publish("sys.alloc.bid", bid);
    journalLine("ALLOC_BID", st.aid + " " + st.mission_id);
}


int CSvAlloc::bidWindowMs (const SvAllocState& st) const
{
    const double w = numField(st.spec, "bid_window_s", 5.0);
    return w > 0 ? (int) (w * 1000.0) : 5000;
}


int CSvAlloc::expectedBidders (const SvAllocState& st) const
{
    // GL-0029: how many bids the coordinator holds its publish for - 0
    // (absent) keeps the original fixed-window behaviour
    const double n = numField(st.spec, "expect_bidders", 0.0);
    return n > 0 ? (int) n : 0;
}


int CSvAlloc::bidCapMs (const SvAllocState& st) const
{
    // GL-0029: the bounded cap on waiting for missing bidders, absolute
    // from begin - default 2x window (or window + 10 s, whichever is
    // larger); never shorter than the window itself
    const double w = numField(st.spec, "bid_window_s", 5.0);
    const double window_s = w > 0 ? w : 5.0;
    double cap_s = numField(st.spec, "bid_cap_s", -1.0);
    if (cap_s <= 0) cap_s = std::max(2.0 * window_s, window_s + 10.0);
    return (int) (std::max(cap_s, window_s) * 1000.0);
}


void CSvAlloc::mergeOrphans (SvAllocState& st, const uint64_t now_ms,
                             std::vector<SvCommand>& cmds)
{
    auto it = m_orphans.find(st.aid);
    if (it == m_orphans.end()) return;
    const std::vector<Json_de> envs = it->second;
    m_orphans.erase(it);
    // replay in arrival order through the real handlers so a buffered
    // assign accepts, a buffered claim conflicts, a buffered release clears
    for (const Json_de& e : envs)
    {
        const std::string n = strField(e, "n");
        const Json_de&    p = e.contains("p") ? e["p"] : Json_de::object();
        if (n == "sys.alloc.bid")           onBid(&st, p);
        else if (n == "sys.alloc.assign")   onAssign(st, p, now_ms, cmds);
        else if (n == "sys.alloc.claim")    onClaim(st, p, now_ms, cmds);
        else if (n == "sys.alloc.release")  onRelease(st, p);
        if (st.phase == SvAllocPhase::DONE) break;
    }
}


void CSvAlloc::pruneStates (const uint64_t now_ms)
{
    if (m_states.size() <= C_MAX_STATES) return;
    // drop the oldest terminal states first
    for (auto it = m_states.begin();
         it != m_states.end() && m_states.size() > C_MAX_STATES;)
    {
        if (it->second.phase == SvAllocPhase::DONE &&
            now_ms >= it->second.begin_ms + C_DONE_TTL_MS)
            it = m_states.erase(it);
        else ++it;
    }
    while (m_states.size() > C_MAX_STATES)
    {
        auto oldest = m_states.begin();
        for (auto it = m_states.begin(); it != m_states.end(); ++it)
            if (it->second.begin_ms < oldest->second.begin_ms) oldest = it;
        m_states.erase(oldest);
    }
}


void CSvAlloc::journalLine (const std::string& kind, const std::string& text) const
{
    if (m_hooks.journal) m_hooks.journal(kind, text);
}
