/**
 * @file sv_takeover.cpp
 * @brief TASK-P4B-06 — CSvTakeover: sector progress emission, orphan
 *  detection, rank-timed takeover claims, and returning-owner stand-
 *  down. See sv_takeover.hpp for the wire contract and the split with
 *  CSvAlloc (alloc owns the assignment; this owns progress, orphans,
 *  and 'remaining' claims).
 */

#include <algorithm>
#include <cmath>

#include "sv_takeover.hpp"
#include "alloc_progress.hpp"

using de::mission_supervisor::CSvTakeover;
using de::mission_supervisor::SvTkoCommand;

namespace
{

constexpr uint64_t C_PROGRESS_MS = 10000;   // ≥10 s between sector progress emits

std::string strField (const Json_de& j, const char* key)
{
    if (!j.is_object() || !j.contains(key)) return std::string();
    const Json_de& v = j[key];
    return v.is_string() ? v.get<std::string>() : std::string();
}

int numField (const Json_de& j, const char* key, const int fallback)
{
    if (!j.is_object() || !j.contains(key)) return fallback;
    const Json_de& v = j[key];
    return v.is_number() ? (int) v.get<double>() : fallback;
}

bool hasLane (const Json_de& done, const int lane)
{
    if (!done.is_array()) return false;
    for (const Json_de& e : done)
        if (e.is_number() && (int) e.get<double>() == lane) return true;
    return false;
}

void pushLane (Json_de& done, const int lane)
{
    if (hasLane(done, lane)) return;
    done.push_back(lane);
    std::sort(done.begin(), done.end(),
              [] (const Json_de& a, const Json_de& b)
              { return a.get<double>() < b.get<double>(); });
}

std::string lower (std::string s)
{
    for (char& c : s)
        if (c >= 'A' && c <= 'Z') c = (char) (c - 'A' + 'a');
    return s;
}

} // anonymous namespace


std::string CSvTakeover::keyOf (const std::string& aid, const int index)
{
    return aid + "|" + std::to_string(index);
}


CSvTakeover::Sector* CSvTakeover::sector (const std::string& aid, const int index) noexcept
{
    const std::string k = keyOf(aid, index);
    auto it = m_sectors.find(k);
    if (it != m_sectors.end()) return &it->second;
    Sector s;
    s.aid = aid;
    s.index = index;
    return &m_sectors.emplace(k, std::move(s)).first->second;
}


const CSvTakeover::Sector* CSvTakeover::sector (const std::string& aid, const int index) const noexcept
{
    const auto it = m_sectors.find(keyOf(aid, index));
    return it == m_sectors.end() ? nullptr : &it->second;
}


CSvTakeover::Own* CSvTakeover::ownByKey (const std::string& instance_key) noexcept
{
    const auto it = m_own.find(instance_key);
    return it == m_own.end() ? nullptr : &it->second;
}


CSvTakeover::Own* CSvTakeover::ownOfSector (const std::string& aid, const int index) noexcept
{
    for (auto& kv : m_own)
        if (kv.second.aid == aid && kv.second.index == index &&
            !kv.second.ended)
            return &kv.second;
    return nullptr;
}


void CSvTakeover::journal (const std::string& kind, const std::string& msg) noexcept
{
    m_cmds.push_back({"journal", kind, Json_de(msg), Json_de(), ""});
}


void CSvTakeover::noteProgress (const Json_de& p, const std::string& src,
                                const uint64_t now_ms) noexcept
{
    alloc::svAllocProgressMerge(m_progress, p);
    // a completed sector resolves its orphan outright — nothing left
    const std::string aid = strField(p, "aid");
    if (!aid.empty() && p.contains("index") && p.value("complete", false))
    {
        Sector* sec = sector(aid, numField(p, "index", -1));
        if (sec != nullptr && sec->orphan && !sec->resolved)
            resolveOrphan(*sec, "complete");
    }
    // P4B-12: the report is trusted as the sender's own only when the
    // server-stamped src matches the payload's party (TRANSPORT L2)
    if (!aid.empty() && p.contains("index") && src == strField(p, "party"))
        checkMoot(aid, numField(p, "index", -1), src,
                  p.value("done", Json_de::array()), now_ms);
}


void CSvTakeover::noteClaim (const Json_de& p, const std::string& src) noexcept
{
    (void) src;
    const std::string aid = strField(p, "aid");
    if (aid.empty() || !p.contains("index") || !p["index"].is_number()) return;
    const int index = (int) p["index"].get<double>();
    const std::string party = strField(p, "party");
    if (party.empty()) return;

    Sector& sec = *sector(aid, index);
    // P4B-12: remember every claimant before the precedence check - a
    // later moot report is trusted from sector claimants only
    sec.claimants.insert(party);
    if (alloc::svAllocClaimWins(p, &sec.claim))
    {
        sec.claim = p;
        sec.owner = party;
    }

    const bool takeover = strField(p, "part") == "remaining";
    if (!takeover) return;

    const std::string self = m_hooks.self_party ? m_hooks.self_party() : std::string();
    if (party == self)
    {
        sec.we_claimed = true;
        return;
    }

    // a foreign takeover claim resolves a still-open orphan and, when
    // it wins over ours, stands our own sector mission down
    if (sec.orphan && !sec.resolved)
        resolveOrphan(sec, "adopted by " + party);
    checkOwnClaim(sec, 0);
}


void CSvTakeover::noteRelease (const Json_de& p, const std::string& src,
                               const bool by_gcs, const uint64_t now_ms) noexcept
{
    (void) src;
    const std::string aid = strField(p, "aid");
    if (aid.empty() || !p.contains("index") || !p["index"].is_number()) return;
    const int index = (int) p["index"].get<double>();

    const std::string self = m_hooks.self_party ? m_hooks.self_party() : std::string();
    if (strField(p, "party") == self) return;   // our own release — no self-orphan

    // P4B-12: the release's done list is evidence even when the release
    // itself is not accepted - it may moot our takeover (never the GCS
    // path: the operator asked for this explicitly)
    if (!by_gcs && src == strField(p, "party"))
        checkMoot(aid, index, src, p.value("done", Json_de::array()), now_ms);

    Sector& sec = *sector(aid, index);
    if (!alloc::svAllocReleaseAccept(p, sec.owner, by_gcs)) return;
    // the sector isn't free when another party's claim stands — a
    // claim-conflict loser releases under a live winner and the orphan
    // path must not re-distribute the winner's sector
    if (sec.claim.is_object() && !strField(sec.claim, "party").empty() &&
        strField(sec.claim, "party") != strField(p, "party"))
        return;

    // the release's done list is the owner's conservative last word —
    // union it into the progress record so the orphan inherits it
    Json_de* rec = nullptr;
    if (m_progress.is_object() && m_progress.contains(aid) &&
        m_progress[aid].is_object())
    {
        Json_de& by_index = m_progress[aid];
        const std::string k = std::to_string(index);
        if (by_index.contains(k) && by_index[k].is_object()) rec = &by_index[k];
    }
    if (rec != nullptr && p.contains("done"))
        alloc::svAllocDoneUnion((*rec)["done"], p["done"]);

    const Json_de done = rec != nullptr ? rec->value("done", Json_de::array())
                                        : Json_de::array();
    if (remainingCount(aid, index, done) == 0) return;   // nothing left

    if (!sec.orphan || sec.resolved)
    {
        sec.orphan = true;
        sec.resolved = false;
        sec.we_claimed = false;
        sec.orphan_ms = now_ms;
        sec.reason = strField(p, "reason");
        if (sec.reason.empty()) sec.reason = "release";
        journal("RELEASE", aid + ":" + std::to_string(index) + " by " +
                           strField(p, "party") + " (" + sec.reason + ")");
    }
}


void CSvTakeover::onPeerLost (const std::string& party, const uint64_t now_ms) noexcept
{
    // P4B-10: while our own link is down every peer goes LOST - that is
    // our isolation, not theirs
    if (m_hooks.self_online && !m_hooks.self_online()) return;
    // LOST only — the roster's STALE parties keep their claims
    for (auto& kv : m_sectors)
    {
        Sector& sec = kv.second;
        if (sec.owner != party) continue;
        if (sec.orphan && !sec.resolved) continue;
        if (ownOfSector(sec.aid, sec.index) != nullptr) continue;
        const Json_de* rec = alloc::svAllocProgressGet(m_progress, sec.aid, sec.index);
        if (rec != nullptr && rec->value("complete", false)) continue;
        const Json_de done = rec != nullptr ? rec->value("done", Json_de::array())
                                            : Json_de::array();
        if (remainingCount(sec.aid, sec.index, done) == 0) continue;
        sec.orphan = true;
        sec.resolved = false;
        sec.we_claimed = false;
        sec.orphan_ms = now_ms;
        sec.reason = "lost";
        journal("ORPHAN", sec.aid + ":" + std::to_string(sec.index) +
                          " owner " + party + " lost, done " +
                          std::to_string((int) done.size()));
    }
}


void CSvTakeover::onPartyReplaced (const std::string& party,
                                   const uint64_t now_ms) noexcept
{
    // MP-0496: a 1094 rebind swapped `party` out of the binding - every
    // sector it owned orphans at once, reason "replaced". Same guards
    // as onPeerLost: while our own link is down that is our isolation,
    // not a replacement; a sector we are flying keeps flying.
    const std::string self = m_hooks.self_party ? m_hooks.self_party()
                                                : std::string();
    if (party.empty() || party == self) return;
    if (m_hooks.self_online && !m_hooks.self_online()) return;
    for (auto& kv : m_sectors)
    {
        Sector& sec = kv.second;
        if (sec.owner != party) continue;
        if (sec.orphan && !sec.resolved) continue;
        if (ownOfSector(sec.aid, sec.index) != nullptr) continue;
        const Json_de* rec = alloc::svAllocProgressGet(m_progress, sec.aid, sec.index);
        if (rec != nullptr && rec->value("complete", false)) continue;
        const Json_de done = rec != nullptr ? rec->value("done", Json_de::array())
                                            : Json_de::array();
        if (remainingCount(sec.aid, sec.index, done) == 0) continue;
        sec.orphan = true;
        sec.resolved = false;
        sec.we_claimed = false;
        sec.orphan_ms = now_ms;
        sec.reason = "replaced";
        journal("ORPHAN", sec.aid + ":" + std::to_string(sec.index) +
                          " owner " + party + " replaced, done " +
                          std::to_string((int) done.size()));
    }
}


void CSvTakeover::onSelfOnline (const uint64_t now_ms) noexcept
{
    // P4B-12: our link just came back - one forced progress digest per
    // own row (ended rows included, their complete preserved). The
    // 10 s window does not apply here, and an active row's throttle
    // state is deliberately untouched.
    if (!m_hooks.publish) return;
    for (auto& kv : m_own)
    {
        Own& o = kv.second;
        Json_de payload = progressPayload(o, now_ms, o.emitted_final);
        const int n = (int) payload.value("done", Json_de::array()).size();
        const int total = numField(payload, "total", 0);
        m_cmds.push_back({"publish", "sys.alloc.progress",
                          std::move(payload), Json_de(), ""});
        journal("PROGRESS_DIGEST", o.aid + ":" + std::to_string(o.index) +
                " done " + std::to_string(n) + "/" + std::to_string(total));
    }
}


void CSvTakeover::checkMoot (const std::string& aid, const int index,
                             const std::string& party,
                             const Json_de& extra_done,
                             const uint64_t now_ms) noexcept
{
    const std::string self = m_hooks.self_party ? m_hooks.self_party() : std::string();
    if (party.empty() || party == self) return;
    Sector* sec = sector(aid, index);
    if (sec == nullptr || sec->claimants.count(party) == 0) return;

    // do we hold the sector by takeover - activated, or claimed and
    // still waiting for the mission slot?
    Own* o = ownOfSector(aid, index);
    const bool activated = (o != nullptr && o->takeover && !o->ended);
    const bool claimed = !activated && sec->we_claimed && !sec->activated;
    if (!activated && !claimed) return;

    Json_de merged = Json_de::array();
    const Json_de* rec = alloc::svAllocProgressGet(m_progress, aid, index);
    if (rec != nullptr)
        alloc::svAllocDoneUnion(merged, rec->value("done", Json_de::array()));
    alloc::svAllocDoneUnion(merged, extra_done);

    // our segment: for an activated takeover the lanes minus what we
    // inherited; for a bare claim the lanes not done at claim time
    const Json_de& exclude = activated ? o->inherited_done : sec->claim_done;
    Json_de segment = Json_de::array();
    if (m_hooks.sector_lanes)
    {
        const Json_de lanes = m_hooks.sector_lanes(aid, index);
        if (lanes.is_array())
            for (const Json_de& l : lanes)
            {
                const int id = numField(l, "id", -1);
                if (id >= 0 && !hasLane(exclude, id)) segment.push_back(id);
            }
    }
    const Json_de own_done = activated ? o->own_done : Json_de::array();
    if (!alloc::svAllocTakeoverMoot(segment, own_done, merged)) return;

    Json_de covered = own_done;
    alloc::svAllocDoneUnion(covered, merged);
    const int total = rec != nullptr ? numField(*rec, "total", -1)
                    : (m_hooks.sector_lanes
                            ? (int) m_hooks.sector_lanes(aid, index).size() : -1);
    journal("TAKEOVER_MOOT", aid + ":" + std::to_string(index) + " by " +
            party + " done " + std::to_string((int) covered.size()) +
            "/" + std::to_string(total));

    if (!activated)
    {
        // claimed but never instantiated - just drop it
        sec->resolved = true;
        return;
    }
    // the full coverage rides our final emit: union the report into
    // the inherited set, then a forced complete progress. The mission
    // ends through its end_state; no release - the sector is claimed.
    alloc::svAllocDoneUnion(o->inherited_done, merged);
    m_cmds.push_back({"withdraw", "takeover moot", Json_de(), Json_de(),
                      o->instance_key});
    emitProgress(*o, now_ms, true);
    o->emitted_final = true;
    o->ended = true;
    // ownership reverts to the reporting claimant: their coverage is
    // the last word, and a later LOST must be able to re-orphan what
    // is left. Our stale 'remaining' claim record clears with it
    sec->owner = party;
    sec->claim = {{"party", party}, {"part", "origin"},
                  {"t", (int64_t) now_ms}};
    sec->we_claimed = false;
    sec->activated = false;
}


void CSvTakeover::onPeerBack (const std::string& party, const uint64_t now_ms) noexcept
{
    // P4B-10: an owner that is back before anyone claimed its sector was
    // never really gone - typically WE were the partitioned side and saw
    // every peer LOST. Clearing the orphan keeps a returning unit from
    // out-ranking a live owner's plain claim with a 'remaining' one.
    for (auto& kv : m_sectors)
    {
        Sector& sec = kv.second;
        if (sec.owner != party || !sec.orphan || sec.resolved) continue;
        if (sec.reason != "lost" || sec.we_claimed) continue;
        if (strField(sec.claim, "part") == "remaining") continue;
        sec.orphan = false;
        journal("ORPHAN", sec.aid + ":" + std::to_string(sec.index) +
                          " owner " + party + " back - cleared");
    }
    // a peer returning may re-broadcast claims we missed — the own-
    // sector check is cheap and covers our own link coming back too
    for (auto& kv : m_sectors) checkOwnClaim(kv.second, now_ms);
}


void CSvTakeover::onSelfReturn (const Json_de& saved, const uint64_t now_ms) noexcept
{
    restoreState(saved);
    for (auto& kv : m_sectors) checkOwnClaim(kv.second, now_ms);
}


void CSvTakeover::onReached (const int seq, const uint64_t now_ms) noexcept
{
    if (!m_hooks.posture || !m_hooks.row_step) return;
    syncOwn(now_ms);            // a reached may beat the first tick
    const Json_de post = m_hooks.posture();
    const std::string active = strField(post, "active");
    if (active.empty()) return;
    Own* o = ownByKey(active);
    if (o == nullptr || o->ended) return;

    const std::string step = m_hooks.row_step(seq);
    if (step.rfind("gen:", 0) != 0) return;
    const std::string tag = step.substr(4);
    const int lane = alloc::svAllocLaneIdFromTag(tag);
    const char end = alloc::svAllocLaneEnd(tag);
    if (lane < 0 || end == '\0') return;

    // a lane counts done only after its SECOND endpoint, order-free
    int& mask = o->ends_seen[lane];
    mask |= (end == 'a' ? 1 : 2);
    // SG-05: a generated lane step names its allocation (<aid>:<index>)
    // so the run graph maps gen:* rows back to the alloc that made them
    journal("GEN_STEP", o->aid + ":" + std::to_string(o->index) + " " + step);
    if (mask != 3 || hasLane(o->own_done, lane)) return;
    pushLane(o->own_done, lane);
    o->emit_dirty = true;
    emitProgress(*o, now_ms, false);
}


void CSvTakeover::onTick (const uint64_t now_ms) noexcept
{
    if (!m_hooks.posture) return;
    const Json_de post = m_hooks.posture();
    const std::string self = m_hooks.self_party ? m_hooks.self_party() : std::string();

    syncOwn(now_ms);

    // --- our own sectors: end classification + progress flush --------
    for (auto& kv : m_own)
    {
        Own& o = kv.second;
        if (o.ended) continue;
        const std::string end = endReason(o, post);
        if (end == "skip") { o.ended = true; continue; }
        if (end == "done")
        {
            emitProgress(o, now_ms, true);      // complete:true, forced
            o.emitted_final = true;
            o.ended = true;
            continue;
        }
        if (!end.empty())
        {
            emitRelease(o, end);
            o.ended = true;
            continue;
        }
        if (o.emit_dirty && (o.last_emit_ms == 0 ||
                             now_ms - o.last_emit_ms >= C_PROGRESS_MS))
            emitProgress(o, now_ms, false);
    }

    // P4A-11: after OP_END nobody takes over - the unit is on its op-end
    // policy (rtl/land/hold), and a claim it never flies would stand the
    // rest of the fleet down
    if (post.value("op_ended", false)) return;

    // --- open orphans: timer + claim, then adopt when the slot frees -
    // one adoption per sweep: the posture snapshot predates the first
    // activate command, and a candidate never flies two sectors at once
    bool adopted = false;
    for (auto& kv : m_sectors)
    {
        Sector& sec = kv.second;
        if (!sec.orphan || sec.resolved) continue;
        if (ownOfSector(sec.aid, sec.index) != nullptr) { sec.resolved = true; continue; }

        // a foreign 'remaining' claim may already hold the record
        if (strField(sec.claim, "part") == "remaining")
        {
            if (strField(sec.claim, "party") != self)
                resolveOrphan(sec, "adopted by " + strField(sec.claim, "party"));
            else
                sec.we_claimed = true;
        }
        if (sec.resolved) continue;

        if (!sec.we_claimed)
        {
            // an isolated vehicle never claims - its orphan view may be
            // its own partition; onPeerBack clears it when the owner shows
            if (m_hooks.self_online && !m_hooks.self_online()) continue;
            const std::vector<std::string> order = rankOrphan(sec);
            if (sec.self_rank <= 0) continue;   // busy, wrong role, or failing precheck
            const int64_t delay = alloc::svAllocTakeoverDelayMs(sec.self_rank);
            if (delay < 0 || now_ms < sec.orphan_ms + (uint64_t) delay) continue;
            claimOrphan(sec, now_ms);
        }
        if (!adopted && sec.we_claimed && !sec.activated &&
            strField(post, "mission") == "NONE" &&
            strField(post, "engine") == "RUNNING")
        {
            adoptOrphan(sec, now_ms);
            adopted = true;
        }
    }
}


std::vector<SvTkoCommand> CSvTakeover::takeCommands () noexcept
{
    std::vector<SvTkoCommand> out;
    out.swap(m_cmds);
    return out;
}


Json_de CSvTakeover::sectorDone (const std::string& aid, const int index) const noexcept
{
    const Json_de* rec = alloc::svAllocProgressGet(m_progress, aid, index);
    Json_de out = rec != nullptr ? *rec : Json_de(nullptr);
    // our own lanes may not have been emitted yet (the 10 s window) —
    // the done answer always carries them
    for (const auto& kv : m_own)
    {
        const Own& o = kv.second;
        if (o.aid != aid || o.index != index) continue;
        if (!out.is_object()) out = Json_de::object();
        Json_de done = out.value("done", Json_de::array());
        alloc::svAllocDoneUnion(done, o.inherited_done);
        alloc::svAllocDoneUnion(done, o.own_done);
        out["done"] = std::move(done);
    }
    return out;
}


bool CSvTakeover::orphanPending (const std::string& aid, const int index) const noexcept
{
    const Sector* sec = sector(aid, index);
    return sec != nullptr && sec->orphan && !sec->resolved;
}


std::string CSvTakeover::ownInstanceKey () const noexcept
{
    for (const auto& kv : m_own)
        if (!kv.second.ended) return kv.first;
    return std::string();
}


void CSvTakeover::reset () noexcept
{
    m_progress = Json_de::object();
    m_sectors.clear();
    m_own.clear();
    m_cmds.clear();
}


Json_de CSvTakeover::stateJson () const
{
    Json_de own = Json_de(nullptr);
    for (const auto& kv : m_own)
    {
        const Own& o = kv.second;
        if (o.ended) continue;
        own = {
            {"aid",            o.aid},
            {"index",          o.index},
            {"instance_key",   o.instance_key},
            {"takeover",       o.takeover},
            {"inherited_done", o.inherited_done},
            {"own_done",       o.own_done},
        };
        break;                                  // one sector at a time
    }
    return {{"own", std::move(own)}, {"progress", m_progress}};
}


void CSvTakeover::restoreState (const Json_de& saved) noexcept
{
    if (!saved.is_object()) return;
    if (saved.contains("progress") && saved["progress"].is_object())
        m_progress = saved["progress"];
    const Json_de& o = saved.value("own", Json_de());
    if (!o.is_object()) return;
    const std::string ikey = strField(o, "instance_key");
    const std::string aid = strField(o, "aid");
    if (ikey.empty() || aid.empty()) return;
    Own w;
    w.aid = aid;
    w.index = numField(o, "index", -1);
    w.instance_key = ikey;
    w.takeover = o.value("takeover", false);
    w.inherited_done = o.value("inherited_done", Json_de::array());
    w.own_done = o.value("own_done", Json_de::array());
    // ends_seen deliberately stays empty: a lane whose first end flew
    // pre-restart counts as not done — the conservative direction
    m_own[ikey] = std::move(w);
}


// ======================= internals =======================

void CSvTakeover::syncOwn (const uint64_t now_ms) noexcept
{
    (void) now_ms;
    if (!m_hooks.alloc_states) return;
    for (const auto& kv : m_hooks.alloc_states())
    {
        const alloc::SvAllocState& st = kv.second;
        if (!st.claimed || st.my_sector < 0) continue;
        if (st.phase == alloc::SvAllocPhase::DONE) continue;
        const std::string ikey = st.instance_key;
        if (ikey.empty() || m_own.count(ikey) != 0) continue;
        Own o;
        o.aid = st.aid;
        o.index = st.my_sector;
        o.instance_key = ikey;
        o.takeover = false;
        m_own[ikey] = std::move(o);
    }
}


std::vector<std::string> CSvTakeover::rankOrphan (Sector& sec) const noexcept
{
    const std::string self = m_hooks.self_party ? m_hooks.self_party() : std::string();
    const Json_de post = m_hooks.posture ? m_hooks.posture() : Json_de();
    const Json_de templ = m_hooks.template_info ? m_hooks.template_info(sec.aid) : Json_de();
    const std::string role = strField(templ, "role");

    const Json_de* rec = alloc::svAllocProgressGet(m_progress, sec.aid, sec.index);
    const Json_de done = rec != nullptr ? rec->value("done", Json_de::array())
                                        : Json_de::array();

    // the first remaining lane's ends — the distance target
    Json_de first = Json_de(nullptr);
    if (m_hooks.sector_lanes)
    {
        const Json_de lanes = m_hooks.sector_lanes(sec.aid, sec.index);
        if (lanes.is_array())
            for (const Json_de& l : lanes)
                if (!hasLane(done, numField(l, "id", -1)))
                {
                    first = {{"a", l.value("a", Json_de())},
                             {"b", l.value("b", Json_de())}};
                    break;
                }
    }

    const bool self_idle = strField(post, "mission") == "NONE" &&
                           strField(post, "engine") == "RUNNING";
    const bool role_ok = role.empty() || strField(post, "role") == role;
    const bool self_pass =
        (!m_hooks.flight_capable || m_hooks.flight_capable()) &&
        (!templ.contains("precheck") || templ["precheck"].is_null() ||
         !m_hooks.expr_check || m_hooks.expr_check(templ["precheck"]));

    Json_de cands = Json_de::array();
    cands.push_back({
        {"party", self},
        {"pos",   post.value("pos", Json_de())},
        {"idle",  self_idle},
        {"pass",  role_ok && self_pass},
    });
    if (m_hooks.fleet)
    {
        const Json_de peers = m_hooks.fleet();
        if (peers.is_array())
            for (const Json_de& v : peers)
            {
                const std::string party = strField(v, "party");
                if (party.empty() || party == self) continue;
                if (v.value("lost", false) || v.value("stc", false)) continue;
                const std::string act = strField(v, "act");
                const bool idle = act == "IDLE" || act == "ENDHOLD";
                const bool peer_role = role.empty() || strField(v, "role") == role;
                // a peer's precheck runs on its own machine — we rank
                // it as passing and let it self-exclude
                cands.push_back({
                    {"party", party},
                    {"pos",   v.value("pos", Json_de())},
                    {"idle",  idle},
                    {"pass",  peer_role},
                });
            }
    }

    const std::vector<std::string> order = alloc::svAllocRankCandidates(cands, first);
    sec.self_rank = 0;
    for (size_t i = 0; i < order.size(); ++i)
        if (order[i] == self)
        {
            sec.self_rank = (int) i + 1;
            break;
        }
    return order;
}


int CSvTakeover::remainingCount (const std::string& aid, const int index,
                                 const Json_de& done) const noexcept
{
    if (!m_hooks.sector_lanes) return -1;
    const Json_de lanes = m_hooks.sector_lanes(aid, index);
    if (!lanes.is_array()) return -1;
    int remaining = 0;
    for (const Json_de& l : lanes)
        if (!hasLane(done, numField(l, "id", -1))) ++remaining;
    return remaining;
}


Json_de CSvTakeover::progressPayload (Own& o, const uint64_t now_ms,
                                      const bool complete) noexcept
{
    Json_de done = o.inherited_done;
    alloc::svAllocDoneUnion(done, o.own_done);

    int total = -1;
    if (o.lane_count < 0 && m_hooks.lane_count)
        o.lane_count = m_hooks.lane_count(o.instance_key);
    if (o.takeover)
    {
        // the takeover segment only covers the remaining lanes — the
        // sector total rides the inherited record (or the lane table)
        const Json_de* rec = alloc::svAllocProgressGet(m_progress, o.aid, o.index);
        if (rec != nullptr) total = numField(*rec, "total", -1);
        if (total < 0 && m_hooks.sector_lanes)
        {
            const Json_de lanes = m_hooks.sector_lanes(o.aid, o.index);
            if (lanes.is_array()) total = (int) lanes.size();
        }
    }
    if (total < 0)
        total = o.lane_count >= 0
              ? o.lane_count + (int) o.inherited_done.size()
              : (int) done.size();

    Json_de payload = {
        {"aid",   o.aid},
        {"index", o.index},
        {"party", m_hooks.self_party ? m_hooks.self_party() : ""},
        {"done",  done},
        {"total", total},
        {"t",     (int64_t) now_ms},
    };
    if (complete) payload["complete"] = true;
    return payload;
}


void CSvTakeover::emitProgress (Own& o, const uint64_t now_ms,
                                const bool final_emit) noexcept
{
    if (!m_hooks.publish) return;
    if (!final_emit && o.last_emit_ms != 0 &&
        now_ms - o.last_emit_ms < C_PROGRESS_MS)
        return;                                     // inside the 10 s window

    Json_de payload = progressPayload(o, now_ms, final_emit);
    const int n = (int) payload["done"].size();
    const int total = numField(payload, "total", 0);
    m_cmds.push_back({"publish", "sys.alloc.progress", std::move(payload),
                      Json_de(), ""});
    o.last_emit_ms = now_ms;
    o.emit_dirty = false;
    if (final_emit) journal("PROGRESS", o.aid + ":" + std::to_string(o.index) +
                                        " complete " + std::to_string(n) +
                                        "/" + std::to_string(total));
}


void CSvTakeover::emitRelease (const Own& o, const std::string& reason) noexcept
{
    if (!m_hooks.publish) return;
    Json_de done = o.inherited_done;
    alloc::svAllocDoneUnion(done, o.own_done);
    const Json_de* rec = alloc::svAllocProgressGet(m_progress, o.aid, o.index);
    if (rec != nullptr)
        alloc::svAllocDoneUnion(done, rec->value("done", Json_de::array()));
    m_cmds.push_back({"publish", "sys.alloc.release",
                      Json_de{
                          {"aid",    o.aid},
                          {"index",  o.index},
                          {"party",  m_hooks.self_party ? m_hooks.self_party() : ""},
                          {"done",   done},
                          {"reason", reason},
                      },
                      Json_de(), ""});
    journal("RELEASE", o.aid + ":" + std::to_string(o.index) + " (" + reason + ") done " +
                       std::to_string((int) done.size()));
}


std::string CSvTakeover::endReason (Own& o, const Json_de& post) noexcept
{
    const std::string engine = strField(post, "engine");
    const std::string mission = strField(post, "mission");
    const std::string active = strField(post, "active");

    const bool is_active = active == o.instance_key;
    if (is_active) o.seen_active = true;
    bool in_stack = false;
    if (post.contains("stack") && post["stack"].is_array())
        for (const Json_de& e : post["stack"])
            if (e.is_string() && e.get<std::string>() == o.instance_key)
            {
                in_stack = true;
                break;
            }

    if (is_active && mission == "CONTINGENCY")
    {
        const std::string r = strField(post, "pause");
        return r.empty() ? "contingency" : r;   // e.g. "handler:battery_low"
    }

    if (is_active || in_stack)
        return "";                              // still flying or paused beneath

    if (engine == "STOPPED" || engine == "FAULT" || engine == "COMPLETED")
        return lower(engine);                   // the run died under us

    // gone from the run — classify by the allocation's terminal note
    if (!o.takeover && m_hooks.alloc_states)
    {
        const auto& states = m_hooks.alloc_states();
        const auto it = states.find(o.aid);
        if (it != states.end() && it->second.phase == alloc::SvAllocPhase::DONE)
        {
            const std::string out = it->second.outcome;
            // "released" (P6-07) skips like "lost": the operator release
            // already emitted the real sys.alloc.release - returning the
            // outcome here would emit a SECOND release for our own sector
            if (out == "lost" || out == "released") return "skip";
            if (out == "done") return "done";
            if (!out.empty()) return out;       // "stalled" | "error" | ...
        }
    }
    // a claimed-but-never-activated sector mission is still pending —
    // CLAIMED retries land on the alloc tick; ours land on adoption
    if (!o.seen_active) return "";
    // mission vanished with no terminal outcome: end.hold reached —
    // the DONE/"done" outcome flips on the next alloc tick. A takeover
    // sector displaced by a foreign claim set o.ended via checkOwnClaim
    // before we ever reach this line.
    return "done";
}


void CSvTakeover::checkOwnClaim (const Sector& sec, const uint64_t now_ms) noexcept
{
    (void) now_ms;
    if (strField(sec.claim, "part") != "remaining") return;
    const std::string self = m_hooks.self_party ? m_hooks.self_party() : std::string();
    const std::string winner = strField(sec.claim, "party");
    if (winner.empty() || winner == self) return;

    Own* o = ownOfSector(sec.aid, sec.index);
    if (o == nullptr || o->ended) return;

    // would the foreign takeover claim displace ours?
    const Json_de ours = {
        {"party", self},
        {"part",  o->takeover ? "remaining" : "origin"},
    };
    if (!alloc::svAllocClaimWins(sec.claim, &ours)) return;

    if (o->takeover)
        journal("CLAIM_LOST", sec.aid + ":" + std::to_string(sec.index) +
                              " to " + winner);
    else
        journal("SECTOR_TAKEN_OVER", sec.aid + ":" + std::to_string(sec.index) +
                                     " to " + winner);
    // end_state, never resume — and no release: the sector is claimed,
    // not free
    m_cmds.push_back({"withdraw", "", Json_de(), Json_de(), o->instance_key});
    o->ended = true;
}


void CSvTakeover::claimOrphan (Sector& sec, const uint64_t now_ms) noexcept
{
    const Json_de d = sectorDone(sec.aid, sec.index);
    Json_de done = d.is_object() ? d.value("done", Json_de::array()) : Json_de::array();

    m_cmds.push_back({"publish", "sys.alloc.claim",
                      Json_de{
                          {"aid",   sec.aid},
                          {"index", sec.index},
                          {"party", m_hooks.self_party ? m_hooks.self_party() : ""},
                          {"part",  "remaining"},
                          {"skip",  done},
                      },
                      Json_de(), ""});
    sec.we_claimed = true;
    sec.claimants.insert(m_hooks.self_party ? m_hooks.self_party() : "");
    sec.claim_done = done;
    sec.claim = {{"party", m_hooks.self_party ? m_hooks.self_party() : ""},
                 {"part", "remaining"}, {"t", (int64_t) now_ms}};
    sec.owner = strField(sec.claim, "party");
    journal("CLAIM", sec.aid + ":" + std::to_string(sec.index) +
                     " part remaining rank " + std::to_string(sec.self_rank));
}


void CSvTakeover::adoptOrphan (Sector& sec, const uint64_t now_ms) noexcept
{
    (void) now_ms;
    const Json_de templ = m_hooks.template_info ? m_hooks.template_info(sec.aid) : Json_de();
    const std::string mission_id = strField(templ, "id");
    if (mission_id.empty()) return;             // can't instantiate an unknown template

    const Json_de d = sectorDone(sec.aid, sec.index);
    Json_de done = d.is_object() ? d.value("done", Json_de::array()) : Json_de::array();
    const int remaining = remainingCount(sec.aid, sec.index, done);

    // P4B-12 R4: never start a takeover that has no lanes left
    if (remaining == 0)
    {
        resolveOrphan(sec, "nothing left");
        return;
    }

    // the original alloc the orphan claimed under — the accepted
    // assign's sector entry — plus skip_lanes = done
    Json_de ctx = Json_de::object();
    if (m_hooks.alloc_states)
    {
        const auto& states = m_hooks.alloc_states();
        const auto it = states.find(sec.aid);
        if (it != states.end() && it->second.assign.is_object() &&
            it->second.assign.contains("sectors") &&
            it->second.assign["sectors"].is_array())
        {
            for (const Json_de& s : it->second.assign["sectors"])
                if (numField(s, "index", -1) == sec.index)
                {
                    ctx = {
                        {"sector",    s.value("poly", Json_de())},
                        {"index",     sec.index},
                        {"n",         (int) it->second.assign["sectors"].size()},
                        {"layer",     numField(s, "layer", 0)},
                        {"layer_alt", s.value("layer_alt", 0.0)},
                    };
                    break;
                }
        }
    }
    ctx["skip_lanes"] = done;

    // "<mission>|<envelope id>" — the same instance-key derivation
    // svInstantiate uses; the tko suffix keeps a re-takeover unique
    const std::string event_id = "tko:" + sec.aid + ":" +
                                 std::to_string(sec.index) + ":" +
                                 std::to_string(++m_tko_seq);
    const std::string ikey = mission_id + "|" + event_id;
    const Json_de event = {{"type", "takeover"}, {"id", event_id}};

    Own o;
    o.aid = sec.aid;
    o.index = sec.index;
    o.instance_key = ikey;
    o.takeover = true;
    o.inherited_done = done;
    m_own[ikey] = std::move(o);

    m_cmds.push_back({"activate", mission_id, std::move(ctx), event, ikey});
    journal("TAKEOVER", sec.aid + ":" + std::to_string(sec.index) + " lanes " +
                        (remaining >= 0 ? std::to_string(remaining)
                                        : std::to_string((int) done.size())));
    sec.activated = true;
    sec.resolved = true;                        // ours now
}


void CSvTakeover::resolveOrphan (Sector& sec, const std::string& by) noexcept
{
    if (sec.resolved) return;
    sec.resolved = true;
    if (by != "complete")
        journal("ORPHAN", sec.aid + ":" + std::to_string(sec.index) + " " + by);
}
