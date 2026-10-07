/**
 * @file alloc_progress.cpp
 * @brief TASK-P4B-06 — the pure sector-progress + takeover decisions;
 *  see alloc_progress.hpp for the rules.
 */

#include <algorithm>
#include <cmath>
#include <limits>

#include "alloc_progress.hpp"
#include "../geo/geo_core.hpp"

namespace
{

constexpr uint64_t C_RANK_STEP_MS = 5000;   // rank r waits 5·(r−1) s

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

/// [lat,lng] -> GeoLla; false when the value isn't two numbers
bool lla (const Json_de& v, de::mission_supervisor::geo::GeoLla& out)
{
    if (!v.is_array() || v.size() < 2 ||
        !v[0].is_number() || !v[1].is_number()) return false;
    out = {v[0].get<double>(), v[1].get<double>()};
    return true;
}

/// a deduped, ascending lane-id array from a loose input array —
/// non-numbers drop out; callers may hand the wire's done list verbatim
Json_de normDone (const Json_de& v)
{
    Json_de out = Json_de::array();
    if (!v.is_array()) return out;
    for (const Json_de& e : v)
        if (e.is_number())
        {
            const double d = e.get<double>();
            // lane ids are ints - keep the wire form integral ("3", not "3.0")
            out.push_back(d == std::trunc(d) ? Json_de((int64_t) d) : Json_de(d));
        }
    std::sort(out.begin(), out.end(),
              [] (const Json_de& a, const Json_de& b)
              { return a.get<double>() < b.get<double>(); });
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

} // anonymous namespace


int64_t de::mission_supervisor::alloc::svAllocTakeoverDelayMs (const int rank) noexcept
{
    if (rank < 1) return -1;
    return (int64_t) (rank - 1) * (int64_t) C_RANK_STEP_MS;
}


int de::mission_supervisor::alloc::svAllocLaneIdFromTag (const std::string& tag) noexcept
{
    // "lane<k>_a" | "lane<k>_b" -> k
    if (tag.rfind("lane", 0) != 0) return -1;
    const std::string::size_type us = tag.rfind('_');
    if (us == std::string::npos || us + 2 != tag.size()) return -1;
    if (tag[us + 1] != 'a' && tag[us + 1] != 'b') return -1;
    const std::string digits = tag.substr(4, us - 4);
    if (digits.empty()) return -1;
    for (const char c : digits)
        if (c < '0' || c > '9') return -1;
    try
    {
        return std::stoi(digits);
    }
    catch (...)
    {
        return -1;
    }
}


char de::mission_supervisor::alloc::svAllocLaneEnd (const std::string& tag) noexcept
{
    const std::string::size_type us = tag.rfind('_');
    if (us == std::string::npos || us + 2 != tag.size()) return '\0';
    const char e = tag[us + 1];
    return (e == 'a' || e == 'b') ? e : '\0';
}


void de::mission_supervisor::alloc::svAllocDoneUnion (Json_de& a,
                                                      const Json_de& b) noexcept
{
    if (!b.is_array()) return;
    if (!a.is_array()) a = Json_de::array();
    for (const Json_de& e : b)
        if (e.is_number()) a.push_back(e.get<double>());
    a = normDone(a);
}


bool de::mission_supervisor::alloc::svAllocProgressMerge (Json_de& table,
                                                          const Json_de& p) noexcept
{
    try
    {
        const std::string aid = strField(p, "aid");
        if (aid.empty() || !p.contains("index") || !p["index"].is_number())
            return false;
        const int index = (int) p["index"].get<double>();
        const std::string key = std::to_string(index);
        const std::string party = strField(p, "party");

        if (!table.is_object()) table = Json_de::object();
        if (!table.contains(aid) || !table[aid].is_object())
            table[aid] = Json_de::object();
        Json_de& by_index = table[aid];
        const Json_de prev =
            (by_index.contains(key) && by_index[key].is_object())
          ? by_index[key] : Json_de(nullptr);

        // P4B-12 (CLOCK T1): staleness is per PARTY - src[party] holds
        // the newest `t` accepted from that sender and a different
        // party's clock is never compared. A record restored from an
        // older run file carries no `src`; seed it from the stored
        // party/t so a same-party resend still drops.
        const int64_t t = (int64_t) numField(p, "t", -1);
        Json_de src = prev.is_object()
                    ? prev.value("src", Json_de::object())
                    : Json_de::object();
        if (!src.is_object()) src = Json_de::object();
        if (src.empty() && prev.is_object())
        {
            const std::string pp = strField(prev, "party");
            const int64_t pt = (int64_t) numField(prev, "t", -1);
            if (!pp.empty() && pt >= 0) src[pp] = pt;
        }
        if (!party.empty() && t >= 0 && src.contains(party) &&
            src[party].is_number() && t < (int64_t) src[party].get<double>())
            return false;                       // a stale resend

        // a lane once reported done stays done; complete only sets
        Json_de done = prev.is_object()
                     ? prev.value("done", Json_de::array())
                     : Json_de::array();
        svAllocDoneUnion(done, p.value("done", Json_de()));
        if (!party.empty() && t >= 0) src[party] = t;
        Json_de rec = {
            {"party",    party},
            {"done",     std::move(done)},
            {"total",    std::max((int) numField(p, "total", 0),
                                  prev.is_object()
                                      ? (int) numField(prev, "total", 0) : 0)},
            {"t",        t},
            {"complete", p.value("complete", false) ||
                         (prev.is_object() && prev.value("complete", false))},
            {"src",      std::move(src)},
        };
        if (rec == prev) return false;
        by_index[key] = std::move(rec);
        return true;
    }
    catch (...)
    {
        return false;
    }
}


bool de::mission_supervisor::alloc::svAllocTakeoverMoot (
        const Json_de& segment, const Json_de& own_done,
        const Json_de& merged_done) noexcept
{
    try
    {
        if (!segment.is_array() || segment.empty()) return false;
        for (const Json_de& e : segment)
        {
            if (!e.is_number()) continue;
            const double id = e.get<double>();
            bool covered = false;
            for (const Json_de* set : {&own_done, &merged_done})
                if (set->is_array())
                    for (const Json_de& d : *set)
                        if (d.is_number() && d.get<double>() == id)
                            covered = true;
            if (!covered) return false;
        }
        return true;
    }
    catch (...)
    {
        return false;
    }
}


const Json_de* de::mission_supervisor::alloc::svAllocProgressGet (
        const Json_de& table, const std::string& aid, const int index) noexcept
{
    if (!table.is_object() || !table.contains(aid) || !table[aid].is_object())
        return nullptr;
    const Json_de& by_index = table[aid];
    const std::string key = std::to_string(index);
    if (!by_index.contains(key) || !by_index[key].is_object()) return nullptr;
    return &by_index[key];
}


std::vector<std::string> de::mission_supervisor::alloc::svAllocRankCandidates (
        const Json_de& candidates, const Json_de& first_lane) noexcept
{
    struct Scored { std::string party; double dist; };
    std::vector<Scored> scored;
    geo::GeoLla end_a {0, 0}, end_b {0, 0};
    const bool have_lane =
        first_lane.is_object() &&
        lla(first_lane.value("a", Json_de()), end_a) &&
        lla(first_lane.value("b", Json_de()), end_b);

    if (candidates.is_array())
        for (const Json_de& c : candidates)
        {
            const std::string party = strField(c, "party");
            if (party.empty()) continue;
            if (!c.value("idle", false)) continue;
            if (c.value("pass", true) != true) continue;
            double dist = 0;
            geo::GeoLla pos;
            if (have_lane && lla(c.value("pos", Json_de()), pos))
                dist = std::min(geo::geoDist(pos, end_a),
                                geo::geoDist(pos, end_b));
            else if (have_lane)
                dist = std::numeric_limits<double>::infinity();
            scored.push_back({party, dist});
        }

    // distance to the nearer end first; ties by party id ascending —
    // every vehicle ranking the same snapshot reaches the same order
    std::stable_sort(scored.begin(), scored.end(),
        [] (const Scored& a, const Scored& b)
        {
            if (a.dist != b.dist) return a.dist < b.dist;
            return a.party < b.party;
        });
    std::vector<std::string> out;
    for (const Scored& s : scored) out.push_back(s.party);
    return out;
}


bool de::mission_supervisor::alloc::svAllocClaimWins (const Json_de& claim,
                                                      const Json_de* current) noexcept
{
    try
    {
        const std::string party = strField(claim, "party");
        if (party.empty()) return false;
        const bool take = strField(claim, "part") == "remaining";
        if (current == nullptr || !current->is_object()) return true;
        const std::string cur_party = strField(*current, "party");
        const bool cur_take = strField(*current, "part") == "remaining";
        if (take && !cur_take) return true;     // a takeover supersedes a plain claim
        if (!take && cur_take) return false;    // a plain claim never displaces one
        if (cur_party.empty()) return true;
        return party < cur_party;               // same kind: lower party id wins
    }
    catch (...)
    {
        return false;
    }
}


bool de::mission_supervisor::alloc::svAllocReleaseAccept (const Json_de& p,
                                                          const std::string& owner,
                                                          const bool by_gcs) noexcept
{
    const std::string party = strField(p, "party");
    if (party.empty()) return false;
    return party == owner || by_gcs;
}
