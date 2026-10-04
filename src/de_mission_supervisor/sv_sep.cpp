/**
 * @file sv_sep.cpp
 * @brief P4B-07 — see sv_sep.hpp. Mirrors the TS twin
 *  src/js/core/mission/separation.ts line-for-line; both are pinned by
 *  src/test/fixtures/sep_vectors.json.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "sv_sep.hpp"
#include "geo/geo_core.hpp"

using namespace de::mission_supervisor;


namespace
{

/// [lat,lng] when pos is a usable fix; false otherwise (fn_peerPos2)
bool peerPos2 (const Json_de& pos, geo::GeoLla& out)
{
    if (!pos.is_array() || pos.size() < 2) return false;
    if (!pos[0].is_number() || !pos[1].is_number()) return false;
    const double lat = pos[0].get<double>();
    const double lng = pos[1].get<double>();
    if (!std::isfinite(lat) || !std::isfinite(lng)) return false;
    out = {lat, lng};
    return true;
}

/// the alt_rel of a usable fix (0 when the wire entry lacks it)
double peerAlt (const Json_de& pos)
{
    if (!pos.is_array() || pos.size() < 3 || !pos[2].is_number()) return 0.0;
    const double alt = pos[2].get<double>();
    return std::isfinite(alt) ? alt : 0.0;
}

/// a positive-number param with a spec default when absent/invalid
double paramOr (const Json_de& v, const double dflt)
{
    if (!v.is_number()) return dflt;
    const double d = v.get<double>();
    return (std::isfinite(d) && d > 0.0) ? d : dflt;
}

/// an int64 ms stamp; -1 when the value is not a usable number
int64_t msOf (const Json_de& v)
{
    if (!v.is_number()) return -1;
    const double d = v.get<double>();
    if (!std::isfinite(d)) return -1;
    return (int64_t) d;
}

} // anonymous namespace


std::vector<Json_de> de::mission_supervisor::sep::svSepPeers (
        const Json_de& peers, const std::string& self_party)
{
    std::vector<Json_de> out;
    if (peers.is_array())
        for (const Json_de& peer : peers)
        {
            if (!peer.is_object()) continue;
            const std::string party = peer.value("party", "");
            if (party.empty()) continue;
            if (!self_party.empty() && party == self_party) continue;
            if (peer.value("is_static", false)) continue;
            const int64_t age = peer.contains("age_ms")
                              ? msOf(peer["age_ms"]) : -1;
            if (age < 0 || age >= SEP_PEER_MAX_AGE_MS) continue;
            geo::GeoLla ll;
            if (!peerPos2(peer.value("pos", Json_de()), ll)) continue;
            out.push_back(peer);
        }
    std::sort(out.begin(), out.end(),
        [] (const Json_de& a, const Json_de& b)
        { return a.value("party", "") < b.value("party", ""); });
    return out;
}


Json_de de::mission_supervisor::sep::svSepCheck (const Json_de& input) noexcept
{
    Json_de r = {{"ok", true},
                 {"sep", Json_de::array()}, {"notify", Json_de::array()}};
    try
    {
        const Json_de self = input.value("self", Json_de());
        geo::GeoLla self_pos;
        if (!self.is_object() ||
            !peerPos2(self.value("pos", Json_de()), self_pos))
            return r;                          // no fix: nothing to check

        const double self_alt = peerAlt(self["pos"]);
        const std::string self_party = self.value("party", "");
        const double hsep = paramOr(input.value("min_hsep_m", Json_de()),
                                    SEP_HSEP_M_DEFAULT);
        const double vsep = paramOr(input.value("min_vsep_m", Json_de()),
                                    SEP_VSEP_M_DEFAULT);
        const int64_t now_ms = msOf(input.value("now_ms", Json_de()));
        const Json_de last = input.value("last_ms", Json_de::object());

        for (const Json_de& peer : svSepPeers(input.value("peers", Json_de()),
                                              self_party))
        {
            geo::GeoLla pp;
            peerPos2(peer["pos"], pp);          // filtered already
            const double h = geo::geoDist(self_pos, pp);
            const double v = geo::geoRoundM(
                std::fabs(self_alt - peerAlt(peer["pos"])));
            if (!(h < hsep && v < vsep)) continue;

            const Json_de hit = {{"party", peer.value("party", "")},
                                 {"h", h}, {"v", v}};
            r["sep"].push_back(hit);
            const std::string party = peer.value("party", "");
            const int64_t prev = (last.is_object() && last.contains(party))
                               ? msOf(last[party]) : -1;
            if (prev < 0 || now_ms - prev >= SEP_ALERT_GAP_MS)
                r["notify"].push_back(hit);
        }

        if (input.value("sep_policy", "") == "block_new" &&
            !r["notify"].empty())
            r["block_until_ms"] = now_ms + SEP_BLOCK_MS;
        return r;
    }
    catch (...)
    {
        return r;
    }
}


Json_de de::mission_supervisor::sep::svSepNearHorizontal (
        const Json_de& self_pos, const std::string& self_party,
        const Json_de& peers, const Json_de& hsep_m)
{
    Json_de out = Json_de::array();
    geo::GeoLla sp;
    if (!peerPos2(self_pos, sp)) return out;
    const double hsep = paramOr(hsep_m, SEP_HSEP_M_DEFAULT);
    for (const Json_de& peer : svSepPeers(peers, self_party))
    {
        geo::GeoLla pp;
        peerPos2(peer["pos"], pp);
        const double h = geo::geoDist(sp, pp);
        if (h < hsep)
            out.push_back({{"party", peer.value("party", "")},
                           {"h", h}, {"v", 0.0}});
    }
    return out;
}
