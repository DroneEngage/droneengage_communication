#pragma once
/**
 * @file sv_roster_rate.hpp
 * @brief TASK-07.1: the 1092 roster's effective send rate under
 * congestion (P4A rule 7).
 *
 * Pure helpers only - the supervisor keeps the configured rate in
 * m_cfg_roster_rate_hz and re-derives the effective one whenever the
 * TASK-07 manager congestion level changes. Receivers already judge a
 * peer by its advertised "hz", so only the sender's period and the
 * advertised value change here.
 */

#include <array>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_common/helpers/helpers.hpp"

namespace de {
namespace mission_supervisor {

/// scale per congestion level 0-3 (TASK-07.1, owner decision D9):
/// full rate while the link is healthy, half from level 2 up;
/// [1,1,1,1] disables the feature entirely
constexpr std::array<double,4> SV_ROSTER_CONGESTION_SCALE_DEFAULT =
    {1.0, 1.0, 0.5, 0.5};

/// the heartbeat never drops below this - slower than 20 s/beat reads
/// as a dead unit long before it relieves the link
constexpr double SV_ROSTER_HZ_MIN = 0.05;

/**
 * base_hz scaled by the congestion level (clamped to 0-3) and floored
 * at SV_ROSTER_HZ_MIN. Level 0 with the default scale returns base_hz
 * unchanged.
 */
inline double svRosterEffectiveHz (const double base_hz,
                                   const std::array<double,4>& scale,
                                   const int level)
{
    const int lvl = level < 0 ? 0 : (level > 3 ? 3 : level);
    const double hz = base_hz * scale[(std::size_t) lvl];
    return hz < SV_ROSTER_HZ_MIN ? SV_ROSTER_HZ_MIN : hz;
}

/**
 * Parse the optional "sv_roster_congestion_scale" config value: exactly
 * 4 numbers in (0, 1], indexed by congestion level. An absent key keeps
 * the default and returns true; a malformed value keeps the default and
 * returns false so the caller logs the console error.
 */
inline bool svParseRosterCongestionScale (const Json_de& cfg,
                                          std::array<double,4>& out)
{
    out = SV_ROSTER_CONGESTION_SCALE_DEFAULT;
    if (!cfg.contains("sv_roster_congestion_scale")) return true;
    const Json_de& a = cfg["sv_roster_congestion_scale"];
    if (!a.is_array() || a.size() != 4) return false;
    std::array<double,4> v;
    for (std::size_t i = 0; i < 4; ++i)
    {
        if (!a[i].is_number()) return false;
        const double d = a[i].get<double>();
        if (!(d > 0.0 && d <= 1.0)) return false;
        v[i] = d;
    }
    out = v;
    return true;
}

} // namespace mission_supervisor
} // namespace de
