#pragma once
/**
 * @file sv_restore_downtime.hpp
 * @brief DE-0205/DE-0210: the restart-downtime clamp, shared between the
 *        supervisor restore path and the tests.
 *
 *        A board with no RTC can jump the wall clock after boot. The
 *        downtime a restored run-file stamp gets is never negative (a
 *        saved time in the future gives 0) and is capped so one jump
 *        cannot expire every restored timer at once.
 */

#include <algorithm>
#include <cstdint>

constexpr int64_t SV_RESTORE_DOWNTIME_CAP_MS = 300000;   // 5 min

// now_s and saved_s are unix seconds; returns the clamped downtime in ms.
inline int64_t restoreDowntimeMs (const int64_t now_s, const int64_t saved_s)
{
    if (saved_s <= 0) return 0;
    const int64_t diff_s = now_s - saved_s;
    if (diff_s <= 0) return 0;
    return std::min<int64_t>(SV_RESTORE_DOWNTIME_CAP_MS, diff_s * 1000);
}
