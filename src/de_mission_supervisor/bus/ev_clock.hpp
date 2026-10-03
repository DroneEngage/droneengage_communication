#ifndef EV_CLOCK_H_
#define EV_CLOCK_H_

/**
 * @file ev_clock.hpp
 * @brief P4A-07 / CLOCK.md T2-T4: CEvClock - the fleet clock estimator.
 *
 * Pure bookkeeping - no sockets, no globals, no threads. The fleet clock
 * is the comm server's clock: the unit keeps its monotonic clock plus an
 * offset to the server, fed by two kinds of samples (CLOCK.md T2):
 *
 *   1. onConnectPush(ts, rx_mono) - the 9007 "connected" message's
 *      `ts: Date.now()`. Coarse: offset = ts - rx_mono, the one-way
 *      transit is unknown so err is EV_CLOCK_COARSE_ERR_MS.
 *   2. onPong(tx_mono, rx_mono, ts, bid) - a 9005 pong. The server
 *      echoed our ping and stamped `ts`. offset = ts - (tx + rtt/2),
 *      err = rtt/2. Pings carry a burst id `b` (0 = a lone watchdog
 *      ping); inside a burst only the best round trip so far is a
 *      candidate ("keeps the one with the smallest round trip").
 *
 * While freshly synced (quality 2) a sample whose round trip is far worse
 * than the reference (the previous burst's best, so a path that got
 * slower is accepted from the next burst on) is a queueing spike, not a
 * clock shift - it is rejected and the clock just keeps running (50 ppm
 * drift is 6 ms per 2 min, negligible). In holdover (quality 1) every sample
 * is welcome. A connect push does not override a fresh precise sync.
 *
 * nowFleet() = mono + offset; clockQuality(): 2 = synced in the last
 * 10 min, 1 = older (holdover), 0 = never synced since boot. Callers
 * gate on it (envelope/roster t = 0 when the quality is 0).
 */

#include <algorithm>
#include <cstdint>

namespace de
{
namespace mission_supervisor
{
namespace bus
{

class CEvClock
{
    public:
        /// quality 2 while the last sync is this fresh (CLOCK.md T3)
        static constexpr int64_t EV_CLOCK_FRESH_MS    = 600000;  // 10 min
        /// a sample much worse than this is a spike, not a shift
        static constexpr int64_t EV_CLOCK_SPIKE_FLOOR_MS = 100;
        static constexpr int64_t EV_CLOCK_SPIKE_MULT  = 4;
        /// the connect push's one-way delay is unknown - a coarse bound
        static constexpr int64_t EV_CLOCK_COARSE_ERR_MS  = 2000;
        /// a pong older than this is garbage, not a measurement
        static constexpr int64_t EV_CLOCK_RTT_SANE_MS    = 300000;
        /// holdover drift: ~50 ppm crystal error (CLOCK.md T2.3)
        static constexpr int64_t EV_CLOCK_DRIFT_NUM  = 50;
        static constexpr int64_t EV_CLOCK_DRIFT_DEN  = 1000000;

        /// 9007 ts (server unix ms) received at rx_mono (steady ms)
        void    onConnectPush (const int64_t ts_ms, const int64_t rx_mono_ms);
        /// 9005 pong: tx/rx steady ms, server ts ms, bid = burst id
        /// (0 = a lone ping - every sample is its own burst). Returns
        /// true when the sample was adopted (best of its burst AND not
        /// a spike).
        bool    onPong (const int64_t tx_mono_ms, const int64_t rx_mono_ms,
                        const int64_t ts_ms, const int64_t bid = 0);

        /// fleet ms = now_mono + offset (meaningful only when clockQuality >= 1;
        /// callers write 0 otherwise - CLOCK.md T4)
        int64_t nowFleet (const int64_t now_mono_ms) const
        { return now_mono_ms + m_clock_offset_ms; }
        /// clock quality (wire "tq"): 0 never synced / 1 holdover /
        /// 2 synced in the last 10 min
        int     clockQuality (const int64_t now_mono_ms) const;
        /// ms uncertainty: the last sync's half-RTT plus 50 ppm drift in
        /// holdover (CLOCK.md T3)
        int64_t errMs (const int64_t now_mono_ms) const;
        bool    synced () const { return m_is_synced; }
        int64_t offset () const { return m_clock_offset_ms; }
        int64_t lastSyncMono () const { return m_last_sync_mono_ms; }
        /// boot semantics: forget everything (quality 0)
        void    reset ();

    private:
        int64_t m_clock_offset_ms = 0;    // fleet = mono + offset
        int64_t m_clock_error_ms  = 0;    // last adopted sample's rtt/2
        int64_t m_last_sync_mono_ms = -1; // mono of the last adopted sample
        int64_t m_reference_rtt_ms = -1;  // spike-gate reference: the last
                                        // burst's best rtt (or lower)
        bool    m_is_synced     = false;
        /// the burst being collected: id + its best rtt so far
        int64_t m_clock_burst_id = -1;
        int64_t m_burst_best_rtt_ms = -1;
};

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_CLOCK_H_
