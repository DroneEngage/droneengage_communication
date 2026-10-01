/**
 * @file ev_clock.cpp
 * @brief P4A-07 / CLOCK.md T2-T4: CEvClock - the fleet clock estimator.
 */

#include "ev_clock.hpp"

using namespace de::mission_supervisor::bus;


void CEvClock::onConnectPush (const int64_t ts_ms, const int64_t rx_mono_ms)
{
    // a reconnect while a precise sync is still fresh keeps it: the push
    // is coarse (one-way delay unknown) and the burst that follows the
    // connect refines anyway - a flapping link must not keep degrading a
    // ms-accurate offset to the 2 s coarse bound
    if (m_synced && rx_mono_ms - m_last_sync_ms <= EV_CLOCK_FRESH_MS &&
        m_err_ms < EV_CLOCK_COARSE_ERR_MS)
        return;
    // CLOCK.md T2.1: coarse sync - offset = ts - rx_mono, the one-way
    // transit is unknown so the error bound is EV_CLOCK_COARSE_ERR_MS.
    // The first ping burst refines it right away.
    m_offset_ms    = ts_ms - rx_mono_ms;
    m_err_ms       = EV_CLOCK_COARSE_ERR_MS;
    m_last_sync_ms = rx_mono_ms;
    m_synced       = true;
    m_ref_rtt_ms   = -1;            // no rtt yet - the next sample always
    m_burst_id     = -1;            // passes the spike gate
    m_burst_best   = -1;
}


bool CEvClock::onPong (const int64_t tx_mono_ms, const int64_t rx_mono_ms,
                       const int64_t ts_ms, const int64_t bid)
{
    const int64_t rtt = rx_mono_ms - tx_mono_ms;
    if (rtt < 0 || rtt > EV_CLOCK_RTT_SANE_MS) return false;

    if (bid != 0)
    {
        if (bid != m_burst_id)
        {
            // a new burst: the spike reference becomes the previous
            // burst's best round trip, adopted or not - a path that got
            // slower for a whole burst is the new normal, not a spike
            // (an all-time minimum would reject every sample for 10 min
            // after a LAN -> 4G switch and flap tq 2 -> 1 -> 2)
            if (m_burst_id > 0 && m_burst_best >= 0)
                m_ref_rtt_ms = m_burst_best;
            m_burst_id   = bid;
            m_burst_best = -1;
        }
        if (m_burst_best >= 0 && rtt >= m_burst_best)
            return false;           // not the burst's best so far
        m_burst_best = rtt;
    }
    // bid 0 = a lone (watchdog) ping: its own sample, no burst bookkeeping

    // spike gate: while the last sync is still fresh a sample far worse
    // than the reference (the last burst's best) is queueing delay - the
    // old offset stays (in holdover every sample is welcome)
    if (m_synced && m_ref_rtt_ms >= 0 &&
        rx_mono_ms - m_last_sync_ms <= EV_CLOCK_FRESH_MS &&
        rtt > std::max(m_ref_rtt_ms * EV_CLOCK_SPIKE_MULT,
                       m_err_ms * EV_CLOCK_SPIKE_MULT +
                           EV_CLOCK_SPIKE_FLOOR_MS))
        return false;

    m_offset_ms    = ts_ms - (tx_mono_ms + rtt / 2);
    m_err_ms       = rtt / 2;
    m_last_sync_ms = rx_mono_ms;
    m_synced       = true;
    if (m_ref_rtt_ms < 0 || rtt < m_ref_rtt_ms) m_ref_rtt_ms = rtt;
    return true;
}


int CEvClock::tq (const int64_t now_mono_ms) const
{
    if (!m_synced) return 0;
    return (now_mono_ms - m_last_sync_ms <= EV_CLOCK_FRESH_MS) ? 2 : 1;
}


int64_t CEvClock::errMs (const int64_t now_mono_ms) const
{
    if (!m_synced) return 0;
    if (tq(now_mono_ms) == 2) return m_err_ms;
    // holdover: the last error plus 50 ppm of drift since it (T3)
    return m_err_ms +
           (now_mono_ms - m_last_sync_ms) * EV_CLOCK_DRIFT_NUM /
               EV_CLOCK_DRIFT_DEN;
}


void CEvClock::reset ()
{
    m_offset_ms    = 0;
    m_err_ms       = 0;
    m_last_sync_ms = -1;
    m_ref_rtt_ms   = -1;
    m_synced       = false;
    m_burst_id     = -1;
    m_burst_best   = -1;
}
