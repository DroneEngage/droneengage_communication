#include "./de_cpu_monitor.hpp"

#include <iostream>
#include <sstream>

#include "../de_common/helpers/colors.hpp"


bool de::comm::deParseProcStatCpu (const std::string& proc_stat_text, CpuTimes& out)
{
    std::istringstream in (proc_stat_text);
    std::string line;
    while (std::getline(in, line))
    {
        // the aggregate line is exactly "cpu" + space; "cpu0"/"cpu1"/...
        // per-core lines are skipped
        if (line.compare(0, 4, "cpu ") != 0) continue;

        std::istringstream fields (line.substr(4));
        uint64_t values[16];
        int count = 0;
        uint64_t v;
        while ((count < 16) && (fields >> v))
        {
            values[count++] = v;
        }
        // user nice system idle are mandatory; iowait (index 4) is
        // absent on very old kernels and counts as 0
        if (count < 4) return false;

        out.total    = 0;
        for (int i = 0; i < count; ++i) out.total += values[i];
        out.idle_all = values[3] + ((count > 4) ? values[4] : 0);
        return true;
    }
    return false;
}


double de::comm::deCpuUsagePercent (const CpuTimes& prev, const CpuTimes& cur)
{
    if (cur.total <= prev.total) return -1.0;

    const uint64_t total_delta = cur.total    - prev.total;
    const uint64_t idle_delta  = cur.idle_all - prev.idle_all;
    const uint64_t busy_delta  = (idle_delta <= total_delta) ? (total_delta - idle_delta) : 0;

    return (100.0 * static_cast<double>(busy_delta)) / static_cast<double>(total_delta);
}


de::comm::CpuMonitorConfig de::comm::deParseCpuMonitorConfig (const Json_de& module_config)
{
    CpuMonitorConfig cfg;
    if ((!module_config.contains("cpu_monitor")) || (!module_config["cpu_monitor"].is_object()))
    {
        return cfg;
    }

    const Json_de& src = module_config["cpu_monitor"];
    if (src.contains("enabled")            && src["enabled"].is_boolean())             cfg.enabled            = src["enabled"].get<bool>();
    if (src.contains("super_busy_percent") && src["super_busy_percent"].is_number())   cfg.super_busy_percent = src["super_busy_percent"].get<int>();
    if (src.contains("free_percent")       && src["free_percent"].is_number())         cfg.free_percent       = src["free_percent"].get<int>();
    if (src.contains("sustain_s")          && src["sustain_s"].is_number())            cfg.sustain_s          = src["sustain_s"].get<int>();

    const bool bad_range = (cfg.super_busy_percent < 1) || (cfg.super_busy_percent > 100)
                        || (cfg.free_percent < 0)       || (cfg.free_percent > 100)
                        || (cfg.sustain_s < 1);
    if (bad_range || (cfg.free_percent >= cfg.super_busy_percent))
    {
        std::cout << _ERROR_CONSOLE_TEXT_ << "cpu_monitor: invalid thresholds (free_percent "
                  << cfg.free_percent << " >= super_busy_percent " << cfg.super_busy_percent
                  << " or out of range) - falling back to defaults" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        cfg = CpuMonitorConfig();
    }
    return cfg;
}


de::comm::CCpuMonitor::CCpuMonitor ()
{
}


de::comm::CCpuMonitor::CCpuMonitor (const CpuMonitorConfig& config)
    : m_config (config)
{
}


void de::comm::CCpuMonitor::configure (const CpuMonitorConfig& config)
{
    m_config           = config;
    m_pending_dir      = 0;
    m_pending_since_ms = 0;
}


de::comm::CpuTransition de::comm::CCpuMonitor::update (const std::string& proc_stat_text,
                                                     const uint64_t now_ms)
{
    CpuTimes cur;
    if (!deParseProcStatCpu(proc_stat_text, cur)) return CpuTransition::NONE;

    if (!m_have_sample)
    {
        // first sample is the baseline - usage needs two samples
        m_prev        = cur;
        m_have_sample = true;
        return CpuTransition::NONE;
    }

    const double usage = deCpuUsagePercent(m_prev, cur);
    if (usage < 0.0) return CpuTransition::NONE;   // counter did not advance

    m_prev       = cur;
    m_last_usage = usage;
    return onUsage(usage, now_ms);
}


de::comm::CpuTransition de::comm::CCpuMonitor::onUsage (const double usage_percent,
                                                      const uint64_t now_ms)
{
    // which side is pressuring the machine state, if any
    int want = 0;
    if ((m_state == CpuBusyState::FREE)       && (usage_percent >= m_config.super_busy_percent)) want = +1;
    if ((m_state == CpuBusyState::SUPER_BUSY) && (usage_percent <= m_config.free_percent))       want = -1;

    if (want == 0)
    {
        // between thresholds (or back under before sustain) - dead band,
        // no flapping, any pending window is dropped
        m_pending_dir      = 0;
        m_pending_since_ms = 0;
        return CpuTransition::NONE;
    }

    if (m_pending_dir != want)
    {
        m_pending_dir      = want;
        m_pending_since_ms = now_ms;
        return CpuTransition::NONE;
    }

    const uint64_t held_ms = (now_ms >= m_pending_since_ms) ? (now_ms - m_pending_since_ms) : 0;
    if (held_ms < static_cast<uint64_t>(m_config.sustain_s) * 1000ULL) return CpuTransition::NONE;

    m_pending_dir      = 0;
    m_pending_since_ms = 0;
    if (want > 0)
    {
        m_state = CpuBusyState::SUPER_BUSY;
        return CpuTransition::BECAME_SUPER_BUSY;
    }
    m_state = CpuBusyState::FREE;
    return CpuTransition::BECAME_FREE;
}
