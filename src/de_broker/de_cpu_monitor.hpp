#ifndef DE_CPU_MONITOR_H_
#define DE_CPU_MONITOR_H_

/**
 * @brief whole-system CPU busy monitor (TASK-25 / GL-0032).
 *
 * Pure, no singletons, no /proc access: the caller feeds the text of
 * /proc/stat and a monotonic timestamp, the monitor computes busy%
 * between successive aggregate "cpu " lines and runs a two-state
 * FREE <-> SUPER_BUSY machine with hysteresis:
 *
 *   FREE       -> SUPER_BUSY when usage >= super_busy_percent
 *                 held for sustain_s
 *   SUPER_BUSY -> FREE       when usage <= free_percent
 *                 held for sustain_s
 *
 * Usage sitting between the two thresholds keeps the current state -
 * that dead band is what stops flapping. A transition is reported once,
 * on the edge; steady load reports NOTHING.
 */

#include <cstdint>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace comm
{

/// thresholds + gate, from the optional "cpu_monitor" config object
struct CpuMonitorConfig
{
    bool     enabled            = true;  //< false: wiring never calls update()
    int      super_busy_percent = 90;    //< usage >= this, sustained, -> SUPER_BUSY
    int      free_percent       = 70;    //< usage <= this, sustained, -> FREE
    int      sustain_s          = 5;     //< seconds a side must hold before the switch
};

/// the two machine states
enum class CpuBusyState { FREE = 0, SUPER_BUSY = 1 };

/// what update() returns on the transition edge
enum class CpuTransition { NONE = 0, BECAME_SUPER_BUSY = 1, BECAME_FREE = 2 };

/// one aggregate /proc/stat "cpu " line, summed: total ticks vs idle part
struct CpuTimes
{
    uint64_t total    = 0;   //< all columns summed (guest already folded by the kernel)
    uint64_t idle_all = 0;   //< idle + iowait (iowait counts as waiting, not busy)
};

/**
 * @brief parse the aggregate "cpu " line out of /proc/stat text.
 * total = sum of every numeric column; idle_all = idle + iowait
 * (a missing iowait column on very old kernels counts as 0).
 * Returns false when the text has no usable aggregate line or fewer
 * than the mandatory 4 columns (user nice system idle).
 */
bool deParseProcStatCpu (const std::string& proc_stat_text, CpuTimes& out);

/**
 * @brief busy% between two samples:
 * (total_delta - idle_all_delta) / total_delta * 100.
 * Returns -1 when the total did not advance (no new information).
 */
double deCpuUsagePercent (const CpuTimes& prev, const CpuTimes& cur);

/**
 * @brief read the optional "cpu_monitor" object out of the module config
 * root into CpuMonitorConfig. Absent -> defaults.
 * free_percent >= super_busy_percent (or an out-of-range field) falls
 * back to ALL defaults with a console warning - never a half-applied
 * threshold pair.
 */
CpuMonitorConfig deParseCpuMonitorConfig (const Json_de& module_config);

class CCpuMonitor
{
    public:
        CCpuMonitor();
        explicit CCpuMonitor (const CpuMonitorConfig& config);

        /// apply a new config; keeps the current state, drops a pending timer
        void configure (const CpuMonitorConfig& config);

        /**
         * @brief feed the /proc/stat text sampled at @p now_ms (monotonic).
         * The first successful sample only seeds the baseline (NONE).
         * Unparsable text keeps the previous baseline and reports NONE.
         */
        CpuTransition update (const std::string& proc_stat_text, const uint64_t now_ms);

        CpuBusyState state () const { return m_state; }
        double lastUsagePercent () const { return m_last_usage; }
        const CpuMonitorConfig& config () const { return m_config; }

    private:
        CpuTransition onUsage (const double usage_percent, const uint64_t now_ms);

        CpuMonitorConfig m_config;
        CpuBusyState     m_state             = CpuBusyState::FREE;
        bool             m_have_sample       = false;
        CpuTimes         m_prev;
        double           m_last_usage        = -1.0;
        int              m_pending_dir       = 0;   //< +1 toward SUPER_BUSY, -1 toward FREE, 0 idle
        uint64_t         m_pending_since_ms  = 0;
};

}
}

#endif // DE_CPU_MONITOR_H_
