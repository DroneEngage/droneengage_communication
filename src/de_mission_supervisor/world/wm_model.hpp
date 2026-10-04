#ifndef WM_MODEL_H_
#define WM_MODEL_H_

/**
 * @file wm_model.hpp
 * @brief P4A-08 — the supervisor's world-model store: the detection and
 * decision sets for the live run plus the diff bookkeeping.
 *
 * wm_core stays pure; this class owns the mutable state: dedupe by
 * envelope id / decision tuple, the 2000-detection cap, the previous
 * table (for wmDiff), the per-target sys.target_update rate limit and
 * the run-file (de_run.json "wm") serialization.
 *
 * The supervisor holds the lock; this class is not thread-safe itself.
 */

#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
#include "wm_core.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{
namespace world
{

class CWorldModel
{
public:
    void reset ();

    void configure (const WmConfig& cfg) { m_config = cfg; }
    const WmConfig& config () const { return m_config; }
    /// P4B-08: the per-class confirmation policies (pkg.confirm)
    void configurePolicies (const std::map<std::string, WmPolicy>& policies)
    { m_policies = policies; }

    /// store a detection (dedupe key: envelope id); false = duplicate
    /// or a capped-away id (its tombstone rejects a late resend)
    bool noteDetection (const WmDetection& d);
    /// store a decision (dedupe key: tid_ref|st|t|by|q); false = duplicate
    bool noteDecision (const WmDecision& d);
    /// store a serves mark (dedupe key: envelope id); false = duplicate
    bool noteServes (const WmServesMark& mark);
    /// replay a cap drop (log restore): the detection becomes a tombstone
    void noteTombstone (const std::string& id);
    /// replay a full tombstone record (a compacted log)
    void restoreTombstone (const WmDetection& d) { addTombstone(d); }

    /// recompute the table against the stored sets; enforces the
    /// detection cap first - oldest (t, id) out, kept as tombstones
    /// (dropped ids land in *dropped_ids so the caller can journal
    /// WM_CAP). The diff is against the previous table, which is then
    /// replaced. `clock` feeds the auto_with_veto rule (P4B-08).
    WmDiff recompute (const WmClock* clock = nullptr,
                      std::vector<std::string>* dropped_ids = nullptr);

    /// P4B-08: a candidate still inside an auto_with_veto window -
    /// the supervisor re-evaluates it on every tick (time alone moves it)
    bool vetoPending () const;

    const std::vector<WmTarget>& targets () const { return m_targets; }
    /// P4F-03: the held detections (incl. tombstones) - the replay
    /// source for sys.facts.req serving
    const std::map<std::string, WmDetection>& detections () const
    { return m_detections; }
    const std::map<std::string, WmDetection>& tombstones () const
    { return m_tombstones; }
    /// the id is held (live or tombstoned) - the bus's fact-store
    /// dedupe check for replays
    bool hasDetection (const std::string& id) const
    { return m_detections.count(id) != 0 || m_tombstones.count(id) != 0; }
    size_t detectionCount () const { return m_detections.size(); }
    size_t tombstoneCount () const { return m_tombstones.size(); }
    /// test hook: the cap in force (default WM_MAX_DETECTIONS)
    void setCap (const size_t max) { m_detection_cap = max; }

    /// roster "wm" digest input (hash with svSha256Hex, first 16 hex)
    std::string digestInput () const { return wmDigestInput(m_targets); }
    /// bumps whenever the table may have changed (digest cache key)
    uint64_t generation () const { return m_generation; }
    size_t decisionCount () const { return m_decisions.size(); }

    /// one record <-> json (run-file snapshot and the append log)
    static Json_de detectionJson (const WmDetection& d);
    static bool    detectionFromJson (const Json_de& j, WmDetection& d);
    static Json_de decisionJson (const WmDecision& d);
    static bool    decisionFromJson (const Json_de& j, WmDecision& d);
    static Json_de servesJson (const WmServesMark& mark);
    static bool    servesFromJson (const Json_de& j, WmServesMark& mark);
    /// the snapshot as log records: d/x/o lines (compaction)
    std::vector<Json_de> logRecords () const;

    /// sys.target_update rate limit: true (and stamped) at most once
    /// per second per tid
    bool updateEmitDue (const std::string& tid, const int64_t now_mono);

    /// run-file state: {"v":1,"d":[{id,cls,t,pos,u,c,s}],"o":[{r,st,t,b}],
    /// "x":[tombstones, same shape as "d"]}
    Json_de toJson () const;
    /// restore detections/decisions; recomputes the table so a reboot
    /// converges to the same digest without event replays
    void restoreJson (const Json_de& j);

private:
    WmConfig m_config;
    std::map<std::string, WmDetection> m_detections;    // by envelope id
    /// capped-away detections: reject resends, anchor decisions
    std::map<std::string, WmDetection> m_tombstones;
    std::deque<std::string>            m_tombstone_order; // bound (FIFO)
    size_t                             m_detection_cap = WM_MAX_DETECTIONS;
    uint64_t                           m_generation = 0;
    std::vector<WmDecision>          m_decisions;
    std::set<std::string>            m_decision_keys;   // tuple dedupe
    // P4B-08: serves marks (dedupe by envelope id) + the class policies
    std::vector<WmServesMark>        m_serves;
    std::set<std::string>            m_serves_keys;
    std::map<std::string, WmPolicy>  m_policies;
    std::vector<WmTarget>            m_targets;
    std::map<std::string, int64_t>   m_update_emit_ms;  // tid -> last emit

    void addTombstone (const WmDetection& d);
};

}
}
}
#endif
