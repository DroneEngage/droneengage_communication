#ifndef WM_CORE_H_
#define WM_CORE_H_

/**
 * @file wm_core.hpp
 * @brief P4A-08 — world model core: targets from detections (pure,
 * deterministic).
 *
 * Every vehicle (and the GCS) builds the same target table from the same
 * sets: D = detection events (a fleet event whose declaration carries
 * "target": "<class>", payload pos + optional unc_m/radius_m/conf) and
 * O = operator decisions (1093 DE_WORLD ops). A target is a cluster of
 * detections of one class; its id, fused position, uncertainty and
 * confidence are a pure, order-independent function of those sets — so
 * every copy converges without replicating the table itself.
 *
 * TS twin: droneengage_webclient_react src/js/core/mission/worldModel.ts
 * Both are pinned by the shared conformance vectors
 *   src/js/core/mission/__fixtures__/wm_vectors.json
 * (synced here to src/test/fixtures/ by sync_fixtures.sh).
 *
 * Pure helpers - no sockets, no globals, no supervisor types.
 */

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{
namespace world
{

/// Earth radius for the local ENU projection (WGS84 equatorial).
constexpr double WM_EARTH_R_M = 6378137.0;
/// defaults / floors (config keys wm_merge_min_m / wm_min_unc_m)
constexpr double WM_MERGE_MIN_M = 25.0;
constexpr double WM_MIN_UNC_M = 3.0;
/// detection cap per run. Clustering runs on a spatial grid (near
/// linear), so the spec's 2000 is raised; past the cap the OLDEST by
/// (t, id) go - a total order, so every node keeps the same set whatever
/// the arrival order (the spec's "dismissed first" depends on each
/// node's current table and would split the fleet - owner decision
/// 2026-10-01)
constexpr size_t WM_MAX_DETECTIONS = 20000;
/// dropped ids kept as tombstones (resend rejection + decision anchors)
constexpr size_t WM_MAX_TOMBSTONES = 50000;
constexpr double WM_CONF_MAX = 0.999;
/// target_update fires when the fused position moved > unc_m * this
constexpr double WM_UPDATE_FACTOR = 0.5;
/// detection defaults (review A12: unc_m, else radius_m, else 50)
constexpr double WM_DEFAULT_UNC_M = 50.0;
constexpr double WM_DEFAULT_CONF = 0.5;
/// DE-0006: a cluster that has not converged yet is "coarse" - the
/// inverse-variance unc can look small while the fused centre is still
/// far off truth (GL-0029 evidence). Converged = >= this many member
/// detections spanning >= this many seconds of fleet time
constexpr size_t WM_CONVERGE_MIN_MEMBERS = 3;
constexpr double WM_CONVERGE_MIN_SPAN_S = 30.0;
/// unc_m floor reported while coarse (0 disables the floor)
constexpr double WM_COARSE_UNC_M = 300.0;

enum class WmState { Candidate, Confirmed, Dismissed, Served };

const char* wmStateName (WmState st);          // "candidate"|"confirmed"|"dismissed"|"served"
bool        wmStateParse (const std::string& s, WmState& out);

/// one detection = one accepted target-declared fleet event
struct WmDetection
{
    std::string id;         // envelope id - the dedupe key; the target id
                            // is one of these
    std::string target_class; // target class from the declaration
    double      fleet_ms = 0; // event fleet ms - data only, never expiry;
                            // 0 (sender had no fleet time) orders LAST so
                            // an unsynced unit never takes over a tid
    double      lat = 0;    // degrees
    double      lng = 0;
    double      uncertainty_m = WM_DEFAULT_UNC_M;
    double      confidence = WM_DEFAULT_CONF;
    std::string source_party; // envelope src (detecting unit's party id)
    // MP-0216: the detector's own track id (detect.detected payload
    // "trk"; "" = untracked detection). Detections sharing (src, trk)
    // are one track: they cluster together however far the track moved,
    // and a tracked detection never distance-merges with a different
    // (src, trk). Unkeyed detections keep the distance-only behaviour.
    std::string trk;
    // P4B-08: receiver-local origin instant, monotonic ms - rx_mono
    // minus the envelope's age ("when this detection happened" on the
    // local clock). Node-local - never shared, never digested; the
    // auto_with_veto local form measures s from it. 0 = unknown.
    int64_t     origin_ms = 0;
    // P4F-03: the fields a fact replay needs to rebuild the original
    // 1090 envelope - this store owns detection payloads for serving
    int64_t     fact_sequence = 0; // the author's fact sequence
    std::string event_name;   // the event name
    Json_de     payload;      // the original payload (replay copy)
};

/// one operator decision (1093 op "state"; 'candidate' un-confirms).
/// Order: latest t wins; equal t (incl. 0 = the GCS had no fleet time)
/// falls back to the author's own sequence q, so one GCS's decisions
/// always apply in the order it made them.
struct WmDecision
{
    std::string target_ref; // target id OR a member detection id
    WmState     state = WmState::Candidate;
    double      fleet_ms = 0; // decision fleet ms (0 = none); latest wins
    std::string author_party; // the authoring GCS party (kept on resends
                            // by other GCSs - the permission gate is the
                            // trust boundary, owner decision 2026-10-01)
    int64_t     author_sequence = 0; // per-author sequence (tie-break)
};

/// one serves mark = a delivered event whose declaration carries
/// "serves": "<cls>"; its payload tid names the target it served. The
/// mark anchors like a decision (target id or member/tombstone id) and
/// pins the cluster to Served - the drop already happened, so it
/// overrides Confirmed at any t; only a LATER Dismissed decision (by t)
/// can set the state afterwards.
struct WmServesMark
{
    std::string id;            // envelope id - the dedupe key
    std::string target_ref;    // payload tid - anchors like tid_ref
    double      fleet_ms = 0;  // event fleet ms
    std::string source_party;  // envelope src (the serving unit)
    int64_t     fact_sequence = 0; // bus fact sequence - tie-break
};

/// confirmation policy kinds (pkg.confirm per class)
enum class WmPolicyKind { OperatorConfirm, Auto, KSourcesWithin, AutoWithVeto };

const char* wmPolicyKindName (WmPolicyKind k);  // the pkg/journal name

struct WmPolicy
{
    WmPolicyKind kind = WmPolicyKind::OperatorConfirm;
    int64_t      k = 1;        // k_sources_within: distinct srcs needed
    double       d_m = 0;      // k_sources_within: member->fused range
    double       min_conf = 0; // auto: confidence threshold (0 = always)
    double       s = 0;        // auto_with_veto: veto window, seconds
};

/// the instants the time-based rules evaluate against
struct WmClock
{
    double  now_fleet = 0;     // fleet ms "now" (0 = no fleet time)
    int     tq = 0;            // clock quality: 2 synced / 1 holdover / 0 never
    double  now_mono = 0;      // receiver monotonic ms (the local form)
};

/// parse one pkg.confirm entry; anything unreadable falls back to
/// operator_confirm (the declaration gate is the validator; a
/// hand-edited package must fail safe)
WmPolicy wmPolicyFromConfirm (const Json_de& entry);

/// one fused cluster in the world-model table
struct WmTarget
{
    std::string target_id;  // the earliest member's (t, id)
    std::string target_class;
    double      lat = 0;    // fused position (inverse-variance weighted)
    double      lng = 0;
    double      uncertainty_m = 0;  // >= WM_MIN_UNC_M
    double      confidence = 0;     // <= WM_CONF_MAX
    WmState     state = WmState::Candidate;
    /// which rule produced `state`: "operator" (a decision), "serves"
    /// (a serves mark), or the policy kind name. Feeds the
    /// "WM_STATE <tid> <st> by <rule>" journal line.
    std::string state_by = "operator_confirm";
    /// auto_with_veto only: the clock form the rule evaluated with -
    /// "fleet" when the node has usable fleet time, "local" otherwise.
    /// "" for every other policy/state.
    std::string veto_clock;
    std::vector<std::string> member_detection_ids; // detection ids
                                                   // sorted by (t, id)
    std::vector<std::string> member_sources; // distinct member sources,
                                             // sorted
    /// DE-0006: true until the cluster has converged (>=
    /// converge_min_members members spanning >= converge_min_span_s of
    /// fleet time). While coarse, uncertainty_m is floored at
    /// cfg.coarse_unc_m so consumers sizing a region by unc_m do not
    /// shrink around a not-yet-converged centre. Pure function of the
    /// member set - every node agrees.
    bool        coarse = true;
};

struct WmConfig
{
    double merge_min_m = WM_MERGE_MIN_M;
    double min_unc_m   = WM_MIN_UNC_M;
    /// DE-0006: convergence criteria for WmTarget.coarse and the unc_m
    /// floor; coarse_unc_m = 0 reports the raw fused unc always (the
    /// shared conformance vectors pin raw fusion)
    size_t converge_min_members = WM_CONVERGE_MIN_MEMBERS;
    double converge_min_span_s  = WM_CONVERGE_MIN_SPAN_S;
    double coarse_unc_m         = WM_COARSE_UNC_M;
};

/// the diff two consecutive tables produce (P4A-08 outputs)
/// Clusters are matched old -> new by shared MEMBERS, not by tid: a
/// late detection with an earlier (t, id) re-keys a target and a merge
/// absorbs one - both are updates of an existing target (previous_target_ids names
/// the old ids), never a second sys.target_new.
struct WmDiff
{
    struct StateChange { WmTarget target; WmState from; WmState to; };
    std::vector<WmTarget>    added;         // -> sys.target_new
    std::vector<WmTarget>    updated;       // -> sys.target_update
    std::vector<StateChange> stateChanged;  // -> sys.target_state
    std::vector<std::string> removed;       // tids gone from the table
                                            // (merged / re-keyed / capped)
    /// updated tid -> the previous tids it continues (re-key or merge);
    /// absent when the tid is unchanged
    std::map<std::string, std::vector<std::string>> previous_target_ids;
};

/// equirectangular distance, metres - symmetric, identical op order to
/// the TS twin
double wmDistM (double lat1, double lng1, double lat2, double lng2);

/// build a detection from a delivered envelope's payload + declaration
/// class; false when the payload is not a usable detection - or when it
/// names its own string "class" (e.g. detect.detected) that differs from
/// the declared one: a "person" target never fuses a car (owner decision
/// 2026-10-01). A payload without "class" (sdr.signal) counts as before.
/// B4-02: `accepted` (non-null) replaces the equality test with a
/// membership test against the declaration's label list - the target
/// class itself does not auto-qualify unless listed.
bool wmDetectionFromEvent (const Json_de& p, const std::string& id,
                           const std::string& src, double t,
                           const std::string& cls, WmDetection& out,
                           const std::vector<std::string>* accepted = nullptr);

/// cluster + fuse + apply decisions/serves/policies; the table is
/// sorted by tid.
/// `tombstones` (capped-away detections by id): a decision or serves
/// mark whose tid_ref is no longer a member attaches to the cluster its
/// tombstone would join (nearest member in reach, ties by tid) - a
/// decision outlives the detection it named.
/// `policies`: the per-class confirm policies (pkg.confirm). `clock`:
/// the instants auto_with_veto evaluates against. `serves`: the held
/// serves marks (events whose declaration carries "serves").
std::vector<WmTarget> wmCompute (const std::vector<WmDetection>& detections,
                                 const std::vector<WmDecision>& decisions,
                                 const WmConfig& cfg = WmConfig{},
                                 const std::map<std::string, WmDetection>*
                                     tombstones = nullptr,
                                 const std::map<std::string, WmPolicy>*
                                     policies = nullptr,
                                 const WmClock* clock = nullptr,
                                 const std::vector<WmServesMark>*
                                     serves = nullptr);

/// diff two tables (old -> new); see WmDiff for the event mapping
WmDiff wmDiff (const std::vector<WmTarget>& prev,
               const std::vector<WmTarget>& next);

/// the roster "wm" digest input: sorted tid:state:member_count lines
/// joined by ';' - both sides hash this exact string (SHA-256, first
/// 16 hex chars)
std::string wmDigestInput (const std::vector<WmTarget>& targets);

/// the detection-cap policy: beyond max, drop the oldest by (t, id) (t 0
/// last). A function of the set alone, so the kept set is the same on
/// every node; returns the ids to drop
std::vector<std::string> wmCapDropIds (const std::vector<WmDetection>& detections,
                                       size_t max);

/// the (t, id) order: t 0 (no fleet time) sorts after every real time
bool wmDetLess (const WmDetection& a, const WmDetection& b);

}
}
}
#endif
