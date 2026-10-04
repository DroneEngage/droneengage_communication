#ifndef DE_INST_H_
#define DE_INST_H_

/**
 * @file de_inst.hpp
 * @brief P4B-04 — template instantiation: the evaluation ctx plus the
 * pure pipeline that turns a compiled SvTemplate into a dynamic segment
 * (FC items + manifest rows + hash).
 *
 * This is the SAME logic the webclient twin
 * (src/js/core/mission/instantiate.ts) implements; both are pinned by the
 * shared conformance vectors
 *   src/js/core/mission/test/__fixtures__/inst_vectors.json
 * (synced here to src/test/fixtures/ by sync_fixtures.sh). The two must
 * agree line-for-line: same skip reasons, same error strings, same
 * canonical-JSON hash.
 *
 * Pipeline order (spec TASK-P4B-04 §Instantiation, errors journal the
 * named code, never FAULT):
 *   when        -> false => skip 'when'; expr error => skip 'when_error' (EXPR_ERR)
 *   once_per    -> key already used this run => skip 'once' (ONCE_SKIP)
 *   precheck[i] -> not true => skip 'precheck' (SKIP precheck <i>)
 *   approval    -> not 'auto' => skip 'approval' (APPROVAL_REQUIRED)
 *   gen         -> params evaluated (${…} against ctx), then geoGenerate;
 *                  any failure => error ('EXPR_ERR …' | 'GEN_ERR …')
 *   map         -> GenItem -> FcItem (Phase-1 encodings, 'here' = the
 *                  vehicle's position at instantiation per the P4B-03
 *                  SITL result, accept default 5 m), then post_items
 *   rows        -> 'gen.*' seq rows, each_point 'action' at_seq rows on
 *                  every generated wp/loiter, post_rows shifted behind
 *   hash        -> 'sha256:' + SHA-256 over the canonical JSON of items
 *
 * Pure helpers - no sockets, no globals, no clock. Every failure is a
 * result, never an exception.
 */

#include <set>
#include <string>
#include <vector>

#include "../sv_types.hpp"
#include "../expr/de_expr.hpp"

namespace de
{
namespace mission_supervisor
{
namespace inst
{

/// default waypoint acceptance radius (Phase-1 DEFAULT_ACCEPT_RADIUS)
constexpr double INST_DEFAULT_ACCEPT_M = 5;

/// MAVLink command/frame constants used by the Phase-1 encodings
constexpr int INST_MAV_CMD_NAV_WAYPOINT     = 16;
constexpr int INST_MAV_CMD_NAV_LOITER_TURNS = 18;
constexpr int INST_MAV_CMD_NAV_LOITER_TIME  = 19;
constexpr int INST_MAV_CMD_NAV_LAND         = 21;
constexpr int INST_MAV_CMD_NAV_TAKEOFF      = 22;
constexpr int INST_MAV_FRAME_GLOBAL_RELATIVE_ALT = 3;

/* ------------------------------------------------------------------ *
 *  Canonical JSON (TASK-02 contract: byte-exact with the TS twin)      *
 * ------------------------------------------------------------------ */

/// serialize a JSON value to its canonical string (sorted keys, no
/// whitespace, JS number/string semantics); never throws
std::string svCanonicalJson (const Json_de& v) noexcept;

/* ------------------------------------------------------------------ *
 *  Expression evaluation                                             *
 * ------------------------------------------------------------------ */

/// evaluate one template expression field: "${…}" fields use their inner
/// text; a bare string is evaluated as-is (validator belt). Returns the
/// evaluator result verbatim — callers map failures to journal codes.
expr::ExprResult svInstEvalTemplateExpr (const std::string& src,
                                         const Json_de& ctx) noexcept;

/// 'EXPR_ERR <code> <path>' — the journaled form of an expression failure
std::string svInstExprErr (const expr::ExprResult& r);

/// the target id an envelope names: payload "tid", else envelope "tgt"
std::string svInstEventTid (const Json_de& event);

/* ------------------------------------------------------------------ *
 *  once_per (spec §Trigger evaluation 2)                              *
 * ------------------------------------------------------------------ */

/// the dedup key an event trigger consumes:
///   TARGET -> "<mission>|target|<tid>"   (ctx.target.tid, else event.p.tid,
///                                        else event.tgt, else '')
///   EVENT  -> "<mission>|event|<eid>"    (the envelope id)
///   RUN    -> "<mission>|run"
/// "" when the trigger is not an event trigger or carries no once_per.
std::string svInstOnceKey (const SvTrigger& trig,
                           const std::string& mission,
                           const Json_de& ctx);

/* ------------------------------------------------------------------ *
 *  Trigger gate (shared by the nav core and the sensor lane, X3)       *
 * ------------------------------------------------------------------ */

enum class SvTrigGate
{
    PASS,
    WHEN_FALSE,     // `when` evaluated to a non-true value - silent skip
    WHEN_ERROR,     // expression error - journal EXPR_ERR
    ONCE_USED       // once_per key already consumed - journal ONCE_SKIP
};

struct SvTrigGateResult
{
    SvTrigGate  gate = SvTrigGate::PASS;
    /// 'EXPR_ERR <code> <path>' when gate == WHEN_ERROR
    std::string error;
    /// the once_per key ("" when the trigger carries none); a PASS
    /// caller consumes it on activation, an ONCE_USED caller journals it
    std::string once_key;
};

/// evaluate a trigger's `when` + `once_per` against ctx (used_once = the
/// run's consumed keys). Pure - the caller owns the key set and the
/// journal.
SvTrigGateResult svTriggerGate (const SvTrigger& trig,
                                const std::string& mission,
                                const Json_de& ctx,
                                const std::set<std::string>& used_once) noexcept;

/* ------------------------------------------------------------------ *
 *  GenItem -> FcItem (Phase-1 encodings)                              *
 * ------------------------------------------------------------------ */

/// one generated item ({k,pos,alt,p?,tag}) -> its FC mission item.
/// 'here' resolves to ctx.self.pos[0..1] (lat/lng 0 when unknown);
/// altitudes are relative; LAND altitude is 0. Never throws - a
/// malformed item yields a zeroed waypoint-shaped item (the generator
/// contract guarantees the shape upstream).
SvFcItem svInstGenToFc (const Json_de& gen_item, const Json_de& ctx) noexcept;

/// manifest kind of a generated item kind string ('gen.*')
std::string svInstGenKind (const std::string& gen_item_kind);

/// each_point actions anchor on the items MISSION_ITEM_REACHED reports
/// ('wp' | 'loiter_turns' | 'loiter_time')
bool svInstIsActionAnchor (const std::string& gen_item_kind);

/* ------------------------------------------------------------------ *
 *  The pipeline                                                      *
 * ------------------------------------------------------------------ */

struct SvInstResult
{
    bool        ok = false;
    /// 'when' | 'when_error' | 'once' | 'precheck' | 'approval'
    /// ("" on ok and on a hard error)
    std::string skip;
    /// the precheck index that failed (skip == 'precheck')
    int         index = -1;
    /// 'EXPR_ERR <code> <path>' | 'GEN_ERR <generator message>' - set on
    /// skip 'when_error'/'precheck'-expr failures and on hard errors
    std::string error;

    // ok path - the dynamic segment
    SvDynamicSegment segment;
    /// the once_per key this activation consumes ("" when none)
    std::string once_key;
    /// generator warnings (informational; journaled by the caller)
    std::vector<std::string> warnings;
    /// P4B-07 — peers horizontally near the climb-first transit; the
    /// caller journals "SEP_NEAR_AT_CLIMB <party>" per entry
    std::vector<std::string> near_at_climb;
};

/// instantiate one template against ctx - the pure core the executor
/// wraps (used_once keys are the caller's run state). Never throws:
/// every failure path returns a skip or an error result, matching the
/// journal outcomes of the spec.
SvInstResult svInstantiate (const std::string& mission,
                            const SvTemplate& tmpl,
                            const Json_de& ctx,
                            const std::set<std::string>& used_once) noexcept;

/* ------------------------------------------------------------------ *
 *  Injection (dynamic segment -> package)                            *
 * ------------------------------------------------------------------ */

/// P4B-04: register an instantiated segment in the package - appends the
/// items to fc_items, the segment-relative rows (rebased to the new
/// segment) to rows, and a synthetic SvMission covering them. The
/// segment's seqs are returned in `seg` (seg_start filled). Rebuilds the
/// package indexes. Deterministic: seg_start = fc_items.size()+1.
void svInjectDynamicSegment (SvPackage& pkg, SvDynamicSegment& seg);

/// serialize/parse the run-file form of a dynamic segment ({mis, ikey,
/// base, hash, ev, items:[{c,ft,mv}], rows:[manifest-row json]}). Rows
/// are segment-relative in the file, rebased on restore.
Json_de svDynamicSegmentToJson (const SvDynamicSegment& seg);
bool    svDynamicSegmentFromJson (const Json_de& j, SvDynamicSegment& out);

/// SvFcItem <-> the package wire form {c,ft,mv:[7]}
Json_de svFcItemToJson (const SvFcItem& item);
SvFcItem svFcItemFromJson (const Json_de& j);

}
}
}

#endif
