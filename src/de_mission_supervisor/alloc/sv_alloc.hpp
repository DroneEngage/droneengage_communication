#ifndef SV_ALLOC_H
#define SV_ALLOC_H

/**
 * sv_alloc.hpp — P4B-05: the per-aid allocation state machine.
 *
 * One allocation instance (`aid`) is created when a dynamic template with
 * `allocate` fires (the supervisor emits ALLOC_BEGIN with the aid and the
 * trigger event). The instance then walks:
 *
 *     BIDDING → (assign accepted) → CLAIMED → ACTIVE → DONE
 *             → (fallback assign)  → CLAIMED → ...
 *             → DONE  (not_selected | lost | error | stalled)
 *
 * The class is transport-free: all bus traffic goes out through the
 * `publish` hook, all activation goes through the `activate`/`withdraw`
 * hooks, all facts go through `journal`. The supervisor binds the hooks
 * under m_lock; every entry point returns commands to run after the lock
 * (same pattern as the facts requester).
 *
 * Wire (1090 envelope names, broadcast to the fleet binding):
 *   sys.alloc.bid     {aid, party, pos, bat, cur_prio, idle, t}
 *   sys.alloc.assign  {aid, prec, coord, bidset, bidset_hash, region,
 *                      sectors:[{index, poly, party, layer, layer_alt}]}
 *   sys.alloc.claim   {aid, index, party, bidset_hash}
 *                       + part:"remaining" on a P4B-06 takeover claim
 *   sys.alloc.release {aid, index, party, done, reason}   (P4B-06 fields)
 *   sys.alloc.progress {aid, index, party, done, total, t, complete?}
 *                       (P4B-06: CSvTakeover emits; never consumed here)
 */

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"

#include "../sv_commands.hpp"

namespace de
{
namespace mission_supervisor
{
namespace alloc
{

/// Lifecycle of one allocation instance.
enum class SvAllocPhase
{
    BIDDING,        ///< collecting bids; waiting for an assign
    CLAIMED,        ///< we claimed a sector; activation pending/retrying
    ACTIVE,         ///< our sector mission is the active mission
    DONE            ///< terminal: outcome holds "not_selected"|"lost"|"error"|"done"
};

struct SvAllocState
{
    std::string aid;
    std::string mission_id;
    /// `mid|eid` — the instance key; also the dynamic-segment mission_id.
    std::string instance_key;
    Json_de     event;            ///< the trigger event (alloc ctx + once_per eid)
    Json_de     spec;             ///< the template's `allocate` object

    uint64_t    begin_ms   = 0;   ///< first bid seen (our own) — deadline base
    bool        own_bid    = false;

    /// party → the raw bid payload {party,pos,bat,cur_prio,idle}
    std::map<std::string, Json_de> bids;

    bool        assign_seen      = false;
    Json_de     assign;           ///< the accepted assign payload
    int         assign_prec      = -1;
    uint64_t    assign_accept_ms = 0;
    /// the FIRST accept stamps the 3 s replacement window - a higher-prec
    /// assign only replaces within it and before the sector has started
    uint64_t    assign_first_ms  = 0;
    bool        coord_published  = false;  ///< coordinator shot taken (or declined)
    /// GL-0029: bid count the last ALLOC_WAIT journal was emitted for
    /// while the expected-bidder deadline was deferred (-1 = none yet)
    int         wait_logged_n    = -1;

    /// sector index → last claim seen (for conflict resolution)
    std::map<int, Json_de> claims;

    int         my_sector      = -1;
    bool        claimed        = false;
    bool        sector_started = false;
    Json_de     alloc_ctx;        ///< {sector,index,n,layer,layer_alt} for retries
    /// P4F-05 (D7): the approved kind the trigger carried into the bid
    /// ("launch"/"launch_grant") - the claim's activation re-entry keeps
    /// it so a granted launch never raises the same approval twice
    std::string ak;

    SvAllocPhase phase = SvAllocPhase::BIDDING;
    std::string  outcome;         ///< terminal note (phase == DONE)

    int         activate_attempts = 0;
    uint64_t    last_activate_ms  = 0;
};

/// Host bindings — every hook is invoked while the caller holds m_lock.
struct SvAllocHooks
{
    /// inst ctx for the spec expressions: {event,target,self,op:{area,params}}
    std::function<Json_de (const Json_de& event)>               inst_ctx;
    /// the package's shared alt_layers {base, step}
    std::function<Json_de ()>                                   alt_layers;
    /// P4B-07: the op's reserved altitude layers (the roles' `layer`
    /// claims) - the package's reserved_layers verbatim
    std::function<Json_de ()>                                   reserved;
    /// P4B-07: the altitude layers this unit's roster snapshot sees in
    /// use - every non-LOST peer's `al` >= 0; rides the own bid so all
    /// coordinators run the assignment on the same input
    std::function<Json_de ()>                                   al_used;
    /// fleet-synchronised clock for the bid `t` field
    std::function<int64_t ()>                                   now_fleet_ms;
    /// broadcast a system envelope to the fleet binding
    std::function<void (const std::string& name,
                        const Json_de& payload)>                publish;
    std::function<void (const std::string& kind,
                        const std::string& text)>               journal;
    /// start the sector mission: (mission_id, trigger event, alloc ctx,
    /// approved kind) — returns the core's command batch the caller
    /// appends to its own. `ak` carries the P4F-05 approval kind through.
    std::function<std::vector<SvCommand> (const std::string& mission_id,
                        const Json_de& event,
                        const Json_de& alloc_ctx,
                        const std::string& ak)>                 activate;
    /// end our sector mission cleanly (its end_state) after a lost claim
    std::function<std::vector<SvCommand> (const std::string& instance_key)> withdraw;
    /// CSupervisorCore::activeMissionId()
    std::function<std::string ()>                               active_mission;
    /// true while an operator approval for the mission is still pending -
    /// the activation retry budget must not burn while a human decides
    std::function<bool (const std::string& mission_id)>         approval_pending;
    /// this unit's party id
    std::function<std::string ()>                               self_party;
    /// false for static units / roles without flight missions (S15)
    std::function<bool ()>                                      flight_capable;
    /// P4B-06: the takeover layer's conservative done snapshot for the
    /// sector being released - {done:[lane ids]} or null; merged into
    /// the release payload so the fleet inherits the real coverage
    std::function<Json_de (const std::string& aid, int index)>  sector_done;
};

class CSvAlloc
{
public:
    CSvAlloc () = default;
    void bind (const SvAllocHooks& hooks) { m_hooks = hooks; }

    /**
     * The trigger re-emitted an allocation begin for (mission_id, event).
     * Idempotent: a second begin for an existing aid is ignored (the
     * when/once gates already passed once).
     */
    void onBegin (const std::string& aid,
                  const std::string& mission_id,
                  const Json_de& event,
                  const Json_de& alloc_spec,
                  int cur_prio, bool idle, uint64_t now_ms,
                  std::vector<SvCommand>& cmds,
                  const std::string& approved_kind = std::string());

    /// A sys.alloc.* envelope arrived (already deduped/self-echoed by the bus).
    void onEnvelope (const std::string& name, const Json_de& payload,
                     uint64_t now_ms, std::vector<SvCommand>& cmds);

    /// Coordinator deadlines, the deterministic fallback, activation retries.
    void onTick (uint64_t now_ms, std::vector<SvCommand>& cmds);

    /// P6-07: the 1094 {a:"release"} operator input on the sector owner -
    /// handled exactly like a lost claim with no winner: the real
    /// sys.alloc.release goes out (reason "operator", done from the
    /// takeover snapshot), the sector mission withdraws through its
    /// end_state, and the state parks DONE/"released" so activation
    /// retries stop (and the takeover layer never re-releases it).
    /// Returns false when this unit does not hold (aid, index).
    bool releaseSector (const std::string& aid, int index,
                        uint64_t now_ms, std::vector<SvCommand>& cmds);

    /// run end / package unload — every allocation dies with the package
    void reset ();

    /**
     * MP-0440 (D13): the live allocation table for the run file. Mono
     * stamps persist as ages (now_ms - t) so a reboot folds the downtime
     * into them - the same convention as the run file's rs_age_s; a
     * deadline that passed while down fires at once on the next tick.
     */
    Json_de stateJson (uint64_t now_ms) const;
    /// rebuild the table from stateJson() output (clears first; no
    /// hooks fire - the restored rows resume through onTick). down_ms
    /// is the reboot downtime, counted toward every stamp (DE-0195)
    void restoreState (const Json_de& saved, uint64_t now_ms,
                       uint64_t down_ms = 0);

    /// P4B-07: the altitude layer our ACTIVE allocation holds (-1 =
    /// none) - the roster "al" field reports it while the sector flies
    int activeLayer () const;

    /// read-only view for status/tests
    const std::map<std::string, SvAllocState>& states () const { return m_states; }

private:
    SvAllocState* find (const std::string& aid);
    void onBid (SvAllocState* st, const Json_de& p);
    void onAssign (SvAllocState& st, const Json_de& p,
                   uint64_t now_ms, std::vector<SvCommand>& cmds);
    void onClaim (SvAllocState& st, const Json_de& p,
                  uint64_t now_ms, std::vector<SvCommand>& cmds);
    void onRelease (SvAllocState& st, const Json_de& p);
    void acceptAssign (SvAllocState& st, const Json_de& p,
                       uint64_t now_ms, std::vector<SvCommand>& cmds);
    void loseClaim (SvAllocState& st, const std::string& winner,
                    uint64_t now_ms, std::vector<SvCommand>& cmds);
    /// P4B-06: the sys.alloc.release emit - {aid,index,party,done,
    /// reason}; done rides the takeover layer's conservative snapshot
    void publishRelease (const SvAllocState& st,
                         const std::string& reason) const;
    /// evaluate region/clip, run svAllocAssign; empty Json on failure.
    Json_de runAssign (SvAllocState& st, std::string& error_out);
    void evalRegion (SvAllocState& st, Json_de& region_out,
                     Json_de& clip_out, std::string& error_out) const;
    void sendOwnBid (SvAllocState& st, int cur_prio, bool idle);
    int  bidWindowMs (const SvAllocState& st) const;
    /// GL-0029: spec.expect_bidders — how many bids complete the set (0=off)
    int  expectedBidders (const SvAllocState& st) const;
    /// GL-0029: spec.bid_cap_s in ms — the bounded cap on waiting for the
    /// expected bidders, absolute from begin (default max(2w, w+10 s))
    int  bidCapMs (const SvAllocState& st) const;
    void mergeOrphans (SvAllocState& st, uint64_t now_ms,
                       std::vector<SvCommand>& cmds);
    void pruneStates (uint64_t now_ms);
    void journalLine (const std::string& kind, const std::string& text) const;

    SvAllocHooks m_hooks;
    std::map<std::string, SvAllocState> m_states;     // aid -> state
    /// envelopes that arrived before their aid's ALLOC_BEGIN (out-of-order
    /// bus delivery); merged into the state when it is created.
    std::map<std::string, std::vector<Json_de>> m_orphans;
};

} // namespace alloc
} // namespace mission_supervisor
} // namespace de

#endif // SV_ALLOC_H
