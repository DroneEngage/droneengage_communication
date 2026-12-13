#ifndef SV_TAKEOVER_H_
#define SV_TAKEOVER_H_

/**
 * @file sv_takeover.hpp
 * @brief TASK-P4B-06 — the sector progress + takeover state machine.
 *
 * CSvTakeover sits beside CSvAlloc and shares its wire envelopes:
 *
 *   sys.alloc.progress — lane progress. We publish it while OUR sector
 *   mission runs: a lane counts done once its second endpoint's
 *   MISSION_ITEM_REACHED arrives ("gen:" row steps are 'lane<k>_a' /
 *   'lane<k>_b'), throttled to one emit per 10 s per sector; the final
 *   emit carries complete:true.
 *
 *   sys.alloc.release — CSvAlloc already publishes it when a claim is
 *   lost; we publish it for every other non-completion sector end
 *   (handler rtl/land, operator stop, stuck/fault, activation abort),
 *   with the conservative done list and a reason string.
 *
 *   sys.alloc.claim   — a claim carrying part:'remaining' is a
 *   takeover claim. Rank-1 candidate claims immediately; rank r waits
 *   5·(r−1) s from the orphan's detection, cancelled by any seen claim.
 *   'remaining' beats a plain claim; among 'remaining' claims the
 *   lower party id wins — so our own claim loses us the mission if a
 *   lower party takes it.
 *
 * Orphans: a claimed sector is orphaned when its owner is roster-LOST
 * (peerLost, never on STALE) or when a valid release arrives — from the
 * owner itself or, via by_gcs, the P6-07 operator path (1094 wires in
 * later; the local 1094 release is not part of this task).
 *
 * The winner adopts the template: the 'takeover' command queued out of
 * onTick asks the supervisor to instantiate the original template with
 * the orphan's alloc preserved and gen.params.skip_lanes = done, then
 * journal "TAKEOVER <aid>:<index> lanes <n>" once it is activating.
 *
 * Pure rules (merge, ranking, delay, claim precedence, release
 * authorization) live in alloc_progress.cpp and are unit-tested
 * directly; this class owns only the tables, timers, and emissions.
 * NOT thread-safe — the supervisor calls it under the parts lock.
 */

#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
#include "../sv_types.hpp"
#include "sv_alloc.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{

/// what onTick wants the supervisor to run; the supervisor drains the
/// queue with takeCommands() and executes each under the same lock
struct SvTkoCommand
{
    std::string type;           // "publish" | "journal" | "activate" | "withdraw"
    std::string name;           // publish: envelope | journal: kind |
                                // withdraw: reason (empty = "claim lost")
    Json_de     payload;        // publish payload | journal msg | activate ctx
    Json_de     event;          // activate: the trigger event
    std::string instance_key;   // activate/withdraw: mission instance key
};

struct SvTakeoverHooks
{
    /// the sender (journal rows, claim/progress/release party field)
    std::function<std::string ()>                               self_party;
    /// flight mission capability — static units never claim/orphan
    std::function<bool ()>                                      flight_capable;
    /// our own server link is up - an isolated vehicle sees every peer
    /// LOST, so it neither orphans sectors nor claims takeovers then
    std::function<bool ()>                                      self_online;
    /// our position + flight posture snapshot:
    /// {pos:[lat,lng]|null, role, engine:"RUNNING"|"PAUSED"|...,
    /// mission:"NONE"|"ACTIVATING"|"ACTIVE"|"ENDING"|"CONTINGENCY",
    /// active:"<instance key>"|"", pause:"", stack:["<paused keys>"],
    /// op_ended:bool}
    std::function<Json_de ()>                                   posture;
    /// the fleet snapshot used for ranking — every non-LOST peer:
    /// [{party, role, act:"IDLE"|"ACTIVE"|..., pos:[lat,lng]|null,
    ///   stc:bool, lost:bool}]. Static units and LOST parties are
    /// struck here; STALE parties still rank.
    std::function<Json_de ()>                                   fleet;
    /// all allocation table states — claims, my_sector, phase/outcome,
    /// template — read from CSvAlloc; the takeover layer never owns
    /// the assignment itself
    std::function<const std::map<std::string, alloc::SvAllocState>& ()> alloc_states;
    /// the template that produced the orphaned sector — {id, role,
    /// precheck, gen_type, gen_params, alloc, end_state} as the package
    /// describes it; null when the aid is unknown locally
    std::function<Json_de (const std::string& aid)>             template_info;
    /// every generated lane of the orphaned sector in geometric order:
    /// [{id:<lane id>, a:[lat,lng], b:[lat,lng]}] — [] when the aid's
    /// geometry is unknown; ranking distances to the first lane not in
    /// `done` and the takeover's remaining-lane count both come from it
    std::function<Json_de (const std::string& aid, int index)>  sector_lanes;
    /// the lane count a sector carries under instance_key — -1 until
    /// the mission's generated rows are inspectable
    std::function<int (const std::string& instance_key)>        lane_count;
    /// a mission row's step text — used by progress to recognize
    /// 'gen:lane<k>_[ab]' items from MISSION_ITEM_REACHED sequences
    std::function<std::string (int seq)>                        row_step;
    /// does an expression evaluate for the local vehicle — precheck
    /// re-used verbatim so takeover candidates pass what the
    /// original bid required
    std::function<bool (const Json_de& expr)>                   expr_check;
    /// the active mission's instance key, or "" — posture covers the
    /// same ground; kept for the restore-path check convenience
    std::function<std::string ()>                               active_mission;
    /// outgoing envelopes ride the 4A bus; cmds carry journal/activate/
    /// withdraw instead so the supervisor can journal with its kinds
    std::function<void (const std::string& name,
                        const Json_de& payload)>                publish;
};

class CSvTakeover
{
    public:

        CSvTakeover () = default;

        void bind (const SvTakeoverHooks& h) { m_hooks = h; }

        // --- inputs -------------------------------------------------

        /// a sys.alloc.progress envelope from any party (ours included);
        /// `src` is the server-stamped sender - a claimant's own report
        /// may make our takeover moot (P4B-12)
        void noteProgress (const Json_de& p, const std::string& src,
                           const uint64_t now_ms = 0) noexcept;

        /// a sys.alloc.claim envelope — plain or part:'remaining'
        void noteClaim (const Json_de& p, const std::string& src) noexcept;

        /// a sys.alloc.release envelope; by_gcs marks the P6-07
        /// operator path, otherwise the release must come from the
        /// sector's claimed owner
        void noteRelease (const Json_de& p, const std::string& src,
                          bool by_gcs, uint64_t now_ms) noexcept;

        /// roster LOST — never STALE — orphans the party's sectors
        void onPeerLost (const std::string& party, uint64_t now_ms) noexcept;

        /// MP-0496: a 1094 rebind swapped `party` out of the binding -
        /// every sector it owned orphans at once with reason "replaced"
        /// (the GCS said so; no LOST wait). Same guards as onPeerLost:
        /// our own isolation is not a replacement, and a sector we are
        /// flying keeps flying as a de-facto orphan.
        void onPartyReplaced (const std::string& party,
                              uint64_t now_ms) noexcept;

        /// roster BACK — re-check our own sector's claims; a returning
        /// peer may have re-broadcast a takeover claim we missed
        void onPeerBack (const std::string& party, uint64_t now_ms) noexcept;

        /// P4B-12: our own comm line went offline -> online during a
        /// run - re-publish every own row's progress so the fleet sees
        /// what we flew while deaf; one forced digest per row per edge,
        /// complete preserved, throttle state untouched
        void onSelfOnline (uint64_t now_ms) noexcept;

        /// P2-11 restore — the same check for the persisted sector, and
        /// the persisted own-sector row for post-reboot progress
        void onSelfReturn (const Json_de& saved, uint64_t now_ms) noexcept;

        /// MISSION_ITEM_REACHED — the progress path; a no-op unless the
        /// row is a 'gen:lane<k>_[ab]' item of OUR active sector mission
        void onReached (int seq, uint64_t now_ms) noexcept;

        /// the 1 s sweep — orphan timers, own-sector end detection,
        /// throttled progress emissions, pending activation queue
        void onTick (uint64_t now_ms) noexcept;

        // --- outputs ------------------------------------------------

        /// drain the deferred command queue (publish/journal/activate/
        /// withdraw); empty while the supervisor isn't hooked up
        std::vector<SvTkoCommand> takeCommands () noexcept;

        /// the conservative unfinished-work snapshot for (aid, index):
        /// {party, done:[ids], total, t, complete} or null — done is
        /// merged across progress + our own lanes + a release's list
        Json_de sectorDone (const std::string& aid, int index) const noexcept;

        /// are we holding/awaiting an open orphan claim for (aid,index)
        bool orphanPending (const std::string& aid, int index) const noexcept;

        /// our own sector's instance key, or "" — the returning-owner
        /// check and the wire both need it
        std::string ownInstanceKey () const noexcept;

        /// run end / package unload — every sector dies with the package
        void reset () noexcept;

        // --- run persistence (P2-11) --------------------------------

        /// {"own":{...}|null, "progress":<table>} — small enough for
        /// the run file; ends_seen is deliberately NOT persisted: a
        /// lane whose first end flew pre-restart counts as not done,
        /// the conservative direction
        Json_de stateJson () const;
        void   restoreState (const Json_de& saved) noexcept;

    private:

        // one tracked sector, keyed "aid|index"
        struct Sector
        {
            std::string aid;
            int         index = -1;
            // claim state — the winning claim verbatim + its party
            Json_de     claim;
            std::string owner;
            // orphan bookkeeping
            bool        orphan      = false;
            std::string reason;                       // "lost" | release reason
            uint64_t    orphan_ms   = 0;
            bool        resolved    = false;          // adopted / nothing left
            int         self_rank   = 0;              // 0 = not a candidate
            bool        we_claimed  = false;          // our 'remaining' claim out
            bool        activated   = false;          // activate cmd emitted
            // P4B-12: every party seen in any sys.alloc.claim for this
            // sector this run - a moot report is trusted from claimants
            // only; not persisted (claims re-seen via catch-up)
            std::set<std::string> claimants;
            // the lanes done when WE claimed - the unactivated moot
            // segment baseline
            Json_de     claim_done  = Json_de::array();
        };

        // our own sector mission — progress emit + end detection
        struct Own
        {
            std::string aid;
            int         index = -1;
            std::string instance_key;
            bool        takeover = false;             // we claimed 'remaining'
            Json_de     inherited_done = Json_de::array();
            Json_de     own_done       = Json_de::array();
            std::map<int, int> ends_seen;             // lane -> a|b mask
            int         lane_count   = -1;            // lazy via lane_count()
            uint64_t    last_emit_ms = 0;
            bool        seen_active  = false;         // posture showed us active
            bool        emit_dirty   = false;
            bool        emitted_final = false;
            bool        ended         = false;        // release/complete done
        };

        static std::string keyOf (const std::string& aid, int index);

        Sector* sector (const std::string& aid, int index) noexcept;
        const Sector* sector (const std::string& aid, int index) const noexcept;
        Own*    ownByKey (const std::string& instance_key) noexcept;
        Own*    ownOfSector (const std::string& aid, int index) noexcept;

        /// (re)discover our sectors from the alloc states + our won
        /// claims; registered Own rows survive a sector's disappearance
        void syncOwn (uint64_t now_ms) noexcept;

        /// rank the fleet for this orphan; fills sec.self_rank, returns
        /// the full ordered candidate list
        std::vector<std::string> rankOrphan (Sector& sec) const noexcept;

        /// the orphan's remaining work: done set from progress ∪ the
        /// release's list ∪ our own report; lanes beyond 'total' count
        int remainingCount (const std::string& aid, int index,
                            const Json_de& done) const noexcept;

        /// the progress/release publish commands (queued, not called
        /// directly) — progress drops silently inside the 10 s window
        void emitProgress (Own& o, uint64_t now_ms, bool force) noexcept;
        /// the payload emitProgress and the self-online digest share -
        /// done = inherited ∪ own, sector total per the takeover rules
        Json_de progressPayload (Own& o, uint64_t now_ms,
                                 bool complete) noexcept;
        void emitRelease (const Own& o, const std::string& reason) noexcept;

        /// P4B-12: a claimant's report may moot our takeover - stands
        /// the activated Own down (TAKEOVER_MOOT + withdraw + a forced
        /// complete final emit) or resolves a claimed-not-activated
        /// sector; partial coverage does nothing
        void checkMoot (const std::string& aid, const int index,
                        const std::string& party, const Json_de& extra_done,
                        const uint64_t now_ms) noexcept;

        /// end-of-mission classification for one of our sectors —
        /// returns "" while alive, "skip" when the alloc layer already
        /// released (claim lost, or the P6-07 operator release), else
        /// the release reason, or "done" when the sector completed
        /// (final progress instead)
        std::string endReason (Own& o, const Json_de& posture) noexcept;

        /// the own-sector check: a foreign 'remaining' claim that wins
        /// over ours stands us down (SECTOR_TAKEN_OVER on our original
        /// sector; CLAIM_LOST on a takeover we held)
        void checkOwnClaim (const Sector& sec, uint64_t now_ms) noexcept;

        /// claim + adopt: publish 'remaining' claim, queue activate
        /// (or wait for the mission slot) and journal the takeover
        void claimOrphan (Sector& sec, uint64_t now_ms) noexcept;
        void adoptOrphan (Sector& sec, uint64_t now_ms) noexcept;

        /// mark the sector resolved — foreign claim seen or work gone
        void resolveOrphan (Sector& sec, const std::string& by) noexcept;

        /// a journal command; keeps the on-site lines terse
        void journal (const std::string& kind, const std::string& msg) noexcept;

        SvTakeoverHooks              m_hooks;
        Json_de                      m_progress = Json_de::object(); // [aid][index]
        std::map<std::string, Sector> m_sectors;
        std::map<std::string, Own>    m_own;      // instance_key -> state
        std::vector<SvTkoCommand>    m_cmds;
        uint64_t                     m_tko_seq = 0; // takeover event id suffix
};

}
}
#endif
