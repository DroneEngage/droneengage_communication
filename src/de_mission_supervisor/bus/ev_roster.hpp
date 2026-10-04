#ifndef EV_ROSTER_H_
#define EV_ROSTER_H_

/**
 * @file ev_roster.hpp
 * @brief P4A-07: CEvRoster - the fleet roster table + peer state machine.
 *
 * Pure bookkeeping - no sockets, no globals, no threads. The supervisor
 * feeds it validated 1092 "ms" payloads; it keeps {party -> entry,
 * rx_mono} and runs the alive -> stale -> lost -> alive ladder on the
 * local monotonic clock (CLOCK.md T1: roster aging never uses fleet or
 * wall time).
 *
 *   stale: no roster for 3 / hz seconds (hz = the peer's advertised
 *          rate, default sv_roster_hz 0.2 -> 15 s)
 *   lost:  no roster for max(sv_peer_lost_s, 2 x stale) (0.2 Hz -> 30 s)
 *   back:  a roster from a LOST peer flips it to ALIVE
 *
 * tick() and note() return the state transitions so the caller journals
 * them (ROSTER lines) and raises the local sys.peer_lost/sys.peer_back
 * events; transitions fire exactly once per state change.
 *
 * Acceptance (the same rule P4A-04 applies to 1090): v==1, non-empty
 * src, src == the server-stamped sd, same op hash, and - unless our own
 * engine is READY - the same run. In READY any run is accepted (peers
 * may already have theirs). Peers outside a non-empty binding (P4A-09)
 * are ignored.
 *
 * The roster is also an IEvRecipients source: it contributes every
 * non-lost peer of the run, and lost() keeps LOST parties out of the
 * bus's pending sets until they are back (P4A-05 catch-up runs on the
 * back edge).
 */

#include <algorithm>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
#include "ev_delivery.hpp"          // IEvRecipients

namespace de
{
namespace mission_supervisor
{
namespace bus
{

enum class EvPeerState { ALIVE = 0, STALE = 1, LOST = 2 };

/// one peer state change - tick()/note() hand these to the caller so
/// journaling and the sys.peer_* events stay in the supervisor
struct EvRosterTransition
{
    std::string  party_id;
    std::string  role;
    EvPeerState  from;
    EvPeerState  to;
};

/// P4B-07: one peer as the separation monitor / the bids' al_used
/// snapshot see it - the wire entry plus its age and ladder state
struct EvRosterPeerView
{
    const Json_de* entry  = nullptr;   // the wire ms, kept verbatim
    int64_t        age_ms = 0;
    EvPeerState    state  = EvPeerState::ALIVE;
};

class CEvRoster : public IEvRecipients
{
    public:
        /// default sv_roster_hz: one roster per 5 s - DE links are thin
        static constexpr double EV_ROSTER_HZ_DEFAULT = 0.2;

        /// own scope; peers are cleared only when the op hash changes -
        /// a run change keeps them (lost detection carries across START;
        /// expected() filters by each entry's run). `ready` (our engine
        /// is READY) relaxes the run filter to any run.
        void setScope (const std::string& oh, const std::string& run,
                       const std::string& self, const bool ready);
        /// lost is clamped to at least 2x the stale threshold
        void setRates (const double roster_hz, const int64_t lost_ms);
        /// lost threshold for a peer sending at our own rate
        int64_t lostMs () const { return lostMsFor(m_own_roster_hz); }
        /// P4A-09 binding: once known, peers outside it are ignored;
        /// an empty set means "no binding yet" (everyone counts)
        void setBinding (const std::set<std::string>& parties);
        void clear ();

        /// feed a wire "ms" payload + the stamped sender; returns the
        /// transitions it caused (LOST -> ALIVE "back", STALE -> ALIVE
        /// recovery). A rejected roster returns empty.
        std::vector<EvRosterTransition> note (const Json_de& ms,
                                              const std::string& sd,
                                              const int64_t rx_mono);
        /// heartbeat: applies the stale/lost thresholds, returns the
        /// transitions since the last call
        std::vector<EvRosterTransition> tick (const int64_t now_mono);

        /// the stored wire entry (nullptr when unknown)
        const Json_de* entry (const std::string& party) const;
        EvPeerState    state (const std::string& party) const;
        /// P4A-11: the newest rx stamp across every known peer (any
        /// state - a beacon counts as a roster message); -1 = none
        /// heard. Fleet comm_lost's "no bound peer heard" half.
        int64_t lastHeardMs () const;
        /// peers that are not LOST (a stale peer may still ack)
        std::vector<std::string> alive (const std::string& role = "") const;
        /// P4A-10: every known peer of `role`, any state - the "bound
        /// role" fallback a gate's n:"all" uses when the op has no
        /// deploy binding
        std::vector<std::string> parties (const std::string& role) const;
        size_t count (const std::string& role,
                      const EvPeerState st) const;
        size_t size () const { return m_peers.size(); }
        /// P4B-07: every known peer {entry, age, state} at `now`,
        /// party-sorted (the map order) - the freshness filter belongs
        /// to the caller (separation wants < 3 s, al_used wants !LOST)
        std::vector<EvRosterPeerView> peerViews (const int64_t now) const;

        // ------------- IEvRecipients (P4A-05 integration)
        /// every non-lost peer whose roster run matches
        void expected (const std::string& run,
                       std::set<std::string>& out) const override;
        bool lost (const std::string& party) const override;

    private:
        struct Peer
        {
            Json_de      entry;     // the wire ms, kept verbatim
            int64_t      rx_mono_ms = 0;
            EvPeerState  state = EvPeerState::ALIVE;
        };

        /// the peer reports our run (or we are READY / have none)
        bool inRun (const Peer& p) const;

        /// thresholds per sender rate: a peer advertises its own "hz" in
        /// the roster (a mixed-rate fleet must not mark a slow sender
        /// stale); entries without it (the bus beacon) use ours
        static int64_t staleMsFor (const double hz)
        { return (int64_t) (3000.0 / (hz > 0.0 ? hz : EV_ROSTER_HZ_DEFAULT)); }
        int64_t lostMsFor (const double hz) const
        { return std::max(m_lost_ms, 2 * staleMsFor(hz)); }
        double  peerHz (const Peer& p) const;

        std::string m_operation_hash;   // own op hash ("" = nothing valid)
        std::string m_run_id;
        std::string m_self_party_id;
        bool        m_engine_ready = false; // READY: any peer run ok
        double      m_own_roster_hz = EV_ROSTER_HZ_DEFAULT; // sv_roster_hz
        int64_t     m_lost_ms = 15000;  // sv_peer_lost_s
        std::set<std::string> m_binding;
        std::map<std::string, Peer> m_peers;
};

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_ROSTER_H_
