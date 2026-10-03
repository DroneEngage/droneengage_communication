#ifndef EV_FACTS_H_
#define EV_FACTS_H_

/**
 * @file ev_facts.hpp
 * @brief P4F-03: CEvFacts + CEvFactSync - the held-fact replay index and
 *  the fact-sync planner.
 *
 * CEvFacts keeps one replay copy of every sticky envelope this unit
 * holds, keyed by (src, fq): the fact-store dedupe lookup (a replayed
 * fact hours later is still a duplicate) and the responder's send list
 * both read it. Non-detection facts are capped like the evidence store
 * (SV_FACT bound 256); detection copies (tgt non-empty) follow the
 * world-model cap 20000 - the detection store stays the owner of
 * detection payloads, this index only carries the wire copy for replay.
 * The coverage ranges survive deliberately-forgotten facts (evicted /
 * tombstoned stay covered so the ranges never re-ask for them).
 *
 * CEvFactSync is the requester/responder state machine:
 *   requester: one responder at a time (live bound peers with fx != ours
 *              by fn descending, ties by party id, then known GCS
 *              parties), a 3 s answer window, wrap-around rounds with a
 *              10 s pause; a responder that answered sent:0 is not asked
 *              again while its fx is unchanged.
 *   responder: a per-requester replay queue paced at 10/s, then
 *              sys.facts.done; requests faster than 1/3 s from the same
 *              requester are dropped.
 *
 * Pure: no sockets, no globals, no supervisor types.
 */

#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
#include "ev_cover.hpp"
#include "ev_envelope.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{
namespace bus
{

/// spec bounds for the replay index
constexpr size_t EV_FACTS_MAX_NONDET = 256;
constexpr size_t EV_FACTS_MAX_DET    = 20000;

class CEvFacts
{
    public:
        /// record a held sticky envelope (e.st must be 1, fq >= 1);
        /// false on a malformed fact or a known (src,fq). The coverage
        /// set is updated either way a new fact arrives.
        bool note (const SvEvEnvelope& e);
        /// dedupe by envelope id (the fact-store check of P4F-03)
        bool known (const std::string& id) const;
        /// an already-covered (src,fq) - held or deliberately forgotten
        bool covered (const std::string& src, const int64_t fq) const;
        const CEvCover& cover () const { return m_cover; }
        Json_de haveJson () const { return m_cover.haveJson(); }
        /// every covered (src,fq) the requester's `have` lacks, in
        /// (src, fq) order - detection keys included; the caller resolves
        /// them via envOf / detIdOf
        std::vector<std::pair<std::string, int64_t>>
            missingFor (const EvCoverMap& have) const;
        /// the replay copy of a NON-detection fact (nullptr for
        /// detections, deliberately forgotten, or unknown)
        const SvEvEnvelope* envOf (const std::string& src,
                                   const int64_t fq) const;
        /// the envelope id of a DETECTION fact key (nullptr otherwise) -
        /// the payload resolves through the world-model store
        const std::string* detIdOf (const std::string& src,
                                    const int64_t fq) const;
        size_t size () const
        {
            return m_replay_by_src_fq.size() + m_detection_fact_ids.size();
        }
        void clear ();

        /// run-file persist: cover + the non-detection replay copies
        /// (detection envelopes rebuild from the world-model store)
        Json_de stateJson () const;
        void restoreState (const Json_de& j);

    private:
        void evictOverflow ();

        /// (src, fq) -> the replay copy (non-detection facts only)
        std::map<std::pair<std::string, int64_t>, SvEvEnvelope>
            m_replay_by_src_fq;
        /// (src, fq) -> the envelope id for detection facts - payloads
        /// stay in the world-model store (detections + tombstones)
        std::map<std::pair<std::string, int64_t>, std::string>
            m_detection_fact_ids;
        std::map<std::string, std::pair<std::string, int64_t>>
            m_fact_key_by_id;
        CEvCover m_cover;
        size_t   m_nondetection_count = 0;
        size_t   m_detection_count    = 0;
};


/// a peer as the planner sees it (built from roster entries / binding)
struct EvFactPeer
{
    std::string party_id;
    std::string fact_digest;        // advertised digest fx ("" = none)
    int64_t     fact_count = 0;     // advertised fact count fn
    bool        is_ground_station = false; // a bound GCS (never live)
};

class CEvFactSync
{
    public:
        /// requester: at most one request per responder per 3 s
        static constexpr int64_t REQ_LIMIT_MS   = 3000;
        /// an unanswered request yields to the next responder after 3 s
        static constexpr int64_t REQ_TIMEOUT_MS = 3000;
        /// pause between rounds while the digest still differs
        static constexpr int64_t ROUND_PAUSE_MS = 10000;
        /// responder: at most 10 replays/s per requester
        static constexpr int64_t SERVE_GAP_MS   = 100;

        // ----------------------------- requester side

        /// the responder to ask now, "" to wait. peers carry the latest
        /// roster fx/fn; my_fx is our own digest. A responder that
        /// answered sent:0 is skipped until its fx changes.
        std::string nextResponder (const std::vector<EvFactPeer>& peers,
                                   const std::string& my_fx,
                                   const int64_t now);
        /// the request just went out (also the per-responder rate mark);
        /// `fx` is the responder's advertised coverage - a sent:0 done
        /// pins it so the responder is not re-asked while it stands
        void noteRequested (const std::string& responder,
                            const std::string& fx,
                            const int64_t now);
        /// sys.facts.done received from `responder`
        void noteDone (const std::string& responder, const int64_t sent,
                       const int64_t now);
        /// true when a request to `responder` is allowed now
        bool requestDue (const std::string& responder,
                         const int64_t now) const;
        /// a responder left the binding / roster - forget its marks
        void dropPeer (const std::string& party);

        // ----------------------------- responder side

        /// true = drop: `requester` asked again inside REQ_LIMIT_MS
        /// (the caller journals BUS_DROP rate)
        bool requestSpam (const std::string& requester,
                          const int64_t now);
        /// enqueue the replays for `requester` (already rl-stamped)
        void queueServe (const std::string& requester,
                         std::vector<SvEvEnvelope>&& envs);
        /// one replay due now, paced 10/s per requester
        bool pollServe (const int64_t now, std::string& party,
                        SvEvEnvelope& out);
        /// when a requester's queue drains: the sent count for
        /// sys.facts.done, -1 when nothing was ever queued
        int64_t serveDone (const std::string& party);
        /// every requester with a serve entry (drained or not)
        std::vector<std::string> serveParties () const;
        bool serving () const;

        void clear ();

    private:
        struct Asked { int64_t asked_at_ms = 0; std::string fact_digest; };
        struct Serve { std::deque<SvEvEnvelope> replay_queue;
                       int64_t sent_count = 0; int64_t last_sent_ms = 0; };

        std::map<std::string, Asked>      m_asked_by_responder;
        /// responder -> the fx it advertised when it last answered us;
        /// sent:0 makes it ineligible while the digest stands
        std::map<std::string, std::string> m_done_digest_by_responder;
        std::string  m_current_responder;         // request in flight
        /// responders asked and unanswered this round - a timeout moves
        /// to the next candidate instead of re-asking the silent one
        std::set<std::string>               m_tried_this_round;
        int64_t      m_current_asked_at_ms = 0;
        int64_t      m_round_pause_until_ms = 0;
        std::map<std::string, Serve>   m_serve_by_requester;
        std::map<std::string, int64_t> m_last_request_ms; // requester ->
                                                        // last rx
};

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_FACTS_H_
