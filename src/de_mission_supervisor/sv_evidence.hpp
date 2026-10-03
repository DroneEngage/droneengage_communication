#ifndef SV_EVIDENCE_H_
#define SV_EVIDENCE_H_

/**
 * @file sv_evidence.hpp
 * @brief TASK-P4F-02: the fact store - the supervisor's evidence for
 *  gates and (later) P4A-10 condition terms / P4B expressions.
 *
 * Phase 2 kept a bare std::set of latched event names (D5). Sticky
 * facts need more: the payload is kept, sources are tracked, a fact can
 * be filtered by age and it survives a reboot. Every accepted event is
 * recorded here; sticky ones (fleet.event_sticky, or a target detection)
 * keep their payload for the run while TTL events keep source evidence
 * only (no payload - same semantics as the old latch, bounded memory).
 *
 * Pure: no sockets, no files, no wall clock. The caller feeds monotonic
 * ms and journals what the AddResult reports.
 */

#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{

/// sources kept per event name (spec bound: 16)
constexpr int SV_FACT_MAX_SOURCES = 16;
/// non-detection sticky facts per run (spec bound: 256)
constexpr int SV_FACT_MAX_GLOBAL = 256;
/// sticky payload cap - the bus drops bigger payloads with BUS_DROP,
/// the store refuses them too so a replayed/forged fact cannot grow it
constexpr size_t SV_FACT_PAYLOAD_MAX = 2048;


/**
 * @brief one recorded occurrence of an event. `t` is the event's fleet
 *  ms (0 = none - sorts last in the newest-first order). `sticky` marks
 *  a fact (persist:'run' or a detection); `detection` marks a target
 *  event (its payload is owned by the world model, not kept here -
 *  the entry only records src/t for gates and barriers). `age_unknown`
 *  marks a fact restored across a reboot: it satisfies an unconstrained
 *  gate but never an age-constrained one.
 */
struct SvFact
{
    std::string id;             // envelope uuid; "" on legacy paths
    std::string name;
    std::string source_party;   // originating party id (wire "sd")
    std::string role;           // src's op role ("" when unknown / GCS)
    int64_t     fleet_time_ms = 0; // wire "t"; 0 = none
    std::string payload_json;   // canonical JSON payload - sticky only
    int64_t     age_at_rx_ms = 0; // envelope "age" at receipt (sender ms)
    int64_t     rx_mono_ms = 0;   // our monotonic ms at receipt
    int64_t     fact_sequence = 0;  // P4F-03: the author's fact sequence
                                  // (wire "fq"; 0 = none / legacy path)
    bool        sticky = false;
    bool        detection = false;
    bool        age_unknown = false;
};


/**
 * @brief the per-run evidence store:
 *   seen[name] -> map<src -> SvFact>   (latest per src by (t,id))
 *
 * "latest" order: greater t is newer; t == 0 is older than any stamped
 * event; a tie on t is broken by id (bigger wins). An arrival that is
 * not strictly newer is ignored - any arrival permutation converges to
 * the same fact()/facts() result.
 */
class CSvEvidence
{
    public:

        /// what add() did - the caller turns drop reasons into FACT_DROP
        /// journal lines (the store itself is silent).
        struct AddResult
        {
            bool stored = false;            // the fact was (re)placed
            bool updated = false;           // ... replacing an older one
            std::vector<std::string> drops; // FACT_DROP reasons
        };

        /// record one accepted event. Sticky facts keep payload_json;
        /// signal entries keep the (name,src) presence only.
        AddResult add (const SvFact& f);

        void clear () { m_facts_by_name.clear(); m_sticky_count = 0; m_sticky_payload_bytes = 0; }

        /// Phase-2 semantic, unchanged: the event was seen this run.
        bool isLatched (const std::string& name) const
        {
            return m_facts_by_name.find(name) != m_facts_by_name.end();
        }

        /// P4F-01/02: is a fact fresh enough to count? True when any
        /// sticky entry has
        ///   age_at_rx + (now_mono - rx_mono) <= max_age_s * 1000.
        /// A name with only signal entries (TTL - the validator forbids
        /// max_age_s there) falls back to the plain latch.
        bool isLatched (const std::string& name, const int64_t max_age_s,
                        const int64_t now_mono_ms) const;

        /// the newest entry over all sources (nullptr when the name was
        /// never seen). A sticky entry carries its payload; a signal
        /// entry returns with an empty payload_json.
        const SvFact* fact (const std::string& name) const;

        /// all entries of a name (<= SV_FACT_MAX_SOURCES), newest first -
        /// the input of {event, from, n} barriers and ctx.facts()
        std::vector<const SvFact*> facts (const std::string& name) const;

        /// P4A-10: how many distinct sources of role `role` fired `name`
        /// (role "" counts all). max_age_s > 0 counts only fresh-enough
        /// entries (age_unknown never counts).
        size_t distinctSources (const std::string& name,
                                const std::string& role,
                                const int64_t max_age_s,
                                const int64_t now_mono_ms) const;

        /// does `name` have at least one sticky entry? (a fact exists -
        /// distinct from isLatched which is true for signals too)
        bool hasFact (const std::string& name) const;

        /// P4F-03: an envelope id the store already holds (the bus's
        /// fact dedupe check - a replay hours later is still a dup)
        bool hasId (const std::string& id) const;

        /// P4F-03: every held sticky fact (for the replay index rebuild
        /// after a restore)
        std::vector<SvFact> stickyFacts () const;

        /// ms-age of the freshest sticky entry of `name`; -1 when none.
        /// Used for the FACT_STALE journal (the age that failed a gate).
        int64_t freshestAgeMs (const std::string& name,
                               const int64_t now_mono_ms) const;

        /// 1087 status: {n, bytes} of the sticky entries (payload bytes)
        inline size_t stickyCount () const { return m_sticky_count; }
        inline size_t stickyBytes () const { return m_sticky_payload_bytes; }

        // ---------------- persistence (run file "evidence" block)

        /// {"v":1,"boot":<boot id>,"mono":<now>,"facts":[...]} - sticky
        /// entries only; each fact carries its age AT WRITE so a new
        /// boot can mark it age_unknown.
        Json_de serializeFacts (const std::string& boot_id,
                                const int64_t now_mono_ms) const;

        struct RestoreResult { int restored_count = 0; int unknown_age_count = 0; };
        /// load the "evidence" block of the saved run. `same_boot` false
        /// (a different boot_id, or a missing block) marks every fact
        /// age_unknown with its last-known age frozen. A run mismatch or
        /// a missing/malformed block restores nothing.
        RestoreResult restoreFacts (const Json_de& evidence,
                                    const bool same_boot,
                                    const int64_t now_mono_ms);

        /// run-file upgrade path: the saved "latched" name list from a
        /// pre-P4F file becomes entries (no payload, age_unknown) so a
        /// restored run keeps its gates. `sticky_pred` marks the names
        /// the package declares sticky.
        int restoreLegacyLatched (const std::vector<std::string>& names,
                                  const std::string& src,
                                  const std::function<bool(const std::string&)>& sticky_pred,
                                  const int64_t now_mono_ms);

    protected:

        /// newest-first compare: (t desc, src asc, id desc); t == 0 last
        static bool newerKey (const SvFact& a, const SvFact& b);
        /// a strictly newer arrival replaces; equal is a duplicate
        static bool isNewer (const SvFact& a, const SvFact& b);

        /// drop the oldest entry of `name`'s source map, record the drop
        void evictOldestSource (const std::string& name,
                                std::vector<std::string>& drops);
        /// drop the globally-oldest non-detection sticky entry
        void evictOldestSticky (std::vector<std::string>& drops);

        static int64_t factAgeMs (const SvFact& f, const int64_t now_mono_ms)
        {
            return f.age_at_rx_ms + (now_mono_ms - f.rx_mono_ms);
        }

        /// the per-name source maps
        std::map<std::string, std::map<std::string, SvFact>> m_facts_by_name;
        size_t m_sticky_count = 0;          // non-detection sticky entries
        size_t m_sticky_payload_bytes = 0;  // their payload_json bytes
};

}
}

#endif
