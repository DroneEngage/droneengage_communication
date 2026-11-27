#ifndef DE_CAPABILITY_REGISTRY_H_
#define DE_CAPABILITY_REGISTRY_H_

/**
 * @file de_capability_registry.hpp
 * @brief Phase-3 per-unit capability registry (TASK-P3-02).
 *
 * Collects module adverts (MODULE_CAPABILITIES 6542) into a registry keyed
 * by namespace, mirrors live MODULE_STATE (6545) values, and reports
 * full/delta views to the GCS over UNIT_CAPABILITIES (1089).
 *
 * The class is deliberately self-contained: all outbound traffic goes
 * through the three injected callbacks (fn_sendRequest / fn_sendGcs /
 * fn_warnGcs) which CUavosModulesManager wires to the real transports.
 * Unit tests install their own recorders, so this file compiles into the
 * standalone test binary with only de_common's cap_schema.
 *
 * Threading: every public entry point takes m_lock. Time is injected
 * (now_ms parameters) so tests control the retry/coalescing clocks.
 */

#include <functional>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace comm
{

/** One advertised namespace. ch is the module-wide advert hash. */
struct CapabilityEntry
{
    std::string module_id;
    std::string ns;
    std::string ch;
    std::string advert_str;     // advert exactly as received (never re-serialized)
    Json_de     advert;         // parsed form (for queries + GCS report)
    uint64_t    t_received_ms = 0;
};

class CCapabilityRegistry
{
    public:
        static CCapabilityRegistry& getInstance()
        {
            static CCapabilityRegistry instance;
            return instance;
        }

    public:

        // --------------------------------------------------------------
        // inputs - called by CUavosModulesManager / the andruav parser
        // --------------------------------------------------------------

        /// Module ID message seen (registration or refresh). Reads "ch" from
        /// msg_cmd; a new/changed hash schedules a 6542 {r:true} fetch.
        void onModuleId      (const std::string& module_id, const Json_de& msg_cmd, uint64_t now_ms);

        /// 6542 advert push/reply from a module.
        void onModuleCaps    (const std::string& module_id, const Json_de& ms, uint64_t now_ms);

        /// 6545 {ns, s, full} state update - accepted only from the ns owner.
        void onModuleState   (const std::string& module_id, const Json_de& ms);

        /// module declared dead: drop its entries, state and pending fetches.
        void onModuleRemoved (const std::string& module_id);

        /// 1089 {r:true} from a GCS: answer with the full snapshot.
        void onGcsRequest    (const std::string& target_party_id);

        /// unit (re)registered on the comm server: push the full snapshot.
        void onServerConnected ();

        /// periodic tick (scheduler, ~1 s): fetch retries + state flush.
        void tick            (uint64_t now_ms);

        // --------------------------------------------------------------
        // query API - consumed by the Supervisor (P3-03)
        // --------------------------------------------------------------
        bool                     hasAction   (const std::string& ns, const std::string& act) const;
        Json_de                  advertOf    (const std::string& ns) const;   // advert object; null when absent
        Json_de                  stateOf     (const std::string& ns) const;   // state object; null when absent
        std::vector<std::string> namespaces  () const;
        std::string              ownerModule (const std::string& ns) const;   // "" when absent
        /// MP-0215: resolve a possibly cam-scoped namespace family
        /// (`base_ns` or `base_ns_<cam_id>`) to the concrete namespace -
        /// a registered `base_ns` wins directly (a `cam` on it is an
        /// ordinary param, not a pin - DE-0330); only when `base_ns` is
        /// absent does the family name resolve: a non-empty `cam` picks
        /// the member whose live/advertised cam_id matches, an empty
        /// `cam` picks the family's sole member. "" = none/ambiguous.
        std::string              resolveCamNamespace (const std::string& base_ns,
                                                      const std::string& cam) const;
        /// MP-0215: owner module a locally forwarded event on `ns` goes to
        /// ("" = none) - a bare "perceive" with a non-empty `cam` resolves
        /// via camPinnedMember only; otherwise the namespace owner,
        /// falling back to the perceive family's sole member.
        std::string              eventOwnerModule (const std::string& ns,
                                                   const std::string& cam) const;
        /// module sent a `ch` (owns an entry or a fetch is pending) - a
        /// Phase-3 module; legacy modules report false (P3-03 requires check)
        bool                     moduleAdvertised (const std::string& module_id) const;
        /// cam_id -> module ids claiming it (camera-module channel actions
        /// carry a "cam_id" machine field, CA-0030)
        std::map<std::string, std::set<std::string>> cameraIdOwners () const;
        /// sole camera module a CAMERA_OVERLAY_ACTION should be forwarded
        /// to (CA-0031). "" = keep subscription fan-out: the overlay target
        /// `t` is empty, unknown, claimed by more than one module (a
        /// duplicate claim is a misconfig already warned at ingest - fan-out
        /// is safer than picking an arbitrary owner), or the sender is not
        /// a module (GCS-originated overlays are not cam_id-addressed).
        std::string cameraOverlayRouteModule (const std::string& overlay_target,
                                              bool module_sourced) const;

        // --------------------------------------------------------------
        // outbound plumbing - wired by CUavosModulesManager, replaced by tests
        // --------------------------------------------------------------
        /// send one 6542 {r:true} fetch to a module
        std::function<void(const std::string& module_id)>        fn_sendRequest;
        /// send one 1089 report to a GCS ("" = all GCS)
        std::function<void(const std::string& target, const Json_de& ms)> fn_sendGcs;
        /// surface a registry warning to the GCS
        std::function<void(const std::string& text)>             fn_warnGcs;

        /// drop everything (tests / shutdown)
        void reset ();

    private:
        CCapabilityRegistry() = default;

        struct PendingFetch
        {
            std::string ch;             // hash we are expecting
            int         tries = 0;
            uint64_t    next_ms = 0;    // next attempt time
        };

        void        scheduleFetch      (const std::string& module_id, const std::string& ch, uint64_t now_ms);
        void        flushCapsDelta     (const std::string& target_party_id);
        Json_de     capsEntryReport    (const CapabilityEntry& e) const;
        static bool advertHashMatches  (const Json_de& ms, std::string& expected_ch);
        /// the `base_ns`-family member (incl. the bare entry) whose
        /// namespace name or live/advertised cam_id matches the `cam` pin
        /// - "" = none; used by eventOwnerModule and by
        /// resolveCamNamespace when the bare namespace is absent
        std::string camPinnedMember    (const std::string& base_ns,
                                        const std::string& cam) const;

        std::map<std::string, CapabilityEntry> m_entries;      // by ns
        std::map<std::string, Json_de>         m_state;        // merged state by ns
        std::map<std::string, PendingFetch>    m_pending;      // fetches by module_id
        /// last advert hash processed per module, accepted or not. Without
        /// it a module whose adverts were all refused (invalid, or the ns
        /// is owned by another module) is re-fetched - and re-warned about -
        /// on every periodic ID message.
        std::map<std::string, std::string>     m_seen_ch;      // by module_id
        /// namespaces refused per module because another module owned them.
        /// When an owner dies only these modules are re-fetched.
        std::map<std::string, std::set<std::string>> m_clash_refused;   // by module_id
        /// cam_id -> module_id -> first "ns.channel" resource claiming it
        /// (CA-0030). A claim by a second module - or by several resources
        /// inside one module's advert set - warns the GCS; unlike the
        /// namespace clash nothing is refused, the entries still land.
        std::map<std::string, std::map<std::string, std::string>> m_cam_claimants;

        Json_de  m_caps_delta  = Json_de::object();  // ns -> entry | null (removed)
        Json_de  m_state_delta = Json_de::object();  // ns -> changed keys
        uint64_t m_last_state_send_ms = 0;

        mutable std::mutex m_lock;
};

} // namespace comm
} // namespace de

#endif // DE_CAPABILITY_REGISTRY_H_
