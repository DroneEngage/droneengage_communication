#ifndef SV_ACTION_DISPATCH_H_
#define SV_ACTION_DISPATCH_H_

/**
 * @file sv_action_dispatch.hpp
 * @brief Phase-3 capability invoke dispatch (TASK-P3-03) - pure, no IO.
 *
 * Dispatch order for a manifest "action" row (`do: "<ns>.<act>"`):
 *   1. the capability registry owns <ns>.<act>  -> CAPABILITY_INVOKE
 *      (6543) to the owning module, deadline = advert timeout_s or 10 s;
 *   2. the Phase-2 legacy bridge has a builder  -> the v1 module command
 *      (bridge-only namespaces telemetry/comm/p2p always land here -
 *      their registry stubs never own an action);
 *   3. otherwise                                -> UNAVAILABLE, the caller
 *      journals an error and the mission continues (README E3).
 *
 * SvInvokeTracker is the pure part of the pending-invoke table: deadline
 * bookkeeping (dl + 2 s), the single same-id resend, and result matching
 * (FOUND / LATE). The IO shell (CSupervisor) owns the actual sends.
 */

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "sv_types.hpp"
#include "sv_action_bridge.hpp"

namespace de
{
namespace mission_supervisor
{

/** minimal registry surface the dispatch planner needs (P3-02) */
class ISvCapRegistryView
{
    public:
        virtual ~ISvCapRegistryView() = default;
        virtual bool        hasAction   (const std::string& ns, const std::string& act) const = 0;
        virtual std::string ownerModule (const std::string& ns) const = 0;
        virtual Json_de     advertOf    (const std::string& ns) const = 0;
        /// every registered namespace name (MP-0215: cam-scoped families
        /// like perceive_<cam_id> resolve through enumeration)
        virtual std::vector<std::string> namespaces () const = 0;

        /**
         * MP-0214/MP-0215: a cam-scoped namespace family advertises as
         * `base_ns` or `base_ns_<cam_id>`. A registered `base_ns` wins
         * directly - a `cam` on it is an ordinary action param, not a
         * pin (DE-0330). Only when `base_ns` is absent does the family
         * name resolve: a non-empty `cam` picks the member whose advert
         * state.cam_id matches; an empty `cam` picks the family's sole
         * member. "" = no member / ambiguous without a cam pin.
         */
        std::string resolveCamNamespace (const std::string& base_ns,
                                         const std::string& cam) const;
};

enum class SvDispatchPlanKind
{
    INVOKE,         // capability invoke over 6543
    BRIDGE,         // legacy module command (Phase-2 bridge)
    UNAVAILABLE     // nobody serves the action - journal + continue
};

struct SvDispatchPlan
{
    SvDispatchPlanKind kind = SvDispatchPlanKind::UNAVAILABLE;

    // INVOKE
    std::string module_id;      // registry owner of ns
    Json_de     invoke_ms;      // the full 6543 payload {id,ns,act,p,dl}
    int         timeout_s = 10; // advert timeout_s (drives the retry bound)

    // BRIDGE
    SvActionDispatch bridge;

    // UNAVAILABLE
    std::string note;
};

/**
 * @brief decide how one manifest "action" row is dispatched.
 * @param row       manifest row; extra.do = "<ns>.<act>", extra.with = params
 * @param action_id the core's idempotency id (run:activation:row)
 */
SvDispatchPlan svPlanActionDispatch (const SvRow& row, const std::string& action_id,
                                     const ISvCapRegistryView& registry);

/**
 * @brief P3-03 required-capability check (the package "requires" list).
 *
 * A registry-owned namespace satisfies the requirement directly.
 * Otherwise the legacy module-class mapping applies - mapped_classes is
 * svModuleClassesForCapability(ns) - but legacy_class_present must only
 * count modules with NO advert (a Phase-3 module that sent `ch` yet does
 * not own `ns` does not satisfy it).
 */
bool svCapabilitySatisfied (const std::string& ns,
        const ISvCapRegistryView& registry,
        const std::vector<std::string>& mapped_classes,
        const std::function<bool(const std::string& cls)>& legacy_class_present,
        const std::function<bool(const std::string& cls)>& any_class_present = nullptr);

/**
 * @brief bridge-only namespaces (README E9: telemetry, comm, p2p).
 * They never get an advert - the Phase-2 bridge serves them - so their
 * requirement is met by ANY live module of a mapped class (any_class_present),
 * even one that advertises other namespaces: de_mavlink stays the telemetry
 * server after it starts advertising `payload` or `detect`. swarm left this
 * list in DE-0147 - de_mavlink >=7.5.11 advertises the real namespace.
 */
bool svIsBridgeOnlyNamespace (const std::string& ns);


// ---------------------------------------------------------------------------
// pending-invoke tracker
// ---------------------------------------------------------------------------

enum class SvInvokeResult
{
    FOUND,      // a pending invoke matched - consumed
    LATE        // no pending invoke (timed out already, or pre-restart)
};

struct SvPendingInvoke
{
    std::string module_id;
    std::string label;          // "ns.act" for journal lines
    Json_de     invoke_ms;      // resent verbatim on retry (same id)
    int64_t     wait_ms = 0;    // dl + grace, reused for the resend window
    int64_t     deadline_ms = 0;
    bool        resent = false;
};

class SvInvokeTracker
{
    public:
        /// register a just-sent invoke; deadline = now + (timeout_s + 2) s
        void add    (const std::string& id, const std::string& module_id,
                     const std::string& label, const Json_de& invoke_ms,
                     const int timeout_s, const int64_t now_ms);

        /// 6544 result for id arrived
        SvInvokeResult onResult (const std::string& id);

        /// ids needing a resend now (first deadline pass); marks them resent
        /// and re-arms the deadline. ids past the second deadline are moved
        /// to `timed_out` and dropped instead.
        void tick   (const int64_t now_ms, std::vector<std::string>& resend,
                     std::vector<std::string>& timed_out);

        /// the pending entry for id (resend needs invoke_ms + module_id)
        const SvPendingInvoke* find (const std::string& id) const;

        /// drop everything (run ended / package unloaded)
        void clear  ();
        bool empty  () const { return m_pending.empty(); }

    private:
        std::map<std::string, SvPendingInvoke> m_pending;
};

} // namespace mission_supervisor
} // namespace de

#endif // SV_ACTION_DISPATCH_H_
