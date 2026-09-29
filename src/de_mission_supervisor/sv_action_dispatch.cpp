/**
 * @file sv_action_dispatch.cpp
 * @brief Phase-3 capability invoke dispatch (TASK-P3-03) - pure, no IO.
 * See the header for the dispatch order.
 */

#include <cmath>

#include "sv_action_dispatch.hpp"
#include "../de_common/de_databus/cap_schema.hpp"

using namespace de::mission_supervisor;

// result waits this much past the advertised deadline before a resend
static constexpr int64_t SV_INVOKE_GRACE_MS = 2000;


static std::string svActionLabel (const SvRow& row)
{
    return row.extraString("do");
}


SvDispatchPlan de::mission_supervisor::svPlanActionDispatch (
        const SvRow& row, const std::string& action_id,
        const ISvCapRegistryView& registry)
{
    SvDispatchPlan plan;

    const std::string action = svActionLabel(row);
    const std::string::size_type dot = action.find('.');
    const std::string ns  = (dot == std::string::npos) ? action : action.substr(0, dot);
    const std::string act = (dot == std::string::npos) ? std::string() : action.substr(dot + 1);

    const Json_de params = (row.hasExtra("with") && row.extra["with"].is_object())
                         ? row.extra["with"] : Json_de::object();

    // 1. registry-backed invoke (a module advertised <ns>.<act>)
    if (!ns.empty() && !act.empty() && registry.hasAction(ns, act))
    {
        plan.kind      = SvDispatchPlanKind::INVOKE;
        plan.module_id = registry.ownerModule(ns);

        // advert timeout_s bounds the result wait; absent -> 10 s. Found by
        // name or deprecated_alias; rounded UP to whole seconds (a 0.5 s
        // timeout must not become a 0 s deadline)
        const Json_de advert = registry.advertOf(ns);
        int timeout_s = 10;
        const Json_de* a = de::comm::capFindAction(advert, act);
        if (a != nullptr && a->is_object() && a->contains("timeout_s")
            && (*a)["timeout_s"].is_number())
        {
            const double t = (*a)["timeout_s"].get<double>();
            if (t > 0) timeout_s = std::max(1, (int) std::ceil(t));
        }
        plan.timeout_s = timeout_s;

        plan.invoke_ms = {
            {"id",  action_id},
            {"ns",  ns},
            {"act", act},
            {"p",   params},
            {"dl",  (double) timeout_s}
        };
        return plan;
    }

    // 2. Phase-2 legacy bridge (telemetry/comm/swarm/p2p always land here)
    plan.bridge = svBuildActionCommand(row);
    if (plan.bridge.result == SvBridgeResult::OK)
    {
        plan.kind = SvDispatchPlanKind::BRIDGE;
        return plan;
    }

    // 3. nobody serves it
    plan.kind = SvDispatchPlanKind::UNAVAILABLE;
    plan.note = (plan.bridge.result == SvBridgeResult::BAD_ARGS)
              ? plan.bridge.note
              : "action " + action + " not available";
    return plan;
}


bool de::mission_supervisor::svCapabilitySatisfied (
        const std::string& ns,
        const ISvCapRegistryView& registry,
        const std::vector<std::string>& mapped_classes,
        const std::function<bool(const std::string& cls)>& legacy_class_present,
        const std::function<bool(const std::string& cls)>& any_class_present)
{
    // an advertised namespace satisfies the requirement directly
    if (!registry.ownerModule(ns).empty()) return true;

    // bridge-only: any live module of the class serves it, advertising or not
    if (svIsBridgeOnlyNamespace(ns) && any_class_present)
    {
        for (const std::string& cls : mapped_classes)
        {
            if (any_class_present(cls)) return true;
        }
        return false;
    }

    for (const std::string& cls : mapped_classes)
    {
        if (legacy_class_present && legacy_class_present(cls)) return true;
    }
    return false;
}


bool de::mission_supervisor::svIsBridgeOnlyNamespace (const std::string& ns)
{
    return ns == "telemetry" || ns == "comm" || ns == "swarm" || ns == "p2p";
}


// ------------------------------------------------------- SvInvokeTracker

void SvInvokeTracker::add (const std::string& id, const std::string& module_id,
                           const std::string& label, const Json_de& invoke_ms,
                           const int timeout_s, const int64_t now_ms)
{
    SvPendingInvoke p;
    p.module_id   = module_id;
    p.label       = label;
    p.invoke_ms   = invoke_ms;
    p.wait_ms     = (int64_t) timeout_s * 1000 + SV_INVOKE_GRACE_MS;
    p.deadline_ms = now_ms + p.wait_ms;
    p.resent      = false;
    m_pending[id] = p;
}


SvInvokeResult SvInvokeTracker::onResult (const std::string& id)
{
    auto it = m_pending.find(id);
    if (it == m_pending.end()) return SvInvokeResult::LATE;
    m_pending.erase(it);
    return SvInvokeResult::FOUND;
}


void SvInvokeTracker::tick (const int64_t now_ms, std::vector<std::string>& resend,
                            std::vector<std::string>& timed_out)
{
    for (auto it = m_pending.begin(); it != m_pending.end(); )
    {
        SvPendingInvoke& p = it->second;
        if (now_ms < p.deadline_ms) { ++it; continue; }
        if (!p.resent)
        {
            // first pass: resend the same id (module dedupes), re-arm the
            // same wait window
            p.resent = true;
            p.deadline_ms = now_ms + p.wait_ms;
            resend.push_back(it->first);
            ++it;
        }
        else
        {
            timed_out.push_back(it->first);
            it = m_pending.erase(it);
        }
    }
}


const SvPendingInvoke* SvInvokeTracker::find (const std::string& id) const
{
    auto it = m_pending.find(id);
    return (it == m_pending.end()) ? nullptr : &it->second;
}


void SvInvokeTracker::clear ()
{
    m_pending.clear();
}
