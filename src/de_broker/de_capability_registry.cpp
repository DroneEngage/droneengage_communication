#include <algorithm>
#include <iostream>

#include "de_capability_registry.hpp"
#include "../de_common/de_databus/cap_schema.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../de_mission_supervisor/sv_package_model.hpp"
#include "../version.h"

namespace
{
    // fetch retry policy (TASK-P3-02)
    constexpr int      CAP_FETCH_MAX_TRIES   = 3;
    constexpr uint64_t CAP_FETCH_RETRY_MS    = 5000;
    // state deltas coalesce to at most 2 messages/s
    constexpr uint64_t CAP_STATE_FLUSH_MS    = 500;

    /**
     * @brief bridge-only namespaces (README: telemetry/comm/p2p) are
     * served by the Phase-2 legacy bridge and never carry an advert. They
     * are still reported so the GCS can offer/validate their actions.
     * swarm left this list in DE-0147: de_mavlink >=7.5.11 advertises the
     * real de.cap/1 "swarm" namespace and the fleet runs it.
     */
    Json_de bridgeStubEntries ()
    {
        return Json_de {
            {"telemetry", {{"src", "bridge"}, {"actions", {"pause", "resume"}}}},
            {"comm",      {{"src", "bridge"}, {"actions", {"set"}}}},
            {"p2p",       {{"src", "bridge"},
                           {"actions", {"pause_telemetry", "resume_telemetry", "make_swarm"}}}},
        };
    }

    /**
     * @brief MP-0510: de_comm's own bridge state - the package schemas
     * svPackageFromJson accepts plus this build's version string. No
     * module owns the "comm" namespace, so the state cannot arrive over
     * 6545; it is merged into the 1089 snapshot here. The GCS reads
     * state.comm.pkg_schemas to warn before PREPARE when a unit runs an
     * older supervisor; an older GCS ignores the keys.
     */
    Json_de commBridgeState ()
    {
        return Json_de {
            {"pkg_schemas", de::mission_supervisor::SV_ACCEPTED_PACKAGE_SCHEMAS},
            {"de_version",  version_string},
        };
    }

    /**
     * @brief `base_ns` + "_" + `cam` normalized exactly like
     * de::perceive::perceiveNamespace(): lower-cased, every char outside
     * [a-z0-9_] mapped to '_', capped at CAP_NAME_MAX_LEN. An empty `cam`
     * gives `base_ns` itself.
     */
    std::string camScopedNamespace (const std::string& base_ns, const std::string& cam)
    {
        std::string ns = base_ns;
        if (cam.empty()) return ns;
        ns += '_';
        for (const char c : cam)
        {
            if (ns.size() >= CAP_NAME_MAX_LEN) break;
            const char l = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
            const bool ok = (l >= 'a' && l <= 'z') || (l >= '0' && l <= '9') || l == '_';
            ns += ok ? l : '_';
        }
        return ns;
    }
}


void de::comm::CCapabilityRegistry::reset ()
{
    const std::lock_guard<std::mutex> lock(m_lock);
    m_entries.clear();
    m_state.clear();
    m_pending.clear();
    m_seen_ch.clear();
    m_clash_refused.clear();
    m_cam_claimants.clear();
    m_caps_delta  = Json_de::object();
    m_state_delta = Json_de::object();
    m_last_state_send_ms = 0;
}


void de::comm::CCapabilityRegistry::scheduleFetch (const std::string& module_id,
                                                    const std::string& ch,
                                                    uint64_t now_ms)
{
    PendingFetch& f = m_pending[module_id];
    f.ch      = ch;
    f.tries   = 1;
    f.next_ms = now_ms + CAP_FETCH_RETRY_MS;   // sent once now; retries tick in
    if (fn_sendRequest) fn_sendRequest(module_id);
}


void de::comm::CCapabilityRegistry::onModuleId (const std::string& module_id,
                                                 const Json_de& msg_cmd,
                                                 uint64_t now_ms)
{
    const std::lock_guard<std::mutex> lock(m_lock);

    if (!msg_cmd.contains("ch") || !msg_cmd["ch"].is_string())
    {
        // legacy module with no advert: nothing pending, no entries
        m_pending.erase(module_id);
        return;
    }
    const std::string ch = msg_cmd["ch"].get<std::string>();

    // this hash was already fetched and processed (even if every advert
    // in it was refused) - do not fetch it again
    auto seen = m_seen_ch.find(module_id);
    if (seen != m_seen_ch.end() && seen->second == ch)
    {
        m_pending.erase(module_id);
        return;
    }

    // already fetched this exact advert set?
    bool have_it = false;
    for (const auto& kv : m_entries)
    {
        if (kv.second.module_id == module_id && kv.second.ch == ch)
        {
            have_it = true;
            break;
        }
    }
    if (have_it)
    {
        m_pending.erase(module_id);
        return;
    }

    // a fetch for this very hash already running?
    auto p = m_pending.find(module_id);
    if (p != m_pending.end() && p->second.ch == ch) return;

    scheduleFetch(module_id, ch, now_ms);
}


void de::comm::CCapabilityRegistry::onModuleCaps (const std::string& module_id,
                                                   const Json_de& ms,
                                                   uint64_t now_ms)
{
    const std::lock_guard<std::mutex> lock(m_lock);

    if (!ms.contains("caps") || !ms["caps"].is_array())
    {
        return;    // not an advert push (e.g. a stray request looped back)
    }

    // hash check: the module's ch covers the advert strings exactly as sent
    std::string expected_ch;
    if (!advertHashMatches(ms, expected_ch))
    {
        if (fn_warnGcs) fn_warnGcs("capability advert from module " + module_id
                                 + " dropped: hash mismatch");
        return;
    }

    // validate + collect; a namespace owned by another module is refused,
    // the module's other adverts still land (README E4)
    std::vector<CapabilityEntry> accepted;
    std::set<std::string> clash_refused;
    // camera identity claims (CA-0030): cam_id -> "ns.channel" resources
    // claiming it inside this module's advert set
    std::map<std::string, std::set<std::string>> module_cam_claims;
    for (const Json_de& s : ms["caps"])
    {
        if (!s.is_string()) continue;
        const std::string advert_str = s.get<std::string>();
        if (advert_str.size() > CAP_ADVERT_MAX_BYTES)
        {
            if (fn_warnGcs) fn_warnGcs("capability advert from module " + module_id
                                     + " dropped: advert exceeds 16 KB");
            continue;
        }
        Json_de advert;
        try { advert = Json_de::parse(advert_str); }
        catch (...) { continue; }

        std::string err;
        if (!capValidateAdvert(advert, err))
        {
            if (fn_warnGcs) fn_warnGcs("capability advert from module " + module_id
                                     + " dropped: " + err);
            continue;
        }

        const std::string ns = advert["ns"].get<std::string>();
        auto existing = m_entries.find(ns);
        if (existing != m_entries.end() && existing->second.module_id != module_id)
        {
            if (fn_warnGcs) fn_warnGcs("namespace " + ns + " already used by "
                                     + existing->second.module_id);
            clash_refused.insert(ns);
            continue;
        }

        CapabilityEntry e;
        e.module_id     = module_id;
        e.ns            = ns;
        e.ch            = expected_ch;
        e.advert_str    = advert_str;
        e.advert        = advert;
        e.t_received_ms = now_ms;
        accepted.push_back(e);

        // a channel action carrying a string "cam_id" claims that
        // module-layer camera id for this module (CA-0030)
        if (advert.contains("actions") && advert["actions"].is_object())
        {
            for (auto it = advert["actions"].begin(); it != advert["actions"].end(); ++it)
            {
                const Json_de& act = it.value();
                if (!act.is_object()
                    || !act.contains("cam_id") || !act["cam_id"].is_string())
                    continue;
                const std::string cam_id = act["cam_id"].get<std::string>();
                if (cam_id.empty()) continue;
                module_cam_claims[cam_id].insert(ns + "." + it.key());
            }
        }
    }

    // replace this module's entries wholesale: namespaces it no longer
    // advertises disappear (and take their state with them)
    std::vector<std::string> keep;
    for (const CapabilityEntry& e : accepted) keep.push_back(e.ns);

    for (auto it = m_entries.begin(); it != m_entries.end(); )
    {
        if (it->second.module_id != module_id) { ++it; continue; }
        if (std::find(keep.begin(), keep.end(), it->first) == keep.end())
        {
            m_state.erase(it->first);
            m_caps_delta[it->first] = nullptr;
            m_state_delta[it->first] = nullptr;
            it = m_entries.erase(it);
        }
        else ++it;
    }

    for (const CapabilityEntry& e : accepted)
    {
        auto it = m_entries.find(e.ns);
        const bool changed = (it == m_entries.end())
                          || (it->second.advert_str != e.advert_str);
        if (!changed) continue;

        m_entries[e.ns] = e;
        m_caps_delta[e.ns] = capsEntryReport(e);
    }

    // cam_id claims replace wholesale with the module's entries: drop its
    // old slice, then warn when an id lands on several resources inside
    // this module, or is already claimed by another module (CA-0030)
    for (auto it = m_cam_claimants.begin(); it != m_cam_claimants.end(); )
    {
        it->second.erase(module_id);
        if (it->second.empty()) it = m_cam_claimants.erase(it);
        else ++it;
    }
    for (const auto& claim : module_cam_claims)
    {
        const std::string&          cam_id    = claim.first;
        const std::set<std::string>& resources = claim.second;
        if (resources.size() > 1 && fn_warnGcs)
        {
            std::string list;
            for (const std::string& res : resources)
            {
                if (!list.empty()) list += ", ";
                list += res;
            }
            fn_warnGcs("cam_id '" + cam_id + "' claimed by module "
                       + module_id + " on multiple resources (" + list + ")");
        }
        std::map<std::string, std::string>& claimants = m_cam_claimants[cam_id];
        if (!claimants.empty() && fn_warnGcs)
        {
            const auto& other = *claimants.begin();
            fn_warnGcs("cam_id '" + cam_id + "' claimed by both modules "
                       + other.first + " (" + other.second + ") and "
                       + module_id + " (" + *resources.begin() + ")");
        }
        claimants[module_id] = *resources.begin();
    }

    m_pending.erase(module_id);
    m_seen_ch[module_id] = expected_ch;
    if (clash_refused.empty()) m_clash_refused.erase(module_id);
    else                       m_clash_refused[module_id] = clash_refused;
    flushCapsDelta("");
}


void de::comm::CCapabilityRegistry::onModuleState (const std::string& module_id,
                                                    const Json_de& ms)
{
    const std::lock_guard<std::mutex> lock(m_lock);

    if (!ms.contains("ns") || !ms["ns"].is_string()
        || !ms.contains("s") || !ms["s"].is_object())
    {
        return;
    }
    const std::string ns = ms["ns"].get<std::string>();

    // only the namespace owner may update its state
    auto e = m_entries.find(ns);
    if (e == m_entries.end() || e->second.module_id != module_id)
    {
        return;
    }

    const bool full = ms.value("full", false);
    if (full || !m_state[ns].is_object())
    {
        m_state[ns] = Json_de::object();
    }
    for (auto it = ms["s"].begin(); it != ms["s"].end(); ++it)
    {
        m_state[ns][it.key()] = it.value();
    }

    // accumulate into the coalesced delta
    for (auto it = ms["s"].begin(); it != ms["s"].end(); ++it)
    {
        m_state_delta[ns][it.key()] = it.value();
    }
}


void de::comm::CCapabilityRegistry::onModuleRemoved (const std::string& module_id)
{
    const std::lock_guard<std::mutex> lock(m_lock);

    m_pending.erase(module_id);

    bool changed = false;
    std::set<std::string> freed;
    for (auto it = m_entries.begin(); it != m_entries.end(); )
    {
        if (it->second.module_id == module_id)
        {
            freed.insert(it->first);
            m_state.erase(it->first);
            m_caps_delta[it->first]  = nullptr;
            m_state_delta[it->first] = nullptr;
            it = m_entries.erase(it);
            changed = true;
        }
        else ++it;
    }
    m_seen_ch.erase(module_id);
    m_clash_refused.erase(module_id);
    for (auto it = m_cam_claimants.begin(); it != m_cam_claimants.end(); )
    {
        it->second.erase(module_id);
        if (it->second.empty()) it = m_cam_claimants.erase(it);
        else ++it;
    }
    if (changed)
    {
        // its namespaces are free now: only modules that were refused one
        // of them for a clash are fetched again (on their next ID message)
        // so they can take it; everyone else keeps its processed hash.
        for (const auto& kv : m_clash_refused)
        {
            for (const std::string& ns : kv.second)
            {
                if (freed.count(ns))
                {
                    m_seen_ch.erase(kv.first);
                    break;
                }
            }
        }
        flushCapsDelta("");
    }
}


void de::comm::CCapabilityRegistry::tick (uint64_t now_ms)
{
    std::vector<std::string> send_to;
    {
        const std::lock_guard<std::mutex> lock(m_lock);

        for (auto it = m_pending.begin(); it != m_pending.end(); )
        {
            PendingFetch& f = it->second;
            if (now_ms < f.next_ms) { ++it; continue; }
            if (f.tries >= CAP_FETCH_MAX_TRIES)
            {
                if (fn_warnGcs) fn_warnGcs("module " + it->first
                                         + " did not answer capability fetch");
                it = m_pending.erase(it);
                continue;
            }
            ++f.tries;
            f.next_ms = now_ms + CAP_FETCH_RETRY_MS;
            send_to.push_back(it->first);
            ++it;
        }

        // coalesced state deltas: at most one flush per CAP_STATE_FLUSH_MS
        if (!m_state_delta.empty()
            && now_ms - m_last_state_send_ms >= CAP_STATE_FLUSH_MS)
        {
            m_last_state_send_ms = now_ms;
            if (fn_sendGcs)
            {
                Json_de delta = {{"state", m_state_delta}};
                fn_sendGcs("", delta);
            }
            m_state_delta = Json_de::object();
        }
    }
    // send outside the lock (callback reaches into the socket layer)
    for (const std::string& module_id : send_to)
    {
        if (fn_sendRequest) fn_sendRequest(module_id);
    }
}


Json_de de::comm::CCapabilityRegistry::capsEntryReport (const CapabilityEntry& e) const
{
    return Json_de {
        {"ch",     e.ch},
        {"module", e.advert.value("module", e.module_id)},
        {"ver",    e.advert.value("ver", std::string(""))},
        {"advert", e.advert},
    };
}


void de::comm::CCapabilityRegistry::flushCapsDelta (const std::string& target_party_id)
{
    if (m_caps_delta.empty()) return;
    if (fn_sendGcs)
    {
        Json_de delta = {{"caps", m_caps_delta}};
        fn_sendGcs(target_party_id, delta);
    }
    m_caps_delta = Json_de::object();
}


void de::comm::CCapabilityRegistry::onGcsRequest (const std::string& target_party_id)
{
    const std::lock_guard<std::mutex> lock(m_lock);
    if (!fn_sendGcs) return;

    Json_de caps = bridgeStubEntries();
    for (const auto& kv : m_entries)
    {
        caps[kv.first] = capsEntryReport(kv.second);
    }
    // MP-0510: merge de_comm's own comm state over the module states -
    // "comm" is a bridge namespace no module can own, so m_state never
    // carries it and the merge cannot clobber a module's keys.
    Json_de state = m_state;
    state["comm"] = commBridgeState();
    Json_de report = {
        {"full", true},
        {"caps", caps},
        {"state", state},
    };
    fn_sendGcs(target_party_id, report);
}


void de::comm::CCapabilityRegistry::onServerConnected ()
{
    // same full snapshot a {r:true} request would get, broadcast to all GCS
    onGcsRequest("");
}


bool de::comm::CCapabilityRegistry::advertHashMatches (const Json_de& ms,
                                                       std::string& expected_ch)
{
    std::vector<std::string> adverts;
    for (const Json_de& s : ms["caps"])
    {
        if (!s.is_string()) return false;
        adverts.push_back(s.get<std::string>());
    }
    expected_ch = de::comm::capAdvertHash(adverts);

    // a 6542 push carries ch; the fetch request ({r:true}) never reaches here
    if (ms.contains("ch") && ms["ch"].is_string())
    {
        return ms["ch"].get<std::string>() == expected_ch;
    }
    // no ch sent: accept but with the computed hash (defensive; the helper
    // always sends it)
    return true;
}


// ------------------------------------------------------- query API (P3-03)

bool de::comm::CCapabilityRegistry::hasAction (const std::string& ns,
                                                const std::string& act) const
{
    const std::lock_guard<std::mutex> lock(m_lock);
    auto it = m_entries.find(ns);
    if (it == m_entries.end()) return false;
    // by name or by a renamed action's deprecated_alias (README rule 2)
    return capFindAction(it->second.advert, act) != nullptr;
}


Json_de de::comm::CCapabilityRegistry::advertOf (const std::string& ns) const
{
    const std::lock_guard<std::mutex> lock(m_lock);
    auto it = m_entries.find(ns);
    if (it == m_entries.end()) return Json_de();
    return it->second.advert;
}


Json_de de::comm::CCapabilityRegistry::stateOf (const std::string& ns) const
{
    const std::lock_guard<std::mutex> lock(m_lock);
    auto it = m_state.find(ns);
    if (it == m_state.end()) return Json_de();
    return it->second;
}


std::vector<std::string> de::comm::CCapabilityRegistry::namespaces () const
{
    const std::lock_guard<std::mutex> lock(m_lock);
    std::vector<std::string> out;
    for (const auto& kv : m_entries) out.push_back(kv.first);
    return out;
}


std::string de::comm::CCapabilityRegistry::ownerModule (const std::string& ns) const
{
    const std::lock_guard<std::mutex> lock(m_lock);
    auto it = m_entries.find(ns);
    if (it == m_entries.end()) return std::string();
    return it->second.module_id;
}


std::string de::comm::CCapabilityRegistry::camPinnedMember (
        const std::string& base_ns, const std::string& cam) const
{
    const std::lock_guard<std::mutex> lock(m_lock);

    // the family = base_ns itself plus every base_ns_<suffix> member
    const std::string family_prefix = base_ns + '_';
    std::vector<std::string> family;
    for (const auto& kv : m_entries)
    {
        if (kv.first == base_ns ||
            kv.first.compare(0, family_prefix.size(), family_prefix) == 0)
            family.push_back(kv.first);
    }
    if (family.empty() || cam.empty()) return std::string();

    // both sides normalized like perceiveNamespace(): the pin may be
    // the raw cam_id in any case/'.'/'-' form or the namespace suffix
    const std::string target = camScopedNamespace(base_ns, cam);
    for (const std::string& n : family)
    {
        if (n == target) return n;
    }
    // else the member whose cam_id matches the pin - live state wins
    // over the advert's declared cam_id across the whole family
    for (const std::string& n : family)
    {
        const auto sit = m_state.find(n);
        if (sit != m_state.end() && sit->second.is_object())
        {
            const Json_de live = sit->second.value("cam_id", Json_de());
            if (live.is_string() && !live.get<std::string>().empty() &&
                camScopedNamespace(base_ns, live.get<std::string>()) == target) return n;
        }
    }
    for (const std::string& n : family)
    {
        const auto eit = m_entries.find(n);
        if (eit == m_entries.end()) continue;
        // a member publishing a live cam_id serves that camera only -
        // its advert-declared cam_id is stale and must not match
        const auto sit = m_state.find(n);
        if (sit != m_state.end() && sit->second.is_object())
        {
            const Json_de live = sit->second.value("cam_id", Json_de());
            if (live.is_string() && !live.get<std::string>().empty()) continue;
        }
        const Json_de state = eit->second.advert.is_object()
                            ? eit->second.advert.value("state", Json_de())
                            : Json_de();
        const std::string cam_id =
            (state.is_object() && state.contains("cam_id") &&
             state["cam_id"].is_object())
                ? state["cam_id"].value("default", "") : "";
        if (!cam_id.empty() && camScopedNamespace(base_ns, cam_id) == target) return n;
    }
    return std::string();
}


std::string de::comm::CCapabilityRegistry::resolveCamNamespace (
        const std::string& base_ns, const std::string& cam) const
{
    // the exact namespace wins: a registered bare namespace is never a
    // family name - a 'cam' on it is an ordinary param, not a cam-scoped
    // pin (DE-0330). Pin resolution applies only when the exact
    // namespace is absent (MP-0215).
    if (!ownerModule(base_ns).empty()) return base_ns;
    if (!cam.empty()) return camPinnedMember(base_ns, cam);

    const std::lock_guard<std::mutex> lock(m_lock);

    // no cam pin, no bare namespace: a sole member is unambiguous
    const std::string family_prefix = base_ns + '_';
    std::string sole;
    for (const auto& kv : m_entries)
    {
        if (kv.first.compare(0, family_prefix.size(), family_prefix) == 0)
        {
            if (!sole.empty()) return std::string();
            sole = kv.first;
        }
    }
    return sole;
}


std::string de::comm::CCapabilityRegistry::eventOwnerModule (
        const std::string& ns, const std::string& cam) const
{
    // MP-0215: perceive adverts are per-camera (perceive_<cam_id>,
    // MP-0214) - a cam-pinned bare perceive.* reaches only the cam-matched
    // member (never the bare owner unless its cam_id matches); without a
    // pin the bare owner, else the sole member. The event pin is a routing
    // key, not an action param, so it keeps the member search
    // (camPinnedMember) even when the bare owner exists (MP-0273).
    if (ns == "perceive" && !cam.empty())
    {
        const std::string resolved = camPinnedMember(ns, cam);
        return resolved.empty() ? std::string() : ownerModule(resolved);
    }
    const std::string owner = ownerModule(ns);
    if (!owner.empty()) return owner;
    if (ns != "perceive") return std::string();
    const std::string resolved = resolveCamNamespace(ns, std::string());
    return resolved.empty() ? std::string() : ownerModule(resolved);
}


std::map<std::string, std::set<std::string>>
de::comm::CCapabilityRegistry::cameraIdOwners () const
{
    const std::lock_guard<std::mutex> lock(m_lock);
    std::map<std::string, std::set<std::string>> out;
    for (const auto& kv : m_cam_claimants)
    {
        for (const auto& claimant : kv.second) out[kv.first].insert(claimant.first);
    }
    return out;
}


std::string de::comm::CCapabilityRegistry::cameraOverlayRouteModule (
    const std::string& overlay_target, bool module_sourced) const
{
    if (!module_sourced || overlay_target.empty()) return std::string();
    const std::lock_guard<std::mutex> lock(m_lock);
    const auto it = m_cam_claimants.find(overlay_target);
    if (it == m_cam_claimants.end() || it->second.size() != 1)
    {
        return std::string();
    }
    return it->second.begin()->first;
}


bool de::comm::CCapabilityRegistry::moduleAdvertised (const std::string& module_id) const
{
    const std::lock_guard<std::mutex> lock(m_lock);
    if (m_pending.find(module_id) != m_pending.end()) return true;
    for (const auto& kv : m_entries)
    {
        if (kv.second.module_id == module_id) return true;
    }
    return false;
}
