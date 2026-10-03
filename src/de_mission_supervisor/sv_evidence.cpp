/**
 * @file sv_evidence.cpp
 * @brief TASK-P4F-02: the fact store. See sv_evidence.hpp.
 */

#include "sv_evidence.hpp"

#include <algorithm>

using namespace de::mission_supervisor;


// t == 0 (unstamped) is older than any stamped event: compare as if the
// stamp were INT64_MIN-ish by mapping 0 -> a below-everything rank.
static bool svFactNewer (const SvFact& a, const SvFact& b)
{
    // (t desc, id desc) with t == 0 last; both the same -> identical
    const bool az = (a.fleet_time_ms == 0), bz = (b.fleet_time_ms == 0);
    if (az != bz) return bz;            // the stamped one is newer
    if (!az && a.fleet_time_ms != b.fleet_time_ms) return a.fleet_time_ms > b.fleet_time_ms;
    return a.id > b.id;
}


bool CSvEvidence::isNewer (const SvFact& a, const SvFact& b)
{
    return svFactNewer(a, b);
}


bool CSvEvidence::newerKey (const SvFact& a, const SvFact& b)
{
    // sorted view order: newest first, (t desc, src asc, id desc),
    // t == 0 entries last
    const bool az = (a.fleet_time_ms == 0), bz = (b.fleet_time_ms == 0);
    if (az != bz) return bz;
    if (a.fleet_time_ms != b.fleet_time_ms) return a.fleet_time_ms > b.fleet_time_ms;
    if (a.source_party != b.source_party) return a.source_party < b.source_party;
    return a.id > b.id;
}


CSvEvidence::AddResult CSvEvidence::add (const SvFact& f)
{
    AddResult r;
    if (f.name.empty()) return r;

    // X4: a payload over the bound is refused whole, never truncated
    if (f.sticky && !f.detection &&
        f.payload_json.size() > SV_FACT_PAYLOAD_MAX)
    {
        r.drops.push_back("payload too big (" +
                          std::to_string(f.payload_json.size()) + " B) " +
                          f.name);
        return r;
    }

    std::map<std::string, SvFact>& bySrc = m_facts_by_name[f.name];
    const auto it = bySrc.find(f.source_party);
    if (it != bySrc.end())
    {
        // latest per src: a not-newer arrival is an older duplicate
        if (!svFactNewer(f, it->second)) return r;
        if (it->second.sticky && !it->second.detection)
        {
            --m_sticky_count;
            m_sticky_payload_bytes -= it->second.payload_json.size();
        }
        it->second = f;
        r.stored = true;
        r.updated = true;
    }
    else
    {
        bySrc.emplace(f.source_party, f);
        r.stored = true;
        // per-name bound: a 17th source evicts the oldest (t,id)
        if ((int) bySrc.size() > SV_FACT_MAX_SOURCES)
            evictOldestSource(f.name, r.drops);
    }

    if (f.sticky && !f.detection)
    {
        ++m_sticky_count;
        m_sticky_payload_bytes += f.payload_json.size();
        // global bound: over 256 sticky facts, the oldest goes
        if (m_sticky_count > SV_FACT_MAX_GLOBAL)
            evictOldestSticky(r.drops);
    }
    return r;
}


void CSvEvidence::evictOldestSource (const std::string& name,
                                     std::vector<std::string>& drops)
{
    auto it = m_facts_by_name.find(name);
    if (it == m_facts_by_name.end() || it->second.empty()) return;
    // the "oldest" is the last entry of the newest-first newerKey order
    std::string drop_src;
    const SvFact* drop = nullptr;
    for (const auto& kv : it->second)
    {
        if (drop == nullptr || !newerKey(kv.second, *drop))
        {
            drop = &kv.second;
            drop_src = kv.first;
        }
    }
    if (drop == nullptr) return;
    if (drop->sticky && !drop->detection)
    {
        --m_sticky_count;
        m_sticky_payload_bytes -= drop->payload_json.size();
    }
    drops.push_back("sources>" + std::to_string(SV_FACT_MAX_SOURCES) +
                    " " + name + " src=" + drop_src);
    it->second.erase(drop_src);
    if (it->second.empty()) m_facts_by_name.erase(it);
}


void CSvEvidence::evictOldestSticky (std::vector<std::string>& drops)
{
    const SvFact* drop = nullptr;
    std::string drop_name, drop_src;
    for (const auto& nv : m_facts_by_name)
        for (const auto& sv : nv.second)
        {
            const SvFact& f = sv.second;
            if (!f.sticky || f.detection) continue;
            if (drop == nullptr || !newerKey(f, *drop))
            {
                drop = &f;
                drop_name = nv.first;
                drop_src = sv.first;
            }
        }
    if (drop == nullptr) return;
    drops.push_back("store full (" + std::to_string(SV_FACT_MAX_GLOBAL) +
                    ") " + drop_name + " src=" + drop_src);
    --m_sticky_count;
    m_sticky_payload_bytes -= drop->payload_json.size();
    auto it = m_facts_by_name.find(drop_name);
    it->second.erase(drop_src);
    if (it->second.empty()) m_facts_by_name.erase(it);
}


bool CSvEvidence::isLatched (const std::string& name, const int64_t max_age_s,
                             const int64_t now_mono_ms) const
{
    if (max_age_s <= 0) return isLatched(name);   // no bound = plain latch
    const auto it = m_facts_by_name.find(name);
    if (it == m_facts_by_name.end()) return false;
    bool any_sticky = false;
    for (const auto& kv : it->second)
    {
        const SvFact& f = kv.second;
        if (!f.sticky) continue;
        any_sticky = true;
        if (f.age_unknown) continue;      // a fact of unknown age cannot
                                          // satisfy an age-constrained gate
        if (factAgeMs(f, now_mono_ms) <= max_age_s * 1000) return true;
    }
    // a TTL event with max_age_s (validator-forbidden, but a hand-written
    // package may carry it): degrade to the plain latch, never drop the
    // gate semantics Phase 2 defined
    return !any_sticky;
}


const SvFact* CSvEvidence::fact (const std::string& name) const
{
    const std::vector<const SvFact*> all = facts(name);
    return all.empty() ? nullptr : all[0];
}


std::vector<const SvFact*> CSvEvidence::facts (const std::string& name) const
{
    std::vector<const SvFact*> out;
    const auto it = m_facts_by_name.find(name);
    if (it == m_facts_by_name.end()) return out;
    out.reserve(it->second.size());
    for (const auto& kv : it->second) out.push_back(&kv.second);
    std::sort(out.begin(), out.end(),
              [](const SvFact* a, const SvFact* b) {
                  return newerKey(*a, *b);
              });
    return out;
}


size_t CSvEvidence::distinctSources (const std::string& name,
                                     const std::string& role,
                                     const int64_t max_age_s,
                                     const int64_t now_mono_ms) const
{
    const auto it = m_facts_by_name.find(name);
    if (it == m_facts_by_name.end()) return 0;
    size_t n = 0;
    for (const auto& kv : it->second)
    {
        const SvFact& f = kv.second;
        if (!role.empty() && f.role != role) continue;
        if (max_age_s > 0)
        {
            if (!f.sticky || f.age_unknown) continue;
            if (factAgeMs(f, now_mono_ms) > max_age_s * 1000) continue;
        }
        ++n;
    }
    return n;
}


bool CSvEvidence::hasFact (const std::string& name) const
{
    const auto it = m_facts_by_name.find(name);
    if (it == m_facts_by_name.end()) return false;
    for (const auto& kv : it->second)
        if (kv.second.sticky) return true;
    return false;
}


bool CSvEvidence::hasId (const std::string& id) const
{
    if (id.empty()) return false;
    for (const auto& nv : m_facts_by_name)
        for (const auto& sv : nv.second)
            if (sv.second.id == id) return true;
    return false;
}


std::vector<SvFact> CSvEvidence::stickyFacts () const
{
    std::vector<SvFact> out;
    for (const auto& nv : m_facts_by_name)
        for (const auto& sv : nv.second)
            if (sv.second.sticky && !sv.second.detection)
                out.push_back(sv.second);
    return out;
}


int64_t CSvEvidence::freshestAgeMs (const std::string& name,
                                  const int64_t now_mono_ms) const
{
    const auto it = m_facts_by_name.find(name);
    if (it == m_facts_by_name.end()) return -1;
    int64_t best = -1;
    for (const auto& kv : it->second)
    {
        const SvFact& f = kv.second;
        if (!f.sticky) continue;
        const int64_t age = factAgeMs(f, now_mono_ms);
        if (best < 0 || age < best) best = age;
    }
    return best;
}


Json_de CSvEvidence::serializeFacts (const std::string& boot_id,
                                     const int64_t now_mono_ms) const
{
    Json_de j;
    j["v"] = 1;
    j["boot"] = boot_id;
    j["mono"] = now_mono_ms;
    Json_de arr = Json_de::array();
    for (const auto& nv : m_facts_by_name)
        for (const auto& sv : nv.second)
        {
            const SvFact& f = sv.second;
            if (!f.sticky) continue;    // only facts survive a reboot
            Json_de r;
            r["n"] = f.name;
            r["src"] = f.source_party;
            if (!f.role.empty()) r["role"] = f.role;
            r["t"] = f.fleet_time_ms;
            r["id"] = f.id;
            if (f.fact_sequence > 0) r["fq"] = f.fact_sequence;
            if (!f.payload_json.empty()) r["p"] = f.payload_json;
            // raw receipt fields; "mono" above freezes them at the write.
            // Same boot restores rx verbatim; a new boot folds
            // (mono - rx) into age and marks the fact age_unknown.
            r["age"] = f.age_at_rx_ms;
            r["rx"] = f.rx_mono_ms;
            if (f.detection) r["d"] = 1;
            arr.push_back(std::move(r));
        }
    j["facts"] = std::move(arr);
    return j;
}


CSvEvidence::RestoreResult CSvEvidence::restoreFacts (const Json_de& evidence,
                                                    const bool same_boot,
                                                    const int64_t now_mono_ms)
{
    RestoreResult res;
    if (!evidence.is_object()) return res;
    const Json_de& arr = evidence.contains("facts") ? evidence["facts"]
                                                    : Json_de();
    if (!arr.is_array()) return res;
    for (const Json_de& r : arr)
    {
        if (!r.is_object()) continue;
        SvFact f;
        f.name = r.value("n", "");
        f.source_party = r.value("src", "");
        f.role = r.value("role", "");
        f.fleet_time_ms = r.value("t", (int64_t) 0);
        f.id = r.value("id", "");
        f.payload_json = r.value("p", "");
        f.fact_sequence = r.value("fq", (int64_t) 0);
        f.detection = r.value("d", 0) != 0;
        f.sticky = true;
        const int64_t saved_age = r.value("age", (int64_t) 0);
        const int64_t saved_rx = r.value("rx", (int64_t) -1);
        if (same_boot && saved_rx >= 0)
        {
            // same monotonic timeline: receipt fields restore verbatim
            f.age_at_rx_ms = saved_age;
            f.rx_mono_ms = saved_rx;
        }
        else
        {
            // a new boot's clock is unrelated: fold the elapsed-to-write
            // (header mono - rx) into the last known age and mark the
            // fact age_unknown (spec: it satisfies an unconstrained gate
            // but never an age-constrained one)
            const int64_t head_mono = evidence.value("mono", (int64_t) saved_rx);
            const int64_t at_write = saved_age +
                ((saved_rx >= 0 && head_mono >= saved_rx) ? head_mono - saved_rx
                                                          : 0);
            f.age_at_rx_ms = at_write;
            f.rx_mono_ms = now_mono_ms;
            f.age_unknown = true;
            ++res.unknown_age_count;
        }
        if (f.name.empty()) continue;
        AddResult a = add(f);
        (void) a;
        ++res.restored_count;
    }
    return res;
}


int CSvEvidence::restoreLegacyLatched (
        const std::vector<std::string>& names,
        const std::string& src,
        const std::function<bool(const std::string&)>& sticky_pred,
        const int64_t now_mono_ms)
{
    int n = 0;
    for (const std::string& name : names)
    {
        if (name.empty()) continue;
        if (isLatched(name)) continue;  // evidence already covers it
        SvFact f;
        f.name = name;
        f.source_party = src;
        f.sticky = sticky_pred != nullptr && sticky_pred(name);
        f.detection = false;
        f.rx_mono_ms = now_mono_ms;
        // the latched list carried no timing: treat as age-unknown so an
        // age-constrained gate cannot be released by it
        f.age_unknown = true;
        AddResult a = add(f);
        if (a.stored) ++n;
    }
    return n;
}
