#include "sv_launch_grant.hpp"

using namespace de::mission_supervisor;
using Json = Json_de;


// ------------------------------------------------------------------- helpers

namespace {

SvGrantResult rejected (const std::string& why)
{
    SvGrantResult r;
    r.ok      = false;
    r.changed = true;           // a reject still answers {a:"grant"}
    r.why     = why;
    r.journal = "LAUNCH_GRANT_REJECT " + why;
    return r;
}

} // namespace


const char* CSvLaunchGrant::stateName () const
{
    switch (m_state)
    {
        case SvGrantState::VALID: return "valid";
        case SvGrantState::VOID:  return "void";
        case SvGrantState::USED:  return "used";
        default:                  return "none";
    }
}


int64_t CSvLaunchGrant::leftS (const int64_t now_ms) const
{
    if (m_state != SvGrantState::VALID) return 0;
    const int64_t left_ms = m_grant.accepted_mono_ms +
                            m_grant.valid_for_s * 1000 - now_ms;
    return (left_ms > 0) ? left_ms / 1000 : 0;
}


int CSvLaunchGrant::usesLeft () const
{
    const int left = m_grant.max_launches - m_grant.uses;
    return (m_state == SvGrantState::VALID && left > 0) ? left : 0;
}


std::string CSvLaunchGrant::id8 () const
{
    return (m_grant.id.size() > 8) ? m_grant.id.substr(0, 8) : m_grant.id;
}


// ------------------------------------------------------------------- accept

SvGrantResult CSvLaunchGrant::accept (const SvLaunchGrantRecord& grant,
                                      const SvGrantCtx& ctx,
                                      const int64_t now_ms)
{
    // P4F-05 accept matrix - the order is the spec's table order.
    // `ctx.bound` already means "READY/RUNNING/PAUSED on the message's
    // run" - the shell resolves the wire `run` field before the call.
    if (!ctx.has_envelope)                          return rejected("no_envelope");
    if (!ctx.bound || ctx.run.empty())              return rejected("wrong_run");
    if (grant.party != ctx.self_party)              return rejected("wrong_party");
    if (grant.role != ctx.pkg_role)                 return rejected("wrong_role");
    if (grant.envelope_hash != ctx.pkg_envelope_hash) return rejected("envelope_mismatch");
    if (grant.valid_for_s < 1 || grant.valid_for_s > ctx.env_valid_for_s ||
        grant.max_launches < 1 || grant.max_launches > ctx.env_max_launches)
                                                    return rejected("bounds");
    if (!ctx.allow_auto_launch)                     return rejected("site_config");
    if (grant.id.empty())                           return rejected("bad_grant");

    SvGrantResult r;
    r.ok      = true;
    r.changed = true;

    // one grant per run: a newer valid grant replaces the old one
    if (m_state == SvGrantState::VALID)
    {
        m_void_why = "replaced";
        r.journal  = "LAUNCH_GRANT_VOID replaced\n";
    }
    m_state = SvGrantState::VALID;
    m_grant = grant;
    m_grant.accepted_mono_ms = now_ms;
    m_grant.uses = 0;
    m_void_why.clear();
    r.journal += "LAUNCH_GRANT " + id8() + " by=" + grant.sender +
                 " (" + grant.by + ") valid=" + std::to_string(grant.valid_for_s) +
                 " uses=" + std::to_string(grant.max_launches);
    return r;
}


// ------------------------------------------------------------- void / revoke

SvGrantResult CSvLaunchGrant::voidGrant (const std::string& why)
{
    SvGrantResult r;
    if (m_state == SvGrantState::NONE || m_state == SvGrantState::VOID)
        return r;                                  // nothing to void
    if (m_state == SvGrantState::USED && why == "expired") return r;
    m_state    = SvGrantState::VOID;
    m_void_why = why;
    r.ok       = true;
    r.changed  = true;
    r.why      = why;
    r.journal  = "LAUNCH_GRANT_VOID " + why;
    return r;
}


SvGrantResult CSvLaunchGrant::revoke (const std::string& grant_id)
{
    // the wire broadcasts only id8 (status.launch.id) - a GCS that
    // reloaded mid-run knows just that prefix, so an 8+ char prefix of
    // the live id revokes too
    const bool match = grant_id == m_grant.id ||
        (grant_id.size() >= 8 &&
         m_grant.id.compare(0, grant_id.size(), grant_id) == 0);
    if (m_state != SvGrantState::VALID || !match)
    {
        // {a:"revoke_launch"} naming another id - the unit answers
        // rejected unknown_grant; no state change
        SvGrantResult r;
        r.ok      = false;
        r.changed = true;
        r.why     = "unknown_grant";
        return r;
    }
    return voidGrant("revoked");
}


SvGrantResult CSvLaunchGrant::use (const int64_t now_ms)
{
    (void) now_ms;
    SvGrantResult r;
    if (m_state != SvGrantState::VALID) return r;
    ++m_grant.uses;
    r.ok      = true;
    r.changed = true;
    if (m_grant.uses >= m_grant.max_launches)
    {
        m_state = SvGrantState::USED;
    }
    return r;
}


SvGrantResult CSvLaunchGrant::tick (const int64_t now_ms)
{
    SvGrantResult r;
    if (m_state != SvGrantState::VALID) return r;
    if (now_ms < m_grant.accepted_mono_ms + m_grant.valid_for_s * 1000)
        return r;
    return voidGrant("expired");
}


// -------------------------------------------------------------- persistence

Json CSvLaunchGrant::serialize (const int64_t now_ms,
                                const std::string& boot,
                                const std::string& pkg_hash,
                                const std::string& run) const
{
    const int64_t left_ms = (m_state == SvGrantState::VALID)
        ? m_grant.accepted_mono_ms + m_grant.valid_for_s * 1000 - now_ms
        : 0;
    return Json{
        {"v",             1},
        {"run",           run},
        {"pkg_hash",      pkg_hash},
        {"envelope_hash", m_grant.envelope_hash},
        {"grant",         Json{
            {"id",            m_grant.id},
            {"role",          m_grant.role},
            {"party",         m_grant.party},
            {"envelope_hash", m_grant.envelope_hash},
            {"valid_for_s",   m_grant.valid_for_s},
            {"max_launches",  m_grant.max_launches},
            {"by",            m_grant.by},
            {"gcs",           m_grant.gcs},
            {"sender",        m_grant.sender},
        }},
        {"st",      stateName()},
        {"uses",    m_grant.uses},
        {"why",     m_void_why},
        {"boot",    boot},
        {"mono",    now_ms},
        {"left_ms", left_ms > 0 ? left_ms : 0},
    };
}


SvGrantResult CSvLaunchGrant::restore (const Json& j,
                                     const std::string& boot,
                                     const std::string& pkg_hash,
                                     const std::string& run,
                                     const int64_t now_ms)
{
    SvGrantResult r;
    r.ok = true;
    if (!j.is_object()) return r;
    if (j.value("st", std::string()) != "valid") return r;   // none to restore

    // a different boot or a changed package/run/envelope -> void
    const std::string saved_boot = j.value("boot", std::string());
    if (saved_boot != boot)
    {
        m_state    = SvGrantState::VOID;
        m_void_why = "new_boot";
        r.changed  = true;
        r.journal  = "LAUNCH_GRANT_VOID new_boot";
        return r;
    }
    const std::string s_run  = j.value("run", std::string());
    const std::string s_pkg  = j.value("pkg_hash", std::string());
    const std::string s_env  = j.value("envelope_hash", std::string());
    if (s_run != run || s_pkg != pkg_hash)
    {
        m_state    = SvGrantState::VOID;
        m_void_why = "package_changed";
        r.changed  = true;
        r.journal  = "LAUNCH_GRANT_VOID package_changed";
        return r;
    }

    const Json g  = j.contains("grant") && j["grant"].is_object()
                  ? j["grant"] : Json::object();
    m_grant.id            = g.value("id", std::string());
    m_grant.role          = g.value("role", std::string());
    m_grant.party         = g.value("party", std::string());
    m_grant.envelope_hash = g.value("envelope_hash", std::string());
    m_grant.valid_for_s   = g.value("valid_for_s", 0);
    m_grant.max_launches  = g.value("max_launches", 0);
    m_grant.by            = g.value("by", std::string());
    m_grant.gcs           = g.value("gcs", std::string());
    m_grant.sender        = g.value("sender", std::string());
    m_grant.uses          = j.value("uses", 0);
    if (s_env != m_grant.envelope_hash)
    {
        m_state    = SvGrantState::VOID;
        m_void_why = "package_changed";
        r.changed  = true;
        r.journal  = "LAUNCH_GRANT_VOID package_changed";
        return r;
    }

    // CLOCK T1: the remaining time is the file's, decayed by elapsed mono
    const int64_t mono    = j.value("mono", now_ms);
    const int64_t left_ms = j.value("left_ms", 0);
    const int64_t left    = left_ms - (now_ms - mono);
    if (left <= 0)
    {
        m_state    = SvGrantState::VOID;
        m_void_why = "expired";
        r.changed  = true;
        r.journal  = "LAUNCH_GRANT_VOID expired";
        return r;
    }
    m_grant.accepted_mono_ms = now_ms - (m_grant.valid_for_s * 1000 - left);
    m_state = SvGrantState::VALID;
    r.changed = true;
    r.journal = "LAUNCH_GRANT " + id8() + " restored left=" +
                std::to_string(left / 1000) + "s uses=" +
                std::to_string(m_grant.uses);
    return r;
}
