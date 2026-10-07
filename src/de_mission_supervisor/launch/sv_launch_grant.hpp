#ifndef SV_LAUNCH_GRANT_HPP_
#define SV_LAUNCH_GRANT_HPP_

/**
 * @file sv_launch_grant.hpp
 * @brief P4F-05 — the vehicle-side launch grant store (pure: no IO, no
 *  clock; the shell feeds `now_ms` and does the file writes).
 *
 *  One grant binds one unit, one run and one envelope hash. A grant
 *  arrives only through a 1094 `authorize` and leaves through
 *  `revoke_launch`, a run/engine transition, expiry, or a reboot /
 *  package change detected at restore.
 *
 *  States: none -> valid -> void | used. A newer valid grant replaces
 *  the live one (uses reset) - the replaced one journals VOID replaced.
 */

#include <cstdint>
#include <string>

#include "../sv_types.hpp"          // Json_de + the supervisor types

namespace de {
namespace mission_supervisor {

enum class SvGrantState
{
    NONE,
    VALID,
    VOID,
    USED,
};

/// the grant object the 1094 `authorize` verb carries (wire: grant.{…})
struct SvLaunchGrantRecord
{
    std::string id;
    std::string role;
    std::string party;              // the unit this grant is for
    std::string envelope_hash;      // "sha256:…" of the package envelope
    int64_t     valid_for_s = 0;
    int         max_launches = 0;
    std::string by;                 // operator display (not verified)
    std::string gcs;                // the authorizing GCS party
    std::string sender;             // authenticated 1094 sender - decider of record
    int64_t     accepted_mono_ms = 0;
    int         uses = 0;
};

/// the shell-side facts an authorize checks against (all resolved by caller)
struct SvGrantCtx
{
    bool        bound = false;          // READY/RUNNING/PAUSED on `run`
    std::string run;                    // the run this unit is bound to
    std::string self_party;             // this unit's own party id
    std::string pkg_role;               // package.role
    bool        has_envelope = false;   // package.launch present
    std::string pkg_envelope_hash;      // package.launch.envelope_hash
    int64_t     env_valid_for_s = 0;    // envelope.valid_for_s
    int         env_max_launches = 0;   // envelope.max_launches
    bool        allow_auto_launch = false;  // sv_allow_auto_launch site switch
};

/// one store call's outcome; the shell journals `journal` and, when
/// `changed`, replies {a:"grant",…} and marks the status dirty
struct SvGrantResult
{
    bool        ok = false;
    bool        changed = false;
    std::string why;                    // reject/void reason (wire-stable)
    std::string journal;                // LAUNCH_GRANT* line ("" = none)
};

class CSvLaunchGrant
{
public:
    /** 1094 authorize -> accept or reject; every reject path names `why`. */
    SvGrantResult accept (const SvLaunchGrantRecord& grant,
                          const SvGrantCtx& ctx, const int64_t now_ms);
    /** void the current grant (revoked|abort|re_prepare|run_end|fault|
     *  expired|new_boot|package_changed); no-op when none/void already. */
    SvGrantResult voidGrant (const std::string& why);
    /** {a:"revoke_launch"} names an id: current -> revoked, another id ->
     *  rejected `unknown_grant` (no state change). */
    SvGrantResult revoke (const std::string& grant_id);
    /** arm ok -> consume one use; `uses == max_launches` flips to used. */
    SvGrantResult use (const int64_t now_ms);
    /** expiry check - void("expired") past accepted + valid_for_s. */
    SvGrantResult tick (const int64_t now_ms);

    SvGrantState state () const { return m_state; }
    /// wire word: none | valid | void | used
    const char*  stateName () const;
    const SvLaunchGrantRecord* current () const
    {
        return m_state == SvGrantState::NONE ? nullptr : &m_grant;
    }
    /// seconds left on the validity window, floored at 0 (CLOCK T1 -
    /// the GCS shows this verbatim, never recomputes)
    int64_t leftS (const int64_t now_ms) const;
    int usesLeft () const;
    /// display prefix of the grant id (first 8 chars)
    std::string id8 () const;
    /// the terminal void reason ("" while valid)
    const std::string& voidWhy () const { return m_void_why; }

    // ------------------------------------------------ persistence (pure)

    /// the de_launch_grant.json content while valid (written on accept,
    /// void transitions and use by the shell, and refreshed every 60 s)
    Json_de serialize (const int64_t now_ms, const std::string& boot,
                       const std::string& pkg_hash, const std::string& run) const;
    /**
     * Restore a serialized grant. Same boot: left = left_ms -
     * (now - mono); left <= 0 -> void("expired"). A different boot ->
     * void("new_boot"); a run/pkg/envelope hash mismatch ->
     * void("package_changed"). A non-"valid" record restores as none.
     */
    SvGrantResult restore (const Json_de& j, const std::string& boot,
                           const std::string& pkg_hash,
                           const std::string& run, const int64_t now_ms);

private:
    SvGrantState        m_state = SvGrantState::NONE;
    SvLaunchGrantRecord m_grant;
    std::string         m_void_why;
};

} // namespace mission_supervisor
} // namespace de

#endif // SV_LAUNCH_GRANT_HPP_
