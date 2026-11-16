#pragma once
/**
 * @file sv_approval.hpp
 * @brief P4B-09 - the approval state machine (pure, no IO).
 *
 * Physical actions are approval-gated: template/mission activations,
 * ground launches and hold-anchored payload actions raise a request the
 * GCS answers through an addressed sys.approval decision. This module
 * owns the pending table and the deadline rules; the IO shell
 * (sv_supervisor_parts/sv_supervisor_approval.cpp) raises requests from
 * core commands, feeds decisions/ticks and runs the continuations.
 *
 * Policies (de.package/2.3 `approval` field):
 *   "auto"                - no request at all (never reaches this table)
 *   "operator"            - a GCS approves or denies; silence past
 *                           timeout_s denies (params.approval_timeout_s,
 *                           default 120)
 *   {auto_with_veto: s}   - auto-grants s seconds after the raise unless
 *                           a GCS denies first
 *
 * All timers run on the vehicle's MONOTONIC clock (the caller passes
 * mono ms); fleet ms only stamps t_req for display. `launch` kind is
 * never auto - the shell guards that before a request is raised.
 */

#include <deque>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "../sv_types.hpp"

namespace de
{
namespace mission_supervisor
{
namespace approval
{

enum class SvApprovalKind
{
    ACTIVATE,   // activate mission/template <mission>
    LAUNCH,     // launch <mission> (disarmed ground-standby role)
    ACTION      // run action <action> at its hold row
};

inline const char* svApprovalKindName (const SvApprovalKind k)
{
    switch (k)
    {
        case SvApprovalKind::ACTIVATE: return "activate";
        case SvApprovalKind::LAUNCH:   return "launch";
        case SvApprovalKind::ACTION:   return "action";
    }
    return "?";
}

enum class SvApprovalPolicy
{
    OPERATOR,
    AUTO_VETO
};

/// the parsed `approval` field: "auto" needs no request (is_auto);
/// anything malformed degrades to OPERATOR (fail-closed - the package
/// validator rejects malformed ops at compile time anyway)
struct SvApprovalSpec
{
    bool             is_auto = false;
    SvApprovalPolicy policy  = SvApprovalPolicy::OPERATOR;
    int64_t          veto_s  = 0;    // AUTO_VETO: seconds to auto-grant
};

SvApprovalSpec svParseApprovalSpec (const Json_de& approval);

/// one pending approval request; `ctx` is the opaque continuation the
/// wiring re-reads on resolution (deferred activation ctx, action row...)
struct SvApprovalRequest
{
    std::string      req;            // uuid the GCS answers
    SvApprovalKind   kind = SvApprovalKind::ACTIVATE;
    std::string      mission;
    std::string      tid;            // world-model target link (optional)
    std::string      action;         // ACTION: "<ns>.<act>"
    std::string      summary;        // one-liner for the GCS row
    int64_t          t_req = 0;      // fleet ms at raise (display only)
    int64_t          raised_ms = 0;  // mono ms at raise (deadlines)
    int64_t          timeout_s = 120;
    int64_t          veto_s = 0;     // AUTO_VETO
    SvApprovalPolicy policy = SvApprovalPolicy::OPERATOR;
    Json_de          ctx;            // wiring-owned continuation
    std::string      dedup;          // non-empty: a pending equal key
                                     // suppresses a second raise

    /// mono ms the request resolves at on its own (operator timeout /
    /// veto grant) - 0 marks "never" (not used: both policies expire)
    int64_t deadlineMs () const
    {
        return raised_ms + ((policy == SvApprovalPolicy::AUTO_VETO)
                            ? veto_s : timeout_s) * 1000;
    }

    /// seconds until self-resolution, floored at 0 (the GCS shows the
    /// value verbatim - it never computes its own countdown)
    double leftS (const int64_t now_ms) const
    {
        const int64_t left = deadlineMs() - now_ms;
        return left <= 0 ? 0.0 : left / 1000.0;
    }

    const char* policyName () const
    {
        return (policy == SvApprovalPolicy::AUTO_VETO) ? "auto_with_veto"
                                                       : "operator";
    }
};

enum class SvApprovalOutcome
{
    GRANTED,    // approve decision, or the veto window elapsed
    DENIED,     // deny decision
    TIMEOUT     // operator silence past timeout_s
};

struct SvApprovalResolution
{
    SvApprovalOutcome  outcome = SvApprovalOutcome::DENIED;
    SvApprovalRequest  req;          // a copy - the row is already gone
    std::string        by;           // decider party / "auto_with_veto" /
                                     // "timeout"
};

/**
 * @brief the pending-approvals table. No IO and no clocks: raise() and
 *  decide() return synchronously, tick() collects self-resolutions.
 *  All ms parameters are vehicle-monotonic.
 */
class CSvApproval
{
    public:

        /**
         * @brief register a request. `r.req` must be a fresh id (the
         *  caller mints it). A non-empty `dedup` equal to a pending
         *  request's returns that request instead (is_new=false) - the
         *  same trigger re-firing never doubles the GCS queue.
         */
        const SvApprovalRequest* raise (const SvApprovalRequest& r,
                                        bool& is_new);

        /**
         * @brief a sys.approval decision {req, decision, by}. Returns
         *  true and fills `out` when it resolved a pending request;
         *  false for an unknown/duplicate req (the GCS resends a
         *  decision while the row lingers - those are duplicates, not
         *  errors).
         */
        bool decide (const std::string& req, const std::string& decision,
                     const std::string& by, SvApprovalResolution& out);

        /// true when `req` resolved already this boot (duplicate-decision
        /// suppression for the GCS resend-while-pending loop)
        bool resolvedRecently (const std::string& req) const
        { return m_resolved.count(req) != 0; }

        /// self-resolutions due at `now_ms`: veto grants and operator
        /// timeouts, one entry per request
        void tick (const int64_t now_ms,
                   std::vector<SvApprovalResolution>& out);

        /// the 1087 `approvals` array: pending rows, raise order
        Json_de pendingJson (const int64_t now_ms) const;

        /**
         * MP-0440 (D13): the pending table + the resolved set for the
         * run file. `raised_ms` persists as an age (now_ms - t) so the
         * reboot's downtime counts toward the deadline - the same
         * convention as the run file's rs_age_s; a row past its window
         * self-resolves on the first tick after the restore.
         */
        Json_de stateJson (const int64_t now_ms) const;
        /// rebuild the table from stateJson() output (clears first).
        /// down_ms is the reboot downtime, counted toward every stamp
        /// (DE-0195)
        void restoreState (const Json_de& saved, const int64_t now_ms,
                           int64_t down_ms = 0);

        const SvApprovalRequest* find (const std::string& req) const;
        bool empty () const { return m_pending.empty(); }
        /// true while any request for `mission` still waits for a decision
        bool hasPendingFor (const std::string& mission) const
        {
            for (const auto& kv : m_pending)
                if (kv.second.mission == mission) return true;
            return false;
        }
        void clear ()
        {
            m_pending.clear();
            m_resolved.clear();
            m_resolved_order.clear();
        }

    private:

        void noteResolved (const std::string& req);

        // req id -> request; a second map preserves raise order for the
        // 1087 array (std::map key order != insertion order)
        std::map<std::string, SvApprovalRequest> m_pending;
        std::deque<std::string>                  m_pending_order;
        // recently resolved req ids (capped) - a resent decision for one
        // is a duplicate, never a fresh answer
        std::set<std::string>    m_resolved;
        std::deque<std::string>  m_resolved_order;
};

} // namespace approval
} // namespace mission_supervisor
} // namespace de
