/**
 * @file sv_supervisor_approval.cpp
 * @brief CSupervisor - P4B-09 approval wiring + the controlled launch
 *  stepper.
 *
 * The pure CSvApproval table owns pending requests; this file is the IO
 * shell around it:
 *   - APPROVAL_REQ commands raise requests (deduped), journaled
 *     APPROVAL_REQ and mirrored into the 1087 "approvals" array.
 *   - an accepted sys.approval 1090 envelope {req, decision, by}
 *     resolves a pending request; the tick resolves operator timeouts
 *     and auto_with_veto grants. Outcomes journal APPROVAL_OK /
 *     APPROVAL_DENIED / APPROVAL_TIMEOUT and re-enter the core's
 *     continuation (onActivationApproved/Denied, onActionApproved/
 *     Denied).
 *   - NAV_LAUNCH runs the ground-launch sequence: a load-only "upload"
 *     (only when the segment is not already on the FC), "preflight",
 *     a non-forced "arm", then the plain "goto" in AUTO carrying the
 *     core's pending nav id. Steps 1-3 abort the activation softly
 *     (journal + error, the vehicle stays on the ground); the goto
 *     resolves through the normal activation path.
 */

#include "sv_supervisor_internal.hpp"
#include "../inst/de_inst.hpp"


// ---------------------------------------------------------------- raise

void CSupervisor::approvalRaiseLocked (const SvCommand& c,
                                       std::vector<SvCommand>& out)
{
    const Json_de& p = c.payload;
    if (!p.is_object()) return;
    const int64_t now = nowMs();

    const std::string kind_s = p.value("kind", "");
    approval::SvApprovalKind kind = approval::SvApprovalKind::ACTIVATE;
    if (kind_s == "launch")     kind = approval::SvApprovalKind::LAUNCH;
    else if (kind_s == "action") kind = approval::SvApprovalKind::ACTION;

    const Json_de policy = p.contains("policy") ? p["policy"] : Json_de(nullptr);
    approval::SvApprovalSpec spec = approval::svParseApprovalSpec(policy);
    // "auto" never raises a request (the core only emits APPROVAL_REQ
    // for other fields) - degrade a stray one to operator, fail-closed
    if (spec.is_auto) spec = approval::SvApprovalSpec();
    // a launch request is operator-only whatever the policy field says
    if (kind == approval::SvApprovalKind::LAUNCH)
        spec = approval::SvApprovalSpec();

    approval::SvApprovalRequest r;
    r.req     = makeRunId();            // uuid-shaped, fresh per raise
    r.kind    = kind;
    r.mission = p.value("mission", c.name);
    r.action  = p.value("action", "");
    r.policy  = spec.policy;
    r.veto_s  = spec.veto_s;
    r.raised_ms = now;
    r.t_req   = (m_clock.clockQuality(now) >= 1) ? m_clock.nowFleet(now) : 0;
    r.dedup   = p.value("dedup", "");
    // params.approval_timeout_s (default 120) - the operator window
    r.timeout_s = 120;
    if (m_core.hasPackage() && m_core.package().params.is_object())
    {
        const Json_de t = m_core.package().params.value("approval_timeout_s",
                                                        Json_de());
        if (t.is_number()) r.timeout_s = t.get<int64_t>();
    }
    if (r.timeout_s <= 0) r.timeout_s = 120;
    // the continuation stays opaque: {cont:<the core's ctx>,once_key}
    const Json_de cont = p.contains("ctx") ? p["ctx"] : Json_de(nullptr);
    r.ctx = {{"cont", cont},
             {"once_key", p.value("once_key", std::string())}};
    // the world-model link for the GCS row (target the trigger named)
    if (cont.is_object() && cont.contains("event"))
        r.tid = inst::svInstEventTid(cont["event"]);
    switch (kind)
    {
        case approval::SvApprovalKind::LAUNCH:
            r.summary = "launch " + r.mission + " (ground start)";
            break;
        case approval::SvApprovalKind::ACTION:
            r.summary = r.action + " on " + r.mission;
            break;
        default:
            r.summary = "activate " + r.mission;
            break;
    }

    // P4F-05: the launch grant's pre-approval (kind "launch" only). A
    // `refused` array on the payload means the core's route check already
    // refused it - this IS the live fallback raise (D3), never re-decided.
    if (kind == approval::SvApprovalKind::LAUNCH &&
        !(p.contains("refused") && p["refused"].is_array()))
    {
        const SvLaunchTrigger trig = launchTriggerFor(cont);
        const std::vector<std::string> prov = svLaunchProvenance(
            trig, m_core.launchEnvelope(), m_op_party_roles);
        double site_min_bat = -1;
        if (m_core.hasPackage() && m_core.package().params.is_object())
        {
            const Json_de b = m_core.package().params.value(
                                  "launch_min_bat", Json_de());
            if (b.is_number()) site_min_bat = b.get<double>();
        }
        const SvLaunchVerdict v = svLaunchTriggerDecision(
            m_launch_grant.state(), m_core.launchEnvelope(),
            r.mission, prov, (double) m_health_battery_pct, site_min_bat);
        if (v.decision == SvLaunchDecision::GRANTED)
        {
            // the grant covers this launch - no request is raised; the
            // continuation re-enters with the grant kind so the core
            // route-checks and flags the NAV_LAUNCH (X12)
            out.push_back(SvCommand::journal("LAUNCH_AUTH " + r.mission +
                                             " grant=" +
                                             m_launch_grant.id8()));
            m_status_dirty = true;
            std::vector<SvCommand> cc = m_core.onActivationApproved(
                r.mission, cont, "launch_grant", now);
            out.insert(out.end(), cc.begin(), cc.end());
            return;
        }
        if (v.decision == SvLaunchDecision::REFUSED)
        {
            // D3: the refusal is journaled and rides the live request's
            // summary so the operator sees exactly what failed
            std::string joined;
            for (const std::string& w : v.reasons)
            {
                if (!joined.empty()) joined += ",";
                joined += w;
            }
            out.push_back(SvCommand::journal("LAUNCH_REFUSED " + r.mission +
                                             " " + joined));
            m_launch_last_refusal = joined;
            r.summary += " - grant refused: " + joined;
        }
        // NO_GRANT: the P4B-09 path runs byte-identical
    }

    bool is_new = false;
    const approval::SvApprovalRequest* raised = m_approval.raise(r, is_new);
    if (raised == nullptr || !is_new)
    {
        // the same trigger re-fired while the request pends - the
        // pending row covers it (a decision answers both)
        return;
    }
    out.push_back(SvCommand::journal("APPROVAL_REQ " + kind_s + " " +
                                     r.mission + " req=" + r.req));
    out.push_back(SvCommand::status());
    m_status_dirty  = true;
    m_persist_dirty = true;     // MP-0440 (D13): the pending row joins
                                // the run file on the next tick
}


// ---------------------------------------------------------------- resolve

void CSupervisor::approvalResolveLocked (
        const approval::SvApprovalResolution& res, const int64_t now,
        std::vector<SvCommand>& out)
{
    const approval::SvApprovalRequest& r = res.req;
    const char* kind_s = svApprovalKindName(r.kind);
    switch (res.outcome)
    {
        case approval::SvApprovalOutcome::GRANTED:
            out.push_back(SvCommand::journal("APPROVAL_OK " + r.req +
                                             " by " + res.by));
            break;
        case approval::SvApprovalOutcome::DENIED:
            out.push_back(SvCommand::journal("APPROVAL_DENIED " + r.req +
                                             " by " + res.by));
            break;
        case approval::SvApprovalOutcome::TIMEOUT:
            out.push_back(SvCommand::journal("APPROVAL_TIMEOUT " + r.req));
            break;
    }
    out.push_back(SvCommand::status());
    m_status_dirty  = true;
    m_persist_dirty = true;     // MP-0440 (D13): the resolution moves
                                // into the run file's resolved list

    const Json_de cont = (r.ctx.is_object() && r.ctx.contains("cont"))
                       ? r.ctx["cont"] : r.ctx;
    const std::string once_key =
        (r.ctx.is_object()) ? r.ctx.value("once_key", std::string())
                            : std::string();

    std::vector<SvCommand> cc;
    if (res.outcome == approval::SvApprovalOutcome::GRANTED)
    {
        if (r.kind == approval::SvApprovalKind::ACTION)
            cc = m_core.onActionApproved(cont, now);
        else
            cc = m_core.onActivationApproved(r.mission, cont, kind_s, now);
    }
    else
    {
        // denied and timed out share the fail-safe tail
        if (r.kind == approval::SvApprovalKind::ACTION)
            cc = m_core.onActionDenied(r.action,
                    (cont.is_object() && cont.contains("row_index") &&
                     cont["row_index"].is_number())
                        ? cont["row_index"].get<int>() : -1);
        else
            cc = m_core.onActivationDenied(r.mission, once_key, now);
    }
    out.insert(out.end(), cc.begin(), cc.end());
}


void CSupervisor::approvalEventLocked (const bus::SvEvEnvelope& e,
                                       const int64_t now,
                                       std::vector<SvCommand>& out)
{
    // the wire envelope reached us over an accepted 1090 - the bus
    // already validated op/run/src/seq. "Addressed to the vehicle":
    // an explicit payload "to" (party id) must name THIS unit, and the
    // req must match a pending local request (only the raising vehicle
    // holds it) - anything else is dropped silently (a resent decision
    // for a resolved row lands here by design - the GCS retries until
    // the request leaves the status).
    const Json_de& p = e.p;
    if (!p.is_object()) return;
    // only the operator's GCS may decide: a GCS envelope carries no op
    // role and its src is not a bound op party. A peer vehicle sees the
    // pending req in the broadcast 1087 status and must never be able to
    // approve another vehicle's launch / release.
    if (!e.role.empty() || m_op_party_roles.count(e.src) != 0)
    {
        out.push_back(SvCommand::journal(
            "sys.approval rejected (sender " + e.src + " is a vehicle)"));
        return;
    }
    if (p.contains("to") && p["to"].is_string())
    {
        const std::string self =
            de::CAndruavUnitMe::getInstance().getUnitInfo().party_id;
        if (p["to"].get<std::string>() != self)
            return;             // addressed to another vehicle
    }
    const std::string req      = p.value("req", "");
    const std::string decision = p.value("decision", "");
    // the authenticated envelope src is the decider of record; the
    // payload "by" is display-only and never replaces it in the journal
    const std::string by       = e.src;
    approval::SvApprovalResolution res;
    if (!m_approval.decide(req, decision, by, res))
    {
        if (req.empty() ||
            (decision != "approve" && decision != "deny"))
            out.push_back(SvCommand::journal(
                "sys.approval ignored (bad payload)"));
        return;
    }
    approvalResolveLocked(res, now, out);
}


void CSupervisor::approvalTickLocked (const int64_t now,
                                      std::vector<SvCommand>& out)
{
    if (m_approval.empty()) return;
    std::vector<approval::SvApprovalResolution> res;
    m_approval.tick(now, res);
    for (const approval::SvApprovalResolution& r : res)
        approvalResolveLocked(r, now, out);
}


void CSupervisor::approvalResetLocked ()
{
    m_approval.clear();
    m_launch.active = false;
}


// ---------------------------------------------------------------- launch
// stages: 1 upload (load-only) - 2 preflight - 3 arm - 4 goto (AUTO)

void CSupervisor::launchStepLocked (std::vector<SvCommand>& out,
                                    Json_de& send)
{
    send = Json_de(nullptr);
    // the step's result owns a deadline - a lost result must not leave
    // a half-launched sequence pending forever (the tick aborts it)
    m_launch.deadline_ms = nowMs() + SV_LAUNCH_STEP_TIMEOUT_MS;
    switch (m_launch.stage)
    {
        case 1:
        {
            // P4B-09 cond 4: the segment writes while DISARMED, load-only
            // (no AUTO step - that is what separates "upload" from
            // "upload_start"). A dynamic segment's upload flips the run
            // to paged mode exactly like the NAV_GOTO path does.
            const SvMission* m = (m_core.hasPackage())
                ? m_core.package().missionOfSeq(m_launch.pkg_seq)
                : nullptr;
            // MP-0492: an amended mission's appended segment flips the
            // run to paged exactly like a dynamic one
            if (m != nullptr && !m_paged &&
                (m->is_dynamic || m_core.isAmendedMission(m->id)))
            {
                m_paged = true;
                m_core.setPagedUploads(true);
                out.push_back(SvCommand::journal(
                    std::string(m->is_dynamic ? "first dynamic"
                                              : "first amended") +
                    " segment - run is now paged"));
            }
            // P2-10: like upload_start - the adapter holds LOITER/BRAKE
            // during the write; those mode reports are expected
            m_core.noteUploadStartInFlight();
            m_launch.step_nav_id = ++m_io_nav_counter;
            out.push_back(SvCommand::journal(
                "launch: uploading segment " + m_launch.mission_id +
                " seqs " + std::to_string(m_launch.segment.start) + "-" +
                std::to_string(m_launch.segment.end) + " (load-only)"));
            send = {{"a", "upload"}, {"id", m_launch.step_nav_id},
                    {"items", fcItemsJson(m_core.package(),
                                          m_launch.segment.start,
                                          m_launch.segment.end)}};
            break;
        }
        case 2:
            // P4B-09 cond 5: the read-only preflight - min_bat rides
            // op.params.launch_min_bat (adapter default 60). P4F-05: a
            // grant launch takes the tighter of that and the envelope's
            // min_bat (the same floor the pre-approval checked);
            // MP-0518: an auto launch inside the envelope takes it too
            m_launch.step_nav_id = ++m_io_nav_counter;
            send = {{"a", "preflight"}, {"id", m_launch.step_nav_id}};
            if (m_core.hasPackage() && m_core.package().params.is_object())
            {
                const Json_de b = m_core.package().params.value(
                                      "launch_min_bat", Json_de());
                if (b.is_number()) send["min_bat"] = b;
            }
            if ((m_launch.grant || m_launch.envelope) &&
                m_core.hasLaunchEnvelope())
            {
                const double env_bat = m_core.launchEnvelope().min_bat;
                const double cur = send.contains("min_bat") &&
                                   send["min_bat"].is_number()
                                 ? send["min_bat"].get<double>() : 60.0;
                send["min_bat"] = std::max(cur, env_bat);
            }
            out.push_back(SvCommand::journal("launch: preflight"));
            break;
        case 3:
            // P4B-09 cond 6: a plain non-forced arm - the FC keeps the
            // final say; the result lands on the armed report
            m_launch.step_nav_id = ++m_io_nav_counter;
            send = {{"a", "arm"}, {"id", m_launch.step_nav_id}};
            out.push_back(SvCommand::journal("launch: arming (non-forced)"));
            break;
        case 4:
            // the final goto carries the CORE's nav id - its result
            // resolves the ACTIVATING wait like any NAV_GOTO
            m_launch.step_nav_id = m_launch.nav_id;
            send = {{"a", "goto"}, {"id", m_launch.nav_id},
                    {"seq", m_launch.fc_seq}, {"auto", true}};
            out.push_back(SvCommand::journal(
                "launch: goto fc seq " + std::to_string(m_launch.fc_seq) +
                " in AUTO"));
            break;
        default:
            break;
    }
}


void CSupervisor::launchAbortLocked (const std::string& why,
                                     const int64_t now,
                                     std::vector<SvCommand>& out)
{
    m_launch = SvLaunchState();
    // the activation aborts cleanly - NOT a fault: the op keeps running,
    // the vehicle stays disarmed on the ground, a later trigger can
    // raise a fresh request
    std::vector<SvCommand> ac = m_core.onActivationAborted(why, now);
    out.insert(out.end(), ac.begin(), ac.end());
    out.push_back(SvCommand::error("launch aborted: " + why));
}


void CSupervisor::launchStart (const SvCommand& c)
{
    Json_de send;
    std::vector<SvCommand> cmds;
    {
        std::lock_guard<std::recursive_mutex> lock(m_lock);
        const int64_t now = nowMs();
        const SvMission* m = (m_core.hasPackage())
                           ? m_core.package().missionOfSeq(c.seq)
                           : nullptr;
        if (m_launch.active)
        {
            // a second launch must not kill the one already flying -
            // abort only this activation's ACTIVATING wait (soft)
            std::vector<SvCommand> ac = m_core.onActivationAborted(
                "launch already in progress", now);
            cmds.insert(cmds.end(), ac.begin(), ac.end());
        }
        else if (m == nullptr)
        {
            std::vector<SvCommand> ac = m_core.onActivationAborted(
                "no mission owns seq " + std::to_string(c.seq), now);
            cmds.insert(cmds.end(), ac.begin(), ac.end());
        }
        else if (m_last_armed)
        {
            // the vehicle armed between the grant and now (the operator
            // did it, or a report raced) - the plain goto path resolves
            // the ACTIVATING wait exactly like NAV_GOTO
            const bool m_amended = m_core.isAmendedMission(m->id);
            const SvNavPlan plan =
                m->is_dynamic
                    ? svNavPlanForSeqDynamic(*m, m_loaded_segment, c.seq)
                    : m_amended
                    ? svNavPlanForSeqAmended(*m, m_loaded_segment, c.seq)
                    : svNavPlanForSeq(m_core.package(), m_paged,
                                      m_loaded_segment, c.seq);
            if (plan.upload)
            {
                m_upload_pending = {true, c.nav_id,
                                    svSegmentFor(*plan.mission), c.seq,
                                    now + SV_LOAD_TIMEOUT_MS};
                if ((plan.mission->is_dynamic || m_amended) && !m_paged)
                {
                    m_paged = true;
                    m_core.setPagedUploads(true);
                    cmds.push_back(SvCommand::journal(
                        std::string(plan.mission->is_dynamic
                                    ? "first dynamic" : "first amended") +
                        " segment - run is now paged"));
                }
                m_core.noteUploadStartInFlight();
                cmds.push_back(SvCommand::journal(
                    "launch: already armed - " +
                    std::string(plan.mission->is_dynamic ? "dynamic"
                              : m_amended ? "amended" : "paged") +
                    " upload_start mission " + plan.mission->id));
                send = {{"a", "upload_start"}, {"id", c.nav_id},
                        {"items", fcItemsJson(m_core.package(),
                                              plan.mission->seg_start,
                                              plan.mission->seg_end)},
                        {"start", plan.fc_seq}, {"fail", "rtl"}};
            }
            else if (plan.fc_seq >= 1)
            {
                cmds.push_back(SvCommand::journal(
                    "launch: already armed - plain goto"));
                send = {{"a", "goto"}, {"id", c.nav_id},
                        {"seq", plan.fc_seq}, {"auto", true}};
            }
            else
            {
                std::vector<SvCommand> ac = m_core.onAdapterFault(
                    "nav target pkg seq " + std::to_string(c.seq) +
                    " outside every segment");
                cmds.insert(cmds.end(), ac.begin(), ac.end());
            }
        }
        else
        {
            m_launch.nav_id     = c.nav_id;
            m_launch.pkg_seq    = c.seq;
            m_launch.mission_id = m->id;
            // P4F-05: a granted launch - stage 2 merges the envelope's
            // min_bat and the arm consumes a use + arms the backstop.
            // MP-0518: a signed-plan auto launch inside a declared
            // envelope merges the same min_bat but never consumes a use
            m_launch.grant      = c.payload.is_object() &&
                                  c.payload.value("grant", false);
            m_launch.envelope   = c.payload.is_object() &&
                                  c.payload.value("envelope", false);

            // MP-0492: an amended mission's appended segment rides
            // upload_start exactly like a dynamic one
            const bool m_amended =
                !m->is_dynamic && m_core.isAmendedMission(m->id);
            const SvNavPlan plan =
                m->is_dynamic
                    ? svNavPlanForSeqDynamic(*m, m_loaded_segment, c.seq)
                    : m_amended
                    ? svNavPlanForSeqAmended(*m, m_loaded_segment, c.seq)
                    : svNavPlanForSeq(m_core.package(), m_paged,
                                      m_loaded_segment, c.seq);
            if (!plan.upload && plan.fc_seq < 1)
            {
                launchAbortLocked("launch seq " + std::to_string(c.seq) +
                                  " outside every segment", now, cmds);
            }
            else
            {
                m_launch.active  = true;
                m_launch.fc_seq  = plan.fc_seq;
                if (plan.upload)
                {
                    m_launch.segment = svSegmentFor(*plan.mission);
                    m_launch.stage   = 1;
                }
                else
                {
                    // the FC already holds the segment (full layout or
                    // this paged segment) - straight to preflight
                    m_launch.stage = 2;
                }
                cmds.push_back(SvCommand::journal(
                    "launch: controlled launch of " + m_launch.mission_id +
                    " (nav id=" + std::to_string(c.nav_id) + ")"));
                launchStepLocked(cmds, send);
            }
        }
    }
    if (send.is_object()) sendNavAction(send);
    execCommands(cmds);
}


bool CSupervisor::launchResultLocked (const int nav_id, const bool ok,
                                      const std::string& err,
                                      const int64_t now,
                                      std::vector<SvCommand>& out,
                                      Json_de& send)
{
    send = Json_de(nullptr);
    if (!m_launch.active || nav_id != m_launch.step_nav_id) return false;

    if (!ok)
    {
        // a stage-1..3 refusal aborts the launch (the vehicle never
        // armed); the stage-4 goto is the core's pending nav - an
        // ordinary activation failure (faults like any NAV_GOTO)
        if (m_launch.stage < 4)
        {
            const std::string what =
                (m_launch.stage == 1) ? "upload" :
                (m_launch.stage == 2) ? "preflight" : "arm";
            launchAbortLocked("launch " + what + " failed: " + err,
                              now, out);
            return true;
        }
        const int core_nav_id = m_launch.nav_id;
        m_launch = SvLaunchState();
        std::vector<SvCommand> cc = m_core.onNavResult(core_nav_id, false,
                                                     err, now);
        out.insert(out.end(), cc.begin(), cc.end());
        return true;
    }

    switch (m_launch.stage)
    {
        case 1:
            // the segment is on the FC - it becomes the loaded one
            // (paged semantics from here; seq reports rebase by it)
            m_loaded_segment = m_launch.segment;
            if (!m_paged)
            {
                m_paged = true;
                m_core.setPagedUploads(true);
                out.push_back(SvCommand::journal(
                    "launch upload done - run is now paged"));
            }
            out.push_back(SvCommand::journal(
                "launch: segment " + m_loaded_segment.mission +
                " uploaded (disarmed)"));
            m_launch.stage = 2;
            launchStepLocked(out, send);
            break;
        case 2:
            out.push_back(SvCommand::journal("launch: preflight passed"));
            m_launch.stage = 3;
            launchStepLocked(out, send);
            break;
        case 3:
            out.push_back(SvCommand::journal("launch: armed"));
            // P4F-05: a grant launch consumes one use only when arm
            // actually succeeded; the max_flight_s backstop arms here
            if (m_launch.grant)
            {
                const SvGrantResult u = m_launch_grant.use(now);
                const SvLaunchGrantRecord* g = m_launch_grant.current();
                out.push_back(SvCommand::journal(
                    "LAUNCH_GO grant=" + m_launch_grant.id8() + " use=" +
                    std::to_string(g != nullptr ? g->uses : 0) + "/" +
                    std::to_string(g != nullptr ? g->max_launches : 0)));
                m_unattended.active      = true;
                m_unattended.grant_id    = m_launch_grant.id8();
                m_unattended.deadline_ms =
                    now + (int64_t) (m_core.launchEnvelope().max_flight_s *
                                     1000.0);
                launchGrantApply(u);    // {a:"grant"} broadcast + persist
            }
            m_launch.stage = 4;
            launchStepLocked(out, send);
            break;
        case 4:
        {
            // the goto's result IS the core's pending nav result -
            // forward it so ACTIVATING resolves like a plain NAV_GOTO
            const int core_nav_id = m_launch.nav_id;
            m_launch = SvLaunchState();
            std::vector<SvCommand> cc = m_core.onNavResult(core_nav_id,
                                                         true, "", now);
            out.insert(out.end(), cc.begin(), cc.end());
            break;
        }
        default:
            break;
    }
    return true;
}
