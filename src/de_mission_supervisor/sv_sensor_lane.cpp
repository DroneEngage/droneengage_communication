/**
 * @file sv_sensor_lane.cpp
 * @brief CSensorLane - the supervisor's sensor lane (TASK-SU-02).
 *
 * Pure decision machine: every input returns vector<SvCommand> and the
 * IO layer executes them. Journal lines are prefixed "S:" so they can be
 * told apart from the nav lane's. The lane never emits an FC command -
 * a branch into a flight mission surfaces as NAV_ACTIVATE for the IO
 * layer to route into CSupervisorCore (which owns the arming check).
 */

#include <algorithm>

#include "sv_sensor_lane.hpp"
#include "inst/de_inst.hpp"
#include "../de_common/de_databus/cap_schema.hpp"

using namespace de::mission_supervisor;

// restore floor: a slot's saved deadline/repeat is re-armed with at
// least this much room (P2-11: deadline is max(saved_left, 5 s))
constexpr int64_t SV_SENSOR_RESTORE_MIN_MS = 5000;


std::set<std::string> de::mission_supervisor::svClaimKeys (
        const SvMission& m, const ISvCapRegistryView* reg)
{
    std::set<std::string> keys;
    for (const std::string& ns : m.claims)
    {
        const Json_de advert =
            (reg != nullptr) ? reg->advertOf(ns) : Json_de();
        const std::string prefix = ns + ".";

        // the mission's own do/on_exit actions under this namespace; an
        // alias resolves to the canonical action so both spell one key
        std::set<std::string> acts;
        bool ns_wide = !advert.is_object()
                    || !advert.value("actions", Json_de()).is_object();
        const auto collect = [&] (const std::string& full)
        {
            if (ns_wide) return;
            if (full.compare(0, prefix.size(), prefix) != 0) return;
            const std::string canonical =
                de::comm::capCanonicalAction(advert, full.substr(prefix.size()));
            const Json_de* act = canonical.empty()
                                 ? nullptr
                                 : de::comm::capFindAction(advert, canonical);
            if (act == nullptr || !act->is_object()
                || act->value("claim", "ns") != "action")
            {
                ns_wide = true;
                return;
            }
            acts.insert(canonical);
        };
        for (const SvSensorStep& st : m.steps)
        {
            if (st.kind == SvSensorStepKind::DO) collect(st.action);
            // MP-0215: a perceive step claims perceive.configure (and its
            // exit restore) - both ride the 'perceive' namespace; the
            // resolved perceive_<cam_id> member (MP-0214 per-camera
            // adverts) is claimed too so two differently-pinned steps
            // collide on the real namespace
            else if (st.kind == SvSensorStepKind::PERCEIVE)
            {
                collect("perceive.configure");
                collect("perceive.restore");
                if (reg != nullptr)
                {
                    const std::string cam =
                        (st.with.contains("cam") && st.with["cam"].is_string())
                            ? st.with["cam"].get<std::string>() : "";
                    const std::string resolved =
                        reg->resolveCamNamespace("perceive", cam);
                    if (!resolved.empty() && resolved != "perceive")
                        keys.insert(resolved);
                }
            }
            // MP-0217: a track step invokes visual_tracker.lock (and the
            // exit's unlock). Its cam routes at run time, so the whole
            // visual_tracker_<cam_id> family is claimed - a step that may
            // lock any tracker collides with every tracker claim
            else if (st.kind == SvSensorStepKind::TRACK)
            {
                collect("visual_tracker.lock");
                collect("visual_tracker.unlock");
                if (reg != nullptr)
                    for (const std::string& n : reg->namespaces())
                        if (n.compare(0, 15, "visual_tracker_") == 0)
                            keys.insert(n);
            }
        }
        for (const SvExitAction& x : m.on_exit) collect(x.action);

        if (ns_wide || acts.empty())
            keys.insert(ns);
        else
            for (const std::string& a : acts) keys.insert(prefix + a);
    }
    return keys;
}


bool de::mission_supervisor::svResolveTrackTarget (
        const std::vector<world::WmTarget>& targets,
        const std::map<std::string, world::WmDetection>& detections,
        const Json_de& selector, SvTrackLockTarget& out)
{
    if (!selector.is_object()) return false;
    const std::string sel_target =
        (selector.contains("target") && selector["target"].is_string())
            ? selector["target"].get<std::string>() : "";
    if (sel_target.empty()) return false;      // only {target} resolves here

    // detections carry cam_id only inside the original payload
    const auto det_cam = [] (const world::WmDetection& d) -> std::string
    {
        if (d.payload.is_object() && d.payload.contains("cam_id") &&
            d.payload["cam_id"].is_string())
            return d.payload["cam_id"].get<std::string>();
        return "";
    };

    // only a confirmed target locks - a candidate is not safe to aim at.
    // Across every confirmed target of the class the freshest tracked
    // member wins (a later detection may join an older cluster).
    const world::WmDetection* pick = nullptr;
    const world::WmTarget*    pick_target = nullptr;
    for (const world::WmTarget& t : targets)
    {
        if (t.state != world::WmState::Confirmed) continue;
        if (t.target_class != sel_target) continue;

        // members walk in (t, id) order - a later tracked one replaces
        // an earlier pick across every matching target
        for (const std::string& det_id : t.member_detection_ids)
        {
            const auto it = detections.find(det_id);
            if (it == detections.end()) continue;
            const world::WmDetection& d = it->second;
            if (d.trk.empty()) continue;      // nothing to lock on
            if (pick == nullptr || world::wmDetLess(*pick, d))
            {
                pick = &d;
                pick_target = &t;
            }
        }
    }
    if (pick == nullptr) return false;

    out.target_id = pick_target->target_id;
    out.party     = pick->source_party;
    out.trk       = pick->trk;
    out.cam       = det_cam(*pick);
    return true;
}


bool de::mission_supervisor::svClaimKeysConflict (
        const std::set<std::string>& a, const std::set<std::string>& b)
{
    for (const std::string& ka : a)
        for (const std::string& kb : b)
        {
            if (ka == kb) return true;
            // a namespace meets anything narrowed under it
            if (kb.size() > ka.size() &&
                kb.compare(0, ka.size(), ka) == 0 && kb[ka.size()] == '.')
                return true;
            if (ka.size() > kb.size() &&
                ka.compare(0, kb.size(), kb) == 0 && ka[kb.size()] == '.')
                return true;
        }
    return false;
}


CSensorLane::CSensorLane ()
{
}


template <typename Pred>
int CSensorLane::nextUnseen (const std::vector<uint64_t>& seen, Pred pred) const
{
    for (int i = 0; i < (int) m_slots.size(); ++i)
    {
        if (std::find(seen.begin(), seen.end(), m_slots[i].uid) != seen.end())
            continue;
        if (pred(m_slots[i])) return i;
    }
    return -1;
}


int CSensorLane::pushSlot (SvSensorSlot s)
{
    s.uid = ++m_slot_uid_serial;
    m_slots.push_back(s);
    return (int) m_slots.size() - 1;
}


void CSensorLane::bindPackage (const SvPackage* pkg)
{
    m_package = pkg;
    if (pkg == nullptr)
    {
        m_slots.clear();
        m_run_id.clear();
        m_activation_serial = 0;
        m_operation_ended = false;
    }
}


// ---------------------------------------------------------------- inputs

std::vector<SvCommand> CSensorLane::onRunStart (const std::string& run_id,
                                               const int64_t now_ms)
{
    std::vector<SvCommand> cmds;
    m_run_id = run_id;
    m_run_start_ms = now_ms;         // P4A-10: the after_start_s base
    m_activation_serial = 0;
    m_emit_counter = 0;
    m_slots.clear();
    m_operation_ended = false;                 // P4A-11: a fresh run is not ended
    m_last_release = SvReleaseCause();         // SG-05

    if (m_package == nullptr) return cmds;

    for (const auto& kv : m_package->missions)
    {
        const SvMission& m = kv.second;
        if (!m.is_sensor || m.trigger.type != SvTriggerType::OP_START)
            continue;
        std::vector<SvCommand> ac = onActivate(m, "op.start",
                                               Json_de::object(), now_ms);
        cmds.insert(cmds.end(), ac.begin(), ac.end());
    }
    return cmds;
}


std::vector<SvCommand> CSensorLane::onRunStop (const std::string& reason)
{
    std::vector<SvCommand> cmds;
    if (m_slots.empty())
    {
        m_run_id.clear();
        return cmds;
    }
    cmds.push_back(SvCommand::journal("S: run stopped (" + reason + ") - " +
                    std::to_string(m_slots.size()) + " sensor slot(s) ending"));
    for (SvSensorSlot& s : m_slots)
    {
        if (!s.exit_done)
        {
            dispatchOnExit(s, cmds);
            s.exit_done = true;
        }
    }
    m_slots.clear();
    m_run_id.clear();
    cmds.push_back(SvCommand::status());
    return cmds;
}


std::vector<SvCommand> CSensorLane::onEvent (const std::string& name,
                                             const Json_de& payload,
                                             const std::string& src,
                                             const int64_t now_ms,
                                             const SvEventMeta& meta)
{
    std::vector<SvCommand> cmds;

    // P4A-11 (S4): the operation ended - the lane stops on every
    // vehicle, static or hybrid: every slot runs its on_exit once and
    // no mission activates again this run. Idempotent - a second
    // sys.op_end (or the terminal onRunStop) finds no slots left.
    // src "self" only: the event is a local derivation (each unit
    // applies its own end rule); a remote/handed one is just an event.
    if (name == "sys.op_end" && src == "self")
    {
        m_operation_ended = true;
        if (m_slots.empty()) return cmds;
        cmds.push_back(SvCommand::journal("S: op ended - " +
                    std::to_string(m_slots.size()) +
                    " sensor slot(s) ending"));
        for (SvSensorSlot& s : m_slots)
        {
            if (!s.exit_done)
            {
                dispatchOnExit(s, cmds);
                s.exit_done = true;
            }
        }
        m_slots.clear();
        cmds.push_back(SvCommand::status());
        return cmds;
    }

    // triggers first (the nav lane's order): a matching event-triggered
    // sensor mission activates on the edge; an already-running one
    // journals the ignored edge
    if (m_package != nullptr)
        for (const auto& kv : m_package->missions)
        {
            const SvMission& m = kv.second;
            if (!m.is_sensor || m.trigger.type != SvTriggerType::EVENT ||
                m.trigger.event != name)
                continue;
            // P4B-04/X3: the same when/once_per gate the nav lane
            // applies - the same ctx, the same shared key set, the same
            // journal codes (EXPR_ERR / ONCE_SKIP)
            if (!m.trigger.when.empty() || m.trigger.once_per != SvOncePer::NONE)
            {
                static const std::set<std::string> NO_KEYS;
                const Json_de ctx = instCtxFor(name, payload, src, meta);
                const inst::SvTrigGateResult g =
                    inst::svTriggerGate(m.trigger, m.id, ctx,
                        m_once_keys != nullptr ? *m_once_keys : NO_KEYS);
                if (g.gate == inst::SvTrigGate::WHEN_ERROR)
                {
                    cmds.push_back(SvCommand::journal(g.error));
                    continue;
                }
                if (g.gate == inst::SvTrigGate::ONCE_USED)
                {
                    cmds.push_back(SvCommand::journal("ONCE_SKIP " + m.id +
                                                      " key=" + g.once_key));
                    continue;
                }
                if (g.gate != inst::SvTrigGate::PASS) continue;
                // a successful activation consumes the key - a refused
                // one (slots busy / claim conflict / already running)
                // leaves it free for a later event. Activation bumps the
                // serial - an inSlot() check instead would miss a mission
                // whose single pass completes inside onActivate (its slot
                // is pushed and erased before control returns)
                const int serial_before = m_activation_serial;
                std::vector<SvCommand> ac = onActivate(m, name, payload,
                                                       now_ms, meta);
                cmds.insert(cmds.end(), ac.begin(), ac.end());
                if (!g.once_key.empty() && m_once_keys != nullptr &&
                    m_activation_serial != serial_before)
                    m_once_keys->insert(g.once_key);
                continue;
            }
            std::vector<SvCommand> ac = onActivate(m, name, payload, now_ms,
                                                   meta);
            cmds.insert(cmds.end(), ac.begin(), ac.end());
        }

    // then the waiting steps: gate stores the payload and advances,
    // branch ends the pass and activates its target. Each slot is
    // visited once by identity - a release may erase slots (endPass) or
    // add/resume others, which shifts any index walk
    const auto waiting = [&name] (const SvSensorSlot& s)
    {
        if (s.state != SvSensorSlotState::RUNNING || s.mission == nullptr ||
            s.cursor < 0 || s.cursor >= (int) s.mission->steps.size())
            return false;
        const SvSensorStep& st = s.mission->steps[s.cursor];
        if (st.kind == SvSensorStepKind::GATE &&
            st.cond.is_object() && !st.cond.empty())
            return true;        // P4A-10: any fact may complete the cond
        // MP-0217: a track step mid-resolve re-attempts on every event -
        // a new detection or a target state change may complete it
        if (st.kind == SvSensorStepKind::TRACK)
            return s.pending_action_id.empty();
        return (st.kind == SvSensorStepKind::GATE ||
                st.kind == SvSensorStepKind::BRANCH) && st.event == name;
    };
    std::vector<uint64_t> seen;
    for (int i = nextUnseen(seen, waiting); i >= 0;
         i = nextUnseen(seen, waiting))
    {
        SvSensorSlot& s = m_slots[i];
        seen.push_back(s.uid);
        // S8: an event releases only when it arrives at or after the
        // step entry (same tick counts)
        if (now_ms < s.step_entered_ms) continue;

        const SvSensorStep& st = s.mission->steps[s.cursor];
        // P4A-10: a cond gate re-evaluates the whole condition - the
        // arriving fact may complete a barrier (or a lost peer may have
        // shrunk one). Event terms still obey the S8 floor.
        if (st.kind == SvSensorStepKind::GATE &&
            st.cond.is_object() && !st.cond.empty())
        {
            if (evalCondGate(i, st, now_ms, cmds))
            {
                ++s.cursor;
                advanceSlot(i, now_ms, cmds);
            }
            continue;
        }
        // MP-0217: a track step re-resolves on the event - a hit
        // dispatches the lock and the step waits on its result
        if (st.kind == SvSensorStepKind::TRACK)
        {
            (void) trackTryLock(i, st, now_ms, cmds);
            continue;
        }
        // P4F-02: an age-bounded step ignores a fact that is already too
        // old - the store was updated by the core just before this call
        if (st.max_age_s > 0 && m_evidence != nullptr &&
            m_evidence->hasFact(name) &&
            !m_evidence->isLatched(name, st.max_age_s, now_ms))
        {
            const int64_t age_ms = m_evidence->freshestAgeMs(name, now_ms);
            cmds.push_back(SvCommand::journal("FACT_STALE " +
                s.mission->id + ":" + st.id + " " + name +
                " age=" + std::to_string(age_ms >= 0 ? age_ms / 1000 : -1)));
            continue;
        }
        const SvMission* mm = s.mission;
        s.released[st.id] = payload;
        const std::string rel_src = !meta.source_party.empty()
                                  ? meta.source_party : src;
        if (st.kind == SvSensorStepKind::GATE)
        {
            cmds.push_back(SvCommand::journal("S: " + mm->id +
                    " gate " + st.id + " released by " + name +
                    svReleaseCauseSuffix(meta.id, rel_src)));
            m_last_release = { st.id, name, meta.id, rel_src,
                               now_ms + m_fleet_offset_ms, now_ms, true };
            ++s.cursor;
            advanceSlot(i, now_ms, cmds);
        }
        else
        {
            cmds.push_back(SvCommand::journal("S: " + mm->id +
                    " branch " + st.id + " -> " + st.then_mission +
                    " (" + name + ")" +
                    svReleaseCauseSuffix(meta.id, rel_src)));
            m_last_release = { st.id, name, meta.id, rel_src,
                               now_ms + m_fleet_offset_ms, now_ms, true };
            const std::string target = st.then_mission;
            // end this pass first so a conflicting target sees
            // the claims it needs released
            endPass(i, now_ms, cmds);
            activateBranchTarget(target, name, payload, now_ms, meta, cmds);
        }
    }
    return cmds;
}


std::vector<SvCommand> CSensorLane::onActivate (const SvMission& mission,
                                                const std::string& trigger_event,
                                                const Json_de& trigger_payload,
                                                const int64_t now_ms,
                                                const SvEventMeta& meta)
{
    std::vector<SvCommand> cmds;

    // P4A-11: after sys.op_end the lane is done for this run
    if (m_operation_ended)
    {
        cmds.push_back(SvCommand::journal("S: activate '" + mission.id +
                "' refused - op ended"));
        return cmds;
    }

    if (!mission.is_sensor)
    {
        cmds.push_back(SvCommand::journal("S: activate '" + mission.id +
                "' refused - not a sensor mission"));
        return cmds;
    }

    // already running (any slot state counts - a suspended or waiting
    // mission still owns its slot)
    for (const SvSensorSlot& s : m_slots)
    {
        if (s.mission != nullptr && s.mission->id == mission.id)
        {
            cmds.push_back(SvCommand::journal("S: " + mission.id +
                    " already active - " + trigger_event + " ignored"));
            return cmds;
        }
    }

    if ((int) m_slots.size() >= SV_SENSOR_SLOTS)
    {
        cmds.push_back(SvCommand::journal("S: activate " + mission.id +
                " refused - all " + std::to_string(SV_SENSOR_SLOTS) +
                " sensor slots busy"));
        SvCommand e = SvCommand::error("sensor mission '" + mission.id +
                "' refused: all " + std::to_string(SV_SENSOR_SLOTS) +
                " sensor slots busy");
        e.severity = 4;     // NOTIFICATION_TYPE_WARNING
        cmds.push_back(e);
        return cmds;
    }

    // claims: TASK-PF-01 keys (namespaces or <ns>.<action>) held by a
    // RUNNING/WAIT_REPEAT slot yield only to a strictly higher priority;
    // equal or lower refuses. The journal/error name the effective key.
    const std::set<std::string> want = svClaimKeys(mission, m_claim_scope);
    std::vector<int> losers;
    for (int i = 0; i < (int) m_slots.size(); ++i)
    {
        const SvSensorSlot& h = m_slots[i];
        if (h.state == SvSensorSlotState::SUSPENDED) continue;
        if (h.mission == nullptr) continue;
        // the key the newcomer wants that clashes - named in the text
        std::string clash;
        const std::set<std::string> held =
            svClaimKeys(*h.mission, m_claim_scope);
        for (const std::string& k : want)
            if (svClaimKeysConflict({k}, held)) { clash = k; break; }
        if (clash.empty()) continue;
        if (mission.priority <= h.mission->priority)
        {
            cmds.push_back(SvCommand::journal("S: activate " + mission.id +
                    " refused - claim_conflict " + clash + " held by " +
                    h.mission->id));
            SvCommand e = SvCommand::error("sensor mission '" + mission.id +
                    "' refused: capability '" + clash + "' held by " +
                    h.mission->id);
            e.severity = 4; // NOTIFICATION_TYPE_WARNING
            cmds.push_back(e);
            return cmds;
        }
        losers.push_back(i);
    }
    std::sort(losers.begin(), losers.end());
    losers.erase(std::unique(losers.begin(), losers.end()), losers.end());
    for (const int i : losers)
        suspendSlot(m_slots[i], mission.id, cmds);

    SvSensorSlot s;
    s.mission = &mission;
    s.activation_no = ++m_activation_serial;
    s.cursor = 0;
    s.state = SvSensorSlotState::RUNNING;
    s.trigger_payload = trigger_payload.is_object() ? trigger_payload
                                                    : Json_de::object();
    s.trigger_meta = meta;              // P4A-04: envelope src/role/t/tgt
    s.pass_started_ms = now_ms;
    const int si = pushSlot(s);

    cmds.push_back(SvCommand::journal("S: " + mission.id + " activated (act " +
            std::to_string(s.activation_no) + ", by " +
            (trigger_event.empty() ? "manual" : trigger_event) +
            svReleaseCauseSuffix(meta.id, meta.source_party) + ")"));
    cmds.push_back(SvCommand::status());
    advanceSlot(si, now_ms, cmds);
    return cmds;
}


std::vector<SvCommand> CSensorLane::onEndMission (const std::string& mission_id,
                                                  const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    // P6-07: an operator end frees the slot whatever its state -
    // RUNNING mid-pass, SUSPENDED on a lost claim, or parked in
    // WAIT_REPEAT (endPass's "repeat" branch is deliberately NOT
    // reused: the operator ends the mission, not just the pass)
    for (int i = 0; i < (int) m_slots.size(); ++i)
    {
        SvSensorSlot& s = m_slots[i];
        if (s.mission == nullptr || s.mission->id != mission_id) continue;
        if (!s.exit_done)
        {
            dispatchOnExit(s, cmds);
            s.exit_done = true;
        }
        cmds.push_back(SvCommand::journal("S: " + mission_id +
                " slot freed (operator)"));
        m_slots.erase(m_slots.begin() + i);
        cmds.push_back(SvCommand::status());
        // the freed slot released its claims - suspended missions resume
        recheckSuspended(now_ms, cmds);
        return cmds;
    }

    cmds.push_back(SvCommand::journal("S: end_mission " + mission_id +
            " refused - no such slot"));
    SvCommand e = SvCommand::error("sensor mission '" + mission_id +
            "' refused: no such sensor slot");
    e.severity = 4;     // NOTIFICATION_TYPE_WARNING
    cmds.push_back(e);
    return cmds;
}


std::vector<SvCommand> CSensorLane::onActionResult (const std::string& action_id,
                                                    const bool ok,
                                                    const std::string& err,
                                                    const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    for (int i = 0; i < (int) m_slots.size(); ++i)
    {
        SvSensorSlot& s = m_slots[i];
        if (s.state != SvSensorSlotState::RUNNING ||
            s.pending_action_id != action_id || s.mission == nullptr)
            continue;

        const SvSensorStep* st = nullptr;
        if (s.cursor >= 0 && s.cursor < (int) s.mission->steps.size())
            st = &s.mission->steps[s.cursor];
        const std::string step_id = (st != nullptr) ? st->id : std::string("?");

        s.pending_action_id.clear();
        if (ok)
        {
            // MP-0217: a track step's lock landed - the pass exit must
            // unlock the same (party, cam) once
            if (st != nullptr && st->kind == SvSensorStepKind::TRACK)
                s.track_scope = true;
            cmds.push_back(SvCommand::journal("S: " + s.mission->id + " " +
                    step_id + " ok"));
            ++s.cursor;
            advanceSlot(i, now_ms, cmds);
        }
        else
        {
            const std::string policy =
                (st != nullptr && st->on_error == "continue")
                ? "continue" : "end";
            cmds.push_back(SvCommand::journal("S: " + s.mission->id + " " +
                    step_id + " failed: " + err + " -> " + policy));
            if (policy == "continue")
            {
                ++s.cursor;
                advanceSlot(i, now_ms, cmds);
            }
            else
                endPass(i, now_ms, cmds);
        }
        return cmds;
    }

    // an on_exit result (":x<i>" ids) or a late result for a step that
    // already timed out - journaled, nothing to drive
    cmds.push_back(SvCommand::journal("S: result " + action_id +
            (ok ? " ok" : " err: " + err) + " (no pending do)"));
    return cmds;
}


std::vector<SvCommand> CSensorLane::onTick (const int64_t now_ms)
{
    std::vector<SvCommand> cmds;

    // by identity, once per slot: a timeout may free a slot and resume
    // or activate others (branch else-target), shifting indices
    const auto due = [now_ms] (const SvSensorSlot& s)
    {
        return (s.state == SvSensorSlotState::RUNNING &&
                s.deadline_ms >= 0 && now_ms >= s.deadline_ms) ||
               (s.state == SvSensorSlotState::WAIT_REPEAT &&
                now_ms >= s.repeat_at_ms);
    };
    std::vector<uint64_t> seen;
    for (int i = nextUnseen(seen, due); i >= 0; i = nextUnseen(seen, due))
    {
        seen.push_back(m_slots[i].uid);
        if (m_slots[i].state == SvSensorSlotState::RUNNING)
            stepTimedOut(i, now_ms, cmds);
        else
            startNextPass(i, now_ms, cmds);
    }

    // P4A-10: waiting cond gates are level-based - a roster change (a
    // peer going LOST shrinks an n:"all") or an armed time gate can
    // release them without any event arriving
    const auto waiting_cond = [] (const SvSensorSlot& s)
    {
        if (s.state != SvSensorSlotState::RUNNING || s.mission == nullptr ||
            s.cursor < 0 || s.cursor >= (int) s.mission->steps.size())
            return false;
        const SvSensorStep& st = s.mission->steps[s.cursor];
        return st.kind == SvSensorStepKind::GATE &&
               st.cond.is_object() && !st.cond.empty() &&
               !st.cond.contains("arrive_at");
    };
    seen.clear();
    for (int i = nextUnseen(seen, waiting_cond); i >= 0;
         i = nextUnseen(seen, waiting_cond))
    {
        SvSensorSlot& s = m_slots[i];
        seen.push_back(s.uid);
        const SvSensorStep& st = s.mission->steps[s.cursor];
        if (evalCondGate(i, st, now_ms, cmds))
        {
            ++s.cursor;
            advanceSlot(i, now_ms, cmds);
        }
    }
    recheckSuspended(now_ms, cmds);
    return cmds;
}


std::vector<SvCommand> CSensorLane::onRestore (const std::string& run_id,
                                               const Json_de& saved_sensor,
                                               const int64_t now_ms)
{
    std::vector<SvCommand> cmds;
    m_run_id = run_id;
    m_slots.clear();

    if (!saved_sensor.is_object() || m_package == nullptr) return cmds;

    // both serials must stay unique across a reboot: receivers drop a
    // duplicated emit by (sender|event|nonce), and a re-used activation
    // number re-uses action ids the idempotency store already answered.
    // The run file is written coalesced, so the saved values can lag
    // the last increments - skip ahead past anything that was lost
    if (saved_sensor.contains("activation_no") &&
        saved_sensor["activation_no"].is_number())
        m_activation_serial = saved_sensor["activation_no"].get<int>() +
                              SV_RESTORE_SERIAL_SKIP;
    if (saved_sensor.contains("emit_counter") &&
        saved_sensor["emit_counter"].is_number())
        m_emit_counter = saved_sensor["emit_counter"].get<int>() +
                         SV_RESTORE_SERIAL_SKIP;

    int restored = 0;
    if (saved_sensor.contains("slots") && saved_sensor["slots"].is_array())
    {
        for (const Json_de& sj : saved_sensor["slots"])
        {
            if (!sj.is_object()) continue;
            const std::string mid = sj.value("mission", "");
            const auto it = m_package->missions.find(mid);
            if (it == m_package->missions.end() || !it->second.is_sensor)
            {
                cmds.push_back(SvCommand::journal("S: saved slot '" + mid +
                        "' skipped - not a sensor mission in this package"));
                continue;
            }
            const SvMission* m = &it->second;

            SvSensorSlot s;
            s.mission = m;
            s.activation_no = sj.value("activation_no", 0);
            s.cursor = sj.value("cursor", 0);
            if (s.cursor < 0 || s.cursor >= (int) m->steps.size())
                s.cursor = (int) m->steps.size();   // past the end -> pass ends
            if (sj.contains("trigger_payload") && sj["trigger_payload"].is_object())
                s.trigger_payload = sj["trigger_payload"];
            if (sj.contains("released_payloads") &&
                sj["released_payloads"].is_object())
                for (auto& kv : sj["released_payloads"].items())
                    s.released[kv.key()] = kv.value();
            s.pending_action_id = sj.value("pending_action_id", "");
            s.exit_done = sj.value("exit_done", false);
            // MP-0215: an installed perceive scope survives a reboot -
            // the exit must still restore the unit default, on the same
            // cam-scoped namespace the configure resolved to
            s.perceive_scope = sj.value("perceive_scope", false);
            s.perceive_step = sj.value("perceive_step", "");
            s.perceive_cam = sj.value("perceive_cam", "");
            // MP-0217: a landed lock survives a reboot - the exit must
            // still unlock the same (party, cam)
            s.track_scope = sj.value("track_scope", false);
            s.track_step  = sj.value("track_step", "");
            s.track_party = sj.value("track_party", "");
            s.track_trk   = sj.value("track_trk", "");
            s.track_cam   = sj.value("track_cam", "");
            s.pass_started_ms = now_ms;

            if (s.cursor >= (int) m->steps.size() && m->end_state != "repeat")
            {
                // the pass was already over when de_comm went down - on_exit
                // is not re-run, the slot simply does not come back
                cmds.push_back(SvCommand::journal("S: saved slot '" + mid +
                        "' skipped - pass was complete"));
                continue;
            }

            const std::string st = sj.value("state", "RUNNING");
            if (st == "SUSPENDED" && s.cursor < (int) m->steps.size())
            {
                s.state = SvSensorSlotState::SUSPENDED;
            }
            else if (st == "WAIT_REPEAT" || s.cursor >= (int) m->steps.size())
            {
                s.state = SvSensorSlotState::WAIT_REPEAT;
                const int64_t left = sj.value("repeat_left_ms",
                                              (int64_t) SV_SENSOR_RESTORE_MIN_MS);
                s.repeat_at_ms = now_ms +
                        std::max(left, (int64_t) SV_SENSOR_RESTORE_MIN_MS);
            }
            else
            {
                s.state = SvSensorSlotState::RUNNING;
                s.step_entered_ms = now_ms;
                const int64_t left = sj.value("deadline_left_ms",
                                              (int64_t) SV_SENSOR_RESTORE_MIN_MS);
                s.deadline_ms = now_ms +
                        std::max(left, (int64_t) SV_SENSOR_RESTORE_MIN_MS);
                const int si = pushSlot(s);
                ++restored;
                // a pending do is re-dispatched with the SAME action id -
                // the module dedupes a double delivery (P2-11); a cursor at
                // an emit step walks on (emits never wait)
                if (s.cursor < (int) m->steps.size() &&
                    m->steps[s.cursor].kind == SvSensorStepKind::EMIT)
                {
                    advanceSlot(si, now_ms, cmds);
                    continue;
                }
                if (s.cursor < (int) m->steps.size() &&
                    (m->steps[s.cursor].kind == SvSensorStepKind::DO ||
                     m->steps[s.cursor].kind == SvSensorStepKind::PERCEIVE))
                {
                    SvSensorSlot& rs = m_slots[si];
                    if (rs.pending_action_id.empty())
                        rs.pending_action_id = makeActionId(rs, rs.cursor);
                    SvCommand c;
                    c.kind = SvCmdKind::DISPATCH_ACTION;
                    c.row_index = -1;
                    c.action = m->steps[rs.cursor].action;
                    c.with = m->steps[rs.cursor].with.is_object()
                           ? m->steps[rs.cursor].with : Json_de::object();
                    c.action_id = rs.pending_action_id;
                    cmds.push_back(c);
                    if (m->steps[rs.cursor].kind == SvSensorStepKind::PERCEIVE)
                    {
                        // MP-0215: this re-dispatch installs the scope
                        // even when the run file predates it
                        rs.perceive_scope = true;
                        rs.perceive_step = m->steps[rs.cursor].id;
                        rs.perceive_cam =
                            (m->steps[rs.cursor].with.contains("cam") &&
                             m->steps[rs.cursor].with["cam"].is_string())
                                ? m->steps[rs.cursor].with["cam"].get<std::string>()
                                : "";
                    }
                    cmds.push_back(SvCommand::journal("S: " + m->id +
                            " re-dispatch " + c.action + " id=" + c.action_id +
                            " (restored)"));
                }
                else if (m->steps[s.cursor].kind == SvSensorStepKind::TRACK)
                {
                    // MP-0217: a lock in flight keeps its saved action id
                    // (the invoke's result drives the step again); a step
                    // still mid-resolve simply tries again now
                    SvSensorSlot& rs = m_slots[si];
                    if (rs.pending_action_id.empty())
                        trackTryLock(si, m->steps[rs.cursor], now_ms, cmds);
                }
                continue;
            }
            pushSlot(s);
            ++restored;
        }
    }

    if (restored > 0)
    {
        cmds.push_back(SvCommand::journal("S: restored " +
                std::to_string(restored) + " sensor slot(s)"));
        cmds.push_back(SvCommand::status());
        recheckSuspended(now_ms, cmds);
    }
    return cmds;
}


// ---------------------------------------------------------------- steps

void CSensorLane::advanceSlot (const int slot_index, const int64_t now_ms,
                               std::vector<SvCommand>& cmds)
{
    // index-based: endPass may erase the slot, activateBranchTarget may
    // push one - references would dangle
    while (slot_index < (int) m_slots.size())
    {
        SvSensorSlot& s = m_slots[slot_index];
        const SvMission* m = s.mission;
        if (m == nullptr) return;

        if (s.cursor >= (int) m->steps.size())
        {
            cmds.push_back(SvCommand::journal("S: " + m->id + " pass " +
                    std::to_string(s.activation_no) + " done"));
            endPass(slot_index, now_ms, cmds);
            return;
        }

        const SvSensorStep& st = m->steps[s.cursor];
        s.step_entered_ms = now_ms;

        switch (st.kind)
        {
            case SvSensorStepKind::DO:
            case SvSensorStepKind::PERCEIVE:
            {
                // MP-0215: a PERCEIVE step dispatches perceive.configure
                // exactly like a DO (6543 invoke, result/timeout driven);
                // it additionally marks the slot's override scope so the
                // pass exit restores the unit default once
                if (s.pending_action_id.empty())
                    s.pending_action_id = makeActionId(s, s.cursor);
                s.deadline_ms = now_ms + (int64_t) (st.timeout_s * 1000.0);
                SvCommand c;
                c.kind = SvCmdKind::DISPATCH_ACTION;
                c.row_index = -1;
                c.action = st.action;
                c.with = st.with.is_object() ? st.with : Json_de::object();
                c.action_id = s.pending_action_id;
                cmds.push_back(c);
                if (st.kind == SvSensorStepKind::PERCEIVE)
                {
                    s.perceive_scope = true;
                    s.perceive_step = st.id;
                    s.perceive_cam =
                        (st.with.contains("cam") && st.with["cam"].is_string())
                            ? st.with["cam"].get<std::string>() : "";
                    cmds.push_back(SvCommand::journal("S: " + m->id +
                            " perceive " + st.id + " configure id=" +
                            c.action_id));
                }
                else
                {
                    cmds.push_back(SvCommand::journal("S: " + m->id + " do " +
                            st.action + " id=" + c.action_id));
                }
                return;
            }

            case SvSensorStepKind::TRACK:
            {
                // MP-0217: one deadline covers resolve + lock. While the
                // resolve has not produced a lock the step waits (any
                // event re-arms the attempt); a waiting lock result
                // drives the same result path a DO does.
                s.deadline_ms = now_ms + (int64_t) (st.timeout_s * 1000.0);
                if (!s.pending_action_id.empty()) return;
                if (trackTryLock(slot_index, st, now_ms, cmds)) return;
                cmds.push_back(SvCommand::journal("S: " + m->id +
                        " track " + st.id +
                        " waits (no confirmed target yet, " +
                        std::to_string((int) st.timeout_s) + " s)"));
                return;
            }

            case SvSensorStepKind::GATE:
            case SvSensorStepKind::BRANCH:
            {
                // P4A-10: a GATE step carrying "cond" evaluates the same
                // normalized condition the nav lane does (all_of/any_of
                // terms, roster counts, time gates). Plain event terms
                // count only evidence received at/after this entry
                // (S8); roster terms are level-based. arrive_at is
                // nav-only - a stray one just waits its timeout out.
                if (st.kind == SvSensorStepKind::GATE &&
                    st.cond.is_object() && !st.cond.empty())
                {
                    if (st.cond.contains("arrive_at"))
                    {
                        cmds.push_back(SvCommand::journal("S: " + m->id +
                                " gate " + st.id +
                                ": arrive_at invalid in a sensor mission"));
                    }
                    else if (evalCondGate(slot_index, st, now_ms, cmds))
                    {
                        ++s.cursor;
                        continue;
                    }
                    s.deadline_ms = now_ms + (int64_t) (st.timeout_s * 1000.0);
                    cmds.push_back(SvCommand::journal("S: " + m->id +
                            " gate " + st.id + " waits cond (" +
                            std::to_string((int) st.timeout_s) + " s)"));
                    return;
                }
                // P4F-02: facts are not edge-triggered. A sticky event
                // already in the evidence store (arrived before this
                // step armed) releases it on entry; max_age_s bounds how
                // old that fact may be. TTL signals keep S8 edge-only
                // semantics - hasFact() is false for them.
                if (m_evidence != nullptr && m_evidence->hasFact(st.event))
                {
                    if (m_evidence->isLatched(st.event, st.max_age_s, now_ms))
                    {
                        const SvFact* f = m_evidence->fact(st.event);
                        Json_de p = Json_de::object();
                        if (f != nullptr && !f->payload_json.empty())
                        {
                            const Json_de pj =
                                Json_de::parse(f->payload_json, nullptr, false);
                            if (!pj.is_discarded()) p = pj;
                        }
                        SvEventMeta fm;
                        if (f != nullptr)
                        {
                            fm.source_party   = f->source_party;
                            fm.role           = f->role;
                            fm.fleet_time_ms  = f->fleet_time_ms;
                            fm.id     = f->id;
                            fm.age_ms = f->age_at_rx_ms;
                        }
                        s.released[st.id] = p;
                        const std::string fact_id =
                            (f != nullptr) ? f->id : std::string();
                        const std::string fact_src =
                            (f != nullptr) ? f->source_party : std::string();
                        if (st.kind == SvSensorStepKind::GATE)
                        {
                            cmds.push_back(SvCommand::journal("S: " + m->id +
                                    " gate " + st.id + " released by fact " +
                                    st.event +
                                    svReleaseCauseSuffix(fact_id, fact_src)));
                            m_last_release = { st.id, "fact " + st.event,
                                               fact_id, fact_src,
                                               now_ms + m_fleet_offset_ms,
                                               now_ms, true };
                            ++s.cursor;
                            continue;   // re-enter on the next step
                        }
                        cmds.push_back(SvCommand::journal("S: " + m->id +
                                " branch " + st.id + " -> " + st.then_mission +
                                " (fact " + st.event + ")" +
                                svReleaseCauseSuffix(fact_id, fact_src)));
                        m_last_release = { st.id, "fact " + st.event,
                                           fact_id, fact_src,
                                           now_ms + m_fleet_offset_ms,
                                           now_ms, true };
                        const std::string target = st.then_mission;
                        endPass(slot_index, now_ms, cmds);
                        activateBranchTarget(target, st.event, p, now_ms,
                                             fm, cmds);
                        return;
                    }
                    // a fact exists but is too old to release this step
                    const int64_t age_ms =
                        m_evidence->freshestAgeMs(st.event, now_ms);
                    cmds.push_back(SvCommand::journal("FACT_STALE " + m->id +
                            ":" + st.id + " " + st.event +
                            " age=" + std::to_string(age_ms >= 0
                                                     ? age_ms / 1000 : -1)));
                }
                s.deadline_ms = now_ms + (int64_t) (st.timeout_s * 1000.0);
                cmds.push_back(SvCommand::journal("S: " + m->id +
                        (st.kind == SvSensorStepKind::GATE ? " gate " : " branch ") +
                        st.id + " waits " + st.event +
                        " (" + std::to_string((int) st.timeout_s) + " s)"));
                return;
            }

            case SvSensorStepKind::EMIT:
            {
                // payload = copy of payload_from (step payload, trigger
                // payload, or {} when missing) overlaid with the literal
                Json_de payload = Json_de::object();
                if (st.payload_from == "trigger")
                {
                    payload = s.trigger_payload.is_object()
                            ? s.trigger_payload : Json_de::object();
                }
                else if (!st.payload_from.empty())
                {
                    const auto it = s.released.find(st.payload_from);
                    if (it != s.released.end())
                        payload = it->second;
                    else
                        cmds.push_back(SvCommand::journal("S: " + m->id +
                                " emit " + st.id + ": payload_from '" +
                                st.payload_from + "' has no payload - {}"));
                }
                if (st.payload.is_object())
                    for (auto& kv : st.payload.items())
                        payload[kv.key()] = kv.value();

                SvCommand c;
                c.kind = SvCmdKind::EMIT_EVENT;
                c.name = st.event;
                c.payload = payload;
                c.nonce = m_run_id + ":s:e" + std::to_string(++m_emit_counter);
                cmds.push_back(c);
                cmds.push_back(SvCommand::journal("S: " + m->id + " emit " +
                        st.event));
                ++s.cursor;
                break;      // walk on - emits never wait
            }
        }
    }
}


bool CSensorLane::evalCondGate (const int slot_index,
                                const SvSensorStep& st,
                                const int64_t now_ms,
                                std::vector<SvCommand>& cmds)
{
    SvSensorSlot& s = m_slots[slot_index];
    const SvCondResult r = svEvalCond(st.cond,
                                      condCtx(s.step_entered_ms, now_ms));
    s.cond_release_ms = r.release_mono_ms;
    if (r.unarmed && s.cond_unarmed_step != s.cursor)
    {
        // once per step entry (CLOCK.md T5): an at_ms gate never
        // releases while tq == 0; it arms later once the clock syncs
        s.cond_unarmed_step = s.cursor;
        cmds.push_back(SvCommand::journal("S: " + s.mission->id +
                " gate " + st.id + " TIME_GATE_UNARMED (tq=0)"));
    }
    if (!r.released) return false;
    // a cond release carries no event payload - payload_from reads {}
    s.released[st.id] = Json_de::object();
    // SG-05: the token alone is the cause - no envelope id/src
    const std::string rel_by = r.arrive ? "arrive_at"
                             : (r.time_gate ? "time_at" : "cond");
    cmds.push_back(SvCommand::journal("S: " + s.mission->id + " gate " + st.id +
            " released by " + rel_by));
    m_last_release = { st.id, rel_by, "", "",
                       now_ms + m_fleet_offset_ms, now_ms, true };
    return true;
}


Json_de CSensorLane::instCtxFor (const std::string& name,
                                 const Json_de& payload,
                                 const std::string& src,
                                 const SvEventMeta& meta) const
{
    // P4B-04/X3: identical shape to CSupervisorCore::instCtx - the
    // envelope rebuilt from the delivery meta, the world-model target
    // the envelope names, the vehicle snapshot, the package op metadata
    const Json_de event = {
        {"id", meta.id}, {"n", name},
        {"p", payload.is_object() ? payload : Json_de::object()},
        {"src", !meta.source_party.empty() ? meta.source_party : src},
        {"t", meta.fleet_time_ms}, {"tgt", meta.target_id}};
    Json_de target = Json_de(nullptr);
    const std::string tid = inst::svInstEventTid(event);
    if (!tid.empty() && m_inst_ctx != nullptr)
        target = m_inst_ctx->svInstTargetJson(tid);
    const Json_de self = (m_inst_ctx != nullptr)
                       ? m_inst_ctx->svInstSelfJson() : Json_de(nullptr);
    // P4B-07: ctx.peers rides the same provider the nav lane uses
    const Json_de peers = (m_inst_ctx != nullptr)
                        ? m_inst_ctx->svInstPeersJson() : Json_de(nullptr);
    Json_de op = Json_de(nullptr);
    if (m_package != nullptr)
        op = {{"area",   m_package->area.is_null()   ? Json_de(nullptr)
                                                     : m_package->area},
              {"params", m_package->params.is_null() ? Json_de(nullptr)
                                                     : m_package->params}};
    return {{"event", event}, {"target", target}, {"self", self},
            {"op", op}, {"peers", peers}};
}


SvCondCtx CSensorLane::condCtx (const int64_t step_entered_ms,
                                const int64_t now_ms) const
{
    SvCondCtx ctx;
    ctx.evidence = m_evidence;
    ctx.peers = m_gate_peers;
    ctx.clock_quality =m_fleet_time_quality;
    ctx.now_mono_ms = now_ms;
    ctx.now_fleet_ms = now_ms + m_fleet_offset_ms;
    ctx.run_start_mono_ms = m_run_start_ms;
    ctx.peer_lost_policy = (m_package != nullptr && m_package->handlers.is_object() &&
                     m_package->handlers.contains("peer_lost") &&
                     m_package->handlers["peer_lost"].is_string())
                  ? m_package->handlers["peer_lost"].get<std::string>()
                  : "continue";
    ctx.event_floor_ms = step_entered_ms;    // S8: post-entry evidence only
    ctx.self_party_id = (m_gate_peers != nullptr) ? m_gate_peers->selfParty()
                                             : "";
    return ctx;
}


int64_t CSensorLane::nextTimeReleaseMs () const
{
    int64_t out = -1;
    for (const SvSensorSlot& s : m_slots)
    {
        if (s.state != SvSensorSlotState::RUNNING || s.mission == nullptr ||
            s.cursor < 0 || s.cursor >= (int) s.mission->steps.size() ||
            s.cond_release_ms < 0)
            continue;
        const SvSensorStep& st = s.mission->steps[s.cursor];
        if (st.kind != SvSensorStepKind::GATE || !st.cond.is_object()) continue;
        if (out < 0 || s.cond_release_ms < out) out = s.cond_release_ms;
    }
    return out;
}


bool CSensorLane::endPass (const int slot_index, const int64_t now_ms,
                           std::vector<SvCommand>& cmds)
{
    if (slot_index >= (int) m_slots.size()) return false;
    SvSensorSlot& s = m_slots[slot_index];
    const SvMission* m = s.mission;
    const std::string mid = (m != nullptr) ? m->id : std::string("?");

    if (m != nullptr && m->end_state == "repeat")
    {
        // S10: on_exit does NOT run - the mission keeps its claims while
        // it paces to the next pass
        s.state = SvSensorSlotState::WAIT_REPEAT;
        s.deadline_ms = -1;
        s.repeat_at_ms = s.pass_started_ms + (int64_t) (m->repeat_min_s * 1000.0);
        cmds.push_back(SvCommand::journal("S: " + mid + " pass done - next " +
                "in " + std::to_string((int) m->repeat_min_s) + " s"));
        cmds.push_back(SvCommand::status());
        return false;
    }

    if (!s.exit_done)
    {
        dispatchOnExit(s, cmds);
        s.exit_done = true;
    }
    cmds.push_back(SvCommand::journal("S: " + mid + " slot freed"));
    m_slots.erase(m_slots.begin() + slot_index);
    cmds.push_back(SvCommand::status());
    // freeing the slot released its claims - suspended missions may resume
    recheckSuspended(now_ms, cmds);
    return true;
}


void CSensorLane::dispatchOnExit (SvSensorSlot& s,
                                  std::vector<SvCommand>& cmds)
{
    if (s.mission == nullptr) return;
    for (int i = 0; i < (int) s.mission->on_exit.size(); ++i)
    {
        const SvExitAction& xa = s.mission->on_exit[i];
        SvCommand c;
        c.kind = SvCmdKind::DISPATCH_ACTION;
        c.row_index = -1;
        c.action = xa.action;
        c.with = xa.with.is_object() ? xa.with : Json_de::object();
        c.action_id = m_run_id + ":s:" + s.mission->id + ":" +
                      std::to_string(s.activation_no) + ":x" + std::to_string(i);
        cmds.push_back(c);
        cmds.push_back(SvCommand::journal("S: " + s.mission->id +
                " on_exit " + xa.action + " id=" + c.action_id));
    }
    // MP-0215: a perceive scope installed this pass restores the unit
    // default on exit. Coupled to exit_done, so the single guard covers
    // pass end, suspension, op_end, operator end and run stop - and a
    // repeat pass (on_exit skipped) keeps the override, same as its
    // claims. The journal names the step that installed it.
    if (s.perceive_scope)
    {
        SvCommand c;
        c.kind = SvCmdKind::DISPATCH_ACTION;
        c.row_index = -1;
        c.action = "perceive.restore";
        // cam keeps the restore on the perceive_<cam_id> namespace the
        // configure resolved to
        c.with = s.perceive_cam.empty()
               ? Json_de::object()
               : Json_de::object({{"cam", s.perceive_cam}});
        c.action_id = m_run_id + ":s:" + s.mission->id + ":" +
                      std::to_string(s.activation_no) + ":xr";
        cmds.push_back(c);
        cmds.push_back(SvCommand::journal("S: " + s.mission->id +
                " perceive restore (scope " +
                (s.perceive_step.empty() ? "?" : s.perceive_step) +
                ") id=" + c.action_id));
        // sent: a resumed pass that exits before re-configuring must not
        // send a stray restore
        s.perceive_scope = false;
    }
    // MP-0217: a landed tracker lock releases on exit - same guard as
    // the perceive restore (pass end, suspension, op_end, operator end,
    // run stop); a repeat pass keeps it, same as its claims. The unlock
    // goes to the (party, cam) the lock resolved to - local invoke or a
    // remote sys.track.unlock envelope.
    // A lock still in flight (dispatched, result not yet back) counts as
    // owed too: it may land after the exit, so the unlock goes out now.
    bool track_inflight = false;
    if (!s.track_scope && !s.pending_action_id.empty() &&
        !s.track_party.empty() &&
        s.cursor >= 0 && s.cursor < (int) s.mission->steps.size())
        track_inflight =
            (s.mission->steps[s.cursor].kind == SvSensorStepKind::TRACK);
    if (s.track_scope || track_inflight)
    {
        SvCommand c;
        c.kind = SvCmdKind::TRACK_UNLOCK;
        c.action = "visual_tracker.unlock";
        c.name = s.track_party;
        c.with = s.track_cam.empty()
               ? Json_de::object()
               : Json_de::object({{"cam", s.track_cam}});
        c.action_id = m_run_id + ":s:" + s.mission->id + ":" +
                      std::to_string(s.activation_no) + ":xu";
        cmds.push_back(c);
        cmds.push_back(SvCommand::journal("S: " + s.mission->id +
                " track unlock (scope " +
                (s.track_step.empty() ? "?" : s.track_step) +
                " trk=" + s.track_trk + " unit=" + s.track_party +
                ") id=" + c.action_id));
        s.track_scope = false;
    }
}


void CSensorLane::activateBranchTarget (const std::string& target,
                                        const std::string& trigger_event,
                                        const Json_de& trigger_payload,
                                        const int64_t now_ms,
                                        const SvEventMeta& meta,
                                        std::vector<SvCommand>& cmds)
{
    if (target.empty() || target == "standby") return;
    if (m_package == nullptr) return;

    const auto it = m_package->missions.find(target);
    if (it == m_package->missions.end())
    {
        cmds.push_back(SvCommand::journal("S: branch target '" + target +
                "' is not a mission in this package"));
        return;
    }
    if (it->second.is_sensor)
    {
        std::vector<SvCommand> ac = onActivate(it->second, trigger_event,
                                               trigger_payload, now_ms, meta);
        cmds.insert(cmds.end(), ac.begin(), ac.end());
        return;
    }
    // a flight mission goes to the nav lane through the IO layer - the
    // nav core's arming check applies there (D7)
    SvCommand c;
    c.kind = SvCmdKind::NAV_ACTIVATE;
    c.name = target;
    cmds.push_back(c);
    cmds.push_back(SvCommand::journal("S: branch target " + target +
            " -> nav lane"));
}


bool CSensorLane::trackTryLock (const int slot_index, const SvSensorStep& st,
                                const int64_t now_ms,
                                std::vector<SvCommand>& cmds)
{
    (void) now_ms;
    SvSensorSlot& s = m_slots[slot_index];
    const SvMission* m = s.mission;
    SvTrackLockTarget lt;
    if (m_track_resolver == nullptr ||
        !m_track_resolver->svResolveTrack(st, lt))
        return false;
    if (s.pending_action_id.empty())
        s.pending_action_id = makeActionId(s, s.cursor);
    // MP-0217: lock-on only - never a flight command. The command names
    // the observing party: self -> a local visual_tracker.lock invoke,
    // a remote party -> a unicast sys.track.lock envelope; the cam pin
    // routes to the matching visual_tracker_<cam_id> member.
    SvCommand c;
    c.kind = SvCmdKind::TRACK_LOCK;
    c.action = "visual_tracker.lock";
    c.name = lt.party;
    c.action_id = s.pending_action_id;
    Json_de params = Json_de::object();
    if (!lt.cls.empty())
    {
        // a direct {cls} selector: the tracker picks its own confirmed
        // track of the class (visual_tracker.lock's class param)
        params["class"] = lt.cls;
    }
    else
    {
        // the tracker's lock param is an integer trk; the wm string form
        // is decimal for the numeric ids obs 6546 emits - a non-numeric
        // id is passed through for the invoke's own validation to refuse
        const bool numeric = !lt.trk.empty() &&
            std::all_of(lt.trk.begin(), lt.trk.end(),
                        [] (char ch) { return ch >= '0' && ch <= '9'; });
        params["trk"] = numeric ? Json_de(std::stoll(lt.trk)) : Json_de(lt.trk);
    }
    if (!lt.cam.empty()) params["cam"] = lt.cam;
    c.with = params;
    cmds.push_back(c);
    cmds.push_back(SvCommand::journal("S: " + m->id + " track " + st.id +
            " lock " + (!lt.cls.empty() ? "class=" + lt.cls : "trk=" + lt.trk) +
            " unit=" + lt.party +
            (lt.cam.empty() ? "" : " cam=" + lt.cam) +
            " tid=" + lt.target_id + " id=" + c.action_id));
    // the resolved lock rides the slot: the ok result marks the pass
    // scope and the exit unlocks the same (party, cam)
    s.track_step  = st.id;
    s.track_party = lt.party;
    s.track_trk   = lt.trk;
    s.track_cam   = lt.cam;
    return true;
}


bool CSensorLane::stepTimedOut (const int slot_index, const int64_t now_ms,
                                std::vector<SvCommand>& cmds)
{
    if (slot_index >= (int) m_slots.size()) return false;
    SvSensorSlot& s = m_slots[slot_index];
    const SvMission* m = s.mission;
    if (m == nullptr || s.cursor >= (int) m->steps.size()) return false;
    const SvSensorStep& st = m->steps[s.cursor];

    switch (st.kind)
    {
        case SvSensorStepKind::DO:
        case SvSensorStepKind::PERCEIVE:
        case SvSensorStepKind::TRACK:
        {
            // a track lock dispatched but unanswered at the deadline may
            // still land: keep the unlock owed for the pass exit
            if (st.kind == SvSensorStepKind::TRACK &&
                !s.pending_action_id.empty() && !s.track_party.empty())
                s.track_scope = true;
            s.pending_action_id.clear();
            const std::string policy = (st.on_error == "continue")
                                     ? "continue" : "end";
            cmds.push_back(SvCommand::journal("S: " + m->id +
                    (st.kind == SvSensorStepKind::PERCEIVE
                     ? " perceive "
                     : st.kind == SvSensorStepKind::TRACK
                     ? " track " : " do ") + st.id +
                    " timed out -> " + policy));
            if (policy == "continue")
            {
                ++s.cursor;
                advanceSlot(slot_index, now_ms, cmds);
            }
            else
                return endPass(slot_index, now_ms, cmds);
            return false;
        }

        case SvSensorStepKind::GATE:
        {
            const std::string policy = (st.on_timeout == "end")
                                     ? "end" : "continue";
            cmds.push_back(SvCommand::journal("S: " + m->id + " gate " + st.id +
                    " timed out -> " + policy));
            if (policy == "continue")
            {
                ++s.cursor;
                advanceSlot(slot_index, now_ms, cmds);
            }
            else
                return endPass(slot_index, now_ms, cmds);
            return false;
        }

        case SvSensorStepKind::BRANCH:
        {
            cmds.push_back(SvCommand::journal("S: " + m->id + " branch " + st.id +
                    " timed out -> " +
                    (st.else_mission.empty() ? "standby" : st.else_mission)));
            const std::string target = st.else_mission;
            const bool freed = endPass(slot_index, now_ms, cmds);
            activateBranchTarget(target, "", Json_de::object(), now_ms,
                                 SvEventMeta(), cmds);
            return freed;
        }

        case SvSensorStepKind::EMIT:
            return false;   // emits never sit on a deadline
    }
    return false;
}


bool CSensorLane::startNextPass (const int slot_index, const int64_t now_ms,
                                 std::vector<SvCommand>& cmds)
{
    if (slot_index >= (int) m_slots.size()) return false;
    SvSensorSlot& s = m_slots[slot_index];
    const SvMission* mm = s.mission;
    if (mm == nullptr) return false;

    s.activation_no = ++m_activation_serial;
    s.cursor = 0;
    s.state = SvSensorSlotState::RUNNING;
    s.deadline_ms = -1;
    s.step_entered_ms = -1;
    s.cond_release_ms = -1;
    s.cond_unarmed_step = -1;
    s.released.clear();             // step payloads are pass-scoped
    s.pending_action_id.clear();
    s.pass_started_ms = now_ms;
    s.exit_done = false;

    cmds.push_back(SvCommand::journal("S: " + mm->id +
            " repeat pass (act " + std::to_string(s.activation_no) + ")"));
    advanceSlot(slot_index, now_ms, cmds);
    // a repeat mission can never free its slot in the same pass entry
    return slot_index >= (int) m_slots.size() ||
           m_slots[slot_index].mission != mm;
}


// ---------------------------------------------------------------- claims

bool CSensorLane::claimsFreeFor (const SvMission& m,
                                 const SvSensorSlot* ignore) const
{
    // TASK-PF-01: the mission's effective keys, not just m.claims
    return holderOf(svClaimKeys(m, m_claim_scope), ignore).empty();
}


std::string CSensorLane::holderOf (const std::set<std::string>& want,
                                   const SvSensorSlot* ignore) const
{
    for (const SvSensorSlot& s : m_slots)
    {
        if (&s == ignore) continue;
        if (s.state == SvSensorSlotState::SUSPENDED) continue;
        if (s.mission == nullptr) continue;
        if (svClaimKeysConflict(want,
                svClaimKeys(*s.mission, m_claim_scope)))
            return s.mission->id;
    }
    return std::string();
}


void CSensorLane::recheckSuspended (const int64_t now_ms,
                                  std::vector<SvCommand>& cmds)
{
    // by identity: a resumed pass may walk off its end and free its slot
    const auto resumable = [this] (const SvSensorSlot& s)
    {
        return s.state == SvSensorSlotState::SUSPENDED && s.mission != nullptr &&
               claimsFreeFor(*s.mission, &s);
    };
    std::vector<uint64_t> seen;
    for (int i = nextUnseen(seen, resumable); i >= 0;
         i = nextUnseen(seen, resumable))
    {
        SvSensorSlot& s = m_slots[i];
        seen.push_back(s.uid);
        const SvMission* m = s.mission;

        // the suspension ran on_exit, which undid what this pass had set
        // up (a started scan, a tuned receiver) - resuming at the kept
        // cursor would wait on a capability that is switched off. The
        // pass restarts at step 0 as a new activation; a pending do's
        // result was dropped while suspended and its id is not re-used.
        // A repeat mission keeps its pacing between pass starts.
        const int64_t paced_at = (m->end_state == "repeat")
            ? s.pass_started_ms + (int64_t) (m->repeat_min_s * 1000.0)
            : now_ms;
        s.pending_action_id.clear();
        s.released.clear();
        s.deadline_ms = -1;
        if (paced_at > now_ms)
        {
            // nothing set up again yet: on_exit stays done until the
            // next pass starts (startNextPass re-arms it)
            s.state = SvSensorSlotState::WAIT_REPEAT;
            s.cursor = (int) m->steps.size();
            s.repeat_at_ms = paced_at;
            cmds.push_back(SvCommand::journal("S: " + m->id +
                    " resumed - claims free, next pass in " +
                    std::to_string((int) ((paced_at - now_ms) / 1000)) + " s"));
            cmds.push_back(SvCommand::status());
            continue;
        }

        s.activation_no = ++m_activation_serial;
        s.cursor = 0;
        s.state = SvSensorSlotState::RUNNING;
        s.step_entered_ms = -1;
        s.cond_release_ms = -1;
        s.cond_unarmed_step = -1;
        s.pass_started_ms = now_ms;
        s.exit_done = false;
        cmds.push_back(SvCommand::journal("S: " + m->id +
                " resumed - claims free, pass restarts (act " +
                std::to_string(s.activation_no) + ")"));
        cmds.push_back(SvCommand::status());
        advanceSlot(i, now_ms, cmds);
    }
}


void CSensorLane::suspendSlot (SvSensorSlot& s, const std::string& winner,
                               std::vector<SvCommand>& cmds)
{
    s.state = SvSensorSlotState::SUSPENDED;
    s.deadline_ms = -1;
    cmds.push_back(SvCommand::journal("S: " +
            (s.mission != nullptr ? s.mission->id : std::string("?")) +
            " suspended - claim lost to " + winner));
    if (!s.exit_done)
    {
        // claims released: the exit actions run before the winner enters
        dispatchOnExit(s, cmds);
        s.exit_done = true;
    }
    cmds.push_back(SvCommand::status());
}


std::string CSensorLane::makeActionId (const SvSensorSlot& s,
                                       const int step_index) const
{
    return m_run_id + ":s:" +
           (s.mission != nullptr ? s.mission->id : std::string("?")) + ":" +
           std::to_string(s.activation_no) + ":" + std::to_string(step_index);
}


// ---------------------------------------------------------------- out

Json_de CSensorLane::serializeState (const int64_t now_ms) const
{
    Json_de j;
    j["activation_no"] = m_activation_serial;
    j["emit_counter"] = m_emit_counter;
    Json_de slots = Json_de::array();
    for (const SvSensorSlot& s : m_slots)
    {
        Json_de sj;
        sj["mission"] = (s.mission != nullptr) ? s.mission->id : "";
        sj["activation_no"] = s.activation_no;
        sj["cursor"] = s.cursor;
        sj["state"] = svSensorSlotStateName(s.state);
        sj["deadline_left_ms"] =
            (s.state == SvSensorSlotState::RUNNING && s.deadline_ms >= 0)
          ? std::max<int64_t>(0, s.deadline_ms - now_ms) : 0;
        sj["repeat_left_ms"] =
            (s.state == SvSensorSlotState::WAIT_REPEAT && s.repeat_at_ms >= 0)
          ? std::max<int64_t>(0, s.repeat_at_ms - now_ms) : 0;
        sj["trigger_payload"] = s.trigger_payload.is_object()
                              ? s.trigger_payload : Json_de::object();
        Json_de released = Json_de::object();
        for (const auto& kv : s.released) released[kv.first] = kv.second;
        sj["released_payloads"] = released;
        sj["pending_action_id"] = s.pending_action_id;
        // a suspended slot already ran on_exit - a stop after restore
        // must not run it again
        sj["exit_done"] = s.exit_done;
        // MP-0215: an installed perceive scope must survive a reboot so
        // the pass exit still restores the unit default
        sj["perceive_scope"] = s.perceive_scope;
        sj["perceive_step"] = s.perceive_step;
        sj["perceive_cam"] = s.perceive_cam;
        // MP-0217: a landed tracker lock must survive a reboot so the
        // pass exit still unlocks the same (party, cam)
        sj["track_scope"] = s.track_scope;
        sj["track_step"]  = s.track_step;
        sj["track_party"] = s.track_party;
        sj["track_trk"]   = s.track_trk;
        sj["track_cam"]   = s.track_cam;
        slots.push_back(sj);
    }
    j["slots"] = slots;
    return j;
}


Json_de CSensorLane::statusSensors (const int64_t now_ms) const
{
    Json_de arr = Json_de::array();
    for (const SvSensorSlot& s : m_slots)
    {
        int64_t left_ms = 0;
        if (s.state == SvSensorSlotState::RUNNING && s.deadline_ms >= 0)
            left_ms = s.deadline_ms - now_ms;
        else if (s.state == SvSensorSlotState::WAIT_REPEAT && s.repeat_at_ms >= 0)
            left_ms = s.repeat_at_ms - now_ms;
        if (left_ms < 0) left_ms = 0;

        std::string step = "-";
        if (s.mission != nullptr &&
            s.cursor >= 0 && s.cursor < (int) s.mission->steps.size())
            step = s.mission->steps[s.cursor].id;

        arr.push_back({{"m", s.mission != nullptr ? s.mission->id : ""},
                       {"step", step},
                       {"st", svSensorSlotStateName(s.state)},
                       {"left_s", (int) ((left_ms + 999) / 1000)},
                       {"act", s.activation_no}});
    }
    return arr;
}
