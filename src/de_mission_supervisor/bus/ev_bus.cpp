/**
 * @file ev_bus.cpp
 * @brief P4A-04: CEventBus - the 1090 fleet event transport.
 */

#include <chrono>
#include "../../de_common/de_platform/de_clock.hpp"

#include "../../de_common/de_databus/messages.hpp"
#include "ev_bus.hpp"

using namespace de::mission_supervisor::bus;


int64_t CEventBus::now () const
{
    if (now_mono) return now_mono();
    // GL-0192: the sim clock seam - same base as CSupervisor::nowMs.
    return static_cast<int64_t>(de::clock::simNowUsec() / 1000);
}


CEventBus::CEventBus ()
{
    resetAll();
    m_recipient_sources.push_back(&m_learned_recipients);     // always-on fallback source
    m_dedupe_store.on_gap = [this] (const std::string& src, const int64_t lo,
                              const int64_t hi)
    {
        ++m_gaps;
        if (journal)
            journal("BUS_GAP", {{"src", src},
                                {"lo", lo}, {"hi", hi},
                                {"missed", hi - lo + 1}});
    };
    m_dedupe_store.on_late = [this] (const std::string& src, const int64_t seq)
    {
        if (journal)
            journal("BUS_GAP", {{"src", src}, {"seq", seq},
                                {"late", true}});
    };
    // P4A-05: every tracked event ends with a delivery report (A9: the
    // report names the path - "srv" is the only one until P2P lands)
    m_delivery_tracker.on_report = [this] (const EvDeliveryReport& r)
    {
        markDirty();                // pending table rides the run file
        if (r.no_recipients)
        {
            // nobody was ever expected (no peer of this run heard before
            // the TTL) - not a delivery, not a failure
            if (journal)
                journal("NO_RECIPIENTS", {{"id", r.id}, {"n", r.name},
                                          {"via", "srv"}});
            return;
        }
        if (r.delivered)
        {
            Json_de f = {{"id", r.id}, {"n", r.name},
                         {"in_ms", r.latency_ms}, {"via", "srv"}};
            if (r.late) f["late"] = true;   // a late joiner acked too
            if (journal) journal("DELIVERED", f);
            return;
        }
        if (journal)
            journal("UNDELIVERED", {{"id", r.id}, {"n", r.name},
                                    {"missing", r.missing},
                                    {"why", r.why}, {"via", "srv"}});
        if (notify)
        {
            std::string missing;
            for (const std::string& p : r.missing)
                missing += (missing.empty() ? "" : ",") + p;
            notify("bus: event " + r.name + " undelivered (" + r.why +
                   ") - missing " + missing);
        }
    };
    m_delivery_tracker.on_table_full = [this] ()
    {
        if (journal)
            journal("BUS_ERR", {{"why", "delivery table full"}});
    };
    // P4F-03: sticky retries skip roster-lost parties (the back edge
    // catch-up covers them); signals keep the P4A-05 behaviour
    m_delivery_tracker.is_lost = [this] (const std::string& party)
    {
        for (const IEvRecipients* r : m_recipient_sources)
            if (r && r->lost(party)) return true;
        return false;
    };
}


void CEventBus::reset ()
{
    m_dedupe_store.reset();
    m_delivery_tracker.reset(now());      // pending events report UNDELIVERED
    m_ack_sender.reset();
    m_learned_recipients.clear();
    m_last_heard_mono_ms.clear();
    m_beacon_sent = false;
    m_pre_start_events.clear();
    m_last_drop_mono_ms.clear();
    // keep m_event_sequence: the same run resumes after a reconnect/reload;
    // resetAll() (package unload) drops it.
}


void CEventBus::resetAll ()
{
    reset();
    m_event_sequence  = 0;
    m_fact_sequence = 0;
    m_state_dirty   = false;
    m_events_out = m_events_in = m_duplicates = m_drops = m_gaps = 0;
    m_received_via.clear();
    m_bus_context = EvBusContext{};
}


void CEventBus::setBusSeq (const int64_t s)
{
    m_event_sequence = s;
    m_state_dirty   = false;
}


int64_t CEventBus::busSeq () const
{
    return m_event_sequence;
}


void CEventBus::markDirty ()
{
    m_state_dirty = true;
}


bool CEventBus::consumeDirty ()
{
    const bool was = m_state_dirty;
    m_state_dirty = false;
    return was;
}


Json_de CEventBus::stateJson () const
{
    Json_de j = m_dedupe_store.stateJson(STATE_IDS_MAX);
    // P4A-05: the pending table + save-time mono + boot_id - a restart
    // on the same boot resumes the retries, a reboot drops them as
    // UNDELIVERED (unknown elapsed, conservative). P4F-03: the fact
    // sequence rides the same block so a reboot never reuses an fq.
    Json_de dlv = m_delivery_tracker.stateJson(now());
    if (boot_id) dlv["boot"] = boot_id();
    j["dlv"] = dlv;
    j["fq"] = m_fact_sequence;
    return j;
}


void CEventBus::restoreState (const Json_de& j)
{
    m_dedupe_store.restoreState(j, now());
    m_fact_sequence = j.value("fq", m_fact_sequence);
    if (j.is_object() && j.contains("dlv") && j["dlv"].is_object())
    {
        const Json_de& dlv = j["dlv"];
        const std::string saved = dlv.value("boot", std::string());
        const bool same_boot = boot_id && !saved.empty() &&
                               saved == boot_id();
        m_delivery_tracker.restoreState(dlv, now(), same_boot);
        markDirty();
    }
}


bool CEventBus::isActive () const
{
    return context ? context().fleet_active : m_bus_context.fleet_active;
}


void CEventBus::syncContext ()
{
    if (context)
    {
        m_bus_context = context();
        markDirty();            // idempotent seq persist
    }
}


Json_de CEventBus::publish (const std::string& name,
                            const Json_de& payload,
                            const std::string& target)
{
    const EvBusContext ctx = context ? context() : m_bus_context;
    m_bus_context = ctx;
    if (!ctx.fleet_active) return Json_de{};

    SvEvEnvelope e;
    e.v       = 1;
    e.op      = ctx.operation_name;
    e.oh      = ctx.operation_hash;
    e.run     = ctx.run_id;
    e.id      = evMakeUuid4();
    e.src     = ctx.self_party_id;
    e.role    = ctx.role;
    e.seq     = ++m_event_sequence;
    e.t       = now_fleet_ms ? now_fleet_ms() : 0;   // P4A-07 fleet ms
    e.age     = 0;
    e.ttl_s   = 300;            // PROTOCOL 1090 default
    auto ttl = ctx.event_ttl_s.find(name);
    if (ttl != ctx.event_ttl_s.end() && ttl->second > 0)
        e.ttl_s = ttl->second;
    e.n       = name;
    e.p       = payload.is_object() ? payload : Json_de::object();
    e.tgt     = target;
    e.ack     = true;   // P4A-05: receivers answer every copy with a 1091

    // P4F-03: a declared sticky event (or an implicit one via a target)
    // is a fact - its own fq sequence, a day-long ttl so a pre-P4F peer
    // does not drop it at once, and the tracker never expires it
    const bool sticky = ctx.sticky_events.count(name) != 0 &&
                        name.rfind("sys.", 0) != 0;
    if (sticky)
    {
        e.st    = 1;
        e.fq    = ++m_fact_sequence;
        e.ttl_s = 86400;
    }

    // own source consumes its seq so a replayed own event (same id) is a
    // plain dup, never a held gap; a server echo hits the same cache
    m_dedupe_store.markSeen(e.id, now(), e.ttl_s * 1000);
    m_dedupe_store.noteSeq(e.src, e.seq);

    // persist the sequence BEFORE the envelope leaves so a restart never
    // reuses a number peers already saw (F5)
    markDirty();
    if (persist_seq) persist_seq();

    if (deliver) deliver(e);        // local delivery once, no BUS_IN:
    ++m_events_out;                        // `in` counts remote accepts only

    // the supervisor's send_msg hook maps {tg,mt,ms} onto API_sendCMD;
    // _GD_ reaches the whole fleet incl. the GCS event log
    const int64_t now_ms = now();
    Json_de wire = {{"mt", TYPE_AndruavMessage_DE_EVENT},
                    {"tg", ANDRUAV_PROTOCOL_SENDER_ALL},
                    {"ms", e.toJson()}};
    // the deferred build restamps the age when the copy leaves (P4A-05,
    // TASK-07: on the io thread right before the write)
    wire[EV_WIRE_CREATED_KEY] = now_ms;
    if (send_msg) send_msg(wire);
    // a broadcast envelope announces us like a beacon does
    m_beacon_sent = true;
    m_last_beacon_mono_ms = now_ms;
    if (journal)
    {
        journal("BUS_OUT", {{"n", name}, {"id", e.id}, {"seq", e.seq},
                            {"op", ctx.operation_name}});
        if (sticky)
            journal("FACT_OUT", {{"n", name}, {"fq", e.fq},
                                 {"id", e.id}});
    }
    // P4A-05: sender-side tracking - pending = expected - acked; the
    // retries run from onTick's poll, an empty set reports DELIVERED now
    m_delivery_tracker.track(e, expectedFor(e.run, ctx), now_ms);
    return wire;
}


void CEventBus::deliverEnv (const SvEvEnvelope& e, const int64_t rx_mono)
{
    (void) rx_mono;
    if (deliver) deliver(e);
    ++m_events_in;
    markDirty();                    // ordering/id state rides the run file
    if (journal)
        journal("BUS_IN", {{"n", e.n}, {"src", e.src}, {"seq", e.seq},
                           {"id", e.id}, {"run", e.run}});
}


void CEventBus::drop (const char* reason, const Json_de& extra,
                      const EvBusContext& ctx)
{
    ++m_drops;
    const int64_t now_ms = now();
    auto last = m_last_drop_mono_ms.find(reason);
    if (last != m_last_drop_mono_ms.end() && now_ms - last->second < DROP_LOG_MIN_MS)
        return;                                 // <= 1 line/s per reason
    m_last_drop_mono_ms[reason] = now_ms;
    if (!journal) return;
    Json_de f = extra.is_object() ? extra : Json_de::object();
    f["why"] = reason;
    if (!ctx.operation_name.empty()) f["op"] = ctx.operation_name;
    journal("BUS_DROP", f);
}


void CEventBus::deliverReleased (std::vector<CEvDedupe::Due>& due,
                                 const int64_t now_ms,
                                 const EvBusContext& ctx)
{
    for (auto& d : due)
    {
        // P4F-03: a held fact never dies of TTL - the release re-check
        // applies to signals only
        const bool sticky = d.envelope.st == 1 ||
                            ctx.sticky_events.count(d.envelope.n) != 0;
        if (!sticky && evEnvelopeExpired(d.envelope, d.received_mono_ms,
                                         now_ms))
        {
            // never delivered: a fresh-age resend (P4A-05) may still land
            m_dedupe_store.forget(d.envelope.id);
            drop("ttl expired", {{"id", d.envelope.id},
                                 {"src", d.envelope.src},
                                 {"n", d.envelope.n},
                                 {"seq", d.envelope.seq}}, ctx);
            continue;
        }
        if (sticky && fact_known && fact_known(d.envelope.id))
        {
            ++m_duplicates;                            // replayed meanwhile
            continue;
        }
        deliverEnv(d.envelope, now_ms);
    }
}


void CEventBus::noteAck (const SvEvEnvelope& e, const int64_t now_mono,
                         const EvBusContext& ctx)
{
    // every accepted (or duplicate) copy is acked - a resend must not be
    // mistaken for a lost one; our own echo is never acked
    if (!e.ack || e.src == ctx.self_party_id || ctx.self_party_id.empty()) return;
    // P4F-03: a relayed fact is acked to the relay (rl), not the author
    const std::string& to = e.rl.empty() ? e.src : e.rl;
    if (to == ctx.self_party_id) return;
    m_ack_sender.note(to, e.run, e.id, now_mono);
}


void CEventBus::flushAcks (const int64_t now_mono, const EvBusContext& ctx)
{
    for (const CEvAckOut::Batch& b : m_ack_sender.poll(now_mono))
    {
        const Json_de wire = {{"mt", TYPE_AndruavMessage_DE_EVENT_ACK},
                              {"tg", b.target_party},
                              {"ms", {{"v", 1}, {"run", b.run_id},
                                      {"ids", b.event_ids},
                                      {"from", ctx.self_party_id}}}};
        if (send_msg) send_msg(wire);
    }
}


std::set<std::string> CEventBus::expectedFor (const std::string& run,
                                              const EvBusContext& ctx) const
{
    // binding (P4A-09) + learned (fallback) union; a roster-lost party
    // is skipped until it is back (P4A-07)
    std::set<std::string> out;
    for (const IEvRecipients* r : m_recipient_sources)
        if (r) r->expected(run, out);
    out.erase(ctx.self_party_id);
    for (auto it = out.begin(); it != out.end(); )
    {
        bool lost = false;
        for (const IEvRecipients* r : m_recipient_sources)
            lost = lost || (r && r->lost(*it));
        it = lost ? out.erase(it) : std::next(it);
    }
    return out;
}


void CEventBus::sendRetries (const int64_t now_mono)
{
    std::vector<EvSend> sends = m_delivery_tracker.poll(now_mono);
    if (sends.empty()) return;
    // one wire message per missing party; the journal gets one
    // BUS_RETRY line per event with its target list
    Json_de by_id = Json_de::object();
    std::vector<std::string> order;
    for (const EvSend& s : sends)
    {
        if (!by_id.contains(s.envelope.id))
        {
            by_id[s.envelope.id] = {{"n", s.envelope.n},
                                   {"age", s.envelope.age},
                                   {"to", Json_de::array()}};
            order.push_back(s.envelope.id);
        }
        by_id[s.envelope.id]["to"].push_back(s.target_party);
        Json_de wire = {{"mt", TYPE_AndruavMessage_DE_EVENT},
                        {"tg", s.target_party},
                        {"ms", s.envelope.toJson()}};
        wire[EV_WIRE_CREATED_KEY] = s.created_mono_ms;
        if (send_msg) send_msg(wire);
    }
    if (journal)
        for (const std::string& id : order)
        {
            Json_de f = by_id[id];
            f["id"] = id;
            f["via"] = "srv";
            journal("BUS_RETRY", f);
        }
}


void CEventBus::learnPeer (const std::string& party, const std::string& oh,
                           const std::string& run, const int64_t now_mono,
                           const EvBusContext& ctx)
{
    if (party.empty() || party == ctx.self_party_id || run.empty()) return;
    if (!m_learned_recipients.note(party, oh, run)) return;    // known already
    // a roster-lost party is skipped until it is back (P4A-07)
    for (const IEvRecipients* r : m_recipient_sources)
        if (r && r->lost(party)) return;
    // a recipient learned after the publish joins the live events of
    // its run - otherwise an event published before the peer was first
    // heard would never be retried to it
    m_delivery_tracker.join(party, run, now_mono);
}


void CEventBus::heard (const std::string& party, const int64_t now_mono)
{
    auto it = m_last_heard_mono_ms.find(party);
    const bool back = it != m_last_heard_mono_ms.end() &&
                      now_mono - it->second >= m_back_silence_ms;
    m_last_heard_mono_ms[party] = now_mono;
    // "back" = heard again after a silence; ordinary traffic from a
    // party whose ack is still in its 200 ms batch is not a link loss
    if (back && m_delivery_tracker.isPendingFor(party))
        m_delivery_tracker.partyBack(party, now_mono);
}


void CEventBus::sendBeacon (const int64_t now_mono, const EvBusContext& ctx)
{
    if (!ctx.fleet_active || ctx.run_id.empty() || ctx.self_party_id.empty()) return;
    // P4A-07: while the roster sender broadcasts (READY/RUNNING/PAUSED,
    // sv_roster_hz) it covers presence - the slow beacon stays silent
    if (ctx.presence_covered) return;
    if (m_beacon_sent && now_mono - m_last_beacon_mono_ms < EV_BEACON_MS) return;
    m_beacon_sent = true;
    m_last_beacon_mono_ms = now_mono;
    // minimal 1092: who is in this operation run (learned recipients +
    // back detection for idle peers); P4A-07 adds the roster fields.
    // Sent only after EV_BEACON_MS without a broadcast of ours.
    const Json_de wire = {{"mt", TYPE_AndruavMessage_DE_ROSTER},
                          {"tg", ANDRUAV_PROTOCOL_SENDER_ALL},
                          {"ms", {{"v", 1}, {"op", ctx.operation_name},
                                  {"oh", evOhShort(ctx.operation_hash)},
                                  {"run", ctx.run_id},
                                  {"src", ctx.self_party_id}, {"role", ctx.role}}}};
    if (send_msg) send_msg(wire);
}


void CEventBus::ingestAndDeliver (const SvEvEnvelope& e,
                                  const int64_t now_ms,
                                  const EvBusContext& ctx)
{
    noteAck(e, now_ms, ctx);    // every accepted copy is acked (P4A-05)
    switch (m_dedupe_store.ingest(e, now_ms))
    {
        case EvDedupeVerdict::DUPLICATE:
            ++m_duplicates;                            // silent + counter
            break;
        case EvDedupeVerdict::BUFFERED:
        {
            // a full hold buffer gives its gap up right away
            auto due = m_dedupe_store.popDue(now_ms);
            deliverReleased(due, now_ms, ctx);
            break;
        }
        case EvDedupeVerdict::DELIVER:
        {
            deliverEnv(e, now_ms);
            // a fill releases every successor it made contiguous
            auto due = m_dedupe_store.popContiguous(e.src);
            deliverReleased(due, now_ms, ctx);
            break;
        }
    }
}


void CEventBus::onWire (const Json_de& jMsg, const std::string& path)
{
    const int64_t now_ms = now();
    const EvBusContext ctx = context ? context() : m_bus_context;
    m_bus_context = ctx;
    ++m_received_via[path];
    const Json_de& ms = jMsg.contains("ms") ? jMsg["ms"] : Json_de{};
    const std::string sd = (jMsg.contains("sd") && jMsg["sd"].is_string())
                           ? jMsg["sd"].get<std::string>() : "";

    SvEvEnvelope e;
    std::string why;
    if (!evEnvelopeParse(ms, e, why))
    {
        drop("parse", {{"reason", why}, {"sd", sd}}, ctx);
        return;
    }
    const Json_de idf = {{"id", e.id}, {"src", e.src}, {"n", e.n},
                         {"seq", e.seq}, {"sd", sd}};

    // op_hash -> "other operation"
    if (e.oh.empty() || e.oh != ctx.operation_hash)
    {
        drop("other operation", idf, ctx);
        return;
    }

    // P4F-03: the receiver trusts ITS OWN package's sticky list, not the
    // wire flag - a sticky name without st:1 is still a fact, an st:1
    // envelope for a non-sticky name is a normal event. sys.* is never
    // a fact.
    const bool sticky = ctx.sticky_events.count(e.n) != 0 &&
                        e.n.rfind("sys.", 0) != 0;
    if (sticky) e.st = 1;

    // sender identity: envelope src must equal the server-stamped sd
    // (only when the transport supplied one - loopback omits it). Checked
    // before the pre-START buffer, which does not keep sd.
    // P4F-03 F6: or it is a replayed fact - "rl" names the actual sender
    // while the original (bound) author stays in src.
    bool relayed = false;
    if (!sd.empty() && e.src != sd)
    {
        const bool bound_src = !ctx.bound_parties.empty()
                               ? ctx.bound_parties.count(e.src) != 0
                               : m_learned_recipients.has(e.src, e.run);
        if (!(sticky && !e.rl.empty() && e.rl == sd && bound_src))
        {
            drop("sender mismatch", idf, ctx);
            return;
        }
        relayed = true;
        if (journal)
            journal("BUS_RELAY", {{"src", e.src}, {"rl", e.rl},
                                  {"id", e.id}, {"n", e.n}});
    }
    else if (sticky && !e.rl.empty() && e.rl == sd && !sd.empty())
    {
        // the holder replayed its OWN fact (rl == src == sd): still a
        // replay - its seq sits far behind next_seq[src] and must not
        // gate the live stream, so it delivers at once like any relay
        relayed = true;
        if (journal)
            journal("BUS_RELAY", {{"src", e.src}, {"rl", e.rl},
                                  {"id", e.id}, {"n", e.n}});
    }

    // P4A-05: an authenticated peer of this op - it joins the learned
    // recipient set (only role-bearing senders: a GCS manual fire has
    // no role and a GCS never acks), and traffic after a silence from a
    // party that still owes acks proves it is back (catch-up trigger
    // until the roster lands)
    // a relayed copy proves only the relay is alive - never the absent
    // author (P4F-03 scenario 3: the author may be gone for good)
    heard(relayed ? e.rl : e.src, now_ms);
    if (!relayed && !e.role.empty())
        learnPeer(e.src, e.oh, e.run, now_ms, ctx);

    // TTL (CLOCK.md T1): age + elapsed monotonic > ttl. An expired copy
    // is still acked - it stops useless retries. P4F-03: a fact has no
    // TTL expiry - the check is skipped for sticky names.
    if (!sticky && evEnvelopeExpired(e, now_ms, now_ms))
    {
        noteAck(e, now_ms, ctx);
        drop("ttl expired", idf, ctx);
        flushAcks(now_ms, ctx);
        return;
    }

    // run -> "other run"; before START hold a short buffer (P4A-04:
    // events may land between DEPLOY and START)
    if (e.run != ctx.run_id)
    {
        if (!ctx.run_started)
        {
            while (m_pre_start_events.size() >= CEvDedupe::EV_PRESTART_MAX)
                m_pre_start_events.pop_front();        // drop the oldest
            m_pre_start_events.push_back({e, now_ms});
        }
        else
        {
            drop("other run", idf, ctx);
        }
        return;
    }

    // P4F-03 step 6: sticky ids dedupe against the fact store (a replay
    // hours later is still a duplicate), not only the 30-min cache
    if (sticky && fact_known && fact_known(e.id))
    {
        noteAck(e, now_ms, ctx);    // still acked - stops the resends
        ++m_duplicates;
        flushAcks(now_ms, ctx);
        return;
    }

    if (relayed)
    {
        // P4F-03 step 7: a replayed fact does not touch next_seq[src] -
        // it is delivered at once; the original stream's gap logic is
        // independent. The ack goes to `rl` (noteAck handles that).
        noteAck(e, now_ms, ctx);
        deliverEnv(e, now_ms);
    }
    else
    {
        ingestAndDeliver(e, now_ms, ctx);
    }
    flushAcks(now_ms, ctx);         // a 32-id batch leaves at once
}


void CEventBus::onAck (const Json_de& ms, const std::string& sd,
                       const std::string& path)
{
    (void) path;
    const int64_t now_ms = now();
    const EvBusContext ctx = context ? context() : m_bus_context;
    m_bus_context = ctx;

    SvEvAck a;
    std::string why;
    if (!evAckParse(ms, a, why))
    {
        drop("ack parse", {{"reason", why}, {"sd", sd}}, ctx);
        return;
    }
    // the stamped sender must own the ack (same rule as envelope src)
    if (!sd.empty() && a.from != sd)
    {
        drop("ack sender mismatch", {{"from", a.from}, {"sd", sd}}, ctx);
        return;
    }
    m_delivery_tracker.ack(a.from, a.ids, now_ms);
    markDirty();                    // pending table rides the run file
    // an acking unit is a recipient of that run (its own sends may not
    // have reached us yet); after a silence it is "back"
    heard(a.from, now_ms);
    learnPeer(a.from, ctx.operation_hash, a.run, now_ms, ctx);
}


void CEventBus::onRoster (const Json_de& ms, const std::string& sd)
{
    const int64_t now_ms = now();
    const EvBusContext ctx = context ? context() : m_bus_context;
    m_bus_context = ctx;
    if (!ctx.fleet_active) return;
    if (!ms.is_object() || ms.value("v", 0) != 1)
    {
        drop("roster parse", {{"sd", sd}}, ctx);
        return;
    }
    const auto str = [&ms] (const char* k)
    {
        return ms.contains(k) && ms[k].is_string()
             ? ms[k].get<std::string>() : std::string();
    };
    const std::string src = str("src");
    const std::string oh  = str("oh");
    const std::string run = str("run");
    // run may be empty: a READY unit has no run id yet and still
    // beacons (READY receivers accept any run - the peer table in
    // ev_roster owns the run filter). Only a missing identity is junk.
    if (src.empty())
    {
        drop("roster parse", {{"sd", sd}}, ctx);
        return;
    }
    if (!sd.empty() && src != sd)
    {
        drop("roster sender mismatch", {{"src", src}, {"sd", sd}}, ctx);
        return;
    }
    // another operation's beacon is normal fleet chatter - ignore it
    // silently (no drop counter)
    if (!evOhMatches(oh, ctx.operation_hash) || src == ctx.self_party_id) return;
    heard(src, now_ms);
    learnPeer(src, oh, run, now_ms, ctx);
}


void CEventBus::onPartyBack (const std::string& party)
{
    const int64_t now_ms = now();
    const EvBusContext ctx = context ? context() : m_bus_context;
    m_bus_context = ctx;
    // events it still owes acks for: paced catch-up, oldest first
    m_delivery_tracker.partyBack(party, now_ms);
    // events published while it was LOST skipped it (expectedFor drops
    // lost parties) - it joins every live one of the run it has not
    // acked, so a peer back from a link cut still gets them
    if (!ctx.run_id.empty() && party != ctx.self_party_id)
        m_delivery_tracker.join(party, ctx.run_id, now_ms);
}


void CEventBus::onPartyRemoved (const std::string& party)
{
    m_delivery_tracker.removeParty(party, now());
}


Json_de CEventBus::sendSys (const std::string& name,
                            const Json_de& payload,
                            const std::string& to)
{
    const EvBusContext ctx = context ? context() : m_bus_context;
    m_bus_context = ctx;
    if (!ctx.fleet_active || to.empty()) return Json_de{};

    // P4F-03: sys.facts.* travel as ordinary 1090 envelopes - a seq is
    // still consumed (persisted before it leaves, like publish) but the
    // message is never a fact, never acked, never tracked, never
    // delivered to our own lanes
    SvEvEnvelope e;
    e.v     = 1;
    e.op    = ctx.operation_name;
    e.oh    = ctx.operation_hash;
    e.run   = ctx.run_id;
    e.id    = evMakeUuid4();
    e.src   = ctx.self_party_id;
    e.role  = ctx.role;
    e.seq   = ++m_event_sequence;
    e.t     = now_fleet_ms ? now_fleet_ms() : 0;
    e.age   = 0;
    e.ttl_s = 30;
    e.n     = name;
    e.p     = payload.is_object() ? payload : Json_de::object();
    e.ack   = false;

    m_dedupe_store.markSeen(e.id, now(), e.ttl_s * 1000);
    m_dedupe_store.noteSeq(e.src, e.seq);
    markDirty();
    if (persist_seq) persist_seq();

    const Json_de wire = {{"mt", TYPE_AndruavMessage_DE_EVENT},
                          {"tg", to}, {"ms", e.toJson()}};
    if (send_msg) send_msg(wire);
    if (journal)
        journal("BUS_OUT", {{"n", name}, {"id", e.id}, {"seq", e.seq},
                            {"to", to}});
    return wire;
}


Json_de CEventBus::sendFactReplay (const SvEvEnvelope& fact,
                                   const std::string& to)
{
    const EvBusContext ctx = context ? context() : m_bus_context;
    m_bus_context = ctx;
    if (!ctx.fleet_active || to.empty()) return Json_de{};

    // the original id/src/seq/fq/p/t ride verbatim - the receiver's
    // relay rule needs only "rl" == the stamped sd to authenticate us
    SvEvEnvelope e = fact;
    e.st  = 1;
    e.rl  = ctx.self_party_id;
    e.ack = true;                   // the requester acks replays to us
    Json_de wire = {{"mt", TYPE_AndruavMessage_DE_EVENT},
                    {"tg", to}, {"ms", e.toJson()}};
    if (send_msg) send_msg(wire);
    if (journal)
        journal("FACT_RELAY", {{"n", e.n}, {"id", e.id},
                               {"src", e.src}, {"fq", e.fq},
                               {"to", to}});
    return wire;
}


void CEventBus::onStart ()
{
    const int64_t now_ms = now();
    const EvBusContext ctx = context ? context() : m_bus_context;
    m_bus_context = ctx;
    flushPreStart(ctx, now_ms);
}


void CEventBus::flushPreStart (const EvBusContext& ctx,
                               const int64_t now_mono)
{
    while (!m_pre_start_events.empty())
    {
        const PreStart ps = std::move(m_pre_start_events.front());
        m_pre_start_events.pop_front();
        const SvEvEnvelope& e = ps.envelope;
        const Json_de idf = {{"id", e.id}, {"src", e.src}, {"n", e.n},
                             {"seq", e.seq}};
        if (e.run != ctx.run_id)
        {
            // buffered events for runs that never started die here
            drop("other run", idf, ctx);
            continue;
        }
        if (evEnvelopeExpired(e, ps.received_mono_ms, now_mono))
        {
            noteAck(e, now_mono, ctx);      // expired is acked (P4A-05)
            drop("ttl expired", idf, ctx);
            continue;
        }
        // re-anchor to now: the pre-START window must not count toward
        // the 2s gap timeout
        ingestAndDeliver(e, now_mono, ctx);
    }
    flushAcks(now_mono, ctx);
}


void CEventBus::onTick ()
{
    const int64_t now_ms = now();
    const EvBusContext ctx = context ? context() : m_bus_context;
    m_bus_context = ctx;
    if (!ctx.fleet_active) return;

    // pre-START arrivals die 30 s after receipt without a matching START
    while (!m_pre_start_events.empty() &&
           now_ms - m_pre_start_events.front().received_mono_ms >= CEvDedupe::EV_PRESTART_TTL_MS)
    {
        const SvEvEnvelope& e = m_pre_start_events.front().envelope;
        noteAck(e, now_ms, ctx);            // expired is acked (P4A-05)
        drop("prestart expired", {{"id", e.id}, {"src", e.src},
                                  {"n", e.n}, {"seq", e.seq}}, ctx);
        m_pre_start_events.pop_front();
    }

    auto due = m_dedupe_store.popDue(now_ms);
    deliverReleased(due, now_ms, ctx);

    // P4A-05: ack batches past their 200 ms window and the retry /
    // catch-up schedule ride the same heartbeat
    flushAcks(now_ms, ctx);
    sendRetries(now_ms);
    sendBeacon(now_ms, ctx);
}
