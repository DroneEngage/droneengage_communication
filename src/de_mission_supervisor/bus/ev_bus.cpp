/**
 * @file ev_bus.cpp
 * @brief P4A-04: CEventBus - the 1090 fleet event transport.
 */

#include <chrono>

#include "../../de_common/de_databus/messages.hpp"
#include "ev_bus.hpp"

using namespace de::mission_supervisor::bus;


int64_t CEventBus::now () const
{
    if (now_mono) return now_mono();
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}


CEventBus::CEventBus ()
{
    resetAll();
    m_dedupe.on_gap = [this] (const std::string& src, const int64_t lo,
                              const int64_t hi)
    {
        ++m_gap;
        if (journal)
            journal("BUS_GAP", {{"src", src},
                                {"lo", lo}, {"hi", hi},
                                {"missed", hi - lo + 1}});
    };
    m_dedupe.on_late = [this] (const std::string& src, const int64_t seq)
    {
        if (journal)
            journal("BUS_GAP", {{"src", src}, {"seq", seq},
                                {"late", true}});
    };
}


void CEventBus::reset ()
{
    m_dedupe.reset();
    m_pre_start.clear();
    m_drop_last.clear();
    // keep m_bus_seq: the same run resumes after a reconnect/reload;
    // resetAll() (package unload) drops it.
}


void CEventBus::resetAll ()
{
    reset();
    m_bus_seq = 0;
    m_dirty   = false;
    m_out = m_in = m_dup = m_drop = m_gap = 0;
    m_via.clear();
    m_ctx = EvBusContext{};
}


void CEventBus::setBusSeq (const int64_t s)
{
    m_bus_seq = s;
    m_dirty   = false;
}


int64_t CEventBus::busSeq () const
{
    return m_bus_seq;
}


void CEventBus::markDirty ()
{
    m_dirty = true;
}


bool CEventBus::consumeDirty ()
{
    const bool was = m_dirty;
    m_dirty = false;
    return was;
}


Json_de CEventBus::stateJson () const
{
    return m_dedupe.stateJson(STATE_IDS_MAX);
}


void CEventBus::restoreState (const Json_de& j)
{
    m_dedupe.restoreState(j, now());
}


bool CEventBus::isActive () const
{
    return context ? context().active : m_ctx.active;
}


void CEventBus::syncContext ()
{
    if (context)
    {
        m_ctx = context();
        markDirty();            // idempotent seq persist
    }
}


Json_de CEventBus::publish (const std::string& name,
                            const Json_de& payload,
                            const std::string& target)
{
    const EvBusContext ctx = context ? context() : m_ctx;
    m_ctx = ctx;
    if (!ctx.active) return Json_de{};

    SvEvEnvelope e;
    e.v       = 1;
    e.op      = ctx.op;
    e.oh      = ctx.op_hash;
    e.run     = ctx.run;
    e.id      = evMakeUuid4();
    e.src     = ctx.src;
    e.role    = ctx.role;
    e.seq     = ++m_bus_seq;
    e.t       = 0;              // no fleet clock before P4A-07
    e.age     = 0;
    e.ttl_s   = 300;            // PROTOCOL 1090 default
    auto ttl = ctx.event_ttl.find(name);
    if (ttl != ctx.event_ttl.end() && ttl->second > 0)
        e.ttl_s = ttl->second;
    e.n       = name;
    e.p       = payload.is_object() ? payload : Json_de::object();
    e.tgt     = target;

    // own source consumes its seq so a replayed own event (same id) is a
    // plain dup, never a held gap; a server echo hits the same cache
    m_dedupe.markSeen(e.id, now(), e.ttl_s * 1000);
    m_dedupe.noteSeq(e.src, e.seq);

    // persist the sequence BEFORE the envelope leaves so a restart never
    // reuses a number peers already saw (F5)
    markDirty();
    if (persist_seq) persist_seq();

    if (deliver) deliver(e);        // local delivery once, no BUS_IN:
    ++m_out;                        // `in` counts remote accepts only

    // the supervisor's send_msg hook maps {tg,mt,ms} onto API_sendCMD;
    // _GD_ reaches the whole fleet incl. the GCS event log
    const Json_de wire = {{"mt", TYPE_AndruavMessage_DE_EVENT},
                          {"tg", ANDRUAV_PROTOCOL_SENDER_ALL},
                          {"ms", e.toJson()}};
    if (send_msg) send_msg(wire);
    if (journal)
        journal("BUS_OUT", {{"n", name}, {"id", e.id}, {"seq", e.seq},
                            {"op", ctx.op}});
    return wire;
}


void CEventBus::deliverEnv (const SvEvEnvelope& e, const int64_t rx_mono)
{
    (void) rx_mono;
    if (deliver) deliver(e);
    ++m_in;
    markDirty();                    // ordering/id state rides the run file
    if (journal)
        journal("BUS_IN", {{"n", e.n}, {"src", e.src}, {"seq", e.seq},
                           {"id", e.id}, {"run", e.run}});
}


void CEventBus::drop (const char* reason, const Json_de& extra,
                      const EvBusContext& ctx)
{
    ++m_drop;
    const int64_t now_ms = now();
    auto last = m_drop_last.find(reason);
    if (last != m_drop_last.end() && now_ms - last->second < DROP_LOG_MIN_MS)
        return;                                 // <= 1 line/s per reason
    m_drop_last[reason] = now_ms;
    if (!journal) return;
    Json_de f = extra.is_object() ? extra : Json_de::object();
    f["why"] = reason;
    if (!ctx.op.empty()) f["op"] = ctx.op;
    journal("BUS_DROP", f);
}


void CEventBus::deliverReleased (std::vector<CEvDedupe::Due>& due,
                                 const int64_t now_ms,
                                 const EvBusContext& ctx)
{
    for (auto& d : due)
    {
        if (evEnvelopeExpired(d.env, d.rx_mono, now_ms))
        {
            // never delivered: a fresh-age resend (P4A-05) may still land
            m_dedupe.forget(d.env.id);
            drop("ttl expired", {{"id", d.env.id}, {"src", d.env.src},
                                 {"n", d.env.n}, {"seq", d.env.seq}}, ctx);
            continue;
        }
        deliverEnv(d.env, now_ms);
    }
}


void CEventBus::ingestAndDeliver (const SvEvEnvelope& e,
                                  const int64_t now_ms,
                                  const EvBusContext& ctx)
{
    switch (m_dedupe.ingest(e, now_ms))
    {
        case EvDedupeVerdict::DUPLICATE:
            ++m_dup;                            // silent + counter
            break;
        case EvDedupeVerdict::BUFFERED:
        {
            // a full hold buffer gives its gap up right away
            auto due = m_dedupe.popDue(now_ms);
            deliverReleased(due, now_ms, ctx);
            break;
        }
        case EvDedupeVerdict::DELIVER:
        {
            deliverEnv(e, now_ms);
            // a fill releases every successor it made contiguous
            auto due = m_dedupe.popContiguous(e.src);
            deliverReleased(due, now_ms, ctx);
            break;
        }
    }
}


void CEventBus::onWire (const Json_de& jMsg, const std::string& path)
{
    const int64_t now_ms = now();
    const EvBusContext ctx = context ? context() : m_ctx;
    m_ctx = ctx;
    ++m_via[path];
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
    if (e.oh.empty() || e.oh != ctx.op_hash)
    {
        drop("other operation", idf, ctx);
        return;
    }

    // sender identity: envelope src must equal the server-stamped sd
    // (only when the transport supplied one - loopback omits it). Checked
    // before the pre-START buffer, which does not keep sd.
    if (!sd.empty() && e.src != sd)
    {
        drop("sender mismatch", idf, ctx);
        return;
    }

    // TTL (CLOCK.md T1): age + elapsed monotonic > ttl
    if (evEnvelopeExpired(e, now_ms, now_ms))
    {
        drop("ttl expired", idf, ctx);
        return;
    }

    // run -> "other run"; before START hold a short buffer (P4A-04:
    // events may land between DEPLOY and START)
    if (e.run != ctx.run)
    {
        if (!ctx.started)
        {
            while (m_pre_start.size() >= CEvDedupe::EV_PRESTART_MAX)
                m_pre_start.pop_front();        // drop the oldest
            m_pre_start.push_back({e, now_ms});
        }
        else
        {
            drop("other run", idf, ctx);
        }
        return;
    }

    ingestAndDeliver(e, now_ms, ctx);
}


void CEventBus::onStart ()
{
    const int64_t now_ms = now();
    const EvBusContext ctx = context ? context() : m_ctx;
    m_ctx = ctx;
    flushPreStart(ctx, now_ms);
}


void CEventBus::flushPreStart (const EvBusContext& ctx,
                               const int64_t now_mono)
{
    while (!m_pre_start.empty())
    {
        const PreStart ps = std::move(m_pre_start.front());
        m_pre_start.pop_front();
        const SvEvEnvelope& e = ps.env;
        const Json_de idf = {{"id", e.id}, {"src", e.src}, {"n", e.n},
                             {"seq", e.seq}};
        if (e.run != ctx.run)
        {
            // buffered events for runs that never started die here
            drop("other run", idf, ctx);
            continue;
        }
        if (evEnvelopeExpired(e, ps.rx_mono, now_mono))
        {
            drop("ttl expired", idf, ctx);
            continue;
        }
        // re-anchor to now: the pre-START window must not count toward
        // the 2s gap timeout
        ingestAndDeliver(e, now_mono, ctx);
    }
}


void CEventBus::onTick ()
{
    const int64_t now_ms = now();
    const EvBusContext ctx = context ? context() : m_ctx;
    m_ctx = ctx;
    if (!ctx.active) return;

    // pre-START arrivals die 30 s after receipt without a matching START
    while (!m_pre_start.empty() &&
           now_ms - m_pre_start.front().rx_mono >= CEvDedupe::EV_PRESTART_TTL_MS)
    {
        const SvEvEnvelope& e = m_pre_start.front().env;
        drop("prestart expired", {{"id", e.id}, {"src", e.src},
                                  {"n", e.n}, {"seq", e.seq}}, ctx);
        m_pre_start.pop_front();
    }

    auto due = m_dedupe.popDue(now_ms);
    deliverReleased(due, now_ms, ctx);
}
