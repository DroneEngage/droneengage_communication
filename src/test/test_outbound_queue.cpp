/**
 * TASK-07 tests: the bounded class-aware outbound queue, the 0-3
 * congestion meter, classification, config fallbacks and the moved
 * CEvSendQueue cases (producer-key dedupe, roster replace, critical
 * FIFO replacing ack-first priority).
 *
 * Covers: class order, byte/count-cap eviction order, critical
 * self-eviction, oversized entry, coalesce position + payload,
 * coalesce subset, KEEP_FIRST/REPLACE, finalize-drop, clear(), meter
 * band/up/dwell-down/window/stall/reset, config fallbacks, the
 * enabled:false FIFO identity and the deferred-build 1090 TTL path.
 */

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "../comm_server/de_outbound_queue.hpp"
#include "../de_mission_supervisor/bus/ev_routing.hpp"

using namespace de::andruav_servers;
using de::mission_supervisor::bus::evStampAge;
using de::mission_supervisor::bus::evSendKey;
using de::mission_supervisor::bus::EV_WIRE_CREATED_KEY;

static int g_checks = 0;
static int g_fails = 0;

static void check (bool cond, const char* name)
{
    ++g_checks;
    if (cond) { std::printf("PASS %s\n", name); }
    else      { std::printf("FAIL %s\n", name); ++g_fails; }
}

static DeOutEntry mk (const std::string& data, const int mt,
                      const DeOutClass cls, const int64_t enq = 0)
{
    DeOutEntry e;
    e.data = data;
    e.mt = mt;
    e.cls = cls;
    e.enqueued_ms = enq;
    return e;
}

static DeOutEntry popOrDie (CDeOutboundQueue& q, const int64_t now = 0)
{
    DeOutEntry e;
    int64_t soj = -1;
    check(q.pop(e, now, soj), "pop non-empty");
    return e;
}


// ---------------------------------------------------------------- queue

static void test_class_order ()
{
    CDeOutboundQueue q;
    q.push(mk("m1", 1020, DeOutClass::MUST_DELIVER));
    q.push(mk("c1", 1090, DeOutClass::CRITICAL));
    q.push(mk("m2", 1020, DeOutClass::MUST_DELIVER));
    q.push(mk("w1", 1002, DeOutClass::LATEST_WINS));
    q.push(mk("c2", 1091, DeOutClass::CRITICAL));

    DeOutEntry e; int64_t s;
    check(q.pop(e, 0, s) && e.data == "c1", "critical first");
    check(q.pop(e, 0, s) && e.data == "c2", "critical FIFO");
    check(q.pop(e, 0, s) && e.data == "m1", "shared FIFO 1");
    check(q.pop(e, 0, s) && e.data == "m2", "shared FIFO 2");
    check(q.pop(e, 0, s) && e.data == "w1", "latest_wins last in FIFO");
    check(!q.pop(e, 0, s), "empty");
}

static void test_eviction_byte_cap ()
{
    DeOutboundConfig cfg;
    cfg.max_bytes = 100;
    cfg.max_messages = 1000;
    CDeOutboundQueue q(cfg);
    q.push(mk(std::string(60, 'a'), 1020, DeOutClass::MUST_DELIVER));
    q.push(mk(std::string(30, 'w'), 1002, DeOutClass::LATEST_WINS));
    q.push(mk(std::string(60, 'b'), 1020, DeOutClass::MUST_DELIVER));

    // 60+30+60 = 150 > 100: evict oldest latest_wins (30w) first,
    // still over -> evict oldest must_deliver (60a)
    check(q.size() == 1, "byte cap evicts until fit");
    check(q.dropped(DeOutClass::LATEST_WINS) == 1, "latest_wins evicted first");
    check(q.dropped(DeOutClass::MUST_DELIVER) == 1, "must_deliver evicted second");
    DeOutEntry e = popOrDie(q);
    check(e.data == std::string(60, 'b'), "survivor is the newest");
}

static void test_eviction_count_cap ()
{
    DeOutboundConfig cfg;
    cfg.max_bytes = 1 << 20;
    cfg.max_messages = 3;
    CDeOutboundQueue q(cfg);
    q.push(mk("w1", 1002, DeOutClass::LATEST_WINS));
    q.push(mk("m1", 1020, DeOutClass::MUST_DELIVER));
    q.push(mk("m2", 1020, DeOutClass::MUST_DELIVER));
    q.push(mk("m3", 1020, DeOutClass::MUST_DELIVER));   // over -> drop w1
    q.push(mk("m4", 1020, DeOutClass::MUST_DELIVER));   // over -> drop m1

    check(q.size() == 3, "count cap holds");
    DeOutEntry e; int64_t s;
    check(q.pop(e, 0, s) && e.data == "m2", "latest_wins dropped first under count cap");
    check(q.pop(e, 0, s) && e.data == "m3", "fifo continues");
    check(q.pop(e, 0, s) && e.data == "m4", "fifo tail");
}

static void test_critical_self_eviction ()
{
    DeOutboundConfig cfg;
    cfg.critical_max_messages = 4;
    CDeOutboundQueue q(cfg);
    for (int i = 0; i < 6; ++i)
        q.push(mk("c" + std::to_string(i), 1090, DeOutClass::CRITICAL));
    check(q.criticalSize() == 4, "critical lane capped");
    check(q.dropped(DeOutClass::CRITICAL) == 2, "two critical self-evicted");
    DeOutEntry e = popOrDie(q);
    check(e.data == "c2", "oldest two went (c2 survives)");
}

static void test_oversized_entry ()
{
    DeOutboundConfig cfg;
    cfg.max_bytes = 100;
    CDeOutboundQueue q(cfg);
    q.push(mk(std::string(500, 'x'), 1020, DeOutClass::MUST_DELIVER));
    check(q.size() == 1, "oversized entry accepted on empty queue");
    check(q.bytes() == 500, "bytes counted");
}

static void test_coalesce_position ()
{
    CDeOutboundQueue q;
    DeOutEntry a = mk("a", 1020, DeOutClass::MUST_DELIVER);
    DeOutEntry w1 = mk("w-old", 1002, DeOutClass::LATEST_WINS);
    w1.key = "1002|U1|t"; w1.mode = DeOutKeyMode::REPLACE;
    DeOutEntry b = mk("b", 1020, DeOutClass::MUST_DELIVER);
    DeOutEntry w2 = mk("w-new", 1002, DeOutClass::LATEST_WINS);
    w2.key = "1002|U1|t"; w2.mode = DeOutKeyMode::REPLACE;

    q.push(std::move(a));
    q.push(std::move(w1));
    q.push(std::move(b));
    check(q.push(std::move(w2)) == DeOutPushResult::COALESCED,
          "same key coalesces");
    check(q.coalesced() == 1, "coalesce counted");
    check(q.size() == 3, "no growth on coalesce");
    DeOutEntry e; int64_t s;
    check(q.pop(e, 0, s) && e.data == "a", "position 1");
    check(q.pop(e, 0, s) && e.data == "w-new", "coalesced keeps slot, fresh payload");
    check(q.pop(e, 0, s) && e.data == "b", "position 3");
}

static void test_coalesce_key_resolution ()
{
    const DeOutboundConfig cfg;
    COutMeta meta; meta.mt = 1002; meta.target = "U1";
    std::string key; DeOutKeyMode mode;

    deResolveKeyMode(cfg, DeOutClass::LATEST_WINS, meta, false, key, mode);
    check(key == "1002|U1|t" && mode == DeOutKeyMode::REPLACE,
          "coalesce-listed type keys (mt,target,binary)");

    meta.mt = 1083;      // latest_wins but not in coalesce_message_types
    deResolveKeyMode(cfg, DeOutClass::LATEST_WINS, meta, false, key, mode);
    check(key.empty() && mode == DeOutKeyMode::NONE,
          "non-listed latest_wins never coalesces");

    meta.mt = 1002;
    deResolveKeyMode(cfg, DeOutClass::MUST_DELIVER, meta, false, key, mode);
    check(key.empty(), "coalesce only applies to latest_wins");

    // an explicit producer key always wins over the computed one
    meta.key = "roster"; meta.mode = DeOutKeyMode::REPLACE;
    deResolveKeyMode(cfg, DeOutClass::CRITICAL, meta, false, key, mode);
    check(key == "roster", "producer key preserved");
}

static void test_keep_first_and_replace ()
{
    CDeOutboundQueue q;

    // KEEP_FIRST: the same event copy for the same target waits once
    DeOutEntry ev = mk("e1", 1090, DeOutClass::CRITICAL);
    ev.key = "U2|e1"; ev.mode = DeOutKeyMode::KEEP_FIRST;
    check(q.push(ev) == DeOutPushResult::ACCEPTED, "first copy queues");
    check(q.push(ev) == DeOutPushResult::DEDUPED, "same copy deduped");
    check(q.size() == 1, "one copy waits");
    check(q.deduped() == 1, "dedupe counted");

    DeOutEntry other = ev; other.key = "U3|e1";
    check(q.push(other) == DeOutPushResult::ACCEPTED, "another target queues");

    DeOutEntry e; int64_t s;
    check(q.pop(e, 0, s), "pop first");
    check(q.pop(e, 0, s), "pop second");
    check(q.push(ev) == DeOutPushResult::ACCEPTED, "popped -> queues again");

    // REPLACE: a fresher roster swaps the payload in place
    q.clear();
    DeOutEntry r1 = mk("ros-old", 1092, DeOutClass::CRITICAL);
    r1.key = "roster"; r1.mode = DeOutKeyMode::REPLACE;
    DeOutEntry r2 = mk("ros-new", 1092, DeOutClass::CRITICAL);
    r2.key = "roster"; r2.mode = DeOutKeyMode::REPLACE;
    q.push(r1); q.push(r2);
    check(q.size() == 1, "roster replace keeps one");
    e = popOrDie(q);
    check(e.data == "ros-new", "freshest roster wins");
}

static void test_finalize_drop ()
{
    CDeOutboundQueue q;
    DeOutEntry e = mk("stale", 1090, DeOutClass::CRITICAL);
    e.finalize = [] (std::string&) { return false; };   // TTL expired
    q.push(std::move(e));
    DeOutEntry out = popOrDie(q);
    // the session's doWrite runs finalize right before the write;
    // false drops the entry - verify the mechanism here
    check(out.finalize && !out.finalize(out.data), "finalize false -> drop");
}

static void test_clear_resets ()
{
    CDeOutboundQueue q;
    q.push(mk("abc", 1020, DeOutClass::MUST_DELIVER));
    q.push(mk("c", 1090, DeOutClass::CRITICAL));
    q.clear();
    check(q.size() == 0 && q.bytes() == 0 && q.criticalSize() == 0,
          "clear empties both lanes and bytes");
    check(q.headAge(1000) == 0, "empty head age 0");
}

static void test_disabled_fifo ()
{
    DeOutboundConfig cfg;
    cfg.enabled = false;
    CDeOutboundQueue q(cfg);
    q.push(mk("m", 1020, DeOutClass::MUST_DELIVER));
    q.push(mk("c", 1090, DeOutClass::CRITICAL));   // no priority off
    q.push(mk("w", 1002, DeOutClass::LATEST_WINS));
    DeOutEntry keyed = mk("k", 1092, DeOutClass::CRITICAL);
    keyed.key = "roster"; keyed.mode = DeOutKeyMode::REPLACE;
    q.push(keyed); q.push(keyed);                  // no dedupe off
    check(q.size() == 5, "disabled: unbounded, no dedupe");

    DeOutEntry e; int64_t s;
    const char* order[] = {"m", "c", "w", "k", "k"};
    for (int i = 0; i < 5; ++i)
    {
        check(q.pop(e, 0, s) && e.data == order[i], "disabled keeps FIFO");
    }
}

static void test_sojourn_and_head_age ()
{
    CDeOutboundQueue q;
    q.push(mk("a", 1020, DeOutClass::MUST_DELIVER, 1000));
    q.push(mk("b", 1020, DeOutClass::MUST_DELIVER, 1200));
    check(q.headAge(1600) == 600, "head age = now - oldest enqueued");
    DeOutEntry e; int64_t s;
    check(q.pop(e, 1600, s) && s == 600, "pop reports sojourn");
    check(q.headAge(1600) == 400, "next head ages");
}


// ------------------------------------------------------------- meter

static DeOutboundConfig meterCfg ()
{
    DeOutboundConfig c;
    c.window_ms = 1000;
    return c;
}

static void test_meter_band ()
{
    CDeCongestionMeter m(meterCfg());
    check(m.update(0, 0, 0) == 0, "band: 0 -> level 0");
    m.reset();
    check(m.update(0, 10, 0) == 1, "band: fill 10 -> 1");
    m.reset();
    check(m.update(0, 45, 0) == 2, "band: fill 45 -> 2");
    m.reset();
    check(m.update(0, 90, 0) == 3, "band: fill 90 -> 3");
    m.reset();
    check(m.update(0, 0, 2500) == 2, "band: sojourn 2500 -> 2");
}

static void test_meter_up_down ()
{
    CDeCongestionMeter m(meterCfg());
    check(m.update(0, 90, 0) == 3, "immediate up to raw");
    // raw drops below at the next sample - the 20000 ms level-3 dwell
    // is measured from that first low sample
    check(m.update(10000, 0, 0) == 3, "dwell starts on first low sample");
    check(m.update(29999, 0, 0) == 3, "dwell not reached");
    check(m.update(30000, 0, 0) == 2, "one step down after dwell");
    // down_after_ms[2] = 10000 measured from the step
    check(m.update(39999, 0, 0) == 2, "next dwell pending");
    check(m.update(40000, 0, 0) == 1, "second step down");
    check(m.update(45000, 0, 0) == 0, "level 1 drops after 5000");
}

static void test_meter_burst_no_raise ()
{
    CDeCongestionMeter m(meterCfg());
    // a burst of writes with tiny sojourn inside the window: the min
    // sojourn stays low even if a later sample is higher
    m.noteWrite(100, 50);
    m.noteWrite(200, 400);
    check(m.update(300, 0, 0) == 0, "quick writes keep level 0");
}

static void test_meter_stall_head_age ()
{
    CDeCongestionMeter m(meterCfg());
    m.noteWrite(0, 100);
    // no writes for > window: the head's own age stands in
    check(m.update(3000, 0, 2500) == 2, "stall -> head age drives level");
}

static void test_meter_reset ()
{
    CDeCongestionMeter m(meterCfg());
    m.update(0, 90, 0);
    m.reset();
    check(m.level() == 0, "reset to 0");
    check(m.update(1000, 0, 0) == 0, "stays 0");
}


// ------------------------------------------------------------ classify

static void test_classify ()
{
    const DeOutboundConfig cfg;
    check(deClassify(9005, true, cfg) == DeOutClass::CRITICAL, "system -> critical");
    check(deClassify(1090, false, cfg) == DeOutClass::CRITICAL, "1090 -> critical");
    check(deClassify(1091, false, cfg) == DeOutClass::CRITICAL, "1091 -> critical");
    check(deClassify(1094, false, cfg) == DeOutClass::CRITICAL, "1094 -> critical");
    check(deClassify(1002, false, cfg) == DeOutClass::LATEST_WINS, "gps -> latest_wins");
    check(deClassify(1020, false, cfg) == DeOutClass::MUST_DELIVER, "default must_deliver");

    // D15 (MP-0442): the mission range on one cited table - 1085-1089
    // must_deliver, the fleet-bus types 1090-1094 all critical (1092
    // included: the bus forces critical and a dropped heartbeat reads
    // as a lost peer under congestion)
    const int mt[] = {1085, 1086, 1087, 1088, 1089, 1090, 1091, 1092, 1093, 1094};
    const DeOutClass want[] = {
        DeOutClass::MUST_DELIVER,   // 1085 package upload
        DeOutClass::MUST_DELIVER,   // 1086 supervisor action
        DeOutClass::MUST_DELIVER,   // 1087 supervisor status
        DeOutClass::MUST_DELIVER,   // 1088 supervisor journal
        DeOutClass::MUST_DELIVER,   // 1089 unit capabilities
        DeOutClass::CRITICAL,       // 1090 event
        DeOutClass::CRITICAL,       // 1091 event ack
        DeOutClass::CRITICAL,       // 1092 roster
        DeOutClass::CRITICAL,       // 1093 world
        DeOutClass::CRITICAL,       // 1094 op control
    };
    for (size_t i = 0; i < sizeof(mt) / sizeof(mt[0]); ++i)
    {
        const std::string name = "mt " + std::to_string(mt[i]) + " class";
        check(deClassify(mt[i], false, cfg) == want[i], name.c_str());
    }
}


// ------------------------------------------------------------- config

static void test_config_fallbacks ()
{
    Json_de root;
    check(deParseOutboundConfig(root).enabled, "missing block -> defaults");

    root["outbound_queue"] = {
        {"enabled", false},
        {"max_bytes", 100},
        {"level_fill_pct", {0, 5}},            // wrong length -> default
        {"level_sojourn_ms", {0, 500, 100, 2000}}, // decreasing -> default
        {"down_after_ms", {0, 5000, 10000, 20000}},
        {"latest_wins_message_types", {1, 2, 3}},
        {"coalesce_message_types", "nope"},      // wrong type -> default
    };
    const DeOutboundConfig c = deParseOutboundConfig(root);
    check(!c.enabled, "enabled parsed");
    check(c.max_bytes == 100, "max_bytes parsed");
    check(c.level_fill_pct[1] == 10 && c.level_fill_pct[2] == 40,
          "short level array falls back");
    check(c.level_sojourn_ms[1] == 500 && c.level_sojourn_ms[3] == 5000,
          "decreasing level array falls back");
    check(c.down_after_ms[3] == 20000, "valid array kept");
    check(c.latest_wins_message_types.count(2) == 1 &&
          !c.latest_wins_message_types.count(1002),
          "message-type list replaces default");
    check(c.coalesce_message_types.count(1002) == 1,
          "wrong-typed coalesce falls back");
}


// ------------------------------------------- moved CEvSendQueue cases

static void test_bus_send_semantics ()
{
    // P4A-05 dedupe via KEEP_FIRST keys (was CEvSendQueue::keyOf)
    const Json_de ev = {{"mt", 1090}, {"tg", "U2"},
                        {"ms", {{"id", "e1"}, {"ttl", 60}}}};
    check(evSendKey(ev) == "U2|e1", "sendKey (tg,id)");
    Json_de rost = {{"mt", 1092}, {"tg", ""}, {"ms", {{"u", "U1"}}}};
    check(evSendKey(rost) == "roster", "sendKey roster");
    Json_de ack = {{"mt", 1091}, {"tg", "U2"},
                   {"ms", {{"run", "r1"}, {"ids", {"e1"}}}}};
    check(evSendKey(ack) == "U2|ack|r1", "sendKey ack batch");

    CDeOutboundQueue q;
    auto pushWire = [&q] (const Json_de& w)
    {
        DeOutEntry e;
        e.data = w.dump();
        e.mt = w.value("mt", 0);
        e.cls = DeOutClass::CRITICAL;             // the bus forces critical
        e.key = evSendKey(w);
        e.mode = e.mt == 1092 ? DeOutKeyMode::REPLACE
                              : DeOutKeyMode::KEEP_FIRST;
        return q.push(std::move(e));
    };
    pushWire(ev);
    check(pushWire(ev) == DeOutPushResult::DEDUPED, "same event copy deduped");
    Json_de other = ev; other["tg"] = "U3";
    check(pushWire(other) == DeOutPushResult::ACCEPTED, "other target queues");
    check(pushWire(rost) == DeOutPushResult::ACCEPTED, "roster queues");
    check(pushWire(rost) == DeOutPushResult::COALESCED, "roster replaces");
    check(q.size() == 3, "queue: 2 events + 1 roster");

    // critical lane keeps FIFO - the "acks first" lane is gone; order
    // is arrival order within the critical class
    Json_de a2 = ack; a2["ms"]["run"] = "r2";
    pushWire(a2);
    DeOutEntry e; int64_t s;
    check(q.pop(e, 0, s) && e.mt == 1090, "critical FIFO: event first");
    check(q.pop(e, 0, s) && e.mt == 1090, "second event");
    check(q.pop(e, 0, s) && e.mt == 1092, "roster");
    check(q.pop(e, 0, s) && e.mt == 1091, "ack");
}


// -------------------------------- deferred build (the bus's finalize)

static void test_deferred_build_ttl ()
{
    // the wire shape the manager hands the session: data = size
    // estimate at push, finalize stamps age + rebuilds just before
    // the write; false drops an event that expired while queued
    const Json_de wire = {{"mt", 1090}, {"tg", "U2"},
                          {"ms", {{"id", "e1"}, {"age", 0}, {"ttl", 10}}},
                          {"_cm", 1000}};
    int64_t now_ms = 4500;
    auto fin = [wire, &now_ms] (std::string& data)
    {
        Json_de w = wire;
        if (!evStampAge(w, now_ms)) return false;
        data = w.dump();
        return true;
    };

    DeOutEntry e;
    e.data = wire.dump();          // estimate
    e.cls = DeOutClass::CRITICAL;
    e.mt = 1090;
    e.finalize = fin;

    CDeOutboundQueue q;
    q.push(std::move(e));

    DeOutEntry out; int64_t soj;
    check(q.pop(out, 4500, soj), "queued");
    check(out.finalize(out.data), "finalize inside TTL");
    const Json_de sent = Json_de::parse(out.data);
    check(sent["ms"]["age"].get<int64_t>() == 3500,
          "age includes session-queue time");
    check(!sent.contains(EV_WIRE_CREATED_KEY), "_cm stripped");

    // expired while queued -> dropped at finalize
    now_ms = 11000;
    check(!fin(out.data), "past-TTL event never leaves");
}

static void test_sojourn_reported ()
{
    CDeOutboundQueue q;
    DeOutEntry e = mk("x", 1020, DeOutClass::MUST_DELIVER, 500);
    q.push(std::move(e));
    DeOutEntry out; int64_t soj = -1;
    q.pop(out, 900, soj);
    check(soj == 400, "sojourn = pop - enqueued");
}


int main ()
{
    std::printf("=== TASK-07 outbound queue + congestion meter ===\n");

    test_class_order();
    test_eviction_byte_cap();
    test_eviction_count_cap();
    test_critical_self_eviction();
    test_oversized_entry();
    test_coalesce_position();
    test_coalesce_key_resolution();
    test_keep_first_and_replace();
    test_finalize_drop();
    test_clear_resets();
    test_disabled_fifo();
    test_sojourn_and_head_age();
    test_sojourn_reported();
    test_meter_band();
    test_meter_up_down();
    test_meter_burst_no_raise();
    test_meter_stall_head_age();
    test_meter_reset();
    test_classify();
    test_config_fallbacks();
    test_bus_send_semantics();
    test_deferred_build_ttl();

    std::printf("%d checks, %d failures\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}
