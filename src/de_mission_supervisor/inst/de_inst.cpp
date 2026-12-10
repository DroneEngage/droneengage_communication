/**
 * @file de_inst.cpp
 * @brief P4B-04 — see de_inst.hpp. Mirrors the TS twin
 *  src/js/core/mission/instantiate.ts line-for-line; both are pinned by
 *  __fixtures__/inst_vectors.json.
 */

#include <cmath>
#include <cstdint>

#include "de_inst.hpp"
#include "../sv_package_io.hpp"
#include "../sv_sep.hpp"
#include "../geo/geo_core.hpp"
#include "../geo/geo_generators.hpp"

using namespace de::mission_supervisor;


namespace
{

/// JSON.stringify-style number text: integral doubles print without a
/// fraction (JS "5" not C++ "5.0"), -0 prints "0"; anything else uses
/// nlohmann's shortest-round-trip writer (the same digits JS emits for
/// the value ranges mission items carry)
std::string canonNumber (const Json_de& v)
{
    if (v.is_number_integer())  return std::to_string(v.get<int64_t>());
    if (v.is_number_unsigned()) return std::to_string(v.get<uint64_t>());
    const double d = v.get<double>();
    if (d == 0.0) return "0";                       // covers -0 (JS)
    const double t = std::trunc(d);
    if (t == d && std::fabs(d) < 9007199254740992.0)  // < 2^53
        return std::to_string((int64_t) t);
    return v.dump();
}

std::string canonString (const Json_de& v)
{
    // nlohmann's dumper escapes the same set JSON.stringify does
    // (quotes, backslash, the C0 controls) and leaves non-ASCII raw
    return v.dump();
}

}


std::string de::mission_supervisor::inst::svCanonicalJson (const Json_de& v) noexcept
{
    try
    {
        if (v.is_null())    return "null";
        if (v.is_boolean()) return v.get<bool>() ? "true" : "false";
        if (v.is_number())  return canonNumber(v);
        if (v.is_string())  return canonString(v);
        if (v.is_array())
        {
            std::string out = "[";
            bool first = true;
            for (const Json_de& e : v)
            {
                if (!first) out += ",";
                first = false;
                out += svCanonicalJson(e);
            }
            out += "]";
            return out;
        }
        if (v.is_object())
        {
            // nlohmann objects are std::map-ordered (UTF-8 byte order,
            // the same order JS's UTF-16 code-unit sort produces for
            // the ASCII keys packages use)
            std::string out = "{";
            bool first = true;
            for (auto it = v.begin(); it != v.end(); ++it)
            {
                if (!first) out += ",";
                first = false;
                out += canonString(Json_de(it.key()));
                out += ":";
                out += svCanonicalJson(it.value());
            }
            out += "}";
            return out;
        }
        return "null";
    }
    catch (...)
    {
        return "null";
    }
}


de::expr::ExprResult de::mission_supervisor::inst::svInstEvalTemplateExpr (
        const std::string& src, const Json_de& ctx) noexcept
{
    // "${…}" fields evaluate their inner text; a bare string is parsed
    // as-is (validator belt) - same as fn_evalTemplateExpr
    const bool wrapped = src.size() >= 3 &&
                         src[0] == '$' && src[1] == '{' &&
                         src.back() == '}';
    const std::string inner = wrapped ? src.substr(2, src.size() - 3) : src;
    const expr::ExprParseResult parsed = expr::parse(inner);
    if (!parsed.ok)
    {
        expr::ExprResult r;
        r.ok = false;
        r.error = parsed.error;
        r.path = parsed.path;
        return r;
    }
    return expr::eval(parsed.ast, ctx);
}


std::string de::mission_supervisor::inst::svInstExprErr (const expr::ExprResult& r)
{
    return "EXPR_ERR " + r.error + " " + r.path;
}


std::string de::mission_supervisor::inst::svInstEventTid (const Json_de& event)
{
    if (!event.is_object()) return "";
    if (event.contains("p") && event["p"].is_object() &&
        event["p"].contains("tid") && event["p"]["tid"].is_string())
        return event["p"]["tid"].get<std::string>();
    if (event.contains("tgt") && event["tgt"].is_string())
        return event["tgt"].get<std::string>();
    return "";
}


std::string de::mission_supervisor::inst::svInstOnceKey (const SvTrigger& trig,
                                                         const std::string& mission,
                                                         const Json_de& ctx)
{
    if (trig.type != SvTriggerType::EVENT ||
        trig.once_per == SvOncePer::NONE) return "";
    switch (trig.once_per)
    {
        case SvOncePer::TARGET:
        {
            std::string tid;
            if (ctx.contains("target") && ctx["target"].is_object() &&
                ctx["target"].contains("tid") && ctx["target"]["tid"].is_string())
                tid = ctx["target"]["tid"].get<std::string>();
            else if (ctx.contains("event") && ctx["event"].is_object())
                tid = svInstEventTid(ctx["event"]);
            return mission + "|target|" + tid;
        }
        case SvOncePer::EVENT:
        {
            std::string eid;
            if (ctx.contains("event") && ctx["event"].is_object() &&
                ctx["event"].contains("id") && ctx["event"]["id"].is_string())
                eid = ctx["event"]["id"].get<std::string>();
            return mission + "|event|" + eid;
        }
        default:
            return mission + "|run";
    }
}


de::mission_supervisor::inst::SvTrigGateResult
de::mission_supervisor::inst::svTriggerGate (const SvTrigger& trig,
        const std::string& mission, const Json_de& ctx,
        const std::set<std::string>& used_once) noexcept
{
    SvTrigGateResult r;
    if (trig.type == SvTriggerType::EVENT && !trig.when.empty())
    {
        const expr::ExprResult w = svInstEvalTemplateExpr(trig.when, ctx);
        if (!w.ok)
        {
            r.gate = SvTrigGate::WHEN_ERROR;
            r.error = svInstExprErr(w);
            return r;
        }
        if (!(w.value.is_boolean() && w.value.get<bool>()))
        {
            r.gate = SvTrigGate::WHEN_FALSE;
            return r;
        }
    }
    r.once_key = svInstOnceKey(trig, mission, ctx);
    if (!r.once_key.empty() && used_once.count(r.once_key) != 0)
        r.gate = SvTrigGate::ONCE_USED;
    return r;
}


SvFcItem de::mission_supervisor::inst::svInstGenToFc (const Json_de& gen_item,
                                                      const Json_de& ctx) noexcept
{
    double lat = 0, lng = 0;
    try
    {
        if (gen_item.contains("pos") && gen_item["pos"].is_array() &&
            gen_item["pos"].size() >= 2)
        {
            lat = gen_item["pos"][0].get<double>();
            lng = gen_item["pos"][1].get<double>();
        }
        else
        {
            // 'here' (or a missing pos): the vehicle's position at
            // instantiation - lat/lng 0 = "current position" when
            // self.pos is unknown (the compiled end block's encoding)
            if (ctx.contains("self") && ctx["self"].is_object() &&
                ctx["self"].contains("pos") && ctx["self"]["pos"].is_array() &&
                ctx["self"]["pos"].size() >= 2 &&
                ctx["self"]["pos"][0].is_number() &&
                ctx["self"]["pos"][1].is_number())
            {
                const double la = ctx["self"]["pos"][0].get<double>();
                const double ln = ctx["self"]["pos"][1].get<double>();
                if (std::isfinite(la) && std::isfinite(ln))
                {
                    lat = la;
                    lng = ln;
                }
            }
        }
        const double alt = gen_item.value("alt", 0.0);
        const Json_de p = (gen_item.contains("p") && gen_item["p"].is_object())
                        ? gen_item["p"] : Json_de::object();
        const std::string k = gen_item.value("k", "");

        SvFcItem it;
        it.frame = INST_MAV_FRAME_GLOBAL_RELATIVE_ALT;
        for (int i = 0; i < 7; ++i) it.params[i] = 0;
        if (k == "takeoff")
        {
            it.command = INST_MAV_CMD_NAV_TAKEOFF;
            it.params[4] = lat; it.params[5] = lng; it.params[6] = alt;
        }
        else if (k == "loiter_turns")
        {
            it.command = INST_MAV_CMD_NAV_LOITER_TURNS;
            it.params[0] = p.value("turns", 0.0);
            it.params[2] = p.value("radius", 0.0);
            it.params[4] = lat; it.params[5] = lng; it.params[6] = alt;
        }
        else if (k == "loiter_time")
        {
            it.command = INST_MAV_CMD_NAV_LOITER_TIME;
            it.params[0] = p.value("time", 0.0);
            it.params[2] = p.value("radius", 0.0);
            it.params[4] = lat; it.params[5] = lng; it.params[6] = alt;
        }
        else if (k == "land")
        {
            it.command = INST_MAV_CMD_NAV_LAND;
            it.params[4] = lat; it.params[5] = lng;   // alt is 0
        }
        else    // 'wp' (and anything unknown - the generator contract
                // guarantees the kind upstream)
        {
            it.command = INST_MAV_CMD_NAV_WAYPOINT;
            it.params[1] = p.value("accept", INST_DEFAULT_ACCEPT_M);
            it.params[4] = lat; it.params[5] = lng; it.params[6] = alt;
        }
        return it;
    }
    catch (...)
    {
        SvFcItem it;
        it.command = INST_MAV_CMD_NAV_WAYPOINT;
        it.frame = INST_MAV_FRAME_GLOBAL_RELATIVE_ALT;
        it.params[1] = INST_DEFAULT_ACCEPT_M;
        return it;
    }
}


std::string de::mission_supervisor::inst::svInstGenKind (const std::string& gen_item_kind)
{
    if (gen_item_kind == "takeoff")                          return "gen.takeoff";
    if (gen_item_kind == "wp")                               return "gen.wp";
    if (gen_item_kind == "loiter_turns" ||
        gen_item_kind == "loiter_time")                      return "gen.loiter";
    return "gen.land";
}


bool de::mission_supervisor::inst::svInstIsActionAnchor (const std::string& gen_item_kind)
{
    return gen_item_kind == "wp" || gen_item_kind == "loiter_turns" ||
           gen_item_kind == "loiter_time";
}


de::mission_supervisor::inst::SvInstResult
de::mission_supervisor::inst::svInstantiate (const std::string& mission,
        const SvTemplate& tmpl, const Json_de& ctx,
        const std::set<std::string>& used_once) noexcept
{
    SvInstResult r;

    // P4B-06: a takeover adopts an allocation that already passed its
    // trigger gates on the original owner - its synthetic event carries
    // no target, and the once_per key is (rightly) spent - so when/once
    // do not apply; precheck/approval/gen still do
    const bool adopt = ctx.contains("event") && ctx["event"].is_object() &&
                       ctx["event"].value("type", "") == "takeover";

    // 1. when - false or an expression error drops the candidate
    const SvTrigger& trig = tmpl.trigger;
    if (!adopt && trig.type == SvTriggerType::EVENT && !trig.when.empty())
    {
        const expr::ExprResult w = svInstEvalTemplateExpr(trig.when, ctx);
        if (!w.ok)
        {
            r.skip = "when_error";
            r.error = svInstExprErr(w);
            return r;
        }
        if (!(w.value.is_boolean() && w.value.get<bool>()))
        {
            r.skip = "when";
            return r;
        }
    }

    // 2. once_per - the key is consumed by a successful instantiation
    const std::string once_key = adopt ? std::string()
                                       : svInstOnceKey(trig, mission, ctx);
    if (!once_key.empty() && used_once.count(once_key) != 0)
    {
        r.skip = "once";
        r.once_key = once_key;
        return r;
    }
    r.once_key = once_key;

    // 3. precheck - every expression must evaluate to true
    for (int i = 0; i < (int) tmpl.precheck.size(); ++i)
    {
        const expr::ExprResult pr = svInstEvalTemplateExpr(tmpl.precheck[i], ctx);
        if (!pr.ok)
        {
            r.skip = "precheck";
            r.index = i;
            r.error = svInstExprErr(pr);
            return r;
        }
        if (!(pr.value.is_boolean() && pr.value.get<bool>()))
        {
            r.skip = "precheck";
            r.index = i;
            return r;
        }
    }

    // 4. approval - anything but "auto" hands over to P4B-09 (skip here)
    if (!(tmpl.approval.is_string() && tmpl.approval.get<std::string>() == "auto"))
    {
        r.skip = "approval";
        return r;
    }

    // 5. gen - evaluate ${…} params, then run the generator
    Json_de params = Json_de::object();
    if (tmpl.gen_params.is_object())
        for (auto it = tmpl.gen_params.begin(); it != tmpl.gen_params.end(); ++it)
        {
            const Json_de& v = it.value();
            if (v.is_string() && expr::isExpr(v))
            {
                const expr::ExprResult ev =
                    svInstEvalTemplateExpr(v.get<std::string>(), ctx);
                if (!ev.ok)
                {
                    r.error = svInstExprErr(ev);
                    return r;
                }
                params[it.key()] = ev.value;
            }
            else
                params[it.key()] = v;
        }
    // P4B-06: a takeover activation carries the orphan's done lanes in
    // ctx.alloc.skip_lanes - the generator drops exactly those lanes
    // (geometric ids are stable across the skip, so the remaining lanes
    // keep their lane<k> tags)
    if (ctx.contains("alloc") && ctx["alloc"].is_object() &&
        ctx["alloc"].contains("skip_lanes") &&
        ctx["alloc"]["skip_lanes"].is_array())
        params["skip_lanes"] = ctx["alloc"]["skip_lanes"];
    Json_de gen_items;
    try
    {
        const geo::GeoGenResult res = geo::geoGenerate(tmpl.gen_type, params);
        if (!res.ok)
        {
            r.error = "GEN_ERR " + res.error;
            return r;
        }
        gen_items = res.result.contains("items") ? res.result["items"]
                                                 : Json_de::array();
        if (res.result.contains("warnings") && res.result["warnings"].is_array())
            for (const Json_de& w : res.result["warnings"])
                if (w.is_string()) r.warnings.push_back(w.get<std::string>());
    }
    catch (const std::exception& e)
    {
        r.error = std::string("GEN_ERR ") + e.what();
        return r;
    }
    catch (...)
    {
        r.error = "GEN_ERR generator threw";
        return r;
    }
    if (!gen_items.is_array()) gen_items = Json_de::array();

    // 5b. P4B-07 — climb-first transit: an allocated template (or any
    //     carrying "transit": true) climbs in place to its layer before
    //     flying out. The prepended pair is the 'transit' generator's
    //     output verbatim: wp('here', alt) then wp(first point, alt).
    //     alt = the allocation's layer_alt, else the first item's own alt.
    if (tmpl.transit && !gen_items.empty())
    {
        double transit_alt = gen_items[0].value("alt", 0.0);
        if (ctx.contains("alloc") && ctx["alloc"].is_object() &&
            ctx["alloc"].contains("layer_alt") &&
            ctx["alloc"]["layer_alt"].is_number() &&
            std::isfinite(ctx["alloc"]["layer_alt"].get<double>()))
            transit_alt = ctx["alloc"]["layer_alt"].get<double>();
        transit_alt = geo::geoRoundM(transit_alt);

        Json_de merged = Json_de::array();
        merged.push_back({{"k", "wp"}, {"pos", "here"},
                          {"alt", transit_alt}, {"tag", "climb_first"}});
        merged.push_back({{"k", "wp"},
                          {"pos", gen_items[0].value("pos", Json_de())},
                          {"alt", transit_alt}, {"tag", "dest"}});
        for (const Json_de& gi : gen_items) merged.push_back(gi);
        gen_items = std::move(merged);

        // an alive peer inside min_hsep horizontally at climb time is
        // journaled SEP_NEAR_AT_CLIMB by the caller - the climb still
        // runs, the layers differ
        const Json_de op_params =
            (ctx.contains("op") && ctx["op"].is_object() &&
             ctx["op"].contains("params") && ctx["op"]["params"].is_object())
          ? ctx["op"]["params"] : Json_de::object();
        Json_de self_pos, self_party;
        if (ctx.contains("self") && ctx["self"].is_object())
        {
            self_pos = ctx["self"].value("pos", Json_de());
            self_party = ctx["self"].value("party", Json_de());
        }
        const Json_de near = sep::svSepNearHorizontal(self_pos,
            self_party.is_string() ? self_party.get<std::string>() : "",
            ctx.value("peers", Json_de()),
            op_params.value("min_hsep_m", Json_de()));
        for (const Json_de& n : near)
            r.near_at_climb.push_back(n.value("party", ""));
    }

    // 5c. P4B-09 — controlled launch: a role with start:'ground' and
    //     auto_launch gets a takeoff item at the front of the segment
    //     (before the climb-first transit pair). Its altitude is the
    //     allocation's layer_alt, else the role's resolved reserved-layer
    //     altitude (self.layer_alt, or self.alt_layer indexed through
    //     op.alt_layers), else the first item's own alt.
    if (!gen_items.empty() && ctx.contains("self") &&
        ctx["self"].is_object())
    {
        const Json_de& self = ctx["self"];
        const bool ground_launch =
            self.value("start", std::string()) == "ground" &&
            self.value("auto_launch", false);
        if (ground_launch)
        {
            double tk_alt;
            bool have_tk = false;
            if (ctx.contains("alloc") && ctx["alloc"].is_object() &&
                ctx["alloc"].contains("layer_alt") &&
                ctx["alloc"]["layer_alt"].is_number() &&
                std::isfinite(ctx["alloc"]["layer_alt"].get<double>()))
            {
                tk_alt = ctx["alloc"]["layer_alt"].get<double>();
                have_tk = true;
            }
            else if (self.contains("layer_alt") &&
                     self["layer_alt"].is_number() &&
                     std::isfinite(self["layer_alt"].get<double>()))
            {
                tk_alt = self["layer_alt"].get<double>();
                have_tk = true;
            }
            else
            {
                const Json_de layers =
                    (ctx.contains("op") && ctx["op"].is_object() &&
                     ctx["op"].contains("alt_layers") &&
                     ctx["op"]["alt_layers"].is_object())
                        ? ctx["op"]["alt_layers"] : Json_de(nullptr);
                if (layers.is_object() &&
                    layers.contains("base") && layers["base"].is_number() &&
                    layers.contains("step") && layers["step"].is_number() &&
                    self.contains("alt_layer") &&
                    self["alt_layer"].is_number() &&
                    self["alt_layer"].get<double>() >= 0)
                {
                    tk_alt = layers["base"].get<double>() +
                             self["alt_layer"].get<double>() *
                                 layers["step"].get<double>();
                    have_tk = true;
                }
            }
            if (!have_tk) tk_alt = gen_items[0].value("alt", 0.0);

            Json_de merged = Json_de::array();
            merged.push_back({{"k", "takeoff"}, {"pos", "here"},
                              {"alt", geo::geoRoundM(tk_alt)},
                              {"tag", "takeoff"}});
            for (const Json_de& gi : gen_items) merged.push_back(gi);
            gen_items = std::move(merged);
        }
    }

    // 6. map to FC items + the compiled end block
    SvDynamicSegment& seg = r.segment;
    for (const Json_de& gi : gen_items)
        seg.items.push_back(svInstGenToFc(gi, ctx));
    for (const SvFcItem& post : tmpl.post_items) seg.items.push_back(post);

    // 7. manifest rows: 'gen:<tag>' seq rows, each_point actions on every
    //    wp/loiter, then post_rows shifted behind the generated items
    const int gen_count = (int) gen_items.size();
    for (int i = 0; i < gen_count; ++i)
    {
        const Json_de& gi = gen_items[i];
        const int seq = i + 1;
        const std::string step = "gen:" + gi.value("tag", std::string());
        const std::string gk = gi.value("k", std::string());

        SvRow row;
        row.seq = seq;
        row.mission = mission;
        row.step = step;
        row.kind = svInstGenKind(gk);
        row.extra = {{"seq", seq}, {"mission", mission},
                     {"step", step}, {"kind", row.kind}};
        seg.rows.push_back(row);

        if (!svInstIsActionAnchor(gk)) continue;
        for (const SvTemplateAction& a : tmpl.each_actions)
        {
            Json_de row_json = {{"at_seq", seq}, {"on", a.on},
                                {"mission", mission}, {"step", step},
                                {"kind", "action"}, {"do", a.action}};
            if (a.with.is_object() && !a.with.empty())
            {
                Json_de w = Json_de::object();
                for (auto wit = a.with.begin(); wit != a.with.end(); ++wit)
                {
                    const Json_de& wv = wit.value();
                    if (wv.is_string() && expr::isExpr(wv))
                    {
                        const expr::ExprResult ev =
                            svInstEvalTemplateExpr(wv.get<std::string>(), ctx);
                        if (!ev.ok)
                        {
                            r.error = svInstExprErr(ev);
                            return r;
                        }
                        w[wit.key()] = ev.value;
                    }
                    else
                        w[wit.key()] = wv;
                }
                row_json["with"] = w;
            }
            if (!a.approval.is_null()) row_json["approval"] = a.approval;
            // MP-0519: prechecks stay expressions here. They are the
            // supervisor's dispatch-time guard, not instantiation-time
            // parameters, so this copy is deliberately verbatim.
            if (!a.precheck.empty()) row_json["precheck"] = a.precheck;

            SvRow arow;
            arow.at_seq = seq;
            arow.anchor_on = a.on;
            arow.mission = mission;
            arow.step = step;
            arow.kind = "action";
            arow.extra = row_json;
            seg.rows.push_back(arow);
        }
    }
    for (const SvRow& post : tmpl.post_rows)
    {
        // TS twin: {...post, seq: genItems.length + (post.seq ?? 0)} -
        // every post row lands behind the generated items
        SvRow row = post;
        row.seq = gen_count + (row.seq >= 1 ? row.seq : 0);
        row.extra = post.extra;                 // keep the verbatim extras
        if (row.extra.is_object() && row.extra.contains("seq"))
            row.extra["seq"] = row.seq;
        seg.rows.push_back(row);
    }

    // 8. the dynamic segment: hash = sha256 over canonical items JSON;
    //    instance_key = "<mission>|<envelope id|0>"
    seg.mission = mission;
    std::string eid;
    if (ctx.contains("event") && ctx["event"].is_object() &&
        ctx["event"].contains("id") && ctx["event"]["id"].is_string())
        eid = ctx["event"]["id"].get<std::string>();
    if (eid.empty()) eid = "0";
    seg.instance_key = mission + "|" + eid;
    {
        Json_de items_json = Json_de::array();
        for (const SvFcItem& it : seg.items) items_json.push_back(svFcItemToJson(it));
        seg.hash = svSha256Hex(svCanonicalJson(items_json));
    }
    r.ok = true;
    return r;
}


void de::mission_supervisor::inst::svInjectDynamicSegment (
        SvPackage& pkg, SvDynamicSegment& seg)
{
    const int base = (int) pkg.fc_items.size() + 1;
    seg.seg_start = base;

    for (const SvFcItem& it : seg.items) pkg.fc_items.push_back(it);
    for (SvRow row : seg.rows)
    {
        // rebase the segment-relative seqs into package space
        if (row.seq >= 1)
        {
            row.seq += base - 1;
            if (row.extra.is_object() && row.extra.contains("seq"))
                row.extra["seq"] = row.seq;
        }
        if (row.at_seq >= 1)
        {
            row.at_seq += base - 1;
            if (row.extra.is_object() && row.extra.contains("at_seq"))
                row.extra["at_seq"] = row.at_seq;
        }
        // the package row runs under the instance key (the active
        // mission's id) - row.extra keeps the template id verbatim, the
        // same text the segment serializes/persists
        row.mission = seg.instance_key;
        pkg.rows.push_back(std::move(row));
    }

    // a synthetic mission covers the appended range; its map key is the
    // instance key so a template can have several live instances (a
    // stacked one resumes at its own seqs while a newer one runs)
    SvMission m;
    m.id = seg.instance_key;
    if (pkg.templates.count(seg.mission))
    {
        const SvTemplate& t = pkg.templates[seg.mission];
        m.trigger = t.trigger;
        m.priority = t.priority;
        m.end_state = t.end_state;
        m.backstop_timeout = t.backstop_timeout;
        m.backstop_then = t.backstop_then;
    }
    m.seg_start = base;
    m.seg_end = base + (int) seg.items.size() - 1;
    m.is_dynamic = true;
    m.dynamic_instance_key = seg.instance_key;
    m.dynamic_hash = seg.hash;
    pkg.missions[seg.instance_key] = m;
    pkg.buildIndexes();
}


Json_de de::mission_supervisor::inst::svFcItemToJson (const SvFcItem& item)
{
    return {{"c", item.command}, {"ft", item.frame},
            {"mv", Json_de::array({item.params[0], item.params[1],
                                   item.params[2], item.params[3],
                                   item.params[4], item.params[5],
                                   item.params[6]})}};
}


SvFcItem de::mission_supervisor::inst::svFcItemFromJson (const Json_de& j)
{
    SvFcItem it;
    if (!j.is_object()) return it;
    it.command = j.value("c", 0);
    it.frame   = j.value("ft", 0);
    if (j.contains("mv") && j["mv"].is_array())
        for (int i = 0; i < 7 && i < (int) j["mv"].size(); ++i)
            if (j["mv"][i].is_number()) it.params[i] = j["mv"][i].get<double>();
    return it;
}


Json_de de::mission_supervisor::inst::svDynamicSegmentToJson (
        const SvDynamicSegment& seg)
{
    Json_de items = Json_de::array();
    for (const SvFcItem& it : seg.items) items.push_back(svFcItemToJson(it));
    // rows serialize as their manifest-row JSON (extra is the full row
    // object by construction); seqs stay segment-relative in the file
    Json_de rows = Json_de::array();
    for (const SvRow& row : seg.rows)
        if (row.extra.is_object()) rows.push_back(row.extra);
    return {{"mis", seg.mission}, {"ikey", seg.instance_key},
            {"base", seg.seg_start}, {"hash", seg.hash},
            {"ev", seg.trigger_event.is_null() ? Json_de::object()
                                               : seg.trigger_event},
            {"items", items}, {"rows", rows}};
}


bool de::mission_supervisor::inst::svDynamicSegmentFromJson (
        const Json_de& j, SvDynamicSegment& out)
{
    if (!j.is_object()) return false;
    out.mission = j.value("mis", "");
    if (out.mission.empty()) return false;
    out.instance_key = j.value("ikey", "");
    out.seg_start = j.contains("base") && j["base"].is_number()
                  ? j["base"].get<int>() : -1;
    out.hash = j.value("hash", "");
    out.trigger_event = j.contains("ev") && j["ev"].is_object()
                      ? j["ev"] : Json_de::object();
    if (!j.contains("items") || !j["items"].is_array()) return false;
    for (const Json_de& it : j["items"])
        out.items.push_back(svFcItemFromJson(it));
    if (j.contains("rows") && j["rows"].is_array())
        for (const Json_de& rj : j["rows"])
        {
            if (!rj.is_object()) continue;
            SvRow row;
            const bool has_seq   = rj.contains("seq")   && rj["seq"].is_number();
            const bool has_atseq = rj.contains("at_seq") && rj["at_seq"].is_number();
            if (has_seq)   row.seq = rj["seq"].get<int>();
            if (has_atseq)
            {
                row.at_seq = rj["at_seq"].get<int>();
                row.anchor_on = rj.value("on", "");
            }
            row.mission = rj.value("mission", "");
            row.step    = rj.value("step", "");
            row.kind    = rj.value("kind", "");
            row.extra   = rj;
            out.rows.push_back(std::move(row));
        }
    return !out.items.empty();
}
