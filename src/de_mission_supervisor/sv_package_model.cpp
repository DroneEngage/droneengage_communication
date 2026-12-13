/**
 * @file sv_package_model.cpp
 * @brief Json_de -> SvPackage loader (de.package/2). Pure - no IO.
 *
 * Throws std::invalid_argument with a path-like message on a bad shape;
 * P2-03 turns that into an error report to the GCS.
 */

#include <stdexcept>
#include <algorithm>

#include "sv_types.hpp"
#include "sv_package_model.hpp"

using namespace de::mission_supervisor;


namespace
{

void fail (const std::string& path, const std::string& what)
{
    throw std::invalid_argument(path + ": " + what);
}

std::string reqString (const Json_de& j, const char* path, const char* key)
{
    if (!j.contains(key) || !j[key].is_string())
        fail(path, std::string("missing string '") + key + "'");
    return j[key].get<std::string>();
}

int reqInt (const Json_de& j, const char* path, const char* key)
{
    if (!j.contains(key) || !j[key].is_number_integer())
        fail(path, std::string("missing integer '") + key + "'");
    return j[key].get<int>();
}

int optInt (const Json_de& j, const char* key, const int dflt)
{
    if (!j.contains(key) || !j[key].is_number_integer()) return dflt;
    return j[key].get<int>();
}

double optNumber (const Json_de& j, const char* key, const double dflt)
{
    if (!j.contains(key) || !j[key].is_number()) return dflt;
    return j[key].get<double>();
}

std::string optString (const Json_de& j, const char* key, const std::string& dflt)
{
    if (!j.contains(key) || !j[key].is_string()) return dflt;
    return j[key].get<std::string>();
}

// MP-0500: the optional on_busy field - absent is 'queue'; an unknown
// value fails the parse with the mission/template path
SvOnBusy optOnBusy (const Json_de& j, const std::string& path)
{
    if (!j.contains("on_busy")) return SvOnBusy::QUEUE;
    if (!j["on_busy"].is_string())
        fail(path, "'on_busy' must be a string");
    const std::string v = j["on_busy"].get<std::string>();
    if (v == "queue")    return SvOnBusy::QUEUE;
    if (v == "drop")     return SvOnBusy::DROP;
    if (v == "replace")  return SvOnBusy::REPLACE;
    fail(path, "unknown on_busy '" + v + "'");
    return SvOnBusy::QUEUE;
}

} // namespace


SvPackage::SvPackage (const SvPackage& o)
    : hash(o.hash), operation_name(o.operation_name), role(o.role), vehicle_type(o.vehicle_type),
      operation_hash(o.operation_hash), has_fleet(o.has_fleet), fleet(o.fleet),
      phases(o.phases), op_end(o.op_end),
      required_caps(o.required_caps), fc_items(o.fc_items),
      missions(o.missions), rows(o.rows), events(o.events),
      handlers(o.handlers), fences(o.fences),
      templates(o.templates), area(o.area), alt_layers(o.alt_layers),
      confirm(o.confirm), params(o.params), role_start(o.role_start),
      auto_launch(o.auto_launch), launch(o.launch),
      role_layer(o.role_layer),
      reserved_layers(o.reserved_layers)
{
    buildIndexes();
}

SvPackage& SvPackage::operator= (const SvPackage& o)
{
    if (this == &o) return *this;
    hash = o.hash; operation_name = o.operation_name; role = o.role; vehicle_type = o.vehicle_type;
    operation_hash = o.operation_hash; has_fleet = o.has_fleet; fleet = o.fleet;
    phases = o.phases; op_end = o.op_end;
    required_caps = o.required_caps; fc_items = o.fc_items;
    missions = o.missions; rows = o.rows; events = o.events;
    handlers = o.handlers; fences = o.fences;
    templates = o.templates; area = o.area; alt_layers = o.alt_layers;
    confirm = o.confirm; params = o.params; role_start = o.role_start;
    auto_launch = o.auto_launch; launch = o.launch;
    role_layer = o.role_layer;
    reserved_layers = o.reserved_layers;
    buildIndexes();
    return *this;
}

void SvPackage::buildIndexes()
{
    m_row_by_seq.clear();
    m_anchored_start.clear();
    m_anchored_reached.clear();
    m_segments.clear();

    for (int i = 0; i < (int) rows.size(); ++i)
    {
        const SvRow& r = rows[i];
        if (r.seq >= 1)
            m_row_by_seq[r.seq].push_back(i);
        else if (r.at_seq >= 1)
        {
            if (r.anchor_on == "reached")
                m_anchored_reached[r.at_seq].push_back(i);
            else
                m_anchored_start[r.at_seq].push_back(i);
        }
    }

    // keep segment order stable: missions is a std::map (sorted by id),
    // segments never overlap, so order is irrelevant for lookup anyway
    for (auto& kv : missions)
        if (kv.second.hasSegment())
            m_segments.push_back(&kv.second);
}

const SvRow* SvPackage::rowBySeq (const int seq) const
{
    const auto it = m_row_by_seq.find(seq);
    if (it == m_row_by_seq.end() || it->second.empty()) return nullptr;
    return &rows[it->second.front()];
}

std::vector<int> SvPackage::rowsAnchoredAt (const int seq, const std::string& on) const
{
    const auto& m = (on == "reached") ? m_anchored_reached : m_anchored_start;
    const auto it = m.find(seq);
    if (it == m.end()) return {};
    return it->second;
}

const SvMission* SvPackage::missionOfSeq (const int seq) const
{
    for (const SvMission* m : m_segments)
        if (seq >= m->seg_start && seq <= m->seg_end) return m;
    return nullptr;
}

const SvRow* SvPackage::rowAt (const int index) const
{
    if (index < 0 || index >= (int) rows.size()) return nullptr;
    return &rows[index];
}


// ------------------------------------------------------------------ SU-02

bool SvPackage::hasSensorMissions () const
{
    for (const auto& kv : missions)
        if (kv.second.is_sensor) return true;
    return false;
}

bool SvPackage::hasFlightMissions () const
{
    for (const auto& kv : missions)
        if (!kv.second.is_sensor) return true;
    // P4B-04: a template generates flight segments at trigger time - a
    // template package needs the nav adapter + arming gate too
    if (!templates.empty()) return true;
    return false;
}


// --------------------------------------------------------------------

static SvTrigger parseTrigger (const Json_de& j, const std::string& path)
{
    SvTrigger t;
    const std::string type = reqString(j, path.c_str(), "type");
    if (type == "op.start")
        t.type = SvTriggerType::OP_START;
    else if (type == "manual")
        t.type = SvTriggerType::MANUAL;
    else if (type == "event")
    {
        t.type = SvTriggerType::EVENT;
        t.event = reqString(j, path.c_str(), "event");
    }
    else
        fail(path, "unknown trigger type '" + type + "'");
    // P4B-01: the optional "${…}" gate + once_per dedup scope (event
    // triggers only; the compiler ignores them on other types, so does
    // the runtime)
    if (j.contains("when") && j["when"].is_string())
        t.when = j["when"].get<std::string>();
    if (j.contains("once_per") && j["once_per"].is_string())
    {
        const std::string op = j["once_per"].get<std::string>();
        if (op == "target")      t.once_per = SvOncePer::TARGET;
        else if (op == "event")  t.once_per = SvOncePer::EVENT;
        else if (op == "run")    t.once_per = SvOncePer::RUN;
        else fail(path, "unknown once_per '" + op + "'");
    }
    return t;
}

static SvFcItem parseFcItem (const Json_de& j, const std::string& path)
{
    SvFcItem it;
    it.command = reqInt(j, path.c_str(), "c");
    it.frame   = reqInt(j, path.c_str(), "ft");
    if (!j.contains("mv") || !j["mv"].is_array() || j["mv"].size() != 7)
        fail(path, "'mv' must be an array of 7 numbers");
    for (int i = 0; i < 7; ++i)
    {
        if (!j["mv"][i].is_number()) fail(path, "'mv' must be an array of 7 numbers");
        it.params[i] = j["mv"][i].get<double>();
    }
    return it;
}

static SvRow parseRow (const Json_de& j, const std::string& path)
{
    SvRow r;
    const bool has_seq   = j.contains("seq");
    const bool has_atseq = j.contains("at_seq");
    if (has_seq == has_atseq)
        fail(path, "exactly one of 'seq' / 'at_seq' is required");
    if (has_seq)
    {
        r.seq = reqInt(j, path.c_str(), "seq");
        if (r.seq < 1) fail(path, "'seq' must be >= 1");
    }
    else
    {
        r.at_seq = reqInt(j, path.c_str(), "at_seq");
        if (r.at_seq < 1) fail(path, "'at_seq' must be >= 1");
        r.anchor_on = reqString(j, path.c_str(), "on");
        if (r.anchor_on != "start" && r.anchor_on != "reached")
            fail(path, "'on' must be 'start' or 'reached'");
    }
    r.mission = reqString(j, path.c_str(), "mission");
    r.step    = reqString(j, path.c_str(), "step");
    r.kind    = reqString(j, path.c_str(), "kind");
    r.extra   = j;
    return r;
}

// SU-02: one sensor step ({k:"do"|"gate"|"branch"|"emit", ...})
static SvSensorStep parseSensorStep (const Json_de& j, const std::string& path)
{
    SvSensorStep s;
    s.id = reqString(j, path.c_str(), "id");
    const std::string k = reqString(j, path.c_str(), "k");

    if (k == "do")
    {
        s.kind = SvSensorStepKind::DO;
        s.action = reqString(j, path.c_str(), "do");
        if (s.action.find('.') == std::string::npos)
            fail(path, "'do' must be '<ns>.<act>'");
        s.with = (j.contains("with") && j["with"].is_object()) ? j["with"]
                                                              : Json_de::object();
        s.timeout_s = optNumber(j, "timeout", 10);
        if (s.timeout_s <= 0) fail(path, "'timeout' must be > 0");
        s.on_error = optString(j, "on_error", "end");
        if (s.on_error != "continue" && s.on_error != "end")
            fail(path, "unknown on_error '" + s.on_error + "'");
    }
    else if (k == "gate")
    {
        s.kind = SvSensorStepKind::GATE;
        // P4A-10: a cond gate carries no "event" - either form waits
        s.event = optString(j, "event", "");
        if (j.contains("cond") && j["cond"].is_object())
            s.cond = j["cond"];
        if (s.event.empty() && !s.cond.is_object())
            fail(path, "a gate step needs 'event' or 'cond'");
        s.timeout_s = optNumber(j, "timeout", 0);
        if (s.timeout_s <= 0) fail(path, "'timeout' must be > 0");
        s.on_timeout = optString(j, "on_timeout", "continue");
        if (s.on_timeout != "continue" && s.on_timeout != "end")
            fail(path, "unknown on_timeout '" + s.on_timeout + "'");
        if (j.contains("when")) s.when = j["when"];   // P4A-02, copied as-is
        // P4F-01: the fact-age bound (sticky events only; -1 = none)
        s.max_age_s = optInt(j, "max_age_s", -1);
    }
    else if (k == "branch")
    {
        s.kind = SvSensorStepKind::BRANCH;
        s.event = reqString(j, path.c_str(), "event");
        s.timeout_s = optNumber(j, "timeout", 0);
        if (s.timeout_s <= 0) fail(path, "'timeout' must be > 0");
        s.then_mission = reqString(j, path.c_str(), "then");
        s.else_mission = optString(j, "else", "standby");
        // P4F-01: the fact-age bound on if_event
        s.max_age_s = optInt(j, "max_age_s", -1);
    }
    else if (k == "emit")
    {
        s.kind = SvSensorStepKind::EMIT;
        s.event = reqString(j, path.c_str(), "event");
        if (j.contains("payload") && j["payload"].is_object())
            s.payload = j["payload"];
        s.payload_from = optString(j, "payload_from", "");
    }
    else if (k == "perceive")
    {
        // MP-0215 (de.package/2.5): the step-scoped detector override.
        // The step dispatches perceive.configure with the compiled params
        // and marks the slot's scope - the pass exit restores the unit
        // default (perceive.restore) via dispatchOnExit.
        s.kind = SvSensorStepKind::PERCEIVE;
        s.action = "perceive.configure";
        Json_de params = Json_de::object();
        if (!j.contains("classes") || !j["classes"].is_array() ||
            j["classes"].empty())
            fail(path, "a perceive step needs a non-empty 'classes' array");
        for (const Json_de& c : j["classes"])
            if (!c.is_string() || c.get<std::string>().empty())
                fail(path, "'classes' items must be non-empty strings");
        params["classes"] = j["classes"];
        if (!j.contains("min_conf") || !j["min_conf"].is_number())
            fail(path, "a perceive step needs a number 'min_conf'");
        const double min_conf = j["min_conf"].get<double>();
        if (min_conf < 0.0 || min_conf > 1.0)
            fail(path, "'min_conf' must be in [0, 1]");
        params["min_conf"] = min_conf;
        if (j.contains("cam") && j["cam"].is_string() &&
            !j["cam"].get<std::string>().empty())
            params["cam"] = j["cam"];
        s.with = params;
        s.timeout_s = optNumber(j, "timeout", 10);
        if (s.timeout_s <= 0) fail(path, "'timeout' must be > 0");
        s.on_error = optString(j, "on_error", "end");
        if (s.on_error != "continue" && s.on_error != "end")
            fail(path, "unknown on_error '" + s.on_error + "'");
    }
    else if (k == "track")
    {
        // MP-0217 (de.package/2.6): the tracker lock step. The selector
        // ({target|trk|cls} in `with`) resolves to a confirmed
        // world-model member detection's (src, trk, cam_id) at run time;
        // the lane sends visual_tracker.lock to that unit's cam-matched
        // tracker and the pass exit unlocks it once.
        s.kind = SvSensorStepKind::TRACK;
        Json_de sel = Json_de::object();
        int nsel = 0;
        if (j.contains("target"))
        {
            if (!j["target"].is_string() || j["target"].get<std::string>().empty())
                fail(path, "'target' must be a non-empty string");
            sel["target"] = j["target"];
            ++nsel;
        }
        if (j.contains("trk"))
        {
            if (!j["trk"].is_number_integer() || j["trk"].get<int64_t>() < 1)
                fail(path, "'trk' must be an integer >= 1");
            sel["trk"] = j["trk"];
            ++nsel;
        }
        if (j.contains("cls"))
        {
            if (!j["cls"].is_string() || j["cls"].get<std::string>().empty())
                fail(path, "'cls' must be a non-empty string");
            sel["cls"] = j["cls"];
            ++nsel;
        }
        if (nsel != 1)
            fail(path, "a track step needs exactly one of 'target', 'trk', 'cls'");
        s.with = sel;
        s.timeout_s = optNumber(j, "timeout", 10);
        if (s.timeout_s <= 0) fail(path, "'timeout' must be > 0");
        s.on_error = optString(j, "on_error", "end");
        if (s.on_error != "continue" && s.on_error != "end")
            fail(path, "unknown on_error '" + s.on_error + "'");
    }
    else
        fail(path, "unknown step kind '" + k + "'");
    return s;
}


static SvMission parseMission (const Json_de& j, const std::string& id)
{
    const std::string path = "missions." + id;
    SvMission m;
    m.id = id;
    if (!j.contains("trigger") || !j["trigger"].is_object())
        fail(path, "missing object 'trigger'");
    m.trigger = parseTrigger(j["trigger"], path + ".trigger");
    m.priority = optInt(j, "priority", 0);
    m.on_busy = optOnBusy(j, path);
    if (j.contains("segment") && j["segment"].is_object())
    {
        const Json_de& s = j["segment"];
        m.seg_start = reqInt(s, (path + ".segment").c_str(), "start");
        m.seg_end   = reqInt(s, (path + ".segment").c_str(), "end");
        if (m.seg_start < 1 || m.seg_end < m.seg_start)
            fail(path + ".segment", "bad range");
    }
    m.is_sensor = j.contains("sensor") && j["sensor"].is_boolean() &&
                  j["sensor"].get<bool>();
    m.end_state = reqString(j, path.c_str(), "end_state");
    if (m.is_sensor)
    {
        // S11: no flight contingencies in a sensor mission
        if (m.hasSegment())
            fail(path, "a sensor mission cannot have an FC segment");
        if (j.contains("end_backstop"))
            fail(path, "a sensor mission cannot have 'end_backstop'");
        if (m.end_state != "hold" && m.end_state != "repeat")
            fail(path, "unknown end_state '" + m.end_state +
                       "' for a sensor mission");
        m.repeat_min_s = optNumber(j, "repeat_min_s", 5);
        if (m.end_state == "repeat" && m.repeat_min_s < 1)
            fail(path, "'repeat_min_s' must be >= 1");
        if (j.contains("claims") && j["claims"].is_array())
            for (const Json_de& c : j["claims"])
                if (c.is_string()) m.claims.push_back(c.get<std::string>());
        if (j.contains("on_exit") && j["on_exit"].is_array())
            for (const Json_de& x : j["on_exit"])
            {
                if (!x.is_object()) continue;
                SvExitAction xa;
                xa.action = reqString(x, (path + ".on_exit").c_str(), "do");
                if (x.contains("with") && x["with"].is_object())
                    xa.with = x["with"];
                m.on_exit.push_back(xa);
            }
        if (!j.contains("steps") || !j["steps"].is_array())
            fail(path, "missing array 'steps'");
        int i = 0;
        for (const Json_de& s : j["steps"])
            m.steps.push_back(parseSensorStep(
                s, path + ".steps[" + std::to_string(i++) + "]"));
    }
    else
    {
        if (m.end_state != "hold" && m.end_state != "rtl" && m.end_state != "land")
            fail(path, "unknown end_state '" + m.end_state + "'");
    }
    if (j.contains("end_backstop") && j["end_backstop"].is_object())
    {
        const Json_de& b = j["end_backstop"];
        m.backstop_timeout = optInt(b, "timeout", 300);
        if (b.contains("then") && b["then"].is_string())
            m.backstop_then = b["then"].get<std::string>();
        if (m.backstop_then != "rtl" && m.backstop_then != "land")
            fail(path + ".end_backstop", "unknown then '" + m.backstop_then + "'");
    }
    return m;
}


// SU-02 loader rules (task spec 1): step ids unique; payload_from names an
// earlier gate/branch step or "trigger"; branch targets exist or "standby";
// end_state "repeat" needs at least one gate or branch step
static void validateSensorMission (const SvMission& m, const SvPackage& pkg)
{
    const std::string path = "missions." + m.id;
    std::set<std::string> ids;
    int gates = 0;
    for (int i = 0; i < (int) m.steps.size(); ++i)
    {
        const SvSensorStep& s = m.steps[i];
        const std::string sp = path + ".steps[" + std::to_string(i) + "]";
        if (!ids.insert(s.id).second)
            fail(sp, "duplicate step id '" + s.id + "'");
        if (s.kind == SvSensorStepKind::GATE || s.kind == SvSensorStepKind::BRANCH)
            ++gates;
        if (s.kind == SvSensorStepKind::BRANCH)
        {
            for (const std::string& t : {s.then_mission, s.else_mission})
            {
                if (t.empty() || t == "standby") continue;
                if (pkg.missions.find(t) == pkg.missions.end())
                    fail(sp, "branch target '" + t + "' is not a mission");
            }
        }
        if (s.kind == SvSensorStepKind::EMIT && !s.payload_from.empty() &&
            s.payload_from != "trigger")
        {
            // must name an earlier gate or branch step of the same mission
            bool ok = false;
            for (int p = 0; p < i; ++p)
            {
                if (m.steps[p].id == s.payload_from &&
                    (m.steps[p].kind == SvSensorStepKind::GATE ||
                     m.steps[p].kind == SvSensorStepKind::BRANCH))
                {
                    ok = true;
                    break;
                }
            }
            if (!ok)
                fail(sp, "payload_from '" + s.payload_from +
                         "' is not an earlier gate/branch step");
        }
    }
    if (m.end_state == "repeat" && gates == 0)
        fail(path, "end_state 'repeat' needs a gate or branch step");
}


// P4B-01: one compiled template (templates.<id>) - static metadata only,
// no FC layout (P4B-04 instantiates the generated body at trigger time)
static SvTemplate parseTemplate (const Json_de& j, const std::string& id)
{
    const std::string path = "templates." + id;
    SvTemplate t;
    t.id = id;
    if (!j.contains("trigger") || !j["trigger"].is_object())
        fail(path, "missing object 'trigger'");
    t.trigger = parseTrigger(j["trigger"], path + ".trigger");
    t.priority = optInt(j, "priority", 0);
    t.on_busy = optOnBusy(j, path);
    if (j.contains("precheck") && j["precheck"].is_array())
        for (const Json_de& e : j["precheck"])
        {
            if (!e.is_string()) fail(path + ".precheck", "entries must be strings");
            t.precheck.push_back(e.get<std::string>());
        }
    // approval stays verbatim JSON: "auto" | "operator" |
    // {auto_with_veto:s} (P4B-09 interprets anything non-auto)
    t.approval = j.contains("approval") ? j["approval"] : Json_de("auto");
    if (j.contains("allocate")) t.allocate = j["allocate"];
    // P4B-07: the compiled package always carries the resolved flag;
    // a hand-written one defaults like the compiler: on when allocated
    t.transit = (j.contains("transit") && j["transit"].is_boolean())
              ? j["transit"].get<bool>() : t.allocate.is_object();
    if (!j.contains("gen") || !j["gen"].is_object())
        fail(path, "missing object 'gen'");
    t.gen_type = reqString(j["gen"], (path + ".gen").c_str(), "type");
    t.gen_params = (j["gen"].contains("params") && j["gen"]["params"].is_object())
                 ? j["gen"]["params"] : Json_de::object();
    if (j.contains("each_point") && j["each_point"].is_object() &&
        j["each_point"].contains("actions") && j["each_point"]["actions"].is_array())
    {
        int i = 0;
        for (const Json_de& a : j["each_point"]["actions"])
        {
            const std::string apath = path + ".each_point.actions[" +
                                      std::to_string(i++) + "]";
            SvTemplateAction act;
            act.on = reqString(a, apath.c_str(), "on");
            if (act.on != "start" && act.on != "reached")
                fail(apath, "'on' must be 'start' or 'reached'");
            act.action = reqString(a, apath.c_str(), "do");
            if (a.contains("with") && a["with"].is_object())
                act.with = a["with"];
            if (a.contains("approval")) act.approval = a["approval"];
            // MP-0519: action prechecks ride verbatim; the supervisor
            // evaluates them at dispatch time, never at parse time.
            if (a.contains("precheck"))
            {
                if (!a["precheck"].is_array())
                    fail(apath + ".precheck", "must be an array of expression strings");
                for (const Json_de& e : a["precheck"])
                {
                    if (!e.is_string())
                        fail(apath + ".precheck", "entries must be strings");
                    act.precheck.push_back(e.get<std::string>());
                }
            }
            t.each_actions.push_back(std::move(act));
        }
    }
    if (j.contains("post_items") && j["post_items"].is_array())
    {
        int i = 0;
        for (const Json_de& it : j["post_items"])
            t.post_items.push_back(parseFcItem(it, path + ".post_items[" +
                                            std::to_string(i++) + "]"));
    }
    if (j.contains("post_rows") && j["post_rows"].is_array())
    {
        int i = 0;
        for (const Json_de& r : j["post_rows"])
        {
            SvRow row = parseRow(r, path + ".post_rows[" +
                                 std::to_string(i++) + "]");
            // post_rows seqs are relative to the post block; the
            // instantiator shifts them behind the generated items
            t.post_rows.push_back(std::move(row));
        }
    }
    t.end_state = optString(j, "end_state", "hold");
    if (j.contains("end_backstop") && j["end_backstop"].is_object())
    {
        t.backstop_timeout = optInt(j["end_backstop"], "timeout", 300);
        t.backstop_then = optString(j["end_backstop"], "then", "rtl");
    }
    return t;
}


SvPackage de::mission_supervisor::svPackageFromJson (const Json_de& j)
{
    if (!j.is_object()) fail("$", "package must be an object");

    const std::string schema = reqString(j, "$", "schema");
    // SU-02: 2.1 is the 2.0 format plus sensor missions
    // P4A-01/04: 2.2 is 2.1 plus fleet metadata (op_hash + fleet{roles,
    // phases, event_ttl}) - the 1090 event envelope activates on it
    // P4B-01: 2.3 adds templates + dynamic-mission metadata (a 2.3
    // package carries fleet metadata only when the op uses 4A features)
    // B4-02: 2.4 adds fleet.event_target_classes - a 2.4 package always
    // carries fleet metadata (the schema exists for that key)
    // MP-0215: 2.5 adds sensor 'perceive' steps; like 2.3 it may or may
    // not carry fleet metadata (op_hash is always emitted, fleet only
    // when the op uses a fleet feature)
    // MP-0217: 2.6 adds sensor 'track' steps - always fleet (the step's
    // lock resolves through the shared world model on the 1090 bus)
    // MP-0510: the accepted set is SV_ACCEPTED_PACKAGE_SCHEMAS - the same
    // constant the 1089 capability report publishes as comm.pkg_schemas,
    // so the parser and the advertised list cannot drift.
    if (std::find(SV_ACCEPTED_PACKAGE_SCHEMAS.begin(),
                  SV_ACCEPTED_PACKAGE_SCHEMAS.end(), schema)
        == SV_ACCEPTED_PACKAGE_SCHEMAS.end())
    {
        std::string accepted;
        for (const std::string& s : SV_ACCEPTED_PACKAGE_SCHEMAS)
        {
            if (!accepted.empty()) accepted += ", ";
            accepted += "'" + s + "'";
        }
        fail("$.schema", "expected " + accepted + ", got '" + schema + "'");
    }

    SvPackage pkg;
    pkg.operation_name = reqString(j, "$", "op");
    pkg.role = reqString(j, "$", "role");
    if (j.contains("hash") && j["hash"].is_string())
        pkg.hash = j["hash"].get<std::string>();

    // P4A-01: 2.2 fleet metadata. op_hash is required on a fleet package
    // (the 1090 envelope's "oh" must match it); the fleet object holds
    // roles/phases/event_ttl verbatim.
    const bool fleet_schema = (schema == "de.package/2.2") ||
        (schema == "de.package/2.3" &&
         (j.contains("op_hash") || j.contains("fleet"))) ||
        (schema == "de.package/2.4") ||
        (schema == "de.package/2.5" &&
         (j.contains("op_hash") || j.contains("fleet"))) ||
        (schema == "de.package/2.6") ||
        (schema == "de.package/2.7" &&
         (j.contains("op_hash") || j.contains("fleet")));
    if (fleet_schema)
    {
        pkg.has_fleet = true;
        pkg.operation_hash = reqString(j, "$", "op_hash");
        pkg.fleet = (j.contains("fleet") && j["fleet"].is_object())
                  ? j["fleet"] : Json_de::object();

        // P4A-11: typed copies of fleet.phases / fleet.end. Malformed
        // entries are dropped, not fatal - the compiler validates them
        // upstream (P4A-02) and a hand-edited package degrades safely.
        if (pkg.fleet.contains("phases") && pkg.fleet["phases"].is_array())
            for (const Json_de& ph : pkg.fleet["phases"])
            {
                if (!ph.is_object()) continue;
                SvPhase p;
                p.id = optString(ph, "id", "");
                if (p.id.empty()) continue;
                p.enter_on = optString(ph, "enter_on", "");
                pkg.phases.push_back(p);
            }
        if (pkg.fleet.contains("end") && pkg.fleet["end"].is_object())
        {
            const Json_de& e = pkg.fleet["end"];
            // "on" accepts a single event name or an array of them
            if (e.contains("on") && e["on"].is_string())
                pkg.op_end.ending_events.insert(e["on"].get<std::string>());
            else if (e.contains("on") && e["on"].is_array())
                for (const Json_de& n : e["on"])
                    if (n.is_string())
                        pkg.op_end.ending_events.insert(n.get<std::string>());
            if (e.contains("then") && e["then"].is_object())
                for (auto it = e["then"].begin(); it != e["then"].end(); ++it)
                    if (it.value().is_string())
                        pkg.op_end.role_end_actions[it.key()] =
                            it.value().get<std::string>();
        }
    }

    if (!j.contains("vehicle") || !j["vehicle"].is_object())
        fail("$.vehicle", "missing object 'vehicle'");
    pkg.vehicle_type = reqString(j["vehicle"], "$.vehicle", "type");

    if (j.contains("requires") && j["requires"].is_array())
        for (const Json_de& r : j["requires"])
            if (r.is_string()) pkg.required_caps.push_back(r.get<std::string>());

    if (!j.contains("fc_items") || !j["fc_items"].is_array())
        fail("$.fc_items", "missing array 'fc_items'");
    int i = 0;
    for (const Json_de& it : j["fc_items"])
        pkg.fc_items.push_back(parseFcItem(it, "fc_items[" + std::to_string(i++) + "]"));

    if (!j.contains("missions") || !j["missions"].is_object())
        fail("$.missions", "missing object 'missions'");
    for (auto it = j["missions"].begin(); it != j["missions"].end(); ++it)
    {
        if (!it.value().is_object()) fail("missions." + it.key(), "mission must be an object");
        pkg.missions[it.key()] = parseMission(it.value(), it.key());
    }

    if (!j.contains("manifest") || !j["manifest"].is_array())
        fail("$.manifest", "missing array 'manifest'");
    i = 0;
    for (const Json_de& r : j["manifest"])
        pkg.rows.push_back(parseRow(r, "manifest[" + std::to_string(i++) + "]"));

    // every row mission must exist; every seq must be inside fc_items
    const int fc_count = (int) pkg.fc_items.size();
    for (const SvRow& r : pkg.rows)
    {
        if (pkg.missions.find(r.mission) == pkg.missions.end())
            fail("manifest", "row references unknown mission '" + r.mission + "'");
        if (r.seq > fc_count || r.at_seq > fc_count)
            fail("manifest", "row seq " + std::to_string(std::max(r.seq, r.at_seq))
                 + " outside fc_items (" + std::to_string(fc_count) + ")");
    }

    // segment ranges must not overlap and must stay inside fc_items
    for (const auto& kv : pkg.missions)
    {
        const SvMission& m = kv.second;
        if (m.is_sensor)
            validateSensorMission(m, pkg);
        if (!m.hasSegment()) continue;
        if (m.seg_end > fc_count)
            fail("missions." + m.id + ".segment", "end beyond fc_items");
        for (const auto& kv2 : pkg.missions)
        {
            if (kv2.first == kv.first || !kv2.second.hasSegment()) continue;
            if (m.seg_start <= kv2.second.seg_end && kv2.second.seg_start <= m.seg_end)
                fail("missions", "segments of '" + m.id + "' and '" + kv2.first + "' overlap");
        }
    }

    // SU-02: sensor claims are capability requirements too - a mission
    // claiming "sdr" needs the namespace like a "requires" entry does
    for (const auto& kv : pkg.missions)
        for (const std::string& ns : kv.second.claims)
            if (std::find(pkg.required_caps.begin(), pkg.required_caps.end(), ns)
                == pkg.required_caps.end())
                pkg.required_caps.push_back(ns);

    pkg.events   = (j.contains("events")   && j["events"].is_object())   ? j["events"]   : Json_de::object();
    pkg.handlers = (j.contains("handlers") && j["handlers"].is_object()) ? j["handlers"] : Json_de::object();
    // P4A-12: operation fences - the v1 wire form, copied verbatim
    pkg.fences   = (j.contains("fences")   && j["fences"].is_array())    ? j["fences"]   : Json_de::array();

    // P4B-01: de.package/2.3 - template missions + op-level metadata the
    // instantiator/allocator reads. `templates` is required on a 2.3
    // package (the schema exists for templates); the op metadata fields
    // stay verbatim JSON (ctx.op.{area,params}).
    // B4-02: 2.4 exists for fleet.event_target_classes - it reads the
    // same op metadata, but `templates` stays optional on it (a
    // classes-only op emits none), parsed only when the key is present.
    // MP-0215: a 2.5 package can carry templates too (the schema bumps
    // over 2.3/2.4 features) - the 2.3-required rule stays 2.3-only
    if (schema == "de.package/2.3" || schema == "de.package/2.4" ||
        schema == "de.package/2.5" || schema == "de.package/2.6" ||
        schema == "de.package/2.7")
    {
        if (schema == "de.package/2.3" &&
            (!j.contains("templates") || !j["templates"].is_object() ||
             j["templates"].empty()))
            fail("$.templates", "a 2.3 package must carry templates");
        if (j.contains("templates"))
        {
            if (!j["templates"].is_object() || j["templates"].empty())
                fail("$.templates", "templates must be a non-empty object");
            for (auto it = j["templates"].begin(); it != j["templates"].end(); ++it)
            {
                if (!it.value().is_object())
                    fail("templates." + it.key(), "template must be an object");
                // a template id must not collide with a library mission
                if (pkg.missions.count(it.key()) != 0)
                    fail("templates." + it.key(), "id collides with a mission");
                pkg.templates[it.key()] = parseTemplate(it.value(), it.key());
            }
        }
        if (j.contains("area"))        pkg.area = j["area"];
        if (j.contains("alt_layers"))  pkg.alt_layers = j["alt_layers"];
        if (j.contains("params"))      pkg.params = j["params"];
        // P4B-07: the op's reserved altitude layers (verbatim array of
        // ints; the allocator's freeLayers ignores non-ints anyway)
        if (j.contains("reserved_layers")) pkg.reserved_layers = j["reserved_layers"];
        pkg.role_start  = optString(j, "role_start", "air");
        pkg.auto_launch = j.contains("auto_launch") &&
                          j["auto_launch"].is_boolean() &&
                          j["auto_launch"].get<bool>();
        // P4F-04: verbatim launch block ({envelope, envelope_hash}) -
        // the grant store/decision parse it lazily per load
        if (j.contains("launch") && j["launch"].is_object())
            pkg.launch = j["launch"];
        pkg.role_layer  = optInt(j, "role_layer", -1);
    }

    // P4B-08: per-class confirmation policies - emitted by the compiler
    // for 2.3 packages but kept readable on 2.2 so hand-built packages
    // can carry them too
    if (j.contains("confirm"))         pkg.confirm = j["confirm"];

    pkg.buildIndexes();
    return pkg;
}
