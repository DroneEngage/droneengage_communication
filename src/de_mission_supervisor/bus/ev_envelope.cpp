/**
 * @file ev_envelope.cpp
 * @brief P4A-04: the 1090 DE_EVENT envelope - build, parse, validate.
 */

#include <cstdio>
#include <random>

#include "ev_envelope.hpp"

using namespace de::mission_supervisor::bus;


Json_de SvEvEnvelope::toJson () const
{
    Json_de j = {{"v", v},
                 {"op", op},
                 {"oh", oh},
                 {"run", run},
                 {"id", id},
                 {"src", src},
                 {"seq", seq},
                 {"t", t},
                 {"age", age},
                 {"ttl", ttl_s},
                 {"n", n}};
    if (!role.empty())      j["role"] = role;
    if (p.is_object())      j["p"] = p;
    if (!tgt.empty())       j["tgt"] = tgt;
    if (ack)                j["ack"] = true;
    if (st == 1)            { j["st"] = 1; j["fq"] = fq; }
    if (!rl.empty())        j["rl"] = rl;
    return j;
}


static bool evStr (const Json_de& j, const char* key, std::string& out,
                   const bool required, std::string& why)
{
    if (!j.contains(key))
    {
        if (required) why = std::string("missing '") + key + "'";
        return !required;
    }
    if (!j[key].is_string())
    {
        why = std::string("'") + key + "' not a string";
        return false;
    }
    out = j[key].get<std::string>();
    if (required && out.empty())
    {
        why = std::string("'") + key + "' empty";
        return false;
    }
    return true;
}


static bool evInt (const Json_de& j, const char* key, int64_t& out,
                   const bool required, std::string& why)
{
    if (!j.contains(key))
    {
        if (required) why = std::string("missing '") + key + "'";
        return !required;
    }
    if (!j[key].is_number())
    {
        why = std::string("'") + key + "' not a number";
        return false;
    }
    out = j[key].get<int64_t>();
    return true;
}


bool de::mission_supervisor::bus::evEnvelopeParse (const Json_de& ms,
        SvEvEnvelope& out, std::string& why)
{
    if (!ms.is_object())
    {
        why = "ms not an object";
        return false;
    }
    int64_t v = 0;
    if (!evInt(ms, "v", v, true, why) || v != 1)
    {
        if (why.empty()) why = "unsupported envelope version";
        return false;
    }
    out.v = (int) v;
    if (!evStr(ms, "op", out.op, false, why))     return false;
    if (!evStr(ms, "oh", out.oh, false, why))     return false;
    if (!evStr(ms, "run", out.run, true, why))    return false;
    if (!evStr(ms, "id", out.id, true, why))      return false;
    if (!evStr(ms, "src", out.src, true, why))    return false;
    if (!evStr(ms, "role", out.role, false, why)) return false;
    if (!evStr(ms, "n", out.n, true, why))        return false;
    if (!evStr(ms, "tgt", out.tgt, false, why))   return false;
    if (!evInt(ms, "seq", out.seq, true, why) || out.seq < 1)
    {
        if (why.empty()) why = "seq < 1";
        return false;
    }
    if (!evInt(ms, "ttl", out.ttl_s, true, why) || out.ttl_s <= 0)
    {
        if (why.empty()) why = "ttl <= 0";
        return false;
    }
    if (!evInt(ms, "age", out.age, true, why) || out.age < 0)
    {
        if (why.empty()) why = "age < 0";
        return false;
    }
    int64_t t = 0;
    if (!evInt(ms, "t", t, false, why)) return false;
    out.t = t;
    out.p = (ms.contains("p") && ms["p"].is_object()) ? ms["p"]
                                                    : Json_de::object();
    out.ack = ms.contains("ack") && ms["ack"].is_boolean() &&
              ms["ack"].get<bool>();
    // P4F-03: st/fq/rl are optional and additive; an st:1 envelope must
    // name its fact sequence, a relayed one its relaying party
    int64_t st = 0;
    if (!evInt(ms, "st", st, false, why)) return false;
    out.st = st == 1 ? 1 : 0;
    if (!evInt(ms, "fq", out.fq, false, why)) return false;
    if (out.st == 1 && out.fq < 1)
    {
        why = "st:1 without fq";
        return false;
    }
    if (!evStr(ms, "rl", out.rl, false, why))   return false;
    return true;
}


bool de::mission_supervisor::bus::evEnvelopeExpired (const SvEvEnvelope& e,
        const int64_t rx_mono, const int64_t now_mono)
{
    return e.age + (now_mono - rx_mono) > e.ttl_s * 1000;
}


std::string de::mission_supervisor::bus::evMakeUuid4 ()
{
    static std::mt19937_64 rng(std::random_device{}());
    const uint64_t hi = rng();
    const uint64_t lo = rng();
    char buf[37];
    std::snprintf(buf, sizeof(buf),
                  "%08x-%04x-%04x-%04x-%04x%08x",
                  (unsigned)(hi >> 32),
                  (unsigned)((hi >> 16) & 0xffff),
                  (unsigned)((hi & 0x0fff) | 0x4000),         // v4
                  (unsigned)(((lo >> 48) & 0x3fff) | 0x8000), // variant 1
                  (unsigned)((lo >> 32) & 0xffff),            // node: 48 bits
                  (unsigned)(lo & 0xffffffff));
    return std::string(buf);
}
