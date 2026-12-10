#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>

#include "de_expr.hpp"
#include "de_expr_geo.hpp"
#include "../geo/geo_core.hpp"

using namespace de::expr;

const char* de::expr::exprErrorName (ExprError e)
{
    switch (e)
    {
        case ExprError::Length:           return "length";
        case ExprError::Syntax:           return "syntax";
        case ExprError::Depth:            return "depth";
        case ExprError::Nodes:            return "nodes";
        case ExprError::Args:             return "args";
        case ExprError::Type:             return "type";
        case ExprError::DivZero:          return "div_zero";
        case ExprError::Overflow:         return "overflow";
        case ExprError::Domain:           return "domain";
        case ExprError::Arity:            return "arity";
        case ExprError::UnknownFunction:  return "unknown_function";
        case ExprError::NotImplemented:   return "not_implemented";
        case ExprError::Limit:            return "limit";
        default:                          return "internal";
    }
}


/* ------------------------------------------------------------------ *
 *  parser                                                             *
 * ------------------------------------------------------------------ */

struct ExprParser
{
    const std::string& s;
    size_t pos = 0;
    size_t nodes = 0;
    int    parens = 0;      // '(' nesting (parens make no AST node)
    bool   failed = false;
    ExprError error = ExprError::Syntax;
    size_t errPos = 0;
};

static void pFail (ExprParser& p, ExprError code, size_t pos)
{
    if (p.failed) return;                    // first error wins
    p.failed = true;
    p.error = code;
    p.errPos = pos;
}

static ExprNode dummyNode ()
{
    ExprNode n;
    n.kind = ExprKind::Null;
    n.depth = 1;
    return n;
}

static ExprNode mkNode (ExprParser& p, ExprNode n)
{
    ++p.nodes;
    if (p.nodes > EXPR_MAX_NODES)
    {
        pFail(p, ExprError::Nodes, n.pos);
        return dummyNode();
    }
    int d = 1;
    for (const auto& c : n.args) d = std::max(d, c.depth + 1);
    n.depth = d;
    if (d > EXPR_MAX_DEPTH)
    {
        pFail(p, ExprError::Depth, n.pos);
        return dummyNode();
    }
    return n;
}

static bool isDigit (const char c) { return c >= '0' && c <= '9'; }
static bool isIdentStart (const char c)
{ return (c >= 'a' && c <= 'z') || c == '_'; }
static bool isIdentChar (const char c)
{ return isIdentStart(c) || isDigit(c); }

static void skipWs (ExprParser& p)
{
    while (p.pos < p.s.size())
    {
        const char c = p.s[p.pos];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') ++p.pos;
        else break;
    }
}

/// match a literal token at the cursor (after whitespace); consumes it
static bool match (ExprParser& p, const char* tok)
{
    skipWs(p);
    const size_t n = std::strlen(tok);
    if (p.s.compare(p.pos, n, tok) == 0) { p.pos += n; return true; }
    return false;
}

static ExprNode parseOr (ExprParser& p);
static ExprNode parseAnd (ExprParser& p);
static ExprNode parseCmp (ExprParser& p);
static ExprNode parseAdd (ExprParser& p);
static ExprNode parseMul (ExprParser& p);
static ExprNode parseUnary (ExprParser& p);
static ExprNode parsePostfix (ExprParser& p);
static ExprNode parsePrimary (ExprParser& p);

static ExprNode parseCmp (ExprParser& p)
{
    ExprNode l = parseAdd(p);
    if (p.failed) return l;
    // two-character operators first (longest match)
    static const char* ops[] = {"==", "!=", "<=", ">=", "<", ">"};
    skipWs(p);
    for (const char* op : ops)
    {
        const size_t n = std::strlen(op);
        if (p.s.compare(p.pos, n, op) == 0)
        {
            const size_t at = p.pos;
            p.pos += n;
            const ExprNode r = parseAdd(p);
            if (p.failed) return dummyNode();
            ExprNode b;
            b.kind = ExprKind::Bin; b.text = op; b.pos = at;
            b.args = {l, r};
            return mkNode(p, b);
        }
    }
    return l;
}

static ExprNode parseAdd (ExprParser& p)
{
    ExprNode l = parseMul(p);
    for (;;)
    {
        skipWs(p);
        if (p.pos >= p.s.size()) return l;
        const char c = p.s[p.pos];
        if (c != '+' && c != '-') return l;
        const size_t at = p.pos;
        ++p.pos;
        const ExprNode r = parseMul(p);
        if (p.failed) return dummyNode();
        ExprNode b;
        b.kind = ExprKind::Bin; b.text = std::string(1, c); b.pos = at;
        b.args = {l, r};
        l = mkNode(p, b);
    }
}

static ExprNode parseMul (ExprParser& p)
{
    ExprNode l = parseUnary(p);
    for (;;)
    {
        skipWs(p);
        if (p.pos >= p.s.size()) return l;
        const char c = p.s[p.pos];
        if (c != '*' && c != '/' && c != '%') return l;
        const size_t at = p.pos;
        ++p.pos;
        const ExprNode r = parseUnary(p);
        if (p.failed) return dummyNode();
        ExprNode b;
        b.kind = ExprKind::Bin; b.text = std::string(1, c); b.pos = at;
        b.args = {l, r};
        l = mkNode(p, b);
    }
}

static ExprNode parseUnary (ExprParser& p)
{
    skipWs(p);
    if (p.pos < p.s.size() && (p.s[p.pos] == '!' || p.s[p.pos] == '-'))
    {
        const char c = p.s[p.pos];
        const size_t at = p.pos;
        ++p.pos;
        const ExprNode x = parseUnary(p);
        if (p.failed) return dummyNode();
        ExprNode u;
        u.kind = ExprKind::Un; u.text = std::string(1, c); u.pos = at;
        u.args = {x};
        return mkNode(p, u);
    }
    return parsePostfix(p);
}

static ExprNode parsePostfix (ExprParser& p)
{
    ExprNode o = parsePrimary(p);
    for (;;)
    {
        if (p.failed) return dummyNode();
        skipWs(p);
        if (p.pos >= p.s.size()) return o;
        const char c = p.s[p.pos];
        if (c == '.')
        {
            const size_t at = p.pos;
            ++p.pos;
            skipWs(p);
            const size_t start = p.pos;
            while (p.pos < p.s.size() && isIdentChar(p.s[p.pos])) ++p.pos;
            if (p.pos == start || !isIdentStart(p.s[start]))
            {
                pFail(p, ExprError::Syntax, at);
                return dummyNode();
            }
            ExprNode m;
            m.kind = ExprKind::Member;
            m.text = p.s.substr(start, p.pos - start);
            m.pos = at;
            m.args = {o};
            o = mkNode(p, m);
        }
        else if (c == '[')
        {
            const size_t at = p.pos;
            ++p.pos;
            skipWs(p);
            const size_t start = p.pos;
            while (p.pos < p.s.size() && isDigit(p.s[p.pos])) ++p.pos;
            if (p.pos == start)
            {
                pFail(p, ExprError::Syntax, at);
                return dummyNode();
            }
            const long idx = std::strtol(
                p.s.substr(start, p.pos - start).c_str(), nullptr, 10);
            skipWs(p);
            if (p.pos >= p.s.size() || p.s[p.pos] != ']')
            {
                pFail(p, ExprError::Syntax, p.pos);
                return dummyNode();
            }
            ++p.pos;
            ExprNode ix;
            ix.kind = ExprKind::Index; ix.index = idx; ix.pos = at;
            ix.args = {o};
            o = mkNode(p, ix);
        }
        else
        {
            return o;
        }
    }
}

static ExprNode parsePrimary (ExprParser& p)
{
    skipWs(p);
    if (p.pos >= p.s.size())
    {
        pFail(p, ExprError::Syntax, p.pos);
        return dummyNode();
    }
    const size_t at = p.pos;
    const char c = p.s[p.pos];

    if (isDigit(c))
    {
        const size_t start = p.pos;
        while (p.pos < p.s.size() && isDigit(p.s[p.pos])) ++p.pos;
        if (p.pos < p.s.size() && p.s[p.pos] == '.' &&
            p.pos + 1 < p.s.size() && isDigit(p.s[p.pos + 1]))
        {
            ++p.pos;
            while (p.pos < p.s.size() && isDigit(p.s[p.pos])) ++p.pos;
        }
        const double v = std::strtod(
            p.s.substr(start, p.pos - start).c_str(), nullptr);
        if (!std::isfinite(v))
        {
            pFail(p, ExprError::Syntax, start);
            return dummyNode();
        }
        ExprNode n;
        n.kind = ExprKind::Num; n.pos = start; n.num = v;
        return mkNode(p, n);
    }

    if (c == '\'')
    {
        ++p.pos;
        const size_t start = p.pos;
        while (p.pos < p.s.size() && p.s[p.pos] != '\'') ++p.pos;
        if (p.pos >= p.s.size())
        {
            pFail(p, ExprError::Syntax, at);
            return dummyNode();
        }
        ExprNode n;
        n.kind = ExprKind::Str; n.pos = at;
        n.text = p.s.substr(start, p.pos - start);
        ++p.pos;                                     // closing quote
        return mkNode(p, n);
    }

    if (c == '(')
    {
        ++p.pos;
        ++p.parens;
        if (p.parens > EXPR_MAX_DEPTH)
        {
            pFail(p, ExprError::Depth, at);
            return dummyNode();
        }
        const ExprNode x = parseOr(p);
        --p.parens;
        if (p.failed) return dummyNode();
        skipWs(p);
        if (p.pos >= p.s.size() || p.s[p.pos] != ')')
        {
            pFail(p, ExprError::Syntax, p.pos);
            return dummyNode();
        }
        ++p.pos;
        return x;
    }

    if (c == '[')
    {
        ++p.pos;
        ExprNode n;
        n.kind = ExprKind::Arr; n.pos = at;
        skipWs(p);
        if (p.pos >= p.s.size() || p.s[p.pos] != ']')
        {
            for (;;)
            {
                n.args.push_back(parseOr(p));
                if (p.failed) return dummyNode();
                skipWs(p);
                if (p.pos < p.s.size() && p.s[p.pos] == ',')
                {
                    ++p.pos;
                    continue;
                }
                break;
            }
        }
        if (p.pos >= p.s.size() || p.s[p.pos] != ']')
        {
            pFail(p, ExprError::Syntax, p.pos);
            return dummyNode();
        }
        ++p.pos;
        return mkNode(p, n);
    }

    if (isIdentStart(c))
    {
        const size_t start = p.pos;
        while (p.pos < p.s.size() && isIdentChar(p.s[p.pos])) ++p.pos;
        const std::string word = p.s.substr(start, p.pos - start);
        if (word == "true")
        {
            ExprNode n;
            n.kind = ExprKind::Bool; n.pos = start; n.boolean = true;
            return mkNode(p, n);
        }
        if (word == "false")
        {
            ExprNode n;
            n.kind = ExprKind::Bool; n.pos = start; n.boolean = false;
            return mkNode(p, n);
        }
        if (word == "null")
        {
            ExprNode n;
            n.kind = ExprKind::Null; n.pos = start;
            return mkNode(p, n);
        }
        // call?
        skipWs(p);
        if (p.pos < p.s.size() && p.s[p.pos] == '(')
        {
            ++p.pos;
            ExprNode n;
            n.kind = ExprKind::Call; n.pos = start; n.text = word;
            skipWs(p);
            if (p.pos >= p.s.size() || p.s[p.pos] != ')')
            {
                for (;;)
                {
                    n.args.push_back(parseOr(p));
                    if (p.failed) return dummyNode();
                    if (n.args.size() > EXPR_MAX_ARGS)
                    {
                        pFail(p, ExprError::Args, start);
                        return dummyNode();
                    }
                    skipWs(p);
                    if (p.pos < p.s.size() && p.s[p.pos] == ',')
                    {
                        ++p.pos;
                        continue;
                    }
                    break;
                }
            }
            if (p.pos >= p.s.size() || p.s[p.pos] != ')')
            {
                pFail(p, ExprError::Syntax, p.pos);
                return dummyNode();
            }
            ++p.pos;
            return mkNode(p, n);
        }
        ExprNode n;
        n.kind = ExprKind::Name; n.pos = start; n.text = word;
        return mkNode(p, n);
    }

    pFail(p, ExprError::Syntax, at);
    return dummyNode();
}

static ExprNode parseOr (ExprParser& p)
{
    ExprNode l = parseAnd(p);
    while (!p.failed && match(p, "||"))
    {
        const size_t at = p.pos - 2;
        const ExprNode r = parseAnd(p);
        if (p.failed) return dummyNode();
        ExprNode b;
        b.kind = ExprKind::Bin; b.text = "||"; b.pos = at;
        b.args = {l, r};
        l = mkNode(p, b);
    }
    return l;
}

static ExprNode parseAnd (ExprParser& p)
{
    ExprNode l = parseCmp(p);
    while (!p.failed && match(p, "&&"))
    {
        const size_t at = p.pos - 2;
        const ExprNode r = parseCmp(p);
        if (p.failed) return dummyNode();
        ExprNode b;
        b.kind = ExprKind::Bin; b.text = "&&"; b.pos = at;
        b.args = {l, r};
        l = mkNode(p, b);
    }
    return l;
}


ExprParseResult de::expr::parse (const std::string& src) noexcept
{
    try
    {
        ExprParseResult r;
        // the §4 length cap is measured in UTF-8 bytes = size() here,
        // matching the TS utf8-byte count
        if (src.size() > EXPR_MAX_SRC_BYTES)
        {
            r.error = "length";
            r.path = "src:" + std::to_string(EXPR_MAX_SRC_BYTES);
            return r;
        }
        ExprParser p{src};
        ExprNode ast = parseOr(p);
        if (!p.failed)
        {
            skipWs(p);
            if (p.pos < p.s.size())
                pFail(p, ExprError::Syntax, p.pos);   // trailing text
        }
        if (p.failed)
        {
            r.error = exprErrorName(p.error);
            r.path = "src:" + std::to_string(p.errPos);
            return r;
        }
        r.ok = true;
        r.ast = std::move(ast);
        return r;
    }
    catch (...)
    {
        ExprParseResult r;
        r.error = "internal";
        r.path = "src:0";
        return r;
    }
}


std::vector<std::string> de::expr::roots (const ExprNode& ast)
{
    std::set<std::string> out;
    std::vector<const ExprNode*> stack{&ast};
    while (!stack.empty())
    {
        const ExprNode* n = stack.back();
        stack.pop_back();
        if (n->kind == ExprKind::Name) out.insert(n->text);
        for (const auto& c : n->args) stack.push_back(&c);
    }
    return std::vector<std::string>(out.begin(), out.end());
}


bool de::expr::isExpr (const Json_de& v)
{
    if (!v.is_string()) return false;
    const std::string& s = v.get_ref<const std::string&>();
    return s.size() >= 3 && s.compare(0, 2, "${") == 0 && s.back() == '}';
}


/* ------------------------------------------------------------------ *
 *  evaluator                                                          *
 * ------------------------------------------------------------------ */

enum class EType { Null, Bool, Number, String, Array, Object };

static EType typeOf (const Json_de& v)
{
    if (v.is_null())    return EType::Null;
    if (v.is_boolean()) return EType::Bool;
    if (v.is_number())  return EType::Number;
    if (v.is_string())  return EType::String;
    if (v.is_array())   return EType::Array;
    return EType::Object;
}

/// -0 normalizes to +0 (determinism: canonical JSON emits "0" and the
/// TS side normalizes for Object.is; applied to every number the
/// evaluator produces or reads from ctx)
static double normNum (const double v) { return v == 0.0 ? 0.0 : v; }

/// normalize a value read out of ctx (numbers only - vector ctxs never
/// carry -0 deeper)
static Json_de ctxValue (const Json_de* v)
{
    if (v == nullptr) return Json_de(nullptr);
    if (v->is_number())
    {
        const double d = v->get<double>();
        if (d == 0.0) return Json_de(0.0);
    }
    return *v;
}

static ExprResult eErr (ExprError code, size_t pos)
{
    ExprResult r;
    r.error = exprErrorName(code);
    r.path = "src:" + std::to_string(pos);
    return r;
}

static ExprResult eOk (const Json_de& v)
{
    ExprResult r;
    r.ok = true;
    r.value = v;
    return r;
}

/// deep equality under the §5 rules - callers guarantee the same type
/// at the top; recursion is bounded (EXPR_MAX_EQ_DEPTH -> 'limit').
/// returns 1 equal, 0 not equal, -1 limit hit
static int deepEq (const Json_de& a, const Json_de& b, const int depth)
{
    if (depth > EXPR_MAX_EQ_DEPTH) return -1;
    if (typeOf(a) != typeOf(b)) return 0;
    if (a.is_array())
    {
        if (a.size() != b.size()) return 0;
        for (size_t i = 0; i < a.size(); ++i)
        {
            const int r = deepEq(a[i], b[i], depth + 1);
            if (r != 1) return r;
        }
        return 1;
    }
    if (a.is_object())
    {
        if (a.size() != b.size()) return 0;
        for (auto it = a.begin(); it != a.end(); ++it)
        {
            const auto jt = b.find(it.key());
            if (jt == b.end()) return 0;
            const int r = deepEq(it.value(), *jt, depth + 1);
            if (r != 1) return r;
        }
        return 1;
    }
    return a == b ? 1 : 0;
}

/// code-point count (len('…') - UTF-8 lead bytes; the TS twin counts
/// code points via Array.from)
static double utf8CodePoints (const std::string& s)
{
    size_t n = 0;
    for (const unsigned char c : s)
        if ((c & 0xC0) != 0x80) ++n;
    return (double) n;
}

/// round-half-even on a double (EXPR.md §8) - hand-written, NOT
/// std::round (which is half-away)
static double roundHalfEven (const double t)
{
    const double fl = std::floor(t);
    const double frac = t - fl;
    if (frac > 0.5) return fl + 1;
    if (frac < 0.5) return fl;
    return std::fmod(fl, 2.0) == 0.0 ? fl : fl + 1;   // exact tie -> even
}

static double exprRound (const double v, const int digits)
{
    const double f = std::pow(10.0, digits);
    return normNum(roundHalfEven(v * f) / f);
}


/* ------------------------- built-in functions --------------------- */

static bool allNumbers (const std::vector<Json_de>& args)
{
    for (const auto& a : args) if (!a.is_number()) return false;
    return true;
}

static ExprResult builtinMin (const std::vector<Json_de>& args, size_t pos)
{
    if (!allNumbers(args)) return eErr(ExprError::Type, pos);
    double v = args[0].get<double>();
    for (const auto& a : args) v = std::min(v, a.get<double>());
    return eOk(normNum(v));
}

static ExprResult builtinMax (const std::vector<Json_de>& args, size_t pos)
{
    if (!allNumbers(args)) return eErr(ExprError::Type, pos);
    double v = args[0].get<double>();
    for (const auto& a : args) v = std::max(v, a.get<double>());
    return eOk(normNum(v));
}

static ExprResult builtinAbs (const std::vector<Json_de>& args, size_t pos)
{
    if (!allNumbers(args)) return eErr(ExprError::Type, pos);
    return eOk(normNum(std::fabs(args[0].get<double>())));
}

static ExprResult builtinClamp (const std::vector<Json_de>& args, size_t pos)
{
    if (!allNumbers(args)) return eErr(ExprError::Type, pos);
    const double x = args[0].get<double>();
    const double lo = args[1].get<double>();
    const double hi = args[2].get<double>();
    if (lo > hi) return eErr(ExprError::Domain, pos);
    return eOk(normNum(std::min(std::max(x, lo), hi)));
}

static ExprResult builtinRound (const std::vector<Json_de>& args, size_t pos)
{
    if (!allNumbers(args)) return eErr(ExprError::Type, pos);
    const double x = args[0].get<double>();
    const double d = args.size() == 2 ? args[1].get<double>() : 0.0;
    if (!std::isfinite(d) || std::floor(d) != d || std::fabs(d) > 15)
        return eErr(ExprError::Domain, pos);
    const double r = exprRound(x, (int) d);
    if (!std::isfinite(r)) return eErr(ExprError::Overflow, pos);
    return eOk(r);
}

static ExprResult builtinFloor (const std::vector<Json_de>& args, size_t pos)
{
    if (!allNumbers(args)) return eErr(ExprError::Type, pos);
    return eOk(normNum(std::floor(args[0].get<double>())));
}

static ExprResult builtinCeil (const std::vector<Json_de>& args, size_t pos)
{
    if (!allNumbers(args)) return eErr(ExprError::Type, pos);
    return eOk(normNum(std::ceil(args[0].get<double>())));
}

static ExprResult builtinSqrt (const std::vector<Json_de>& args, size_t pos)
{
    if (!allNumbers(args)) return eErr(ExprError::Type, pos);
    const double x = args[0].get<double>();
    if (x < 0) return eErr(ExprError::Domain, pos);
    return eOk(normNum(std::sqrt(x)));
}

static ExprResult builtinLen (const std::vector<Json_de>& args, size_t pos)
{
    const Json_de& v = args[0];
    if (v.is_array()) return eOk(Json_de((double) v.size()));
    if (v.is_string())
        return eOk(utf8CodePoints(v.get_ref<const std::string&>()));
    return eErr(ExprError::Type, pos);
}

static ExprResult builtinIn (const std::vector<Json_de>& args, size_t pos)
{
    const Json_de& x = args[0];
    const Json_de& arr = args[1];
    if (!arr.is_array()) return eErr(ExprError::Type, pos);
    for (const auto& el : arr)
    {
        // mixed types are simply unequal here (EXPR.md §7)
        if (typeOf(x) != typeOf(el)) continue;
        const int r = deepEq(x, el, 0);
        if (r < 0) return eErr(ExprError::Limit, pos);
        if (r == 1) return eOk(true);
    }
    return eOk(false);
}

namespace geo = de::mission_supervisor::geo;

/* -------------------- MP-0520 world-model builtins ----------------- */

static bool worldArgPos (const Json_de& v, geo::GeoLla& out)
{
    if (!v.is_array()) return false;
    if (v.size() != 2 && v.size() != 3) return false;
    for (const auto& e : v)
        if (!e.is_number() || !std::isfinite(e.get<double>())) return false;
    out = {v[0].get<double>(), v[1].get<double>()};
    return true;
}

static bool worldArgPoly (const Json_de& v, geo::GeoPolygon& out)
{
    if (!v.is_array()) return false;
    out.clear();
    for (const auto& e : v)
    {
        geo::GeoLla p;
        if (!worldArgPos(e, p)) return false;
        out.push_back(p);
    }
    return true;
}

static const Json_de* worldMember (const Json_de& v, const char* key)
{
    if (!v.is_object()) return nullptr;
    const auto it = v.find(key);
    return it == v.end() ? nullptr : &(*it);
}

static const Json_de* worldMemberStr (const Json_de& v, const std::string& key)
{
    if (!v.is_object()) return nullptr;
    const auto it = v.find(key);
    return it == v.end() ? nullptr : &(*it);
}

/// ctx.self.world.targets - rows use the compact ctx.target shape
/// (cls/pos/st/...). Bad rows are ignored; a missing or malformed table
/// means "no fact" and evaluates to null, so a precheck fails closed.
static ExprResult builtinNearestTargetDist (const std::vector<Json_de>& args,
                                            size_t pos, const Json_de& ctx)
{
    geo::GeoLla point;
    if (!worldArgPos(args[0], point) || !args[1].is_string())
        return eErr(ExprError::Type, pos);
    const std::string target_class = args[1].get<std::string>();
    const Json_de* self = worldMember(ctx, "self");
    const Json_de* world = self == nullptr ? nullptr : worldMember(*self, "world");
    const Json_de* targets = world == nullptr ? nullptr : worldMember(*world, "targets");
    if (targets == nullptr || !targets->is_array()) return eOk(Json_de(nullptr));
    bool found = false;
    double best = 0;
    for (const auto& entry : *targets)
    {
        if (!entry.is_object()) continue;
        const Json_de* cls = worldMember(entry, "cls");
        if (cls == nullptr || !cls->is_string() ||
            cls->get<std::string>() != target_class) continue;
        // 'dismissed' is the operator's "not a target" decision. Served
        // targets stay in the query - the physical person is still there.
        const Json_de* st = worldMember(entry, "st");
        if (st != nullptr && st->is_string() && st->get<std::string>() == "dismissed")
            continue;
        const Json_de* target_pos = worldMember(entry, "pos");
        geo::GeoLla target_lla;
        if (target_pos == nullptr || !worldArgPos(*target_pos, target_lla)) continue;
        const double distance = geo::geoDist(point, target_lla);
        if (!found || distance < best)
        {
            found = true;
            best = distance;
        }
    }
    return eOk(found ? Json_de(best) : Json_de(nullptr));
}

/// A named surface is a polygon array, or an object whose `poly` (world
/// fact shape) or `points` (place shape) member is a polygon. Surface
/// facts are vehicle-world data only (D-0212): the lookup never falls
/// back to operation data, so the same name cannot change meaning with
/// the operation package.
static const Json_de* worldFindSurface (const Json_de& ctx,
                                        const std::string& name)
{
    const Json_de* self = worldMember(ctx, "self");
    const Json_de* world = self == nullptr ? nullptr : worldMember(*self, "world");
    const Json_de* world_surfaces = world == nullptr ? nullptr : worldMember(*world, "surfaces");
    if (world_surfaces == nullptr || !world_surfaces->is_object()) return nullptr;
    return worldMemberStr(*world_surfaces, name);
}

static bool worldSurfacePoly (const Json_de& surface, geo::GeoPolygon& out)
{
    if (surface.is_array()) return worldArgPoly(surface, out);
    if (!surface.is_object()) return false;
    const Json_de* poly = worldMember(surface, "poly");
    if (poly == nullptr) poly = worldMember(surface, "points");
    return poly != nullptr && worldArgPoly(*poly, out);
}

static ExprResult builtinSurfaceContains (const std::vector<Json_de>& args,
                                          size_t pos, const Json_de& ctx)
{
    if (!args[0].is_string()) return eErr(ExprError::Type, pos);
    geo::GeoLla point;
    if (!worldArgPos(args[1], point)) return eErr(ExprError::Type, pos);
    const Json_de* surface = worldFindSurface(ctx, args[0].get<std::string>());
    if (surface == nullptr) return eOk(Json_de(nullptr));
    geo::GeoPolygon poly;
    if (!worldSurfacePoly(*surface, poly)) return eOk(Json_de(nullptr));
    return eOk(geo::geoContains(poly, point));
}

/// the closed builtin table - core math/collections. The geo names are
/// resolved through the P4B-03 geo wiring layer (de_expr_geo.cpp).
static const std::map<std::string, ExprBuiltinDef>& builtinTable ()
{
    static const std::map<std::string, ExprBuiltinDef> table = {
        {"min",   {1, (int) EXPR_MAX_ARGS, &builtinMin}},
        {"max",   {1, (int) EXPR_MAX_ARGS, &builtinMax}},
        {"abs",   {1, 1, &builtinAbs}},
        {"clamp", {3, 3, &builtinClamp}},
        {"round", {1, 2, &builtinRound}},
        {"floor", {1, 1, &builtinFloor}},
        {"ceil",  {1, 1, &builtinCeil}},
        {"sqrt",  {1, 1, &builtinSqrt}},
        {"len",   {1, 1, &builtinLen}},
        {"in",    {2, 2, &builtinIn}},
        {"nearest_target_dist", {2, 2, nullptr, &builtinNearestTargetDist}},
        {"surface_contains",    {2, 2, nullptr, &builtinSurfaceContains}},
    };
    return table;
}

static const ExprBuiltinDef* findBuiltin (const std::string& name,
                                          ExprBuiltinDef& geoDef)
{
    const auto& t = builtinTable();
    const auto it = t.find(name);
    if (it != t.end()) return &it->second;
    // the geo wiring layer (de_expr_geo.cpp)
    if (geoBuiltinDef(name, geoDef)) return &geoDef;
    return nullptr;
}


/* ------------------------- evaluation ------------------------------ */

static ExprResult evalNode (const ExprNode& n, const Json_de& ctx)
{
    switch (n.kind)
    {
        case ExprKind::Num:  return eOk(normNum(n.num));
        case ExprKind::Str:  return eOk(n.text);
        case ExprKind::Bool: return eOk(n.boolean);
        case ExprKind::Null: return eOk(Json_de(nullptr));
        case ExprKind::Name:
        {
            const Json_de* root = nullptr;
            if (ctx.is_object())
            {
                const auto it = ctx.find(n.text);
                if (it != ctx.end()) root = &(*it);
            }
            return eOk(ctxValue(root));
        }
        case ExprKind::Arr:
        {
            Json_de out = Json_de::array();
            for (const auto& c : n.args)
            {
                const ExprResult r = evalNode(c, ctx);
                if (!r.ok) return r;
                out.push_back(r.value);
            }
            return eOk(out);
        }
        case ExprKind::Member:
        {
            const ExprResult r = evalNode(n.args[0], ctx);
            if (!r.ok) return r;
            if (r.value.is_null()) return eOk(Json_de(nullptr));
            if (!r.value.is_object()) return eErr(ExprError::Type, n.pos);
            const auto it = r.value.find(n.text);
            return eOk(ctxValue(it == r.value.end() ? nullptr : &(*it)));
        }
        case ExprKind::Index:
        {
            const ExprResult r = evalNode(n.args[0], ctx);
            if (!r.ok) return r;
            if (r.value.is_null()) return eOk(Json_de(nullptr));
            if (!r.value.is_array()) return eErr(ExprError::Type, n.pos);
            return eOk((size_t) n.index < r.value.size()
                       ? ctxValue(&r.value[(size_t) n.index])
                       : Json_de(nullptr));
        }
        case ExprKind::Un:
        {
            const ExprResult r = evalNode(n.args[0], ctx);
            if (!r.ok) return r;
            if (n.text == "!")
            {
                if (!r.value.is_boolean()) return eErr(ExprError::Type, n.pos);
                return eOk(!r.value.get<bool>());
            }
            // '-'
            if (!r.value.is_number()) return eErr(ExprError::Type, n.pos);
            return eOk(normNum(-r.value.get<double>()));
        }
        case ExprKind::Bin:
        {
            const std::string& op = n.text;
            const ExprResult lr = evalNode(n.args[0], ctx);
            if (!lr.ok) return lr;
            const Json_de& l = lr.value;

            if (op == "&&" || op == "||")
            {
                if (!l.is_boolean()) return eErr(ExprError::Type, n.pos);
                const bool lb = l.get<bool>();
                if (op == "&&" && !lb) return eOk(false);   // short-circuit
                if (op == "||" && lb) return eOk(true);
                const ExprResult rr = evalNode(n.args[1], ctx);
                if (!rr.ok) return rr;
                if (!rr.value.is_boolean()) return eErr(ExprError::Type, n.pos);
                return eOk(rr.value.get<bool>());
            }

            const ExprResult rr = evalNode(n.args[1], ctx);
            if (!rr.ok) return rr;
            const Json_de& r = rr.value;

            if (op == "==" || op == "!=")
            {
                bool eq;
                if (l.is_null() || r.is_null())
                {
                    eq = l.is_null() && r.is_null();  // x == null is legal
                }
                else
                {
                    if (typeOf(l) != typeOf(r))
                        return eErr(ExprError::Type, n.pos);
                    const int dr = deepEq(l, r, 0);
                    if (dr < 0) return eErr(ExprError::Limit, n.pos);
                    eq = dr == 1;
                }
                return eOk(op == "==" ? eq : !eq);
            }

            const EType tl = typeOf(l), tr = typeOf(r);
            if (op == "<" || op == "<=" || op == ">" || op == ">=")
            {
                if (tl != tr) return eErr(ExprError::Type, n.pos);
                int c;
                if (tl == EType::Number)
                {
                    const double ln = l.get<double>(), rn = r.get<double>();
                    c = ln < rn ? -1 : (ln > rn ? 1 : 0);
                }
                else if (tl == EType::String)
                {
                    // std::string::compare = unsigned byte order =
                    // UTF-8 code-point order - the TS twin compares
                    // code points explicitly (EXPR.md §8)
                    c = l.get_ref<const std::string&>().compare(
                            r.get_ref<const std::string&>());
                }
                else
                {
                    return eErr(ExprError::Type, n.pos);
                }
                if (op == "<")  return eOk(c < 0);
                if (op == "<=") return eOk(c <= 0);
                if (op == ">")  return eOk(c > 0);
                return eOk(c >= 0);
            }

            // + - * / % : numbers only
            if (tl != EType::Number || tr != EType::Number)
                return eErr(ExprError::Type, n.pos);
            const double ln = l.get<double>(), rn = r.get<double>();
            double v;
            if (op == "+")      v = ln + rn;
            else if (op == "-") v = ln - rn;
            else if (op == "*") v = ln * rn;
            else if (op == "/")
            {
                if (rn == 0.0) return eErr(ExprError::DivZero, n.pos);
                v = ln / rn;
            }
            else /* '%' */
            {
                if (rn == 0.0) return eErr(ExprError::DivZero, n.pos);
                v = std::fmod(ln, rn);
            }
            if (!std::isfinite(v)) return eErr(ExprError::Overflow, n.pos);
            return eOk(normNum(v));
        }
        case ExprKind::Call:
        {
            ExprBuiltinDef geoDef;
            const ExprBuiltinDef* def = findBuiltin(n.text, geoDef);
            if (def == nullptr) return eErr(ExprError::UnknownFunction, n.pos);
            std::vector<Json_de> args;
            args.reserve(n.args.size());
            for (const auto& c : n.args)
            {
                const ExprResult r = evalNode(c, ctx);
                if (!r.ok) return r;
                args.push_back(r.value);
            }
            if ((int) args.size() < def->min_args ||
                (int) args.size() > def->max_args)
                return eErr(ExprError::Arity, n.pos);
            if (def->ctx_fn != nullptr) return def->ctx_fn(args, n.pos, ctx);
            return def->fn(args, n.pos);
        }
        default:
            return eErr(ExprError::Internal, n.pos);
    }
}


ExprResult de::expr::eval (const ExprNode& ast, const Json_de& ctx) noexcept
{
    try
    {
        return evalNode(ast, ctx);
    }
    catch (...)
    {
        ExprResult r;
        r.error = "internal";
        r.path = "src:0";
        return r;
    }
}
