#ifndef DE_EXPR_H_
#define DE_EXPR_H_

/**
 * @file de_expr.hpp
 * @brief P4B-02 — DE-EXPR/1: the DE expression language (pure,
 * deterministic, no exceptions escape).
 *
 * A tiny, safe expression language for `${…}` values in de.operation/2
 * documents (Phase 4B): no loops, no user functions, no side effects,
 * bounded size/depth. Hand-written recursive descent - no eval, no
 * regex-engine parsing.
 *
 * TS twin: droneengage_webclient_react src/js/core/mission/expr/expr.ts
 * Spec:    droneengage_webclient_react src/js/core/mission/EXPR.md
 * Both are pinned by the shared conformance vectors
 *   src/js/core/mission/test/__fixtures__/expr_vectors.json
 * (synced here to src/test/fixtures/ by sync_fixtures.sh). The two must
 * agree line-for-line: same error codes, same round-half-even, same -0
 * normalization, code-point (UTF-8 byte) string order.
 *
 * Pure helpers - no sockets, no globals, no plog. Every failure is a
 * result: {ok:false, error:<code>, path:"src:<offset>"}.
 */

#include <string>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace expr
{

/// limits (EXPR.md §4). The source cap is in UTF-8 BYTES so both
/// languages measure the identical quantity (std::string::size()).
constexpr size_t EXPR_MAX_SRC_BYTES = 512;
constexpr int    EXPR_MAX_DEPTH = 32;
constexpr size_t EXPR_MAX_NODES = 256;
constexpr size_t EXPR_MAX_ARGS = 16;
/// deep-equality recursion bound (eval side)
constexpr int    EXPR_MAX_EQ_DEPTH = 64;

/// the closed DE-EXPR/1 error-code set (EXPR.md §6)
enum class ExprError
{
    Length, Syntax, Depth, Nodes, Args,
    Type, DivZero, Overflow, Domain, Arity,
    UnknownFunction, NotImplemented, Limit, Internal
};

/// code -> the wire string used in results and vectors
const char* exprErrorName (ExprError e);

enum class ExprKind
{
    Num, Str, Bool, Null, Name,
    Arr, Member, Index, Un, Bin, Call
};

/// one AST node. `pos` is the 0-based source offset (error paths).
/// `depth` = 1 + deepest child, assigned at parse.
struct ExprNode
{
    ExprKind kind = ExprKind::Null;
    size_t   pos = 0;
    double   num = 0;                   // Num literal
    bool     boolean = false;           // Bool literal
    std::string text;                   // Str value, Name, member key,
                                        // call name, operator
    long     index = 0;                 // Index literal
    /// children: un [x] . bin [l,r] . arr items . call args .
    /// member/index [obj]
    std::vector<ExprNode> args;
    int      depth = 1;
};

struct ExprParseResult
{
    bool        ok = false;
    ExprNode    ast;                    // root node when ok
    std::string error;                  // exprErrorName code when !ok
    std::string path;                   // "src:<offset>"
};

struct ExprResult
{
    bool        ok = false;
    Json_de     value = Json_de(nullptr); // eval result when ok
    std::string error;                  // code when !ok
    std::string path;
};

/// a built-in function implementation: (evaluated args, call pos)
typedef ExprResult (*ExprBuiltinFn) (const std::vector<Json_de>& args,
                                     size_t pos);
/// a context-aware built-in implementation: (evaluated args, call pos, ctx).
/// MP-0520 world queries read facts already present in ctx; they never
/// access anything outside it. `fn` and `ctx_fn` are mutually exclusive.
typedef ExprResult (*ExprBuiltinCtxFn) (const std::vector<Json_de>& args,
                                        size_t pos, const Json_de& ctx);

struct ExprBuiltinDef
{
    int min_args = 0;
    int max_args = 0;
    ExprBuiltinFn fn = nullptr;
    ExprBuiltinCtxFn ctx_fn = nullptr;
};

/// parse the inner text of a `${…}` field into an AST; never throws
ExprParseResult parse (const std::string& src) noexcept;

/// evaluate an AST against a context object; never throws
ExprResult eval (const ExprNode& ast, const Json_de& ctx) noexcept;

/// sorted unique context roots the expression reads (bare identifiers)
std::vector<std::string> roots (const ExprNode& ast);

/// the `${…}` surface form (EXPR.md §1): a string that starts with
/// "${" and ends with "}"
bool isExpr (const Json_de& v);

}
}

#endif
