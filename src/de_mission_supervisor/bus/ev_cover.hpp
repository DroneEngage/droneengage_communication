#ifndef EV_COVER_H_
#define EV_COVER_H_

/**
 * @file ev_cover.hpp
 * @brief P4F-03: CEvCover - per-source fact coverage as merged fq ranges.
 *
 * cover[src] = the disjoint fq ranges of the facts this unit holds. The
 * canonical text is "src:lo-hi,lo-hi;src2:..." (sources sorted, ranges
 * merged and sorted; a singleton range is written "n"); the roster "fx"
 * digest is the first 16 hex of SHA-256 over that text - every node that
 * holds the same facts produces the same digest whatever the arrival
 * order. "have" maps (sys.facts.req) round-trip through the same range
 * form: {"<src>": [[lo,hi], ...]}.
 *
 * Pure: no sockets, no globals, no supervisor types. The hash is
 * injected (digest_fn) so the bus stays crypto-free; the supervisor
 * wires svSha256Hex.
 */

#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "../../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{
namespace bus
{

/// one inclusive fq range
using EvRange = std::pair<int64_t, int64_t>;
/// src -> sorted disjoint ranges
using EvCoverMap = std::map<std::string, std::vector<EvRange>>;

class CEvCover
{
    public:
        /// record that (src, fq) is held; true when it was new
        bool add (const std::string& src, const int64_t fq);
        bool contains (const std::string& src, const int64_t fq) const;
        /// the facts held across all sources (roster "fn")
        int64_t count () const;
        /// canonical "src:lo-hi,lo-hi;src2:..." text (digest input)
        std::string encode () const;
        /// 16-hex digest over encode(); cached until the next add
        std::string digest () const;
        /// {"<src>": [[lo,hi], ...]} - the sys.facts.req "have" payload
        Json_de haveJson () const;
        /// the fq values of `src` we hold that `have_ranges` lacks
        /// (fq order) - the responder's send list for one source
        std::vector<int64_t> missing (const std::string& src,
                                      const std::vector<EvRange>& have_ranges)
                                      const;
        /// parse a "have" object; false on a malformed entry
        static bool parseHave (const Json_de& have, EvCoverMap& out);
        /// canonical text of an arbitrary cover map (fixture vectors)
        static std::string encodeMap (const EvCoverMap& m);
        /// the raw range map (read-only)
        const EvCoverMap& map () const { return m_coverage_ranges; }

        void clear () { m_coverage_ranges.clear(); ++m_generation; }
        /// bumps on every add/clear (digest-cache key for callers)
        uint64_t generation () const { return m_generation; }
        /// sha256(encode()) -> full hex; the caller slices 16 chars.
        /// Without it digest() is the encode() text (tests may inject a
        /// cheap stable hasher).
        std::function<std::string (const std::string&)> digest_fn;

    private:
        EvCoverMap m_coverage_ranges;
        uint64_t   m_generation = 0;
        mutable uint64_t   m_digest_generation = 0;
        mutable std::string m_cached_digest;
};

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_COVER_H_
