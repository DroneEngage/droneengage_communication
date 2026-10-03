/**
 * @file ev_cover.cpp
 * @brief P4F-03: CEvCover - per-source fact coverage as merged fq ranges.
 */

#include "ev_cover.hpp"

using namespace de::mission_supervisor::bus;


bool CEvCover::add (const std::string& src, const int64_t fq)
{
    if (src.empty() || fq < 1) return false;
    std::vector<EvRange>& v = m_coverage_ranges[src];
    // ranges are sorted by lo and disjoint; v[i] is the first range that
    // could cover or touch fq
    size_t i = 0;
    while (i < v.size() && v[i].second < fq - 1) ++i;
    if (i < v.size() && v[i].first <= fq && fq <= v[i].second)
        return false;                           // already covered
    if (i < v.size() && v[i].second == fq - 1)
    {
        // left-adjacent: extend it, and bridge a right-adjacent range
        v[i].second = fq;
        if (i + 1 < v.size() && v[i + 1].first == fq + 1)
        {
            v[i].second = v[i + 1].second;
            v.erase(v.begin() + (long) i + 1);
        }
    }
    else if (i < v.size() && v[i].first == fq + 1)
    {
        v[i].first = fq;                        // right-adjacent
    }
    else
    {
        v.insert(v.begin() + (long) i, {fq, fq});
    }
    ++m_generation;
    return true;
}


bool CEvCover::contains (const std::string& src, const int64_t fq) const
{
    const auto it = m_coverage_ranges.find(src);
    if (it == m_coverage_ranges.end()) return false;
    for (const EvRange& r : it->second)
    {
        if (fq < r.first) return false;         // ranges are sorted
        if (fq <= r.second) return true;
    }
    return false;
}


int64_t CEvCover::count () const
{
    int64_t n = 0;
    for (const auto& kv : m_coverage_ranges)
        for (const EvRange& r : kv.second)
            n += r.second - r.first + 1;
    return n;
}


std::string CEvCover::encodeMap (const EvCoverMap& m)
{
    // "src:lo-hi,lo-hi;src2:..." - a singleton range is "n"
    std::string out;
    for (const auto& kv : m)
    {
        if (kv.second.empty()) continue;
        if (!out.empty()) out += ';';
        out += kv.first;
        out += ':';
        bool first = true;
        for (const EvRange& r : kv.second)
        {
            if (!first) out += ',';
            first = false;
            out += std::to_string(r.first);
            if (r.second != r.first)
            {
                out += '-';
                out += std::to_string(r.second);
            }
        }
    }
    return out;
}


std::string CEvCover::encode () const
{
    return encodeMap(m_coverage_ranges);
}


std::string CEvCover::digest () const
{
    if (m_digest_generation != m_generation || m_cached_digest.empty())
    {
        const std::string text = encode();
        m_cached_digest = digest_fn ? digest_fn(text) : text;
        m_digest_generation = m_generation;
    }
    return m_cached_digest;
}


Json_de CEvCover::haveJson () const
{
    Json_de have = Json_de::object();
    for (const auto& kv : m_coverage_ranges)
    {
        Json_de ranges = Json_de::array();
        for (const EvRange& r : kv.second)
            ranges.push_back({r.first, r.second});
        have[kv.first] = std::move(ranges);
    }
    return have;
}


std::vector<int64_t> CEvCover::missing (const std::string& src,
    const std::vector<EvRange>& have_ranges) const
{
    std::vector<int64_t> out;
    const auto it = m_coverage_ranges.find(src);
    if (it == m_coverage_ranges.end()) return out;
    size_t h = 0;
    for (const EvRange& r : it->second)
        for (int64_t fq = r.first; fq <= r.second; ++fq)
        {
            while (h < have_ranges.size() && have_ranges[h].second < fq) ++h;
            if (h < have_ranges.size() &&
                fq >= have_ranges[h].first && fq <= have_ranges[h].second)
                continue;                       // the requester has it
            out.push_back(fq);
        }
    return out;
}


bool CEvCover::parseHave (const Json_de& have, EvCoverMap& out)
{
    out.clear();
    if (!have.is_object()) return false;
    for (auto it = have.begin(); it != have.end(); ++it)
    {
        if (!it.value().is_array()) return false;
        std::vector<EvRange> ranges;
        int64_t prev = 0;
        for (const Json_de& jr : it.value())
        {
            if (!jr.is_array() || jr.size() != 2 ||
                !jr[0].is_number() || !jr[1].is_number())
                return false;
            const int64_t lo = jr[0].get<int64_t>();
            const int64_t hi = jr[1].get<int64_t>();
            if (lo < 1 || hi < lo || lo <= prev) return false;
            prev = hi;
            ranges.push_back({lo, hi});
        }
        if (!ranges.empty()) out[it.key()] = std::move(ranges);
    }
    return true;
}
