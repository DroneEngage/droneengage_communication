/**
 * @file test_wm_core.cpp
 * @brief standalone conformance test for the P4A-08 world model core
 * (wm_core): the shared vectors in fixtures/wm_vectors.json pin the
 * identical table the TS twin (webclient worldModel.ts) must produce.
 *
 * Also exercises order independence: detections/decisions are fed in
 * shuffled orders and must yield the identical table + digest.
 *
 * Refresh the fixture with ./sync_fixtures.sh after the TS vectors
 * change.
 *
 * Build & run:  make -C src/test wm-core   &&   ./src/test/test_wm_core
 */
#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <map>
#include <iostream>
#include <openssl/evp.h>
#include <sstream>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_mission_supervisor/world/wm_core.hpp"
#include "../de_mission_supervisor/world/wm_model.hpp"

using namespace de::mission_supervisor::world;
using Json = nlohmann::json;

static int g_failures = 0;

#define CHECK_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "CHECK FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            ++g_failures; \
        } \
    } while(0)

#define CHECK_EQ(val1, val2) CHECK_TRUE((val1) == (val2))

static bool nearEq (const double a, const double b, const double eps)
{
    return std::fabs(a - b) <= eps;
}

static std::string sha256_16 (const std::string& bytes)
{
    unsigned char digest[EVP_MAX_MD_SIZE] = {0};
    unsigned int len = 0;
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr);
    EVP_DigestUpdate(ctx, bytes.data(), bytes.size());
    EVP_DigestFinal_ex(ctx, digest, &len);
    EVP_MD_CTX_free(ctx);
    std::ostringstream hex;
    for (unsigned int i = 0; i < len; ++i)
    {
        char b[3];
        std::snprintf(b, sizeof(b), "%02x", digest[i]);
        hex << b;
    }
    return hex.str().substr(0, 16);
}


static WmDetection parseDet (const Json& j)
{
    WmDetection d;
    d.id  = j.value("id", "");
    d.target_class = j.value("cls", "");
    d.fleet_ms     = j.value("t", 0.0);
    d.lat = j["pos"][0].get<double>();
    d.lng = j["pos"][1].get<double>();
    d.uncertainty_m = j.value("unc_m", WM_DEFAULT_UNC_M);
    d.confidence    = j.value("conf", WM_DEFAULT_CONF);
    d.source_party  = j.value("src", "");
    // MP-0216: trk accepts a string or an integer, normalised to string
    if (j.contains("trk"))
    {
        if (j["trk"].is_string()) d.trk = j["trk"].get<std::string>();
        else if (j["trk"].is_number_integer())
            d.trk = std::to_string(j["trk"].get<int64_t>());
    }
    d.origin_ms     = j.value("origin", (int64_t) 0);
    return d;
}

static WmDecision parseDec (const Json& j)
{
    WmDecision d;
    d.target_ref = j.value("tid_ref", "");
    wmStateParse(j.value("st", "candidate"), d.state);
    d.fleet_ms   = j.value("t", 0.0);
    d.author_party = j.value("by", "");
    d.author_sequence = j.value("q", (int64_t) 0);
    return d;
}

static WmServesMark parseServes (const Json& j)
{
    WmServesMark mark;
    mark.id = j.value("id", "");
    mark.target_ref = j.value("tid_ref", "");
    mark.fleet_ms = j.value("t", 0.0);
    mark.source_party = j.value("src", "");
    mark.fact_sequence = j.value("seq", (int64_t) 0);
    return mark;
}


static void checkTargets (const std::vector<WmTarget>& actual,
                          const Json& expected)
{
    CHECK_EQ(actual.size(), expected.size());
    const size_t n = std::min(actual.size(), expected.size());
    for (size_t i = 0; i < n; ++i)
    {
        const WmTarget& a = actual[i];
        const Json& e = expected[i];
        CHECK_EQ(a.target_id, e.value("tid", ""));
        CHECK_EQ(a.target_class, e.value("cls", ""));
        CHECK_EQ(wmStateName(a.state), e.value("st", ""));
        CHECK_TRUE(nearEq(a.lat, e["pos"][0].get<double>(), 2e-7));
        CHECK_TRUE(nearEq(a.lng, e["pos"][1].get<double>(), 2e-7));
        CHECK_TRUE(nearEq(a.uncertainty_m, e.value("unc_m", 0.0), 1e-4));
        CHECK_TRUE(nearEq(a.confidence, e.value("conf", 0.0), 1e-4));
        std::vector<std::string> em, es;
        for (const auto& m : e["members"]) em.push_back(m.get<std::string>());
        for (const auto& s : e["srcs"]) es.push_back(s.get<std::string>());
        std::sort(em.begin(), em.end());
        std::sort(es.begin(), es.end());
        std::vector<std::string> am = a.member_detection_ids,
                                 as = a.member_sources;
        std::sort(am.begin(), am.end());
        std::sort(as.begin(), as.end());
        CHECK_TRUE(am == em);
        CHECK_TRUE(as == es);
        if (e.contains("state_by"))
            CHECK_EQ(a.state_by, e.value("state_by", ""));
        if (e.contains("veto_clock"))
            CHECK_EQ(a.veto_clock, e.value("veto_clock", ""));
    }
}

// deterministic shuffle - a simple LCG, same order every run
template <typename T>
static std::vector<T> shuffled (const std::vector<T>& in, unsigned seed)
{
    std::vector<T> out = in;
    for (size_t i = out.size(); i > 1; --i)
    {
        seed = seed * 1103515245u + 12345u;
        const size_t j = seed % i;
        std::swap(out[i - 1], out[j]);
    }
    return out;
}



// ------------------------------------------------- P4A-08 review fixes

static WmDetection mkDet (const std::string& id, const double t,
                          const double lat, const double lng,
                          const double unc = 10, const std::string& cls = "fire",
                          const std::string& src = "u1",
                          const std::string& trk = "")
{
    return WmDetection{id, cls, t, lat, lng, unc, 0.5, src, trk};
}

// the all-pairs reference the grid must reproduce exactly
static std::vector<std::vector<std::string>> bruteClusters (
        const std::vector<WmDetection>& dets, const WmConfig& cfg)
{
    const size_t n = dets.size();
    std::vector<size_t> par(n);
    for (size_t i = 0; i < n; ++i) par[i] = i;
    std::function<size_t (size_t)> find = [&] (size_t i)
    { return par[i] == i ? i : (par[i] = find(par[i])); };
    for (size_t i = 0; i < n; ++i)
        for (size_t j = i + 1; j < n; ++j)
        {
            if (dets[i].target_class != dets[j].target_class) continue;
            // MP-0216: same (src, trk) unions regardless of distance;
            // a distance edge between two different keys is refused
            if (!dets[i].trk.empty() && !dets[j].trk.empty())
            {
                if (dets[i].trk == dets[j].trk &&
                    dets[i].source_party == dets[j].source_party)
                    par[find(i)] = find(j);
                continue;
            }
            const double reach = std::max(cfg.merge_min_m,
                                          dets[i].uncertainty_m +
                                          dets[j].uncertainty_m);
            if (wmDistM(dets[i].lat, dets[i].lng, dets[j].lat, dets[j].lng) <= reach)
                par[find(i)] = find(j);
        }
    std::map<size_t, std::vector<std::string>> comp;
    for (size_t i = 0; i < n; ++i) comp[find(i)].push_back(dets[i].id);
    std::vector<std::vector<std::string>> out;
    for (auto& kv : comp) { std::sort(kv.second.begin(), kv.second.end()); out.push_back(kv.second); }
    std::sort(out.begin(), out.end());
    return out;
}

static int runReviewCases (const WmConfig& cfg)
{
    int passed = 0;
    const auto done = [&] (const int before, const char* name)
    {
        if (g_failures == before) ++passed;
        else std::cerr << "  ^ in case: " << name << std::endl;
    };

    // W1: t = 0 (no fleet time) sorts last - it never takes the tid
    {
        const int before = g_failures;
        const auto t = wmCompute({mkDet("b", 2000, 31, 35),
                                  mkDet("a", 0, 31, 35.00005)}, {}, cfg);
        CHECK_EQ(t.size(), (size_t) 1);
        if (!t.empty()) CHECK_EQ(t[0].target_id, "b");
        done(before, "t=0 never steals the tid");
    }

    // W1: a late detection with an earlier (t, id) re-keys the target -
    // an update carrying the old tid, never a second target_new
    {
        const int before = g_failures;
        const auto prev = wmCompute({mkDet("b", 2000, 31, 35)}, {}, cfg);
        const auto next = wmCompute({mkDet("b", 2000, 31, 35),
                                     mkDet("a", 1000, 31, 35.00005)}, {}, cfg);
        const WmDiff d = wmDiff(prev, next);
        CHECK_TRUE(d.added.empty());
        CHECK_EQ(d.updated.size(), (size_t) 1);
        CHECK_EQ(next[0].target_id, "a");
        CHECK_TRUE(d.previous_target_ids.count("a") == 1);
        if (d.previous_target_ids.count("a"))
            CHECK_TRUE(d.previous_target_ids.at("a") ==
                       std::vector<std::string>{"b"});
        CHECK_TRUE(d.removed == std::vector<std::string>{"b"});
        done(before, "re-key is an update with prev");
    }

    // W1/W2: a bridging detection merges two targets - one update naming
    // the absorbed tid; the state compares against the kept target
    {
        const int before = g_failures;
        std::vector<WmDetection> two = {mkDet("a", 1000, 31, 35),
                                        mkDet("c", 3000, 31, 35.0004)};
        std::vector<WmDecision> decs = {{"c", WmState::Confirmed, 5, "g"}};
        const auto prev = wmCompute(two, decs, cfg);
        CHECK_EQ(prev.size(), (size_t) 2);
        two.push_back(mkDet("b", 2000, 31, 35.0002));
        const auto next = wmCompute(two, decs, cfg);
        CHECK_EQ(next.size(), (size_t) 1);
        const WmDiff d = wmDiff(prev, next);
        CHECK_TRUE(d.added.empty());
        CHECK_EQ(d.updated.size(), (size_t) 1);
        CHECK_TRUE(d.previous_target_ids.count("a") &&
                   d.previous_target_ids.at("a") ==
                   std::vector<std::string>{"c"});
        // the confirm on member c now holds for the merged target a
        CHECK_EQ(d.stateChanged.size(), (size_t) 1);
        if (!next.empty())
            CHECK_TRUE(next[0].state == WmState::Confirmed);
        done(before, "merge names the absorbed tid");
    }

    // W4: the grid finds exactly the all-pairs components (mixed unc,
    // incl. huge radius_m, two classes, high latitude)
    {
        const int before = g_failures;
        unsigned seed = 12345;
        const auto rnd = [&seed] ()
        { seed = seed * 1103515245u + 12345u; return (seed >> 8) / 16777216.0; };
        for (int round = 0; round < 6; ++round)
        {
            const double lat0 = round < 3 ? 31.0 : 64.0;
            std::vector<WmDetection> dets;
            for (int i = 0; i < 400; ++i)
            {
                const double r = rnd();
                const double unc = r < 0.05 ? 400 : (r < 0.3 ? 50 : 3 + rnd() * 20);
                // MP-0216: some detections carry a track id - same-key
                // unions jump the distance test, different keys refuse it
                const std::string trk =
                    rnd() < 0.4 ? "t" + std::to_string(i % 9) : "";
                dets.push_back(mkDet("d" + std::to_string(i), 1 + i,
                                     lat0 + rnd() * 0.02, 35 + rnd() * 0.02,
                                     unc, rnd() < 0.5 ? "fire" : "person",
                                     "u1", trk));
            }
            const auto t = wmCompute(dets, {}, cfg);
            std::vector<std::vector<std::string>> got;
            for (const auto& x : t)
            {
                std::vector<std::string> m = x.member_detection_ids;
                std::sort(m.begin(), m.end());
                got.push_back(m);
            }
            std::sort(got.begin(), got.end());
            CHECK_TRUE(got == bruteClusters(dets, cfg));
        }
        done(before, "grid == all pairs");
    }

    // W4: the cap converges - two nodes fed the same detections in
    // different orders (recomputing after each) keep the same set and
    // reach the same digest
    {
        const int before = g_failures;
        std::vector<WmDetection> all;
        for (int i = 0; i < 300; ++i)
            all.push_back(mkDet("k" + std::to_string(i), 1000 + (i * 37) % 300,
                                31 + (i % 17) * 0.001, 35 + (i % 13) * 0.001));
        CWorldModel a, b;
        a.setCap(100); b.setCap(100);
        a.noteDecision({"k5", WmState::Dismissed, 9, "g"});
        b.noteDecision({"k5", WmState::Dismissed, 9, "g"});
        for (const auto& d : all) { a.noteDetection(d); a.recompute(); }
        for (auto it = all.rbegin(); it != all.rend(); ++it)
        { b.noteDetection(*it); b.recompute(); }
        CHECK_EQ(a.detectionCount(), (size_t) 100);
        CHECK_EQ(a.digestInput(), b.digestInput());
        // a capped id resent late is refused (no oscillation)
        CHECK_TRUE(!a.noteDetection(all[0]) || a.detectionCount() == 100);
        done(before, "cap converges across arrival orders");
    }

    // W4: a decision on a capped-away tid still holds - the dismissed
    // target never comes back as a fresh candidate
    {
        const int before = g_failures;
        CWorldModel m;
        m.setCap(3);
        m.noteDetection(mkDet("old", 1000, 31, 35));
        m.recompute();
        m.noteDecision({"old", WmState::Dismissed, 9, "g"});
        m.recompute();
        for (int i = 0; i < 3; ++i)
        {
            m.noteDetection(mkDet("n" + std::to_string(i), 2000 + i,
                                  31, 35.00002 * (1 + i * 1e-7)));
            m.recompute();
        }
        CHECK_EQ(m.tombstoneCount(), (size_t) 1);
        CHECK_EQ(m.targets().size(), (size_t) 1);
        if (!m.targets().empty())
        {
            CHECK_TRUE(m.targets()[0].state == WmState::Dismissed);
            CHECK_EQ(m.targets()[0].target_id, "n0");
        }
        CHECK_TRUE(!m.noteDetection(mkDet("old", 1000, 31, 35)));
        // tombstones survive the run file
        CWorldModel r;
        r.setCap(3);
        r.restoreJson(m.toJson());
        CHECK_EQ(r.digestInput(), m.digestInput());
        CHECK_TRUE(!r.noteDetection(mkDet("old", 1000, 31, 35)));
        done(before, "decision survives the cap");
    }
    // W5: a payload "class" that differs from the declared one is not a
    // detection of this target; no "class" counts as before
    {
        const int before = g_failures;
        WmDetection d;
        CHECK_TRUE(!wmDetectionFromEvent(Json{{"pos", {31, 35}}, {"class", "car"}},
                                         "e1", "u1", 1, "person", d));
        CHECK_TRUE(wmDetectionFromEvent(Json{{"pos", {31, 35}}, {"class", "person"}},
                                        "e2", "u1", 1, "person", d));
        CHECK_TRUE(wmDetectionFromEvent(Json{{"pos", {31, 35}}, {"radius_m", 400}},
                                        "e3", "u1", 1, "sdr", d));
        CHECK_TRUE(nearEq(d.uncertainty_m, 400, 1e-9));
        done(before, "payload class filter");
    }

    // W6: equal t (a GCS without fleet time stamps 0) - that author's
    // own sequence q orders its decisions: confirm, then dismiss, then
    // re-confirm ends confirmed, in any arrival order
    {
        const int before = g_failures;
        const std::vector<WmDetection> dets = {mkDet("a", 1000, 31, 35)};
        std::vector<WmDecision> decs = {
            {"a", WmState::Confirmed, 0, "g", 1},
            {"a", WmState::Dismissed, 0, "g", 2},
            {"a", WmState::Confirmed, 0, "g", 3},
        };
        for (unsigned seed = 1; seed <= 6; ++seed)
        {
            const auto t = wmCompute(dets, shuffled(decs, seed), cfg);
            CHECK_TRUE(!t.empty() && t[0].state == WmState::Confirmed);
        }
        done(before, "decision sequence q");
    }

    // W8: the log records rebuild the exact state (compaction/replay)
    {
        const int before = g_failures;
        CWorldModel m;
        m.setCap(2);
        m.noteDetection(mkDet("a", 1000, 31, 35));
        m.noteDetection(mkDet("b", 2000, 31, 35.00002));
        m.noteDetection(mkDet("c", 3000, 31, 35.00004));
        m.noteDecision({"a", WmState::Dismissed, 5, "g", 1});
        m.recompute();
        CWorldModel r;
        r.setCap(2);
        for (const Json& rec : m.logRecords())
        {
            const std::string k = rec.value("k", "");
            WmDetection d;
            WmDecision o;
            if (k == "d" && CWorldModel::detectionFromJson(rec, d)) r.noteDetection(d);
            else if (k == "t" && CWorldModel::detectionFromJson(rec, d)) r.restoreTombstone(d);
            else if (k == "o" && CWorldModel::decisionFromJson(rec, o)) r.noteDecision(o);
        }
        r.recompute();
        CHECK_EQ(r.digestInput(), m.digestInput());
        CHECK_EQ(r.tombstoneCount(), (size_t) 1);
        CHECK_TRUE(!r.targets().empty() &&
                   r.targets()[0].state == WmState::Dismissed);
        done(before, "log records replay");
    }

    // DE-0006: an under-converged cluster is coarse and reports the
    // floored unc; a cluster of >=N members spanning >=T fleet seconds
    // is converged and reports the fused unc
    {
        const int before = g_failures;
        WmConfig floored = cfg;
        floored.coarse_unc_m = WM_COARSE_UNC_M;
        // two same-src detections 10 m apart, unc 5 each, span 1 s:
        // fused unc ~3.5 - looks tight, centre unproven
        const auto t = wmCompute({mkDet("a", 1000, 31, 35, 5),
                                  mkDet("b", 2000, 31, 35.0001, 5)},
                                 {}, floored);
        CHECK_EQ(t.size(), (size_t) 1);
        if (!t.empty())
        {
            CHECK_TRUE(t[0].coarse);
            CHECK_TRUE(nearEq(t[0].uncertainty_m, WM_COARSE_UNC_M, 1e-9));
        }
        // three detections over 60 s of fleet time: converged, raw unc
        const auto c2 = wmCompute({mkDet("a", 1000, 31, 35, 5),
                                   mkDet("b", 30000, 31, 35.00005, 5),
                                   mkDet("c", 61000, 31, 35.0001, 5)},
                                  {}, floored);
        CHECK_EQ(c2.size(), (size_t) 1);
        if (!c2.empty())
        {
            CHECK_TRUE(!c2[0].coarse);
            CHECK_TRUE(c2[0].uncertainty_m < WM_COARSE_UNC_M);
        }
        // >=N members but no fleet-time span: still coarse
        const auto c3 = wmCompute({mkDet("a", 0, 31, 35, 5),
                                   mkDet("b", 0, 31, 35.00005, 5),
                                   mkDet("c", 0, 31, 35.0001, 5)},
                                  {}, floored);
        if (!c3.empty()) CHECK_TRUE(c3[0].coarse);
        // >=N members but span under T: still coarse
        const auto c4 = wmCompute({mkDet("a", 1000, 31, 35, 5),
                                   mkDet("b", 2000, 31, 35.00005, 5),
                                   mkDet("c", 3000, 31, 35.0001, 5)},
                                  {}, floored);
        if (!c4.empty()) CHECK_TRUE(c4[0].coarse);
        done(before, "coarse until converged");
    }

    // DE-0006: the coarse floor lifts on its own - a converged table
    // reports the smaller unc through an update, not silently
    {
        const int before = g_failures;
        WmConfig floored = cfg;
        floored.coarse_unc_m = WM_COARSE_UNC_M;
        const auto prev = wmCompute({mkDet("a", 1000, 31, 35, 5),
                                     mkDet("b", 2000, 31, 35.00005, 5)},
                                    {}, floored);
        const auto next = wmCompute({mkDet("a", 1000, 31, 35, 5),
                                     mkDet("b", 2000, 31, 35.00005, 5),
                                     mkDet("c", 61000, 31, 35.0001, 5)},
                                    {}, floored);
        CHECK_TRUE(!prev.empty() && prev[0].coarse);
        CHECK_TRUE(!next.empty() && !next[0].coarse);
        const WmDiff d = wmDiff(prev, next);
        CHECK_EQ(d.updated.size(), (size_t) 1);
        done(before, "floor lift emits an update");
    }

    // DE-0006: region eval around a deliberately wrong first estimate -
    // the searcher floor is max(300, 3*unc); with the fused unc
    // collapsed the truth falls outside the square, with the coarse
    // floor it stays inside
    {
        const int before = g_failures;
        // truth at (31, 35); the biased first estimate sits ~390 m
        // east of it (the p4b10_e_loss30 case) with a tight fused unc
        const double off_deg = 390.0 /
            (std::cos(31.0 * M_PI / 180.0) * WM_EARTH_R_M) * 180.0 / M_PI;
        WmConfig floored = cfg;
        floored.coarse_unc_m = WM_COARSE_UNC_M;
        const auto t = wmCompute({mkDet("a", 1000, 31, 35 + off_deg, 5),
                                  mkDet("b", 2000, 31, 35.00005 + off_deg, 5)},
                                 {}, floored);
        CHECK_EQ(t.size(), (size_t) 1);
        if (!t.empty())
        {
            CHECK_TRUE(t[0].coarse);
            const double side = std::max(300.0, 3.0 * t[0].uncertainty_m);
            const double err = wmDistM(t[0].lat, t[0].lng, 31.0, 35.0);
            CHECK_TRUE(err > 300.0);          // deliberately far off
            CHECK_TRUE(err < side / 2.0);     // truth inside the square
        }
        // the same estimate without the floor loses it
        WmConfig raw = floored;
        raw.coarse_unc_m = 0;
        const auto r = wmCompute({mkDet("a", 1000, 31, 35 + off_deg, 5),
                                  mkDet("b", 2000, 31, 35.00005 + off_deg, 5)},
                                 {}, raw);
        CHECK_EQ(r.size(), (size_t) 1);
        if (!r.empty())
        {
            const double side = std::max(300.0, 3.0 * r[0].uncertainty_m);
            const double err = wmDistM(r[0].lat, r[0].lng, 31.0, 35.0);
            CHECK_TRUE(err > side / 2.0);     // the old behaviour lost it
        }
        done(before, "coarse floor keeps truth in region");
    }
    return passed;
}

int main (int argc, char** argv)
{
    const char* path = argc > 1 ? argv[1] : "fixtures/wm_vectors.json";
    std::ifstream f (path);
    if (!f)
    {
        std::cerr << "cannot open " << path
                  << " (run ./sync_fixtures.sh first)" << std::endl;
        return 1;
    }
    Json vectors = Json::parse(f, nullptr, false);
    if (vectors.is_discarded())
    {
        std::cerr << "bad json in " << path << std::endl;
        return 1;
    }

    WmConfig cfg;
    cfg.merge_min_m = vectors["config"].value("merge_min_m", WM_MERGE_MIN_M);
    cfg.min_unc_m   = vectors["config"].value("min_unc_m", WM_MIN_UNC_M);
    // DE-0006: the shared vectors pin the raw fused unc_m (the TS twin
    // does not floor yet) - the coarse floor stays off unless a case
    // asks for it; the review cases below exercise it explicitly
    cfg.coarse_unc_m = vectors["config"].value("coarse_unc_m", 0.0);

    int passed = 0;
    for (const auto& c : vectors["cases"])
    {
        const std::string name = c.value("name", "?");
        std::vector<WmDetection> dets;
        std::vector<WmDecision> decs;
        for (const auto& d : c["detections"])
        {
            // a "p" entry is a raw event payload: it goes through the
            // ingest filter (B4-01: a payload "class" string that differs
            // from the declared cls drops the detection entirely)
            if (d.contains("p"))
            {
                WmDetection det;
                // B4-02: an optional "classes" entry is the declaration's
                // accepted-label list - a string payload "class" must be
                // a member; absent keeps the equality-to-target test
                std::vector<std::string> accepted;
                const std::vector<std::string>* ap = nullptr;
                if (d.contains("classes") && d["classes"].is_array())
                {
                    for (const auto& s : d["classes"])
                        if (s.is_string())
                            accepted.push_back(s.get<std::string>());
                    ap = &accepted;
                }
                if (wmDetectionFromEvent(d["p"], d.value("id", ""),
                                         d.value("src", ""),
                                         d.value("t", 0.0),
                                         d.value("cls", ""), det, ap))
                    dets.push_back(det);
            }
            else
            {
                dets.push_back(parseDet(d));
            }
        }
        for (const auto& d : c["decisions"]) decs.push_back(parseDec(d));
        std::map<std::string, WmDetection> tombs;
        if (c.contains("tombstones"))
            for (const auto& d : c["tombstones"])
            {
                const WmDetection td = parseDet(d);
                tombs[td.id] = td;
            }
        const std::map<std::string, WmDetection>* tp =
            c.contains("tombstones") ? &tombs : nullptr;
        // P4B-08: raw pkg.confirm entries (parsed like the supervisor),
        // the evaluation clock, and the serves marks
        std::map<std::string, WmPolicy> policies;
        if (c.contains("policies"))
            for (auto it = c["policies"].begin();
                 it != c["policies"].end(); ++it)
                policies[it.key()] = wmPolicyFromConfirm(it.value());
        const std::map<std::string, WmPolicy>* pp =
            c.contains("policies") ? &policies : nullptr;
        WmClock clock;
        const WmClock* cp = nullptr;
        if (c.contains("clock"))
        {
            clock.now_fleet = c["clock"].value("now_fleet", 0.0);
            clock.tq = c["clock"].value("tq", 0);
            clock.now_mono = c["clock"].value("now_mono", 0.0);
            cp = &clock;
        }
        std::vector<WmServesMark> serves;
        if (c.contains("serves"))
            for (const auto& s : c["serves"]) serves.push_back(parseServes(s));
        const std::vector<WmServesMark>* sp =
            c.contains("serves") ? &serves : nullptr;

        const int before = g_failures;
        const std::vector<WmTarget> targets =
            wmCompute(dets, decs, cfg, tp, pp, cp, sp);
        checkTargets(targets, c["expect"]["targets"]);
        const std::string digestInput = wmDigestInput(targets);
        CHECK_EQ(digestInput, c["expect"].value("digest_input", ""));
        CHECK_EQ(sha256_16(digestInput), c["expect"].value("digest", ""));

        // order independence: shuffled inputs, identical table + digest
        for (unsigned seed = 1; seed <= 8 && g_failures == before; ++seed)
        {
            const std::vector<WmServesMark> shuffledServes =
                sp ? shuffled(serves, seed * 13 + 5) : serves;
            const auto t2 = wmCompute(shuffled(dets, seed * 31 + 7),
                                      shuffled(decs, seed * 17 + 3), cfg, tp,
                                      pp, cp, sp ? &shuffledServes : nullptr);
            checkTargets(t2, c["expect"]["targets"]);
            CHECK_EQ(wmDigestInput(t2), digestInput);
        }

        if (g_failures == before) { ++passed; }
        else std::cerr << "  ^ in case: " << name << std::endl;
    }

    // hand-checked maths: equal-uncertainty pair -> midpoint, unc/√2
    {
        const int before = g_failures;
        std::vector<WmDetection> dets = {
            WmDetection{"a", "fire", 1, 31.0, 35.0, 10, 0.5, "u1"},
            WmDetection{"b", "fire", 2, 31.0, 35.0001, 10, 0.5, "u2"},
        };
        // hand-checked fusion maths wants the raw fused unc - the
        // shared vector config now pins the coarse floor (GL-0102)
        WmConfig raw = cfg;
        raw.coarse_unc_m = 0;
        const auto t = wmCompute(dets, {}, raw);
        CHECK_EQ(t.size(), (size_t) 1);
        CHECK_TRUE(nearEq(t[0].lng, 35.00005, 1e-6));
        CHECK_TRUE(nearEq(t[0].uncertainty_m,
                          10.0 / std::sqrt(2.0), 0.02));
        CHECK_TRUE(nearEq(t[0].confidence, 0.75, 1e-5));
        if (g_failures == before) ++passed;
        else std::cerr << "  ^ in case: hand-checked midpoint" << std::endl;
    }

    passed += runReviewCases(cfg);

    std::cout << (g_failures == 0 ? "PASS" : "FAIL")
              << " wm_core: " << passed << " cases, "
              << g_failures << " failed checks" << std::endl;
    return g_failures == 0 ? 0 : 1;
}
