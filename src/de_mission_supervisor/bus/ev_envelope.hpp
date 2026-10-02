#ifndef EV_ENVELOPE_H_
#define EV_ENVELOPE_H_

/**
 * @file ev_envelope.hpp
 * @brief P4A-04: the 1090 DE_EVENT envelope - build, parse, validate.
 *
 * Pure helpers - no sockets, no globals, no supervisor types. The wire
 * format is normative in
 * Tasks/mission_planner/Phase-4A-Tasks/PROTOCOL.md (section 1090); the
 * field presence rules come from the P4A-01 docblock in
 * de_databus/messages.hpp.
 */

#include <cstdint>
#include <string>

#include "../../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace mission_supervisor
{
namespace bus
{

/// a parsed (or to-be-sent) DE_EVENT envelope
struct SvEvEnvelope
{
    int         v = 0;
    std::string op;             // operation id (optional on the wire)
    std::string oh;             // operation hash "sha256:..." (P4A-02)
    std::string run;            // operation run id (F1)
    std::string id;             // uuid v4 - the dedupe key (F3)
    std::string src;            // sender party id (F6: checked vs "sd")
    std::string role;           // sender's op role (a GCS fire omits it)
    int64_t     seq = 0;        // per-(src,run) counter, starts at 1
    int64_t     t = 0;          // fleet ms (CLOCK.md T2; data only, 0=none)
    int64_t     age = 0;        // ms since the sender created the event
                                // (sender monotonic, refreshed on resend)
    int64_t     ttl_s = 0;      // seconds the event stays meaningful
    std::string n;              // event name
    Json_de     p;              // payload object
    std::string tgt;            // world-model target link (P4A-08)
    bool        ack = false;    // sender wants acks (P4A-05)
    // P4F-03 sticky facts: st==1 marks a fact (never TTL-expires, deduped
    // by the fact store, fq = per-(src,run) fact sequence). rl names the
    // relaying party on a fact replay - present only on replays.
    int         st = 0;
    int64_t     fq = 0;
    std::string rl;

    /// the wire "ms" object (PROTOCOL.md section 1090)
    Json_de toJson () const;
};

/// parse + validate "ms": v==1, run/id/src/n non-empty strings, seq>=1,
/// ttl>0, age>=0. `why` carries a short drop reason on false.
bool evEnvelopeParse (const Json_de& ms, SvEvEnvelope& out,
                      std::string& why);

/// CLOCK.md T1 age-based expiry, no wall clock: the receiver stores
/// (age, rx_mono) at receive; the event is dead once
/// age + (now_mono - rx_mono) > ttl_s*1000.
bool evEnvelopeExpired (const SvEvEnvelope& e, const int64_t rx_mono,
                        const int64_t now_mono);

/// a fresh uuid v4 (same shape as the supervisor's run ids)
std::string evMakeUuid4 ();

} // namespace bus
} // namespace mission_supervisor
} // namespace de

#endif // EV_ENVELOPE_H_
