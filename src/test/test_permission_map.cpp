/**
 * Permission-map tests (TASK-P4A-01).
 *
 * Covers the Phase-4A fleet-coordination types 1090-1094 in
 * fn_checkMessagePermission(): unit senders pass 1090-1092 ungated
 * (drone->drone traffic), a GCS sender needs PERMISSION_ALLOW_GCS_WP_CONTROL
 * on 1090 and is dropped outright on 1091/1092. 1093/1094 are GCS commands
 * and need WP_CONTROL from every sender, announced or not. Also exercises
 * the surrounding gates that must stay unchanged: comm-server bypass,
 * view-mode gate, and the RemoteExecute sub-command unwrap.
 *
 * "From a GCS" is resolved through CAndruavUnits: a party is a GCS only
 * when its registered unit_info.is_gcs is set (from its ID message).
 * Unknown parties default to is_gcs=false and are treated as units.
 */

#include <cstdio>
#include <string>
#include "../comm_server/andruav_permission_map.hpp"
#include "../comm_server/andruav_unit.hpp"
#include "../de_common/de_databus/messages.hpp"

static int g_checks = 0;
static int g_fails = 0;

static void check(bool cond, const char *name)
{
    ++g_checks;
    if (cond) { std::printf("PASS %s\n", name); }
    else      { std::printf("FAIL %s\n", name); ++g_fails; }
}

static Json_de makeMsg(const std::string &sender, uint32_t permission)
{
    Json_de j;
    j[ANDRUAV_PROTOCOL_SENDER] = sender;
    j[ANDRUAV_PROTOCOL_MESSAGE_PERMISSION] = permission;
    return j;
}

int main()
{
    std::printf("=== Permission map tests (TASK-P4A-01) ===\n");

    // Party registry: one GCS, one flying unit, one static de_comm-only
    // unit (no de_mavlink — still an ordinary drone sender, review req).
    const std::string GCS    = "gcs_1";
    const std::string UNIT   = "unit_1";
    const std::string STATIC = "static_unit_1";   // de_comm-only unit
    const std::string GHOST  = "never_announced"; // no ID yet -> unit posture

    de::CAndruavUnits &units = de::CAndruavUnits::getInstance();
    units.clearUnits();
    units.getUnitByName(GCS)->getUnitInfo().is_gcs    = true;
    units.getUnitByName(UNIT)->getUnitInfo().is_gcs   = false;
    units.getUnitByName(STATIC)->getUnitInfo().is_gcs = false;

    const uint32_t FULL  = 0xffffffff;
    const uint32_t NONE  = 0;
    const uint32_t GCS_ONLY = PERMISSION_ALLOW_GCS;                       // no action bits
    const uint32_t GCS_WP   = PERMISSION_ALLOW_GCS | PERMISSION_ALLOW_GCS_WP_CONTROL;

    // ── Unit senders: ungated on 1090-1092 ───────────────────────────
    {
        bool all_pass = true;
        for (int t = TYPE_AndruavMessage_DE_EVENT;
             t <= TYPE_AndruavMessage_DE_ROSTER; ++t)
        {
            all_pass &= fn_checkMessagePermission(makeMsg(UNIT, NONE), t);
        }
        check(all_pass, "unit sender passes 1090-1092 with no action bits");
    }

    // ── 1093/1094 are GCS commands: WP_CONTROL from any sender ───────
    check(!fn_checkMessagePermission(makeMsg(UNIT, NONE),
                                     TYPE_AndruavMessage_DE_WORLD),
          "unit-flagged sender without WP_CONTROL rejected on 1093");
    check(!fn_checkMessagePermission(makeMsg(GHOST, GCS_ONLY),
                                     TYPE_AndruavMessage_DE_OP_CONTROL),
          "unannounced sender without WP_CONTROL rejected on 1094");
    check(fn_checkMessagePermission(makeMsg(GHOST, GCS_WP),
                                    TYPE_AndruavMessage_DE_OP_CONTROL),
          "unannounced sender with WP_CONTROL passes 1094");
    check(fn_checkMessagePermission(makeMsg(STATIC, NONE),
                                    TYPE_AndruavMessage_DE_EVENT),
          "static de_comm-only unit passes 1090");
    check(fn_checkMessagePermission(makeMsg(GHOST, NONE),
                                    TYPE_AndruavMessage_DE_EVENT),
          "not-yet-identified sender treated as a unit (1090)");

    // ── GCS sender: WP_CONTROL required on 1090/1093/1094 ────────────
    check(fn_checkMessagePermission(makeMsg(GCS, GCS_WP),
                                    TYPE_AndruavMessage_DE_EVENT),
          "GCS + WP_CONTROL passes 1090");
    check(fn_checkMessagePermission(makeMsg(GCS, GCS_WP),
                                    TYPE_AndruavMessage_DE_WORLD),
          "GCS + WP_CONTROL passes 1093");
    check(fn_checkMessagePermission(makeMsg(GCS, GCS_WP),
                                    TYPE_AndruavMessage_DE_OP_CONTROL),
          "GCS + WP_CONTROL passes 1094");
    check(!fn_checkMessagePermission(makeMsg(GCS, GCS_ONLY),
                                     TYPE_AndruavMessage_DE_EVENT),
          "GCS without WP_CONTROL rejected on 1090");
    check(!fn_checkMessagePermission(makeMsg(GCS, GCS_ONLY),
                                     TYPE_AndruavMessage_DE_WORLD),
          "GCS without WP_CONTROL rejected on 1093");
    check(!fn_checkMessagePermission(makeMsg(GCS, GCS_ONLY),
                                     TYPE_AndruavMessage_DE_OP_CONTROL),
          "GCS without WP_CONTROL rejected on 1094");

    // ── GCS sender: units-only types dropped even with full rights ────
    check(!fn_checkMessagePermission(makeMsg(GCS, FULL),
                                     TYPE_AndruavMessage_DE_EVENT_ACK),
          "GCS 1091 dropped even with 0xffffffff");
    check(!fn_checkMessagePermission(makeMsg(GCS, FULL),
                                     TYPE_AndruavMessage_DE_ROSTER),
          "GCS 1092 dropped even with 0xffffffff");

    // ── RemoteExecute unwrap: the sub-command is what's gated ─────────
    {
        Json_de re = makeMsg(GCS, FULL);
        re[ANDRUAV_PROTOCOL_MESSAGE_CMD] = Json_de{
            {"C", TYPE_AndruavMessage_DE_ROSTER}};
        check(!fn_checkMessagePermission(re, TYPE_AndruavMessage_RemoteExecute),
              "RemoteExecute C=1092 from a GCS dropped");
        re[ANDRUAV_PROTOCOL_MESSAGE_CMD] = Json_de{
            {"C", TYPE_AndruavMessage_DE_EVENT}};
        check(fn_checkMessagePermission(re, TYPE_AndruavMessage_RemoteExecute),
              "RemoteExecute C=1090 from a GCS passes");
    }

    // ── Gates that must stay unchanged ────────────────────────────────
    check(fn_checkMessagePermission(makeMsg(ANDRUAV_PROTOCOL_SENDER_COMM_SERVER,
                                            NONE),
                                    TYPE_AndruavMessage_DE_ROSTER),
          "comm-server sender bypasses on 1092");
    check(!fn_checkMessagePermission(makeMsg(UNIT, 0xa0000000),
                                     TYPE_AndruavMessage_DE_EVENT),
          "view-mode account rejected on 1090");

    // ── Video control: IR fusion and de_capture actions need VIDEO ────
    {
        const uint32_t GCS_VIDEO = PERMISSION_ALLOW_GCS | PERMISSION_ALLOW_GCS_VIDEO;
        check(fn_checkMessagePermission(makeMsg(GCS, GCS_VIDEO),
                                        TYPE_AndruavMessage_IR_CAMERA_MI48_ACTION),
              "GCS + VIDEO passes 6528");
        check(!fn_checkMessagePermission(makeMsg(GCS, GCS_ONLY),
                                         TYPE_AndruavMessage_IR_CAMERA_MI48_ACTION),
              "GCS without VIDEO rejected on 6528");
        check(fn_checkMessagePermission(makeMsg(GCS, GCS_VIDEO),
                                        TYPE_AndruavMessage_CAPTURE_ACTION),
              "GCS + VIDEO passes 6550");
        check(!fn_checkMessagePermission(makeMsg(GCS, GCS_ONLY),
                                         TYPE_AndruavMessage_CAPTURE_ACTION),
              "GCS without VIDEO rejected on 6550");
    }

    // ── 1089 UNIT_CAPABILITIES: GCS identity bit required (P8-10) ────
    // Inbound 1089 is a read-only {r:true} request answered with the
    // capability snapshot; a denied sender gets the standard
    // "Permission Denied" error reply at the comm-server call site.
    {
        const int CAPS = TYPE_AndruavMessage_UNIT_CAPABILITIES;
        check(fn_checkMessagePermission(makeMsg(GCS, GCS_ONLY), CAPS),
              "GCS account with no action bits passes 1089");
        check(fn_checkMessagePermission(makeMsg(GCS, FULL), CAPS),
              "GCS with full rights passes 1089");
        check(!fn_checkMessagePermission(makeMsg(GCS, NONE), CAPS),
              "GCS-flagged sender with p=0 rejected on 1089");
        check(!fn_checkMessagePermission(makeMsg(UNIT, NONE), CAPS),
              "unit sender with p=0 rejected on 1089");
        check(!fn_checkMessagePermission(makeMsg(UNIT, PERMISSION_ALLOW_UNIT),
                                         CAPS),
              "unit account bit alone rejected on 1089");
        check(!fn_checkMessagePermission(makeMsg(GHOST, NONE), CAPS),
              "unannounced sender fails closed on 1089");
        check(!fn_checkMessagePermission(makeMsg(GHOST, PERMISSION_ALLOW_UNIT),
                                         CAPS),
              "unannounced unit-flagged sender rejected on 1089");
        check(fn_checkMessagePermission(
                  makeMsg(ANDRUAV_PROTOCOL_SENDER_COMM_SERVER, NONE), CAPS),
              "comm-server sender bypasses on 1089");
        check(!fn_checkMessagePermission(makeMsg(UNIT, 0xa0000000), CAPS),
              "view-mode account rejected on 1089");
        // no "p" field at all: the mask reads as 0 - fail closed
        {
            Json_de m;
            m[ANDRUAV_PROTOCOL_SENDER] = GCS;
            check(!fn_checkMessagePermission(m, CAPS),
                  "1089 with no p field fails closed");
        }
    }

    // ── Sender mask "p" JSON type (DE-0136) ──────────────────────────
    // The mask must give the same result for unsigned, signed, float and
    // hex-string forms. Only the unsigned form worked before.
    {
        Json_de m;
        m[ANDRUAV_PROTOCOL_SENDER] = GCS;
        m[ANDRUAV_PROTOCOL_MESSAGE_CMD] = Json_de{{"C", RemoteCommand_STREAMVIDEO}};
        const int REXEC = TYPE_AndruavMessage_RemoteExecute;

        m[ANDRUAV_PROTOCOL_MESSAGE_PERMISSION] = (uint32_t)0xffffffff;
        check(fn_checkMessagePermission(m, REXEC), "p unsigned 0xffffffff allows STREAMVIDEO");
        m[ANDRUAV_PROTOCOL_MESSAGE_PERMISSION] = (int64_t)-1;
        check(fn_checkMessagePermission(m, REXEC), "p signed -1 allows STREAMVIDEO");
        m[ANDRUAV_PROTOCOL_MESSAGE_PERMISSION] = 4294967295.0;
        check(fn_checkMessagePermission(m, REXEC), "p float 4294967295.0 allows STREAMVIDEO");
        m[ANDRUAV_PROTOCOL_MESSAGE_PERMISSION] = "0xffffffff";
        check(fn_checkMessagePermission(m, REXEC), "p hex string allows STREAMVIDEO");
        m[ANDRUAV_PROTOCOL_MESSAGE_PERMISSION] = (uint32_t)0x83ffffff;
        check(fn_checkMessagePermission(m, REXEC), "p gcs 0x83ffffff allows STREAMVIDEO");
        m[ANDRUAV_PROTOCOL_MESSAGE_PERMISSION] = (uint32_t)0xa0000000;
        check(!fn_checkMessagePermission(m, REXEC), "p view 0xa0000000 still denied");
        m[ANDRUAV_PROTOCOL_MESSAGE_PERMISSION] = "junk";
        check(!fn_checkMessagePermission(m, REXEC), "p junk string denied");
        m.erase(ANDRUAV_PROTOCOL_MESSAGE_PERMISSION);
        check(!fn_checkMessagePermission(m, REXEC), "p missing denied");
        check(fn_getSenderPermission(Json_de{{"p", -2147483648LL}}) == 0x80000000u, "p signed min maps to bit 31");
    }

    std::printf("%d checks, %d failed\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
