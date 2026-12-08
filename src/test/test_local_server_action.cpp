#include <cstdio>
#include <string>
#include <vector>

#include "../comm_server/andruav_parser.hpp"
#include "../comm_server/andruav_facade.hpp"
#include "../de_broker/de_capability_registry.hpp"
#include "../de_common/de_databus/localConfigFile.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "fakes/fake_sv_env.hpp"

void de::andruav_servers::CAndruavFacade::API_sendID (
        const std::string&) const
{
}

void de::andruav_servers::CAndruavFacade::API_requestID (
        const std::string&) const
{
}

void de::andruav_servers::CAndruavFacade::API_sendCameraList (
        const bool, const std::string&) const
{
}

void de::andruav_servers::CAndruavFacade::API_sendConfigTemplate (
        const std::string&, const std::string&, const Json_de&, const bool)
{
}

void de::comm::CCapabilityRegistry::onGcsRequest (const std::string&)
{
}

void de::CLocalConfigFile::addStringField (const char*, const char*)
{
}

void de::CLocalConfigFile::apply ()
{
}

static int g_checks = 0;
static int g_fails = 0;

static void check(bool cond, const char *name)
{
    ++g_checks;
    if (cond) { std::printf("PASS %s\n", name); }
    else      { std::printf("FAIL %s\n", name); ++g_fails; }
}

static Json_de makeMessage(const Json_de &command)
{
    Json_de message;
    message[ANDRUAV_PROTOCOL_MESSAGE_CMD] = command;
    return message;
}

static void parseLocalServerCommand(const Json_de &command)
{
    de::andruav_servers::CAndruavParser::getInstance().parseCommand(
        "gcs_1", TYPE_AndruavMessage_LocalServer_ACTION,
        makeMessage(command));
}

int main()
{
    std::printf("=== LocalServer_ACTION tests (GL-0425) ===\n");

    sv_fake::reset();
    parseLocalServerCommand(Json_de{{"u", "10.0.0.5"}, {"p", "9977"}});
    check(sv_fake::local_reconnects.size() == 1,
          "valid command reconnects once");
    if (sv_fake::local_reconnects.size() == 1)
    {
        check(sv_fake::local_reconnects[0].server_ip == "10.0.0.5",
              "reconnect uses received u");
        check(sv_fake::local_reconnects[0].server_port == "9977",
              "reconnect uses received p");
        check(sv_fake::local_reconnects[0].key == "my_key",
              "reconnect keeps the existing key");
    }
    check(sv_fake::comm_turn_offs.size() == 1,
          "valid command turns main link off once");
    if (sv_fake::comm_turn_offs.size() == 1)
    {
        check(sv_fake::comm_turn_offs[0].on_off == false,
              "main link receives off");
        check(sv_fake::comm_turn_offs[0].duration_seconds == 0,
              "main link off has zero duration");
    }

    const std::vector<Json_de> invalid_commands = {
        Json_de{{"p", "9977"}},
        Json_de{{"u", "10.0.0.5"}},
        Json_de{{"u", 1005}, {"p", "9977"}},
        Json_de{{"u", "10.0.0.5"}, {"p", 9977}},
    };

    for (const Json_de &command : invalid_commands)
    {
        sv_fake::reset();
        parseLocalServerCommand(command);
        check(sv_fake::local_reconnects.empty(),
              "invalid command causes no reconnect");
        check(sv_fake::comm_turn_offs.empty(),
              "invalid command leaves main link unchanged");
    }

    std::printf("%d checks, %d failures\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}
