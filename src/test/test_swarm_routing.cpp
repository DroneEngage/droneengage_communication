/**
 * @file test_swarm_routing.cpp
 * @brief source-contract regression test for SWARM_MAVLINK routing.
 *
 * The broker parser is not practical to link in a standalone unit test.
 * This test guards the routing contract directly in the two parser bodies:
 * UDP and Unix datagram input must both forward SWARM_MAVLINK to the
 * communication server only, with no P2P detour.
 */
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))
#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))

static std::string readTextFile (const std::string& path)
{
    std::ifstream input(path);
    return std::string(std::istreambuf_iterator<char>(input),
                       std::istreambuf_iterator<char>());
}

static std::string parserBody (const std::string& source,
                               const std::string& function_name,
                               const std::string& next_function_name)
{
    const size_t start = source.find(function_name);
    if (start == std::string::npos) return std::string();
    const size_t end = source.find(next_function_name, start);
    if (end == std::string::npos) return std::string();
    return source.substr(start, end - start);
}

static bool checkSwarmCase (const std::string& parser_body, const std::string& parser_name)
{
    const size_t case_pos = parser_body.find("case TYPE_AndruavMessage_SWARM_MAVLINK:");
    ASSERT_TRUE(case_pos != std::string::npos);
    const size_t next_case_pos = parser_body.find("case TYPE_AndruavMessage_GEOFenceHit", case_pos);
    ASSERT_TRUE(next_case_pos != std::string::npos);
    const std::string case_body = parser_body.substr(case_pos, next_case_pos - case_pos);

    ASSERT_TRUE(case_body.find("sendMessageToCommunicationServer") != std::string::npos);
    ASSERT_TRUE(case_body.find("full_message_length") != std::string::npos);
    ASSERT_TRUE(case_body.find("processIncommingServerMessage") == std::string::npos);
    ASSERT_TRUE(case_body.find("intermodule_msg") == std::string::npos);
    ASSERT_TRUE(case_body.find("p2p") == std::string::npos);
    ASSERT_TRUE(case_body.find("P2P") == std::string::npos);

    std::cout << parser_name << " SWARM_MAVLINK route is server-only" << std::endl;
    return true;
}

bool test_swarm_routing_contract ()
{
    std::cout << "Testing: SWARM_MAVLINK server-only routing in UDP and Unix parsers..." << std::endl;

    const std::string source = readTextFile("../de_broker/de_modules_manager.cpp");
    ASSERT_FALSE(source.empty());

    size_t count = 0;
    size_t pos = 0;
    while ((pos = source.find("case TYPE_AndruavMessage_SWARM_MAVLINK:", pos)) != std::string::npos)
    {
        ++count;
        pos += 1;
    }
    ASSERT_EQ(count, 2u);

    const std::string unix_body = parserBody(source,
        "void de::comm::CUavosModulesManager::parseIntermoduleMessageUnix",
        "void de::comm::CUavosModulesManager::parseIntermoduleMessage ");
    ASSERT_FALSE(unix_body.empty());
    if (!checkSwarmCase(unix_body, "Unix parser")) return false;

    const std::string udp_body = parserBody(source,
        "void de::comm::CUavosModulesManager::parseIntermoduleMessage ",
        "void de::comm::CUavosModulesManager::processModuleRemoteExecute");
    ASSERT_FALSE(udp_body.empty());
    if (!checkSwarmCase(udp_body, "UDP parser")) return false;

    std::cout << "passed" << std::endl;
    return true;
}

bool test_p2p_status_removed ()
{
    std::cout << "Testing: no code reads is_p2p_module_connected..." << std::endl;

    const std::string manager_source = readTextFile("../de_broker/de_modules_manager.cpp");
    const std::string status_source = readTextFile("../status.hpp");
    ASSERT_FALSE(manager_source.empty());
    ASSERT_FALSE(status_source.empty());
    ASSERT_TRUE(manager_source.find("is_p2p_module_connected") == std::string::npos);
    ASSERT_TRUE(status_source.find("is_p2p_module_connected") == std::string::npos);
    ASSERT_TRUE(status_source.find("m_p2p_module_connected") == std::string::npos);

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    if (!test_swarm_routing_contract()) return 1;
    if (!test_p2p_status_removed()) return 1;
    std::cout << "ALL TESTS PASSED" << std::endl;
    return 0;
}
