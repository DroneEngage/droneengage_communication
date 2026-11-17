
option(DE_SIM_BUILD "Also build de_comm_sim, the sim-mode communicator" OFF)

file(GLOB folder_src "./*.cpp")
# main_sim.cpp is the sim-only entry point; the production file list must
# not see it (its DE_EXPECT_SIM(true) marks the boundary if it is).
# The glob may store the path in a form list(REMOVE_ITEM) does not match
# literally, so filter on the file name suffix.
list(FILTER folder_src EXCLUDE REGEX "main_sim\\.cpp$")
file(GLOB folder_de_sim "./de_common/de_sim/*.cpp")
file(GLOB folder_helpers "./de_common/helpers/*.cpp")
file(GLOB folder_de_common "./de_common/de_databus/*.cpp")
file(GLOB folder_common "./comm_server/*.cpp")
file(GLOB folder_hal "./hal/*.cpp")
file(GLOB folder_hal_linux "./hal_linux/*.cpp")
file(GLOB notification_module "./notification_module/*.cpp")
file(GLOB folder_uavos "./de_broker/*.cpp")
file(GLOB folder_uavos_common "./de_broker/common/*.cpp")
file(GLOB folder_general_mission_planner "./de_general_mission_planner/*.cpp")
file(GLOB folder_mission_supervisor "./de_mission_supervisor/*.cpp")
file(GLOB folder_mission_supervisor_parts "./de_mission_supervisor/sv_supervisor_parts/*.cpp")
file(GLOB folder_mission_supervisor_bus "./de_mission_supervisor/bus/*.cpp")
file(GLOB folder_mission_supervisor_world "./de_mission_supervisor/world/*.cpp")
file(GLOB folder_mission_supervisor_expr "./de_mission_supervisor/expr/*.cpp")
file(GLOB folder_mission_supervisor_geo "./de_mission_supervisor/geo/*.cpp")
file(GLOB folder_mission_supervisor_inst "./de_mission_supervisor/inst/*.cpp")
file(GLOB folder_mission_supervisor_alloc "./de_mission_supervisor/alloc/*.cpp")
file(GLOB folder_mission_supervisor_approval "./de_mission_supervisor/approval/*.cpp")
file(GLOB folder_mission_supervisor_launch "./de_mission_supervisor/launch/*.cpp")
file(GLOB folder_de_geo "./de_geo/*.cpp")

set(files ${folder_src} ${folder_common} ${folder_helpers} ${folder_de_common}
${folder_hal} ${folder_hal_linux} ${notification_module} ${folder_uavos} ${folder_uavos_common} ${folder_general_mission_planner} ${folder_mission_supervisor} ${folder_mission_supervisor_parts} ${folder_mission_supervisor_bus} ${folder_mission_supervisor_world} ${folder_mission_supervisor_expr} ${folder_mission_supervisor_geo} ${folder_mission_supervisor_inst} ${folder_mission_supervisor_alloc} ${folder_mission_supervisor_approval} ${folder_mission_supervisor_launch} ${folder_de_geo})


include_directories(./3rdparty)

if(DE_ANDROID)

add_library(de_comm SHARED ${files})

set_target_properties(de_comm
                PROPERTIES
                    CXX_VISIBILITY_PRESET hidden
                    OUTPUT_NAME "de_comm"
                )

target_compile_definitions(de_comm PRIVATE DE_ANDROID)

target_compile_options(de_comm PRIVATE "-Dpthread_setschedprio(t,p)=0")

target_link_libraries(de_comm OpenSSL::Crypto OpenSSL::SSL CURL::libcurl z Threads::Threads log)

else()

add_executable( OUTPUT_BINARY ${files})

set_target_properties( OUTPUT_BINARY
                PROPERTIES
                    OUTPUT_NAME "de_comm"
                )

target_link_libraries(OUTPUT_BINARY   OpenSSL::Crypto OpenSSL::SSL CURL::libcurl Threads::Threads )
target_link_libraries(OUTPUT_BINARY ${Boost_LIBRARIES})

# The sim build (GL-0134): same sources plus the sim entry point and the
# de_common sim layer, with DE_SIM_BUILD=1 scoped to this target only.
if(DE_SIM_BUILD)

add_executable( OUTPUT_BINARY_SIM ${files} ${folder_de_sim} "${CMAKE_CURRENT_SOURCE_DIR}/main_sim.cpp")

set_target_properties( OUTPUT_BINARY_SIM
                PROPERTIES
                    OUTPUT_NAME "de_comm_sim"
                )

target_compile_definitions(OUTPUT_BINARY_SIM PRIVATE DE_SIM_BUILD=1)

target_link_libraries(OUTPUT_BINARY_SIM   OpenSSL::Crypto OpenSSL::SSL CURL::libcurl Threads::Threads )
target_link_libraries(OUTPUT_BINARY_SIM ${Boost_LIBRARIES})

endif()

endif()
