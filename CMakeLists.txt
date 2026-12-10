cmake_minimum_required(VERSION 3.10.0)

if(NOT WIN32)
  string(ASCII 27 Esc)
  SET(ColourReset "${Esc}[m")
  SET(ColourBold  "${Esc}[1m")
  SET(Red         "${Esc}[31m")
  SET(Green       "${Esc}[32m")
  SET(Yellow      "${Esc}[33m")
  SET(Blue        "${Esc}[34m")
  SET(Magenta     "${Esc}[35m")
  SET(Cyan        "${Esc}[36m")
  SET(White       "${Esc}[37m")
  SET(BoldRed     "${Esc}[1;31m")
  SET(BoldGreen   "${Esc}[1;32m")
  SET(BoldYellow  "${Esc}[1;33m")
  SET(BoldBlue    "${Esc}[1;34m")
  SET(BoldMagenta "${Esc}[1;35m")
  SET(BoldCyan    "${Esc}[1;36m")
  SET(BoldWhite   "${Esc}[1;37m")
endif()


if ( ${CMAKE_SOURCE_DIR} STREQUAL ${CMAKE_BINARY_DIR} )
message ("${Red} In-source builds not allowed! Create a build directory and run CMake from there.  ${ColourReset}")
message( FATAL_ERROR "${Red}In-source builds not allowed! Create a build directory and run CMake from there.${ColourReset}" )
exit(1)
endif()

# Auto-increment version on each build
set(VERSION_FILE "${CMAKE_SOURCE_DIR}/.version")

# Manually set major, minor, and bugfix versions (you can change these)
set(MAJOR_VERSION 4)
set(MINOR_VERSION 6)
set(BUGFIX_VERSION 58)


# de_common sync check: the vendored submodule must contain the commit
# recorded by this module's gitlink, so an outdated de_common can never
# build silently (e.g. module pulled without 'git submodule update').
# Bypass with -DSKIP_DE_COMMON_CHECK=ON
if (NOT SKIP_DE_COMMON_CHECK)
    find_package(Git QUIET)
    if (GIT_FOUND AND EXISTS "${CMAKE_SOURCE_DIR}/.git")
        execute_process(
            COMMAND ${GIT_EXECUTABLE} ls-tree HEAD -- src/de_common
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
            OUTPUT_VARIABLE DE_COMMON_GITLINK
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET)
        string(REGEX MATCH "commit ([0-9a-f]+)" DE_COMMON_MATCH "${DE_COMMON_GITLINK}")
        set(DE_COMMON_REQUIRED_COMMIT "${CMAKE_MATCH_1}")
        if (DE_COMMON_REQUIRED_COMMIT)
            execute_process(
                COMMAND ${GIT_EXECUTABLE} -C ${CMAKE_SOURCE_DIR}/src/de_common
                        merge-base --is-ancestor ${DE_COMMON_REQUIRED_COMMIT} HEAD
                RESULT_VARIABLE DE_COMMON_SYNC_RESULT
                OUTPUT_QUIET ERROR_QUIET)
            if (DE_COMMON_SYNC_RESULT STREQUAL "0")
                message(STATUS "${Green}de_common in sync (contains ${DE_COMMON_REQUIRED_COMMIT})${ColourReset}")
            else()
                message(FATAL_ERROR "${Red}src/de_common does not contain commit ${DE_COMMON_REQUIRED_COMMIT} recorded by this module. Run: git submodule update --init src/de_common  (or -DSKIP_DE_COMMON_CHECK=ON)${ColourReset}")
            endif()
        endif()
    else()
        message(STATUS "${Yellow}de_common sync check skipped (no git metadata)${ColourReset}")
    endif()
endif()


if(EXISTS ${VERSION_FILE})
    file(READ ${VERSION_FILE} CURRENT_VERSION)
    string(STRIP "${CURRENT_VERSION}" CURRENT_VERSION)
    # Extract current version components
    string(REPLACE "." ";" VERSION_LIST ${CURRENT_VERSION})
    list(LENGTH VERSION_LIST LIST_LENGTH)
    if(LIST_LENGTH EQUAL 4)
        list(GET VERSION_LIST 0 STORED_MAJOR)
        list(GET VERSION_LIST 1 STORED_MINOR)
        list(GET VERSION_LIST 2 STORED_BUGFIX)
        list(GET VERSION_LIST 3 STORED_BUILD)
        
        # Check if major, minor, or bugfix version changed
        if(NOT (${STORED_MAJOR} EQUAL ${MAJOR_VERSION} AND ${STORED_MINOR} EQUAL ${MINOR_VERSION} AND ${STORED_BUGFIX} EQUAL ${BUGFIX_VERSION}))
            set(BUILD_VERSION 0)  # Reset build when major/minor/bugfix changes
            message(STATUS "${Yellow}Version changed from ${Green}${STORED_MAJOR}.${STORED_MINOR}.${STORED_BUGFIX}.${STORED_BUILD} ${Yellow}to ${Green}${MAJOR_VERSION}.${MINOR_VERSION}.${BUGFIX_VERSION}${Yellow}, resetting build to 0${ColourReset}")
        else()
            set(BUILD_VERSION ${STORED_BUILD})  # Continue with existing build
        endif()
    else()
        set(BUILD_VERSION 0)  # Default build version
    endif()
else()
    set(BUILD_VERSION 0)  # Default build version
endif()

# Increment build version only for RELEASE builds
IF(CMAKE_BUILD_TYPE MATCHES RELEASE)
    math(EXPR BUILD_VERSION "${BUILD_VERSION} + 1")
    message(STATUS "${Yellow}Incrementing build version for RELEASE build${ColourReset}")
ELSE()
    message(STATUS "${Green}Non-release build - keeping current build version${ColourReset}")
ENDIF()

# Create new version string
set(__APP__VERSION__ "${MAJOR_VERSION}.${MINOR_VERSION}.${BUGFIX_VERSION}.${BUILD_VERSION}")

message(STATUS "${Yellow}Building version: ${Green}${__APP__VERSION__}${ColourReset}")
message(STATUS "${Yellow}To change major/minor/bugfix versions, edit MAJOR_VERSION, MINOR_VERSION, and BUGFIX_VERSION above${ColourReset}")

SET (__APP__VERSION__ "${__APP__VERSION__}")
add_definitions( -D__APP__VERSION__="${__APP__VERSION__}")
project(DE_COMMUNICATOR_PRO VERSION "${__APP__VERSION__}")

SET(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(DE_ANDROID "Build de_comm as an Android shared library" OFF)

if(NOT DE_ANDROID)
SET (CMAKE_C_COMPILER /usr/bin/gcc)
SET (CMAKE_CXX_COMPILER /usr/bin/g++)
endif()

if(DE_ANDROID)
# Third-party deps produced by deNative/third_party (see deNative build_deps.sh).
set(DE_THIRDPARTY_DIR "" CACHE PATH "deNative/third_party/out/<abi> output directory")
if(NOT DE_THIRDPARTY_DIR)
    message(FATAL_ERROR "${Red}DE_ANDROID requires -DDE_THIRDPARTY_DIR=<deNative third_party out>/<abi>${ColourReset}")
endif()
set(OPENSSL_ROOT_DIR ${DE_THIRDPARTY_DIR})
set(OPENSSL_INCLUDE_DIR ${DE_THIRDPARTY_DIR}/include)
set(OPENSSL_CRYPTO_LIBRARY ${DE_THIRDPARTY_DIR}/lib/libcrypto.a)
set(OPENSSL_SSL_LIBRARY ${DE_THIRDPARTY_DIR}/lib/libssl.a)
set(CURL_INCLUDE_DIR ${DE_THIRDPARTY_DIR}/include)
set(CURL_LIBRARY ${DE_THIRDPARTY_DIR}/lib/libcurl.a)
set(BOOST_ROOT ${DE_THIRDPARTY_DIR})
set(Boost_INCLUDE_DIR ${DE_THIRDPARTY_DIR}/include)
set(Boost_NO_SYSTEM_PATHS ON)
endif()

#C++ Version
SET(CMAKE_CXX_STANDARD 17)
SET(CMAKE_CXX_STANDARD_REQUIRED True)


find_package(Threads REQUIRED)
find_package(CURL REQUIRED)
find_package(OpenSSL REQUIRED)

# Boost Library 

#set(Boost_NO_SYSTEM_PATHS TRUE)
#set(Boost_NO_BOOST_CMAKE TRUE)

SET(Boost_USE_STATIC_LIBS   OFF)
SET(Boost_USE_STATIC_RUNTIME OFF)
set(Boost_USE_MULTITHREADED ON)

SET (BOOST_MIN_VERSION "1.74.0")

# Check if we're in a conda/anaconda environment and prefer system libraries
# This fixes static initialization issues caused by mixing conda and system libraries
if(DEFINED ENV{CONDA_PREFIX} OR DEFINED ENV{ANACONDA_PREFIX})
    message(STATUS "${Yellow}Detected conda/anaconda environment, preferring system Boost libraries${ColourReset}")
    
    # Temporarily modify search paths to prefer system directories
    set(ORIGINAL_CMAKE_PREFIX_PATH ${CMAKE_PREFIX_PATH})
    set(ORIGINAL_CMAKE_SYSTEM_PREFIX_PATH ${CMAKE_SYSTEM_PREFIX_PATH})
    
    # Remove conda paths from search
    if(DEFINED ENV{CONDA_PREFIX})
        list(REMOVE_ITEM CMAKE_PREFIX_PATH "$ENV{CONDA_PREFIX}")
        list(REMOVE_ITEM CMAKE_SYSTEM_PREFIX_PATH "$ENV{CONDA_PREFIX}")
    endif()
    if(DEFINED ENV{ANACONDA_PREFIX})
        list(REMOVE_ITEM CMAKE_PREFIX_PATH "$ENV{ANACONDA_PREFIX}")
        list(REMOVE_ITEM CMAKE_SYSTEM_PREFIX_PATH "$ENV{ANACONDA_PREFIX}")
    endif()
    
    # Add system paths to front
    list(PREPEND CMAKE_PREFIX_PATH "/usr" "/usr/local")
    list(PREPEND CMAKE_SYSTEM_PREFIX_PATH "/usr" "/usr/local")
    
    # Force use of /usr/local Boost (1.86.0) instead of broken system Boost (1.90.0)
    set(BOOST_ROOT "/usr/local")
    set(Boost_NO_SYSTEM_PATHS ON)
endif()

if(DE_ANDROID)
FIND_PACKAGE(Boost REQUIRED)
else()
FIND_PACKAGE(Boost REQUIRED COMPONENTS thread system chrono)
endif()

# Restore original paths if we modified them
if(DEFINED ENV{CONDA_PREFIX} OR DEFINED ENV{ANACONDA_PREFIX})
    set(CMAKE_PREFIX_PATH ${ORIGINAL_CMAKE_PREFIX_PATH})
    set(CMAKE_SYSTEM_PREFIX_PATH ${ORIGINAL_CMAKE_SYSTEM_PREFIX_PATH})
endif()

if(Boost_USE_STATIC_LIBS)
   message(STATUS "Linking against ${Yellow}boost static libraries${ColourReset}")
else()
   message(STATUS "Linking against ${Yellow}boost dynamic libraries${ColourReset}")
endif()
message(STATUS "${Yellow}Setting up BOOST${ColourReset}")
message(STATUS "Includes - ${Yellow}${Boost_INCLUDE_DIRS}${ColourReset}")
message(STATUS "Library  - ${Yellow}${Boost_LIBRARY_DIRS}${ColourReset}")
include_directories(${Boost_INCLUDE_DIRS})
link_directories(${Boost_LIBRARY_DIRS})

# Define an option for user control over DETAILED_DEBUG
option(DDEBUG "Detailed Debug" OFF) # Default is OFF

#define default build
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
SET(CMAKE_BUILD_TYPE DEBUG)
ENDIF()


message ("${Yellow}=========================================================================${ColourReset}")
message ("${Yellow}CMAKE_C_COMPILER: ${Green}"  ${CMAKE_C_COMPILER} "${ColourReset}")
message ("${Yellow}CMAKE_CXX_COMPILER: ${Green}" ${CMAKE_CXX_COMPILER} "${ColourReset}")

#deceide debug or release
IF(CMAKE_BUILD_TYPE MATCHES DEBUG)
message("CMAKE_BUILD_TYPE: ${BoldYellow} DEBUG ${ColourReset}")
ELSEIF (CMAKE_BUILD_TYPE MATCHES RELEASE)
message("CMAKE_BUILD_TYPE: ${BoldGreen} RELEASE ${ColourReset}")
ENDIF()

# adding CMAKE_CXX_FLAGS properly
add_compile_options(
  -Wno-return-type 
  -Wno-address-of-packed-member
  $<$<CONFIG:DEBUG>:-g3>
  $<$<CONFIG:DEBUG>:-Og>
  $<$<CONFIG:DEBUG>:-ggdb>
  $<$<CONFIG:RELEASE>:-O2>
  $<$<CONFIG:RELEASE>:-Werror=parentheses>
)

if(NOT DE_ANDROID)
add_compile_options(
  -Werror=unused-variable
  -Werror=unused-result
)
endif()

# adding DEFINEs
add_compile_definitions(
    $<$<CONFIG:DEBUG>:DEBUG>
    $<$<CONFIG:RELEASE>:RELEASE>
)


if(NOT DE_ANDROID)
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--no-export-dynamic")
endif()

# define output directory to generate binary
SET(OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/bin)
file(MAKE_DIRECTORY ${OUTPUT_DIRECTORY})
SET(EXECUTABLE_OUTPUT_PATH ${OUTPUT_DIRECTORY})

add_subdirectory(src)

# Conditionally define DDEBUG based on the DDEBUG option
if(NOT DE_ANDROID)
target_compile_definitions(OUTPUT_BINARY PRIVATE
    $<$<BOOL:${DDEBUG}>:DDEBUG>
)

configure_file(de_comm.config.module.json ${OUTPUT_DIRECTORY}/de_comm.config.module.json COPYONLY)
configure_file(root.crt ${OUTPUT_DIRECTORY}/root.crt COPYONLY)
configure_file(template.json ${OUTPUT_DIRECTORY}/template.json COPYONLY)

file(GLOB _SCRIPT_FILES "${PROJECT_SOURCE_DIR}/scripts/*")
foreach(_SCRIPT_FILE IN LISTS _SCRIPT_FILES)
  get_filename_component(_SCRIPT_NAME "${_SCRIPT_FILE}" NAME)
  configure_file("${_SCRIPT_FILE}" "${OUTPUT_DIRECTORY}/scripts/${_SCRIPT_NAME}" COPYONLY)
endforeach()
# Highlight if DDEBUG or TEST_MODE_NO_HAILO_LINK are enabled
if (DDEBUG)
    message(STATUS "${Red}Option DDEBUG is ENABLED.${ColourReset}")
endif()

message ("${Yellow}=========================================================================${ColourReset}")

# Installation configuration for Debian package
install(TARGETS OUTPUT_BINARY
    RUNTIME DESTINATION drone_engage/de_comm
    COMPONENT runtime
)

install(FILES 
    ${PROJECT_SOURCE_DIR}/de_comm.config.module.json
    ${PROJECT_SOURCE_DIR}/root.crt
    ${PROJECT_SOURCE_DIR}/template.json
    DESTINATION drone_engage/de_comm
    COMPONENT runtime
)

# Install scripts directory
install(DIRECTORY ${PROJECT_SOURCE_DIR}/scripts/
    DESTINATION drone_engage/de_comm
    COMPONENT runtime
)

# CPack configuration for Debian package generation
set(CPACK_PACKAGE_NAME "de-communicator-pro")
set(CPACK_PACKAGE_VERSION "${__APP__VERSION__}")
set(CPACK_GENERATOR "DEB")
set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON)
set(CPACK_DEBIAN_PACKAGE_DEPENDS "libstdc++6, libssl-dev, libcurl4-openssl-dev")
set(CPACK_DEBIAN_PACKAGE_MAINTAINER "DroneEngage Team")
set(CPACK_DEBIAN_PACKAGE_SECTION "misc")
set(CPACK_DEBIAN_PACKAGE_PRIORITY "optional")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "DroneEngage Communication Pro Module")

# Optional description file if it exists
if(EXISTS "${PROJECT_SOURCE_DIR}/README.md")
    set(CPACK_PACKAGE_DESCRIPTION_FILE "${PROJECT_SOURCE_DIR}/README.md")
endif()

include(CPack)

# Set CPack for user home directory installation
set(CPACK_SET_DESTDIR FALSE)
set(CPACK_INSTALL_PREFIX "\${HOME}")

# Write version file after successful RELEASE build
IF(CMAKE_BUILD_TYPE MATCHES RELEASE)
    file(WRITE "${VERSION_FILE}" "${__APP__VERSION__}")
    message(STATUS "${Yellow}Version file updated: ${Green}${VERSION_FILE} ${Yellow}= ${Green}${__APP__VERSION__}${ColourReset}")
ENDIF()

# Generate build success script for dependency report
set(BUILD_SUCCESS_SCRIPT "${CMAKE_BINARY_DIR}/build_success.cmake")
file(WRITE "${BUILD_SUCCESS_SCRIPT}" "")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E echo \"\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"=========================================================================\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"BUILD COMPLETED SUCCESSFULLY\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --cyan --bold \"Version: ${__APP__VERSION__}\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --cyan --bold \"Build Number: ${BUILD_VERSION}\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --cyan --bold \"Dependency Files: ${CMAKE_BINARY_DIR}/src/CMakeFiles/OUTPUT_BINARY.dir/*.d\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"=========================================================================\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E echo \"\")\n")

# Add custom target to run the build success script
add_custom_target(build_report ALL
    COMMAND ${CMAKE_COMMAND} -P "${BUILD_SUCCESS_SCRIPT}"
    DEPENDS OUTPUT_BINARY
)

endif() # NOT DE_ANDROID

