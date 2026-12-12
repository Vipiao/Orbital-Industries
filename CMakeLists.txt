cmake_minimum_required(VERSION 3.16)
project(OrbitalIndustries)

# Set C++20 standard
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# The compile database an editor's language server reads to parse a file with the
# flags it is really built with. Covers the engine and utils sources too, since
# they are added into this build, which is what lets a tool follow a symbol across
# all three repos.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Set default build type to Release if not specified
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Compiler-specific flags
if(MSVC)
    add_compile_options(/W4 /O2)
    set(CMAKE_CXX_FLAGS_DEBUG "/Zi /Od /MDd")
    set(CMAKE_CXX_FLAGS_RELEASE "/O2 /MD /DNDEBUG")
else()
    # GCC/Clang flags
    add_compile_options(-Wall -Wextra -Wno-unused-parameter -Wno-unknown-pragmas)
    set(CMAKE_CXX_FLAGS_DEBUG "-g -O0")
    set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG -march=native")
    set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-g -O2 -DNDEBUG")
endif()

# Keep assert() active in optimized builds during development; set OFF for a
# production build (restores the standard NDEBUG semantics).
option(ASSERTS_IN_RELEASE "Keep assert() active in Release builds" ON)
if(ASSERTS_IN_RELEASE)
    foreach(flags_var CMAKE_CXX_FLAGS_RELEASE CMAKE_CXX_FLAGS_RELWITHDEBINFO)
        string(REPLACE "/DNDEBUG" "" ${flags_var} "${${flags_var}}")
        string(REPLACE "-DNDEBUG" "" ${flags_var} "${${flags_var}}")
    endforeach()
endif()

message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

# Engine location — set in CMakeUserPresets.json (gitignored), Option 3.
set(ENGINE_DIR "" CACHE PATH "Path to the graphics engine repo")
# Shared utils library. If left empty, the engine adds it from its default
# sibling location; set it here (or in the presets) to control the path.
set(UTILS_DIR "" CACHE PATH "Path to the shared utils library repo")
if(UTILS_DIR AND NOT TARGET utils)
    add_subdirectory(${UTILS_DIR} ${CMAKE_BINARY_DIR}/utils-build)
endif()
add_subdirectory(${ENGINE_DIR} ${CMAKE_BINARY_DIR}/engine-build)

# --- Shared networking library -------------------------------------------------
# The transport interface and its decorators (Net::net) and the GameNetworkingSockets
# backend, direct IP (Net::gns), which the net library builds from source; that needs
# system protobuf + OpenSSL:
#   apt install libprotobuf-dev protobuf-compiler libssl-dev
# Found next to this repo's folder (~/repos/15_net/net) unless NET_DIR is set.
set(NET_DIR "" CACHE PATH "Path to the shared networking library repo")
if(NOT NET_DIR)
    foreach(candidate
            "${CMAKE_SOURCE_DIR}/../net"
            "${CMAKE_SOURCE_DIR}/../15_net/net"
            "${CMAKE_SOURCE_DIR}/../../15_net/net")
        if(EXISTS "${candidate}/CMakeLists.txt")
            set(NET_DIR "${candidate}")
            break()
        endif()
    endforeach()
endif()
if(NOT EXISTS "${NET_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "The net library was not found; configure with -DNET_DIR=...")
endif()
set(NET_WITH_GNS ON CACHE BOOL "" FORCE)
set(NET_WITH_STEAM OFF CACHE BOOL "" FORCE)
add_subdirectory(${NET_DIR} ${CMAKE_BINARY_DIR}/net-build)

# Specify output directory for the executable
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin)

# Game's own includes. glad/glm/glfw and all libs come from the engine and
# utils targets.
include_directories(${CMAKE_SOURCE_DIR})
if(WIN32)
    include_directories("C:/msys64/ucrt64/include")
    link_directories("C:/msys64/ucrt64/lib")
endif()

# Game sources. The recursive glob is scoped to src/ so stray copies of the
# tree (e.g. git worktrees under .claude/) never leak into the build;
# GLOB_RECURSE on a root-level file pattern would match it in every subtree.
#
# CONFIGURE_DEPENDS re-checks the glob at build time, so a new source file
# reaches every build directory and not just the one last reconfigured. Without
# it a second preset keeps the list it last saw and fails at link, naming the
# symbol rather than the missing file.
file(GLOB_RECURSE SRC_FILES CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/src/*.cpp"
)
list(APPEND SRC_FILES "${CMAKE_SOURCE_DIR}/main.cpp")

# Add the executable
add_executable(OrbitalIndustries ${SRC_FILES})

# The game depends on the engine and directly on the shared utils and net libraries.
target_link_libraries(OrbitalIndustries PRIVATE
    GraphicsEngine::graphics
    Utils::utils
    Net::net
    Net::gns
)
