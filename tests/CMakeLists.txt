cmake_minimum_required(VERSION 3.28)

# The probe without its board: the core (src/kvasir_probe/core, the firmware's own headers) on a simulated target, as a
# host build with host tests. Standalone, not part of a firmware tree:
#
# cmake -S tests -B build/host -G Ninja && cmake --build build/host && ctest --test-dir build/host
#
# What it needs is found the way every Kvasir tree finds it: a variable, else the checkout next to this repository, else
# fetched.
project(kvasir_probe_host LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 26)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

# Release unless named, and with its assert()s: no firmware defines NDEBUG.
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
string(REPLACE "-DNDEBUG" "" CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE}")

get_filename_component(KVASIR_PROBE_ROOT "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)

include(FetchContent)

# Kvasir_SDK: KVASIR_ROOT, else the checkout next to this repository, else fetched (its submodules and the other
# packages: kvasir_locate(), cmake/kvasir_locate.cmake)
if(NOT KVASIR_ROOT AND EXISTS "${KVASIR_PROBE_ROOT}/../Kvasir_SDK/cmake/kvasir_locate.cmake")
    get_filename_component(KVASIR_ROOT "${KVASIR_PROBE_ROOT}/../Kvasir_SDK" ABSOLUTE)
elseif(NOT KVASIR_ROOT)
    FetchContent_Declare(
        kvasir_sdk
        GIT_REPOSITORY https://github.com/kvasir-io/Kvasir_SDK.git
        GIT_TAG master
        GIT_SHALLOW TRUE
        GIT_SUBMODULES "" SOURCE_SUBDIR fetch-only)
    FetchContent_MakeAvailable(kvasir_sdk)
    set(KVASIR_ROOT "${kvasir_sdk_SOURCE_DIR}")
endif()
include("${KVASIR_ROOT}/cmake/kvasir_locate.cmake")
# uc_log: the wire protocol both ends compile (uc_log/src/uc_log/probe/Wire.hpp), and its host side for the tests that
# talk to the simulated probe as the printer does. kvasir_devices: Kvasir::Swd, and its simulated target.
kvasir_locate(SDK_SUBMODULES uc_log DEVICES)
include(${KVASIR_ROOT}/cmake/kvasir_sdk_targets.cmake)
include(${KVASIR_ROOT}/cmake/kvasir_warnings.cmake)

# uc_log from somewhere else than the SDK's (a copy with a change under test)
if(NOT UC_LOG_ROOT)
    set(UC_LOG_ROOT "${KVASIR_ROOT}/uc_log")
endif()

enable_testing()

# The library's own CMakeLists: kvasir::swd, and mp-units as a firmware gets it.
add_subdirectory(${KVASIR_DEVICES_ROOT} kvasir_devices_build)

# aglio with mp-units quantities (the wire's frequencies): the checkout next to this repository, else fetched. It takes
# the mp-units target kvasir_devices made.
if(NOT DEFINED FETCHCONTENT_SOURCE_DIR_AGLIO AND EXISTS ${KVASIR_PROBE_ROOT}/../aglio/CMakeLists.txt)
    set(FETCHCONTENT_SOURCE_DIR_AGLIO ${KVASIR_PROBE_ROOT}/../aglio)
endif()
set(AGLIO_USE_MP_UNITS
    ON
    CACHE BOOL "" FORCE)
FetchContent_Declare(
    aglio
    GIT_REPOSITORY https://github.com/dominicpoeschko/aglio.git
    GIT_TAG master
    SYSTEM)
FetchContent_MakeAvailable(aglio)

# slook, by which a probe is found: the simulated probe answers through it, uc_log's client asks through it. The
# checkout next to this repository, else fetched. Behind aglio, which it takes.
if(NOT DEFINED FETCHCONTENT_SOURCE_DIR_SLOOK AND EXISTS ${KVASIR_PROBE_ROOT}/../slook/CMakeLists.txt)
    set(FETCHCONTENT_SOURCE_DIR_SLOOK ${KVASIR_PROBE_ROOT}/../slook)
endif()
FetchContent_Declare(
    slook
    GIT_REPOSITORY https://github.com/dominicpoeschko/slook.git
    GIT_TAG master)
FetchContent_MakeAvailable(slook)

# The core: what the firmware compiles of this repository that needs no chip.
add_library(kvasir_probe_core INTERFACE)
target_include_directories(kvasir_probe_core INTERFACE ${KVASIR_PROBE_ROOT}/src ${UC_LOG_ROOT}/src)
target_link_libraries(kvasir_probe_core INTERFACE kvasir::sdk kvasir::swd aglio::aglio mp-units::mp-units)
add_library(kvasir_probe::core ALIAS kvasir_probe_core)

# The core's platform without a board (host/kvasir_probe/sim): kvasir_devices' simulated target as the Phy.
add_library(kvasir_probe_sim INTERFACE)
target_include_directories(kvasir_probe_sim INTERFACE ${KVASIR_PROBE_ROOT}/host ${KVASIR_DEVICES_ROOT}/test/swd)
target_link_libraries(kvasir_probe_sim INTERFACE kvasir_probe::core)
add_library(kvasir_probe::sim ALIAS kvasir_probe_sim)

# kvasir_probe_test(<name> <source>...): a host test on the simulated platform, with the firmware's warning set (the
# SDK's list) and, on clang, ASan + UBSan. The warning set of what compiles the core. gcc 16 at -O3 follows a failed
# pack of aglio into the static vector's fill (`buffer.resize(startSize)`, inlined into Probe::serve) and reports a
# memset of 2^64 - 4 bytes there: a path that cannot be - a resize to the size before never grows - so that one warning
# is off for gcc.
function(kvasir_probe_flags target)
    kvasir_host_test_flags(${target} GCC_OPTIONS -Wno-stringop-overflow)
endfunction()

# Every test may take uc_log's test client (uc_log/tests/support/ProbeTestClient.hpp: its ClientSession, the client's
# side of the wire as the printer writes and reads it), from the uc_log the SDK brings or UC_LOG_ROOT names.
function(kvasir_probe_test name)
    add_executable(${name} ${ARGN})
    target_link_libraries(${name} PRIVATE kvasir_probe::sim kvasir::test_support)
    target_include_directories(${name} PRIVATE ${UC_LOG_ROOT}/tests)
    kvasir_probe_flags(${name})
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES TIMEOUT 120)
endfunction()

# requests carried out on the target: sessions, attach, memory, the core, resets, the raw layer, events
kvasir_probe_test(service_test service_test.cpp)
# what the probe says of itself beside the wire protocol: the diagnostics page's lines, the answer to a search, the
# status handed between the cores (core/StatusPage.hpp)
kvasir_probe_test(status_page_test status_page_test.cpp)
# the diagnostics page (core/DiagnosticsPage.hpp) on a scripted connection: its length, its pieces as the send ring
# takes them, a client that does not read, the refusals
kvasir_probe_test(diagnostics_page_test diagnostics_page_test.cpp)
# the ring the clients' streams are fed from: cursors, a subscriber that holds the producer back, one that is passed
kvasir_probe_test(stream_ring_test stream_ring_test.cpp)
# RTT on the probe: the pump on the simulated target's rings, its requests, what it tells on the stream
kvasir_probe_test(rtt_test rtt_test.cpp)
# the profiler: its table, a profile on a scripted target against streams that take everything, nothing or a block at a
# time, and the profile requests on the simulated cores
kvasir_probe_test(profile_test profile_test.cpp)
# waits that go on: what ends one, and the Wait request - answered at once or by a later look, by the value, the time or
# a target that is gone
kvasir_probe_test(wait_test wait_test.cpp)
# flashing through the probe: the flash requests in every state, the target the flashing client's alone, a failed
# sector, a lost link, a client that goes away in the middle - on kvasir_devices' simulated RP2350 with its boot ROM and
# flash
kvasir_probe_test(flash_test flash_test.cpp)
# CMSIS-DAP (core/CmsisDap.hpp) on the simulated target: OpenOCD's init and connect, transfers with and without a data
# phase, sequences, the reset line, the packets' edges - and the probe's own sessions beside the host's
kvasir_probe_test(dap_test dap_test.cpp)
# the same through bytes: the preambles, frames in pieces, answers that wait for room, the stream channels, a wait's
# answer that comes later, a profile's blocks. The client's side is encoded with a PC's containers, uc_log's host half
# of the wire protocol.
kvasir_probe_test(probe_test probe_test.cpp)
target_include_directories(probe_test PRIVATE ${UC_LOG_ROOT}/host)
# uc_log's ClientSession (uc_log/probe/Session.hpp) against the probe through bytes, as the printer's client talks to
# it: what it writes is what probe_test encodes by hand
kvasir_probe_test(session_test session_test.cpp)
target_include_directories(session_test PRIVATE ${UC_LOG_ROOT}/host)
# the probe as a product: its settings (round trip, refusals, a damaged store, when they take effect), its restart seen
# by two clients, and the update of its firmware - the state machine against a scripted slot (every refusal, every point
# it can be cut at, a check value wrong by a bit, a second updater) and the same through bytes on the simulated
# platform, with the trial of the new image (kept once a client reached it and it worked, given up when none did)
kvasir_probe_test(product_test product_test.cpp)
target_include_directories(product_test PRIVATE ${UC_LOG_ROOT}/host)
# the probe on two cores: the hand-over between the transports' core and the Probe's (Bridge), with a thread on each
# side, and the transports' side of it on a TCP port (TcpChannels)
find_package(Threads REQUIRED)
kvasir_probe_test(bridge_test bridge_test.cpp)
target_link_libraries(bridge_test PRIVATE Threads::Threads)
# the real Probe and its pump on one thread, four clients on the other: two whose connections are cut at any byte, the
# status mailbox, and a restart whose last answer is with its client
kvasir_probe_test(cores_test cores_test.cpp)
target_include_directories(cores_test PRIVATE ${UC_LOG_ROOT}/host)
target_link_libraries(cores_test PRIVATE Threads::Threads)
# Both once more with ThreadSanitizer (it cannot be in one program with ASan): what one thread hands to the other
# without an order, a report and a failed test whichever order the run took. It sees plain memory only - of atomics
# alone, as a Bridge's counters are, it reports nothing -, so both tests put plain words beside each counter that
# publishes something (Beside in bridge_test.cpp, Shared::arrived in cores_test.cpp).
include(CheckCXXSourceCompiles)
set(CMAKE_REQUIRED_FLAGS -fsanitize=thread)
check_cxx_source_compiles("int main() { return 0; }" KVASIR_PROBE_LINKS_TSAN)
unset(CMAKE_REQUIRED_FLAGS)
if(KVASIR_PROBE_LINKS_TSAN)
    foreach(name IN ITEMS bridge_test cores_test)
        kvasir_probe_test(${name}_tsan ${name}.cpp)
        target_include_directories(${name}_tsan PRIVATE ${UC_LOG_ROOT}/host)
        # behind the test flags' own sanitizers: the last one named counts
        target_compile_options(${name}_tsan PRIVATE -fno-sanitize=all -fsanitize=thread -g)
        target_link_options(${name}_tsan PRIVATE -fno-sanitize=all -fsanitize=thread)
        target_link_libraries(${name}_tsan PRIVATE Threads::Threads)
        set_tests_properties(${name}_tsan PROPERTIES TIMEOUT 300)
    endforeach()
else()
    message(STATUS "bridge_test_tsan and cores_test_tsan are left out: this compiler links no ThreadSanitizer")
endif()
# the transports' side on USB (UsbChannels, the probe's device in UsbDevice.hpp): kvasir_devices' fake controller and
# the host it plays, the real Probe or a scripted one behind the Bridges - frames in pieces, a full stream, the cable
# out mid-frame and in again, a new open, no slot, the probe's close, a host that stops reading
kvasir_probe_test(usb_test usb_test.cpp)
target_include_directories(usb_test PRIVATE ${UC_LOG_ROOT}/host ${KVASIR_DEVICES_ROOT}/test
                                            ${KVASIR_DEVICES_ROOT}/test/usb)
target_include_directories(usb_test SYSTEM PRIVATE ${UC_LOG_ROOT}/remote_fmt/string_constant/src)

# The probe behind its own network stack (Kvasir::Net), clients on the other end of a simulated Ethernet: hello, a flood
# to two printers, a cable pulled, a printer that does not read. One thread, simulated time. The simulation is
# kvasir_devices' own (test/net); its log shim stands in for uc_log's macros and has to be found first, and a warning or
# error line of the stack that the test does not expect fails it. The node has the firmware's sizing: its struct as
# ApplicationConfig.hpp has it - a header of the chip's packages, which no host build compiles - written into a header
# of its own.
set(kvasir_probe_application ${KVASIR_PROBE_ROOT}/src/kvasir_probe/rp2350/ApplicationConfig.hpp)
set_property(
    DIRECTORY
    APPEND
    PROPERTY CMAKE_CONFIGURE_DEPENDS ${kvasir_probe_application})
file(READ ${kvasir_probe_application} kvasir_probe_net_traits)
string(FIND "${kvasir_probe_net_traits}" "struct ProbeNetTraits" kvasir_probe_net_traits_at)
if(kvasir_probe_net_traits_at EQUAL -1)
    message(FATAL_ERROR "no struct ProbeNetTraits in ${kvasir_probe_application}: net_test runs with the firmware's")
endif()
string(SUBSTRING "${kvasir_probe_net_traits}" ${kvasir_probe_net_traits_at} -1 kvasir_probe_net_traits)
string(FIND "${kvasir_probe_net_traits}" "\n};" kvasir_probe_net_traits_end)
math(EXPR kvasir_probe_net_traits_end "${kvasir_probe_net_traits_end} + 3")
string(SUBSTRING "${kvasir_probe_net_traits}" 0 ${kvasir_probe_net_traits_end} kvasir_probe_net_traits)
file(
    CONFIGURE
    OUTPUT
    ${CMAKE_CURRENT_BINARY_DIR}/net_traits/ProbeNetTraits.hpp
    CONTENT
    [[#pragma once
// Written by tests/CMakeLists.txt out of src/kvasir_probe/rp2350/ApplicationConfig.hpp.
#include <cstddef>
#include <kvasir/Net/NetTraits.hpp>
#include <kvasir/Net/drivers/W5500Registers.hpp>
#include <kvasir_probe/core/Wire.hpp>

@kvasir_probe_net_traits@
]]
    @ONLY)
# search_test: slook's server, by which the probe is found, on the same stack.
foreach(name IN ITEMS net_test search_test)
    kvasir_probe_test(${name} ${name}.cpp)
    target_include_directories(${name} BEFORE PRIVATE ${KVASIR_DEVICES_ROOT}/test/net/shims)
    target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/net_traits ${UC_LOG_ROOT}/host)
    target_include_directories(${name} SYSTEM PRIVATE ${KVASIR_DEVICES_ROOT}/test/net)
    target_link_libraries(${name} PRIVATE kvasir::net)
    target_compile_definitions(${name} PRIVATE KVASIR_NET_TEST_LOG_VERDICT=1)
    # two <uc_log/uc_log.hpp> on its path, the shim's in front: that is what it is for
    target_compile_options(${name} PRIVATE $<$<CXX_COMPILER_ID:Clang>:-Wno-shadow-header>)
endforeach()
target_link_libraries(search_test PRIVATE slook::slook)

# What the probe takes outside its sessions, fuzzed (fuzz/README.md): an update of its firmware, a CMSIS-DAP debugger's
# packets, and what a target that goes wrong shows it. Where the compiler links libFuzzer (clang); a fixed seed and a
# fixed number of inputs, never a time, from the checked-in seeds into a corpus emptied first - and without what differs
# between two runs of one input: the coverage of the stack's depth (ASLR moves its start) and of compared pointers
# (-use_cmp=0). With assert() in a Release build too: the containers say themselves that one is asked for more than it
# holds, which is inside the probe's own object and nothing AddressSanitizer sees.
set(CMAKE_REQUIRED_FLAGS -fsanitize=fuzzer-no-link)
set(CMAKE_REQUIRED_LINK_OPTIONS -fsanitize=fuzzer-no-link)
check_cxx_source_compiles("int main() { return 0; }" KVASIR_PROBE_HAS_LIBFUZZER)
unset(CMAKE_REQUIRED_FLAGS)
unset(CMAKE_REQUIRED_LINK_OPTIONS)
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
    add_test(NAME fuzz_seeds COMMAND Python3::Interpreter -B ${CMAKE_CURRENT_LIST_DIR}/fuzz/make_seeds.py --check)
endif()
if(KVASIR_PROBE_HAS_LIBFUZZER)
    set(kvasir_probe_fuzz_new ${CMAKE_CURRENT_BINARY_DIR}/fuzz_new)
    add_test(NAME fuzz_new_clean COMMAND ${CMAKE_COMMAND} -E rm -rf ${kvasir_probe_fuzz_new})
    add_test(NAME fuzz_new_mkdir COMMAND ${CMAKE_COMMAND} -E make_directory ${kvasir_probe_fuzz_new}/update
                                         ${kvasir_probe_fuzz_new}/dap ${kvasir_probe_fuzz_new}/target)
    set_tests_properties(fuzz_new_clean fuzz_new_mkdir PROPERTIES FIXTURES_SETUP fuzz_new)
    set_tests_properties(fuzz_new_mkdir PROPERTIES DEPENDS fuzz_new_clean)
    foreach(name IN ITEMS update dap target)
        set(fuzzer fuzz_probe_${name})
        add_executable(${fuzzer} fuzz/${fuzzer}.cpp)
        target_link_libraries(${fuzzer} PRIVATE kvasir_probe::sim)
        target_include_directories(${fuzzer} PRIVATE ${UC_LOG_ROOT}/host)
        kvasir_probe_flags(${fuzzer})
        target_compile_options(${fuzzer} PRIVATE -fsanitize=fuzzer -fno-sanitize-coverage=stack-depth -UNDEBUG)
        target_link_options(${fuzzer} PRIVATE -fsanitize=fuzzer)
        set(corpora ${kvasir_probe_fuzz_new}/${name} ${CMAKE_CURRENT_LIST_DIR}/fuzz/seeds/${name})
        if(IS_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/fuzz/regressions/${name})
            list(APPEND corpora ${CMAKE_CURRENT_LIST_DIR}/fuzz/regressions/${name})
        endif()
        add_test(NAME ${fuzzer} COMMAND ${fuzzer} -runs=20000 -seed=1 -use_cmp=0 -timeout=60 ${corpora})
        set_tests_properties(${fuzzer} PROPERTIES FIXTURES_REQUIRED fuzz_new TIMEOUT 600)
    endforeach()
else()
    message(STATUS "fuzz_probe_update, _dap and _target are left out: this compiler links no libFuzzer")
endif()

# The simulated probe as a TCP server (host/kvasir_probe/sim/SimServer.cpp), and probe_sim, the program around it.
add_library(kvasir_probe_sim_server STATIC ${KVASIR_PROBE_ROOT}/host/kvasir_probe/sim/SimServer.cpp
                                           ${KVASIR_PROBE_ROOT}/host/kvasir_probe/sim/SimSide.cpp)
target_link_libraries(kvasir_probe_sim_server PRIVATE kvasir_probe::sim slook::slook)
target_include_directories(kvasir_probe_sim_server PUBLIC ${KVASIR_PROBE_ROOT}/host)
kvasir_probe_flags(kvasir_probe_sim_server)

add_executable(probe_sim ${KVASIR_PROBE_ROOT}/host/probe_sim.cpp)
# (the simulated chip's flash parts for --flash-chip and --fail-stage, and the simulated probe's images: SimProduct.hpp)
target_link_libraries(probe_sim PRIVATE kvasir_probe_sim_server kvasir_probe::sim)
# the debug key's text (--debug-key-file): uc_log's header, as the printer reads it
target_include_directories(probe_sim PRIVATE ${UC_LOG_ROOT}/src)
kvasir_probe_flags(probe_sim)
# its command line: what it takes, and what it refuses
kvasir_probe_test(probe_sim_options_test probe_sim_options_test.cpp)

# OpenOCD, the program, on probe_sim over CMSIS-DAP on TCP with its own target/rp2350.cfg (openocd_e2e.py): init, halt,
# registers, memory, resume. It needs an OpenOCD with the cmsis-dap TCP backend (`cmsis-dap backend tcp`), which no
# release has (0.12.0 is the newest): a build of OpenOCD master named here, as openocd_build.sh makes one. Empty (the
# default): left out.
set(KVASIR_PROBE_OPENOCD
    ""
    CACHE FILEPATH "an OpenOCD with 'cmsis-dap backend tcp' and target/rp2350.cfg, for openocd_e2e (empty: left out)")
if(KVASIR_PROBE_OPENOCD)
    find_package(Python3 COMPONENTS Interpreter)
    # the backend and the target configuration both there: parsed, nothing connected
    execute_process(
        COMMAND ${KVASIR_PROBE_OPENOCD} -c "adapter driver cmsis-dap" -c "cmsis-dap backend tcp" -f target/rp2350.cfg -c
                shutdown
        RESULT_VARIABLE kvasir_probe_openocd_parsed
        OUTPUT_QUIET ERROR_QUIET
        TIMEOUT 60)
    if(NOT kvasir_probe_openocd_parsed EQUAL 0)
        message(FATAL_ERROR "KVASIR_PROBE_OPENOCD=${KVASIR_PROBE_OPENOCD} has no 'cmsis-dap backend tcp' or no "
                            "target/rp2350.cfg: OpenOCD master is needed. Empty it to leave openocd_e2e out.")
    endif()
    if(NOT Python3_FOUND)
        message(FATAL_ERROR "openocd_e2e needs Python 3")
    endif()
    add_test(NAME openocd_e2e COMMAND Python3::Interpreter -B ${CMAKE_CURRENT_LIST_DIR}/openocd_e2e.py --probe-sim
                                      $<TARGET_FILE:probe_sim> --openocd ${KVASIR_PROBE_OPENOCD})
    set_tests_properties(openocd_e2e PROPERTIES TIMEOUT 300)
else()
    message(STATUS "openocd_e2e is left out: KVASIR_PROBE_OPENOCD names no OpenOCD (tests/openocd_build.sh makes one)")
endif()

# The whole way: the printer's transport and client (uc_log's host side, with what its own CMakeLists finds or fetches
# for it - Boost.Asio, fmt) over TCP to that server. Off: no part of uc_log's host build is configured.
option(KVASIR_PROBE_PRINTER_TESTS "the tests that talk to the simulated probe with the printer's client" ON)
if(KVASIR_PROBE_PRINTER_TESTS)
    set(UC_LOG_BUILD_TESTS
        OFF
        CACHE BOOL "" FORCE)
    set(JLINK_USE_FAKE_DLL
        ON
        CACHE BOOL "" FORCE)
    add_subdirectory(${UC_LOG_ROOT} uc_log_build EXCLUDE_FROM_ALL)
    if(NOT TARGET uc_log::probe)
        message(
            FATAL_ERROR
                "the uc_log at ${UC_LOG_ROOT} has no client for a probe (target uc_log::probe): it is older than this "
                "repository's protocol. Update it, or configure with -DKVASIR_PROBE_PRINTER_TESTS=OFF for the tests "
                "that need none.")
    endif()
    add_executable(tcp_test tcp_test.cpp)
    # uc_log's test support: its CHECK and case runner, as its own tests of the client use them
    target_include_directories(tcp_test PRIVATE ${UC_LOG_ROOT}/tests)
    target_link_libraries(tcp_test PRIVATE kvasir_probe_sim_server uc_log::probe jlink::jlink)
    # uc_log's host warning set: this file is the printer's side of the wire
    target_add_default_build_options(tcp_test PRIVATE)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        # the server it links is built with the core's sanitizers
        target_link_options(tcp_test PRIVATE -fsanitize=address,undefined)
    endif()
    add_test(NAME tcp_test COMMAND tcp_test)
    set_tests_properties(tcp_test PROPERTIES TIMEOUT 120)

    # probe_update, the tool that writes a probe's own firmware (host/probe_update.cpp): the update protocol on its own
    # socket, the printer's client for the Status after it. Tested on probe_sim the way a user runs both
    # (update_e2e.py): an update kept, one whose image never comes up, one whose Commit reply is lost (probe_update
    # looks instead of giving up), one refused.
    add_executable(probe_update ${KVASIR_PROBE_ROOT}/host/probe_update.cpp)
    target_link_libraries(probe_update PRIVATE uc_log::probe)
    target_add_default_build_options(probe_update PRIVATE)
    # probe_config, a probe's settings read and its name set (host/probe_config.cpp): through the printer's client, a
    # SettingsWrite and a Reboot, then the probe reached again. On probe_sim as a user runs it (config_e2e.py).
    add_executable(probe_config ${KVASIR_PROBE_ROOT}/host/probe_config.cpp)
    target_link_libraries(probe_config PRIVATE uc_log::probe)
    target_add_default_build_options(probe_config PRIVATE)
    find_package(Python3 COMPONENTS Interpreter)
    if(Python3_FOUND)
        add_test(NAME config_e2e COMMAND Python3::Interpreter -B ${CMAKE_CURRENT_LIST_DIR}/config_e2e.py --probe-sim
                                         $<TARGET_FILE:probe_sim> --probe-config $<TARGET_FILE:probe_config>)
        set_tests_properties(config_e2e PROPERTIES TIMEOUT 300)
        add_test(NAME update_e2e COMMAND Python3::Interpreter -B ${CMAKE_CURRENT_LIST_DIR}/update_e2e.py --probe-sim
                                         $<TARGET_FILE:probe_sim> --probe-update $<TARGET_FILE:probe_update>)
        set_tests_properties(update_e2e PROPERTIES TIMEOUT 300)
    endif()

    # uc_log_probe_tool, the program (uc_log's one-shot client: list, status, attach, halt, go, reset, flash, verify,
    # erase, dump, read, write), on probe_sim --flash as a firmware tree's flash_<target>, reset and connect run it:
    # with a target's printer arguments (tool_e2e.py). uc_log's targets are not part of `all` here, so the tool is
    # named.
    if(Python3_FOUND AND TARGET uc_log_probe_tool)
        add_custom_target(kvasir_probe_tool ALL DEPENDS uc_log_probe_tool)
        add_test(
            NAME tool_e2e
            COMMAND Python3::Interpreter -B ${CMAKE_CURRENT_LIST_DIR}/tool_e2e.py --probe-sim $<TARGET_FILE:probe_sim>
                    --probe-tool $<TARGET_FILE:uc_log_probe_tool> --uc-log-tools ${UC_LOG_ROOT}/tools)
        set_tests_properties(tool_e2e PROPERTIES TIMEOUT 300)
        # A flashing end to end through the tool and probe_sim --flash (flash_e2e.py): changed, unchanged and one sector
        # of many; cut at points over its run and done again; a second client beside it; an image beyond the chip; a
        # part without a row.
        add_test(NAME flash_e2e COMMAND Python3::Interpreter -B ${CMAKE_CURRENT_LIST_DIR}/flash_e2e.py --probe-sim
                                        $<TARGET_FILE:probe_sim> --probe-tool $<TARGET_FILE:uc_log_probe_tool>)
        set_tests_properties(flash_e2e PROPERTIES TIMEOUT 600)
        # The product tools of tools/ (tools_e2e.py): a probe's board installed with the partition table and the image
        # in slot A, through a probe and through a J-Link (a JLinkExe of the test's own), several probes updated in one
        # go.
        add_test(
            NAME tools_e2e
            COMMAND Python3::Interpreter -B ${CMAKE_CURRENT_LIST_DIR}/tools_e2e.py --probe-sim $<TARGET_FILE:probe_sim>
                    --probe-tool $<TARGET_FILE:uc_log_probe_tool> --probe-update $<TARGET_FILE:probe_update>)
        set_tests_properties(tools_e2e PROPERTIES TIMEOUT 600)
    endif()

    # The printer itself, the program, on probe_sim with a firmware that logs (printer_e2e.py): both started as a user
    # starts them, the printer's log files read. uc_log's targets are not part of `all` here, so the printer is named.
    # Off: the printer and its window are not built (most of this tree's build time).
    option(KVASIR_PROBE_PRINTER_E2E "the test that runs uc_log_printer, the program, on probe_sim" ON)
    find_package(Python3 COMPONENTS Interpreter)
    if(NOT KVASIR_PROBE_PRINTER_E2E)
        message(STATUS "printer_e2e is left out: KVASIR_PROBE_PRINTER_E2E is off")
    elseif(Python3_FOUND AND TARGET uc_log_printer)
        add_custom_target(kvasir_probe_printer ALL DEPENDS uc_log_printer)
        add_test(
            NAME printer_e2e
            COMMAND
                Python3::Interpreter -B ${CMAKE_CURRENT_LIST_DIR}/printer_e2e.py --probe-sim $<TARGET_FILE:probe_sim>
                --printer $<TARGET_FILE:uc_log_printer> --probe-config $<TARGET_FILE:probe_config> --uc-log-tools
                ${UC_LOG_ROOT}/tools)
        set_tests_properties(printer_e2e PROPERTIES TIMEOUT 900)
        # kvasir_bench.py (the SDK's bench tool) on a tree whose target sits on a Kvasir probe, with that printer and
        # probe_sim --flash (bench_e2e.py): cycle, flash, reset, wait-for, two printers on one probe, --debug-probe.
        if(EXISTS ${KVASIR_ROOT}/tools/kvasir_bench.py)
            add_test(
                NAME bench_e2e
                COMMAND
                    Python3::Interpreter -B ${CMAKE_CURRENT_LIST_DIR}/bench_e2e.py --probe-sim $<TARGET_FILE:probe_sim>
                    --printer $<TARGET_FILE:uc_log_printer> --kvasir-bench ${KVASIR_ROOT}/tools/kvasir_bench.py)
            set_tests_properties(bench_e2e PROPERTIES TIMEOUT 600)
        endif()
        # That printer started on a ring that filled up before (full_ring_e2e.py): the record cut at its end is said as
        # the target's doing, by what the image's map says. uc_log_probe_tool makes the cut.
        if(TARGET uc_log_probe_tool)
            add_test(
                NAME full_ring_e2e
                COMMAND
                    Python3::Interpreter -B ${CMAKE_CURRENT_LIST_DIR}/full_ring_e2e.py --probe-sim
                    $<TARGET_FILE:probe_sim> --printer $<TARGET_FILE:uc_log_printer> --probe-tool
                    $<TARGET_FILE:uc_log_probe_tool>)
            set_tests_properties(full_ring_e2e PROPERTIES TIMEOUT 600)
        endif()
    else()
        message(STATUS "printer_e2e is left out: it needs Python 3 and uc_log's printer")
    endif()
endif()
