cmake_minimum_required(VERSION 3.28)

# The probe's firmware: an RP2350 with a W5500 (src/kvasir_probe/rp2350). The host tests and probe_sim are another
# project, tests/.
#
# Kvasir_SDK: KVASIR_ROOT (variable or environment), else the checkout next to this repository, else fetched; the chip
# package and kvasir_devices the same way (kvasir_locate: Kvasir_SDK cmake/kvasir_locate.cmake)
if(NOT KVASIR_ROOT AND DEFINED ENV{KVASIR_ROOT})
    set(KVASIR_ROOT "$ENV{KVASIR_ROOT}")
endif()
if(NOT KVASIR_ROOT AND EXISTS "${CMAKE_CURRENT_LIST_DIR}/../Kvasir_SDK/cmake/kvasir_locate.cmake")
    get_filename_component(KVASIR_ROOT "${CMAKE_CURRENT_LIST_DIR}/../Kvasir_SDK" ABSOLUTE)
elseif(NOT KVASIR_ROOT)
    include(FetchContent)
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
kvasir_locate(USE_ENVIRONMENT SDK_SUBMODULES ALL CHIP chip_rp2350 DEVICES)

include(${KVASIR_ROOT}/cmake/kvasir.cmake)

project(
    "kvasir_probe"
    VERSION 0.1.0
    DESCRIPTION "A network SWD debug probe: RP2350 + W5500")

include(${KVASIR_ROOT}/cmake/util.cmake)

# Kvasir::Swd, Kvasir::Net and the W5500 driver
add_subdirectory(${KVASIR_DEVICES_ROOT} ${CMAKE_BINARY_DIR}/kvasir_devices_build)

# slook: multicast service discovery (header-only), slook::kvasir_net its adapter onto Kvasir::Net. SLOOK_ROOT, else the
# checkout next to this repository, else fetched. After util.cmake, which adds uc_log and with it aglio: slook takes the
# aglio the project has and fetches one only when there is none.
if(NOT SLOOK_ROOT AND IS_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/../slook")
    get_filename_component(SLOOK_ROOT "${CMAKE_CURRENT_LIST_DIR}/../slook" ABSOLUTE)
elseif(NOT SLOOK_ROOT)
    include(FetchContent)
    FetchContent_Declare(
        slook
        GIT_REPOSITORY https://github.com/dominicpoeschko/slook.git
        GIT_TAG master
        GIT_SHALLOW TRUE
        SOURCE_SUBDIR fetch-only)
    FetchContent_MakeAvailable(slook)
    set(SLOOK_ROOT "${slook_SOURCE_DIR}")
endif()
message(STATUS "slook: SLOOK_ROOT=${SLOOK_ROOT}")
add_subdirectory(${SLOOK_ROOT} ${CMAKE_BINARY_DIR}/slook_build)

# CORE1_STACK_SIZE makes the image a two-core one (KVASIR_MULTICORE: the atomic shim and the queues in their cross-core
# forms) and is core 1's whole stack: the network loop runs there, and core 1's fault handler below its reserve of 16
# KiB (ApplicationConfig.hpp, with what was measured): 24k leaves the handler 8 KiB. It was 40k, as in the image the
# loop was taken from; the 16 KiB less are the hot code's (HOT_FUNCS, below). The `alive` line logs its high-water mark.
# MIN_STACK_SIZE is core 0's tripwire: the Probe carries a request out on the caller's stack, its buffers are static -
# 16 KiB over a static bound of ~10 KiB - and 20 KiB more, the RAM kept back for hot code into RAM: what the RAM
# optimisation of 2026-12-12 gave back (plans/kvasir_probe/ram/RESULT.md), so that the next growth fails the link here
# and takes its RAM by a decision, instead of the reserve going unnoticed as it did to the stream ring. Code moved into
# RAM takes it from these 20 KiB, said here. (Release has the least over the 36 KiB: RESULT.md section 1.) 36k -> 35k
# (dominic, 2026-12-16): the net stack's RAM code grew 1.25 KiB (12-15..12-16) and release missed the link by ~600 B;
# the static bound is 11.3 KiB (lower bound). 2026-12-23: release was 368 B short of the link again. The profiler's
# slots went from eight bytes to six and its burst has one buffer (core/ProfileTable.hpp, Profiler.hpp), the resolver
# one lookup and one answer (ApplicationConfig.hpp): 10 KiB, no log buffer smaller; release links with about 9 KiB over
# the 35k. The most the network stack's pools had in use is on the diagnostics page ("pool."): read it before one of
# them is cut. 35k -> 32k (2026-12-26): the USB packet path (USB_HOT, core/UsbChannels.hpp's pass) went into RAM, 5.4
# KiB. From flash a flashing over USB took 1.37 to 1.86 s for the same source, by where the linker had put it; in RAM
# 1.36 s in every placement tried. 16 KiB of the 32 are the reserve now; a probe that had flashed all evening had used
# 5.5 KiB. STACK_BOUND_CHECK: a static stack bound over a stack or a fault handler's reserve (ApplicationConfig.hpp)
# fails the link; the notes say what the analysis cannot see. Hot code in RAM (the SDK's HOT_FUNCS ram, set below per
# variant): what every turn of the two loops runs is copied to RAM at boot - core 0's look at the target's log rings
# (the pump, the rings' pass, the debug port's lists, the PIO bursts: SWD_HOT, UC_LOG_RTT_HOT, KVASIR_HOT_FUNC) and core
# 1's per-frame network code (NET_HOT) and per-packet USB code (USB_HOT). From flash the two loops are larger than the
# 16 KiB XIP cache and waited for the flash for most of their fetches: a look at a quiet log every 1.0 ms, 0.46 ms with
# the debug port's path and the network's in RAM (release, measured on the board 2026-12-07;
# plans/kvasir_probe/throughput/r2/, kvasir-printer/probe-pump-rate.md).
kvasir_executable_variants(
    ""
    SOURCES
    src/kvasir_probe/rp2350/main.cpp
    LIBRARIES
    kvasir::devices
    slook::kvasir_net
    CONFIG_HEADER
    src/kvasir_probe/rp2350/kvasir_config.hpp
    MIN_STACK_SIZE
    32k
    CORE1_STACK_SIZE
    24k
    STACK_BOUND_NOTES
    src/kvasir_probe/rp2350/stack_bound.txt
    STACK_BOUND_CHECK
    OPTIMIZATION
    size)

# (HOT_FUNCS ram for the release image only, the one a user runs: the debug and the sanitize image's code is several
# times the size and release_log's with its log lines 7 KiB more than the RAM has; they run it from flash, slower, from
# the same sources)
target_compile_definitions(release PUBLIC KVASIR_HOT_FUNCS_RAM=1)

# A test image that crashes on purpose (core/CrashTest.hpp): PROBE_CRASH how, PROBE_CRASH_LOOP at every start instead of
# once. Never for a probe in use; build it in a tree of its own.
set(PROBE_CRASH
    "none"
    CACHE STRING "A test image that crashes on purpose: none, panic, fault, hang or netHang")
set_property(CACHE PROBE_CRASH PROPERTY STRINGS none panic fault hang netHang)
option(PROBE_CRASH_LOOP "PROBE_CRASH at every start, 5 s in, instead of once" OFF)
if(NOT PROBE_CRASH MATCHES "^(none|panic|fault|hang|netHang)$")
    message(FATAL_ERROR "PROBE_CRASH must be none, panic, fault, hang or netHang, not '${PROBE_CRASH}'")
endif()

foreach(t debug release release_log sanitize)
    if(NOT PROBE_CRASH STREQUAL "none")
        target_compile_definitions(${t} PRIVATE KVASIR_PROBE_CRASH=${PROBE_CRASH}
                                                KVASIR_PROBE_CRASH_LOOP=$<BOOL:${PROBE_CRASH_LOOP}>)
    endif()
    # src: <kvasir_probe/core/...>, the part of the firmware the host tests run
    target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
    # the wire's frequencies are quantities (uc_log/probe/Wire.hpp)
    target_compile_definitions(${t} PRIVATE AGLIO_USE_MP_UNITS)
endforeach()
