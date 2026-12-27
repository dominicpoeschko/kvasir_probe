# Local development helpers for kvasir_probe.
#
# Two things build here.
#
# Without a board: the firmware's core (src/kvasir_probe/core) on a simulated target, as host tests, and probe_sim,
# the simulated probe as a program. One CMake project, tests/; its trees are build/<config>/.
#
#   just              # build + run the tests with clang (-Weverything, ASan + UBSan)
#   just test gcc     # the same with gcc
#   just test-all     # both
#   just sim          # probe_sim on 127.0.0.1, the probe's own ports
#   just tidy         # clang-tidy over the clang trees, the tests' and the firmware's
#
# The firmware for the board (an RP2350 with a W5500: src/kvasir_probe/rp2350), the repository's top-level
# CMakeLists.txt; its tree is build/firmware (build/firmware_gcc, ... for another compiler or library pair). The
# recipes carry the names every Kvasir firmware repository uses:
#
#   just build            # the default variant: release, what a probe runs
#   just build-all        # all four, warning-free
#   just install usb      # into a new board through its debug port, then that board asked on its USB (or host:<address>)
#   just flash release_log && just log release_log    # the same without the question, and the probe's own log
#   just update usb       # the firmware built here, into a running probe - what a printer asks for after a wire change
#   just update usb:0A1B2C3D usb:4D5E6F70 host:192.0.2.7    # into several, one after the other
#
# Kvasir_SDK, the chip package, kvasir_devices and aglio: the checkouts next to this one, else fetched (CMakeLists.txt,
# tests/CMakeLists.txt); the firmware recipes' own tool (fw.py) then comes from a shallow SDK clone in .kvasir_sdk/.
#
# `just --list` shows everything.

set shell := ["bash", "-euo", "pipefail", "-c"]
# Assignments are evaluated when a recipe uses them: the compiler/library mapping (fw.py config) starts python only
# for a recipe that needs a firmware tree.
set lazy := true

root := source_directory()
self := source_file()   # not justfile(): that names the ROOT justfile when loaded as a module
tree := parent_directory(root)
build_root := root / "build"
jobs := num_cpus()

default: test

# --- host: the tests and probe_sim ---------------------------------------------------------------------------------

default_config := "clang"
# what reaches a probe from here, of that tree (host-tools builds them)
probe_update := build_root / default_config / "probe_update"
probe_tool := build_root / default_config / "uc_log_build" / "uc_log_probe_tool"
configs := "clang gcc"

[private]
flags config:
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{ config }}" in
        clang) echo "clang clang++" ;;
        gcc)   echo "gcc g++" ;;
        *)
            echo "unknown config '{{ config }}'; known: {{ configs }}" >&2
            exit 1 ;;
    esac

# Configure build/<config> (once; a configured tree is left as it is)
host-configure config=default_config:
    #!/usr/bin/env bash
    set -euo pipefail
    dir="{{ build_root }}/{{ config }}"
    [ -f "$dir/build.ninja" ] && exit 0
    read -r cc cxx < <(just --justfile "{{ self }}" flags "{{ config }}")
    env CC="$cc" CXX="$cxx" cmake -S "{{ root }}/tests" -B "$dir" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_COMPILE_WARNING_AS_ERROR=ON -DUSE_WARNINGS_AS_ERRORS=ON

# Build everything of a host configuration
host-build config=default_config: (host-configure config)
    cmake --build "{{ build_root }}/{{ config }}" -j {{ jobs }}

# Build and run the tests
test config=default_config: (host-build config)
    ctest --test-dir "{{ build_root }}/{{ config }}" --output-on-failure -j {{ jobs }}

# The tests with every compiler
test-all:
    #!/usr/bin/env bash
    set -euo pipefail
    for config in {{ configs }}; do just --justfile "{{ self }}" test "$config"; done

# The programs the recipes below need of the host tree: probe_update and uc_log_probe_tool, not its tests
host-tools: (host-configure default_config)
    cmake --build "{{ build_root }}/{{ default_config }}" -j {{ jobs }} --target probe_update uc_log_probe_tool

# The simulated probe: a probe on this PC with a simulated RP2350 behind it (Ctrl-C ends it)
sim *args: (host-build default_config)
    "{{ build_root }}/{{ default_config }}/probe_sim" {{ args }}

# Remove a host build tree
host-clean config=default_config:
    rm -rf "{{ build_root }}/{{ config }}"

# --- the firmware ----------------------------------------------------------------------------------------------------

# The ARM compiler: clang (the default) or gcc. `just compiler=gcc build-all` here, or KVASIR_COMPILER=gcc in the
# environment (the work tree's `just compiler=gcc build` sets it for every module).
compiler := env('KVASIR_COMPILER', 'clang')
# The C and C++ libraries: llvm (libc++ + llvm-libc, clang's default) or newlib (libstdc++ + newlib, gcc's default).
libs := env('KVASIR_LIBS', if compiler == "gcc" { "newlib" } else { "llvm" })
compiler_suffix := shell('python3 -B "$1" config --compiler "$2" --libs "$3" suffix', fw, compiler, libs)
compiler_flag := shell('python3 -B "$1" config --compiler "$2" --libs "$3" cmake-flags', fw, compiler, libs)
build_dir := build_root / ("firmware" + compiler_suffix)
# No -j on the cmake --build lines: ninja picks its own parallelism and, under the work tree's `just build`, draws
# from GNU make's shared job pool instead.

# Kvasir_SDK: $KVASIR_ROOT, else the sibling checkout, else a shallow clone of master (no submodules) in .kvasir_sdk/ -
# only for its tools (fw.py, tidy.py), which the recipes need before CMake runs; CMake fetches its own copy into the
# tree's _deps.
sibling_sdk := tree / "Kvasir_SDK"
kvasir_root := env('KVASIR_ROOT', if path_exists(sibling_sdk / "tools" / "fw.py") == "true" { sibling_sdk } else { root / ".kvasir_sdk" })
fw := shell('[ -f "$1/tools/fw.py" ] || [ "$1" != "$2" ] || git clone --quiet --depth 1 https://github.com/kvasir-io/Kvasir_SDK.git "$1" >&2; echo "$1/tools/fw.py"', kvasir_root, root / ".kvasir_sdk")
chip_root := env('CHIP_ROOT', tree / 'chip_rp2350')
devices_root := env('KVASIR_DEVICES_ROOT', tree / 'kvasir_devices')

# Which J-Link the probe's own board hangs on: a serial number or a nickname. Given once, the tree keeps it (_jlink);
# without one, flash, install and log are refused: "the only one connected" was the wrong board as soon as there were two.
probe := ""

# The probe's own board on ANOTHER Kvasir probe instead of that J-Link: usb, usb:<serial>, net, net:<name or serial>,
# host:<address>[:<port>], or jlink for the J-Link again (the SDK's KVASIR_DEBUG_PROBE; empty there = the J-Link).
# The tree's cache is the record, this variable a wish: given (`just debug_probe=usb ... cycle`, `just ... set-probe usb`)
# it is applied to the tree, new or not, and said; not given, the tree stays where it is - through `reconfigure` too.
# flash and log follow the tree.
debug_probe := ""
# What the tree's cache says, read before the call's first recipe runs (just evaluates assignments first): `clean`
# takes the cache, and the configure behind it puts the tree on the same probe.
tree_debug_probe := shell('sed -n "s/^KVASIR_DEBUG_PROBE:[A-Z]*=//p" "$1/CMakeCache.txt" 2>/dev/null || true', build_dir)

variants := "debug release release_log sanitize"
# release: nothing reads a probe's own log but a developer of it
default_variant := "release"
# the variant `just log` reads: one with log strings
log_variant := "release_log"
partition_table := root / "src/kvasir_probe/rp2350/partition_table.bin"

# Wipe a firmware tree the checkout outgrew (Kvasir_SDK/tools/fw.py guard)
[private]
guard:
    @python3 -B "{{ fw }}" guard --tree "{{ build_dir }}" --source "{{ root }}"

# Configure the firmware tree if it is not configured yet (no-op afterwards)
configure: guard
    #!/usr/bin/env bash
    set -euo pipefail
    # build.ninja, not CMakeCache.txt: an interrupted configure leaves a cache and no build files.
    if [ -f "{{ build_dir }}/build.ninja" ]; then
        # A debug_probe= given for a tree that exists is applied, and said (Kvasir_SDK/tools/fw.py).
        python3 -B "{{ fw }}" debug-probe --tree "{{ build_dir }}" --want '{{ debug_probe }}'
        exit 0
    fi
    # The probe a new tree is on: debug_probe, else what the tree said before it was wiped (Kvasir_SDK/tools/fw.py).
    debug_probe=$(python3 -B "{{ fw }}" debug-probe --first --tree "{{ build_dir }}" --want '{{ debug_probe }}' --before '{{ tree_debug_probe }}')
    # All three roots or none: a half-filled set would mix a sibling SDK with freshly cloned masters of the other two.
    roots=()
    if [ "{{ kvasir_root }}" != "{{ root }}/.kvasir_sdk" ] && [ -d "{{ chip_root }}" ] && [ -d "{{ devices_root }}" ]; then
        roots=(-DKVASIR_ROOT="{{ kvasir_root }}"
               -DCHIP_ROOT="{{ chip_root }}"
               -DKVASIR_DEVICES_ROOT="{{ devices_root }}")
    else
        echo "==> no sibling checkouts; FetchContent will clone into {{ build_dir }}/_deps"
    fi
    # CC/CXX are for the NATIVE sub-builds (uc_log_printer, svd_converter); the ARM toolchain file is chosen by the
    # SDK from COMPILE_TARGET.
    env CC=clang CXX=clang++ cmake -S "{{ root }}" -B "{{ build_dir }}" -G Ninja \
        {{ compiler_flag }} \
        "${roots[@]}" \
        -DUSE_FORCE_FETCH=ON \
        ${debug_probe:+-DKVASIR_DEBUG_PROBE="$debug_probe"} \
        {{ if probe == "" { "" } else { "-DJLINK_PROBE='" + probe + "'" } }}

# Put the firmware tree on a Kvasir debug probe - usb, usb:<serial>, net, net:<name or serial>, host:<address>[:<port>] - or back on its J-Link (jlink); nothing is wiped
set-probe where: configure
    @python3 -B "{{ fw }}" debug-probe --tree "{{ build_dir }}" --want '{{ where }}' --report

# Build one firmware variant (incremental)
build variant=default_variant: configure
    cmake --build "{{ build_dir }}" --target {{ variant }}

# Build all four firmware variants. Silence is the pass condition - a warning is a failure.
build-all: configure
    @python3 -B "{{ fw }}" build-all --tree "{{ build_dir }}" --ok "all four variants built warning-free" -- {{ variants }}

# Which J-Link the board is on, asked before anything touches it (Kvasir_SDK/tools/fw.py): `just probe=<nickname or
# serial> ...` puts the tree on it, and there it stays; no name anywhere is refused. Nothing to ask on a Kvasir probe.
[private]
_jlink: configure
    @python3 -B "{{ fw }}" jlink --tree "{{ build_dir }}" --want '{{ probe }}'

# Build a variant and write it into the probe's board through what its tree is on (a J-Link, unless set-probe says a probe): the partition table, the image in slot A, slot B empty - tools/install_probe.py; the tree's own target flash_<variant> would write the image over the partition table, and the probe take no update any more. Through a Kvasir probe on USB: end `just log` first, one program at a time holds that probe
flash variant=default_variant: _jlink host-tools (build variant)
    @python3 -B "{{ root }}/tools/install_probe.py" --build "{{ build_dir }}" --variant '{{ variant }}' \
        --table "{{ partition_table }}" --probe-tool "{{ probe_tool }}"

# A new probe: flash, and then the probe itself asked, on its own way - where: usb (this board, by its chip's id, however many probes are there), usb:<serial>, host:<address>[:<port>] - until it runs the image and takes updates. One line at the end says so, or what is wrong
install where variant=default_variant: _jlink host-tools (build variant)
    @python3 -B "{{ root }}/tools/install_probe.py" --build "{{ build_dir }}" --variant '{{ variant }}' \
        --table "{{ partition_table }}" --probe-tool "{{ probe_tool }}" \
        --probe-update "{{ probe_update }}" --check '{{ where }}'

# Run uc_log_printer against a variant's log (the probe's own log, through what its tree is on). Not f and F in its window: they write the image over the partition table, as flash_<variant> does
log variant=log_variant: _jlink
    @echo '==> do not flash from the window (f, F): it writes the image over the partition table, and the probe takes no update any more. End the log, then: just flash {{ variant }}'
    cmake --build "{{ build_dir }}" --target log_{{ variant }}

# Build a variant (release if none is named) and send it to every probe named, one after the other, over their own update protocol: `just update usb:0A1B2C3D host:192.0.2.7 [variant]` - usb, usb:<serial>, host:<address>[:<port>]. At the end every one is asked whether it runs that image (tools/update_probes.py). What a printer names when the probe speaks another wire schema than it: the image is built from the uc_log this checkout builds with
update +where: host-tools
    #!/usr/bin/env bash
    set -euo pipefail
    set -f   # an address in brackets is no pattern
    variant='{{ default_variant }}'
    to=()
    for word in {{ where }}; do
        case " {{ variants }} " in
            *" $word "*) variant="$word" ;;
            *) to+=("$word") ;;
        esac
    done
    just --justfile "{{ self }}" compiler='{{ compiler }}' libs='{{ libs }}' build "$variant"
    python3 -B "{{ root }}/tools/update_probes.py" --image "{{ build_dir }}/${variant}_flash.bin" \
        --probe-update "{{ probe_update }}" --probe-tool "{{ probe_tool }}" "${to[@]}"

# --- clang-tidy ------------------------------------------------------------------------------------------------------

# Kvasir_SDK/tools/tidy.py with the SDK's .clang-tidy over the tests' clang tree (the core, in the tests) and, once it is
# configured (`just configure`), the firmware's (the board's side): findings in this repository fail, the libraries'
# count as foreign. `just tidy --changed`, `just tidy --fix`, `--audit <check>`, `--only '<glob>'`.
# clang-tidy over this repository's clang trees (exit 0 clean, 1 findings)
[positional-arguments]
tidy *args: (host-configure default_config)
    #!/usr/bin/env bash
    set -euo pipefail
    trees=()
    while read -r t; do trees+=(--tree "$t"); done < <(just --justfile "{{ self }}" tidy-trees)
    exec python3 -B "{{ parent_directory(fw) }}/tidy.py" "${trees[@]}" --repo "{{ root }}" \
        {{ if path_exists(tree / "tools" / "tidy_keep_workspace.toml") == "true" { "--overlay '" + tree / "tools" / "tidy_keep_workspace.toml" + "'" } else { "" } }} "$@"

# The configured clang trees `tidy` reads, one per line (a work tree's `just tidy` collects them)
tidy-trees:
    #!/usr/bin/env bash
    set -euo pipefail
    d=$(KVASIR_COMPILER=clang KVASIR_LIBS=llvm just --justfile "{{ self }}" --evaluate build_dir)
    for t in "{{ build_root }}/{{ default_config }}" "$d"; do
        [ ! -f "$t/compile_commands.json" ] || echo "$t"
    done

# Remove the firmware tree
clean:
    rm -rf "{{ build_dir }}"

# Remove every build tree and the cloned SDK tools (.kvasir_sdk/)
clean-all:
    rm -rf "{{ build_root }}" "{{ root }}/.kvasir_sdk"
