#!/bin/sh
# OpenOCD as openocd_e2e.py needs it: with the cmsis-dap TCP backend and target/rp2350.cfg, which no release has. The
# source of one commit of OpenOCD's master, built with that backend and installed into <prefix>; then
# `cmake ... -DKVASIR_PROBE_OPENOCD=<prefix>/bin/openocd` has the test.
#
#   openocd_build.sh <prefix> [jobs]
#
# Needs curl, a C compiler, make, autoconf, automake, libtool, pkgconf, texinfo and jimtcl (Arch: base-devel jimtcl).
set -eu
commit=d44415841895cfecd2fc7015b1e8e47021cd9d1b
[ $# -ge 1 ] || {
    sed -n '2,8p' "$0" >&2
    exit 2
}
mkdir -p "$1"
prefix=$(cd "$1" && pwd)
jobs=${2:-$(nproc)}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
curl -sSfL --retry 5 -o "$work/openocd.tar.gz" "https://github.com/openocd-org/openocd/archive/$commit.tar.gz"
mkdir "$work/source"
tar -xzf "$work/openocd.tar.gz" -C "$work/source" --strip-components=1
cd "$work/source"
# (its submodules are jimtcl, which the system has, and a library for J-Links, which nothing here needs)
./bootstrap nosubmodule
# a compiler newer than the commit may warn of more than its authors saw
./configure --prefix="$prefix" --disable-werror --enable-cmsis-dap-tcp
make -j"$jobs"
make install
"$prefix/bin/openocd" -c "adapter driver cmsis-dap" -c "cmsis-dap backend tcp" -f target/rp2350.cfg -c shutdown
