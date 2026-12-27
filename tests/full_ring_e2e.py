#!/usr/bin/env python3
"""uc_log_printer, the program, on a simulated target whose ring filled up before the printer came.

An image of uc_log that counts no lost lines (LossPolicy::Silent: its map has no loss ledger) cuts the record its full
ring has no room for. probe_sim's firmware (host/kvasir_probe/sim/SimFirmware.hpp) waits for room instead, so the case
cuts the ring's last record itself, by uc_log_probe_tool: its end is written over while the ring is full. A printer
started on that ring has every other line once, in order, and says the bytes once as what the target cut - and as damage
where the image's map has a loss ledger, for such an image cuts no record. That the printer takes this from the map it is
given is what no test of its parts shows.

Real programs, real sockets; every wait is for a state (printer_e2e.py, whose Sim and Printer these are).

    full_ring_e2e.py --probe-sim <probe_sim> --printer <uc_log_printer> --probe-tool <uc_log_probe_tool> [case ...]
"""
import argparse
import pathlib
import re
import struct
import subprocess
import sys
import tempfile

import printer_e2e
from printer_e2e import TIMEOUT, Printer, Sim, check, wait_for

# SimFirmware.hpp: the control block, its one up ring's descriptor behind the 24 bytes of its header, the ring
DESCRIPTOR = 0x2000_1000 + 24
RING = 0x2000_2000
RING_SIZE = 4096
RECORD_END = 0xAA
RECORD_SIZE = 14  # from line 128 on; the ring takes more lines than that
# a loss ledger of a log backend with one interrupt level, in RAM the firmware leaves at 0
LEDGER = ("20000300 20000300       10     1                 "
          "uc_log::Detail::LossMembers<Backend, Log, 1u>::lossLedger\n")
CUT = "ring was full when this session began"
DAMAGE = re.compile(r"corrupted data|resync|damaged frame")


def tool(tools, sim, *command):
    done = subprocess.run(
        [tools.probe_tool, *command, "--host", f"127.0.0.1:{sim.port}", "--device", "RP2350_M33_0",
         "--speed", "25000"], capture_output=True, text=True, timeout=TIMEOUT, check=False)
    if done.returncode != 0:
        raise RuntimeError(
            f"{' '.join(command)}: exit {done.returncode}: {done.stderr}")
    return done.stdout


def read(tools, sim, address, size):
    """`size` bytes of the target's memory: the tool prints lines of an address and the bytes from there on."""
    said = tool(tools, sim, "read", hex(address), str(size))
    return bytes.fromhex("".join(re.findall(r"^0x[0-9a-f]{8}:(.*)$", said, re.MULTILINE)))


def full(tools, sim):
    """Where in the ring its last byte is, once it has no room for the firmware's next record; None: it has."""
    _, _, _, written, taken, _ = struct.unpack(
        "<6I", read(tools, sim, DESCRIPTOR, 24))
    room = (taken + RING_SIZE - written - 1) % RING_SIZE
    return RING + (written - 1) % RING_SIZE if room < RECORD_SIZE else None


def full_ring(tools, directory, name, more_map, counts):
    sim = Sim(tools.probe_sim, directory, "--period-ms", "1")
    try:
        map_file = sim.files / "sim.map"
        map_file.write_text(map_file.read_text() + more_map)
        at = wait_for("full ring", lambda: full(tools, sim))
        word = bytearray(read(tools, sim, at & ~3, 4))
        check(word[at % 4] == RECORD_END,
              f"{name}: the ring's last byte ends a record")
        word[at % 4] = 0
        tool(tools, sim, "write", hex(at & ~3),
             hex(int.from_bytes(word, "little")))
        printer = Printer(tools.printer, sim, directory / "printer")
        try:
            wait_for("1000 lines in the printer's log",
                     lambda: printer.has(1000))
        finally:
            printer.stop()
    finally:
        sim.stop()
    lines = printer.lines()
    status = printer.status()
    missing = sorted(set(range(lines[-1] + 1)) - set(lines))
    check(len(missing) == 1 and lines == sorted(set(lines)),
          f"{name}: every line once, in order, but the one whose end is gone (missing: {missing[:20]})")
    cuts, damage = status.count(CUT), len(DAMAGE.findall(status))
    if counts:
        check(cuts == 0 and damage != 0,
              f"{name}: an image that counts its losses cuts no record: said as damage ({cuts} cuts, {damage} damage)")
    else:
        check(cuts == 1 and damage == 0,
              f"{name}: said once, as what the target cut ({cuts} cuts, {damage} damage)")


def silent(tools, directory):
    """An image whose map has no loss ledger."""
    full_ring(tools, directory, "silent", "", False)


def counted(tools, directory):
    """One with a loss ledger."""
    full_ring(tools, directory, "counted", LEDGER, True)


CASES = {"silent": silent, "counted": counted}


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--probe-sim", required=True, type=pathlib.Path)
    parser.add_argument("--printer", required=True, type=pathlib.Path)
    parser.add_argument("--probe-tool", required=True, type=pathlib.Path)
    parser.add_argument("cases", nargs="*",
                        help=f"of {', '.join(CASES)}; default: all")
    tools = parser.parse_args()
    unknown = [name for name in tools.cases if name not in CASES]
    if unknown:
        parser.error(f"no case {unknown[0]!r}")
    for name in tools.cases or CASES:
        with tempfile.TemporaryDirectory(prefix=f"full_ring_e2e_{name}_") as temporary:
            directory = pathlib.Path(temporary)
            before = len(printer_e2e.failures)
            print(f"-- {name}", flush=True)
            try:
                CASES[name](tools, directory)
            except (TimeoutError, RuntimeError, subprocess.SubprocessError, OSError) as error:
                check(False, f"{name}: {error}")
            if len(printer_e2e.failures) != before:
                printer_e2e.show(directory)
    if printer_e2e.failures:
        print(f"{len(printer_e2e.failures)} FAILURES")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
