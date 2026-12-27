#!/usr/bin/env python3
"""OpenOCD, the program, on a simulated probe (probe_sim) over CMSIS-DAP on TCP, both started as a user starts them.

OpenOCD's cmsis-dap driver with its TCP backend (`cmsis-dap backend tcp`, in OpenOCD master since 2025, in no release
up to 0.12.0) and its own target/rp2350.cfg, against probe_sim's DAP port (--dap-port: what the probe serves on 4441).
The simulated target is kvasir_devices' RP2350 debug port (DPv3, dormant at power-on) with the two cores' access ports
at 0x2000 and 0x4000 over one RAM; what rp2350.cfg asks beyond that (SYSINFO, the boot ROM for flashing) it does not
model, so nothing here flashes.

One session: init (the dormant wake-up, DPIDR, both cores examined), targets, halt of both cores, a register written and
read, words written and read (one; 20; 300 across a 1 KiB boundary, in commands of up to 1023 bytes with several in
flight), bytes and halfwords (packed transfers), DHCSR read, resume (both running), halt again with the register kept,
shutdown (exit 0). OpenOCD sends all of it as DAP_Transfer: its DAP_TransferBlock needs a packet of identical
operations, and a TAR write is in every one (counted through a proxy) - dap_test covers TransferBlock. A second
session on the same probe_sim: the debugger's channel opened anew, the memory the first wrote still there.

No check depends on how long anything takes: every wait is for a program's end or a file, and a timeout only bounds a
hang. OpenOCD's own servers (gdb, telnet, tcl) are off, so that tests in parallel do not meet on a port.

    openocd_e2e.py --probe-sim <probe_sim> --openocd <openocd>
"""
import argparse
import pathlib
import subprocess
import sys
import tempfile
import time

TIMEOUT = 120.0

failures = []


def check(condition, what):
    if not condition:
        failures.append(what)
        print(f"FAIL: {what}", flush=True)


class Sim:
    """probe_sim on free ports, its DAP port among them."""

    def __init__(self, probe_sim, directory):
        ports = directory / "ports"
        ports.unlink(missing_ok=True)
        self.output = open(directory / "probe_sim.txt", "a")
        self.process = subprocess.Popen([probe_sim, "--port", "0", "--dap-port", "0", "--ports-file", ports],
                                        stdout=self.output, stderr=subprocess.STDOUT)
        deadline = time.monotonic() + TIMEOUT
        while not ports.exists() or len(ports.read_text().split()) < 3:
            if time.monotonic() > deadline or self.process.poll() is not None:
                raise RuntimeError("probe_sim did not start")
            time.sleep(0.02)
        # control, stream, DAP (probe_sim.cpp: --ports-file)
        self.dapPort = int(ports.read_text().split()[2])

    def stop(self):
        self.process.terminate()
        self.process.wait(timeout=TIMEOUT)
        self.output.close()


def openocd(program, port, commands):
    """OpenOCD with rp2350.cfg on the DAP port, `commands` behind it; its exit code and what it said."""
    arguments = [program,
                 "-c", "adapter driver cmsis-dap", "-c", "cmsis-dap backend tcp",
                 "-c", "cmsis-dap tcp host 127.0.0.1", "-c", f"cmsis-dap tcp port {port}",
                 "-c", "adapter speed 4000",
                 "-c", "gdb_port disabled", "-c", "telnet_port disabled", "-c", "tcl_port disabled",
                 "-f", "target/rp2350.cfg"]
    for command in commands:
        arguments += ["-c", command]
    run = subprocess.run(arguments, capture_output=True,
                         text=True, timeout=TIMEOUT)
    text = run.stdout + run.stderr
    print(text, flush=True)
    return run.returncode, text


def said(text, marker):
    """The rest of the line `echo "<marker> ..."` printed, or None."""
    for line in text.splitlines():
        if line.startswith(marker + " "):
            return line[len(marker) + 1:].strip()
    return None


def numbers(text):
    """The numbers of a read_memory's answer, or None."""
    return None if text is None else [int(n, 16) for n in text.split()]


def states():
    return 'echo "STATE [rp2350.cm0 curstate] [rp2350.cm1 curstate]"'


def debugSession(program, sim):
    words = " ".join(str(n) for n in range(1, 21))
    many = " ".join(str(0x1000_0000 + n) for n in range(300))
    code, text = openocd(program, sim.dapPort, [
        "init",
        "targets",
        "halt",
        # the second core's halt shows at its next poll, which OpenOCD's timer would make: made here
        "rp2350.cm1 arp_poll",
        states(),
        'echo "PC [capture {reg pc}]"',
        "reg r0 0xcafef00d",
        "mww 0x20000000 0x12345678",
        'echo "WORD [read_memory 0x20000000 32 1]"',
        f"write_memory 0x20000100 32 {{{words}}}",
        'echo "BLOCK [read_memory 0x20000100 32 20]"',
        f"write_memory 0x20001F00 32 {{{many}}}",
        'echo "MANY [read_memory 0x20001F00 32 300]"',
        "mwb 0x20000201 0xab",
        "mwh 0x20000206 0xbeef",
        'echo "BYTES [read_memory 0x20000200 8 8]"',
        'echo "HALVES [read_memory 0x20000202 16 3]"',
        'echo "PAIR [read_memory 0x20000200 32 2]"',
        'echo "DHCSR [read_memory 0xe000edf0 32 1]"',
        "resume",
        states().replace("STATE", "RUNNING"),
        "halt",
        "rp2350.cm1 arp_poll",
        states().replace("STATE", "AGAIN"),
        'echo "R0 [capture {reg r0}]"',
        "resume",
        "shutdown"])
    check(code == 0, f"the session: exit 0 (got {code})")
    check("SWD DPIDR 0x4c013477 DPv3" in text,
          "init: the dormant target woken, its DPIDR read")
    check(text.count("Examination succeed") == 2, "init: both cores examined")
    check("Cortex-M33 r1p0 processor detected" in text,
          "init: core 0's CPUID read through its access port")
    check(said(text, "STATE") == "halted halted",
          f"halt: both cores halted (got {said(text, 'STATE')})")
    check(said(text, "PC") is not None and said(
        text, "PC").startswith("pc (/32): 0x"), "reg pc: read")
    check(numbers(said(text, "WORD")) == [
          0x12345678], f"mww, then a word read (got {said(text, 'WORD')})")
    check(numbers(said(text, "BLOCK")) == list(range(1, 21)),
          f"20 words written and read (got {said(text, 'BLOCK')})")
    check(numbers(said(text, "MANY")) == [0x1000_0000 + n for n in range(300)],
          "300 words across a 1 KiB boundary, in full packets, written and read")
    check(numbers(said(text, "BYTES")) == [0, 0xAB, 0, 0, 0, 0, 0xEF, 0xBE],
          f"bytes read (got {said(text, 'BYTES')})")
    check(numbers(said(text, "HALVES")) == [
          0, 0, 0xBEEF], f"halfwords read (got {said(text, 'HALVES')})")
    check(numbers(said(text, "PAIR")) == [0x0000AB00, 0xBEEF0000],
          f"the bytes and the halfword written, as words (got {said(text, 'PAIR')})")
    dhcsr = said(text, "DHCSR")
    check(dhcsr is not None and int(dhcsr, 16) & 0x0002_0003 == 0x0002_0003,
          f"DHCSR: C_DEBUGEN, C_HALT, S_HALT (got {dhcsr})")
    check(said(text, "RUNNING") == "running running",
          f"resume: both running (got {said(text, 'RUNNING')})")
    check(said(text, "AGAIN") == "halted halted",
          f"halted again (got {said(text, 'AGAIN')})")
    check(said(text, "R0") == "r0 (/32): 0xcafef00d",
          f"r0 kept across the run (got {said(text, 'R0')})")
    check("Error" not in text, "no error said")


def secondSession(program, sim):
    code, text = openocd(program, sim.dapPort, [
        "init",
        'echo "WORD [read_memory 0x20000000 32 1]"',
        "shutdown"])
    check(code == 0, f"a second session: exit 0 (got {code})")
    check(numbers(said(text, "WORD")) == [0x12345678],
          f"the first session's word still there (got {said(text, 'WORD')})")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--probe-sim", required=True)
    parser.add_argument("--openocd", required=True)
    arguments = parser.parse_args()
    with tempfile.TemporaryDirectory() as temporary:
        directory = pathlib.Path(temporary)
        sim = Sim(arguments.probe_sim, directory)
        try:
            print("-- debugSession", flush=True)
            debugSession(arguments.openocd, sim)
            print("-- secondSession", flush=True)
            secondSession(arguments.openocd, sim)
        finally:
            sim.stop()
    if failures:
        print(f"{len(failures)} checks failed")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
