#!/usr/bin/env python3
"""uc_log_probe_tool, the program (uc_log host/probe_tool.cpp), on a simulated probe (probe_sim --flash), both started
as a user starts them - and as a firmware tree's flash_<target>, reset and connect start the tool: with a target's
<target>.printer_args.

list: the probe that answers a search asked at its address. status: the probe alone. attach: the target's ids, nothing
changed. flash: the image file probe_sim wrote, from a printer_args file beside it, into the simulated chip's flash -
read back through the tool - and a second time, when no sector is programmed; verify and dump say the flash holds it.
reset, with and without --line. halt and go. write and read of the target's RAM. erase, of a range and of all, and
verify and dump behind it. No probe there: exit 3. A J-Link target's arguments and no probe named: exit 2. And the
dispatcher (uc_log tools/uc_log_probe_target.py) with no printer on the target: the tool, with the same result.

No check depends on how long anything takes: every wait is for a program's end or a file, and a timeout only bounds a
hang.

    tool_e2e.py --probe-sim <probe_sim> --probe-tool <uc_log_probe_tool> --uc-log-tools <uc_log/tools>
"""
import argparse
import json
import pathlib
import re
import subprocess
import sys
import tempfile
import time

TIMEOUT = 120.0
# how much of probe_sim's 2 MiB of flash is read back: the image and more
READ_BYTES = 0x10000

failures = []


def check(condition, what):
    if not condition:
        failures.append(what)
        print(f"FAIL: {what}", flush=True)


class Sim:
    """probe_sim --flash on a free pair of ports, answering a search on a free UDP port; its target runs the logging
    firmware, whose files are in `files`."""

    def __init__(self, probe_sim, directory):
        self.files = directory / "firmware"
        ports = directory / "ports"
        self.text = directory / "probe_sim.txt"
        self.output = open(self.text, "w")
        self.process = subprocess.Popen(
            [probe_sim, "--port", "0", "--ports-file", ports, "--discovery-port", "0", "--firmware", self.files,
             "--flash"], stdout=self.output, stderr=subprocess.STDOUT)
        deadline = time.monotonic() + TIMEOUT
        while not ports.exists():
            if time.monotonic() > deadline or self.process.poll() is not None:
                raise RuntimeError("probe_sim did not start")
            time.sleep(0.02)
        self.port = int(ports.read_text().split()[0])
        self.output.flush()
        found = re.search(
            r"answers a search on UDP port (\d+)", self.text.read_text())
        if not found:
            raise RuntimeError("probe_sim did not say its discovery port")
        self.discovery = int(found.group(1))

    def stop(self):
        self.process.terminate()
        self.process.wait(timeout=TIMEOUT)
        self.output.close()


def run(program, *options):
    done = subprocess.run([program, *map(str, options)],
                          capture_output=True, text=True, timeout=TIMEOUT)
    print(f"$ {pathlib.Path(program).name} {' '.join(map(str, options))}\n{done.stdout}{done.stderr}", flush=True)
    return done.returncode, done.stdout, done.stderr


def scenario(tools, directory):
    sim = Sim(tools.probe_sim, directory)
    tool = tools.probe_tool
    host = f"127.0.0.1:{sim.port}"
    try:
        # what a firmware tree writes for a target on this probe (uc_log's target_add_uc_log_rtt_jlink)
        args_file = sim.files / "sim.printer_args"
        args_file.write_text("--device\nRP2350_M33_0\n--speed\n25000\n--map_file\nsim.map\n--hex_file\nsim.hex\n"
                             "--string_constants_file\nsim_string_constants.json\n"
                             f"--host\n{host}\n--backend\nprobe\n"
                             "--flash_uncached_offset\n0x04000000\n--stall_recovery\nw4 0x400d801c 0x00000000\n")

        code, out, _ = run(tool, "list", "--ask",
                           f"127.0.0.1:{sim.discovery}", "--json")
        probes = json.loads(out)["probes"] if code == 0 else []
        mine = [p for p in probes if p["on"] ==
                "net" and p.get("control_port") == sim.port]
        check(code == 0 and len(mine) == 1 and mine[0]["same_protocol"] and mine[0]["address"] == "127.0.0.1",
              "list: the probe that answers at the address asked, with its ports, of this program's protocol")

        code, out, _ = run(tool, "status", "--host", host, "--json")
        status = json.loads(out) if code == 0 else {}
        check(code == 0 and status.get("sessions") == 1 and status.get("attached") is False,
              "status: the probe alone - one session (this one), no target attached")
        check(status.get("started_by") == "power_on" and status.get("run_before") == "unknown"
              and status.get("turns_per_s", 0) > 0 and status.get("untold") == 0,
              "status: why the probe's run began, and how it does")
        serial = status.get("serial", "")
        check(len(mine) == 1 and mine[0]["serial"] == serial,
              "status: the serial number the search told")

        code, out, _ = run(tool, "attach", "--args_file", args_file)
        check(code == 0 and f"Kvasir probe {serial}" in out and "DPIDR" in out and "CPUID" in out,
              "attach: the probe and the target's ids")
        check("the core runs" in out or "the core is halted" in out,
              "attach: what the core does")

        # the image probe_sim wrote for its firmware: flashed, then read back from the chip's flash
        code, out, err = run(tool, "flash", "--args_file", args_file)
        counts = re.search(
            r"flashed [^\n]*: (\d+) of (\d+) sectors? programmed", out)
        check(code == 0 and counts is not None and counts.group(1) == counts.group(2) != "0",
              "flash: every sector of the image sent and programmed (the chip's flash was erased)")
        check("the image runs" in out and "failed" not in err,
              "flash: reset behind it, in one attempt")
        code, out, _ = run(tool, "flash", "--args_file", args_file)
        again = re.search(
            r"flashed [^\n]*: (\d+) of (\d+) sectors? programmed", out)
        check(code == 0 and again is not None and again.group(1) == "0" and again.group(2) == counts.group(2),
              "flash again: the same sectors sent, none programmed - they hold the image")

        first = None
        for line in (sim.files / "sim.hex").read_text().splitlines():
            # the first data record: its bytes are what the flash holds at its address
            if line.startswith(":") and line[7:9] == "00":
                first = (int(line[3:7], 16), bytes.fromhex(line[9:-2]))
                break
        check(first is not None, "the image file has a data record")
        if first is not None:
            address = 0x10000000 + first[0]
            code, out, _ = run(tool, "read", "--args_file",
                               args_file, hex(address), len(first[1]))
            read = bytes.fromhex("".join(line.split(
                ":", 1)[1] for line in out.splitlines() if line.startswith("0x")))
            check(code == 0 and read ==
                  first[1], "read: the chip's flash holds the image's first record")

        code, out, _ = run(tool, "verify", "--args_file", args_file)
        check(code == 0 and f"{counts.group(2)} sectors, by the target's SHA-256" in out,
              "verify: the flash holds the image")
        copy = directory / "copy.hex"
        code, out, _ = run(tool, "dump", "--args_file",
                           args_file, "0x10000000", READ_BYTES, copy)
        check(code == 0 and f"{READ_BYTES} bytes from 0x10000000" in out,
              "dump: the flash into a hex file")
        code, _, _ = run(tool, "verify", "--args_file",
                         args_file, "--hex_file", copy)
        check(code == 0, "verify: the flash holds what was dumped of it")

        code, out, _ = run(tool, "halt", "--args_file", args_file)
        check(code == 0 and "the core is halted at 0x" in out, "halt: done")
        code, out, _ = run(tool, "attach", "--args_file", args_file)
        check(code == 0 and "the core is halted" in out,
              "and the core stays halted behind the program's end")
        code, out, _ = run(tool, "go", "--args_file", args_file)
        check(code == 0, "go: done")
        code, out, _ = run(tool, "attach", "--args_file", args_file)
        check(code == 0 and "the core runs" in out, "and the core runs")

        code, out, _ = run(tool, "reset", "--args_file", args_file)
        check(code == 0 and "target reset" in out, "reset: done")
        code, out, _ = run(tool, "reset", "--line", "--args_file", args_file)
        check(code == 0 and "through its reset line" in out, "reset --line: done")

        code, out, _ = run(tool, "write", "--args_file",
                           args_file, "0x20070000", "0x11223344", "0x55667788")
        check(code == 0 and "2 words written from 0x20070000" in out,
              "write: two words into the target's RAM")
        code, out, _ = run(tool, "read", "--args_file",
                           args_file, "0x20070000", 8)
        check(code == 0 and "0x20070000: 44 33 22 11 88 77 66 55" in out,
              "read: the same words, as bytes")

        # the image's sector gone (probe_sim's image is one): verify says so and writes nothing, a flashing puts it back
        def dumped(name):
            file = directory / name
            done, _, _ = run(tool, "dump", "--args_file",
                             args_file, "0x10000000", READ_BYTES, file)
            return file.read_bytes() if done == 0 else b""
        before = dumped("before.bin")
        code, _, err = run(tool, "erase", "--args_file", args_file)
        check(code == 2 and "which range?" in err and dumped("same.bin") == before,
              "erase without a range: exit 2, the flash as it was")
        code, _, err = run(tool, "erase", "--args_file",
                           args_file, "0x10000000", "0x800")
        check(code == 1 and "is not whole sectors of 4096 bytes" in err and dumped("same.bin") == before,
              "erase of half a sector: exit 1, the flash as it was")
        code, out, _ = run(tool, "erase", "--args_file",
                           args_file, "0x10000000", "0x1000")
        check(code == 0 and "1 of 1 sectors erased" in out,
              "erase of one sector: done")
        gone = dumped("gone.bin")
        check(gone == b"\xff" * 0x1000 +
              before[0x1000:] and gone != before, "that sector blank, every other as it was")
        code, _, err = run(tool, "verify", "--args_file", args_file)
        check(code == 1 and "the flash does not hold" in err and dumped("same.bin") == gone,
              "verify: exit 1, and nothing written")
        code, out, _ = run(tool, "erase", "--args_file", args_file, "--all")
        check(code == 0 and "the flash is blank from 0x10000000 to 0x10200000" in out
              and dumped("blank.bin") == b"\xff" * READ_BYTES, "erase --all: the whole flash blank")
        code, _, _ = run(tool, "flash", "--args_file", args_file)
        check(code == 0 and dumped("again.bin") == before,
              "and flashed again it is what it was")

        # the command line goes before the file: a probe that is not there
        code, _, err = run(tool, "status", "--args_file",
                           args_file, "--host", "127.0.0.1:1")
        check(code == 3 and err.strip() != "",
              "no probe at the address: exit 3, and why")

        # a J-Link target's arguments: never the probe a search finds
        jlink_args = sim.files / "jlink.printer_args"
        jlink_args.write_text("--device\nRP2350_M33_0\n--speed\n25000\n--map_file\nsim.map\n--hex_file\nsim.hex\n"
                              "--probe\nsome J-Link\n")
        code, _, err = run(tool, "flash", "--args_file", jlink_args)
        check(code == 2 and "is a target on a J-Link" in err,
              "a J-Link target's arguments: exit 2, nothing asked")
        code, out, _ = run(tool, "reset", "--args_file",
                           jlink_args, "--host", host)
        check(code == 0 and "target reset" in out,
              "the same arguments and the probe named: the target reset through it")

        # what a tree's flash_<target> and reset run: no printer serves the target, so the tool does it
        dispatcher = pathlib.Path(tools.uc_log_tools) / \
            "uc_log_probe_target.py"
        code, out, _ = run(sys.executable, "-B", dispatcher, "flash", "--log-dir", directory / "rtt_log" / "sim",
                           "--tool", tool, "--args-file", args_file)
        check(code == 0 and re.search(r"of \d+ sectors? programmed", out) is not None,
              "the tree's flash without a printer: the tool flashes")
        code, out, _ = run(sys.executable, "-B", dispatcher, "reset", "--log-root", directory / "rtt_log",
                           "--tool", tool, "--args-file", args_file)
        check(code == 0 and "target reset" in out,
              "the tree's reset without a printer: the tool resets")
    finally:
        sim.stop()

    code, _, err = run(tool, "attach", "--args_file", args_file)
    check(code == 3 and err.strip() != "", "the probe gone: exit 3")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--probe-sim", required=True)
    parser.add_argument("--probe-tool", required=True)
    parser.add_argument("--uc-log-tools", required=True)
    tools = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="kvasir_probe_tool_e2e_") as tmp:
        scenario(tools, pathlib.Path(tmp))
    if failures:
        print(f"{len(failures)} FAILURES")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
