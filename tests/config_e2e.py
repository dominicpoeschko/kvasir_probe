#!/usr/bin/env python3
"""probe_config, the program, on a simulated probe (probe_sim), both started as a user starts them.

Read: the name it runs with, made of its serial number. A name set: stored, the probe restarted, reached again and
running with it - and a second probe_sim on the same settings file starts with it too. --no-reboot: stored, the probe
still runs with the old name, and says both. A name the probe refuses: exit 3, nothing stored; one longer than
the wire carries: exit 2, never sent. No probe there: exit 3.
And the command line's errors (--usb's too: probe_sim is on TCP only, a probe on USB is the board's test).

No check depends on how long anything takes: every wait is for a program's end or a file, and a timeout only bounds a
hang.

    config_e2e.py --probe-sim <probe_sim> --probe-config <probe_config>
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
    """probe_sim on a free pair of ports."""

    def __init__(self, probe_sim, directory, *options):
        ports = directory / "ports"
        ports.unlink(missing_ok=True)
        self.output = open(directory / "probe_sim.txt", "a")
        self.process = subprocess.Popen([probe_sim, "--port", "0", "--ports-file", ports, *options],
                                        stdout=self.output, stderr=subprocess.STDOUT)
        deadline = time.monotonic() + TIMEOUT
        while not ports.exists():
            if time.monotonic() > deadline or self.process.poll() is not None:
                raise RuntimeError("probe_sim did not start")
            time.sleep(0.02)
        self.port = int(ports.read_text().split()[0])

    def stop(self):
        self.process.terminate()
        self.process.wait(timeout=TIMEOUT)
        self.output.close()


def config(probe_config, port, *options):
    run = subprocess.run([probe_config, "--host", f"127.0.0.1:{port}", *options], capture_output=True, text=True,
                         timeout=TIMEOUT)
    print(run.stdout + run.stderr, flush=True)
    return run.returncode, run.stdout + run.stderr


def named(probe_sim, probe_config, directory):
    settings = directory / "settings.bin"
    sim = Sim(probe_sim, directory, "--settings", settings)
    try:
        code, text = config(probe_config, sim.port)
        check(code == 0, f"read: exit 0 (got {code})")
        check("runs with: name kvasir-probe-" in text,
              "read: the name made of its serial number")
        check("stored:" not in text,
              "read: nothing stored apart from what it runs with")
        code, text = config(probe_config, sim.port, "--name",
                            "bench-a", "--wait-s", "60")
        check(code == 0, f"a name set: exit 0 (got {code})")
        check("stored the name bench-a" in text and "the probe restarts" in text,
              "stored, then restarted")
        check("back, runs with: name bench-a" in text, "back, with the new name")
        code, text = config(probe_config, sim.port)
        check(code == 0 and "runs with: name bench-a" in text,
              "read again: the new name")
    finally:
        sim.stop()
    sim = Sim(probe_sim, directory, "--settings", settings)
    try:
        code, text = config(probe_config, sim.port)
        check(code == 0 and "runs with: name bench-a" in text,
              "a new start on the same settings: the name kept")
    finally:
        sim.stop()


def stored(probe_sim, probe_config, directory):
    sim = Sim(probe_sim, directory)
    try:
        code, text = config(probe_config, sim.port,
                            "--name", "bench-b", "--no-reboot")
        check(code == 0, f"--no-reboot: exit 0 (got {code})")
        check("taken at the probe's next start" in text and "restarts" not in text,
              "--no-reboot: not restarted")
        code, text = config(probe_config, sim.port)
        check(code == 0 and "runs with: name kvasir-probe-" in text and "stored: name bench-b" in text,
              "--no-reboot: runs with the old name, has the new one stored")
    finally:
        sim.stop()


def stuckLeft(probe_sim, probe_config, directory):
    settings = directory / "stuck_settings.bin"
    sim = Sim(probe_sim, directory, "--settings", settings)
    try:
        code, text = config(probe_config, sim.port, "--leave-stuck", "on")
        check(code == 0 and "runs with now:" in text and "a stuck target left as it is" in text,
              "--leave-stuck on: stored, and the probe does it at once")
        code, text = config(probe_config, sim.port)
        check(code == 0 and "a stuck target left as it is" in text and "stored:" not in text,
              "read again: runs with what is stored")
    finally:
        sim.stop()
    sim = Sim(probe_sim, directory, "--settings", settings)
    try:
        code, text = config(probe_config, sim.port, "--leave-stuck", "off")
        check(code == 0 and "a stuck target left as it is" in text and "a stuck target freed by a reset" in text,
              "the next start has it from its store; --leave-stuck off: freed again")
        code, text = config(probe_config, sim.port,
                            "--attach", "--leave-stuck", "on")
        stored = text.find("runs with now:")
        check(code == 0 and stored != -1 and "a stuck target left as it is" in text[stored:]
              and text.find("target: DPIDR 0x") > stored,
              "--attach with --leave-stuck on: stored in front of the attach, which it is about")
        code, text = config(probe_config, sim.port)
        check(code == 0 and "a stuck target left as it is" in text and "a stuck target freed by a reset" not in text,
              "read again: it was stored")
    finally:
        sim.stop()


def refused(probe_sim, probe_config, directory):
    sim = Sim(probe_sim, directory)
    try:
        for name in ("-bench", "bench_a"):
            code, text = config(probe_config, sim.port, "--name", name)
            check(code == 3, f"the name {name!r}: exit 3 (got {code})")
            check("was refused" in text,
                  f"the name {name!r}: the refusal said")
        code, text = config(probe_config, sim.port)
        check(code == 0 and "stored:" not in text,
              "after the refusals: nothing stored")
    finally:
        sim.stop()


def attached(probe_sim, probe_config, directory):
    sim = Sim(probe_sim, directory)
    try:
        code, text = config(probe_config, sim.port,
                            "--attach", "--speed-khz", "4000")
        check(code == 0, f"--attach: exit 0 (got {code})")
        check("target: DPIDR 0x" in text and "CPUID 0x" in text,
              "--attach: the target's DPIDR and CPUID said")
    finally:
        sim.stop()


def commandLine(probe_config):
    def code(*arguments):
        return subprocess.run([probe_config, *arguments], capture_output=True, timeout=TIMEOUT).returncode

    check(code("--port", "x") == 2, "a port that is no number: exit 2")
    check(code("--host", "a", "--probe", "b") ==
          2, "--host and --probe both: exit 2")
    check(code("--no-reboot") == 2, "--no-reboot without --name: exit 2")
    check(code("--usb", "any", "--host", "a")
          == 2, "--usb and --host both: exit 2")
    check(code("--usb", "any", "--probe", "b")
          == 2, "--usb and --probe both: exit 2")
    check(code("--usb") == 2, "--usb without a value: exit 2")
    check(code("--speed-khz", "1000") == 2,
          "--speed-khz without --attach: exit 2")
    check(code("--attach", "--name", "a") == 2,
          "--attach and --name both: exit 2")
    check(code("--attach", "--speed-khz", "0") == 2, "a speed of 0: exit 2")
    check(code("--name") == 2, "--name without a value: exit 2")
    check(code("--leave-stuck", "yes") == 2,
          "--leave-stuck but on or off: exit 2")
    check(code("--name", "a" * 33) == 2,
          "a name longer than the wire carries: exit 2, nothing sent")
    check(code("--name", "") == 2, "an empty name: exit 2")
    check(code("--colour", "red") == 2, "an option that is none: exit 2")
    # nothing listens on port 1 of the loopback
    check(code("--host", "127.0.0.1:1") == 3, "no probe there: exit 3")
    # an address's forms (uc_log/probe/HostAndPort.hpp)
    for host in ("[::1", "[::1]:0", "[::1]x", "127.0.0.1:", ":15373"):
        check(code("--host", host) == 2, f"--host {host}: exit 2")
    check(code("--host", "[::1]:1") == 3,
          "an IPv6 address in brackets with a port: read, not reached: exit 3")
    check(code("--host", "127.0.0.1:1:") == 2, "a colon too many: exit 2")
    for where in (("--usb", "any"), ("--probe", "b"), ()):
        check(code(*where, "--port", "4100") == 2,
              f"--port without --host ({where}): exit 2")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--probe-sim", required=True)
    parser.add_argument("--probe-config", required=True)
    arguments = parser.parse_args()
    with tempfile.TemporaryDirectory() as temporary:
        directory = pathlib.Path(temporary)
        commandLine(arguments.probe_config)
        for case in (named, stored, stuckLeft, refused, attached):
            print(f"-- {case.__name__}", flush=True)
            case(arguments.probe_sim, arguments.probe_config, directory)
    if failures:
        print(f"{len(failures)} checks failed")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
