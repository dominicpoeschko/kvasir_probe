#!/usr/bin/env python3
"""kvasir_bench.py on a tree whose target sits on a Kvasir probe, with the real printer and a simulated probe
(probe_sim --flash): the daily loop without a board and without a J-Link.

A tree is what kvasir_bench reads of one: a directory with a CMakeCache.txt, the target's ELF and its
`<target>.printer_args` - here the simulated firmware's files and `--host 127.0.0.1:<port> --backend probe`, as
uc_log writes them for a tree configured with KVASIR_DEBUG_PROBE=host:<address>.

cycle: no printer on the target - one is started on the probe (it stays), the image flashed through it, the firmware
it flashed found. wait-for: the firmware's lines arrive. reset and reset --line: through that printer. A second
tree pointed at another probe while the target's printer still runs on this one: flash, cycle and reset through
that printer are refused (it has the old probe's board), a command that looks says whose answers it shows. A second
tree's printer on the same probe: not refused (a probe takes several clients), and both logs go on. cycle in the
second tree: the first tree's headless printer, whose image this flash replaces, is ended and the second's started.
--debug-probe: a tree configured for a J-Link reaches the probe for one call (its flash: a printer for the command,
stopped again). printer stop ends what was started.

Every tree's probe is this test's probe_sim at 127.0.0.1:<its port>: no printer that runs on this PC for a real board
is on it, so none is counted, refused for or ended.

No check depends on how long anything takes: every wait is kvasir_bench's own (wait-for, the printer's answers).

    bench_e2e.py --probe-sim <probe_sim> --printer <uc_log_printer> --kvasir-bench <Kvasir_SDK/tools/kvasir_bench.py>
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
    """probe_sim --flash on a free pair of ports; its target runs the logging firmware, whose files are in `files`."""

    def __init__(self, probe_sim, directory):
        self.files = directory / "firmware"
        ports = directory / "ports"
        self.output = open(directory / "probe_sim.txt", "w")
        self.process = subprocess.Popen(
            [probe_sim, "--port", "0", "--ports-file", ports, "--firmware", self.files, "--period-ms", "1",
             "--flash"], stdout=self.output, stderr=subprocess.STDOUT)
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


def tree(directory, name, sim, where):
    """A build tree as kvasir_bench reads one, its target `sim` the simulated firmware; `where`: the probe's
    printer options (a tree on a J-Link: its --probe)."""
    build = directory / name
    build.mkdir()
    (build / "CMakeCache.txt").write_text("")
    (build / "sim.elf").write_text("")
    # the image where a tree has it: kvasir_bench names the tree's build by it
    (build / "sim_flash.hex").write_text((sim.files / "sim.hex").read_text())
    (build / "sim.printer_args").write_text("".join(f"{a}\n" for a in (
        "--device", "RP2350_M33_0", "--speed", "25000", "--map_file", sim.files / "sim.map",
        "--hex_file", "sim_flash.hex", "--string_constants_file", sim.files /
        "sim_string_constants.json",
        *where)))
    return build


def scenario(tools, directory):
    sim = Sim(tools.probe_sim, directory)

    def bench(*words):
        # a command on a tree: with the printer of this build, not one the tree would build
        if any(isinstance(word, pathlib.Path) for word in words):
            words = (*words, "--printer-bin", tools.printer)
        done = subprocess.run([sys.executable, "-B", tools.kvasir_bench, *map(str, words)], capture_output=True,
                              text=True, timeout=TIMEOUT)
        print(f"$ kvasir_bench.py {' '.join(map(str, words))}  -> {done.returncode}\n{done.stdout}{done.stderr}",
              flush=True)
        return done.returncode, done.stdout, done.stderr

    def finds_its_build(build):
        """Whether the printer of `build` comes to say that the target runs the tree's image. Asked behind a line of
        the log, and again behind the next: a status is a moment, and a session that begins anew (another client
        of the probe opened RTT, flashed, reset) has its check still before it."""
        for _ in range(20):
            if bench("wait-for", build, "sim", ".", "--from-now", "--timeout", TIMEOUT)[0] != 0:
                return False
            if "firmware match build" in bench("status", build, "sim")[1]:
                return True
        return False

    on_probe = ("--host", f"127.0.0.1:{sim.port}", "--backend", "probe")
    first = tree(directory, "first", sim, on_probe)
    second = tree(directory, "second", sim, on_probe)
    on_jlink = tree(directory, "on_jlink", sim,
                    ("--probe", "a J-Link that is not there"))
    try:
        code, out, err = bench("cycle", first, "sim", "--no-build")
        check(code == 0 and f"on the Kvasir probe at 127.0.0.1:{sim.port} for sim; it stays" in err,
              "cycle: no printer on the target - one is started on the tree's probe and stays")
        check("flashed sim through the printer" in out and "built since, not flashed" not in out,
              "cycle: the image flashed through that printer")
        check(finds_its_build(first), "which finds the tree's build on the target")
        code, out, _ = bench("printer", "status")
        check(code == 0 and f"probe kvasir host:127.0.0.1:{sim.port}" in out and str(first / "rtt_log" / "sim") in out,
              "printer status: the printer, on the Kvasir probe")

        code, out, _ = bench("wait-for", first, "sim", ".",
                             "--from-now", "--timeout", TIMEOUT)
        check(code == 0, "wait-for: the firmware's lines arrive")
        code, out, _ = bench("reset", first, "sim")
        check(code == 0 and "reset; the log goes on" in out,
              "reset: through the printer")
        code, out, _ = bench("reset", first, "sim", "--line")
        check(code == 0 and "reset through the reset line" in out,
              "reset --line: through the printer")
        code, out, _ = bench("wait-for", first, "sim", ".",
                             "--from-now", "--timeout", TIMEOUT)
        check(code == 0, "the log goes on behind the resets")

        # the same cycle again: the printer that serves the target is used, none started
        code, out, err = bench("cycle", first, "sim", "--no-build")
        check(code == 0 and "started printer" not in err and "flashed sim through the printer" in out,
              "cycle again: through the printer that runs")

        # The tree pointed at another probe while the target's printer still runs on this one: that printer is found
        # by its log directory and has the OLD probe's board. A command that changes the board is refused through it
        # (nothing flashed, the printer left as it is); one that only looks says whose answers these are.
        options = first / "sim.printer_args"
        on_this_probe = options.read_text()
        options.write_text(on_this_probe.replace(
            f"127.0.0.1:{sim.port}", f"127.0.0.1:{sim.port + 1}"))
        for words in (("cycle", first, "sim", "--no-build"), ("flash", first, "sim", "--no-build"),
                      ("reset", first, "sim")):
            code, out, err = bench(*words)
            said = (f"serves sim on the Kvasir probe at 127.0.0.1:{sim.port}, and sim is on the Kvasir probe at "
                    f"127.0.0.1:{sim.port + 1} now")
            check(code == 4 and "flashed" not in out and "reset" not in out and said in err and "ITS probe" in err,
                  f"{words[0]} through a printer on another probe than the tree names now: refused")
        code, out, err = bench("log", first, "sim", "--last", "1")
        check(code == 0 and "what follows comes from that printer" in err,
              "log through such a printer: shown, and said whose it is")
        code, out, _ = bench("status", first, "sim")
        check("ANOTHER PROBE" in out, "status names the printer on another probe")
        options.write_text(on_this_probe)
        # (a reset, behind a line of the log: a second flash a moment behind the last one is another check's subject)
        code, _, _ = bench("wait-for", first, "sim", ".",
                           "--from-now", "--timeout", TIMEOUT)
        check(code == 0, "the refusals left the printer and its log as they were")
        code, out, _ = bench("reset", first, "sim")
        check(code == 0 and "reset; the log goes on" in out,
              "the tree back on the printer's probe: taken again")

        # a second printer on the same probe: a probe takes several clients
        code, out, err = bench("printer", "start", second, "sim")
        check(code == 0 and f"on the Kvasir probe at 127.0.0.1:{sim.port}" in out,
              "printer start beside a printer on the same probe: not refused")
        code, _, _ = bench("wait-for", second, "sim", ".",
                           "--from-now", "--timeout", TIMEOUT)
        check(code == 0, "the second printer's log has the firmware's lines")
        code, _, _ = bench("wait-for", first, "sim", ".",
                           "--from-now", "--timeout", TIMEOUT)
        check(code == 0, "and the first printer's log goes on beside it")
        code, out, _ = bench("printer", "stop", second, "sim")
        check(code == 0 and "stopped printer" in out,
              "printer stop: the second printer ended")

        # the next image on the same board: the printer of the one it replaces is ended, the new target's started
        code, out, err = bench("cycle", second, "sim", "--no-build")
        check(code == 0 and "flashed sim through the printer" in out,
              "cycle in the second tree: flashed")
        check("stopped printer" in err and "sim replaces the image it decodes" in err,
              "cycle for another target: the headless printer of the image it replaces is ended")
        code, out, _ = bench("printer", "status")
        check(str(first / "rtt_log" / "sim") not in out and str(second / "rtt_log" / "sim") in out,
              "one printer left on the probe, the new target's")

        # a tree configured for a J-Link: one call through the probe - a printer for the command, beside the other
        code, out, err = bench("flash", on_jlink, "sim", "--no-build",
                               "--debug-probe", f"host:127.0.0.1:{sim.port}")
        check(code == 0 and "flashed sim through the printer" in out and "firmware different" not in out,
              "--debug-probe: a J-Link tree's target flashed through the probe")
        check("started printer" in err and "stopped printer" in err and "again" in err,
              "its printer was started for the command and stopped again")
    finally:
        for build in (first, second, on_jlink):
            bench("printer", "stop", build, "sim")
        sim.stop()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--probe-sim", required=True)
    parser.add_argument("--printer", required=True)
    parser.add_argument("--kvasir-bench", required=True)
    tools = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="kvasir_probe_bench_e2e_") as tmp:
        scenario(tools, pathlib.Path(tmp))
    if failures:
        print(f"{len(failures)} FAILURES")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
