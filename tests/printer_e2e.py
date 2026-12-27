#!/usr/bin/env python3
"""uc_log_printer, the program, on a simulated probe.

probe_sim runs a firmware that logs numbered lines (host/kvasir_probe/sim/SimFirmware.hpp) and writes the map, the
string catalog and the image file of that firmware; the printer is started on it the way a user starts it
(--backend probe --host 127.0.0.1:<port>), and what it wrote into its log directory is read: every line the firmware
logged must be there once, in order - across resets of the target, with its files built anew under the printer (and not
flashed, or by another tool, or under the printer's own flashing), across connections that are cut, around a printer
that is killed, and across printers killed at any instant and started again on their log directory; a probe that
restarted is
said once and the log goes on, and one a client restarts loses no line, with a tool's wait under way too; and what
tools ask of the printer's control socket meanwhile (a sample of the program counter, a wait for a value), which the
probe does by itself; and a flashing of the simulated chip through the printer's
control socket, which a second printer on the same probe sees and logs on behind.

Both programs run for real, over real sockets. No check depends on how long anything takes: every wait is for a
state (a file is there, a number of lines is in the log), a printer is killed at a state of its own (Printer.moment),
what the probe does "after a while" is asked by moving its time (Sim.passed), and the timeout only bounds a hang.

    printer_e2e.py --probe-sim <probe_sim> --printer <uc_log_printer> --probe-config <probe_config>
        --uc-log-tools <uc_log/tools> [case ...]
"""
import argparse
import collections
import importlib
import pathlib
import random
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time

TIMEOUT = 120.0
# the firmware's line, as each of its builds says it (sim/SimFirmware.hpp Image::text)
LINE = re.compile(r"simulated line (\d+)|line (\d+) of build (\d+)")
PASSED = re.compile(
    r"passed (\d+) ms: (\d+) lines logged, (\d+) bytes unread, (runs|waits), at (\d+) ms\n")

failures = []


def check(condition, what):
    if not condition:
        failures.append(what)
        print(f"FAIL: {what}", flush=True)


def wait_for(what, state):
    """What `state()` gives once it gives something; a hang ends after TIMEOUT."""
    deadline = time.monotonic() + TIMEOUT
    while time.monotonic() < deadline:
        value = state()
        if value:
            return value
        time.sleep(0.02)
    raise TimeoutError(f"no {what} within {TIMEOUT:.0f} s")


class Sim:
    """probe_sim on a free pair of ports, its target running the logging firmware."""

    def __init__(self, probe_sim, directory, *firmware, port=0, name="probe_sim"):
        """port: the control port (the stream port the one above it); 0: any free pair. name: of its files."""
        self.files = directory / "firmware"
        ports = directory / f"{name}.ports"
        self.output = open(directory / f"{name}.txt", "w")
        self.process = subprocess.Popen(
            [probe_sim, "--port", str(port), "--ports-file",
             ports, "--firmware", self.files, "--steered", *firmware],
            stdin=subprocess.PIPE, stdout=self.output, stderr=subprocess.STDOUT)
        text = wait_for("ports of probe_sim",
                        lambda: ports.read_text() if ports.exists() else None)
        self.port = int(text.split()[0])

    def passed(self, milliseconds=0):
        """The probe's time goes on by that much at once and the probe lives through it (probe_sim --steered); then:
        the lines its target has logged, the bytes of them no reader has taken, and whether the target's firmware logs
        no more before one does. 0: only asked. `self.at`: the probe's time then, in milliseconds."""
        said = pathlib.Path(self.output.name)
        before = len(PASSED.findall(said.read_text()))
        self.process.stdin.write(f"pass {milliseconds}\n".encode())
        self.process.stdin.flush()
        answers = wait_for("answer of probe_sim to a pass",
                           lambda: PASSED.findall(said.read_text())[before:])
        _, lines, unread, does, at = answers[0]
        self.at = int(at)
        return int(lines), int(unread), does == "waits"

    def build(self):
        """The firmware built anew in the tree the printer reads: its map, hex file and catalog are the next build's.
        The target keeps the image it has."""
        said = pathlib.Path(self.output.name)
        before = said.read_text().count("built ")
        self.process.stdin.write(b"build\n")
        self.process.stdin.flush()
        wait_for("next build of the firmware",
                 lambda: said.read_text().count("built ") > before)

    def flash(self):
        """Another tool flashes the newest build and resets the target, once its log so far is read."""
        self.process.stdin.write(b"flash\n")
        self.process.stdin.flush()

    def stop(self):
        self.process.terminate()
        self.process.wait(timeout=TIMEOUT)
        self.process.stdin.close()
        self.output.close()


class Printer:
    """uc_log_printer on a Sim, without its window, logging into a directory of its own."""

    def __init__(self, printer, sim, directory, control=False, name="printer"):
        """control: with its control socket, where uc_log_client.control_socket_path(self.log) finds it. A directory
        a printer logged into before: this one goes on there (name: of its output file)."""
        self.directory = directory
        self.log = directory / "log"
        self.log.mkdir(parents=True, exist_ok=True)
        self.output = open(directory / f"{name}.txt", "w")
        # what the printers before it left there
        self.before = (self.status(), self.files())
        self.process = subprocess.Popen(
            [printer, "--backend", "probe", "--host", f"127.0.0.1:{sim.port}",
             "--device", "RP2350_M33_0", "--speed", "25000", "--build_command", "true",
             "--map_file", sim.files / "sim.map", "--hex_file", sim.files / "sim.hex",
             "--string_constants_file", sim.files / "sim_string_constants.json",
             "--log_dir", self.log, "--disable_ui", "--control_socket", "auto" if control else "off"],
            stdout=self.output, stderr=subprocess.STDOUT)

    def files(self):
        return sorted(self.log.glob("*.rttlog"))

    def builds_and_lines(self, but=()):
        """The firmware's lines in the printer's log files - in those of `but` not -, in the order they stand there: of
        each the build whose strings it is decoded with (0: the first) and its number."""
        found = []
        for file in [f for f in self.files() if f not in but]:
            found += [(int(build or 0), int(first or n))
                      for first, n, build in LINE.findall(file.read_text(errors="replace"))]
        return found

    def lines(self, but=()):
        """The numbers alone."""
        return [n for _, n in self.builds_and_lines(but)]

    def status(self):
        return "".join(f.read_text(errors="replace") for f in sorted(self.log.glob("*.status.log")))

    def has(self, count, but=()):
        if self.process.poll() is not None:
            raise RuntimeError(
                f"the printer ended by itself (exit {self.process.returncode})")
        return len(self.lines(but)) >= count

    def moment(self, kind, lines):
        """Whether this printer has come to a state, by what it adds to its log directory. "started": at once; "speaks":
        its first status message; "attached": it is on the probe; "logs": that many lines (in files of its own: a
        printer begins one, and what those before it wrote is not read again for every look)."""
        status, files = self.before
        return {"started": lambda: True,
                "speaks": lambda: len(self.status()) > len(status),
                "attached": lambda: self.status().count("Kvasir probe") > status.count("Kvasir probe"),
                "logs": lambda: self.has(lines, but=files)}[kind]

    def stop(self):
        self.process.send_signal(signal.SIGTERM)
        try:
            self.process.wait(timeout=TIMEOUT)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
            check(False, "the printer ends when it is asked to")
        self.output.close()

    def kill(self):
        self.process.kill()
        self.process.wait()
        self.output.close()


def show(directory):
    """What both programs said, for a case that failed."""
    for pattern in ("probe_sim*.txt", "printer*.txt"):
        for file in sorted(directory.rglob(pattern)):
            print(f"---- {file.relative_to(directory)}")
            print(file.read_text(errors="replace")[-4000:])
    for file in sorted(directory.rglob("*.status.log")):
        print(f"---- {file.relative_to(directory)}")
        print(file.read_text(errors="replace")[-6000:])


def plain(tools, directory):
    """The log of a target that runs on: every line once, in order; the printer names what it is on."""
    sim = Sim(tools.probe_sim, directory, "--period-ms", "1", "--lines", "300")
    printer = Printer(tools.printer, sim, directory / "printer", control=True)
    try:
        wait_for("300 lines in the printer's log", lambda: printer.has(300))
        with tools.client.Connection(tools.client.control_socket_path(printer.log), TIMEOUT) as c:
            answer = c.ask(tools.client.req_status())
    finally:
        printer.stop()
        sim.stop()
    check(printer.lines() == list(range(300)),
          "plain: every line once, in order")
    said = re.search(
        r"Kvasir probe ([0-9A-F]{8}) \((.*?)\): .*SWCLK (\d+) kHz", printer.status())
    check(said and (answer["backend"], f"{answer['probe_serial']:08X}", answer.get("probe_build"),
                    answer.get("probe_way"), answer.get("swclk_khz"))
          == ("probe", said[1], said[2], "network", int(said[3])),
          "plain: the control socket's status names the probe, the way to it, its firmware and its SWCLK")
    status = printer.status()
    check("Kvasir probe" in status, "plain: the printer says which probe it is on")
    check("firmware matches" in status,
          "plain: the image file is compared with what the target holds")
    check("RTT read by the probe" in status,
          "plain: the probe reads the rings")


def one_a_directory(tools, directory):
    """A second printer on a log directory: it ends, says why and touches nothing - the two would share the target's
    lines out between them. One that was killed keeps the directory from nobody."""
    sim = Sim(tools.probe_sim, directory, "--period-ms", "1", "--lines", "600")
    first = Printer(tools.printer, sim, directory / "printer")
    printers = [first]
    try:
        wait_for("100 lines in the printer's log", lambda: first.has(100))
        files = first.files()
        second = Printer(tools.printer, sim, directory /
                         "printer", name="printer_second")
        printers.append(second)
        code = second.process.wait(timeout=TIMEOUT)
        said = (directory / "printer" / "printer_second.txt").read_text()
        check(code == 1 and f"another printer already serves {first.log}" in said,
              f"one_a_directory: the second one ends and says why (exit {code}: {said!r})")
        check(first.files() == files,
              "one_a_directory: it wrote no log file there")
        wait_for("the first printer's log going on", lambda: first.has(300))
        first.kill()
        third = Printer(tools.printer, sim, directory /
                        "printer", name="printer_third")
        printers.append(third)
        wait_for("the log of the one behind a killed one",
                 lambda: third.has(600))
    finally:
        for printer in printers:
            printer.stop()
        sim.stop()
    check(set(first.lines()) == set(range(600)),
          "one_a_directory: every line there")


def boots(tools, directory):
    """The target resets after every 100 lines: each boot's lines once, in order, and a new session for each."""
    sim = Sim(tools.probe_sim, directory, "--period-ms",
              "1", "--lines", "400", "--boot-every", "100")
    printer = Printer(tools.printer, sim, directory / "printer")
    try:
        wait_for("400 lines in the printer's log", lambda: printer.has(400))
    finally:
        printer.stop()
        sim.stop()
    check(printer.lines() == list(range(400)),
          "boots: every line of every boot once, in order")
    status = printer.status()
    # which of the two the printer sees first is a race of the reset flag and the image's epoch
    check("the target was reset from outside the printer" in status or "the target booted again" in status,
          "boots: the printer says that the target started again")


MATCHES = re.compile(r"firmware matches \S+ \(build ([0-9a-f]{8})")


def firmware_of(client, printer):
    """What the printer's status says of the target's firmware."""
    with client.Connection(client.control_socket_path(printer.log), TIMEOUT) as c:
        return c.ask(client.req_status())["firmware"]


def rebuilt(tools, directory):
    """The firmware is built anew under the printer, and the target goes on with the build before, resetting after every
    100 lines: each boot's lines once, in order, with the strings of the build it runs. The printer says that the target
    does not run the files of the tree."""
    sim = Sim(tools.probe_sim, directory, "--period-ms",
              "1", "--lines", "600", "--boot-every", "100")
    printer = Printer(tools.printer, sim, directory / "printer", control=True)
    try:
        wait_for("lines in the printer's log", lambda: printer.has(20))
        flashed_build = int(MATCHES.search(printer.status())[1], 16)
        sim.build()
        wait_for("600 lines in the printer's log", lambda: printer.has(600))
        firmware = firmware_of(tools.client, printer)
    finally:
        printer.stop()
        sim.stop()
    check(printer.builds_and_lines() == [(0, n) for n in range(600)],
          "rebuilt: every line of every boot once, in order")
    check(firmware == {"state": "earlier", "build": flashed_build},
          f"rebuilt: the status names the build the target runs ({firmware})")
    status = printer.status()
    check(status.count("does NOT run") == 1,
          "rebuilt: said once that the target does not run the new build")
    check(status.count("the target still runs the build before") >= 1,
          "rebuilt: and at every boot behind it that the one before runs on")


def flashed_elsewhere(tools, directory):
    """The firmware is built anew under the printer and flashed by another tool: the wait for its boot goes on at the
    new build's control block, and its lines are read with its strings. Twice: the second one takes the first's
    place."""
    sim = Sim(tools.probe_sim, directory, "--period-ms", "1")
    printer = Printer(tools.printer, sim, directory / "printer", control=True)
    found = []
    try:
        wait_for("lines in the printer's log", lambda: printer.has(50))
        for build in (1, 2):
            sim.build()
            sim.flash()
            wait_for(f"lines of build {build} in the printer's log",
                     lambda: len([1 for b, _ in printer.builds_and_lines() if b == build]) >= 50)
            found.append(firmware_of(tools.client, printer))
    finally:
        printer.stop()
        sim.stop()
    lines = printer.builds_and_lines()
    check([n for _, n in lines] == list(range(len(lines))),
          "flashed_elsewhere: every line once, in order")
    check([b for b, _ in lines] == sorted(b for b, _ in lines),
          "flashed_elsewhere: each build's lines with its strings")
    ran = list(dict.fromkeys(int(m, 16)
               for m in MATCHES.findall(printer.status())))
    check(len(ran) == 3 and found == [{"state": "match", "build": b} for b in ran[1:]],
          f"flashed_elsewhere: the status names the build the target runs ({found})")


def rebuilt_in_flash(tools, directory):
    """The printer flashes the build the tree holds, and the firmware is built anew meanwhile (probe_sim's
    --build-at-write-call): the target runs the build that was flashed, and its lines are read with that one's files."""
    client = tools.client
    sim = Sim(tools.probe_sim, directory, "--period-ms",
              "1", "--flash", "--build-at-write-call", "1")
    printer = Printer(tools.printer, sim, directory / "printer", control=True)
    try:
        wait_for("lines in the printer's log", lambda: printer.has(50))
        sim.build()
        with client.Connection(client.control_socket_path(printer.log), TIMEOUT) as c:
            c.ask(client.req_flash())
        wait_for("lines of the build that was flashed",
                 lambda: len([1 for b, _ in printer.builds_and_lines() if b == 1]) >= 50)
        firmware = firmware_of(client, printer)
    except client.ControlError as error:
        raise RuntimeError(
            f"the printer answered an error: {error}") from error
    finally:
        printer.stop()
        sim.stop()
    lines = printer.builds_and_lines()
    # what the flashing met unread is gone with the RAM
    check(lines == sorted(set(lines)) and {b for b, _ in lines} == {0, 1},
          "rebuilt_in_flash: every line once, in order, with the strings of the build it is of")
    check("built 2" in (directory / "probe_sim.txt").read_text(),
          "rebuilt_in_flash: built anew within the flashing")
    runs = re.search(
        r"it runs the build before \(build ([0-9a-f]{8})", printer.status())
    check(runs is not None and firmware == {"state": "earlier", "build": int(runs[1], 16)},
          f"rebuilt_in_flash: the status says that the tree's build is another one ({firmware})")


def cuts(tools, directory):
    """Every connection is cut after every 70 lines: the printer comes back, and has every line once."""
    sim = Sim(tools.probe_sim, directory, "--period-ms",
              "1", "--lines", "500", "--cut-every", "70")
    printer = Printer(tools.printer, sim, directory / "printer")
    try:
        wait_for("500 lines in the printer's log", lambda: printer.has(500))
    finally:
        printer.stop()
        sim.stop()
    lines = printer.lines()
    check(lines == list(range(500)),
          "cuts: every line once, in order, across seven cut connections")
    if lines != list(range(500)):
        missing = sorted(set(range(500)) - set(lines))
        twice = sorted(n for n, times in collections.Counter(
            lines).items() if times > 1)
        print(
            f"      {len(lines)} lines; missing {missing[:20]}; twice {twice[:20]}")
    status = printer.status()
    # (not the word alone: a connection that is cut may well be called lost)
    check("of the log lost at the probe" not in status and "the probe kept nothing for this printer" not in status,
          "cuts: no part of the log is reported lost")


def killed(tools, directory):
    """A printer is killed in the middle of a log that never ends, and another one is started: the probe serves it,
    and its log is whole from its first line on. What the killed one had taken and not written, and what the target
    logged while no printer was there to ask for it, is in neither log - how many lines that were is printed."""
    sim = Sim(tools.probe_sim, directory, "--period-ms", "2")
    first = Printer(tools.printer, sim, directory / "first")
    try:
        wait_for("100 lines in the first printer's log",
                 lambda: first.has(100))
    finally:
        first.kill()
    try:
        second = Printer(tools.printer, sim, directory / "second")
        try:
            wait_for("100 lines in the second printer's log",
                     lambda: second.has(100))
        finally:
            second.stop()
    finally:
        sim.stop()
    before = first.lines()
    after = second.lines()
    check(before == list(range(len(before))),
          "killed: the killed printer's log is whole up to its end")
    check(len(after) >= 100 and after == list(range(after[0], after[0] + len(after))),
          "killed: the next printer's log is whole from its first line on")
    check(before and after and after[0] > before[-1],
          "killed: and holds no line of the first one's again")
    if before and after:
        print(
            f"      killed: {after[0] - before[-1] - 1} lines in neither log")


def runs(lines):
    """`lines` in the runs of consecutive numbers they make."""
    out = []
    for n in lines:
        if out and n == out[-1][-1] + 1:
            out[-1].append(n)
        else:
            out.append([n])
    return out


LOSS_SAID = "the printer before this one ended without writing"


def across(name, lines, status, least):
    """`lines`, the log of a printer that ended and of the next one on its log directory: every line once, in order,
    from 0 on and at least `least`. However the first one ended: stopped (SIGTERM) it wrote everything it had
    received; killed, it left what it had not written in its journal (uc_log/probe/PlaceKeeper.hpp), and the next one
    wrote it."""
    whole = lines == list(range(len(lines))) and len(lines) >= least
    check(
        whole, f"{name}: every line once, in order, across the printer that ended and the next one")
    check(LOSS_SAID not in status, f"{name}: nothing said lost")
    if not whole:
        missing = sorted(set(range(max(lines, default=0))) - set(lines))
        twice = sorted(n for n, times in collections.Counter(
            lines).items() if times > 1)
        print(
            f"      {len(lines)} lines; missing {missing[:20]}; twice {twice[:20]}")


def end(printer, ending):
    if ending == "stop":
        printer.stop()
    else:
        printer.kill()


def restarted(tools, directory, ending="kill"):
    """A printer is killed (`ending` "kill") or stopped ("stop") in the middle of a log that never ends, and another
    one is started on its log directory: it goes on from the place the first one's log file ends at (kept in a file
    beside it, with what it had received behind it) - every line once, in order, across both log files."""
    sim = Sim(tools.probe_sim, directory, "--period-ms", "2")
    first = Printer(tools.printer, sim, directory / "printer")
    try:
        try:
            wait_for("200 lines in the first printer's log",
                     lambda: first.has(200))
        finally:
            end(first, ending)
        killed_at = len(first.lines())
        check((first.log / "probe_place").exists(),
              "restarted: the place is kept beside the log")
        second = Printer(tools.printer, sim, directory /
                         "printer", name="printer_again")
        try:
            wait_for("200 more lines in the log",
                     lambda: second.has(killed_at + 200))
        finally:
            second.stop()
    finally:
        sim.stop()
    lines = second.lines()
    # the first printer's file, then the next one's (newer, so sorted behind it)
    name = "restarted" if ending == "kill" else "restarted_stopped"
    status = second.status()
    across(name, lines, status, killed_at + 200)
    check("new place" not in status and "no longer kept the place" not in status,
          f"{name}: the place in the file is taken, nothing said against it")


def restarted_stopped(tools, directory):
    """The same, the first printer stopped (SIGTERM): it writes what it had received before it ends - nothing lost."""
    restarted(tools, directory, "stop")


def away(tools, directory, *more, ending="kill"):
    """A printer is killed (or stopped: `ending`), and the target logs three times what its ring holds before the next one is started on
    the log directory: the probe reads on into the killed printer's place meanwhile (plans/kvasir_probe/
    RTT_WHILE_AWAY.md) - the firmware never waits for room - and the next printer gets every line once, in order."""
    logged_file = directory / "logged"
    sim = Sim(tools.probe_sim, directory, "--period-ms",
              "1", "--logged-file", logged_file, *more)

    def logged():
        return int(logged_file.read_text()) if logged_file.exists() else 0

    first = Printer(tools.printer, sim, directory / "printer")
    try:
        try:
            wait_for("200 lines in the first printer's log",
                     lambda: first.has(200))
        finally:
            end(first, ending)
        killed_at = len(first.lines())
        at_kill = logged()
        # the firmware's ring (4 KiB) holds ~290 of its lines: 1000 more with nobody connected only if the probe reads
        wait_for("1000 lines logged with no printer there",
                 lambda: logged() >= at_kill + 1000)
        away_lines = logged()
        second = Printer(tools.printer, sim, directory /
                         "printer", name="printer_again")
        try:
            wait_for("every line logged while away in the log",
                     lambda: second.has(away_lines + 100))
        finally:
            second.stop()
    finally:
        sim.stop()
    lines = second.lines()
    status = second.status()
    across("away", lines, status, away_lines + 100)
    check("new place" not in status and "no longer kept the place" not in status,
          "away: its place taken, nothing said against it")


def away_boots(tools, directory):
    """The same, and the target resets after every 300 lines - each boot waits until its lines are read, so its next
    boot comes only when the probe began the next session by itself, with nobody connected: the next printer gets
    the old boot's end, then every later boot's lines from where the probe began them, once, in order."""
    away(tools, directory, "--boot-every", "300")


def away_boots_ended(tools, directory):
    """A printer killed early, the target booting three times more while nobody is there and then staying in its last
    boot (test_examples 80's tour on the bench, 2026-12-05): the next printer takes the kept place several boots
    behind the probe's session. Each boot's end in the backlog must not make it wait for a boot of the target - the
    target booted long ago and boots no more; it waited for an epoch other than the probe's newest session's for
    ever (the place's next session's epoch is the one in its RttSession block, not RttOpened's)."""
    sim = Sim(tools.probe_sim, directory, "--period-ms",
              "1", "--lines", "1200", "--boot-every", "300")
    first = Printer(tools.printer, sim, directory / "printer")
    try:
        try:
            wait_for("100 lines in the first printer's log",
                     lambda: first.has(100))
        finally:
            first.kill()
        wait_for("the last boot's lines logged, and read by the probe, with no printer there",
                 lambda: sim.passed()[:2] == (1200, 0))
        second = Printer(tools.printer, sim, directory /
                         "printer", name="printer_again")
        try:
            wait_for("the last of the 1200 lines in the log",
                     lambda: 1199 in second.lines())
        finally:
            second.stop()
    finally:
        sim.stop()
    lines = second.lines()
    check(lines == list(range(1200)) and LOSS_SAID not in second.status(),
          "away_boots_ended: every line of every boot, the last boot's too, with the target booting no more")


def kill_sweep(tools, directory, *firmware, name="kill_sweep", kills=30):
    """Printers on one log directory, one behind the other, each killed (SIGKILL) at a drawn state of its own: some
    while they read, some while they write what the one before left, some before they reach the probe. The target logs
    as fast as its ring takes the lines. Every line once, in order, across all of their log files. `kills` of them,
    and more (up to four times as many) until a tenth of `kills` left lines for the next one to write: where in its pass
    a kill meets a printer is the machine's choice."""
    sim = Sim(tools.probe_sim, directory, *(firmware or ("--period-ms", "0")))
    drawn = random.Random(20)
    log = None
    killed_ones = 0

    def wrote():
        return log.status().count("the printer before this one was killed")

    try:
        while killed_ones < kills or (wrote() < kills // 10 and killed_ones < 4 * kills):
            log = Printer(tools.printer, sim, directory /
                          "printer", name=f"printer_{killed_ones}")
            # most of them amid their reading
            kind = drawn.choice(
                ["started", "speaks", "attached", "logs", "logs", "logs", "logs"])
            try:
                wait_for(f"state \"{kind}\" of printer {killed_ones}", log.moment(
                    kind, drawn.randrange(1, 400)))
            finally:
                log.kill()
            killed_ones += 1
        last = Printer(tools.printer, sim, directory /
                       "printer", name="printer_last")
        try:
            so_far = len(last.lines())
            wait_for("200 more lines in the log",
                     lambda: last.has(so_far + 200))
        finally:
            last.stop()
    finally:
        sim.stop()
    status = last.status()
    across(name, last.lines(), status, 1000)
    check(wrote() >= kills // 10,
          f"{name}: {wrote()} of {killed_ones} printers wrote what the killed one before them left")
    left = sorted(f.name for f in last.log.iterdir() if ".journal." in f.name)
    check(
        not left, f"{name}: no journal left behind a printer that was stopped: {left}")
    print(
        f"      {name}: {len(last.lines())} lines across {killed_ones} kills, {wrote()} with lines left")


def kill_sweep_boots(tools, directory):
    """The same, a line a millisecond and the target resetting after every 300 (as fast as its ring takes them a boot lasts
    a few milliseconds: every line is in the log file by then, and no printer leaves any)."""
    kill_sweep(tools, directory, "--period-ms", "1",
               "--boot-every", "300", name="kill_sweep_boots")


def away_in_pause(tools, directory):
    """The target announces every reset (probe_sim --announce: test_examples 80's tour, each boot waiting up to 3 s for
    a listening host), and the printer is killed INSIDE its own pause behind the first one: it had closed RTT to
    answer it. Its place is read for once the pause ends (RTT_WHILE_AWAY.md "Read after the pause"): the probe begins
    the next session, arms the block, answers the later resets itself - the boots go on (each waits until its lines
    are read), and the next printer gets every line once, in order. Before: nothing read for it, the firmware stuck."""
    logged_file = directory / "logged"
    sim = Sim(tools.probe_sim, directory, "--period-ms", "1", "--boot-every", "300", "--announce",
              "--logged-file", logged_file)

    def logged():
        return int(logged_file.read_text()) if logged_file.exists() else 0

    first = Printer(tools.printer, sim, directory / "printer")
    try:
        try:
            wait_for("the first announced reset answered by the printer",
                     lambda: first.has(0) and "the target announced a reset: the probe stays off" in first.status())
        finally:
            first.kill()
        killed_at = len(first.lines())
        at_kill = logged()
        # three more announced resets (1.5 s pause each), every boot read before the next: only if the probe reads
        wait_for("1000 lines logged with no printer there",
                 lambda: logged() >= at_kill + 1000)
        away_lines = logged()
        second = Printer(tools.printer, sim, directory /
                         "printer", name="printer_again")
        try:
            wait_for("every line logged while away in the log",
                     lambda: second.has(away_lines + 100))
        finally:
            second.stop()
    finally:
        sim.stop()
    lines = second.lines()
    status = second.status()
    across("away_in_pause", lines, status, away_lines + 100)
    check("new place" not in status and "no longer kept the place" not in status,
          "away_in_pause: its place taken, nothing said lost")


def stopped_in_pause(tools, directory):
    """The same tour, the printer STOPPED (SIGINT) inside its pause behind the first announced reset: it is not back,
    and says so - its place closed for good on a connection of its own (RttClose::place). Nothing is read for it after
    the pause: the next boot logs until it waits for its lines to be read, and stays there. The next printer goes on
    from its place: every line once, in order. Before (2026-12-05 review F1): read for as if it had been killed."""
    boot = 300
    sim = Sim(tools.probe_sim, directory, "--period-ms",
              "1", "--boot-every", str(boot), "--announce")
    first = Printer(tools.printer, sim, directory / "printer")
    try:
        wait_for("the first announced reset answered by the printer",
                 lambda: first.has(0) and "the target announced a reset: the probe stays off" in first.status())
        first.stop()
        stopped_at = len(first.lines())

        # The boot behind the reset waits 3 s for a host to listen and logs until its ring is full: that is where it
        # stays, for good if nobody reads. The seconds are the probe's, passed one by one meanwhile.
        def waits_for_a_reader():
            state = sim.passed(1000)
            return state if state[0] > stopped_at and state[2] else None

        stuck = wait_for(
            "the next boot's lines logged and waiting", waits_for_a_reader)
        # the pause (1.5 s), the grace to come back (1 s) and far more
        later = sim.passed(60_000)
        # (read for, the second boot would have ended, and others behind it, until the probe's own ring is full)
        check(later == stuck and stuck[0] <= 2 * boot,
              "stopped_in_pause: not read for after the pause (lines logged, bytes unread, waits: "
              f"{stuck}, a minute later {later})")
        # (no room for another line of about 14 bytes)
        check(4000 < stuck[1] < 4096,
              f"stopped_in_pause: the 4 KiB ring is full of what nobody read ({stuck[1]} bytes)")
        second = Printer(tools.printer, sim, directory /
                         "printer", name="printer_again")
        try:
            wait_for("the lines logged meanwhile in the log, and more",
                     lambda: second.has(stuck[0] + 300))
        finally:
            second.stop()
    finally:
        sim.stop()
    lines = second.lines()
    check(lines[:stopped_at] == list(range(stopped_at)) and lines == list(range(len(lines))),
          "stopped_in_pause: every line once, in order, across the stop and the next printer")
    status = second.status()
    check("new place" not in status and "no longer kept the place" not in status,
          "stopped_in_pause: its place taken, nothing said lost")


def stands_still(sim):
    """The target's firmware waits for a reader of its log, and has for a moment: no line more meanwhile."""
    before = sim.passed()
    time.sleep(0.3)
    return before[1] > 0 and before[2] and sim.passed() == before


def hung(tools, directory):
    """Two printers on one probe under a flood, one of them stopped (SIGSTOP, as Ctrl-Z does) with its connections open:
    every byte is kept for the stopped one, so the log stands still for both; after ten seconds the probe goes on
    without it (how long exactly: rtt_test and net_test). The other one has every line; the stopped one, going on, comes
    back by itself, says how much went by it, and has every line from there on."""
    sim = Sim(tools.probe_sim, directory, "--period-ms", "0")
    stopped = Printer(tools.printer, sim, directory / "printer_stopped")
    other = Printer(tools.printer, sim, directory / "printer_other")
    try:
        wait_for("lines in both logs",
                 lambda: stopped.has(200) and other.has(200))
        sim.passed()
        stopped_at = sim.at
        stopped.process.send_signal(signal.SIGSTOP)
        # What was under way when it stopped is no measure (the firmware logs as fast as this PC runs it): first the
        # log stands still for both, the target's ring full.
        wait_for("the log standing still", lambda: stands_still(sim))
        # By the probe's own time, which goes on by itself too: however slow this PC is, the log stood still from some
        # moment between the stop and here, and until some moment between the last look that found it so and the next.
        still_from, still_to = sim.at, sim.at
        logged = sim.passed()[0]
        while sim.passed(500)[0] == logged and sim.at - still_from < 20_000:
            still_to = sim.at
        check(still_to - still_from <= 10_000 <= sim.at - stopped_at,
              f"hung: the log stood still for ten seconds (at least {still_to - still_from} ms, "
              f"at most {sim.at - stopped_at} ms)")
        wait_for("the log going on without the stopped printer",
                 lambda: other.has(logged + 8000))
        check("kept nothing" not in stopped.status(),
              "hung: the stopped printer says nothing yet")
        stopped.process.send_signal(signal.SIGCONT)
        wait_for("the stopped printer saying what went by it",
                 lambda: "the probe kept nothing for this printer" in stopped.status())
        had = len(stopped.lines())
        wait_for("its log going on", lambda: stopped.has(had + 1000))
    finally:
        stopped.process.send_signal(signal.SIGCONT)
        stopped.stop()
        other.stop()
        sim.stop()
    pieces = runs(other.lines())
    check(len(pieces) == 1,
          f"hung: the other printer has every line, once, in order ({len(pieces)} pieces)")
    pieces = runs(stopped.lines())
    check(len(pieces) == 2 and pieces[1][0] > pieces[0][-1],
          f"hung: the stopped one every line but for one hole ({[(p[0], p[-1]) for p in pieces[:5]]})")
    said = re.findall(
        r"did not have yet is lost, (\d+) bytes", stopped.status())
    check(len(said) == 1 and int(
        said[0]) > 0, f"hung: and says how much is missing: {said} bytes")
    if len(pieces) == 2 and said:
        print(
            f"      hung: {pieces[1][0] - pieces[0][-1] - 1} lines missing, {said[0]} bytes said")


def reset_in_pause(tools, directory):
    """The same tour (probe_sim --announce, --flash: the image boots behind the chip's reset), the printer's own reset
    asked INSIDE its pause behind an announced reset (kvasir_bench reset while a tour runs): at its return it closes its
    place for good, resets, and reads the boot behind its reset from its first line. Lines may be missing only where
    its reset replaced a boot it had not read (one gap at most, said as such); never in the boots behind it."""
    sim = Sim(tools.probe_sim, directory, "--period-ms", "1",
              "--boot-every", "300", "--announce", "--flash")
    printer = Printer(tools.printer, sim, directory / "printer", control=True)
    client = tools.client
    try:
        control = client.control_socket_path(printer.log)
        wait_for("the printer's control socket", lambda: client.alive(control))
        wait_for("an announced reset answered by the printer",
                 lambda: printer.has(0) and "the target announced a reset: the probe stays off" in printer.status())
        with client.Connection(control, TIMEOUT) as c:
            reply = c.ask(client.req_reset())
        at_reset = len(printer.lines())
        wait_for("1000 more lines behind the reset",
                 lambda: printer.has(at_reset + 1000))
    finally:
        printer.stop()
        sim.stop()
    lines = printer.lines()
    gaps = [(a, b) for a, b in zip(lines, lines[1:]) if b != a + 1]
    unread = [line for line in printer.status().splitlines()
              if "passed unread" in line]
    check(len(gaps) <= 1 and all(b > a for a, b in gaps),
          f"reset_in_pause: every line once, in order, at most the replaced boot's missing (gaps {gaps[:5]})")
    check(all("replaced now by the printer" in line for line in unread) and len(unread) <= 1,
          f"reset_in_pause: no boot said unread but the one the reset replaced ({unread[:3]})")
    check(reply.get("ok", True) is not False,
          f"reset_in_pause: the reset came back ({reply})")


def reset_in_tour(tools, directory):
    """test_examples 80's tour as a board runs it (probe_sim --banner, --boots-unread: a boot logs its banner before a
    host listens, asks for its reset as soon as one does, and that reset waits for no reader), the printer's own reset
    asked INSIDE its pause behind an announced reset. The boot behind the announced reset has logged its banner by the
    pause's end: the probe reads it for the printer's place, and the printer takes it before it resets. The boot
    behind the printer's reset asks for its own reset as soon as the printer listens again: answered only by a session
    that read it (answered from the session the probe had kept of the boot before, its log was never read). Every
    line of every boot once, in order; no boot unread, none taken for one nobody saw."""
    sim = Sim(tools.probe_sim, directory, "--period-ms", "0", "--boot-every", "20", "--announce", "--banner", "19",
              "--boots-unread", "--flash")
    printer = Printer(tools.printer, sim, directory / "printer", control=True)
    client = tools.client
    try:
        control = client.control_socket_path(printer.log)
        wait_for("the printer's control socket", lambda: client.alive(control))
        wait_for("an announced reset answered by the printer",
                 lambda: printer.has(0) and "the target announced a reset: the probe stays off" in printer.status())
        with client.Connection(control, TIMEOUT) as c:
            reply = c.ask(client.req_reset())
        at_reset = len(printer.lines())
        wait_for("three more boots behind the reset",
                 lambda: printer.has(at_reset + 60))
    finally:
        printer.stop()
        sim.stop()
    lines = printer.lines()
    status = printer.status()
    gaps = [(a, b) for a, b in zip(lines, lines[1:]) if b != a + 1]
    unread = [line for line in status.splitlines() if "passed unread" in line]
    check(lines[:1] == [0] and not gaps,
          f"reset_in_tour: every line of every boot once, in order (gaps {gaps[:5]})")
    check(not unread, f"reset_in_tour: no boot unread ({unread[:3]})")
    check("the target booted again" not in status,
          "reset_in_tour: the boot behind the printer's reset is not taken for one nobody saw")
    check(reply.get("ok", True) is not False,
          f"reset_in_tour: the reset came back ({reply})")


def probe_restarted(tools, directory):
    """The probe starts again under a printer (probe_sim ended and started on the same port, its target too): the
    printer says once that what the probe had read and not delivered is lost, and its log goes on by itself."""
    sim = Sim(tools.probe_sim, directory, "--period-ms", "1")
    printer = Printer(tools.printer, sim, directory / "printer")
    try:
        try:
            wait_for("100 lines in the printer's log",
                     lambda: printer.has(100))
        finally:
            sim.stop()
        before = len(printer.lines())
        sim = Sim(tools.probe_sim, directory, "--period-ms",
                  "1", port=sim.port, name="probe_sim_again")
        wait_for("100 lines of the new run in the printer's log",
                 lambda: printer.has(before + 100))
        wait_for("the printer's word on it",
                 lambda: "the probe started again" in printer.status())
    finally:
        printer.stop()
        sim.stop()
    parts = runs(printer.lines())
    check(len(parts) == 2 and parts[0][0] == 0 and len(parts[1]) >= 100,
          "probe_restarted: the first run's lines in order, then the next run's in order")
    if len(parts) != 2:
        print(f"      runs of lines: {[(p[0], p[-1]) for p in parts][:10]}")
    said = printer.status().count("the probe started again")
    check(said == 1, f"probe_restarted: said once (said {said} times)")


class Waiting:
    """A tool that asks the printer for a value that never comes, one wait behind the other (from a thread)."""

    def __init__(self, client, control):
        self.client, self.control = client, control
        self.ended = threading.Event()
        self.answered = 0
        self.thread = threading.Thread(target=self.run)
        self.thread.start()

    def run(self):
        while not self.ended.is_set():
            try:
                with self.client.Connection(self.control, TIMEOUT) as c:
                    while not self.ended.is_set():
                        c.ask(self.client.req_wait(CONTROL_BLOCK,
                              4, "ne", 2000, value=BLOCK_ID_WORD))
                        self.answered += 1
            except (self.client.ControlError, OSError):
                self.ended.wait(0.05)   # the probe restarts: refused meanwhile

    def stop(self):
        self.ended.set()
        self.thread.join(TIMEOUT)


def probe_restart_waited(tools, directory):
    """... with a wait under way on the printer's control socket all the time: a look of the printer's at the probe
    that is nearly always open when the restart begins."""
    probe_restart_asked(tools, directory, waited=True)


def probe_restart_asked(tools, directory, restarts=10, waited=False):
    """The probe restarted by a client (probe_config) under a printer, again and again, the target logging on: what the
    probe had read is with the printer before it goes, what it had not stands in the target's ring - every line once,
    in order, across all of the restarts."""
    name = "probe_restart_waited" if waited else "probe_restart_asked"
    sim = Sim(tools.probe_sim, directory, "--period-ms", "1")
    printer = Printer(tools.printer, sim, directory /
                      "printer", control=waited)
    waiting = None
    try:
        if waited:
            control = tools.client.control_socket_path(printer.log)
            wait_for("the printer's control socket",
                     lambda: tools.client.alive(control))
            waiting = Waiting(tools.client, control)
        for i in range(restarts):
            before = len(printer.lines())
            wait_for("100 more lines in the printer's log",
                     lambda: printer.has(before + 100))
            subprocess.run([tools.probe_config, "--host", f"127.0.0.1:{sim.port}", "--name", f"bench-{i}", "--wait-s",
                            "60"], check=True, capture_output=True, timeout=TIMEOUT)
        before = len(printer.lines())
        wait_for("100 lines behind the last restart",
                 lambda: printer.has(before + 100))
    finally:
        if waiting:
            waiting.stop()
        printer.stop()
        sim.stop()
    if waiting:
        check(waiting.answered > 0, f"{name}: waits were answered")
    lines = printer.lines()
    whole = lines == list(range(len(lines)))
    check(whole, f"{name}: every line once, in order, across the restarts")
    if not whole:
        parts = runs(lines)
        print(
            f"      {restarts} restarts, runs of lines: {[(p[0], p[-1]) for p in parts][:restarts + 2]}")
    lost = printer.status().count("is lost")
    check(lost == 0, f"{name}: nothing said lost (said {lost} times)")


# The simulated firmware's RAM (host/kvasir_probe/sim/SimFirmware.hpp): its RTT control block, whose first word is
# "SEGG" for as long as it runs, and its up ring's write offset (the descriptor behind the block's 24 bytes, the
# offset its fourth word), which moves with every line it logs.
CONTROL_BLOCK = 0x20001000
BLOCK_ID_WORD = int.from_bytes(b"SEGG", "little")
WRITE_OFFSET = CONTROL_BLOCK + 24 + 12
# and the loop its cores run in (SimFirmware::loop, loopInstructions)
LOOP = 0x10000200
LOOP_INSTRUCTIONS = 256


def asked(tools, directory):
    """What tools ask of a printer on a probe - the program counter sampled, a value waited for - the probe does by
    itself, and the log goes on under it: every line once, in order."""
    client = tools.client
    sim = Sim(tools.probe_sim, directory, "--period-ms", "1", "--lines", "0")
    printer = Printer(tools.printer, sim, directory / "printer", control=True)
    try:
        wait_for("lines in the printer's log", lambda: printer.has(10))
        control = client.control_socket_path(printer.log)
        wait_for("the printer's control socket", lambda: client.alive(control))
        try:
            with client.Connection(control, TIMEOUT) as c:
                # as long as it takes to go round the loop: how many samples a time has is the machine's load
                asked_for = 100
                while True:
                    sample = c.ask(client.req_sample(asked_for))
                    if any(core["counted"] > core["addresses"] for core in sample["cores"]):
                        break
                    asked_for *= 2
                both = c.ask(client.req_sample(100, [0, 1], top=5))
                changed = c.ask(client.req_wait(
                    WRITE_OFFSET, 4, "changed", 60000))
                there = c.ask(client.req_wait(CONTROL_BLOCK, 4,
                              "eq", 60000, value=BLOCK_ID_WORD))
                never = c.ask(client.req_wait(CONTROL_BLOCK, 4,
                              "ne", 50, value=BLOCK_ID_WORD))
                try:
                    c.ask(client.req_sample(50, [5]))
                    refused = None
                except client.ControlError as error:
                    refused = str(error)
        except client.ControlError as error:
            raise RuntimeError(
                f"the printer answered an error: {error}") from error
        # lines logged after all of it: the log went on
        after = len(printer.lines()) + 200
        wait_for("200 more lines in the printer's log",
                 lambda: printer.has(after))
    finally:
        printer.stop()
        sim.stop()
    lines = printer.lines()
    check(lines == list(range(len(lines))) and len(lines) >= after,
          "asked: every line once, in order, with samples and waits under way")
    check(len(sample["cores"]) == 1 and sample["lasted_us"] >= asked_for * 1000,
          "asked: a sample of the core the printer is attached to, for the time asked")
    for core in sample["cores"] + both["cores"]:
        counts = [c["count"] for c in core["counts"]]
        check(core["samples"] > 0 and core["failed"] == 0
              and core["samples"] == core["none"] + core["uncounted"] + core["counted"],
              f"asked: core {core['core']}: every sample counted, without an address, or without room")
        check(counts == sorted(counts, reverse=True) and all(c["pc"] % 2 == 0 for c in core["counts"]),
              f"asked: core {core['core']}: the most sampled address first, no Thumb bit in an address")
        check(0 < core["addresses"] <= LOOP_INSTRUCTIONS
              and all(LOOP <= c["pc"] < LOOP + 2 * LOOP_INSTRUCTIONS for c in core["counts"]),
              f"asked: core {core['core']}: the addresses are the simulated firmware's loop's")
    if len(sample["cores"]) == 1:
        core, = sample["cores"]
        check(core["core"] == 0 and len(core["counts"]) == core["addresses"]
              and sum(c["count"] for c in core["counts"]) == core["counted"] and core["counted"] > core["addresses"],
              "asked: without a top, every address counted is listed with its count")
    check([c["core"] for c in both["cores"]] == [0, 1]
          and all(len(c["counts"]) == min(5, c["addresses"]) for c in both["cores"]),
          "asked: both cores at once, the list of each cut to its top")
    check(changed["hit"] and changed["first"] != changed["last"],
          "asked: a wait for the ring's write offset to change ends when the firmware logs")
    check(there["hit"] and there["last"] ==
          BLOCK_ID_WORD, "asked: a value that is there")
    check(not never["hit"] and never["first"] == never["last"] == BLOCK_ID_WORD and never["waited_us"] >= 50_000,
          "asked: a value that does not come: the answer when the time is over")
    check(refused is not None, "asked: a core the chip does not have is refused")


FLASHED = re.compile(r"flashed [^\n]*: (\d+) of (\d+) sectors? programmed")


def increasing(lines):
    """Every line once, in order, with lines missing allowed: what a flashing leaves of a log (the chip's flash routines
    use the RAM the firmware's ring is in, so what it held when the flashing began may be gone)."""
    return all(a < b for a, b in zip(lines, lines[1:]))


def flashed_in_a_flood(tools, directory):
    """The same with a firmware that logs as fast as its ring takes the lines, the second printer taking all of it,
    and three flashings one behind the other: each ends, finds its firmware and is not held up by the other's log."""
    flashed(tools, directory, name="flashed_in_a_flood", period=0, flashings=3)


def flashed(tools, directory, name="flashed", period=1, flashings=1):
    """A printer flashes its image file into the simulated chip (probe_sim --flash) through its control socket, while a
    second printer reads the same probe: the first flashes and finds the firmware it flashed (the firmware check
    after it), the second is told of the other client's flashing and logs on behind it, both in order."""
    client = tools.client
    sim = Sim(tools.probe_sim, directory,
              "--period-ms", str(period), "--flash")
    first = Printer(tools.printer, sim, directory / "first", control=True)
    second = Printer(tools.printer, sim, directory / "second")
    try:
        wait_for("lines in the first printer's log", lambda: first.has(50))
        wait_for("lines in the second printer's log", lambda: second.has(50))
        control = client.control_socket_path(first.log)
        wait_for("the first printer's control socket",
                 lambda: client.alive(control))
        try:
            with client.Connection(control, TIMEOUT) as c:
                for n in range(flashings):
                    c.ask(client.req_flash())
                    # the firmware check of the session the flashing began, behind the flashing's own message
                    wait_for("the firmware check behind the flashing",
                             lambda: first.status().count("flashed ") == n + 1
                             and "firmware matches" in first.status().rpartition("flashed ")[2])
                    state = c.ask(client.req_status())
                    # the second printer takes its log again before the next one
                    seen = len(second.lines()) + 100
                    wait_for("the second printer's log behind the flashing",
                             lambda: second.has(seen))
        except client.ControlError as error:
            raise RuntimeError(
                f"the printer answered an error: {error}") from error
        first_after = len(first.lines()) + 100
        second_after = len(second.lines()) + 100
        wait_for("100 more lines in the first printer's log",
                 lambda: first.has(first_after))
        wait_for("100 more lines in the second printer's log",
                 lambda: second.has(second_after))
    finally:
        second.stop()
        first.stop()
        sim.stop()
    status = first.status()
    counts = [m.groups() for m in FLASHED.finditer(status)]
    check(counts == [("1", "1")] + [("0", "1")] * (flashings - 1),
          f"{name}: one flashing a request, the image's one sector sent and programmed once (the chip's flash was erased)")
    check("flashing target failed" not in status,
          f"{name}: no flashing failed")
    check(state["firmware"]["state"] == "match" and not state["flashing"],
          f"{name}: the printer's status: the firmware it flashed runs, the flashing over")
    for who, printer in (("first", first), ("second", second)):
        lines = printer.lines()
        check(increasing(lines),
              f"{name}: the {who} printer's log: no line twice, in order")
        print(f"      {name}: the {who} printer: {lines[-1] + 1 - len(lines) - lines[0] if lines else 0} "
              f"lines missing of {len(lines)}")
    # Which of the two it says depends on where its session is when the flashing begins: the flashing's begin comes on
    # the stream it reads; a session it begins meanwhile (it took the reset in front of the flashing for a boot) finds
    # its requests refused busy and waits. Either way it is told, and its log goes on behind it (above).
    told = second.status()
    check("another client of the probe (\"uc_log_printer\") flashes the target" in told
          or "the probe keeps the target for another of its clients (it flashes it)" in told,
          f"{name}: the second printer says that another client flashes the target")
    check("another client of the probe" not in status,
          f"{name}: the first printer does not take its own flashing for another client's")


CASES = {"plain": plain, "one_a_directory": one_a_directory, "boots": boots, "rebuilt": rebuilt,
         "flashed_elsewhere": flashed_elsewhere, "rebuilt_in_flash": rebuilt_in_flash, "cuts": cuts, "killed": killed, "restarted": restarted,
         "restarted_stopped": restarted_stopped, "away": away,
         "away_boots": away_boots, "away_boots_ended": away_boots_ended, "kill_sweep": kill_sweep, "kill_sweep_boots": kill_sweep_boots, "away_in_pause": away_in_pause,
         "stopped_in_pause": stopped_in_pause, "hung": hung, "reset_in_pause": reset_in_pause, "reset_in_tour": reset_in_tour,
         "probe_restarted": probe_restarted, "probe_restart_asked": probe_restart_asked,
         "probe_restart_waited": probe_restart_waited, "asked": asked, "flashed": flashed,
         "flashed_in_a_flood": flashed_in_a_flood}


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--probe-sim", required=True, type=pathlib.Path)
    parser.add_argument("--printer", required=True, type=pathlib.Path)
    parser.add_argument("--probe-config", required=True, type=pathlib.Path)
    parser.add_argument("--uc-log-tools", required=True, type=pathlib.Path,
                        help="uc_log's tools directory: its uc_log_client.py asks the printer's control socket")
    parser.add_argument("cases", nargs="*",
                        help=f"of {', '.join(CASES)}; default: all")
    tools = parser.parse_args()
    unknown = [name for name in tools.cases if name not in CASES]
    if unknown:
        parser.error(f"no case {unknown[0]!r}")
    sys.path.insert(0, str(tools.uc_log_tools))
    tools.client = importlib.import_module("uc_log_client")
    for name in tools.cases or CASES:
        with tempfile.TemporaryDirectory(prefix=f"printer_e2e_{name}_") as temporary:
            directory = pathlib.Path(temporary)
            before = len(failures)
            print(f"-- {name}", flush=True)
            try:
                CASES[name](tools, directory)
            except (TimeoutError, RuntimeError, subprocess.SubprocessError, OSError) as error:
                check(False, f"{name}: {error}")
            if len(failures) != before:
                show(directory)
    if failures:
        print(f"{len(failures)} FAILURES")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
