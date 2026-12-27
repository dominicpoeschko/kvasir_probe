#!/usr/bin/env python3
"""probe_update, the program, on a simulated probe (probe_sim), both started as a user starts them.

An update that is kept: probe_update sends the image, the probe restarts into it, probe_update reaches it again and
looks until it is kept (half the trial time), and the printer's client reads the new build stamp from the probe's
Status - then a second update into the other place. An update whose image never comes up (probe_sim --update-dead):
the probe runs the image before it again and probe_update says so. A Commit whose reply is lost (probe_sim
--lose-commit-reply): probe_update does not call it refused, it looks until the new image is kept and says so. A probe
that has another address behind the restart: found by its serial number, and kept there; one that answers no search:
said. An image that is not the probe's: refused, nothing changed. And the command line's errors: a probe has to be
named. And --look, which asks and sends nothing.

No check depends on how long anything takes: every wait is for a program's end or a file, and a timeout only bounds a
hang. The trial times are short so that a fall back comes soon.

    update_e2e.py --probe-sim <probe_sim> --probe-update <probe_update>
"""
import argparse
import pathlib
import re
import socket
import subprocess
import sys
import tempfile
import threading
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
        self.output = open(directory / "probe_sim.txt", "w")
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


def image(probe_sim, path, stamp, size):
    subprocess.run([probe_sim, "--make-image", path, "--build", stamp, "--image-bytes", str(size)], check=True,
                   timeout=TIMEOUT)
    return path


def update(probe_update, sim, path, *options):
    run = subprocess.run([probe_update, "--host", f"127.0.0.1:{sim.port}", *options, path], capture_output=True,
                         text=True, timeout=TIMEOUT)
    print(run.stdout + run.stderr, flush=True)
    return run.returncode, run.stdout + run.stderr


def kept(probe_sim, probe_update, directory):
    sim = Sim(probe_sim, directory, "--build",
              "sim one", "--trial-ms", "20000")
    try:
        look = subprocess.run([probe_update, "--host", f"127.0.0.1:{sim.port}", "--look"], capture_output=True,
                              text=True, timeout=TIMEOUT)
        check(look.returncode == 0 and look.stdout.startswith('probe runs build "sim one", slot 0, takes '),
              "--look: what the probe runs, and that it takes updates")
        code, text = update(probe_update, sim, image(probe_sim, directory / "two.img", "sim two", 70000),
                            "--wait-s", "60")
        check(code == 0, f"an update kept: exit 0 (got {code})")
        check('probe runs build "sim one", slot 0' in text,
              "the probe said what it ran")
        check("(100 %)" in text, "the progress, to its end")
        check("runs on trial" in text and text.index("runs on trial") < text.rindex("probe is back"),
              "the new image on trial at the first look, kept at a later one")
        check('status: build "sim two"' in text,
              "the printer's client reads the new stamp in the Status")
        code, text = update(probe_update, sim, image(probe_sim, directory / "three.img", "sim three", 5000),
                            "--wait-s", "60")
        check(code == 0 and 'probe runs build "sim two", slot 1' in text and 'status: build "sim three"' in text,
              "a second update, into the other place")
    finally:
        sim.stop()


def dead(probe_sim, probe_update, directory):
    sim = Sim(probe_sim, directory, "--build", "sim one",
              "--trial-ms", "1500", "--update-dead")
    try:
        code, text = update(probe_update, sim, image(probe_sim, directory / "dead.img", "sim dead", 9000),
                            "--wait-s", "60")
        check(code == 4, f"an image that never comes up: exit 4 (got {code})")
        check('probe is back: build "sim one", slot 0' in text,
              "the probe runs the image before it again")
    finally:
        sim.stop()


def lost(probe_sim, probe_update, directory):
    sim = Sim(probe_sim, directory, "--build", "sim one",
              "--trial-ms", "20000", "--lose-commit-reply")
    try:
        code, text = update(probe_update, sim, image(probe_sim, directory / "lost.img", "sim lost", 9000),
                            "--wait-s", "60")
        check(
            code == 0, f"a Commit whose reply is lost, the image taken: exit 0 (got {code})")
        check("reply did not come" in text and "not updated" not in text,
              "the lost reply said as such, not as a refusal")
        check('probe is back: build "sim lost", slot 1' in text and 'status: build "sim lost"' in text,
              "the probe runs the new image, kept by the look")
    finally:
        sim.stop()


class Relay:
    """The address a probe has for a while: what comes to `host`, TCP on the control port and a search's UDP question,
    goes to probe_sim and back. `sessions`: this many connections, then the address is nobody's; None: until stop()."""

    def __init__(self, host, control, ask, sim_search, sessions=None):
        self.search = ("127.0.0.1", sim_search)
        self.control = ("127.0.0.1", control)
        self.sessions = sessions
        self.gone = threading.Event()
        self.tcp = socket.create_server(
            (host, control)) if host != "127.0.0.1" else None
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind((host, ask))
        self.ask = self.udp.getsockname()[1]
        threading.Thread(target=self.questions, daemon=True).start()
        if self.tcp:
            threading.Thread(target=self.connections, daemon=True).start()

    def questions(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as to:
            to.settimeout(TIMEOUT)
            while True:
                try:
                    question, asker = self.udp.recvfrom(2048)
                    if self.gone.is_set():
                        return
                    to.sendto(question, self.search)
                    self.udp.sendto(to.recv(2048), asker)
                except OSError:
                    return

    def connections(self):
        served = 0
        while served != self.sessions:
            try:
                client, _ = self.tcp.accept()
            except OSError:
                return
            with client, socket.create_connection(self.control) as probe:
                back = threading.Thread(
                    target=self.pump, args=(probe, client), daemon=True)
                back.start()
                self.pump(client, probe)
                back.join(timeout=TIMEOUT)
            served += 1
        self.stop()

    @staticmethod
    def pump(source, sink):
        try:
            while data := source.recv(65536):
                sink.sendall(data)
            sink.shutdown(socket.SHUT_WR)
        except OSError:
            pass

    def stop(self):
        """The address answers nothing any more, neither a connection nor a question."""
        if self.gone.is_set():
            return
        self.gone.set()
        if self.tcp:
            self.tcp.close()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as wake:   # out of recvfrom
            wake.sendto(b"-", self.udp.getsockname())


def moved(probe_sim, probe_update, directory):
    """probe_sim stands for the probe at its second address, 127.0.0.1; its first is a Relay at 127.0.0.2 that is gone
    after the connection the image goes over. The second address answers a search only from then on: a probe has one."""
    for searched in (True, False):
        sim = Sim(probe_sim, directory, "--build", "sim one",
                  "--trial-ms", "20000", "--discovery-port", "0")
        old = new = None
        try:
            search = int(re.search(r"search on UDP port (\d+)",
                         (directory / "probe_sim.txt").read_text())[1])
            old = Relay("127.0.0.2", sim.port, 0, search, sessions=1)

            def second():
                nonlocal new
                old.gone.wait(TIMEOUT)
                new = Relay("127.0.0.1", sim.port, ask, search)

            # the port the second address answers on
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as free:
                free.bind(("127.0.0.1", 0))
                ask = free.getsockname()[1]
            mover = threading.Thread(target=second, daemon=True)
            mover.start()
            places = ["--ask", f"127.0.0.2:{old.ask}",
                      "--ask", f"127.0.0.1:{ask}"] if searched else []
            new_image = image(probe_sim, directory /
                              "moved.img", "sim moved", 9000)
            run = subprocess.run([probe_update, "--host", f"127.0.0.2:{sim.port}", *places, "--wait-s",
                                  "60" if searched else "3", new_image],
                                 capture_output=True, text=True, timeout=TIMEOUT)
            text = run.stdout + run.stderr
            print(text, flush=True)
            mover.join(timeout=TIMEOUT)
            if searched:
                check(run.returncode == 0,
                      f"a probe with another address: exit 0 (got {run.returncode})")
                check(f"the probe answers at 127.0.0.1:{sim.port} now, not at 127.0.0.2:{sim.port}" in text,
                      "its new address, said")
                check('status: build "sim moved"' in text,
                      "the new image, kept there")
            else:
                check(run.returncode == 5,
                      f"another address and no answer to a search: exit 5 (got {run.returncode})")
                check(f"did not answer again at 127.0.0.2:{sim.port}; it answered no search" in text,
                      "that it could not be searched for, said")
        finally:
            for relay in (old, new):
                if relay:
                    relay.stop()
            sim.stop()


def refused(probe_sim, probe_update, directory):
    sim = Sim(probe_sim, directory, "--build",
              "sim one", "--trial-ms", "20000")
    try:
        other = directory / "other.img"
        other.write_bytes(bytes(range(256)) * 8)
        code, text = update(probe_update, sim, other)
        check(
            code == 3, f"an image that is not the probe's: exit 3 (got {code})")
        check("not a firmware of this probe" in text, "the probe's reason, told")
        code, text = update(probe_update, sim, image(probe_sim, directory / "good.img", "sim good", 100), "--wait-s",
                            "60")
        check(code == 0 and 'probe runs build "sim one", slot 0' in text,
              "the probe ran what it ran, and takes the next update")
    finally:
        sim.stop()


def commandLine(probe_update, directory):
    check(subprocess.run([probe_update], capture_output=True,
          timeout=TIMEOUT).returncode == 2, "no image: exit 2")
    check(subprocess.run([probe_update, "--host", "127.0.0.1:1", directory / "missing.img"], capture_output=True,
                         timeout=TIMEOUT).returncode == 1, "an image file that is not there: exit 1")
    # on USB: probe_sim is on TCP only, so only the command line's errors here (a probe on USB is the board's test)
    for line, what in ((["--host", "127.0.0.1", "--port", "x", "a"], "a port that is no number"),
                       (["a"], "no probe named"),
                       (["--look"], "--look and no probe named"),
                       (["--port", "1", "a"], "a port and no probe"),
                       (["--host", "127.0.0.1:1", "--look", "a"],
                        "--look and an image"),
                       (["--usb", "any", "--host", "127.0.0.1", "a"],
                        "--usb and --host both"),
                       (["--usb", "any", "--port", "1", "a"],
                        "--usb and --port both"),
                       (["--usb", "any", "--ask", "127.0.0.1", "a"],
                        "--usb and --ask both"),
                       (["--host", "127.0.0.1", "--ask", "[::1", "a"],
                        "--ask with a malformed address"),
                       (["--usb"], "--usb without a value")):
        check(subprocess.run([probe_update, *line], capture_output=True, timeout=TIMEOUT).returncode == 2,
              f"{what}: exit 2")
    image = directory / "any.img"
    image.write_bytes(bytes(64))
    # an address's forms (uc_log/probe/HostAndPort.hpp): a malformed one is the command line's error, a good one is
    # tried - nobody listens on port 1 of the loopback, so it is not reached (3), whichever family it is
    for host in ("[::1", "[::1]:0", "[::1]x", "127.0.0.1:", ":15373"):
        check(subprocess.run([probe_update, "--host", host, image], capture_output=True, timeout=TIMEOUT).returncode
              == 2, f"--host {host}: exit 2")
    for host in ("127.0.0.1:1", "[::1]:1"):
        tried = subprocess.run([probe_update, "--host", host, image],
                               capture_output=True, text=True, timeout=TIMEOUT)
        why = f"probe_update: no connection: {host.replace('[', '').replace(']', '')}: "
        check(tried.returncode == 3 and tried.stderr.startswith(why) and len(tried.stderr) > len(why) + 1,
              f"--host {host}: read, not reached: exit 3, and why")
    look = subprocess.run([probe_update, "--host", "127.0.0.1:1", "--look"], capture_output=True, text=True,
                          timeout=TIMEOUT)
    check(look.returncode == 5 and look.stderr == "probe_update: no answer: 127.0.0.1:1: Connection refused\n",
          "--look where nothing answers: exit 5, and why")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--probe-sim", required=True)
    parser.add_argument("--probe-update", required=True)
    arguments = parser.parse_args()
    with tempfile.TemporaryDirectory() as temporary:
        directory = pathlib.Path(temporary)
        commandLine(arguments.probe_update, directory)
        for case in (kept, dead, lost, moved, refused):
            print(f"-- {case.__name__}", flush=True)
            case(arguments.probe_sim, arguments.probe_update, directory)
    if failures:
        print(f"{len(failures)} checks failed")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
