#!/usr/bin/env python3
"""The probe's product tools (tools/install_probe.py, tools/update_probes.py) on simulated probes (probe_sim), started
as the justfile's `flash`, `install` and `update` start them.

The layout: the slots read from the real partition table, what an installation writes, what it refuses. An installation
through a Kvasir probe (probe_sim --flash is that probe, its simulated chip the new board): the partition table, the
image in slot A and slot B empty in the chip's flash, read back with the tool; then the new probe asked - a second
probe_sim, one that runs the image, one that runs another, none, and the probe that wrote, which runs the same image on
another chip.
Through a J-Link: a JLinkExe of this test's own that notes what it is given. On USB: a probe_update of this test's own,
no USB is touched. Updates: three probes one after the other; one that does not take the image; one the image does not
come up on, behind which the others are left alone.

No check depends on how long anything takes: every wait is for a program's end or a file, and a timeout only bounds a
hang.

    tools_e2e.py --probe-sim <probe_sim> --probe-tool <uc_log_probe_tool> --probe-update <probe_update>
"""
import argparse
import json
import pathlib
import subprocess
import sys
import tempfile
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.dont_write_bytecode = True
import install_probe  # noqa: E402

TABLE = ROOT / "src/kvasir_probe/rp2350/partition_table.bin"
TIMEOUT = 120.0

failures = []


def check(condition, what):
    if not condition:
        failures.append(what)
        print(f"FAIL: {what}", flush=True)


class Sim:
    """probe_sim on a free pair of ports."""

    def __init__(self, probe_sim, directory, *options):
        directory.mkdir()
        ports = directory / "ports"
        self.output = open(directory / "probe_sim.txt", "w")
        self.process = subprocess.Popen([probe_sim, "--port", "0", "--ports-file", ports, *map(str, options)],
                                        stdout=self.output, stderr=subprocess.STDOUT)
        deadline = time.monotonic() + TIMEOUT
        while not ports.exists():
            if time.monotonic() > deadline or self.process.poll() is not None:
                raise RuntimeError("probe_sim did not start")
            time.sleep(0.02)
        self.at = f"127.0.0.1:{ports.read_text().split()[0]}"

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.process.terminate()
        self.process.wait(timeout=TIMEOUT)
        self.output.close()


def run(*command):
    done = subprocess.run([str(c) for c in command],
                          capture_output=True, text=True, timeout=TIMEOUT)
    print(f"$ {' '.join(pathlib.Path(str(c)).name for c in command)}\n{done.stdout}{done.stderr}", flush=True)
    return done.returncode, done.stdout, done.stderr


def make_image(tools, path, stamp, size):
    subprocess.run([tools.probe_sim, "--make-image", path, "--build", stamp, "--image-bytes", str(size)], check=True,
                   timeout=TIMEOUT)
    return path.read_bytes()


def layout():
    table = TABLE.read_bytes()
    a, b = install_probe.slots(table)
    # rp2350/partition_table.json: A of 1016K behind the table's two sectors, B of 1012K, the settings behind it
    check((a, b) == ((0x2000, 0x100000), (0x100000, 0x1FD000)),
          f"the slots of the probe's partition table: {a}, {b}")
    header = (ROOT / "src/kvasir_probe/rp2350/BoardProduct.hpp").read_text()
    check("partition_table" in header,
          "the board's product names the partition table's layout")

    image = bytes(range(256)) * 20
    pieces = install_probe.layout(table, image)
    check([at for at, _ in pieces] == [0x10000000, 0x10100000],
          "written: from the flash's beginning, and slot B's")
    first, second = (data for _, data in pieces)
    check(first == table + b"\xff" * (0x2000 - len(table)) + image,
          "the table, blank up to slot A - no second table behind it -, the image")
    check(second == b"\xff" * 4096, "slot B's first sector blank")

    def refused(*args):
        try:
            install_probe.layout(*args)
        except ValueError as e:
            return str(e)
        return ""
    check("slot A takes 1040384" in refused(table, bytes(0x100000)),
          "an image longer than slot A: refused")
    check("empty" in refused(table, b""), "an empty image: refused")
    check("marker" in refused(image, image),
          "a file that is no partition table: refused")
    check("ends inside" in refused(
        table[:20], image), "a partition table cut short: refused")
    unlinked = bytearray(table)
    # partition B's flags: a link to partition 0 as its A
    at = table.index((0xFC061003).to_bytes(4, "little"))
    unlinked[at] = 0x01
    check("no A/B pair" in refused(bytes(unlinked), image),
          "a table without a B linked to its A: refused")
    early = bytearray(table)
    # partition A's first sector, 2: the table itself is in front of it
    early[12] = 0
    check("slot A begins at 0x0" in refused(bytes(early), image),
          "a table longer than the room before slot A: refused")


def serials():
    """A probe's serial number out of its chip's id, as OTP_DATA shows it: the low word first, little endian."""
    def of(chip_id):
        return install_probe.serial_of(bytes.fromhex(chip_id)[::-1])
    check(of("1334562912345678") == "51000001",
          "the id's words folded, the lowest byte first")
    check(of("0102030405060708") == "0C040404",
          "as the firmware folds that id (usb_test.cpp, testChipId)")
    for nothing in ("FF" * 8, "00" * 8):
        try:
            of(nothing)
            check(False, f"the id {nothing}: refused")
        except install_probe.NotDone as e:
            check("cannot be read" in str(e),
                  f"the id {nothing}: refused, and why")


def tree(directory, tools, arguments, stamp="sim new", size=70000):
    """What the tools take of a firmware tree: an image and its printer arguments."""
    directory.mkdir()
    image = make_image(tools, directory / "release_flash.bin", stamp, size)
    (directory / "release.printer_args").write_text("".join(f"{a}\n" for a in (
        "--device", "RP2350_M33_0", "--speed", "25000", "--hex_file", "release_flash.hex", *arguments)))
    return image


def install(tools, build, *options, probe_update=None):
    return run(sys.executable, "-B", ROOT / "tools/install_probe.py", "--build", build, "--variant", "release",
               "--table", TABLE, "--probe-tool", tools.probe_tool, "--probe-update", probe_update or tools.probe_update,
               *options)


# a probe_sim's serial number is 51000001, and this is the id of a chip whose probe has it; a simulated chip without it
# is another board
OF_PROBE_SIM = ("--chip-id", "1334562912345678")


def stand_in(path, *lines):
    """A program of this test's own in the place of another: it notes what it is given, a run a line."""
    path.write_text(f"#!{sys.executable}\nimport json, pathlib, sys\narguments = sys.argv[1:]\n"
                    f"with open({str(path) + '.given'!r}, 'a') as given:\n"
                    "    given.write(json.dumps(arguments) + '\\n')\n" + "".join(f"{line}\n" for line in lines))
    path.chmod(0o755)
    return path


def given(program):
    file = pathlib.Path(f"{program}.given")
    return [json.loads(line) for line in file.read_text().splitlines()] if file.exists() else []


def last(text):
    return text.strip().splitlines()[-1] if text.strip() else ""


def through_a_probe(tools, directory):
    with Sim(tools.probe_sim, directory / "bench", "--flash", *OF_PROBE_SIM) as bench:
        build = directory / "tree"
        image = tree(build, tools, ("--backend", "probe", "--host", bench.at))
        target = ("--host", bench.at, "--device", "RP2350_M33_0")
        # what a probe's flash can hold before: an image where the partition table goes, one of an update in slot B
        plain = build / "before.hex"
        plain.write_text(install_probe.intel_hex(
            [(0x10000000, image), (0x10100000, image)]))
        code, _, _ = run(tools.probe_tool, "flash",
                         *target, "--hex_file", plain)
        check(code == 0, "the flash before: written")

        code, out, _ = install(tools, build)
        check(code == 0 and last(out).startswith("OK: written"),
              "an installation: done, one line at the end")
        table = TABLE.read_bytes()

        def flash(at, size):
            file = build / "read.bin"
            done, _, _ = run(tools.probe_tool, "dump", *
                             target, hex(at), size, file)
            return file.read_bytes() if done == 0 else b""
        check(flash(0x10000000, 0x2000) == table.ljust(0x2000, b"\xff"),
              "the partition table, blank up to slot A")
        check(flash(0x10002000, len(image)) == image, "the image in slot A")
        check(flash(0x10100000, 4096) == b"\xff" * 4096,
              "slot B's first sector blank: the image there boots no more")
        check(flash(0x10101000, 4096) ==
              image[4096:8192], "nothing else of the flash touched")

        # the new probe asked itself: it runs that image
        with Sim(tools.probe_sim, directory / "new", "--build", "sim new") as new:
            code, out, _ = install(tools, build, "--check", f"host:{new.at}")
            check(code == 0 and last(out) == "OK: Kvasir probe 51000001 runs sim new and takes updates "
                  f"(just update host:{new.at})", "with --check: the probe itself says so, in the last line")
        with Sim(tools.probe_sim, directory / "other", "--build", "sim other") as other:
            code, out, _ = install(tools, build, "--check", f"host:{other.at}")
            check(code == 1 and last(out).startswith("WRITTEN, but NOT CHECKED: ")
                  and "runs another build, sim other" in last(out),
                  "a probe there that runs another build: exit 1, and which")
        code, out, _ = install(tools, build, "--check",
                               "host:127.0.0.1:1", "--wait-s", "0")
        check(code == 1 and last(out).startswith("WRITTEN, but NOT CHECKED: ") and "Connection refused" in last(out),
              "no probe there: exit 1, and why, in one line")

        # on USB: the board just written is looked for by its serial number - a bench has several probes there
        usb = stand_in(directory / "probe_update", "print('probe_update: no answer: its reason', file=sys.stderr)",
                       "sys.exit(5)")
        code, out, _ = install(tools, build, "--check",
                               "usb", "--wait-s", "7", probe_update=usb)
        check(given(usb) == [["--usb", "51000001", "--look",
              "--wait-s", "7"]], "--check usb: this board and no other")
        check(code == 1 and last(out) == "WRITTEN, but NOT CHECKED: usb:51000001: probe_update: no answer: its reason",
              "not there: which one was looked for, and why it was not found")
        code, out, _ = install(tools, build, "--check",
                               "usb:0a1b2c3d", probe_update=usb)
        check(code == 1 and "flashed" not in out and len(given(usb)) == 1 and last(out)
              == "NOT WRITTEN: usb:0A1B2C3D is not the board on a Kvasir probe, that is usb:51000001",
              "another board named than the one on the debug port: nothing written")

    # a probe there that is not the board just written - here the one that wrote, with the same image, as every probe
    # of a bench installed from one tree: the new board is dead, and this is not taken for it
    with Sim(tools.probe_sim, directory / "writer", "--flash", "--build", "sim new") as writer:
        build = directory / "second"
        tree(build, tools, ("--backend", "probe", "--host", writer.at))
        code, out, _ = install(tools, build, "--check", f"host:{writer.at}")
        check(code == 1 and last(out) == f"WRITTEN, but NOT CHECKED: host:{writer.at} is the probe 51000001, not the "
              "board just written, CC4C4444", "the probe that wrote answers there: exit 1, and which one it is")

    build = directory / "tree"
    code, out, _ = install(tools, build)
    check(code == 1 and last(out).startswith("NOT WRITTEN: "),
          "the bench's probe gone: exit 1, one line at the end")
    code, _, err = install(tools, directory / "nowhere")
    check(code == 2 and "build the variant first" in err, "no image built: exit 2")


def through_a_jlink(tools, directory):
    build = directory / "jlink"
    tree(build, tools, ("--probe", "some J-Link"))
    script = 'connect\nr\nh\nloadfile release_flash.hex\nr\nh\nr\ng\nq'
    (build / "release_flash.jlink").write_text(script)
    # it says what JLinkExe says, much, and the chip's id where the script reads it
    fake = stand_in(build / "JLinkExe", "script = pathlib.Path(arguments[-1]).read_text()",
                    "with open('scripts', 'a') as scripts: scripts.write(script + '\\n--\\n')",
                    "print('\\n'.join(f'line {n}' for n in range(100)))",
                    "if 'mem32 0x40130000 2' in script and not pathlib.Path('hidden').exists():",
                    "    print('J-Link>mem32 0x40130000 2\\n40130000 = 12345678 13345629 ')",
                    "if pathlib.Path('stops').exists(): sys.exit(0)",
                    "print('J-Link>q')",
                    "sys.exit(1 if pathlib.Path('fails').exists() else 0)")

    def scripts():
        """The scripts run since the last look."""
        file = build / "scripts"
        ran = file.read_text().split("\n--\n")[:-1] if file.exists() else []
        file.unlink(missing_ok=True)
        return ran
    writes = script.replace("release_flash.hex", "release_ab.hex")
    code, out, _ = install(tools, build, "--jlink-exe", fake)
    check(code == 0 and last(out).startswith("OK: written") and "line 1" not in out,
          "through the tree's J-Link: done, JLinkExe's own words left out")
    check(scripts() == [writes],
          "the tree's own J-Link script with the A/B file in it")
    check(given(fake)[0][:10] == ["-USB", "some J-Link", "-If", "SWD", "-Device", "RP2350_M33_0", "-Speed", "25000", "-ExitOnError", "1"],
          "the J-Link and the target as the tree names them")
    at_an_address = directory / "network J-Link"
    tree(at_an_address, tools, ("--host", "192.0.2.10"))
    (at_an_address / "release_flash.jlink").write_text(script)
    code, out, _ = install(tools, at_an_address, "--jlink-exe", fake)
    check(code == 0 and given(fake)[-1][:3] == ["-IP", "192.0.2.10", "-If"],
          "a network J-Link by its address")

    # then the new probe asked: which one that is, the chip's id says - read before anything is written
    reads = script.replace("loadfile release_flash.hex", "mem32 0x40130000 2")
    with Sim(tools.probe_sim, directory / "new", "--build", "sim new") as new:
        code, out, _ = install(tools, build, "--jlink-exe",
                               fake, "--check", f"host:{new.at}")
        check(code == 0 and last(out).startswith("OK: Kvasir probe 51000001 runs sim new and takes updates"),
              "with --check: the probe itself says so")
        check(scripts() == [reads, writes],
              "the chip's id read, then the file written")
        (build / "hidden").touch()
        code, out, _ = install(tools, build, "--jlink-exe",
                               fake, "--check", f"host:{new.at}")
        check(code == 1 and last(out).startswith("NOT WRITTEN: the chip's id cannot be read") and scripts() == [reads],
              "the chip's id not shown: nothing written")
    (build / "stops").touch()
    code, out, _ = install(tools, build, "--jlink-exe", fake)
    check(code == 1 and "line 99" in out
          and last(out).startswith("NOT WRITTEN: JLinkExe stopped before the end of its script"),
          "JLinkExe stops half way and ends with 0: not taken for done")
    (build / "stops").unlink()
    (build / "fails").touch()
    code, out, _ = install(tools, build, "--jlink-exe", fake)
    check(code == 1 and "line 99" in out and "line 1\n" not in out and last(out).startswith("NOT WRITTEN: JLinkExe"),
          "JLinkExe fails: the end of what it said, one line behind it, exit 1")
    code, out, _ = install(tools, build, "--jlink-exe", build / "none")
    check(code == 1 and "NOT WRITTEN: " in last(
        out), "no JLinkExe: exit 1, said")
    (build / "release_flash.jlink").write_text("connect\nq")
    code, out, _ = install(tools, build, "--jlink-exe", fake)
    check(code == 1 and "does not load release_flash.hex" in last(
        out), "a script without the image in it: said")


def update(tools, image, *where):
    return run(sys.executable, "-B", ROOT / "tools/update_probes.py", "--image", image, "--probe-update",
               tools.probe_update, "--probe-tool", tools.probe_tool, *where)


def updates(tools, directory):
    image = directory / "new.img"
    make_image(tools, image, "sim new", 9000)

    def sim(name, *options):
        # no target is attached: an image is kept after half the trial time (core/Probe.hpp)
        trial = () if "--trial-ms" in options else ("--trial-ms", "20000")
        return Sim(tools.probe_sim, directory / name, "--build", f"sim {name}", *trial, *options)

    with sim("one") as one, sim("two") as two, sim("three") as three:
        where = [f"host:{s.at}" for s in (one, two, three)]
        code, out, _ = update(tools, image, *where)
        check(code == 0 and last(out).startswith("OK: 3 probes, all with this image and the schema 0x"),
              "three probes: all updated, one line at the end")
        check(
            all(f"{w}: updated; runs the image" in out for w in where), "each one's result")

        # one that is not there: the others are updated, and the end says it is not all of them
        make_image(tools, image, "sim newer", 9000)
        code, out, _ = update(
            tools, image, where[0], "host:127.0.0.1:1", where[1])
        check(code == 1 and "host:127.0.0.1:1: not updated: it runs what it ran; no answer: " in out
              and out.count("updated; runs the image") == 2
              and last(out) == "NOT DONE: 2 of 3 probes updated to this image",
              "one not reached: the next is updated all the same, exit 1, which one is said")

        # refused by a probe that runs the image's build already: not updated, whatever it runs
        damaged = directory / "damaged.img"
        # none of the probe's own; its build's stamp is whole
        damaged.write_bytes(b"?" + image.read_bytes()[1:])
        code, out, _ = update(tools, damaged, where[0])
        check(code == 1 and f"{where[0]}: not updated: it runs what it ran; runs the image" in out
              and last(out) == "NOT DONE: 0 of 1 probes updated to this image",
              "an image refused by a probe that runs its build: exit 1")

    with sim("dead", "--trial-ms", "1500", "--update-dead") as dead, sim("last") as last_one:
        code, out, _ = update(
            tools, image, f"host:{dead.at}", f"host:{last_one.at}")
        check(code == 1 and "fell back: it runs the image before; runs ANOTHER build: sim dead" in out,
              "an image that does not come up: said, with what the probe runs")
        check(f"host:{last_one.at}: left alone; runs ANOTHER build: sim last" in out,
              "behind it the others are left alone")

    code, _, err = update(tools, image, "192.0.2.7")
    check(code == 2 and "names no probe: usb, usb:<serial> or host:<address>" in err,
          "a probe named wrong: exit 2")
    code, _, _ = update(tools, directory / "none.img", "usb")
    check(code == 2, "no image: exit 2, no probe asked")


def recipes():
    text = (ROOT / "justfile").read_text()
    check("--target flash_" not in text,
          "no recipe runs the tree's flash_<variant>: it writes the image over the partition table")
    check('default_variant := "release"' in text,
          "what is built, written and sent by default: release")
    guard = json.loads((ROOT / ".kvasir_bench.json").read_text())
    check(guard["confirm"].get("flash"),
          "a bench tool that would run flash_<variant> is told to ask first")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--probe-sim", required=True)
    parser.add_argument("--probe-tool", required=True)
    parser.add_argument("--probe-update", required=True)
    tools = parser.parse_args()
    recipes()
    layout()
    serials()
    with tempfile.TemporaryDirectory(prefix="kvasir_probe_tools_e2e_") as tmp:
        for case in (through_a_probe, through_a_jlink, updates):
            print(f"-- {case.__name__}", flush=True)
            directory = pathlib.Path(tmp) / case.__name__
            directory.mkdir()
            case(tools, directory)
    if failures:
        print(f"{len(failures)} FAILURES")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
