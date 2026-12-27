#!/usr/bin/env python3
"""A flashing end to end: uc_log_probe_tool, the program (its client, FlashRun), flashing images of its own through
probe_sim --flash (the probe's engine, the target's flash writer, the simulated chip and its flash part), each result
read back through the tool.

- a changed image of three units: every sector programmed; the same image again: none; one sector of many changed:
  that sector and the image's first (commit order: whatever is written, the first sector is too, last)
- a flashing cut at each of its write calls (probe_sim --cut-at-write-call: every connection cut as the
  chip starts that erase or program call, the client gone): the flash holds the image's first sector only where it
  holds the whole image (the first sector erased first, programmed last); the next flashing writes the image
- a second client while a flashing runs: its status answered, the flashing unharmed
- an image beyond the chip's size: refused before anything is written, the flash as it was
- a part of an id without a row on a blank chip (probe_sim --flash-chip): its size not proven, refused before
  anything is written, the line naming the id

No check depends on how long anything takes: a cut is at a write call of the flashing's own, counted by probe_sim,
and the second client asks while the flashing waits at a call. A timeout only bounds a hang.

    flash_e2e.py --probe-sim <probe_sim> --probe-tool <uc_log_probe_tool>
"""
import argparse
import pathlib
import random
import re
import subprocess
import sys
import tempfile
import time

TIMEOUT = 120.0
FLASH = 0x10000000
SECTOR = 4096
SECTORS = 40   # three units: 16 + 16 + 8

failures = []


def check(condition, what):
    if not condition:
        failures.append(what)
        print(f"FAIL: {what}", flush=True)
    else:
        print(f"ok: {what}", flush=True)


class Sim:
    """probe_sim --flash on a free pair of ports; `chip` names its flash part by JEDEC id."""

    def __init__(self, probe_sim, directory, chip=None, cut=None):
        self.cut_file = directory / "flash_at_cut.bin"
        directory.mkdir(parents=True, exist_ok=True)
        self.files = directory / "firmware"
        ports = directory / "ports"
        self.text = directory / "probe_sim.txt"
        self.output = open(self.text, "w")
        command = [probe_sim, "--port", "0", "--ports-file", ports, "--discovery-port", "0", "--firmware",
                   self.files, "--flash"]
        if chip is not None:
            command += ["--flash-chip", chip]
        if cut is not None:
            command += ["--cut-at-write-call",
                        str(cut), "--cut-flash-file", self.cut_file]
        self.process = subprocess.Popen(
            command, stdout=self.output, stderr=subprocess.STDOUT)
        deadline = time.monotonic() + TIMEOUT
        while not ports.exists():
            if time.monotonic() > deadline or self.process.poll() is not None:
                raise RuntimeError("probe_sim did not start")
            time.sleep(0.02)
        self.port = int(ports.read_text().split()[0])
        self.host = f"127.0.0.1:{self.port}"

    def args(self, image):
        """A target's printer arguments naming `image` (a hex file in the firmware's folder)."""
        path = self.files / f"{image}.printer_args"
        path.write_text("--device\nRP2350_M33_0\n--speed\n25000\n--map_file\nsim.map\n"
                        f"--hex_file\n{image}.hex\n--string_constants_file\nsim_string_constants.json\n"
                        f"--host\n{self.host}\n--backend\nprobe\n")
        return path

    def write_calls(self):
        """The erase and program calls the chip started so far (probe_sim prints each)."""
        self.output.flush()
        return sum(1 for line in self.text.read_text().splitlines() if line.startswith("write call "))

    def stop(self):
        self.process.terminate()
        self.process.wait(timeout=TIMEOUT)
        self.output.close()


def run(program, *options):
    done = subprocess.run([program, *map(str, options)],
                          capture_output=True, text=True, timeout=TIMEOUT)
    print(f"$ {pathlib.Path(program).name} {' '.join(map(str, options))}\n{done.stdout}{done.stderr}", flush=True)
    return done.returncode, done.stdout, done.stderr


def image_of(seed, sectors=SECTORS):
    """`sectors` sectors of bytes from `seed`, from the flash's start."""
    rng = random.Random(seed)
    return bytearray(rng.randbytes(sectors * SECTOR))


def write_hex(path, data, at=FLASH):
    lines = []
    upper = None
    for offset in range(0, len(data), 16):
        address = at + offset
        if address >> 16 != upper:
            upper = address >> 16
            record = bytes([2, 0, 0, 4, upper >> 8, upper & 0xFF])
            lines.append(":" + record.hex().upper() +
                         f"{(-sum(record)) & 0xFF:02X}")
        chunk = data[offset:offset + 16]
        record = bytes([len(chunk), (address >> 8) & 0xFF,
                       address & 0xFF, 0]) + bytes(chunk)
        lines.append(":" + record.hex().upper() +
                     f"{(-sum(record)) & 0xFF:02X}")
    lines.append(":00000001FF")
    path.write_text("\n".join(lines) + "\n")


def flash(tool, sim, name, data, at=FLASH):
    write_hex(sim.files / f"{name}.hex", data, at)
    return run(tool, "flash", "--args_file", sim.args(name))


def programmed(out):
    found = re.search(
        r"flashed [^\n]*: (\d+) of (\d+) sectors? programmed", out)
    return (int(found.group(1)), int(found.group(2))) if found else None


def read_flash(tool, sim, sectors=SECTORS):
    code, out, _ = run(tool, "read", "--args_file",
                       sim.args("a"), hex(FLASH), sectors * SECTOR)
    if code != 0:
        return None
    return bytes.fromhex("".join(line.split(":", 1)[1] for line in out.splitlines() if line.startswith("0x")))


def sector(data, n):
    return bytes(data[n * SECTOR:(n + 1) * SECTOR])


def scenario(tools, directory):
    tool = tools.probe_tool
    sim = Sim(tools.probe_sim, directory / "w25q16")
    try:
        a = image_of(1)
        b = image_of(2)

        code, out, _ = flash(tool, sim, "a", a)
        check(code == 0 and programmed(out) == (SECTORS, SECTORS),
              "a changed image: every sector programmed")
        check(read_flash(tool, sim) == a, "a changed image: read back")

        code, out, _ = flash(tool, sim, "a", a)
        check(code == 0 and programmed(out) == (0, SECTORS),
              "an unchanged image: no sector programmed")

        one = bytearray(a)
        one[25 * SECTOR + 100] ^= 0xFF
        code, out, _ = flash(tool, sim, "one", one)
        check(code == 0 and programmed(out) == (2, SECTORS),
              "one sector of many: it and the image's first programmed")
        check(read_flash(tool, sim) == one, "one sector of many: read back")
    finally:
        sim.stop()

    # cuts: on a blank chip `held` flashed whole, then a flashing of `new` cut at its k-th write call
    held = one
    new = b
    count = Sim(tools.probe_sim, directory / "count")
    try:
        flash(tool, count, "held", held)
        before = count.write_calls()
        flash(tool, count, "new", new)
        calls = count.write_calls() - before
    finally:
        count.stop()
    check(before >= 2 and calls >= 6,
          f"the cut flashing's write calls counted: {calls} behind {before}")
    for k in range(1, calls + 1):   # every write call of the flashing
        cut = Sim(tools.probe_sim, directory / f"cut{k}", cut=before + k)
        try:
            code, out, _ = flash(tool, cut, "held", held)
            check(code == 0 and read_flash(tool, cut) == held,
                  f"cut at write call {k}: the image held first")
            # the tool's first attempt cut off; the probe closes that flashing, and probe_sim writes the flash as it
            # left it; the tool's next attempt is the next flashing
            code, out, err = flash(tool, cut, "new", new)
            check("download attempt 1 of 3 failed" in err,
                  f"cut at write call {k}: the flashing's client cut off")
            check(cut.cut_file.exists(),
                  f"cut at write call {k}: the flash as the cut left it")
            if not cut.cut_file.exists():
                continue
            after = cut.cut_file.read_bytes()[:SECTORS * SECTOR]
            first_new = sector(after, 0) == sector(new, 0)
            whole_new = after == bytes(new)
            print(f"cut at write call {k} of {calls}: first sector new {first_new}, all new {whole_new}, sectors new "
                  f"{sum(sector(after, n) == sector(new, n) for n in range(SECTORS))}", flush=True)
            check(not first_new or whole_new,
                  f"cut at write call {k}: the first sector is the new image's only where every sector is")
            check(code == 0 and programmed(out) is not None and read_flash(tool, cut) == new,
                  f"cut at write call {k}: the next flashing writes the image")
        finally:
            cut.stop()

    sim = Sim(tools.probe_sim, directory / "w25q16b")
    try:
        code, out, _ = flash(tool, sim, "a0", a)
        check(code == 0 and read_flash(tool, sim)
              == a, "a second probe: the image a")
        # a second client while a flashing runs
        write_hex(sim.files / "second.hex", b)
        calls = sim.write_calls()
        flashing = subprocess.Popen([tool, "flash", "--args_file", sim.args("second")],
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        deadline = time.monotonic() + TIMEOUT
        while sim.write_calls() == calls and time.monotonic() < deadline and flashing.poll() is None:
            time.sleep(0.01)
        code, out, _ = run(tool, "status", "--host", sim.host, "--json")
        status_answered = code == 0
        flash_out = flashing.communicate(timeout=TIMEOUT)[0]
        print(flash_out, flush=True)
        check(status_answered,
              "a second client while a flashing runs: its status answered")
        check(flashing.returncode == 0 and programmed(flash_out) is not None,
              "a second client while a flashing runs: the flashing unharmed")
        check(read_flash(tool, sim) == b,
              "a second client while a flashing runs: read back")

        # an image beyond the chip (2 MiB): refused before anything is written
        beyond = bytearray(image_of(3, 2))
        code, out, err = flash(tool, sim, "beyond",
                               beyond, FLASH + 0x200000 - SECTOR)
        check(code != 0 and programmed(out) is None,
              "an image beyond the chip: refused")
        check(read_flash(tool, sim) == b,
              "an image beyond the chip: the flash as it was")
    finally:
        sim.stop()

    # a part whose id has no row, on a chip whose flash is blank: no pair of sectors proves its size (FLASH design 2.2,
    # 9.4 a), so a unit past the first sectors is refused - before anything is written - and the line names the id
    sim = Sim(tools.probe_sim, directory / "unknown", chip="123456")
    try:
        before = read_flash(tool, sim)
        c = image_of(4)
        code, out, err = flash(tool, sim, "c", c)
        check(code != 0 and programmed(out) is None and "12 34 56" in err and "no row" in err,
              "a part without a row, its size not proven: refused, the line names its id")
        check(before is not None and read_flash(tool, sim) ==
              before, "a part without a row: nothing written")
    finally:
        sim.stop()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--probe-sim", required=True)
    parser.add_argument("--probe-tool", required=True)
    tools = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="kvasir_probe_flash_e2e_") as tmp:
        scenario(tools, pathlib.Path(tmp))
    if failures:
        print(f"{len(failures)} FAILURES")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
