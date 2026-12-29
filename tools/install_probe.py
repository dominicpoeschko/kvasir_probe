#!/usr/bin/env python3
"""The probe's firmware written into its board through the board's debug port, as the probe's update needs it: the
partition table, the image in slot A, and slot B empty - and one line at the end that says whether it is in place.

    install_probe.py --build DIR --variant NAME --table partition_table.bin --probe-tool T
                     [--probe-update U --check WHERE [--wait-s N]] [--jlink-exe PROGRAM]

DIR is the firmware tree, NAME one of its images. How the board is reached is the tree's to say (`just set-probe`): the
J-Link of its J-Link script, or another Kvasir debug probe. `just flash` and `just install` are this.

The image alone, written where a firmware usually goes, takes the partition table's place: the probe runs and refuses
every update from then on. So the tree's own <NAME>_flash.hex is not what is written, but <NAME>_ab.hex, made here:
- the partition table at the flash's beginning, blank up to slot A: the boot ROM considers a second table behind it, in
  the other boot slot (RP2350 datasheet 5.1.15);
- the image in slot A;
- slot B's first sector blank: an image an update left there can have the higher version, and the boot ROM takes that.
Where the slots are is read from the table (RP2350 datasheet 5.9.4, Tables 499 to 502).

--check WHERE (usb, usb:<serial>, host:<address>[:<port>]): the new probe itself is asked, on its own USB or network,
until it answers (--wait-s, 60): it has to be the board that was written, run this image and take updates. Which board
that is, is read from its chip through the debug port before anything is written: a probe's serial number is made of the
chip's id. So `usb` is this board, however many probes are on USB; a usb:<serial> of another board is refused before the
writing, and a probe that answers at WHERE with another serial number - the one that wrote, one installed earlier - is
not taken for it. Without --check the last word is the writer's: a Kvasir probe proves what it wrote by the target's
SHA-256, a J-Link ends without an error.

Exit codes: 0 in place; 1 not; 2 the command line.
"""
import argparse
import pathlib
import re
import subprocess
import sys
import typing

import probes

# the flash's window (RP2350 datasheet 2.2, XIP_BASE)
FLASH = 0x10000000
SECTOR = 4096               # "a sector is 4 kB" (Table 501)
BLOCK_BEGIN = 0xFFFFDED3    # PICOBIN_BLOCK_MARKER_START (5.9.1)
# OTP_DATA_BASE (13.1), rows CHIPID0 to CHIPID3: "a 64-bit random identifier for this chip"
CHIP_ID = 0x40130000


class NotDone(Exception):
    """Why a step was not done, as the last line says it."""


class Slot(typing.NamedTuple):
    """A partition, in bytes from the flash's beginning."""
    begin: int
    end: int


def word(data: bytes, index: int) -> int:
    if len(data) < 4 * index + 4:
        raise ValueError("no partition table: it ends inside a partition")
    return int.from_bytes(data[4 * index:4 * index + 4], "little")


def slots(table: bytes) -> tuple[Slot, Slot]:
    """The A/B pair of a partition table: the first partition with a B linked to it (5.9.4, Tables 499 to 502)."""
    if word(table, 0) != BLOCK_BEGIN:
        raise ValueError(
            "no partition table: it does not begin with a block's marker")
    count = word(table, 1) >> 24 & 0xF
    found: list[tuple[Slot, int]] = []
    at = 3      # behind the marker, the item's header and the unpartitioned space's word
    for _ in range(count):
        location, flags = word(table, at), word(table, at + 1)
        at += 2
        found.append((Slot((location & 0x1FFF) * SECTOR,
                     ((location >> 13 & 0x1FFF) + 1) * SECTOR), flags))
        at += 2 if flags & 0x1 else 0               # HAS_ID: 64 bits
        at += flags >> 7 & 0x3                      # ACCEPTS_NUM_EXTRA_FAMILIES
        if flags & 0x1000:                          # HAS_NAME: a length byte, the name, padded to a word
            at += ((word(table, at) & 0x7F) + 1 + 3) // 4
    for slot, flags in found:
        a = flags >> 3 & 0xF                        # LINK_VALUE
        if flags >> 1 & 0x3 == 1 and a < count:     # LINK_TYPE A_PARTITION: "This is a B partition"
            return found[a][0], slot
    raise ValueError("the partition table has no A/B pair")


def layout(table: bytes, image: bytes) -> list[tuple[int, bytes]]:
    """What is written, as addresses and bytes: everything else of the flash stays (the probe's settings too)."""
    a, b = slots(table)
    if not image:
        raise ValueError("the image is empty")
    if len(image) > a.end - a.begin:
        raise ValueError(
            f"the image has {len(image)} bytes, slot A takes {a.end - a.begin}")
    if len(table) > a.begin:
        raise ValueError(
            f"the partition table has {len(table)} bytes, slot A begins at {a.begin:#x}")
    return [(FLASH, table.ljust(a.begin, b"\xff") + image), (FLASH + b.begin, b"\xff" * SECTOR)]


def intel_hex(pieces: list[tuple[int, bytes]]) -> str:
    def record(kind: int, offset: int, data: bytes) -> str:
        raw = bytes([len(data), offset >> 8, offset & 0xFF, kind]) + data
        return f":{(raw + bytes([-sum(raw) & 0xFF])).hex().upper()}\n"
    out, bank = [], None
    for base, data in pieces:
        # a piece begins on a sector: no record crosses its 64 KiB
        for done in range(0, len(data), 16):
            address = base + done
            if address >> 16 != bank:
                bank = address >> 16
                out.append(record(4, 0, bank.to_bytes(2, "big")))
            out.append(record(0, address & 0xFFFF, data[done:done + 16]))
    return "".join(out) + record(1, 0, b"")


def option(arguments: list[str], name: str) -> str:
    """The value of an option in a <target>.printer_args, one argument a line."""
    return arguments[arguments.index(name) + 1] if name in arguments else ""


def serial_of(chip_id: bytes) -> str:
    """The serial number the probe on the chip with this id has: its firmware folds the id's 64 bits to 32
    (core/UsbDevice.hpp SerialNumber, chip_rp_common's serialNumber())."""
    if len(set(chip_id)) == 1:      # "or all-ones on permission failure" (13.1); no chip has the id 0
        raise NotDone(f"the chip's id cannot be read: {chip_id.hex()}")
    return bytes(low ^ high for low, high in zip(chip_id[:4], chip_id[4:])).hex().upper()


class ThroughProbe:
    """The board through the Kvasir probe its tree is on."""
    name = "a Kvasir probe"

    def __init__(self, args, arguments: pathlib.Path):
        self.command = [args.probe_tool]
        self.target = ["--args_file", str(arguments)]

    def chip_id(self) -> bytes:
        done = subprocess.run([*self.command, "read", *self.target,
                              hex(CHIP_ID), "8"], capture_output=True, text=True)
        found = re.search(
            rf"^{CHIP_ID:#010x}:((?: [0-9a-f]{{2}}){{8}})$", done.stdout, re.MULTILINE)
        if done.returncode != 0 or not found:
            raise NotDone(
                f"the chip's id cannot be read: {probes.last_line(done)}")
        return bytes.fromhex(found[1])

    def write(self, image: pathlib.Path) -> None:
        done = subprocess.run(
            [*self.command, "flash", *self.target, "--hex_file", str(image)])
        if done.returncode != 0:
            raise NotDone(
                f"uc_log_probe_tool flash ended with {done.returncode}, above is why")


class ThroughJLink:
    """The board through the tree's J-Link, as its flash_<target> does it: the same script with something else in the
    place of its loadfile."""
    name = "the J-Link"

    def __init__(self, args, arguments: pathlib.Path):
        script = args.build / f"{args.variant}_flash.jlink"
        text = script.read_text() if script.is_file() else ""
        self.connect, load, self.behind = text.partition(
            f"loadfile {args.variant}_flash.hex\n")
        if not load:
            raise NotDone(f"{script} does not load {args.variant}_flash.hex")
        self.script = args.build / f"{args.variant}_ab.jlink"
        words = arguments.read_text().splitlines()
        # which J-Link: the tree's, on the command line (its script does not name it: Kvasir_SDK cmake/jlink.cmake)
        address, name = option(words, "--host"), option(words, "--probe")
        probe = ["-IP", address] if address else [
            "-USB", name] if name else []
        self.command = [args.jlink_exe, *probe, "-If", "SWD", "-Device", option(words, "--device"), "-Speed",
                        option(words, "--speed"), "-ExitOnError", "1", "-NoGui", "1", "-CommandFile", self.script.name]

    def run(self, middle: str) -> str:
        """The script with `middle` in it, run; what JLinkExe said."""
        self.script.write_text(f"{self.connect}{middle}\n{self.behind}")
        try:
            done = subprocess.run(self.command, cwd=self.script.parent, capture_output=True, text=True,
                                  stdin=subprocess.DEVNULL)
        except OSError as e:
            raise NotDone(f"{self.command[0]}: {e.strerror}") from e
        if done.returncode != 0:
            print(
                "\n".join((done.stdout + done.stderr).splitlines()[-25:]), flush=True)
            raise NotDone(
                f"JLinkExe ended with {done.returncode}, above is the end of what it said")
        # a script that stopped at a question ends with 0 as well; every one ends in `q`, and JLinkExe echoes it
        if not re.search(r"^J-Link>q\s*$", done.stdout, re.MULTILINE):
            print("\n".join(done.stdout.splitlines()[-25:]), flush=True)
            raise NotDone(
                "JLinkExe stopped before the end of its script, above is the end of what it said")
        return done.stdout

    def chip_id(self) -> bytes:
        # "Mem32 <Addr> <NumItems>"; it answers "<address> = <word> <word>"
        found = re.search(rf"^{CHIP_ID:08X} = ([0-9A-F]{{8}}) ([0-9A-F]{{8}})", self.run(f"mem32 {CHIP_ID:#x} 2"),
                          re.MULTILINE)
        if not found:
            raise NotDone(
                "the chip's id cannot be read: JLinkExe's mem32 did not show it")
        return b"".join(int(word, 16).to_bytes(4, "little") for word in found.groups())

    def write(self, image: pathlib.Path) -> None:
        self.run(f"loadfile {image.name}")


def ask_it(args, at: probes.Where, serial: str, image: bytes) -> str:
    """The board just written - the probe `serial` - asked itself; the last line."""
    look = subprocess.run([args.probe_update, *at.update, "--look", "--wait-s", str(args.wait_s)], capture_output=True,
                          text=True)
    if look.returncode != 0:
        raise NotDone(f"{at.text}: {probes.last_line(look)}")
    answer = probes.ask(args.probe_tool, at)
    if not answer.serial:
        raise NotDone(f"{at.text}: {answer.error}")
    if answer.serial != serial:
        raise NotDone(
            f"{at.text} is the probe {answer.serial}, not the board just written, {serial}")
    if not probes.runs(answer, image):
        raise NotDone(
            f"the probe {serial} at {at.text} runs another build, {answer.build}")
    return f"OK: Kvasir probe {serial} runs {answer.build} and takes updates (just update {at.text})"


def install(args, arguments: pathlib.Path, image: bytes) -> str:
    """Everything, in its order; the last line."""
    written = False
    try:
        pieces = layout(args.table.read_bytes(), image)
        on_probe = option(arguments.read_text().splitlines(),
                          "--backend") == "probe"
        board = (ThroughProbe if on_probe else ThroughJLink)(args, arguments)
        at, serial = args.check, ""
        if at:
            serial = serial_of(board.chip_id())
            print(
                f"==> the board on {board.name}: Kvasir probe {serial}, by its chip's id", flush=True)
            if at.text == "usb":
                at = probes.where(f"usb:{serial}")
            elif at.text.startswith("usb:") and at.text != f"usb:{serial}":
                raise NotDone(
                    f"{at.text} is not the board on {board.name}, that is usb:{serial}")
        file = args.build / f"{args.variant}_ab.hex"
        file.write_text(intel_hex(pieces))
        print(f"==> {file}: the partition table, {args.variant} in slot A, slot B empty - through {board.name}",
              flush=True)
        board.write(file)
        written = True
        return (ask_it(args, at, serial, image) if at else
                "OK: written. The probe itself was not asked (`just install <where>` does)")
    except (NotDone, ValueError) as e:
        raise NotDone(
            f"{'WRITTEN, but NOT CHECKED' if written else 'NOT WRITTEN'}: {e}") from e


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--build", type=pathlib.Path, required=True)
    parser.add_argument("--variant", required=True)
    parser.add_argument("--table", type=pathlib.Path, required=True)
    parser.add_argument("--probe-tool", required=True)
    parser.add_argument("--probe-update")
    parser.add_argument("--check", type=probes.where,
                        metavar="WHERE", help=probes.FORMS)
    parser.add_argument("--wait-s", type=int, default=60)
    parser.add_argument("--jlink-exe", default="JLinkExe")
    args = parser.parse_args()
    if args.check and not args.probe_update:
        parser.error("--check needs --probe-update")
    args.build = args.build.resolve()
    arguments = args.build / f"{args.variant}.printer_args"
    raw = args.build / f"{args.variant}_flash.bin"
    for file in (args.table, arguments, raw):
        if not file.is_file():
            parser.error(f"no {file}: build the variant first")

    try:
        print(install(args, arguments, raw.read_bytes()))
    except NotDone as e:
        print(e)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
