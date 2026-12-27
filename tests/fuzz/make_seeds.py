#!/usr/bin/env python3
"""The seed inputs of the probe's fuzzers (README.md), written from their steps: tests/fuzz/seeds/<fuzzer>/<name>.

A seed is a program of the fuzzer's: the first byte its pieces, then steps. The files are checked in; run this again
when a fuzzer's steps change (`make_seeds.py --check` fails when they are not what it writes: ctest fuzz_seeds).
"""

import argparse
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent


def number(value):
    return value.to_bytes(2, "little")


# ---- fuzz_probe_update.cpp: Updating::step, and the steps 0xC0 (a second updater) and 0xE0 (a printer)
def opening(image):
    return bytes([0, image])


def begin(what=3, value=0):
    return bytes([1, what]) + number(value)


def right(size):
    return bytes([2]) + number(size - 1)


def wrong(what, value=0):
    return bytes([3, what]) + number(value)


def commit(what=0):
    return bytes([4, what])


def raw(data):
    return bytes([5, len(data) - 1]) + data


CLOSE = bytes([6])
TURNS = bytes([7, 3])
SECOND = bytes([0xC0])
PRINTER = bytes([0xE0])
WHOLE, SMALL_PIECES = bytes([0]), bytes([77])

SMALL = 2  # 48 + 2 * 40 bytes behind the opening
LARGE = 250  # 48 + 250 * 40 bytes: three Datas
UPDATE = {
    "whole": WHOLE + opening(SMALL) + begin() + right(4096) + commit(),
    "whole-in-pieces": SMALL_PIECES + opening(LARGE) + begin() + right(4096) * 3 + commit(),
    "small-datas": SMALL_PIECES + opening(SMALL) + begin() + right(1) + right(50) * 3 + commit(),
    "header-only": WHOLE + opening(0) + begin() + right(48) + commit(),
    "not-of-this-probe": WHOLE + opening(SMALL + 1) + begin() + right(4096) + commit(),
    "size-zero": WHOLE + opening(SMALL) + begin(0),
    "size-over-the-slot": WHOLE + opening(SMALL) + begin(1),
    "another-size": WHOLE + opening(SMALL) + begin(2, 19) + right(20) + commit(),
    "begin-twice": WHOLE + opening(SMALL) + begin() + begin(),
    "out-of-order": WHOLE + opening(SMALL) + begin() + right(10) + wrong(0),
    "damaged": WHOLE + opening(SMALL) + begin() + right(10) + wrong(1, 7),
    "empty-data": WHOLE + opening(SMALL) + begin() + wrong(2),
    "past-the-end": WHOLE + opening(SMALL) + begin() + right(120) + wrong(3, 63),
    "header-too-long": SMALL_PIECES + opening(SMALL) + begin() + wrong(4),
    "commit-early": WHOLE + opening(SMALL) + begin() + right(10) + commit(),
    "commit-damaged": WHOLE + opening(SMALL) + begin() + right(4096) + commit(7),
    "data-first": WHOLE + opening(SMALL) + right(10),
    "cut-and-again": SMALL_PIECES + opening(LARGE) + begin() + right(4096) + TURNS + CLOSE
    + opening(SMALL) + begin() + right(4096) + commit(),
    "two-updaters": WHOLE + opening(SMALL) + begin() + right(10) + SECOND + right(4096) + commit(),
    "beside-a-printer": WHOLE + PRINTER + opening(SMALL) + PRINTER + begin() + right(10) + PRINTER,
    "raw-frame": WHOLE + opening(SMALL) + raw(bytes([5, 0, 0, 0, 0, 16, 0, 0, 0])) + CLOSE + opening(SMALL),
}


# ---- fuzz_probe_dap.cpp: the first byte the pieces, the second the route and how it begins, then steps
STREAM, FRAMED, STREAM_ON_WIRE, FRAMED_ON_WIRE = (
    bytes([how]) for how in range(4))
RAM, CSW_WORD, SELECT_AP, POWER, STICKY = 0x00, 0x22, 0x41, 0x60, 0x80  # valueOf()


def simple(which, data=b""):
    return bytes([0x00, which]) + data


def info(which):
    return simple(which << 4)


def transfer(*requests):
    out = bytes([0x30, len(requests)])
    for request in requests:
        out += bytes(request) if isinstance(request,
                                            tuple) else bytes([request])
    return out


def block(request, count, values=b""):
    return bytes([0x60, request, count]) + values


def atomic(step, *commands):
    return bytes([step, len(commands)]) + b"".join(commands)


# anyCommand(): its kind in front, without the step
def inner(kind, step):
    return bytes([kind]) + step[1:]


TAR, DRW_READ, CSW, SELECT, CTRL_READ = 0x05, 0x0F, 0x01, 0x08, 0x06
TO_RAM = transfer((SELECT, SELECT_AP), (CSW, CSW_WORD), (TAR, RAM))
QUEUE, EXECUTE = 0x80, 0x70
PAYLOAD, RAW, HEADER, WIRE, BUS_STUCK, BUS_FREE, AGAIN, BESIDE = 0x90, 0xA0, 0xB0, 0xC0, 0xD1, 0xD0, 0xE0, 0xE1
DAP = {
    "infos": WHOLE + FRAMED + b"".join(info(which) for which in range(16)),
    "infos-stream": SMALL_PIECES + STREAM + b"".join(info(which) for which in range(16)),
    "every-simple-command": WHOLE + FRAMED_ON_WIRE + b"".join(simple(w, bytes(6)) for w in range(14)),
    "every-simple-command-stream": SMALL_PIECES + STREAM_ON_WIRE + b"".join(simple(w, bytes(6)) for w in range(14)),
    "memory": WHOLE + FRAMED_ON_WIRE + TO_RAM + transfer(DRW_READ, DRW_READ, CTRL_READ, DRW_READ),
    "memory-stream": SMALL_PIECES + STREAM_ON_WIRE + TO_RAM + transfer(DRW_READ, DRW_READ, CTRL_READ, DRW_READ),
    "memory-written": WHOLE + FRAMED_ON_WIRE + TO_RAM + transfer((0x0D, 0xA5), (0x0D, 0xA6)),
    "blocks": WHOLE + FRAMED_ON_WIRE + TO_RAM + block(DRW_READ, 16) + block(DRW_READ, 255) + block(0x0D, 3, bytes([0xA1] * 3)),
    "block-of-none": WHOLE + FRAMED_ON_WIRE + block(DRW_READ, 0),
    "value-match": WHOLE + FRAMED_ON_WIRE + transfer((0x20, 0x60), (0x16, 0x60)) + transfer((0x16, 0xA3)),
    "not-connected": WHOLE + FRAMED + transfer(DRW_READ) + block(DRW_READ, 4) + simple(6, bytes(1)) + simple(11, bytes([8, 255])),
    "executed": WHOLE + FRAMED_ON_WIRE + atomic(EXECUTE, inner(2, simple(0)), inner(0, transfer(CTRL_READ)), inner(2, simple(3))),
    "queued": WHOLE + FRAMED_ON_WIRE + atomic(QUEUE, inner(2, info(1))) * 3 + info(2),
    "queued-over-the-count": SMALL_PIECES + FRAMED_ON_WIRE + atomic(QUEUE, inner(2, info(1))) * 7,
    # answers not taken yet leave room for one response of the queue and not for all of them
    "queue-behind-full-answers": WHOLE + FRAMED_ON_WIRE + TO_RAM + block(DRW_READ, 255) * 6 + block(DRW_READ, 225)
    + atomic(QUEUE, inner(2, info(1))) * 2 + info(2),
    "queue-behind-a-lying-header": WHOLE + FRAMED + atomic(QUEUE, inner(2, info(1))) * 2 + bytes([HEADER | 2]) + number(4),
    "header-of-a-response": WHOLE + FRAMED + info(1) + bytes([HEADER | 2]) + number(2),
    "header-too-long": WHOLE + FRAMED + bytes([HEADER | 1]) + number(1025),
    "counts-that-lie": WHOLE + FRAMED + bytes([PAYLOAD, 3, 0x05, 0, 255]) + bytes([PAYLOAD, 5, 0x06, 0, 255, 255, 2])
    + bytes([PAYLOAD, 2, 0x7F, 200]) + bytes([PAYLOAD, 0]),
    # whole commands, and more to answer than a packet holds: 256 words read; 130 sequences of 64 bits captured
    "responses-too-long": WHOLE + FRAMED_ON_WIRE + bytes([PAYLOAD, 5, 0x06, 0, 0, 1, DRW_READ]) + info(1)
    + bytes([PAYLOAD, 132, 0x1D, 130]) + bytes([0x80]) * 130 + info(1),
    "unknown-in-a-stream": SMALL_PIECES + STREAM + bytes([RAW | 3, 0x55, 0x00, 0xF0, 0x00]) + info(1),
    "raw-in-frames": WHOLE + FRAMED + bytes([RAW | 7]) + b"DAP\0\x02\0\x01\0",
    "stuck-bus": WHOLE + FRAMED_ON_WIRE + TO_RAM + bytes([BUS_STUCK]) + transfer(DRW_READ) + bytes([BUS_FREE]) + transfer(DRW_READ),
    "reset-line": WHOLE + FRAMED_ON_WIRE + simple(0x09) + simple(0x19) + bytes([WIRE]) + transfer(CTRL_READ),
    "again": SMALL_PIECES + FRAMED_ON_WIRE + TO_RAM + bytes([AGAIN, WIRE]) + TO_RAM + bytes([BESIDE]) + transfer(DRW_READ),
}

# ---- fuzz_probe_target.cpp: step() - the low four bits what, the high four its argument; byte 0 is a step as well


def log(first, count):
    return bytes([0x00, first]) + number(count - 1)


def block_word(word, value):
    return bytes([0x01, word]) + value


def anything(value):  # valueOf(): any 32 bits
    return bytes([0xC0]) + number(value & 0xFFFF) + number(value >> 16)


def low(what, argument=0):
    return bytes([what | argument << 4])


def after(microseconds):
    return bytes([0x0C, microseconds])


HALT, LOCKUP, SLEEP, RESET, FAULTS, STUCK, TAKE, GO_AWAY, COME = (
    low(5, 1), low(6, 1), low(7, 1), low(8), low(10, 1), low(11, 1), low(13), low(14, 1), low(14))
RUN, REBOOT, RESET_BOOT, NO_FAULTS, FREE = low(
    5), low(9), low(8, 1), low(10), low(11)
# words of the control block: 4 and 5 the counts, from 6 on six a descriptor: name, buffer, size, write, read, flags
TARGET = {
    "logs": log(0, 100) + after(200) + log(100, 4000) + after(200) + TAKE,
    "crash-halted": log(0, 500) + HALT + after(200) + TAKE + RESET + RUN + REBOOT + log(1, 50),
    "lockup-then-reset": log(0, 500) + LOCKUP + after(200) + low(6) + RESET_BOOT + log(1, 50) + TAKE,
    "asleep": log(0, 500) + SLEEP + after(200) + TAKE,
    "offsets-anything": log(0, 9) + b"".join(block_word(w, anything(0xDEAD_BEE0 + w)) + after(99) for w in range(6, 12)),
    "size-zero": log(0, 9) + block_word(8, bytes([0])) + after(99) + TAKE,
    "write-offset-at-the-size": log(0, 9) + block_word(9, bytes([0x20 | 16])) + after(99) + TAKE,
    "counts-huge": block_word(4, anything(0xFFFF_FFFF)) + block_word(5, anything(0xFFFF_FFFF)) + after(99) + COME,
    "buffer-behind-the-ram": block_word(7, bytes([0x60 | 20])) + log(0, 200) + after(99) + TAKE,
    "id-gone": block_word(0, bytes([0])) + after(99) + log(0, 9) + after(99) + REBOOT + after(99),
    "epoch-odd": low(2) + bytes([1]) + after(99) + RESET + after(99) + REBOOT + log(0, 9),
    "bus-faults": log(0, 900) + FAULTS + after(99) + NO_FAULTS + after(99) + TAKE,
    "bus-stuck": log(0, 900) + STUCK + after(99) + FREE + after(99) + TAKE,
    "client-goes-and-comes": log(0, 900) + GO_AWAY + after(99) + REBOOT + COME + log(9, 9) + after(99) + TAKE,
    "asks": b"".join(log(n, 60) + low(15, n) + after(99) for n in range(16)) + TAKE,
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true",
                        help="compare, write nothing")
    check = parser.parse_args().check
    wanted = {HERE / "seeds" / fuzzer / name: data
              for fuzzer, seeds in {"update": UPDATE, "dap": DAP, "target": TARGET}.items() for name, data in seeds.items()}
    there = {path for path in (HERE / "seeds").glob("*/*") if path.is_file()}
    wrong_ones = sorted(there - wanted.keys()) + sorted(
        path for path, data in wanted.items() if path not in there or path.read_bytes() != data)
    if check:
        for path in wrong_ones:
            print(f"not what make_seeds.py writes: {path.relative_to(HERE)}")
        return 1 if wrong_ones else 0
    for path in wrong_ones:
        if path not in wanted:
            path.unlink()
            continue
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(wanted[path])
    print(f"{len(wanted)} seeds, {len(wrong_ones)} written or removed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
