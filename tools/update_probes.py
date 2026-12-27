#!/usr/bin/env python3
"""One image into every probe named, one after the other over their own update protocol (probe_update), and at the end
one look at all of them: each has to answer, with the image's build, in this checkout's schema of the wire.

    update_probes.py --image IMAGE.bin --probe-update P --probe-tool T WHERE [WHERE ...]

WHERE: usb, usb:<serial> or host:<address>[:<port>]. `just update` is this with the image it builds.

A probe that does not take the image (busy, not reached) runs what it ran, and the next one is tried. An image that did
not come up - the probe fell back to the one before, or did not answer again - would not come up on the others either:
they are left alone.

Exit codes: 0 every probe took the image and answers with its build; 1 not; 2 the command line.
"""
import argparse
import pathlib
import subprocess
import sys

import probes

# probe_update's exit codes (host/probe_update.cpp)
UPDATED, NOT_TAKEN = 0, 3
RESULTS = {
    UPDATED: "updated",
    1: "not updated: the image cannot be read",
    2: "not updated: probe_update did not take its command line",
    NOT_TAKEN: "not updated: it runs what it ran",
    4: "fell back: it runs the image before",
    5: "did not answer again after the update",
}


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--image", type=pathlib.Path, required=True)
    parser.add_argument("--probe-update", required=True)
    parser.add_argument("--probe-tool", required=True)
    parser.add_argument("where", nargs="+", type=probes.where,
                        metavar="WHERE", help=probes.FORMS)
    args = parser.parse_args()
    if not args.image.is_file():
        parser.error(f"no image {args.image}")
    image = args.image.read_bytes()

    results = []
    for number, probe in enumerate(args.where, 1):
        print(
            f"==> {number} of {len(args.where)}: {args.image} into {probe.text}", flush=True)
        code = subprocess.run(
            [args.probe_update, *probe.update, str(args.image)]).returncode
        results.append(RESULTS.get(code, f"probe_update ended with {code}"))
        if code not in (UPDATED, NOT_TAKEN):
            break
    results += ["left alone"] * (len(args.where) - len(results))

    print("==> what they run now", flush=True)
    good, schemas = 0, set()
    for probe, result in zip(args.where, results):
        answer = probes.ask(args.probe_tool, probe)
        if not answer.serial:
            found = f"no answer: {answer.error}"
        elif not probes.runs(answer, image):
            found = f"runs ANOTHER build: {answer.build}"
        else:
            found = "runs the image"
            good += result == RESULTS[UPDATED]
            schemas.add(answer.schema)
        print(f"    {probe.text}: {result}; {found}", flush=True)
    if good == len(args.where):
        print(
            f"OK: {good} probe{'' if good == 1 else 's'}, all with this image and the schema {', '.join(schemas)}")
        return 0
    print(
        f"NOT DONE: {good} of {len(args.where)} probes updated to this image")
    return 1


if __name__ == "__main__":
    sys.exit(main())
