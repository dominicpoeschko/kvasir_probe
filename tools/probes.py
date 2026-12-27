"""What the tools here share: how a probe is named, and asking one what it runs."""
import argparse
import json
import pathlib
import subprocess
import typing


class Where(typing.NamedTuple):
    """One probe as the command line names it, and as the two programs that reach one take it."""
    text: str
    update: list[str]   # probe_update's options
    tool: list[str]     # uc_log_probe_tool's


FORMS = "usb, usb:<serial> or host:<address>[:<port>]"


def where(text: str) -> Where:
    """`text` as a Where: argparse's type of an argument that names a probe."""
    kind, _, name = text.partition(":")
    if text == "usb":
        return Where(text, ["--usb", "any"], ["--usb_probe", "any"])
    if kind == "usb" and name:
        name = name.upper()     # as a probe says it
        return Where(f"usb:{name}", ["--usb", name], ["--usb_probe", name])
    if kind == "host" and name:
        return Where(text, ["--host", name], ["--host", name])
    raise argparse.ArgumentTypeError(f"{text!r} names no probe: {FORMS}")


class Answer(typing.NamedTuple):
    """What a probe says of itself; without a serial number: why it did not."""
    serial: str = ""
    build: str = ""
    schema: str = ""
    error: str = ""


def last_line(done: subprocess.CompletedProcess) -> str:
    """What a program that failed said last, its errors before its output."""
    said = (done.stderr or done.stdout).strip().splitlines()
    return said[-1] if said else f"{pathlib.Path(done.args[0]).name} ended with {done.returncode}"


def ask(probe_tool: str, probe: Where) -> Answer:
    """The probe's own word (`uc_log_probe_tool status`): one that speaks another schema of the wire than the tool does
    not answer it."""
    done = subprocess.run(
        [probe_tool, "status", "--json", *probe.tool], capture_output=True, text=True)
    if done.returncode != 0:
        return Answer(error=last_line(done))
    status = json.loads(done.stdout)
    return Answer(status["serial"], status["build"], status["schema"])


def runs(answer: Answer, image: bytes) -> bool:
    """Whether the build a probe says it runs is the one in `image`: a build carries its stamp as the probe tells it."""
    return bool(answer.build) and answer.build.encode() in image
