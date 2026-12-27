# Fuzzers of what the probe takes outside its sessions

A probe's control port takes three kinds of bytes: the sessions of its own protocol (fuzzed in uc_log, `probe_session`),
and in front of them, with no schema and no session checked, an update of its own firmware and a CMSIS-DAP debugger.
A third thing nobody checks before is what a target shows that crashes or is disturbed while its log is read. Three
libFuzzer harnesses (ASan + UBSan; built where the compiler links libFuzzer) drive the real `Probe`, or its `Service`,
on the simulated platform:

| fuzzer | input after byte 0 (the pieces' sizes; 0: whole) | holds |
|---|---|---|
| `fuzz_probe_update` | steps of an updating client: Begin, Data, Commit - right ones, and wrong ones of each kind -, raw bytes, its connection ended anywhere, a second updater, a printer beside it | one reply a message, `ok` for a right one, the fitting refusal and the connection's end for a wrong one; the running image never touched; a slot marked to start only behind a Commit answered `ok`, holding what was sent, and empty behind an update that ended without one; the next update taken |
| `fuzz_probe_dap` | the route (USB's stream, OpenOCD's framed packets), then steps of a host: every command with fields of the input's, queues, lying counts and headers, raw bytes, a stuck bus, a printer beside it | a packet answered once, in order, by its command's response - `0xFF` where it holds no whole command or one whose response is longer than a packet, and nowhere else -, within a packet's size and time; the connection ended by a header that is none and by nothing else; `Cmsis::measure()` independent of the bytes behind a command; a debugger and a printer served afterwards |
| `fuzz_probe_target` | (no byte 0) steps of a target: it logs, overwrites its RTT block, its epoch or anything in its RAM, halts, locks up, sleeps, resets, boots; its bus faults or is stuck; clients ask, go and come back | the pump comes to rest; every block of the stream reads back; once the target runs again a new client gets what is logged then, once and right |

An input is a small program, not a recording of bytes: a CRC or a length the fuzzer would have to guess is put
together by the harness, so the mutations reach what lies behind it. What the steps are is in each file's `step`
functions.

- `seeds/<name>/`: checked in, written by `make_seeds.py` from the steps they stand for. A step changed: run it again
  (ctest `fuzz_seeds` compares).
- `regressions/<name>/`: one input per fault found, named for what broke. Made when there is a first one.

ctest runs each on 20 000 inputs with a fixed seed, never for a time, into a corpus emptied first: the same inputs on
every machine. For a longer run:

```sh
b=<build>; mkdir -p $b/corpus
$b/fuzz_probe_dap -max_total_time=600 -timeout=30 $b/corpus tests/fuzz/seeds/dap
```

A finding lands in `./crash-<hash>`: `fuzz_probe_dap crash-<hash>` runs it again.
