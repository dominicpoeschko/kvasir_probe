# Debuggers through the probe's CMSIS-DAP v2 (bench, Pico 2 W target)

Tools: OpenOCD master (scratchpad build, `cmsis-dap backend usb_bulk|tcp`), probe-rs 0.32.0, pyOCD 0.46.1 (scratchpad
venv). Stock `target/rp2350.cfg`, chip `RP235x`, target `rp2350`.

## 2026-12-04, first board run (sanitize image with CMSIS-DAP)

- **lsusb:** product "Kvasir probe CMSIS-DAP", interface 2 with its own string, OUT 0x03 before IN 0x83. probe-rs lists
  the probe as `2e8a:0009-2:<serial>` and skips interfaces 0/1 ("no string").
- **OpenOCD over USB at 10 MHz:** init, both cores examined, halt, `reg pc`, mdw/mww, mdb/mdh at odd addresses
  (packed transfers work on the real AP), resume. **`program <elf> verify reset exit` at 25 MHz:** "Verified OK".
- **OpenOCD over TCP:** needs `cmsis-dap tcp port 4441` given explicitly. Without it, master d8e9ca8 passes the text
  `CMSIS_DAP_TCP_PORT` to getaddrinfo ("Servname not supported"): an OpenOCD bug (STRINGIFY of a macro).
- **Connect under reset (`reset_config srst_only connect_assert_srst`) cannot work on an RP2350:** RUN low resets
  the whole chip, the debug port too ("cannot read IDR"). As a RUN pulse it is useful: it frees a hung target.
- **probe-rs `read` works; `reset` hangs the target** (more under 2026-12-26)**:** its RP235x reset writes DHCSR, the boot ROM's watchdog
  scratch magic (0x400d801c..28 = b007c0d3, fffffffe, 2, b007c0d3), then sends SYSRESETREQ twice, each with a DHCSR
  read in the same DAP_Transfer, microseconds after AIRCR. The DHCSR read after the second one gets WAIT forever, even
  after ABORT.DAPABORT (our attach: "the target kept the access waiting"), and DP SELECT writes get WAIT too. Only a
  RUN pulse frees it. The same writes from OpenOCD, milliseconds apart, pass 3/3, with the core running or halted.
  This matches the known RP2350 case of core 0's bus stalled by a broken QSPI/XIP access (OpenOCD list, link below).
  So it is probably the target plus probe-rs's timing, not our DAP, but it is unproven without a reference probe.
  https://www.mail-archive.com/openocd-devel@lists.sourceforge.net/msg17636.html
- **pyOCD** failed at its first command: DAP_Info's firmware string filled the response to exactly 64 bytes, pyOCD
  0.46 reads 512 bytes until it has asked MAX_PACKET_SIZE, and only a short packet ends that read (no ZLP behind a
  full one). **Fixed 2026-12-04, host-tested only:** Info strings cut so the response stays <= 63 bytes (dap_test
  "info"); not yet tried with pyOCD on the board.
- The USB DAP channel opened by the first OpenOCD session stayed open for every later session ("CMSIS-DAP open=true
  (1 came, 0 ended)"): the DAP processor's state carries across host sessions until a bus reset.
- **What the 2026-12-04 review fixes changed for a host (host-tested, no board):** DAP_SWJ_Pins drives nRESET without
  a DAP_Connect, as the reference firmware does, and a disconnect/close lets go of a held line; a FAULT the debugger
  has not cleared yet is cleared (ABORT) before a printer's turn, its CTRL/STAT reads still show the sticky flags
  until its own ABORT; S_RESET_ST is kept per core for the debugger; a USB debugger re-enumerating onto a lower slot
  is no longer refused (the Bridge tells endings first); a route is taken only from a transport, never from a
  control-port client's bytes; a second TCP debugger is ended at once instead of waiting in the accept queue.

## 2026-12-04, after the review fixes (same sanitize image + fixes, installed over USB)

- **pyOCD 0.46.1 works:** `commander` read32/halt/reg/write32/go/status, `flash <elf>` (12.5 kB/s compare at
  10 MHz, 90 identical pages). The DAP_Info cut to <= 63 bytes was the fix. pyOCD's read32 length is in bytes.
- **probe-rs 0.32.0:** `read`, `download --verify` (5.1 s) work. `download` leaves the core parked at PC 0xeffffffe:
  its RP235x reset writes 0xfffffffe as the boot ROM's watchdog-scratch entry on purpose; a RUN pulse runs the image.
- **`probe-rs reset` still hangs the target** (WAIT forever, 3 of 3), unchanged by the fixes. Recover: a RUN pulse,
  e.g. OpenOCD `reset_config srst_only srst_nogate connect_assert_srst` + `init` at 1 MHz (its init fails, the pulse
  frees the target), then any tool works again. Once after such a hang probe-rs got ACK 7 on every DPIDR read
  (it wakes with JTAG-to-SWD only, no dormant wake); our attach or OpenOCD's init brought the port back.
- **A printer on `--backend probe` keeps a stalled target stalled** (2026-12-04): the target left in the WAIT state
  (CPUID and the DP read, SRAM/flash/APB refused: "flash is not mapped", "the target refused the access") was not
  freed by a RUN pulse while my printer re-attached every second, and that printer's `reset --line` / `flash` refuse
  with "no target connected". Worked: stop the printer, OpenOCD's RUN pulse (above), then `openocd -f
  interface/cmsis-dap.cfg -c "adapter speed 10000" -f target/rp2350.cfg -c "program <hex> verify reset exit"`, then
  start the printer again. A printer for a test_examples target through the probe: the target's `.printer_args`
  without `--probe X`, plus `--backend probe --host 10.42.0.137 --build_command true --log_dir
  <tree>/rtt_log/<target> --disable_ui` (kvasir_bench's `printer start` takes no extra arguments); 116 logged
  `ok=37` that way.
- **`kvasir_bench flash` through a `--backend probe` printer still stalls the target** (2026-12-04 afternoon, 116 after
  a printer restart): "writing a sector of the flash: the target kept the access waiting", then no log. The recovery
  above (stop that printer, RUN pulse at 1 MHz, OpenOCD `program ... verify reset exit` at 10 MHz, printer again,
  then `wait-for --from-start`) worked first time. **Fixed the same evening** (WAIT patience, Secure CSW, the probe
  frees a stuck target itself; section below): no recovery by hand needed any more.

## 2026-12-04 evening, the stall fixed (plans/kvasir_probe/STALL.md)

- **The "stalled target" behind a RUN pulse was the cores' Mem-APs left Non-secure:** right after `reset --line` a raw
  `dap apreg 0x2000 0xd00` (OpenOCD through the probe, a dap-only config: `swd newdap rp2350 cpu -expected-id
  0x4c013477; dap create rp2350.dap -chain-position rp2350.cpu -adiv6`, `init`) read 0x43800052 - HNONSEC 1. SRAM,
  flash and APB then FAULT, CPUID answers, and the probe kept writing that bit back. That is why an OpenOCD session
  "freed" it. The probe now matches HNONSEC to the authentication (Rp2350::matchSecurity - `preferSecure` until
  2026-12-05: cleared where SDeviceEn is 1, set where only DeviceEn is, DS 3.5.9.1 Note; at every bring-up and behind
  each new access fault).
- **`probe-rs reset` still breaks the port** (every attach "the target broke the debug protocol"), but the probe now
  frees it by itself once probe-rs has gone: the RUN line (boot report `reset cause: runLow`), log and DONE back
  within a second. While a CMSIS-DAP host holds the probe it does not touch the target (since 2026-12-23 only while that
  host sends commands: last section).
- The recovery recipe above (stop the printer, OpenOCD RUN pulse, program) is no longer needed for either case.

## 2026-12-05, CDBGRSTREQ by hand

- OpenOCD master (scratchpad build, `cmsis-dap backend usb_bulk`, 10 MHz) with a DAP-only config (no target: `swd
  newdap rp2350 cpu -expected-id 0x4c013477; dap create rp2350.dap -chain-position rp2350.cpu -adiv6`, `init`) reads
  and writes DP registers raw: `rp2350.dap dpreg 4` = CTRL/STAT. The RP2350 acknowledges the debug reset:
  0xf0000040 -> write 0x54000000 -> 0xdc000040 (CDBGRSTACK) -> write 0x50000000 -> 0xd0000040 -> 0xf0000040; the
  target rebooted and the 116 printer's log came back by itself.

## 2026-12-05, the printer names the freeing

- The same `probe-rs reset` now ends in the printer's "⚠ the probe freed the target's stuck bus by its reset line
  (the debug reset did not: the chip reset) N s ago" and a boot-count row naming the probe's reset, with or without the
  printer's stream (`--rtt_via_printer`): plans/kvasir_probe/stall/evidence/freed_message.sh, STALL.md. probe-rs
  0.32.0's reset still ends in the RUN line (the debug reset does not free a port out of step).
- **2026-12-06, DHCSR and the guest** (host-tested; no debugger run on the board yet): while a guest is connected the
  probe writes no DHCSR of its own (its sets behind resets wait); a guest that took at least one turn leaves the bit
  to the probe: set again where a printer still uses the target, cleared 0.5 s later where nobody does (a core it left
  halted keeps it and its halt). One that only did DAP_Connect / pins / DAP_Disconnect leaves the port dormant.

## 2026-12-23, a debugger that went quiet (host-tested)

- A killed OpenOCD on USB leaves its session open. After 10 s without a command the probe frees a stuck target, and
  makes a flashing's owed reset if core 0 still stands in the flash writer's stub; a debugger at a breakpoint keeps
  its processor state, however long (kvasir-printer probe-recovery.md). For the network's health a debugger counts as
  served for 1 h after its last bytes.

## 2026-12-26, a debugger beside a running printer (chain 2, sanitize image)

- **`probe-rs reset` leaves an RP2350 dead by itself, also when it says success and nobody else is on the probe** (6 of
  6: its own next `read` gets WAIT). Shown by hand too (OpenOCD, debug port alone): rescue, scratch to BOOTSEL,
  SYSRESETREQ, 10..200 ms, SYSRESETREQ - core 0's port stalls about 1 ms later, however long the wait. Not ours; only
  the RUN pulse helps, which the probe makes for a printer. Not compared on another make of probe. Judge probe-rs by
  `download --verify` and `read`, OpenOCD by `program ... verify reset`.
- **`probe-rs download` failed beside a printer, always (0 of 15), two causes, both in the probe, both repaired:**
  1. it sets RP-AP CTRL.RESCUE_RESTART with one command and clears it with a later one; the RTT pump's pass between them
     met a chip in reset and took the port from it. Now nothing but the debugger uses the wire until 10 ms behind the
     clearing (`Service::guestKeepsChip`); a debugger that goes silent with the bit set: the probe clears it.
  2. the printer attached again and read the flash (its firmware check) while the flash routine had it out of XIP: such
     a read never ends. Now a debugger that WRITES (memory, DCRDR, AIRCR, the rescue bit; `GuestWire::works`) has the
     target alone until 3 s behind its last write, and at once when it disconnects: the others are refused `busy`, as
     beside another client's flashing, and the printer waits ("the probe keeps the target for another of its clients").
     Watching, halting and stepping do not count. The log is read on.
- With both: probe-rs download 11 of 11 beside a printer, OpenOCD `program verify reset` 10 of 10, halt/read/resume 4 of 4.
- `probe-rs download` ends with the core in lockup (it makes no reset); the printer resets it about 1.5 s later. A
  program started in that moment meets the reset and fails ("WAIT", "Unexpected answer to command"): wait 3 s.
- **Rounds in a test must be independent:** the first version of the run went on over a chip that hung since the round
  before, and gave 9 of 25 for an image that passes. Reset by the line, look that the image runs, then the next.
- OpenOCD: between `halt` and `resume` in one `-c` script a `sleep 200` (its poll), else "cm1 not halted". Several commands
  in one `-c "a; b"` print only the last one's value: one `-c` each.
