# kvasir_probe: the bench notebook

Debuggers (OpenOCD, probe-rs, pyOCD) on the board: [notes/debuggers.md](notes/debuggers.md). Installs and updates
since 2026-12-04: [notes/updates.md](notes/updates.md).

The probe firmware's board, its flash layout and how it was tested on hardware. The design: plans/kvasir_probe/PLAN.md;
the printer side (wire, client, ProbeTransport): kvasir-printer probe-*.md (index: its SKILL.md).

## The boards (four probes since 2026-12-22; before, only the first)

- **One image for all four**; which probe has which target and J-Link: the root CLAUDE.md, "Boards and probes". Pins on every
  one: GP0 -> target SWCLK, GP1 -> target SWDIO, GP2 -> target RUN.
- **`DB80AB55` = the WIZnet board** (Pico 2 + W5500), on the host's `enp6s0f1` (host 10.42.0.1, DHCP gives it
  10.42.0.137 since 2026-12-26, .15 before). Not on the host's USB on 2026-12-24: use its address. **Since 2026-12-29
  `kvasir-probe-niklas` on the home LAN, 192.168.1.231 (DHCP), network only, its own SWD on the EDU.**
  `EA152DAC` has a W5500 (home LAN, 192.168.1.229 since 2026-12-26; `uc_log_probe_tool list` finds it) and USB; `7995C835` and `0639F51D`: USB only.
- "The probe" and 10.42.0.15 (its address until 2026-12-26) in the entries below are DB80AB55 with a Pico 2 W behind it.
- Ports: control 15373, stream 15374, CMSIS-DAP 4441, page 80, the search = slook, UDP 7331 (group 239.255.13.37; until 2026-12-27 a protocol of its own on 15375).
- **DB80AB55's flash is 2 MiB** (`picotool info -d` in BOOTSEL, 2026-12-03; OTP FLASH_DEVINFO unprogrammed, so the ROM's
  default 16 MiB CS0 size, DS 13.10): a write at >= 2 MiB wraps onto offset - 2 MiB. The first A/B layout (B at
  0x1FF000..) overwrote the partition table and A and left the board in BOOTSEL. BoardProduct.hpp's layout: table
  sector 0..1, A 2..255, B 256..508, settings 510; static_asserts pin it to 2 MiB.

## Installing the A/B layout through the J-Link (2026-12-03)

- Since 2026-12-23 `just flash` and `just install <where>` write this layout (notes/updates.md, last section); the
  CMake target flash_<variant> writes the plain image at offset 0: no partition table, and `Update` then refuses ("no
  partition table"). Install = one hex: `partition_table.bin`, 0xFF up to 0x2000, the image at 0x2000, **and B's first
  sector 0xFF** - else an older image in B with a higher version or a bought TBYB wins the boot, and the probe keeps
  running it ("flashed", the probe still says slot 1 and the old build).
- **The printer keeps its default `--flash_uncached_offset 0x04000000` under partitions** (corrected 2026-12-03
  evening). 0x14000000 is uncached, no-alloc AND translated (DS 2.2.2 Table 10); only 0x1C000000 is untranslated. An
  earlier entry here said to set the offset to 0: that moved the printer's flash reads onto the CACHED 0x10000000 and
  caused the lockup below. With the default the firmware check matches a partitioned image (`firmware match`).
  "flashed, but the log did not come back" after install_ab.py's flash is the composed hex (table + image) differing
  from the image hex, nothing more.
- picotool load in BOOTSEL failed at 45 % while the J-Link printer was attached (it stops the BOOTSEL session), and
  then said "unknown error" until a J-Link flash: stop the printer before any picotool step.

- Script until then: `plans/kvasir_probe/install_ab.py` (2026-12-12, notes/updates.md).
- **install_ab.py `--install` after a W5500 image: its tail is a wall of "the target does NOT run .../composed.hex
  ... a difference at 0x1006a000"** (2026-12-22): its own printer's firmware check, repeated every 2 s until it
  stops; the install had worked - `kvasir_bench.py status` showed the probe at 10.42.0.15 with the expected build and
  `probe_config --usb any --attach` DPIDR 0x4c013477. Judge the restore by those two, not by that line.
- **A wiznet W5500 image flashed over the probe after a `probe_update` round trip does not boot** (2026-12-19, wave E):
  `probe_update` writes the other slot, so slot B (0x100000) held a probe image; `devcheck.sh
  release_log` on the EDU said FLASH OK, but the probe kept answering at 10.42.0.15 and the printer read "a difference at
  0x10022128" (B, mapped by ATRANS). Flash the image AND B's first sector 0xFF in one composed hex:
  `~/.cache/kvasir_net_soak/20261219_waveE/w5500/flash_over_probe.py <wiznet build> <target>` (install_ab.py's way);
  devcheck's identity step then passes - but only for the image flash_over_probe put there: a NEXT image flashed by
  devcheck said FLASH OK and the board kept the one before (2026-12-19, wave E2, twice); flash every W5500 image
  with flash_over_probe.py. The restore is install_ab.py as always (it erases B again). **No W5500 image goes on this board any more** (dominic, 2026-12-26: the 2026-12-22 permission for flash_over_probe.py is over; root CLAUDE.md): a new W5500 run there needs his word first.

## Self-update tested on the board (2026-12-03, sanitize and release_log)

`probe_update --host 10.42.0.137 <build>/sanitize_flash.bin`: A->B, B->A, a cut update (killed at 50 %) then a full
one, a foreign image (refused at the Commit, exit 3), no client after the Commit (trial, then the planned fall back
60 s later: slot as before), a reset after a bought update (slot kept). All passed after three fixes:
- **The Commit outran the 10 s watchdog in sanitize**: read back 0.8 s, check 0.5, hash 8.2, seal 0.1, walk again.
  Found by halting in the hang (PC in `Picobin::Sha256::put`) and timing each step (`update: <step> in N ms`, debug
  lines in FlashSlot). Fixed by the block-wise Sha256 (hash 1.6 s) and FlashSlot's `Feed` (Health::service) between
  steps.
- **The Commit's answer was lost in the restart** (the client waited 30 s, then looked): Platform::restart() now
  waits (500 ms at most) until both Bridges have carried out every byte, TCP's unacknowledged ones included
  (`Bridge::carriedOut`). That alone still lost 4 of 16 replies: core 1 emptied the pipe (`sent`) before it published
  what TCP/USB still held (`holding`), and core 0 saw neither (review, 2026-12-03). `Bridge::sent(i, n, stillHeld)`
  stores the held count first; 10 of 10 updates without a printer kept their reply after it (4 of 8 lost before).
- Data phase ~6 s for 318 KB over TCP. **Over USB** (`probe_update --usb any IMAGE`, 2026-12-03): A->B, B->A,
  release_log and back, a cut at 50 % then a full one - 12-13 s per update in all, faster than TCP's ~18 s. On USB
  one program holds the interface: probe_update closes its update session before it opens the Status one.
- After a restart USB was back in ~0.6 s, TCP only 3-7 s later: every boot pulsed the W5500's RSTn, which resets its
  PHY, the host's igb saw the link go and missed the first DHCP DISCOVER. **Fixed 2026-12-03 evening**: after a planned
  restart (BootGuard verdict `planned`) core1Main calls `W5500Raw::startWarm()` - VERSIONR 0x04 and PHYCFGR.LNK -> no
  reset, socket 0 closed and reopened. The W5500 keeps its link through the RP2350's watchdog reboot (RSTn not
  disturbed, measured: PHYCFGR 0xBF at 10 ms). 5 of 5 restarts: no `Link is Down` in `journalctl -k`, TCP back 2.1 s
  after the request, DHCP bound 1.1 s after boot. A J-Link reset (verdict `neutral`) still goes cold.
- **The "old slot after a cut Commit" was the harness, not the probe** (2026-12-03, from the RTT log): cut.py killed
  probe_update on "(100 %)", before it had computed the CRC and sent the Commit; the probe dropped the uncommitted
  update (Updater::close), never restarted, and the Commit lines read were the previous update's (`--last 60`).
  probe_update now computes the CRC first and prints `commit sent` once the Commit is on the wire: 10 of 10 cuts on
  that line came up in the new slot (slots alternating). Cut on `commit sent`, never on the percentage.

- **Damaged settings on the board** (2026-12-03 afternoon, the hardware agent): the store's sectors 510/511 (flash
  0x1FE000/0x1FF000, KCEL 256-byte cells) read through the printer (`req_read` at 0x1C1FE000: uncached, untranslated),
  a byte flipped, written back through a temporary J-Link printer as install_ab.py does (scratchpad
  proof/hw/write_settings.py, readsec.py). Newest cell damaged -> the cell before it; every cell -> the defaults; a
  rename then stores again. Lines that tell an update's story since the evening: `update: N bytes into slot S`,
  `restart: ...` (update / asked / fall back), `boot: slot S (partition), a <type> boot, on trial or not`,
  `update: slot S bought` (Platform.hpp, BOOT_INFO).

## slook and the name (2026-12-03)

- **Since 2026-12-27 slook is the search** (before, a second protocol on 15375 beside slook's `<name>.control` and
  `<name>.page`): one service `kvasir-probe.<name>` on 15373 with uc_log's `ProbeInfo` (Discovery.hpp) as its info.
  `uc_log_probe_tool list` shows it, `wiznet_playground/build/slook_query find "kvasir-probe.#" 4 10.42.0.1` as well. A
  probe with firmware from before is found by neither: reach it by `--host` or USB and update it. The name (default
  `kvasir-probe-<serial hex lower>`) is the stored setting: `build/clang/probe_config --probe <name> --name NEW`
  stores it, restarts the probe and checks it came back with it; slook, the search, the page and mDNS all follow.
- `slook::KvasirNetServer`'s MaxCallbacks must be >= 1 (StaticVector of capacity 0 fails); the UDP pool is split to
  fit it (ApplicationConfig.hpp: 2 bulk sockets, 8 service), RAM 95.6 %.
- A name longer than the wire's 32 characters dropped the connection (malformed message, not a refusal):
  probe_config checks the length and exits 2.

## The lockup after a USB rename: the printer's cached reads (found and fixed 2026-12-03)

Symptom: a restart (rename, update) locked up - PC 0xEFFFFFFE, SP ~0xFFFFDxxx, CFSR IACCVIOL|IBUSERR|STKERR, HFSR
FORCED - and every core reset by the printer's ladder locked up again; the watchdog fired once and was then spent
(CTRL ENABLE, TIME 0), so without a printer the board stayed dead too. Cause (hardware agent's run): the printer, not
matching the build, re-read flash every 2 s, and with `--flash_uncached_offset 0` through the CACHED 0x10000000. A read
in the boot ROM's identity-mapped window left the partition table's first words in the XIP cache; once ATRANS mapped
A or B, the ROM took them as SP 0xffffded3 / PC 0x02000c0a. Reproduced 2 of 2 with the mismatched printer and offset
0; 0 of 5 matching, 0 of 3 with no printer; **0 of 6 with a mismatched printer on the default offset** (the same
cycle: update over USB, rename, slook query, rename again). During such a lockup 0x14000000 reads the translated
image, not the table: do not take it for an overwritten table. Lesson: never point a printer's reads at the cached
XIP window of a running RP2350.
- **The target's wire works since dominic fixed the wiring** (2026-12-03 evening; GP0 SWCLK, GP1 SWDIO, GP2 RUN).
  Before that, `probe_config --attach` said "nothing answers on the target's debug port" at every speed. Now
  `probe_config --host 10.42.0.137 --attach` gives DPIDR 0x4c013477 and CPUID 0x411fd210 at 50 MHz, 20 of 20 times.
  The slowest SWCLK is 1563 kHz (HWConfig `maxDivider = 32`, 150 MHz / 3 / 32), so `--speed-khz 1000` gets
  1563 kHz. probe_config now says when the clock it got is above the cap.
- probe_config's `back()` can connect to the old boot during restart's 500 ms flush wait: that session gets nothing
  (its pipes die with the restart) and the retry reaches the new boot - a "back" 1 s after the Reboot is real on USB.
- **One USB session lost its first packet: `USB: EP_RX_ERROR: ep1_seq`** (2026-12-03 evening): the session right after
  a probe_update (its Status session closed 3 s before) got `data_seq_error|endpoint_error`, probe_config's 2 s wait
  ran out ("did not answer"), the next try worked. 1 in ~24 sessions, not again in 20 reads in a row nor in 3
  update-then-config runs. **Fixed the same evening:** the open's restart of OUT (a cancel, then a re-arm once the
  controller let go, plus a toggle reset) could re-arm after the client's first write. UsbDevice.hpp's open now calls
  `newSession()`, which keeps OUT armed with its toggle (kvasir-libs/drivers.md, USB). How it was reproduced: a
  temporary 2 ms busy loop in `BulkOutEndpoint::finishCancel()` made 199 of 200 `probe_config --usb any` runs fail.
  With the fix and the same delay (OUT and IN), 0 of 200 failed. The final sanitize build: 0 of 300 sessions failed,
  5 of 5 update-then-config runs passed, no `ep*_seq` line since its boot, and `ub` found 0. Grep the probe's log for
  `ep1_seq` when a USB call times out.
- probe_update: a Commit whose write fails is looked at as unanswered (USB may have delivered it, the status lost), no
  longer "refused". probe_config refuses `--port` without `--host`. An address with colons is taken whole only if it
  is IPv6 (`inet_pton`, zone allowed): `192.0.2.7:4100:` exits 2.

- **CMSIS-DAP traps found before writing a line** (2026-12-03, OpenOCD master d8e9ca8 + CMSIS-DAP 2.1.2 read;
  spec in ~/datasheeds/other/CMSIS-DAP.md):
  - OpenOCD strips CTRL/STAT.ORUNDETECT and asks for no data phase. Our PIO always clocks the data phase, so a WAIT
    or FAULT would desync the line. The DAP layer must keep ORUNDETECT on and hide it from the client.
  - OpenOCD expects real values from AP reads; the probe resolves posted reads itself.
  - OpenOCD sends no SET_INTERFACE, open or clear-halt, so the DAP interface is never halted and never has its
    toggles reset.
  - OpenOCD keeps commands at packet size - 1 and reads packet size per response: report 64, so no ZLP is needed.
  - It finds the interface by "CMSIS-DAP" in the interface or product string. The udev rule matches the product.
  - Debuggers to test against it (scratchpad builds, nothing system-wide): OpenOCD master (rp2350.cfg; the TCP
    backend `cmsis-dap backend tcp`, port 4441, header 'DAP\0' + u16 length + type), probe-rs 0.32.0 (RP235x),
    pyOCD 0.46.1 (rp2350). The installed OpenOCD 0.12.0 has none of these.
  - Debug build: the core-0 stack had only ~0.7 KiB above MIN_STACK_SIZE (2026-12-03 noon; 18972 B = 2.5 KiB over
    in the evening), so a new Bridge (4 KiB) does not fit: the DAP reuses a control slot.
- **CMSIS-DAP phase 2, host only** (2026-12-03; status: plans/kvasir_probe/CMSIS_DAP.md): core/CmsisDap.hpp +
  GuestWire.hpp, tests/dap_test.cpp. Traps the tests found or pinned:
  - SimPlatform powers the target on DORMANT: a line reset before the dormant-to-SWD sequence is not counted
    (`target.lineResets`). Test sequences after the wake-up.
  - SimTarget makes ANY AP access busy for `accessTime`, a TAR write too: the DRW read behind it WAITs (a real
    MEM-AP starts no memory access for TAR).
  - Restoring the host's SELECT happens at its NEXT turn, not at the end of the probe's: `target.select` reads
    DPBANKSEL 0 between the two.
  - `Service::guestDhcsr` must set the host's own resetPending AFTER the loop that marks the other sessions, or the
    loop clears it.
  - Board checks still open: afterOk with a busy AP, TARGETSEL with the data phase forced on, a printer's RTT beside
    OpenOCD (the debuggers themselves ran: notes/debuggers.md; how to call them: README.md, "With a debugger").
- **CMSIS-DAP phase 3, host only** (2026-12-03 night; status: plans/kvasir_probe/CMSIS_DAP.md): USB interface 2
  (0x03/0x83, string "Kvasir probe CMSIS-DAP", no ZLP: SimpleBulk `shortMessages`) and TCP 4441, both through a
  control Bridge slot whose first 8 bytes are a route (`Cmsis::usbRoute`/`tcpRoute`, written BEFORE `opened()` so
  core 0 drops the preamble before it is sent). Every response carries the TCP header in the pipe; core 1 strips it
  for USB. Traps the tests found:
  - `Probe::controlClosed` of a SECOND (refused) DAP channel closed the owner's processor; only tcp_test's
    "second debugger" case showed it (the owner then hung). Close only when `owner == c`.
  - UsbChannels: a masked look at the DAP recv buffer at the START of a pass let RacyDevice's pending open land
    there and broke usb_test's refusal-race case: the DAP pass runs after the session's, its look unmasked.
  - SimTarget after the wake-up: the first access must be the DPIDR read (IHI 0031H B4.3.3); a SELECT write first
    gets no ACK (0x07).
  - main.cpp's selfServicesRam crossed 9 KiB (9376 B) from the net stack's new counters (another session's change),
    not from the DAP: raised to 9.5 KiB. Sanitize .stack 19220 B, debug 18972 B; UsbRam 4246 B of 5 KiB.
  - `probe_sim --dap-port 0` adds the port as the ports file's third number.
- **CMSIS-DAP phase 4: OpenOCD master on probe_sim over TCP** (2026-12-03 late, host only): `tests/openocd_e2e.py`,
  in ctest only with `-DKVASIR_PROBE_OPENOCD=<openocd master>` (configure refuses one without `cmsis-dap backend tcp`
  or target/rp2350.cfg; tests/openocd_build.sh builds one, in CI too since 2026-12-23). The stock rp2350.cfg works
  against SimPlatform unchanged (DPv3, APs 0x2000/0x4000): init, targets, halt, reg r0 write/read, mww/mdw, 20 and 300
  words (all DAP_Transfer, no TransferBlock: a TAR write is in each packet), mwb/mwh/mdb/mdh, resume, halt again,
  shutdown; a second session sees the first one's memory. Traps:
  - Both bugs were in SimTarget, none in CmsisDap/transport: BD0-BD3 and packed transfers (kvasir-libs/swd.md).
  - After `halt` only core 0 is polled in a `-c` script: core 1 stays "unknown" and `resume` fails ("cm1 not halted")
    until `rp2350.cm1 arp_poll` (or OpenOCD's timer poll). OpenOCD's SMP behaviour, not the probe's.
  - `flash probe` / `reset-init` need SYSINFO (0x40000000) and the boot ROM's API: probe_sim does not model them, so
    the e2e test does not flash. `reset halt` works (SYSRESETREQ).
  - `pkill -f '[p]robe_sim --port 0 ...'` in a command that later starts `probe_sim --port 0 ...` killed the shell
    (exit 144): the bracket does not help when the plain text is in the same call. Start and stop it from a script.
  - Turn OpenOCD's gdb/telnet/tcl ports off (`gdb_port disabled` ...) in a test: 3333 is shared by parallel tests.
- **RAM: MIN_STACK_SIZE 36k -> 35k** (dominic, 2026-12-16): the net stack's RAM code grew 1.25 KiB (shared ring, turn fix,
  backlog, round one) and release missed the link by ~600 B ("not enough RAM"); ProbeNetTraits now share the W5500 ring
  (`.linkRxBytes`), as kvasir_devices' W5500Raw asserts the window fits it.
  **2026-12-23: release was 368 B short of the link again.** Freed 10.0 KiB without touching a log buffer: profiler slots
  6 instead of 8 bytes and one burst buffer (9.1 KB), resolver with one lookup and one answer (1.1 KB). Release is then
  9,840 B over the 35k, 8,744 B with the network package of that day. Core 1's tight image is sanitize: bound less 676 B
  against the fault handler's 12,288 B, 1,336 B left (1,280 B with that package). Read `pool.packets_peak` and
  `pool.arena_blocks_peak` on the page after a day's use before cutting a pool. When the "before" image does not link:
  lower MIN_STACK_SIZE in an untouched copy (30k) and read `.stack` with llvm-size -A; the shortfall is minimum + 4 minus
  that.
