# Installing and updating the probe's firmware (bench)

The A/B layout and the first self-update tests: [../CLAUDE.md](../CLAUDE.md) ("Installing the A/B layout", "Self-update
tested on the board").

## 2026-12-04, aglio stage 3 (new schemaHash 0xF7F63EFD59173AAA, new update protocol)

- **A pre-stage-3 probe cannot take an image from the new probe_update**: it answers otherSchema and its old
  hand-codec Hello. probe_update says so ("another schema whose update protocol is not this tool's ... J-Link") in
  0.04 s, exit 3 (checked on the bench probe before the install).
- **J-Link install without stopping the printer that serves the probe**: compose the hex (partition_table.bin, 0xFF up
  to 0x2000, the image at 0x2000, B's first sector 0xFF - the hexfile() of the session's install_ab.py, kept in
  the scratchpad), copy it over `build/firmware/sanitize_flash.hex`, send that printer `req_flash` (uc_log_client,
  socket from `build/firmware/rtt_log/sanitize`), copy the image hex back. The flash answers "flashed, but the log
  did not come back" (the composed hex is not the image hex) and the log decodes anyway: boot `slot 0 (partition
  0x00), a normal boot`.
- Then, all on the sanitize image: probe_update over TCP slot 0 -> 1 (exit 0, 14 s) and back over USB 1 -> 0 (exit 0,
  15 s), `update: slot 0 bought`; `ub` 0. Commit steps: read back 0.92 s, check 0.58, **hash 3.34 s** (1.6 s on
  2026-12-03 - not looked into), seal 0.10, walk 1.67.
- Discovery (`probe_config` without `--host`) finds it; `probe_config --attach`: DPIDR 0x4c013477, CPUID 0x411fd210 at
  50 MHz; `wiznet_playground/build/slook_query find "kvasir-probe#" 4 10.42.0.1`: found 2 (control, page) - the new
  slook datagram on both ends.
- A printer through the probe (rebuilt binary): 116 sanitize `ok=37`, ub 0. A printer from before stage 3 (old binary)
  reconnects every second and is closed each time (`control connections: ... by the probe` lines): restart it with
  the rebuilt binary.
- OpenOCD master over CMSIS-DAP USB (`cmsis-dap backend usb_bulk`, 10 MHz): init, both cores examined, mdw; `program
  <hex> verify reset exit` "Verified OK" (219, then 116 again).

## 2026-12-04 evening, flash speed (plans/kvasir_probe/FLASH_SPEED.md)

- Images 21:10 (XM + DMA copies), 21:2x (a temporary reset diagnostic, gone), 21:30 (copy counts in the log), 21:47 (+ the last fall-back's channel registers) - each
  `build/clang/probe_update --host 10.42.0.15 build/firmware/sanitize_flash.bin`, exit 0, "updated", bought on
  the first contact. The printer through the probe kept running across every update.
- Night 2026-12-04: temporary diagnostic images (reset poll record, a 50 ms first-poll delay, an old-reset A/B image
  23:25), then 23:19/23:29/23:38 and **23:53:54** (the final one: resetBy's vector catch in both reset paths, the
  DMA poll read again once ended) - each the same probe_update line, exit 0. The 116 printer kept running across all.

## 2026-12-05, review fixes (plans/kvasir_probe/STALL.md "Review", FLASH_SPEED.md)

- Image `2026-12-05 02:01:21 sanitize`: `build/clang/probe_update --host 10.42.0.15 build/firmware/sanitize_flash.bin`,
  exit 0, slot 0 -> 1, back in ~1.8 s; the 116 printer kept running across it ("the probe started again" line, log on).

## 2026-12-05, the freeing in the Welcome (new wireShape 0xF15D1947FE0DA528)

- Image `2026-12-05 02:30:52 sanitize`: the same probe_update line (build/clang), exit 0, "updated" - the update
  protocol is outside the schema, so an image of another schema installs as any other. The running 116 printer (old
  binary) then speaks another schema: restart it with the rebuilt one (`plans/kvasir_probe/stall/evidence/
  restart_printer.sh`). The page shows `stuck.freeings` / `stuck.last_step` / `stuck.last_at_us` since.
- Image `2026-12-05 03:37:01 sanitize` (the same sources clang-formatted): the same line, exit 0, "updated", schema
  still 0x5d4dccf8f1ee4fee; the 116 printer restarted on the rebuilt binary, ok=37, ub 0.

## 2026-12-05, the Commit's hash step and core 1's fault reserve

- **Why the hash step took 3.3-4.0 s (1.6 s "on 2026-12-03")**: two SHA-256s. `FlashSlot::nextVersion` walked the
  RUNNING image for its VERSION with `Picobin::walk()`, which checks the IMAGE_DEF's hash - the whole running image,
  then `sealOf` hashed the new one. The printer's history shows it: the first update after a J-Link install (that
  image is unsealed, nothing to hash) `hashed` = `walked` (1642/1644 ms, 1718/1721 ms), every later one `hashed` ~= 2 x
  `walked` (3343/1673 ... 4017/1948 ms) - the 1.6 s of 2026-12-03 was a first update. Not a regression: no clock, XIP
  or image-size cause (the per-byte rate went 5.1 -> 5.4 us with the image 321 -> 360 KB). Fixed: the version walk
  does not hash (`Walker{..., hashImageDef false}`), and every walk feeds the watchdog between its 4 KiB reads.
  First update with it: `hashed in 1769ms` (359 904 B; 3854 ms for the same image the update before).
- **The hash is compute, not flash**: a temporary `diag:` line in `seal()` (64 KiB): hash straight from 0x1C000000
  324.9 ms, the same through a RAM copy 316.1 ms, the copy alone 3.3 ms (0.05 us a byte) - sanitize's libc++ hardening
  and UBSan make `Sha256::compress` ~740 cycles a byte. **Watchdog margin**: the largest image a slot takes is 1 039
  996 B (2 MiB flash). **Measured with a slot-filling image** (sanitize_flash.bin padded with 0xFF to 1 039 992 B,
  TCP, exit 0, bought): read back 2470, checked 621, hashed 5402, sealed 105, walked 5196 ms (fed between reads);
  `commit sent` -> `took` 13.8 s. The seal's hash, 5.4 s, was the longest stretch without a feed (until 2026-12-23:
  last entry of this section).
- Commit steps with the fix (sanitize committing 359 480 B, USB): read back 997, checked 654, hashed 1888, sealed 105,
  walked 1982 ms; from the host (`commit sent` -> `took the image`) 5.6 s. release_log committing 359 480 B: 1.75 and
  2.0 s in all; sanitize committing release_log's 257 376 B: 3.8 s.
- Installs (all `build/clang/probe_update`, exit 0, "updated", bought): sanitize TCP 0->1 twice (the diag image), TCP
  1->0, USB 0->1; release_log TCP 1->0, sanitize USB 0->1, release_log TCP 1->0, sanitize TCP 0->1 (images 04:19:19).
  The 116 printer kept running across all: reset, `AGLIO|DONE|ok=37|fail=0`, ub 0; the probe's own `ub` 0.
- **Core 1's fault reserve**: stack_bound said 8904 B (release_log) / 12536 B (sanitize) against 8192. Cut: (1)
  `udpSendBroadcast` + `sendWithMac` held a 1500 B datagram and a 1514 B frame on the stack at once (DhcpClient::
  sendBroadcast 3144 B) - now written in place into a pool packet (kvasir_devices); (2) slook's `drain()` (1 KiB
  buffer + the decoded message) was inlined into core1Main's frame - now noinline (core1Main 2952 -> 1512 B in
  release_log); (3) sanitize only: a false cycle through `Kvasir::SPI::Detail::callLine` (the -fsanitize=function hash
  matched SecondaryCore's entry) cut by `src/kvasir_probe/rp2350/stack_bound.txt`. Now release_log 6696 B, release
  ~6300, debug ~5700, sanitize 10 320 B. The sanitize image's own `alive` line had said 9496 B used (8240 B after the
  cuts): 8 KiB never covered that variant, so the reserve is 16 KiB (no RAM: the handler runs below it, 24 KiB left
  for its 1000 B path) and STACK_BOUND_CHECK fails a link that overruns again. Core 0: the version walk's Walker in
  an out-of-line helper had added 3.2 KB to core 0's bound - the helper is always_inline (9736 B, as before).
- Last install: image `2026-12-05 04:26:20 sanitize` (the same code, comments), TCP 1->0, exit 0; the J-Link printer
  says `firmware match`; 116 through the probe `ok=37` after a reset, ub 0 on both. The slot-filling image went in
  over TCP before it (and back to the normal image over USB, `bought` 0.54 s after boot).
- **The seal and the walk hash on the SHA-256 block** (2026-12-23, `BoardProduct::Sha`; not on a board yet) and feed
  the watchdog after every 4 KiB; without a digest from the block they go once more in software, with a warning. The
  longest stretch without a feed is now the read back: 2.5 s for a full slot, about 5 s for 2 MiB. Times on the board:
  open.

## Another image on the probe board for a while, restored exactly (2026-12-05)

test_examples 232 (an SWD flash writer, 53 KB) ran on this board and the probe came back byte for byte, all through the
EDU's printer (its PID not ours: nothing stopped or restarted):
1. The probe's first 64 KiB read twice via the printer's `read` at 0x1C000000 (uncached untranslated alias; 4 KiB a
   request, answer `data[0]` is hex) and compared - everything the foreign image covers.
2. Its `--hex_file` (`build/firmware/sanitize_flash.hex`) backed up, overwritten by the example's hex, one
   `{"cmd":"flash"}`, put back (1.4 s).
3. The example's result read as a RAM record (`read` at its `nm` address) - that printer decodes the probe's strings,
   not the example's.
4. The saved 64 KiB as an Intel hex (record type 04 + 00, at 0x10000000) through the same swap: `flashed, but the log
   did not come back` after 90 s (harmless), read back equal, the printer then `firmware match`, slot 0 booted,
   `probe_config --attach` reached the target. Scripts: the session scratchpad (`readflash.py`, `tohex.py`).

## 2026-12-05, reading for a client that is away (plans/kvasir_probe/RTT_WHILE_AWAY.md)

- Image `2026-12-05 09:40:59 sanitize`: `build/clang/probe_update --host 10.42.0.15 build/firmware/sanitize_flash.bin`,
  exit 0, slot 0 -> 1, "updated" in 20 s; schema unchanged. The 116 printer restarted on the rebuilt binary
  (`restart_printer.sh`: ProbeRtt changed), `kvasir_bench flash` through it 1.5 s, `AGLIO|DONE|ok=37|fail=0`, ub 0.
  `wait-for --from-now` after the flash missed the DONE line (it came before the subscription): read the rttlog.
- The firmware did not compile before it: `selfServicesRam` 9752 B > 9.5 KiB, from the net stack's new counters
  (another session's kvasir_devices change, Diagnostics 9176 -> 9256 B); main.cpp's budget is 10 KiB now. Of this
  change in RAM: `main::probe` +16 B (0x2de90 -> 0x2dea0).
- Image `2026-12-05 10:59:30 sanitize` (review fixes F1-F10, the wire's RttOpen gained `announced`: schema changed):
  the same probe_update line, exit 0, slot 1 -> 0, "updated". **A schema change needs every probe-backend printer
  rebuilt and restarted** - the old 116 printer was replaced by `restart_printer.sh` on the new binary (first status:
  "the probe started again since the printer before this one stopped", then `firmware matches`). Core 0's linked
  `.stack` 38612 -> 38556 B (sanitize): +56 B of RAM for the change. The image's version reads `0.1.0+no-git-repo`
  with four `'Hash' is deprecated: git not found` warnings in the firmware build - kvasir_probe has no commit yet
  (plans/kvasir_probe/FLASH_SPEED.md "Open"), not this change.

## 2026-12-05 afternoon, fewer passes while away (plans/kvasir_probe/RTT_WHILE_AWAY.md "Fewer passes while away")

- Images `2026-12-05 16:13:15 sanitize` (the 229 table) and `16:50:52 sanitize` (the same code after tidy's fix): each
  `build/clang/probe_update --host 10.42.0.15 build/firmware/sanitize_flash.bin`, exit 0, "updated"; no schema change,
  the 116 printer reconnected across the second. `ub` on the probe (its J-Link printer): 0.

## 2026-12-05 evening, the flash-ready timeout (plans/kvasir_probe/FLASH_SPEED.md "Flash-ready timeout")

- Seven temporary images (17:07-17:52 sanitize: open()'s step/state record, the pace taken out, the FlashBegin delay
  sweep, the 100 ms quiet boot, the SCRATCH4 fix inside the sweep), each `build/clang/probe_update --host 10.42.0.15
  build/firmware/sanitize_flash.bin`, exit 0, "updated". Then the clean image `2026-12-05 18:13:08 sanitize` (only
  kvasir_devices' Rp2350Flash.hpp changed), the same line, "updated"; the 116 printer reconnected by itself (no schema
  change).


## 2026-12-05 evening, the review fixes and the announced reset on board (plans/kvasir_probe/RTT_WHILE_AWAY.md)

- `2026-12-05 18:50:14 sanitize`: AwayPace's `longestWait` (100 ms) and `awayPace_.reset()` in restartForAway.
  `2026-12-05 19:02:08 sanitize`: the same plus temporary DIAG counters of the away reading (Service::AwayDiag, a
  `DIAG away ...` line every 10 s) for the announced-reset runs. `2026-12-05 19:27:47 sanitize`: the DIAG taken out
  again (= 18:50:14's code). Each `build/clang/probe_update --host 10.42.0.15 build/firmware/sanitize_flash.bin`,
  "updated"; printers reconnected by themselves.

## 2026-12-06, review of "Read after the pause" (plans/kvasir_probe/RTT_WHILE_AWAY.md "Review of the pause and the count")

- Image `2026-12-06 00:14:19 sanitize` (RttClose::resetPause/place, read from the pause's end, the pump's
  RttSession::boots; wireShape 0xCB05'724C'77EE'2720): `build/clang/probe_update --host 10.42.0.15
  build/firmware/sanitize_flash.bin`, exit 0, "updated", slot 1. The running 116 printer (old binary) speaks the old
  wire: stopped and started again on the rebuilt one (`plans/kvasir_probe/stall/evidence/restart_printer.sh`).
  The sources were clang-formatted after the build (layout only); the next image carries that.
- 2026-12-06 verify of the reset-in-pause fix: image `09:45:59 sanitize` (Service.hpp `endUnreadSession`, first time
  on the board; no wire change), `10:00:03` (the same without its two calls, a test image built with the source
  reverted for minutes and put back), `10:02:26` (= 09:45:59's code, on the probe now). Each `build/clang/probe_update
  --host 10.42.0.15 <bin>`, exit 0, "updated", ~16 s; the printers kept running.
- 2026-12-06 halting debug held (plans/kvasir_probe/DEBUG_ENABLE.md; no wire change, the page grew 6 lines): image
  `10:44:04 sanitize` (no grace: cleared at every printer reconnect, 112 read `clear` at boot behind flash/reset), then
  `10:58:52` (0.5 s `debugGrace`, on the probe now). The RAM bound of the page (main.cpp, 10 KiB) held only with
  statusBytes counting the six new lines exactly. Each `build/clang/probe_update --host 10.42.0.15 <bin>`, exit 0.
- 2026-12-06 review fixes of the debug-enable work (per-core resetPending, the freeing's debug reset marks
  C_DEBUGEN/TRCENA due, C_MASKINTS given back with C_DEBUGEN; no wire change): image `21:26:23 sanitize`,
  `build/clang/probe_update --host 10.42.0.15 build/firmware/sanitize_flash.bin`, exit 0, slot 1; on the probe now.
- 2026-12-07 measuring stage (plans/kvasir_probe/MEASURE_2026-12-07.md): tracing images went on and off through
  `probe_update` all morning (release `05:10:42`, `05:19:16`, `05:56:37`; sanitize `05:04:52`, `05:59:14`), each
  exit 0; a release image runs on the same board and layout as a sanitize one (first release installs here). Then
  the product images with the page's speed counts (`loop.turns`, `rtt.passes`, `rtt.capped_passes`, `rtt.bytes`; no
  wire change): `06:48:41 release` for its rows, **`06:49:21 sanitize` on the probe now**. The page's RAM bound
  (main.cpp) is 10.5 KiB since then (10 472 B).
- 2026-12-07 log throughput (plans/kvasir_probe/throughput/r2/; kvasir-printer/probe-pump-rate.md): a wire change
  (`RttData.more`: the schema hash moved, every printer and tool rebuilt), then some twenty release experiment images
  through `probe_update` (`r2/release_*_flash.bin`, each exit 0). **The release image now differs from the others in
  its layout**: its hot code (pump, SWD run path, the stream's and the net's per-frame code) is in RAM
  (`KVASIR_HOT_FUNCS_RAM`, release only - debug, sanitize and release_log do not fit), paid with core 1's stack
  40k -> 24k, the stream Bridge's down pipe 8192 -> 6144 B and core 0's fault handler on a stack of its own
  (1536 B). Product images of the day: `r2/release_final_flash.bin` (`11:42:12 release`) for the speed rows,
  `r2/sanitize_final_flash.bin` (`11:42` build) for the correctness rows and on the probe at the end. New page keys:
  `rtt.passes_by_time`, `rtt.lists`, `rtt.lists_ended`, `swd.clock_raises` (the page's RAM bound stays 10.5 KiB).
- 2026-12-07 afternoon, the same work's corrections: `13:39` images (a session that goes on keeps "more to come";
  an RttDrain needs room for its mark only - Wire.hpp's text of RttDrain changed, **schema hash
  0xe52fc327fa2e8c93**, printers and tools rebuilt), `14:14` images (tidy fixes), then **`r2/release_final4_flash.bin`
  (`15:27:30 release`) and `r2/sanitize_final4_flash.bin` (`15:27:28 sanitize`)**: the pump reads the rings in turn
  (a ring behind a busy one was never read by an image whose passes end by time, and the log stood:
  kvasir-printer/probe-pump-rate.md), page keys `rtt.held_back` and `stream.held_bytes` (the page's RAM bound
  10.75 KiB, 10 840 B). No wire change in these two. Every update `probe_update --host 10.42.0.15 <image>`, exit 0.
- 2026-12-07 evening: **`r2/release_final5_flash.bin` (`16:53:29 release`) and `r2/sanitize_final5_flash.bin`
  (`16:53:30 sanitize`)**: a client back on its place has its RttOpen answered whatever the stream's room (the
  session's beginning waits for room: RttPump::tellSession) - on the `15:27` images a printer that flashed with a
  full stream was told "the probe cannot do this right now" for 11.5 min (kvasir-printer/probe-pump-rate.md). Page
  keys `stream.blocks_lost`, `stream.events_lost`, `stream.orphaned_bytes` (the page's RAM bound 11 KiB). No wire
  change. `probe_update --host 10.42.0.15 <image>`, exit 0.

## 2026-12-12, installed again over the EDU

- **The script: `plans/kvasir_probe/install_ab.py`** (2026-12-12; the earlier one was lost with its scratchpad): looks
  only, `--install` flashes `build/firmware/<variant>_flash.bin` with table and B's erased first sector; refuses a board
  without a probe image in B (`--any-board`: a new one). Used 2026-12-12 23:14 after another session had flashed
  test_examples' 233 over the EDU onto this board: back on USB and TCP, target attached at 50 MHz. The host tests'
  printer (`build/clang/uc_log_build`) has a fake J-Link; the script takes `build/host_tools`' newest.
- 2026-12-13, the flash's fixed cost and the image a killed client left halted: **`05:14:17 sanitize`**
  (`plans/kvasir_probe/flash_speed/evidence/fast/step2/now/sanitize_final3_flash.bin`, on the probe at the end) and
  `05:14:16 release` (`release_final_flash.bin` there, the speed rows). No wire change. Every update `probe_update --host
  10.42.0.15 <image>`, exit 0.

## 2026-12-23, one recipe for several probes (host-tested, no board)

- `just update usb:A usb:B host:C [variant]`: one after the other, release by default; at the end each is asked for
  build and schema, last line OK or NOT DONE. An image that does not come up on one is not sent to the rest.
- `probe_update --look` with --usb or --host: what the probe runs and whether it takes updates (exit 0 yes, 3 no, 5 no
  answer, with the reason as the last line). probe_update has no default address any more.
- `just flash` writes the A/B layout. The plain image over the partition table is still written by the CMake target
  flash_<variant> and by the keys f and F in the window of `just log`: do not use them on a probe; `just install` puts
  it right again (a new probe: kvasir-bench probes.md).
- Do not make the A/B layout the tree's own hex file: the printer's firmware check reads flash through the address
  translation and would always say "does NOT run".

## 2026-12-26, image 2026-12-26 01:17:49 release (USB packet path in RAM), one probe after the other

- `probe_update --usb <serial> release_flash.bin`, 34 s each with its trial, exit 0: 7995C835 at 01:39, EA152DAC at 02:29.
- **An image since 2026-12-25 makes a networked probe's MAC from its serial (02:4b...), so its DHCP address changes once**:
  EA152DAC 192.168.1.148 -> .229. Look with `uc_log_probe_tool list`; every script that names the address needs it.
- EA152DAC, 384 KiB into its target, median of 5, image of 12-24 -> this one: USB 1419 -> 1405 ms, network 1375 -> 1373 ms.
- Chain 4's short board set with it (`~/.cache/board_run/chain4_run9_short`): 15 PASS, 3 FAIL - `diag` (no diag image given), the
  sanitize image's 2 boots unread over USB (as on 12-23), and the 128 flood over USB. That flood A/B/A the same night: new 244..235,
  image of 12-24 234..244, new 232..239 KB/s: not the image. Older images had 254..267 there
  on 12-23/24 (that of 12-24: 254..261); why less now is open.
- DB80AB55 at 04:21, over the network (`--host 10.42.0.15`): back as **10.42.0.137**. **`probe_update --host` waits at the old
  address only**: "the probe did not answer again", exit 5, though the image ran; without a client at the new address it is given
  up after 60 s (the old image comes back). What kept it: a loop beside the update that looks at `uc_log_probe_tool list` for the
  serial with the new build and calls `status --host <new>`; `probe_update --look --host <new>` says at the end that it is kept.
  384 KiB over the network 1410 -> 1411 ms; five network steps of the short board set 5 of 5 (`~/.cache/board_run/chain3_run9_net`).

## 2026-12-27, the search through slook

- EA152DAC (192.168.1.229): sanitize 02:32, sanitize 02:52, then **release 02:52:26** (runs it now), each `build/clang/probe_update --host
  192.168.1.229 build/firmware/<variant>_flash.bin`, exit 0. `uc_log_probe_tool list`: not found with the image of 12-26, 25 of 25 after
  (a printer's session open meanwhile); rename and back; printer, flash and log through `net:<name>`; core 1's stack 9.4 of 24.5 KiB.
- DB80AB55, 7995C835 and 0639F51D still run the image of 12-26: the network search does not find them until they are updated.

## 2026-12-29, DB80AB55 through the EDU: "OK: written", and nothing was

- **`just flash` / `just install` through a J-Link say OK without writing** (JLinkExe V10.14): kvasir-bench/probes.md,
  "J-Link Commander". install_probe.py believed the exit code 0. Seen by the old image's words at 0x1C002000 and slot B
  (0x1C100000) not blank. **Fixed the same day** (the J-Link on the command line, a script that stopped is an error); `just
  probe=receiver install usb:7995C835` then wrote release `15:12:25` and the probe itself said so.
- Before that by hand, with `device`, `si`, `speed` behind the script's `USB` line: release `13:26:54` (a83b7f3); then on the home LAN at 192.168.1.231, renamed to `kvasir-probe-niklas`
  (`probe_config --host ... --name`), `probe_update --look`: takes updates.
- 7995C835 the same day, 14:01, the same release image through J-Link `receiver` (it had held a test image): up,
  `probe_config --usb 7995C835 --attach` reads its target. Its settings (name) were still there.
