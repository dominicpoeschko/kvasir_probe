# kvasir_probe

A debug probe for Kvasir targets: an RP2350 with a W5500 that speaks SWD to the target and a small protocol to its
clients over the network and USB. `uc_log_printer` uses it as a second backend beside the J-Link
(`--backend probe --host <address>`, or `--backend probe --usb_probe any|<serial>` on USB): log, target requests,
resets - through its own reader, on another transport, with the target's log (RTT) read by the probe itself.

The protocol is one header both ends compile, `Kvasir_SDK/uc_log/src/uc_log/probe/Wire.hpp`: aglio messages, a
length-prefixed frame, and a hash of the header's text that both sides compare before the first message. A probe and a
client built from different texts of it do not talk; there is no version and no older form of a message.

## What is here

| | |
|---|---|
| `src/kvasir_probe/core/` | the firmware's part that needs no chip: `Service.hpp` (a request of a session in, its answer out, the target driven through `Kvasir::Swd` of kvasir_devices), `Probe.hpp` (bytes of the clients' channels in and out, sessions, the stream of events), `Wire.hpp` (the messages with the SDK's static containers) |
| `host/kvasir_probe/sim/` | the core's platform without a board: kvasir_devices' simulated SWD target as the debug pins (`SimPlatform.hpp`), the core served over TCP on it (`SimServer.hpp`), and the search's answer and the page beside it (`SimSide.hpp`) |
| `host/probe_sim.cpp` | `probe_sim`: a probe on a PC, a simulated RP2350 behind it |
| `src/kvasir_probe/core/Product.hpp`, `Updater.hpp` | the probe as a product: its settings (checked, stored, when they take effect), its restart, and the update of its own firmware (the state machine of `uc_log/probe/Update.hpp` on the probe) with the trial of a new image; `host/kvasir_probe/sim/SimProduct.hpp` is the simulated probe's, `src/kvasir_probe/rp2350/BoardProduct.hpp` the board's |
| `host/probe_update.cpp` | `probe_update`: a new firmware into a probe, over the network |
| `src/kvasir_probe/core/Profiler.hpp`, `ProfileTable.hpp`, `Watch.hpp` | the target's program counter sampled in bursts between the probe's other work and counted in a table on the probe; a value in the target the probe looks at with every pass of its loop until it is what a client waits for |
| `src/kvasir_probe/core/Flasher.hpp` | a flashing of the target - whose it is, what it answered - on kvasir_devices' RP2350 flash writer (`Kvasir::Swd::Rp2350::FlashWriter`: through the boot ROM's own routines) |
| `src/kvasir_probe/core/RttPump.hpp`, `StreamRing.hpp` | RTT on the probe: the target's rings read with the printer's own algorithm (`uc_log/host_rtt/Rings.hpp`), their bytes in one ring of blocks with a cursor for every client |
| `src/kvasir_probe/core/Bridge.hpp`, `TcpChannels.hpp` | the probe on two cores: the hand-over between the core its transports run on and the core the `Probe` runs on (per connection slot two byte pipes and four counters, no lock), and the transports' side of it on a Kvasir::Net TCP port |
| `src/kvasir_probe/core/StatusPage.hpp` | what the probe says of itself beside the wire protocol: the diagnostics page's lines and the answer to a search, both from a `Status` answer, its host name, and the status handed from core 0 to core 1 |
| `src/kvasir_probe/core/UsbDevice.hpp`, `UsbChannels.hpp` | the probe on USB: its device (kvasir_devices' USB stack: three vendor bulk interfaces - control, stream, CMSIS-DAP -, the WinUSB descriptors, the session requests) and the USB client's side of both Bridges, a session beside the network's |
| `src/kvasir_probe/core/CmsisDap.hpp`, `GuestWire.hpp` | CMSIS-DAP v2 for debuggers (OpenOCD, pyOCD, probe-rs) on USB and TCP, beside the probe's own clients |
| `src/kvasir_probe/rp2350/` | the firmware for the board, an RP2350 with a W5500: `HWConfig.hpp` (every pin), `ApplicationConfig.hpp` (what runs on which core), `Platform.hpp` (the core's platform: the PIO debug wire of chip_rp_common `pio/PioSwd.hpp`, the reset line, time), `SelfServices.hpp` (the search's answer and the diagnostics page on core 1), `main.cpp` |
| `tests/` | host tests: the service on the simulated target, the stream ring, the RTT pump, the profiler on a scripted target, the waits, the byte layer, the two-core hand-over with a thread on each side (`bridge_test`; `cores_test`: the real Probe and four clients; both again with ThreadSanitizer), the probe behind its own network stack on a simulated Ethernet (`net_test`), the USB transport on kvasir_devices' fake controller (`usb_test`), the printer's own transport and RTT source over TCP to the simulated probe, the search and the page served by `probe_sim`, the diagnostics page's text, `uc_log_printer` itself on `probe_sim`, the settings, the restart and the update (`product_test`), and `probe_update` itself on `probe_sim` (`update_e2e.py`), OpenOCD on `probe_sim` (`openocd_e2e.py`, with an OpenOCD that `openocd_build.sh` makes); `fuzz/`: an update's frames and CMSIS-DAP packets, fuzzed (its README) |

On boards since 2026-12-03, RP2350 targets only: the network, the search, the diagnostics page, mDNS, slook, the
settings and the name (`probe_config`, over TCP and over USB), the self-update in the cases listed under "The probe's own
firmware" below, and the debug wire to the target at up to 50 MHz - attach, the log, flashing, resets, a profile, several
clients at once, debuggers over CMSIS-DAP. What only the host tests show is said where it is described. They run the wire's
driver on a simulated PIO block and debug port (chip_rp_common `tests/swd_phy_core_test.cpp`) and the flashing on
kvasir_devices' simulated RP2350 (`test/swd/SimRp2350.hpp`).

## The board

| pin | |
|---|---|
| GP0 | SWCLK to the target |
| GP1 | SWDIO to the target |
| GP2 | the target's reset line (RUN / nRESET): driven low or not driven |
| GP16-GP21 | the W5500: MISO, CSn, SCK, MOSI, RSTn, INTn |

Core 1 runs the network (Kvasir::Net, DHCP, mDNS), the probe's TCP ports, 15373 (control), 15374 (stream) and 4441
(CMSIS-DAP), and its USB device; core 0 runs the `Probe` and the debug wire, and waits for the target where a request
needs it to.

**Without a W5500** the same image serves its clients over USB alone. With one, a network that was heard and then hears
nothing at all for five minutes starts the probe again (`NetLinkHealth`), but not while a client is served over USB.

**No port asks who is there.** Whoever reaches the probe on the network can read and write the target, reset and flash it
(15373, 4441), and give the probe settings or another firmware (15373). Put it on a network whose users may do that.

Beside them on core 1:

- **its name**: `kvasir-probe-<serial>.local` - the serial number (the chip's 64-bit id folded to 32 bits) as 8
  lower-case hex digits, one name a probe and the same at every start; the mDNS responder of Kvasir::Net answers for
  it (A/AAAA records, RFC 6762). Not there: DNS-SD (RFC 6763's PTR/SRV/TXT records), so a browser for `_service._tcp`
  does not list a probe - the stack's responder answers for its own name only. DHCP's host name option carries
  the same name, or the stored one (`hostname`, *Settings*);
- **its hardware address**: `02:4b:` and the serial number's eight digits (`kvasir-probe-510000af` is
  `02:4b:51:00:00:af`), locally administered - several probes on one network are several hosts;
- **a search for probes**, through [slook](https://github.com/dominicpoeschko/slook) (UDP port 7331, the group
  239.255.13.37, RFC 2365's IPv4 Local Scope, joined once the probe has an address): the probe is the service
  `kvasir-probe.<name>` on its control port, and says with it its serial number, build, stream port, page port, sessions
  and the hash of its `Wire.hpp` (uc_log `src/uc_log/probe/Discovery.hpp`). It answers whoever asks, and tells the group
  when one of them changes. It is what the printer's probe list shows, and how `--backend probe` without `--host`
  finds the probe `--probe` names;
- **a web page**: `http://<probe>/` (port 80) - whether a board is attached, the debug clock, the clients, the rates
  of the log and of the clients' requests over the last two minutes, what is worth a look (lost messages, wire errors), every value
  below as a table, and a field that renames the probe. It is one constant of the image
  (`core/page/index.html`, sent straight from the flash) whose script asks for the status once a second. The rename
  is `PUT /name/<name>` (`curl -X PUT http://<probe>/name/bench-a`): stored like `probe_config --name`, answered,
  then the probe restarts with it - 400 for a name no probe takes, 409 while a board or the probe
  itself is being flashed, 403 under a host name that is not the probe's. Whoever reaches the probe can rename it, as
  with its other ports; another site open in a browser cannot (`core/PageRequest.hpp` says why);
- **its status as text**: `http://<probe>/status`, for scripts, a `<key> <value>` line each - the probe (name,
  serial, build, schema, ports, uptime, sessions), the target (attached, DPIDR, SWCLK), the debug wire's counters,
  where that wire is sampled (`swd.sample_margin`: `ok`, or `narrow` - the cycle in front of the sampled one or the one
  behind it read wrong, so a longer cable or a warmer board may cost the wire its clock -, or `none`: no search has
  found a sample point for the clock as it is; `swd.sample_delay_cycles`: the sampled cycle, counted from the SWCLK
  edge at which the target begins to drive; `swd.sample_window_cycles`: how many cycles in a row read right, that one
  the middle of them, of the `swd.cycles_per_bit` a period of SWCLK has; `..._ps`: both as a time; a probe without a
  network, so without this page, has it in its own log alone, the `swd: sampled ...` line of a `release_log` or
  `sanitize` image - the `release` image logs nothing), the probe's own speed as counts since its start (`loop.turns`,
  `rtt.passes`, `rtt.capped_passes`, `rtt.bytes`: two pages, divided by the difference of `probe.uptime_us`, give
  turns, passes and bytes a second - on a quiet log passes a second is how often a ring is looked at; a turn has as
  many passes as carried log, so the two counts differ under load), how the pump got on (`rtt.passes_by_time`: passes
  their 4 ms or - following one ring that fills fast - their 4 KiB buffer ended; `rtt.lists`, `rtt.lists_ended`: the
  lists of accesses a pass went out as
  and those the target ended early with a WAIT; `swd.clock_raises`: the debug clock set back to the session's
  after a halving), whether a client holds the pump (`rtt.held_back`: turns in which a pass was due and the stream
  had no room for one, because the clients have not acknowledged what it holds - the target's rings fill meanwhile;
  `stream.held_bytes`: what the stream holds unacknowledged now, of its 68 KiB in the release image, 104 KiB in
  the others), what the probe had to tell and
  could not (each 0 on a probe that lost nothing: `stream.blocks_lost`: a session's end or a loss told with no
  room in the stream - never log bytes, never a session's beginning, which waits for room; `stream.events_lost`:
  events that found the clients' queue full; `stream.orphaned_bytes`: what a kept place still held unacknowledged
  when it was dropped - an upper bound of what its client never got: a client that did not come back in time lost
  them, a printer that flashed and closed its old place for good had them and only had not acknowledged them, so
  this one grows by up to 60 kB a flash),
  every counter of the network stack (`net.`) and the W5500 driver (`drv.`), and what the stack's pools have and had in
  use at most since the start (`pool.packets`, `pool.packets_peak`: frames; `pool.arena_blocks`,
  `pool.arena_blocks_peak`: the 2 KiB blocks of the connections' rings) - read after a day's use, they say which of
  them is larger than it has to be. Core 1 asks core 0 for a `Status`
  answer through a mailbox at most once a second (`StatusMailbox`). One connection at a time, 1 KiB of request
  head, ten seconds. Unauthenticated: it shows, it changes nothing.

The search's answer and the page have a budget of 3.75 KiB of their own (`main.cpp`'s `static_assert`: the page is written
in pieces, its text is never held whole), beside one more TCP connection, listener and UDP socket among the stack's
buffers (`footprint<ProbeNetTraits>()`, about 127 of the 138 KiB of `ProbeNetTraits::ramBudget`).

## On USB

The board's USB port (full speed) is the probe's second way to its clients (`Kvasir_SDK/uc_log/src/uc_log/probe/Usb.hpp`
is what both ends know of it):

| | |
|---|---|
| ids | vendor 0x2e8a, product 0x0009 - placeholders (the Raspberry Pi vendor id, and a product id another Kvasir vendor bulk device uses as well), no product id is assigned to the probe yet; a probe is told from another device with them by interface 0's protocol byte |
| interface 0 | the control channel: vendor class 0xFF, bInterfaceProtocol 0x4B, bulk OUT 0x01, IN 0x81 |
| interface 1 | the stream channel: vendor class 0xFF, bInterfaceProtocol 0x6B, bulk OUT 0x02, IN 0x82 |
| interface 2 | CMSIS-DAP v2 for a debugger: vendor class 0xFF, bInterfaceProtocol 0, bulk OUT 0x03, IN 0x83, its string `Kvasir probe CMSIS-DAP` ("With a debugger" below) |
| packets | 64 bytes (full speed's largest bulk packet; RP2350 datasheet 12.7.3.7) |
| serial number | the same 32-bit number the Welcome carries (the chip id folded), as eight hexadecimal digits |
| Windows | MS OS 2.0 descriptors: WinUSB binds to all three interfaces without an INF |
| a session | SET_INTERFACE on interfaces 0 and 1, then the vendor request `open` (bmRequestType 0x41, bRequest 1, wIndex 0); while it lasts the host sends `alive` (bRequest 3) every second; it ends with `close` (bRequest 2), a bus reset, a new configuration, a suspend (the cable out), the next `open`, or 10 s without `alive` (a host killed with the cable in) |

A USB client is a session like a network one: it takes a slot of each Bridge where one is free - the four sessions are
shared between the network and USB - and is refused (interfaces 0 and 1 halted) when none is within a second. The probe
ends a session by halting these two once what it wrote has gone out (at most 2 s); a host that leaves an answer
unread for 10 s has its session ended. Two endpoint pairs: a stream the host does not read never holds up an answer.
USB costs about 4.2 KiB of RAM (rings 512 + 512 bytes for control, 2048 + 128 for the stream, 64 + 256 for CMSIS-DAP,
the IN packets' staging, the serial string; `UsbRam` in `rp2350/ApplicationConfig.hpp` adds up the stack's own sizes and
holds them below 5 KiB). Full speed carries at most 1,216,000 bytes/s of bulk data (19 packets of 64 bytes a 1 ms frame:
USB 2.0 specification Table 5-9). Measured with a target that logs without a pause: 460 KB/s without a loss from a target
ring of 4 KiB, 560 KB/s from one of 16 KiB; behind three hubs 265 KB/s.

On Linux the user needs access to the device. The rule file of the OpenOCD package gives it (`60-openocd.rules` matches
every product string with `CMSIS-DAP` in it, and the probe's has it for that reason). Without that package, a rule of one's
own, then plug the probe in again:

```
# /etc/udev/rules.d/60-kvasir-probe.rules
SUBSYSTEM=="usb", ATTR{product}=="Kvasir probe CMSIS-DAP", MODE="0660", TAG+="uaccess"
```

The
firmware logs through its own debug port (what its board hangs on, below): `just flash release_log`, `just log`.

## What a probe does for a client

- **Sessions**: up to four clients at once, every one an owner. The debug port is attached by the first that asks and
  let go when the last one detaches or leaves.
- **Memory**: reads, writes and word writes, several in one round trip.
- **The core**: halt, go, state, core registers, breakpoints cleared.
- **Resets**: `AIRCR.SYSRESETREQ` (optionally halted at the reset vector) with register writes before it; or the whole
  chip, by the reset line or over the two debug wires (the debug reset, the rescue), after which the debug port is
  brought up again. The core says whether a reset of the whole chip reached it (`noReset`: a line that is not wired).
  One that ends another client's flashing and did not reach the chip is made good by the flashing's own reset.
- **The reset flag**: `DHCSR.S_RESET_ST` is cleared by whoever reads the register, so the probe reads it in one place
  and keeps it for every session; a session's own read of `DHCSR` shows it once.
- **Raw**: debug-port and access-port transfers and bit sequences as they are.
- **The stream**: a second channel per client on which the probe tells what happens unasked - the core was reset, the
  target stopped answering, another client joined, attached, resets, left.
- **RTT**: the probe reads the target's log rings itself, as fast as its wires go, and tells their bytes on the
  stream of every client that opened RTT - the rings are read once, however many printers watch. A ring's read
  offset moves only past bytes the probe holds for its clients: a client that asked for every byte (every printer
  does) and is slow fills the probe's ring, then the target's: no other client gets more of the log until it reads
  on, and the target counts what it cannot log. One that takes nothing at all for 10 seconds (its program stopped, its
  PC hangs, the connection lives on) while another client reads is no longer waited for: its stream is closed, the
  others read on, and when it goes on it comes back by itself and is told how much went by it. The only client that
  reads is waited for however long. One that did not ask for every byte is passed and told how much went by. A boot that re-initialises the rings is seen by the image's RTT epoch and ends the session; a drain reads
  every ring whole and marks its end on the stream; a close is answered with the mark behind which nothing more is
  read. Bytes into the down rings go the other way.
- **A profile**: the program counter of one core or both (`DWT_PCSR`), sampled in bursts of 240 between the passes
  of the RTT pump, as fast as the wires go. Counted on the probe: a table of addresses is told every 100 ms (sooner
  when it fills) as blocks of address and count, which the client adds up; while the stream is slower than that,
  sampling waits, so every sample taken is in a count told, and the totals at the end say how many had no address
  (a halted core) and how many bursts the target did not answer. Or every sample in the order taken, a burst a
  block. One profile a probe; it ends by `ProfileStop`, after the time asked for, or with its client.
- **A wait**: a value of 1 to 8 bytes in the target, under a mask - changed, equal, not equal, below or above. The
  probe looks with every pass of its loop instead of the client asking over its connection, and answers when the
  value is as waited for or the time is over; its other clients are served meanwhile.
- **A place that outlives the connection**: a client that asked for every byte acknowledges on its stream channel
  what it has; what it has not stands in its place in the stream, named by a token, also when its connection is
  gone or it closed RTT. The next connection that names the token is handed that again, and what the probe read
  for other clients meanwhile. The probe reads the target only while a client is there. A place is dropped after
  ten minutes away - or sooner, once what it keeps leaves no room to read for the clients that are there: after five
  seconds where its client had closed RTT, after one where the connection just went (a printer between two sessions is
  back within a few tenths; one that was killed is not), at once where the client closed it for good.

- **Flashing**: `FlashBegin`, a `FlashPlan` for every 64 KiB unit of the image (the sectors' CRCs: the probe compares
  them on the target and answers which sectors it wants and how the unit is erased), a `FlashData` for every wanted
  sector, `FlashSync` until nothing is pending, a `FlashVerify` a unit (its SHA-256, computed by the target), the
  image's first sector last on its own, `FlashEnd`, then a `Reset`, from a client attached to core 0 (one on core 1 is
  refused `badRequest`: the routines run on core 0, and only core 0's `SYSRESETREQ` boots the image again). The probe
  resets the chip into a stub of its own and calls the boot ROM's flash routines there (kvasir_devices
  `targets/Rp2350Flash.hpp` says how and why); its engine (`core/Flasher.hpp`) erases a unit while the next is staged
  in the target's RAM, never waits for the chip inside a request, and keeps the commit order: whenever anything is
  written, the image's first sector is erased by the first call and programmed last, once every unit is verified - a
  flashing cut anywhere leaves no bootable half image. `FlashEnded` counts what was compared, erased and programmed,
  and names a fault. From the begin to the end the target is the flashing client's: the RTT pump
  reads nothing (it reads what the rings hold in front of the begin, and goes on behind the end), the waits look at
  nothing (one whose time runs out meanwhile is answered from its last look), a profile ends (its client gets the rest
  and its end), the other clients are told `flashBegin` and `flashEnd` (or `flashFailed`: something was written and
  not every unit and the first sector verified) on their streams and what they ask of the target is refused `busy` - `Status`, `Hello`, `Settings`, `RttClose`, `ProfileStop` and their `Detach` are answered. The
  flashing client may ask `FlashPlan`, `FlashData`, `FlashSync`, `FlashVerify`, `FlashEnd` and those five only. A
  `FlashBegin` that is refused, a flashing client that goes away in the middle (the loop's steps carry a call in
  flight to its end first), and a probe that restarts in the middle (an update committed by another client,
  an image on trial given up; a `Reboot` waits for the `FlashEnd`): the probe resets the chip through its watchdog
  (the image boots). For the routines the writer raises the target's clock as far as it can measure it safe and picks
  the flash clock from the QMI's sample windows as read back (`Rp2350Flash.hpp`, "The target's clock"); **every
  flashing ends in that chip reset**, which puts the clocks and the read mode back - behind a `FlashEnd` core 0 is held
  at its reset vector for the client's `Reset`, and a core is never let go on a raised clock. Where that reset could
  not be made (the target did not answer, the reset did not come) it stays owed: a `Reset` or `Go` of core 0 makes
  the chip's reset first or is refused, and while a client holds the target the probe tries it by itself every 2 s
  (`Service::owedRetry`). A probe that stopped in the middle of a flashing unasked (a panic, its watchdog, its supply)
  finds the target halted in the writer's stub at its next start and makes that reset, without a client; a core that is
  halted anywhere else it leaves alone, a target whose debug port nobody used since its power-up it does not wake, and
  a stuck one waits for the first client. Beside a debugger (CMSIS-DAP) the probe makes an owed reset only once that
  one sent nothing for 10 s, and only while core 0 is still halted in the writer's stub: a breakpoint is left alone. A
  flash part still busy with an erase that was cut is waited for; one that stays busy is refused `busy`, to be asked
  again. The part's JEDEC id decides what is sent to it beyond the ROM's own instructions
  and how fast it is read (`Rp2350Flash.hpp`, `partRows`; an unknown part: slowly). Every failure is repaired by what
  comes next: a call that failed (a lost link, a reset in a routine) by opening the writer again one clock rung lower
  and doing the unit again, once a flashing; a unit whose sums differ by its host's `FlashPlan` of it again; a target
  left half way by the next flashing. The writer waits for the target by the probe's clock (whatever the debug wire's
  clock does meanwhile), and every flash request has a deadline of 5 s on top. No request waits for the chip: each
  does one step of the engine at its start and its end (a call polled once, or the next one started), `FlashSync`
  steps for 100 ms at most, and the loop steps every turn between the requests (`Flasher.hpp`, `longestStep`; the
  firmware asserts that bound below its watchdog, which the Service lets the board feed between two requests of one
  turn of the loop and in front of the end of a flashing whose client left: `Platform::keepAlive`). The other
  clients' answers wait that long - longer than a printer waits
  for one (2 s) in that last case.

- **A chip locked by a debug key**: an `Attach` can carry the key (128 bits, OTP key 5 or 6 of an RP2350). The probe
  enters it through the RP-AP's `DBGKEY` right behind the debug port's power-up, before it reads a core (datasheet
  3.5.9.2), and holds the last key that opened the chip: entered again at every bring-up of the port after that (a
  reset by the line, a target that was gone), and once more when an attach finds the chip locked while its port stayed
  up. A chip whose core access port still says `CSW.DeviceEn` 0 ends the attach with `Failure::locked`: no key given,
  or not its key. A key that does not open the chip is not kept, and the one before goes back in at once: entering a
  key that does not match locks the chip (3.5.9.2), and a client with a wrong key would lock out the ones attached.
  The printer's `--debug_key_file` names the key (a Kvasir tree: `-DUC_LOG_DEBUG_KEY_FILE=<file>`).

First target: RP2350 (its debug port is dormant after power-up and is woken; one access port a core).

## Settings

What a probe keeps across its starts, read with `Settings` and written with `SettingsWrite` (both answered with the
stored settings and the ones it runs with):

| setting | | takes effect |
|---|---|---|
| `hostname` | its name on the network, `<hostname>.local` (mDNS) and the host name in its DHCP requests: a DNS label of 1 to 32 letters, digits and `-` | after a restart |
| `mode`, `address`, `prefix`, `gateway` | DHCP, or a fixed address: a host's address of a network of two hosts at least (prefix 1 to 30), a gateway of none (0.0.0.0) or of the same network | after a restart; on the board not yet (below) |
| `swdClockMost` | SWCLK never above it, whatever an `Attach` asks: what the wiring to the target takes | at once |
| `leaveStuck` | the probe never frees a target whose bus is stuck by a reset of its own, whoever is attached: it says that it left it (`FreeStep::leftAlone`). A client asks the same for itself with `Attach::leaveStuck` (`uc_log_printer --leave_stuck`) | at once |

A write is checked whole and refused with the field it does not take (`Failure::badSetting`, `Refusal::at` the
`SettingField`); a store that fails is `Failure::store`. Neither changes anything. A store that is empty or damaged
gives the defaults (`kvasir-probe-<serial>`, DHCP, the debug wire's fastest clock).

On the board the settings live in a cell store in the flash's last two sectors (`rp2350/BoardProduct.hpp`) and are
read in the Startup, before core 1 names itself on the network. The board applies the name and the SWD clock's bound;
its address stays DHCP until Kvasir::Net takes its IP configuration at run time - `SettingsState.running` says so.
`probe_sim --settings FILE` keeps them in a file, else in memory for one run; it applies every one.

`probe_config` reads them and sets the name:

```bash
probe_config --probe kvasir-probe-0a1b2c3d             # found by a search: what it runs with and has stored
probe_config --host 192.0.2.7 --name bench-a           # stored, the probe restarted, checked it came back with it
probe_config --usb any --name bench-a --no-reboot      # on USB (its serial number, or any); stored only
probe_config --host 192.0.2.7 --leave-stuck on         # a stuck target left as it is; off: freed by a reset
probe_config --host 192.0.2.7 --attach --speed-khz 1000  # the wire to the target: its DPIDR, CPUID and SWCLK reached
```

Exit codes: 0 done; 2 a wrong command line (a name longer than 32 characters too); 3 not reached, or the name refused;
4 back with another name; 5 not back within `--wait-s` (60); 6 `--attach` reached no target (nothing answers on
the wire, or the attach was refused). A search finds the probe by the new name
(`uc_log_probe_tool list`, or any slook speaker: the service `kvasir-probe.<name>`).

## Restart

`Reboot`: the probe answers, tells every client's stream (`ProbeRestart`, with the session that asked), lets the
answers and the streams' last blocks out, stays a quarter of a second more for the streams' readers, whose looks at the
target and waits it answers until then (all of it a second at most), lets the target go as a `Detach` does (the target
runs on) and starts again: every connection ends, its time begins at 0, the build is what it was. On the board through
the SDK's announced reset, so its next boot report says `planned`; `probe_sim` makes a new core on the same simulated
target.

## The probe's own firmware

A probe takes a new firmware over its control channel (the control port, or a USB session's control pipe), whatever
schema of the probe protocol it or its client speaks: the update has a protocol of its own beside the preamble
(`Kvasir_SDK/uc_log/src/uc_log/probe/Update.hpp`: aglio messages, each behind its length as 32 bits), outside the
schema hash. It is not fixed for good: its bytes are aglio's encoding of those messages, so they change when the
messages or aglio's encoding do - they did once, on 2026-12-04, when the update moved onto aglio. A probe whose
firmware speaks another update protocol than `probe_update` gets its next image through its J-Link (the partition
table and the image in one hex, below) or from the `probe_update` built with the firmware it runs; `probe_update`
says so (exit 3) when a probe of another schema sends no Hello of its protocol. The image goes in pieces of 4 KiB at most, each with its CRC-32 and in order, into the
place for an image that does not run; the commit names the CRC-32 of the whole image, and the probe reads the image
back and checks that it is one of its own firmware for its chip before it starts it - on trial. The new image is
kept once a client reached it (a preamble of the probe protocol, of any schema, or the update's own magic, on any
channel) and it showed that it works: a client's `Attach` was carried out, or it ran for half its trial time (30 s on
the board). One that no client reaches within its trial time (60 s), or that crashes or loses its supply before it is
kept, leaves the probe to the image before it; a client's `Reboot` starts it again, on trial. A kept image that fails
at every start - three failed runs in a row, the boot guard's limit - goes back to the image in the other place where
that one was kept once, and says so. The whole rule is the table in `core/Probe.hpp`. An update cut at any byte leaves
the running image as it was, and the next one begins at 0; one update at a time; the probe serves its other clients
meanwhile.

`-DPROBE_CRASH=panic|fault|hang|netHang` builds an image that crashes on purpose (`core/CrashTest.hpp`), to see on a board what this
section says and what a printer makes of a probe that goes away under it: once, 60 s after a start that follows no
failure, or with `-DPROBE_CRASH_LOOP=ON` 5 s after every start. On trial it behaves, so that it is kept; in a loop it ends
after six failures in a row, above the limit of three at which the probe goes back, so that it always takes an update again. Off by
default, and only in a build tree of its own.

The way back from a kept image that crashes is not shown on a board yet. It needs the older image whole in the other
place, and the RP2350 datasheet (5.1.17, step 5) says that the first 4 kB sector there is erased when the new image is
bought; the boot ROM's source erases it only where the new image's version is not the higher one. If it is erased, the
image that crashes runs on, and says so. To check: the old place's first sector, read back behind a buy.

```bash
probe_update --host 192.0.2.7 IMAGE.bin            # the probe's port 15373; the image file the build writes
probe_update --host 127.0.0.1:15373 --wait-s 120 image.bin
probe_update --usb any IMAGE.bin                    # on USB: the one there is, or its serial number (0A1B2C3D)
probe_update --usb any --look                       # what it runs, and whether it takes updates; nothing is sent
```

On USB the update goes over a session's control pipe, the same protocol; after the restart the probe is looked for on
USB again (it enumerates anew).

### After a wire change

A probe and its clients speak one schema of the probe protocol (`Wire.hpp`'s hash): a printer, `uc_log_probe_tool` or
`kvasir_bench.py` built from another uc_log than the probe's firmware is refused, and the refusal names the probe and
the command that ends it:

```
the probe speaks another schema of the probe protocol ... This probe: `just update usb:0A1B2C3D` in the checkout of
the probe's firmware builds its image from this uc_log and installs it
```

```bash
just update usb                 # the one probe on USB
just update usb:0A1B2C3D        # that one
just update host:192.0.2.7      # over the network (host:192.0.2.7:15373 with a port)
just update usb sanitize        # another variant than release
just update usb:0A1B2C3D usb:4D5E6F70 host:192.0.2.7      # one after the other
```

`just update` builds `probe_update` and `uc_log_probe_tool` (build/clang) and the firmware variant (build/firmware)
from this checkout - so from the uc_log it builds with, the one next to it - and sends the image
(`tools/update_probes.py`); the update's own protocol is outside the schema, so the old firmware takes it. At the end
every probe named is asked: the last line says that all run this image and speak one schema, or that not, with each
one's result above it. A probe that does not take the image does not keep it from the next; an image one probe fell
back from is not sent to the others. Printers that were running on the probe end with it: start them again
(`kvasir_bench.py cycle` or `printer start` does). The other way round - a probe newer than the tree's printer - is
ended by building the tree: its printer and `uc_log_probe_tool` come from the tree's own uc_log.

`probe_update` shows how far it is, then connects again until the probe answers, looks once a second until the image is
kept - half a minute on a board where nobody uses a target meanwhile - and reads its `Status` with the printer's client. Exit codes: 0 updated and kept; 1 the file cannot be read; 2 a wrong command
line; 3 not taken (the probe runs what it ran); 4 after the commit, the probe runs the image before it again; 5 after
the commit, it did not answer within `--wait-s` (90), or had the image on trial still. A commit whose reply does not come is no refusal: the probe may
have taken the image, so `probe_update` looks as after one answered ok (0 if the new image runs and is kept, 4 if the
one before runs - then whether the probe ever took the image is not known).

`probe_sim --build STAMP` starts with an image of that build stamp, `probe_sim --make-image FILE --build STAMP
[--image-bytes N]` writes an image the simulated probe takes, `--trial-ms N` sets its trial time and `--update-dead`
makes a new image never come up, so that the fall back shows; `--lose-commit-reply` loses the commit's reply on its way. `tests/update_e2e.py` (ctest `update_e2e`) runs both
programs that way.

On the board (`rp2350/BoardProduct.hpp`): the image goes into the other partition of an A/B pair (picotool's
partition table, `rp2350/partition_table.json` and `.bin`: A in sectors 2..255, B in 256..508, the settings in
510..511 - a flash of 2 MiB, the WIZnet board's; `just install` below), a sector at a time, is sealed as `picotool seal
--hash` seals with try-before-you-buy and a version one above the running image's, started with a flash update boot
and kept with `explicit_buy` - the blocks of test_examples' `199_tbyb_ab_update`. Without the partition table the
probe refuses an update (`unsupported`).

### A new probe

A board gets the firmware through its own debug port, once - from a J-Link, or from another Kvasir probe:

```bash
just set-probe usb:0A1B2C3D     # the board hangs on that probe; on a J-Link: just probe=<nickname or serial> install usb
just install usb                # written, then the new probe itself asked: on its own USB, or at host:<address>
```

`just install` (`tools/install_probe.py`) writes the partition table, the image in slot A, and blanks slot B's first
sector - an image an update left there can have the higher version, and the boot ROM would take that one. The settings
stay. Then it asks the new probe on the way named until it answers (60 s): the last line says that it runs this image
and takes updates, or what is wrong. Which probe the board is, it reads from the chip through the debug port before it
writes: the serial number is made of the chip's id. So `usb` means this board however many probes are on USB, a
`usb:<serial>` of another board is refused before anything is written, and another probe that answers at the address -
the one that wrote, say, which runs the same image - is not taken for it. `just flash [variant]` is the same without
the question, for a board whose own USB or network is not reachable from here.

On a Kvasir probe that is on USB, `just flash` and `just install` need that probe for themselves: one program at a time
holds it, so a running `just log` is ended first (else: `NOT WRITTEN`, and above it that another program has it open).

**What still writes the image alone** where a firmware usually goes, over the partition table - the probe runs, and
refuses every update from then on:

- the tree's own targets `flash_<variant>`; no recipe here uses them;
- in the printer's window (`just log`) the keys `f` (Flash) and `F` (Build + flash), buttons of its Build page too: they
  write the tree's `<variant>_flash.hex`, and nothing asks. End the log and use `just flash`;
- `kvasir_bench.py flash` and `cycle` on this tree, but only with `--confirm` (`.kvasir_bench.json`).

`just install` puts it right again.

Shown on the board (2026-12-03, sanitize and release_log images of 318 KB):

- the partition table and an image in A installed through a J-Link (a hex file laid out as `just install` lays it, made
  by another script); not tried on a board: the recipe itself, an installation through another Kvasir probe,
  picotool's way;
- settings written and the probe restarted (by `probe_config`, over TCP and over USB): the new name on mDNS, in a
  search's answer and on the page; the boot report `planned`;
- an update kept A -> B and B -> A: probe_update exits 0, `Status` names the slot, a reset after it keeps it;
- the same over USB (`--usb any`): A -> B, B -> A, release_log and back, a cut at 50 % then a full one;
- 10 updates in a row without a printer, USB and TCP in turn: every Commit answered;
- an update not kept (no client after the Commit): the planned fall back after the trial's 60 s, the image before runs;
  a second update after it goes through;
- an update cut in the middle (probe_update killed at 50 %): the probe runs on, the next one goes through;
- an update cut right after `commit sent` (10 times): the new slot runs every time;
- damaged settings, written through the J-Link: the newest cell damaged - the probe runs with the one before it (on USB,
  TCP, mDNS and slook); one byte damaged in every cell (23) - the defaults; a name set after it is stored and kept;
- the log tells an update's story by itself: `update: N bytes into slot S`, `restart: an update, into slot S on trial`,
  `boot: slot S ..., a flash update boot, on trial`, then `update: slot S bought` - or 60 s later `restart: fall back`
  and the slot before it again;
- `--host` with an IPv6 address: the probe's link-local address whole (`fe80::...%enp6s0f1`) and in brackets with
  the port;
- a restart of its own keeps the Ethernet link (the W5500 not reset, `startWarm`): the host's link never goes down, TCP
  back ~2 s after the request; a reset from outside still resets the W5500;
- an image of another firmware (random bytes): refused at the Commit, nothing changed;
- the Commit's time in a sanitize image (359 KB), step by step, both hashes still in software: read back 1.0 s, check
  0.65 s, hash 1.9 s, seal 0.1 s, walk 2.0 s; release_log commits the same image in 1.75-2.0 s in all; the data phase
  ~6 s. The hash cost 5 us a byte in sanitize: 5.4 s for an image that fills the slot (1 039 992 B, measured; its Commit
  13.8 s in all). The seal's hash and the walk's run on the chip's SHA-256 block now (BoardProduct's `Sha`): their time
  is not measured yet. Without a digest from the block (its lock held, no answer) the seal or the walk is made once more
  in software, with a warning in the log; a refused walk says what it found. The watchdog is fed between the steps and after every 4 KiB hashed (FlashSlot's `Feed`).

Not shown yet: a `Reboot` seen by a second printer's stream; core 0's stack during a Commit; the network's pause for a
sector's erase and program.

## Build and test

```bash
just            # configure build/clang, build, run the tests
just test gcc
just sim        # probe_sim on the probe's ports, 127.0.0.1

just build      # the firmware, release, in build/firmware
just build-all  # its four variants, warning-free
```

By hand: `cmake -S tests -B build/clang -G Ninja && cmake --build build/clang && ctest --test-dir build/clang`.
Kvasir_SDK (with uc_log), kvasir_devices and aglio are taken from the checkouts next to this one, else fetched.
`-DKVASIR_PROBE_PRINTER_TESTS=OFF` leaves out what needs uc_log's host build (Boost.Asio, fmt): the tests that talk to
`probe_sim` with the printer's client, and `probe_update` itself.

## A firmware tree on the probe

A Kvasir firmware tree says which debug probe its board is on, once, in its CMake cache - `KVASIR_DEBUG_PROBE` (Kvasir_SDK
`cmake/probe.cmake`), empty for a J-Link:

| `KVASIR_DEBUG_PROBE` | the probe |
|---|---|
| `usb` | the one on USB |
| `usb:0A1B2C3D` | the one on USB with that serial number |
| `net` | the one a search on the network finds |
| `net:bench` | the one a search finds under that name or serial number |
| `host:192.0.2.7` | the one at that address (`host:192.0.2.7:15373` with a port) |

```bash
cmake -DKVASIR_DEBUG_PROBE=usb build        # or, in a repository with the usual justfile: just set-probe usb
cmake --build build --target flash_release_log    # through the tree's running printer, else uc_log_probe_tool
cmake --build build --target reset
cmake --build build --target log_release_log      # the printer, on the probe
python3 Kvasir_SDK/tools/kvasir_bench.py cycle build release_log   # build, flash, and a printer that stays
```

Every target's `<target>.printer_args` then carries `--backend probe` and the way to the probe, and the tools read it
from there: `kvasir_bench.py` (every command; `--debug-probe usb|...|jlink` for one run on another probe, `status`
lists the probes on USB and on the network with the printers on each), `kvasir_test.py`, and the firmware
repositories' `devcycle.sh` / `readlog.sh`. `uc_log_probe_tool` (uc_log `host/probe_tool.cpp`, built beside the
printer) is the one-shot client behind the targets: `list`, `status`, `attach`, `halt`, `go`, `reset [--line]`,
`flash`, `verify`, `erase`, `dump`, `read`, `write`, with `--args_file <target>.printer_args` or `--host` / `--usb_probe`. `tests/tool_e2e.py` and
`tests/bench_e2e.py` (ctest `tool_e2e`, `bench_e2e`) run both on `probe_sim`.

A probe takes four clients on the network, and one program at a time on USB: a tree on `usb` has one printer, and
`kvasir_bench.py cycle` ends a headless printer of another target of that probe before it starts its own (a printer
with a window is not ended: the cycle is refused and says which).

## With a debugger

OpenOCD, pyOCD and probe-rs take the probe for a CMSIS-DAP v2 probe, on USB (interface 2) or, OpenOCD only, over the
network (TCP 4441). A printer may stay on the same target: a debugger is one more client, one on each way.

```bash
# on USB; `adapter serial` where there are several probes
openocd -c "adapter driver cmsis-dap" -c "cmsis-dap backend usb_bulk" -c "adapter serial 0A1B2C3D" \
        -c "adapter speed 10000" -f target/rp2350.cfg
# over the network; the port has to be named, OpenOCD's own default for it does not work
openocd -c "adapter driver cmsis-dap" -c "cmsis-dap backend tcp" -c "cmsis-dap tcp host 192.0.2.7" \
        -c "cmsis-dap tcp port 4441" -c "adapter speed 10000" -f target/rp2350.cfg
openocd ... -c "program image.elf verify reset exit"      # either way
pyocd commander -t rp2350 -u 0A1B2C3D
probe-rs download --chip RP235x --verify image.elf
```

- **OpenOCD** has to be newer than 0.12.0, which has neither `target/rp2350.cfg` nor the TCP backend
  (`tests/openocd_build.sh` builds one). GDB goes through its port 3333 as with any probe.
- While a debugger works, the probe leaves a target whose bus is stuck to it, and writes no debug enable of its own. Ten
  seconds behind its last command it looks after the target again; a core at a breakpoint is left alone.
- Not working: `connect_assert_srst` on an RP2350 (its RUN line resets the debug port too). `probe-rs reset` leaves the
  target's debug port stuck; the probe frees it with a reset of the chip once probe-rs has gone.
- `tests/openocd_e2e.py` runs OpenOCD on `probe_sim --dap-port N`, over TCP and without a flashing.

## Trying the printer on it

```bash
just sim --port 0 --ports-file /tmp/ports --firmware /tmp/sim &     # any free pair of ports, written to the file
uc_log_printer --backend probe --host 127.0.0.1:$(cut -d' ' -f1 /tmp/ports) --device RP2350_M33_0 --speed 25000 \
    --build_command true --map_file /tmp/sim/sim.map --hex_file /tmp/sim/sim.hex \
    --string_constants_file /tmp/sim/sim_string_constants.json
```

`--firmware DIR`: the simulated target runs a firmware that logs a numbered line every `--period-ms` (100) into real
RTT rings, and `DIR` gets the map, the string catalog and the image file a printer reads that log with. `--lines N`
ends it after N lines, `--boot-every N` resets the target after every N lines, `--cut-every N` cuts every connection
after every N lines. `tests/printer_e2e.py` (ctest `printer_e2e`) runs the printer this way and reads its log files:
every line once and in order, across resets, cut connections and a printer that is killed. With `--steered`, `build` on
the standard input builds that firmware anew: `DIR` gets the next build's files (another build id, the control block
elsewhere, another text for the line), the target keeps the image it has; `flash` flashes them as a tool beside the
printer does.

`--flash`: core 0's access port reaches a simulated RP2350 with its boot ROM and 2 MiB of flash, which a client
flashes; with `--firmware` the log is in that chip's RAM and the firmware boots again once the chip runs its image after
a reset. `--flash-chip ID`: the flash part's JEDEC id, six hex digits (`ef4016`: a W25Q32JV with its row's size and
times; an id without a row: a part flashed by sectors). `--chip-id ID`: the chip's own id, 16 hex digits - what the
serial number of a probe on that chip is made of. `--fail-stage`: one sector staged in the target's RAM arrives
corrupt at both of the probe's writes, once (`Failure::corrupt`; the host sends it again). `--build-at-write-call N`:
the firmware is built anew at the start of the n-th erase or program call, under the client that flashes it.

`--discovery-port N` answers a search on that UDP port of 127.0.0.1 (no group is joined: a client asks the address),
`--page-port N` serves the diagnostics page (0: any free port, printed), `--debug-key-file FILE` locks the simulated
chip with the key in FILE (the printer's format) until an `Attach` enters it:

```bash
echo 0x000102030405060708090a0b0c0d0e0f > /tmp/key
just sim --port 0 --ports-file /tmp/ports --page-port 8080 --debug-key-file /tmp/key &
curl http://127.0.0.1:8080/status
uc_log_printer --backend probe --host 127.0.0.1:$(cut -d' ' -f1 /tmp/ports) --debug_key_file /tmp/key ...
```

Without `--firmware` the target runs nothing: the printer connects, attaches, finds no RTT control block and waits for
one. Memory written through the control socket stays written; `halt`, `go`, registers and `reset` work.

The simulated probe's time is the machine's clock: a wait's time, a profile's duration and the reset line's low time
last what they say. With `--steered` a test moves it on: `pass N` on the standard input lets N ms go by at once, and the
answer on the standard output says how many lines the firmware has logged, how many bytes of them are unread and
whether it waits for a reader. Its simulated cores hand out a program counter that moves by an instruction with every sample,
so a profile of it counts every address once. (In the host tests time is a counter instead - the same run every
time.)

## License

[MIT](LICENSE) © Dominic Poeschko
