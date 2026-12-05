# AGENTS.md

Guidance for AI coding agents working in this repository.

## What this is

rpi-stlink emulates an ST-Link V2 debug adapter by bit-banging SWD over
Raspberry Pi GPIO (lgpio). To OpenOCD it is a physical ST-Link V2 —
VID 0x0483, PID 0x3748, firmware V2J28 — but it is served as a TCP
server speaking ST's *stlink-server* protocol on 127.0.0.1:7184, so the
whole debug stack runs on the Pi (`st-link backend tcp`, no USB, no host
machine).

SWD only; JTAG entry is explicitly rejected. Originally built for the
RadioHAT WioE5 card (STM32WLE5JC), kept generically useful.

## Build / run / verify

* Build: `./scripts/build.sh` (cmake >= 3.18, lgpio, pthread). Must stay
  warning-free under `-Wall -Wextra`.
* Run: `./build/rpi-stlink [-p port] [<swdio> <swclk> <rst>]` — defaults
  port 7184, pins 24/25/18 (WioE5). Only one instance can own the GPIOs;
  stop stale servers first (`pkill -x rpi-stlink` — never `pkill -f`,
  it also matches your own shell).
* End-to-end verification: `./example/read.sh` (server running, target
  powered). It drives OpenOCD to read CPUID, DBGMCU_IDCODE, the flash
  vector table and SRAM.
* Tracing: `RPI_STLINK_TRACE=1 ./build/rpi-stlink` logs every SWD
  transaction and TCP command.

## Layout

| Path          | Role                                                        |
|---------------|-------------------------------------------------------------|
| `src/main.c`  | CLI, startup, SIGPIPE ignore                                |
| `src/tcp.c`   | stlink-server TCP front end (framing, device list, dispatch)|
| `src/stlink.c`| ST-Link V2 command processor (opcodes in the defines block) |
| `src/swd.c`   | SWD bit-bang engine: timing, transactions, retries, DP/AP   |
| `example/`    | OpenOCD config + demo read script                           |

One client may use the adapter at a time; command processing is
serialized behind a mutex.

## Lessons that cost real debugging time

Read these before modifying `swd.c` or `stlink.c`. Each one was a live
bug: the code looks correct without the context, and violations show up
as silent stale data or a latched target, never as a crash.

### SWD / DAP target behaviour (verified on STM32WLE5)

1. **Every AP read is posted — flush RDBUFF at the lowest level.** The
   data phase of an AP read transaction carries the *previous* result;
   the current value lands in DP RDBUFF when the access completes.
   `swd_ap_read()` therefore flushes with a RDBUFF read for **all** AP
   registers (IDR, CFG, CSW, TAR, DRW, BD0-3 — not just DRW). Flushing
   only at caller level or special-casing registers produced shifted
   values: an AP scan once misidentified the memory AP as AP1 when it
   was really AP0. This mirrors what real ST-Link firmware does
   internally (ARM IHI0031 / forum answer ka16363).

2. **Never read DP RDBUFF while an AP write is in flight** — that is a
   hard hang (the port goes silent; recovery may need a re-ENTER or a
   target power-cycle). The barrier is a plain CTRL/STAT read
   (`swd_posted_sync()`), used after every AP write and after SELECT
   writes before AP accesses. A RDBUFF read after an AP *read* is the
   safe flush pattern.

3. **CTRL/STAT writes can wedge the port**: a write that receives WAIT
   can leave the DP deferring or faulting every later transaction. Two
   defences, both needed:
   * `dp_power_up()` skips the CTRL/STAT write entirely when the power
     domain ACKs are already set.
   * `swd_xfer()` recovery on any non-OK ack: back off, **IDCODE read
     first** (it re-arms the DP — an ABORT sent immediately after a bad
     ack gets no response at all), then ABORT (clears sticky errors and
     pending AP state), then retry. Up to 20 attempts.

4. **Always clock the complete fixed-length frame** regardless of the
   ACK received — truncating frames on WAIT/FAULT desynchronises the
   port.

5. GPIO/timing: SWDIO is open-drain + pull-up and must be claimed with
   initial level 0 (lgpio applies the bias only on the value==0 claim
   path). The target drives SWDIO on CLK falling edges, so `bit_in()`
   samples after a settle delay inside the CLK-low phase. Effective
   speed is fixed at ~100 kHz; `SWD_SET_FREQ` is accepted and ignored —
   OpenOCD's reported "clock speed" is cosmetic.

### stlink-server / OpenOCD protocol facts

* V2J28 (version word 0x2700) puts OpenOCD in **dapdirect mode**: no CSW
  offload; all DAP access goes through READ_DAP_REG (`F2 45`) /
  WRITE_DAP_REG (`F2 46`), where DP accesses use port magic 0xFFFF and
  AP accesses carry the AP number as the port. OpenOCD drives CSW/TAR/DRW
  itself. The bulk MEM_READ_32 (`F2 07`) path exists only for OpenOCD's
  CPUID probe — and it must answer with exactly `len` bytes even on
  failure (zero-filled, status via GETLASTRWSTATUS) because the host
  reads a fixed byte count.
* ENTER SWD (`F2 30 A3`) returns STATUS_OK even when the link is not
  established yet — real firmware behaves this way, and OpenOCD asserts
  SRST before ENTER, so faulting there breaks connect-under-reset.
  ENTER JTAG returns FAULT (unsupported).
* Two status spaces: stlink-level STATUS_OK=0x80 / STATUS_FAULT=0x81,
  versus TCP-layer SS_OK=0x00000001. Never mix them up.
* Framing: GET_DEV_INFO replies with 45 bytes (status u32 @0,
  serial[32] @8, vid u16 @40, pid u16 @42, used @44 — packed layout).
  SEND_USB_CMD carries a 32-byte header (connect_id @4, 16-byte stlink
  command @8, direction @24: 0=write / 1=read / 3=trace, size LE32 @28)
  followed by the write payload. GET_NB_DEV and GET_SERVER_VERSION
  reply *without* a status prefix.
* The OpenOCD config **must** contain `st-link vid_pid 0x0483 0x3748`;
  without it the driver has an empty ID list and refuses to open.
* The server must survive client disconnects: `MSG_NOSIGNAL` on send +
  `signal(SIGPIPE, SIG_IGN)`. OpenOCD's shutdown sequence (CLOSE_DEV →
  GET_NB_DEV → REFRESH_DEVICE_LIST) would otherwise kill it with
  SIGPIPE.
* Version flags are monotonic in the firmware version (J22+ ⇒
  SWD_SET_FREQ, J24+ ⇒ DAP_REG): you cannot advertise dapdirect without
  the speed-set flag, so do not try to silence speed-negotiation
  messages by downgrading the reported firmware.

### OpenOCD-side quirks (not our bugs)

* The ST-Link V2 driver only supports fixed SWD steps (4000, 1800, 1200,
  950, 480, 240, 125, 100, 50, 25, 15, 5 kHz). A target config asking
  for anything else produces the harmless INFO
  "Unable to match requested speed X kHz, using Y kHz" (stm32wlx.cfg
  asks for 500). To silence it, set `adapter speed` to a table value
  **after** the `source target/...` line — target configs set speed
  while being sourced, so anything earlier gets overridden.
* OpenOCD evaluates `-c` strings as Jim Tcl: echo messages starting
  with `---` or containing bare `(…)` must be one double-quoted string
  or the command aborts.
* A target whose flash reads 0x00000000 and whose core reports
  lockup/double-fault may simply be in that *state* (no valid
  firmware). Prove the transport first with CPUID/DBGMCU/SRAM reads
  before suspecting the adapter.

## Debugging workflow

* Trace ACK legend: 1=OK, 2=WAIT (busy/posted), 4=FAULT, 7=junk (line
  dead / DP not responding).
* Isolate with raw Python TCP probes to 127.0.0.1:7184 (hand-rolled
  stlink-server frames) before blaming OpenOCD — they separate adapter
  bugs, OpenOCD behaviour and target state.
* Steady-state SWD reads must be 100% reliable (loop-test reads and
  count deviations). Transient WAIT/FAULT/junk acks during target
  reset or lockup windows are expected and are handled by the
  `swd_xfer` recovery — do not "fix" them by loosening timing.
* Reference target (RadioHAT WioE5): DPIDR 0x6BA02477; memory AP is
  **AP0** (IDR 0x24770011, AHB3 class); AP1 also reads AHB3-class
  (0x84770001); AP2+ read 0. OpenOCD picks the first AHB3 match (AP0).
* Authoritative protocol references, when an OpenOCD checkout is around
  (e.g. `~/repos/openocd`): `src/jtag/drivers/stlink_usb.c` (driver
  side, incl. the speed map) and `src/target/arm_adi_v5.{h,c}` (register
  maps and DAP scan logic).

## Conventions

* C11, zero warnings under `-Wall -Wextra`.
* Indentation: tabs in `main.c`/`stlink.c`/`tcp.c`, 4 spaces in `swd.c`
  — match the file you are editing.
* No test suite; verification = clean build + `./example/read.sh` +
  trace inspection (plus ad-hoc probes for SWD-level questions).
* Commits go straight to `main`. Keep example configs and scripts
  concise — the repo owner trims verbose explanatory comments.
* `build/` is gitignored; never commit artifacts.