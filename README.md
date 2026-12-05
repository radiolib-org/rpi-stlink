# rpi-stlink

Utility for emulating an ST-Link using Raspberry Pi GPIO pins. Originally created as support for the [RadioHAT](https://github.com/radiolib-org/RadioHAT) WioE5 card, but released separately as a generically useful tool.

Compatible with OpenOCD's ST-Link driver. The emulated adapter is exposed as a TCP server speaking the ST-Link *stlink-server* protocol on `127.0.0.1`, so OpenOCD can be pointed at it with `st-link backend tcp` and the whole debug stack runs on the Pi itself — no USB cable, no host machine.

The SWD link is bit-banged over GPIO using [lgpio](https://github.com/joan2937/lg). Only SWD is supported; JTAG is rejected.

## Dependencies

* cmake >= 3.18
* lgpio: https://github.com/joan2937/lg

## Structure

* `build` - build output, gitignored
* `src` - source files
* `scripts` - build scripts
* `example` - OpenOCD config + demo script

## Usage

To build, run `./scripts/build.sh`. The emulation is not started automatically (to avoid colliding with GPIOs in use); run it manually instead:

    ./build/rpi-stlink [-p port] [<swdio> <swclk> <rst>]

Defaults: port `7184`, pins `24 25 18` — matching the RadioHAT WioE5 card (SWDIO=24, SWCLK=25, nRST=18).

Point OpenOCD at it:

    adapter driver st-link
    st-link vid_pid 0x0483 0x3748
    st-link backend tcp
    transport select swd
    source [find target/stm32wlx.cfg] # or whatever target you have

A ready-made config lives in `example/openocd.cfg`; the
helper script `example/read.sh` runs it and reads the CPUID, the
DBGMCU device ID, the flash vector table and SRAM:

    ./build/rpi-stlink            # in one terminal
    ./example/read.sh     # in another

Set `RPI_STLINK_TRACE=1` in the environment for verbose per-transaction logging.

## Known limitations

* Target voltage will always read as 3.3V due to lack of built-in ADC on Raspberry Pi
* SWD transport only; JTAG is not implemented.
* Bit-banging through lgpio tops out at a few hundred kHz.
* One client may use the adapter at a time.
* The target must be powered with its debug interface active. A faulty bus access can latch the target's SWD port; power-cycle the target to recover.
