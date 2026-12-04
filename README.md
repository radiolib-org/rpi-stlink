# rpi-stlink

Utility for emulating an ST-Link using Raspberry Pi GPIO pins. Originally created as support for the [RadioHAT](https://github.com/radiolib-org/RadioHAT) WioE5 card, but released separately as a generically useful tool.

Compatible with OpenOCD's ST-Link driver. The emulated adapter is exposed through one of two front-ends:

* **USB gadget** (default) — the Pi presents itself as an ST-Link V2 USB device (VID `0x0483` / PID `0x3748`) built with FunctionFS, so a host running OpenOCD sees a normal ST-Link.
* **TCP server** — serves the ST-Link *stlink-server* protocol on `127.0.0.1`, so OpenOCD can be pointed at it with `st-link backend tcp`. This lets the whole debug stack run on the Pi itself with no USB cable.

The SWD link is bit-banged over GPIO using [lgpio](https://github.com/joan2937/lg). Only SWD is supported; JTAG is rejected.

## Dependencies

* cmake >= 3.18
* lgpio: https://github.com/joan2937/lg
* dtc (device-tree-compiler) — only for USB gadget mode, to build the
  DWC2 peripheral-mode overlay at build time.

## Structure

* `build` - build output, gitignored
* `src` - source files
* `scripts` - build scripts

## Usage

To build, run `./scripts/build.sh`. The emulation is not started automatically (to avoid colliding with GPIOs in use); run it manually instead.

### USB gadget mode

    sudo ./build/rpi-stlink [swdio swclk rst]

The default pins `24 25 18` match the RadioHAT WioE5 card (SWDIO=24, SWCLK=25, nRST=18).

Requires root (configfs gadget + FunctionFS mount + GPIO). The Pi's USB data
port must be connected to a host running OpenOCD; the host sees a normal
ST-Link V2 (`0483:3748`).

On a Raspberry Pi the USB controller defaults to host/OTG mode. For gadget
operation the DWC2 peripheral-mode device-tree overlay must be active. The
build compiles `scripts/dwc2-periph.dts` to `build/dwc2-periph.dtbo`, and
the program applies it at runtime through configfs when it starts — `/boot`
is never modified. The overlay is lost on reboot and re-applied
automatically on the next start.

### TCP mode

    ./build/rpi-stlink -t [port]

Listens on `127.0.0.1:7184` (default port). Point OpenOCD at it:

    adapter driver st-link
    st-link backend tcp
    transport select swd
    source [find target/stm32wlx.cfg]

## Known limitations

* SWD transport only; JTAG is not implemented.
* Bit-banging through lgpio tops out at a few hundred kHz.
* A single client (USB host or TCP peer) may use the adapter at a time.
* The target must be powered with its debug interface active. A faulty bus
  access can latch the target's SWD port; power-cycle the target to recover.
* The USB gadget front end is exercised less than the TCP one; if a host
  does not enumerate the device, check `dmesg` on both sides and that the
  DWC2 overlay is active (`ls /sys/class/udc`).
