# rpi-stlink
Utility for emulating ST-Link using Raspberry PI GPIO pins. Originally created as support for [RadioHAT](https://github.com/radiolib-org/RadioHAT) WioE5 card, but released separately as a generically useful.

Compatible with OpenOCD's STLink driver - after starting the program, it shows up as emulated USB device.

## Dependencies

* cmake >= 3.18
* lgpio: https://github.com/joan2937/lg

## Structure

* `build` - build output, gitignored
* `src` - source files
* `scripts` - build scripts

## Usage

To build, run `./scripts/build.sh`. The emulation is not started automatically to prevent colission with GPIOs in use; instead, run `./build/rpi-stlink <swdio> <swclk> <rst>` manually. Default pin values correspond to RadioHAT WioE5 card.

## Known limitations

TBD
