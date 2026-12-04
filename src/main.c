/*
 * rpi-stlink — emulate an ST-Link V2 debug adapter using Raspberry Pi GPIO.
 *
 * Usage:
 *   rpi-stlink [<swdio> <swclk> <rst>]     USB gadget mode (default pins:
 *                                          RadioHAT WioE5: 24 25 18)
 *   rpi-stlink -t [<port>]                 TCP mode (stlink-server protocol,
 *                                          default port 7184)
 *
 * USB mode presents the Pi as an ST-Link V2 USB device (VID 0x0483 /
 * PID 0x3748) via FunctionFS; OpenOCD's `adapter driver st-link` finds it.
 * TCP mode serves OpenOCD's `st-link backend tcp` on 127.0.0.1 so the whole
 * debug stack runs on this Pi with no USB cable.
 */
#include "swd.h"
#include "stlink.h"
#include "usb.h"
#include "tcp.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define DEFAULT_SWDI 24
#define DEFAULT_SWCLK 25
#define DEFAULT_RST 18
#define DEFAULT_TCP_PORT 7184

static void usage(const char *prog)
{
	fprintf(stderr,
		"Usage:\n"
		"  %s [<swdio> <swclk> <rst>]   USB gadget mode\n"
		"  %s -t [<port>]               TCP mode (stlink-server)\n"
		"\n"
		"Defaults: swdio=%d swclk=%d rst=%d (RadioHAT WioE5), port=%d\n",
		prog, prog, DEFAULT_SWDI, DEFAULT_SWCLK, DEFAULT_RST,
		DEFAULT_TCP_PORT);
}

int main(int argc, char **argv)
{
	int tcp_mode = 0;
	int port = DEFAULT_TCP_PORT;
	int swdio = DEFAULT_SWDI, swclk = DEFAULT_SWCLK, rst = DEFAULT_RST;

	if (argc > 1 && strcmp(argv[1], "-h") == 0) {
		usage(argv[0]);
		return 0;
	}

	if (argc > 1 && strcmp(argv[1], "-t") == 0) {
		tcp_mode = 1;
		if (argc > 2)
			port = atoi(argv[2]);
		if (port <= 0 || port > 65535) {
			fprintf(stderr, "rpi-stlink: invalid port\n");
			return 1;
		}
	} else {
		if (argc > 4) {
			usage(argv[0]);
			return 1;
		}
		if (argc > 1) swdio = atoi(argv[1]);
		if (argc > 2) swclk = atoi(argv[2]);
		if (argc > 3) rst = atoi(argv[3]);
	}

	if (swd_init(swdio, swclk, rst)) {
		fprintf(stderr, "rpi-stlink: GPIO init failed\n");
		return 1;
	}

	if (tcp_mode) {
		tcp_server_run(port);
	} else {
		usb_gadget_run();
	}

	swd_deinit();
	return 0;
}
