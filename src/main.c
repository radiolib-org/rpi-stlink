/*
 * rpi-stlink — emulate an ST-Link V2 debug adapter using Raspberry Pi GPIO.
 *
 * Usage:
 *   rpi-stlink [-p port] [<swdio> <swclk> <rst>]
 *
 * Serves OpenOCD's `st-link backend tcp` (stlink-server protocol) on
 * 127.0.0.1 so the whole debug stack runs on this Pi with no USB cable.
 */
#include "swd.h"
#include "stlink.h"
#include "tcp.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>

#define DEFAULT_SWDI 24
#define DEFAULT_SWCLK 25
#define DEFAULT_RST 18
#define DEFAULT_TCP_PORT 7184

static void usage(const char *prog)
{
	fprintf(stderr,
		"Usage:\n"
		"  %s [-p port] [<swdio> <swclk> <rst>]\n"
		"\n"
		"Defaults: port=%d, swdio=%d swclk=%d rst=%d (RadioHAT WioE5)\n",
		prog, DEFAULT_TCP_PORT, DEFAULT_SWDI, DEFAULT_SWCLK,
		DEFAULT_RST);
}

int main(int argc, char **argv)
{
	int port = DEFAULT_TCP_PORT;
	int swdio = DEFAULT_SWDI, swclk = DEFAULT_SWCLK, rst = DEFAULT_RST;
	int pos = 1;

	/* A client disconnecting must never kill the server: writes to a closed
	 * socket would otherwise raise SIGPIPE (default action: terminate). */
	signal(SIGPIPE, SIG_IGN);

	if (argc > pos && strcmp(argv[pos], "-h") == 0) {
		usage(argv[0]);
		return 0;
	}

	/* Optional port flag; the positional arguments are always pins. */
	if (argc > pos + 1 && strcmp(argv[pos], "-p") == 0) {
		port = atoi(argv[pos + 1]);
		pos += 2;
	}

	if (argc - pos > 3) {
		usage(argv[0]);
		return 1;
	}
	if (argc > pos)     swdio = atoi(argv[pos]);
	if (argc > pos + 1) swclk = atoi(argv[pos + 1]);
	if (argc > pos + 2) rst   = atoi(argv[pos + 2]);

	if (port <= 0 || port > 65535) {
		fprintf(stderr, "rpi-stlink: invalid port\n");
		return 1;
	}

	if (swd_init(swdio, swclk, rst)) {
		fprintf(stderr, "rpi-stlink: GPIO init failed\n");
		return 1;
	}

	tcp_server_run(port);

	swd_deinit();
	return 0;
}