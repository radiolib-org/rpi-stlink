/*
 * rpi-stlink — TCP front end (see tcp.h).
 */
#include "tcp.h"
#include "stlink.h"

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

/* stlink-server protocol constants */
#define TCP_CMD_REFRESH_DEVICE_LIST 0x00
#define TCP_CMD_GET_NB_DEV          0x01
#define TCP_CMD_GET_DEV_INFO        0x02
#define TCP_CMD_OPEN_DEV            0x03
#define TCP_CMD_CLOSE_DEV           0x04
#define TCP_CMD_SEND_USB_CMD        0x05
#define TCP_CMD_GET_SERVER_VERSION  0x06

#define TCP_SS_OK                   0x00000001u
#define TCP_SS_BAD_PARAMETER        0x00001002u
#define TCP_SS_OPEN_ERR             0x00001003u
#define TCP_SS_CMD_NOT_AVAILABLE    0x00001053u

#define SERIAL_LEN                  32
#define STLINK_VID                  0x0483
#define STLINK_PID                  0x3748

/* directions in the SEND_USB_CMD header (byte 24).
 * These are the stlink-server request codes (STLINK_TCP_REQUEST_*),
 * NOT the USB endpoint addresses. */
#define DIR_WRITE                   0x00
#define DIR_READ                    0x01
#define DIR_TRACE                   0x03

static const char g_serial[SERIAL_LEN + 1] = "RPISTLINK0000000000000000";

/* Verbose per-command tracing, enabled with RPI_STLINK_TRACE=1. */
static int trace_enabled(void)
{
	static int enabled = -1;

	if (enabled < 0)
		enabled = getenv("RPI_STLINK_TRACE") ? 1 : 0;
	return enabled;
}

static int write_all(int fd, const void *buf, size_t len)
{
	const uint8_t *p = buf;

	while (len) {
		ssize_t n = send(fd, p, len, MSG_NOSIGNAL);

		if (n <= 0) {
			if (n < 0 && (errno == EINTR))
				continue;
			return -1;
		}
		p += n;
		len -= (size_t)n;
	}
	return 0;
}

static int read_exact(int fd, void *buf, size_t len)
{
	uint8_t *p = buf;

	while (len) {
		ssize_t n = recv(fd, p, len, 0);

		if (n <= 0) {
			if (n < 0 && (errno == EINTR))
				continue;
			return -1;
		}
		p += n;
		len -= (size_t)n;
	}
	return 0;
}

static uint32_t rd_u32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr_u32(uint8_t *p, uint32_t v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
	p[2] = (v >> 16) & 0xff;
	p[3] = (v >> 24) & 0xff;
}

static void wr_u16(uint8_t *p, uint16_t v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
}

static int send_status(int fd, uint32_t status)
{
	uint8_t b[4];

	wr_u32(b, status);
	return write_all(fd, b, 4);
}

/*
 * Handle one client connection to completion. Returns 0 to keep the server
 * alive (accept again), -1 on error.
 */
static int handle_client(int fd)
{
	int alive = 1;
	uint32_t connect_id = 0;
	int opened = 0;

	while (alive) {
		uint8_t hdr[32];
		uint8_t cmd;

		if (read_exact(fd, hdr, 1))
			break;
		cmd = hdr[0];
		if (trace_enabled()) {
			fprintf(stderr, "rpi-stlink: tcp cmd 0x%02x\n", cmd);
			fflush(stderr);
		}

		/* Each command has a fixed request size (cmd byte + rest).
		 * Consume the full request so stray bytes are never
		 * misinterpreted as the next command. */
		switch (cmd) {
		case TCP_CMD_GET_SERVER_VERSION: {
			/* req: 4B [cmd, api_ver, reserved] — reply 16B, no status */
			uint8_t r[16];

			if (read_exact(fd, hdr + 1, 3))
				break;
			wr_u32(&r[0], 2);  /* api */
			wr_u32(&r[4], 1);  /* major */
			wr_u32(&r[8], 0);  /* minor */
			wr_u32(&r[12], 0); /* build */
			if (write_all(fd, r, 16))
				alive = 0;
			break;
		}

		case TCP_CMD_REFRESH_DEVICE_LIST: {
			/* req: 2B [cmd, clear]. reply: 4B status */
			uint8_t rest[1];

			if (read_exact(fd, rest, 1))
				break;
			if (send_status(fd, TCP_SS_OK))
				alive = 0;
			break;
		}

		case TCP_CMD_GET_NB_DEV: {
			/* req: 1B [cmd]. reply: 4B count (no status prefix) */
			uint8_t r[4];

			wr_u32(r, 1); /* one emulated device */
			if (write_all(fd, r, 4))
				alive = 0;
			break;
		}

		case TCP_CMD_GET_DEV_INFO: {
			/* req: 8B [cmd, id, reserved, size]. reply: 45B.
			 * Wire format: status u32 @0, then TDeviceInfo2 (41B):
			 * device_id u32 @4, serial[32] @8, vid u16 @40...
			 * NOTE: TDeviceInfo2 is packed — vid/pid/used sit at
			 * struct offsets 36/38/40, i.e. wire offsets 40/42/44
			 * only if there were no packing. With #pragma pack the
			 * struct is 4+32+2+2+1 = 41 bytes and OpenOCD reads
			 * vid@40, pid@42, used@44 of the 45-byte reply. */
			uint8_t r[45];

			if (read_exact(fd, hdr + 1, 7))
				break;
			memset(r, 0, sizeof(r));
			wr_u32(&r[0], TCP_SS_OK);          /* status */
			wr_u32(&r[4], 0);                   /* device_id */
			memcpy(&r[8], g_serial, SERIAL_LEN); /* serial */
			wr_u16(&r[40], STLINK_VID);
			wr_u16(&r[42], STLINK_PID);
			r[44] = 0;                          /* not in use */
			if (write_all(fd, r, 45))
				alive = 0;
			break;
		}

		case TCP_CMD_OPEN_DEV: {
			/* req: 8B [cmd, reserved, device_id]. reply: 8B
			 * [status, connect_id] */
			uint8_t r[8];

			if (read_exact(fd, hdr + 1, 7))
				break;
			if (opened) {
				/* already open — refuse a second client */
				wr_u32(&r[0], TCP_SS_OPEN_ERR);
				wr_u32(&r[4], 0);
			} else {
				connect_id = 1;
				opened = 1;
				wr_u32(&r[0], TCP_SS_OK);
				wr_u32(&r[4], connect_id);
				stlink_reset();
			}
			if (write_all(fd, r, 8))
				alive = 0;
			break;
		}

		case TCP_CMD_CLOSE_DEV: {
			/* req: 4B [cmd, reserved]. reply: 4B status */
			uint8_t rest[3];

			if (read_exact(fd, rest, 3))
				break;
			opened = 0;
			if (send_status(fd, TCP_SS_OK))
				alive = 0;
			break;
		}

		case TCP_CMD_SEND_USB_CMD: {
			/* req: 32B header [+ payload for writes].
			 * hdr: [0]=cmd, [1..3]=0, [4..7]=connect_id,
			 *      [8..23]=stlink cmd (16B), [24]=direction,
			 *      [25..27]=0, [28..31]=size LE32.
			 * reply: 4B status [+ payload for reads] */
			uint32_t size;
			uint8_t dir;

			if (read_exact(fd, hdr + 1, 31))
				break;
			size = rd_u32(&hdr[28]);
			dir = hdr[24];

			if (dir != DIR_WRITE && dir != DIR_READ) {
				send_status(fd, TCP_SS_CMD_NOT_AVAILABLE);
				continue;
			}

			uint8_t scmd[16];
			uint8_t resp[64];
			size_t resp_len = 0;
			int rc;

			memcpy(scmd, &hdr[8], 16);

			if (dir == DIR_WRITE) {
				/* consume the write payload (size bytes) */
				uint8_t dump[256];
				uint32_t left = size;

				while (left) {
					ssize_t n = recv(fd, dump,
							left > sizeof(dump) ? sizeof(dump) : left, 0);

					if (n <= 0) {
						if (n < 0 && errno == EINTR)
							continue;
						alive = 0;
						break;
					}
					left -= (uint32_t)n;
				}
				if (!alive)
					break;
			}

			rc = stlink_exec(scmd, resp, &resp_len);
			if (trace_enabled()) {
				fprintf(stderr, "rpi-stlink: usbcmd cmd=%02x %02x dir=%d size=%u rc=%d resp_len=%zu resp=",
					scmd[0], scmd[1], dir, size, rc, resp_len);
				for (size_t i = 0; i < resp_len && i < 16; i++)
					fprintf(stderr, "%02x", resp[i]);
				fprintf(stderr, "\n");
				fflush(stderr);
			}

			if (dir == DIR_WRITE) {
				if (rc)
					send_status(fd, TCP_SS_BAD_PARAMETER);
				else if (send_status(fd, TCP_SS_OK))
					alive = 0;
			} else {
				if (rc)
					send_status(fd, TCP_SS_CMD_NOT_AVAILABLE);
				else {
					if (send_status(fd, TCP_SS_OK))
						alive = 0;
					if (resp_len && write_all(fd, resp, resp_len))
						alive = 0;
				}
			}
			break;
		}

		default:
			if (trace_enabled())
				fprintf(stderr, "rpi-stlink: tcp unknown cmd 0x%02x\n", cmd);
			alive = 0;
			break;
		}
	}

	stlink_reset();
	return 0;
}

int tcp_server_run(int port)
{
	int srv, fd, opt = 1;
	struct sockaddr_in addr;

	srv = socket(AF_INET, SOCK_STREAM, 0);
	if (srv < 0) {
		fprintf(stderr, "rpi-stlink: socket: %s\n", strerror(errno));
		return -1;
	}

	setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	addr.sin_port = htons((uint16_t)port);

	if (bind(srv, (struct sockaddr *)&addr, sizeof(addr))) {
		fprintf(stderr, "rpi-stlink: bind 127.0.0.1:%d: %s\n",
			port, strerror(errno));
		close(srv);
		return -1;
	}
	if (listen(srv, 1)) {
		fprintf(stderr, "rpi-stlink: listen: %s\n", strerror(errno));
		close(srv);
		return -1;
	}

	printf("rpi-stlink: listening on 127.0.0.1:%d (st-link backend tcp)\n",
	       port);
	fflush(stdout);

	for (;;) {
		fd = accept(srv, NULL, NULL);
		if (fd < 0) {
			if (errno == EINTR)
				continue;
			fprintf(stderr, "rpi-stlink: accept: %s\n", strerror(errno));
			break;
		}
		setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &opt, sizeof(opt));
		handle_client(fd);
		close(fd);
	}

	close(srv);
	return -1;
}
