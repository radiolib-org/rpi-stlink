/*
 * rpi-stlink — ST-Link V2 command processor (see stlink.h).
 */
#include "stlink.h"
#include "swd.h"

#include <pthread.h>
#include <stdio.h>
#include <string.h>

/* ---- top-level commands ---- */
#define STLINK_GET_VERSION         0xF1
#define STLINK_DEBUG_COMMAND       0xF2
#define STLINK_GET_CURRENT_MODE    0xF5
#define STLINK_GET_TARGET_VOLTAGE  0xF7

/* ---- DEBUG_COMMAND subcommands ---- */
#define DEBUG_MEM_READ_32          0x07
#define DEBUG_MEM_WRITE_32         0x08
#define DEBUG_MEM_READ_8           0x0C
#define DEBUG_MEM_WRITE_8          0x0D
#define DEBUG_EXIT                 0x21
#define DEBUG_ENTER                0x30
#define DEBUG_READ_IDCODES         0x31
#define DEBUG_RESETSYS             0x32
#define DEBUG_READREG              0x33
#define DEBUG_WRITEREG             0x34
#define DEBUG_GETLASTRWSTATUS      0x3B
#define DEBUG_GETLASTRWSTATUS2     0x3E
#define DEBUG_DRIVE_NRST           0x3C
#define DEBUG_SWD_SET_FREQ         0x43
#define DEBUG_MEM_READ_16          0x47
#define DEBUG_MEM_WRITE_16         0x48
#define DEBUG_MEM_WRITE_NOINC      0x50
#define DEBUG_READ_DAP_REG         0x45
#define DEBUG_WRITE_DAP_REG        0x46
#define DEBUG_INIT_AP              0x4B
#define DEBUG_CLOSE_AP             0x4C

/* ENTER modes */
#define ENTER_JTAG_RESET           0x00
#define ENTER_SWD_NO_RESET         0xA3
#define ENTER_JTAG_NO_RESET        0xA4

/* status codes */
#define STATUS_OK                  0x80
#define STATUS_FAULT               0x81

/* DP port magic used by OpenOCD for DP accesses */
#define DAP_PORT_DP                0xFFFF

/* Maximum memory-transfer length we will service in one command (the
 * dapdirect path reads/writes 4 bytes at a time via READ/WRITE_DAP_REG;
 * only OpenOCD's CPUID probe uses the bulk mem commands, with len==4). */
#define MEM_MAX_LEN                256

/* firmware identity: V2J28, big-endian encoded (major<<12)|(jtag<<6)|swim */
#define FW_VERSION                 0x2700u
#define STLINK_VID                 0x0483u
#define STLINK_PID                 0x3748u

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;

/* session state */
static int g_mode_swd = 0;      /* debug mode entered with SWD */
static int g_mode_jtag = 0;     /* debug mode entered with JTAG (unsupported) */
static int g_ap_open = 0;       /* an AP was opened via INIT_AP */
static uint8_t g_last_rw_status = STATUS_OK; /* last mem R/W status */

/*
 * Run the connect sequence and report SWD OK/fault.
 * Returns 1 if the target is reachable, 0 otherwise.
 */
static int do_swd_connect(void)
{
	int r = swd_connect();

	g_mode_swd = (r == 0);
	g_mode_jtag = 0;
	return r == 0 ? 1 : 0;
}

static uint8_t err_ok_or(uint32_t r)
{
	return r == 0 ? STATUS_OK : STATUS_FAULT;
}

/* ---- mem-AP access helpers (CSW/TAR/DRW over SWD) ----
 *
 * The ST-Link memory commands (READMEM/WRITEMEM) perform a full AP memory
 * transaction internally. We reproduce that here so OpenOCD's CPUID probe
 * (and any direct mem access) works even though the dapdirect path uses
 * raw READ/WRITE_DAP_REG for the bulk of debug traffic.
 *
 * AP register offsets (MEM-AP, ADIv5):
 *   CSW 0x00, TAR 0x04, DRW 0x0C, BD0-3 0x10-0x1C, IDR 0xFC
 * DP register offsets:
 *   RDBUFF 0x0C (holds the result of the last AP transaction)
 */
#define AP_REG_CSW     0x00
#define AP_REG_TAR     0x04
#define AP_REG_DRW     0x0C
#define DP_RDBUFF      0x0C
#define AP_REG_IDR     0xFC

/* IDR class field bits [16:13]; 8 = memory-access AP (ADIv5). */
#define AP_IDR_CLASS_SHIFT  13
#define AP_IDR_CLASS_MEM    8

/* True if AP `apsel` identifies as a memory-access port. Reading an AP's
 * IDR is a DP-internal operation (no bus transaction), so it is safe even
 * for non-existent APs — this is exactly what OpenOCD's own DAP scan does
 * (dap_find_get_ap probes every AP index the same way). */
static int ap_is_mem_ap(uint8_t apsel)
{
	uint32_t idr = 0;

	if (swd_ap_read(apsel, AP_REG_IDR, &idr))
		return 0;
	return idr != 0 &&
	       (((idr >> AP_IDR_CLASS_SHIFT) & 0xF) == AP_IDR_CLASS_MEM);
}

/* Return the index of the first memory AP in 0..255 (the range OpenOCD
 * scans), or -1 if none. Gives up after a few consecutive transfer-level
 * failures so a dead link does not cost 256 retries. */
static int find_mem_ap(void)
{
	int consec_fail = 0;

	for (unsigned ap = 0; ap <= 255; ap++) {
		uint32_t idr = 0;
		int r = swd_ap_read((uint8_t)ap, AP_REG_IDR, &idr);

		if (r) {
			if (++consec_fail >= 4)
				return -1;
			continue;
		}
		consec_fail = 0;
		if (idr != 0 &&
		    ((idr >> AP_IDR_CLASS_SHIFT) & 0xF) == AP_IDR_CLASS_MEM)
			return (int)ap;
	}
	return -1;
}

#define CSW_SIZE_MASK  0x00000007u
#define CSW_8BIT       0x00000000u
#define CSW_16BIT      0x00000001u
#define CSW_32BIT      0x00000002u
#define CSW_ADDRINC    0x00000010u   /* single */

/* Read `len` bytes from target memory at `addr` via AP `apsel`.
 * Returns 0 on success; data is written to `buf` (caller-sized).
 *
 * DRW reads are posted: the data phase of the read transaction carries the
 * result of the PREVIOUS AP transaction, and this word's value lands in the
 * DP RDBUFF register once the bus access completes. So each word is fetched
 * with read-then-flush: issue the DRW read, then read DP RDBUFF to obtain
 * its result (the sequence real ST-Link firmware uses; ARM IHI0031 /
 * forum answer ka16363). The RDBUFF read follows an AP *read*, never an in-
 * flight AP write (swd_ap_write settles writes via its posted-write barrier),
 * so it cannot trigger the read-RDBUFF-while-writing hang. */
static int mem_ap_read(uint8_t apsel, uint32_t csw, uint32_t addr,
		       uint16_t len, uint8_t *buf)
{
	uint32_t v = 0;
	int r;

	/* CSW: size + address-increment, preserving caller's csw bits */
	r = swd_ap_write(apsel, AP_REG_CSW, csw | CSW_ADDRINC | CSW_32BIT);
	if (r)
		return -1;

	/* TAR */
	r = swd_ap_write(apsel, AP_REG_TAR, addr);
	if (r)
		return -1;

	for (uint16_t off = 0; off < len; off += 4) {
		/* issue the (posted) DRW read, then flush its result */
		r = swd_ap_read(apsel, AP_REG_DRW, &v);
		if (r)
			return -1;
		r = swd_dp_read(DP_RDBUFF, &v);
		if (r)
			return -1;

		for (int i = 0; i < 4 && off + i < len; i++)
			buf[off + i] = (v >> (8 * i)) & 0xff;
	}
	return 0;
}

/*
 * Handle one STLINK_DEBUG_COMMAND subcommand. Returns the number of response
 * bytes written to resp (0 = no response expected by the host).
 */
static int debug_command(const uint8_t *cmd, uint8_t *resp)
{
	unsigned sub = cmd[1];

	switch (sub) {
	case DEBUG_ENTER: {
		unsigned m = cmd[2];

		if (m == ENTER_SWD_NO_RESET) {
			int cr = swd_connect();

			g_mode_swd = (cr == 0);
			g_mode_jtag = 0;
			resp[0] = STATUS_OK;
			resp[1] = 0; /* no trace */
			return 2;
		}
		if (m == ENTER_JTAG_RESET || m == ENTER_JTAG_NO_RESET) {
			/* JTAG pins are not wired up — refuse. */
			resp[0] = STATUS_FAULT;
			resp[1] = 0x00;
			return 2;
		}
		resp[0] = STATUS_FAULT;
		resp[1] = 0x00;
		return 2;
	}

	case DEBUG_EXIT:
		/* No response; just drop back to standby. */
		g_mode_swd = 0;
		g_mode_jtag = 0;
		return 0;

	case DEBUG_SWD_SET_FREQ:
		/* cmd[2..3] = freq divisor. We bit-bang; accept anything.
		 * OpenOCD reads a 2-byte response (status + reserved). */
		swd_set_freq(100);
		resp[0] = STATUS_OK;
		resp[1] = 0x00;
		return 2;

	case DEBUG_READ_IDCODES: {
		uint32_t v = 0;

		if (!g_mode_swd)
			do_swd_connect();
		v = swd_dpidr();
		/* layout: JTAGID u32, IDCODE u32, 0x00, 0x00 */
		resp[0] = g_mode_swd ? STATUS_OK : STATUS_FAULT;
		resp[1] = 0;
		resp[2] = 0;
		resp[3] = 0;
		resp[4] = v & 0xff;
		resp[5] = (v >> 8) & 0xff;
		resp[6] = (v >> 16) & 0xff;
		resp[7] = (v >> 24) & 0xff;
		resp[8] = 0;
		resp[9] = 0;
		resp[10] = 0;
		resp[11] = 0;
		return 12;
	}

	case DEBUG_RESETSYS:
		if (g_mode_swd)
			swd_drive_nrst(0);
		resp[0] = STATUS_OK;
		resp[1] = 0x00;
		return 2;

	case DEBUG_DRIVE_NRST: {
		unsigned d = cmd[2];

		if (d == 0x00)
			swd_drive_nrst(0);
		else if (d == 0x01)
			swd_drive_nrst(1);
		else if (d == 0x02) {
			swd_drive_nrst(0);
			/* brief reset pulse, then release */
			for (volatile int i = 0; i < 200000; i++)
				;
			swd_drive_nrst(1);
		}
		resp[0] = STATUS_OK;
		resp[1] = 0x00;
		return 2;
	}

	case DEBUG_READ_DAP_REG: {
		uint16_t port = cmd[2] | (cmd[3] << 8);
		uint16_t addr = cmd[4] | (cmd[5] << 8);
		uint32_t v = 0;
		int r;

		if (port == DAP_PORT_DP) {
			r = swd_dp_read(addr & 0xff, &v);
		} else {
			r = swd_ap_read((uint8_t)port, addr & 0xff, &v);
			/* AP bus reads (DRW, BD0-3) are posted: the data
			 * phase of the read transaction carries the result
			 * of the PREVIOUS AP transaction, and this word's
			 * value lands in DP RDBUFF once the bus access
			 * completes. Real ST-Link firmware flushes with a
			 * RDBUFF read before returning; dapdirect mode
			 * expects READ_DAP_REG to report the completed
			 * value, so do the same. (Immediate registers —
			 * IDR/CFG/CSW/TAR — return their value in the data
			 * phase directly and need no flush.) */
			if (r == 0 && (addr == AP_REG_DRW ||
				       (addr >= 0x10 && addr <= 0x1C))) {
				uint32_t f = 0;

				if (swd_dp_read(DP_RDBUFF, &f) == 0)
					v = f;
			}
		}

		resp[0] = err_ok_or(r);
		resp[1] = 0;
		resp[2] = 0;
		resp[3] = 0;
		resp[4] = v & 0xff;
		resp[5] = (v >> 8) & 0xff;
		resp[6] = (v >> 16) & 0xff;
		resp[7] = (v >> 24) & 0xff;
		return 8;
	}

	case DEBUG_WRITE_DAP_REG: {
		uint16_t port = cmd[2] | (cmd[3] << 8);
		uint16_t addr = cmd[4] | (cmd[5] << 8);
		uint32_t val = (uint32_t)cmd[6] | ((uint32_t)cmd[7] << 8) |
			       ((uint32_t)cmd[8] << 16) | ((uint32_t)cmd[9] << 24);
		int r;

		if (port == DAP_PORT_DP)
			r = swd_dp_write(addr & 0xff, val);
		else
			r = swd_ap_write((uint8_t)port, addr & 0xff, val);

		/* OpenOCD reads a 2-byte response (status + reserved). */
		resp[0] = err_ok_or(r);
		resp[1] = 0x00;
		return 2;
	}

	case DEBUG_INIT_AP:
		/* apsel in cmd[2]; nothing to do for us, but acknowledge.
		 * OpenOCD reads a 2-byte response. */
		g_ap_open = 1;
		resp[0] = STATUS_OK;
		resp[1] = 0x00;
		return 2;

	case DEBUG_CLOSE_AP:
		g_ap_open = 0;
		resp[0] = STATUS_OK;
		resp[1] = 0x00;
		return 2;

	case DEBUG_MEM_READ_32: {
		/* cmd[2..5]=addr LE32, cmd[6..7]=len LE16, cmd[8]=ap_num,
		 * cmd[9..11]=csw>>8 (24-bit). Response: len bytes of data
		 * (no status prefix); status via GETLASTRWSTATUS. The host
		 * reads exactly len bytes, so the response must be that
		 * long even on failure (zero-filled). */
		uint32_t addr = (uint32_t)cmd[2] | ((uint32_t)cmd[3] << 8) |
				((uint32_t)cmd[4] << 16) | ((uint32_t)cmd[5] << 24);
		uint16_t len = (uint16_t)(cmd[6] | (cmd[7] << 8));
		uint8_t apsel = cmd[8];
		uint32_t csw = (uint32_t)cmd[9] | ((uint32_t)cmd[10] << 8) |
			       ((uint32_t)cmd[11] << 16);

		if (len > MEM_MAX_LEN)
			len = MEM_MAX_LEN;

		if (!g_mode_swd && !do_swd_connect()) {
			memset(resp, 0, len);
			g_last_rw_status = STATUS_FAULT;
			return (int)len;
		}

		/* OpenOCD probes the CPUID (0xE000ED00) through AP0 at
		 * adapter-open time, via this command, to pick a flash page
		 * size. On many parts AP0 is not the memory AP, and a bus
		 * access through a non-mem-AP can latch the target's debug
		 * port. Validate with the safe DP-internal IDR read first
		 * and fall back to the first mem-AP found by scanning —
		 * the same thing OpenOCD's own DAP scan does. A failed
		 * probe is tolerated by OpenOCD (it keeps its default page
		 * size), so report a fault instead of guessing. */
		if (!ap_is_mem_ap(apsel)) {
			int found = find_mem_ap();

			if (found < 0) {
				memset(resp, 0, len);
				g_last_rw_status = STATUS_FAULT;
				return (int)len;
			}
			apsel = (uint8_t)found;
		}

		if (mem_ap_read(apsel, csw, addr, len, resp)) {
			memset(resp, 0, len);
			g_last_rw_status = STATUS_FAULT;
			swd_connect();   /* recover the chain after a fault */
			return (int)len;
		}
		g_last_rw_status = STATUS_OK;
		return (int)len;
	}

	case DEBUG_MEM_WRITE_32: {
		/* Bulk memory writes are not implemented: the write data
		 * phase travels in the transport stream (consumed by the
		 * front end) and never reaches the command processor, so
		 * the payload is unavailable here. Not needed in the
		 * supported configuration — with V2J28 (no
		 * STLINK_F_HAS_CSW) OpenOCD never issues bulk memory
		 * commands; all target writes go through WRITE_DAP_REG,
		 * which is fully supported. Report a fault so a caller
		 * that does use this path sees an error instead of silent
		 * data loss. */
		g_last_rw_status = STATUS_FAULT;
		resp[0] = STATUS_FAULT;
		return 1;
	}

	case DEBUG_GETLASTRWSTATUS2: {
		/* 12-byte response: status u8, then 0x00, then two u32
		 * (current/next) status fields. OpenOCD checks byte 0. */
		resp[0] = g_last_rw_status;
		resp[1] = 0;
		resp[2] = 0;
		resp[3] = 0;
		resp[4] = 0;
		resp[5] = 0;
		resp[6] = 0;
		resp[7] = 0;
		resp[8] = 0;
		resp[9] = 0;
		resp[10] = 0;
		resp[11] = 0;
		return 12;
	}

	case DEBUG_GETLASTRWSTATUS:
		resp[0] = g_last_rw_status;
		resp[1] = 0x00;
		return 2;

	case DEBUG_READREG:
	case DEBUG_WRITEREG:
		/* Core register access goes through DAP in dapdirect mode;
		 * these legacy commands are not expected. Fail politely with a
		 * 2-byte response so the transport stays in sync. */
		resp[0] = STATUS_FAULT;
		resp[1] = 0x00;
		return 2;

	default:
		resp[0] = STATUS_FAULT;
		resp[1] = 0x00;
		return 2;
	}
}

int stlink_exec(const uint8_t *cmd, uint8_t *resp, size_t *resp_len)
{
	size_t n;

	pthread_mutex_lock(&g_lock);
	n = 0;

	switch (cmd[0]) {
	case STLINK_GET_VERSION: {
		/* resp: ver BE16, VID LE16, PID LE16 */
		resp[0] = (FW_VERSION >> 8) & 0xff;
		resp[1] = FW_VERSION & 0xff;
		resp[2] = STLINK_VID & 0xff;
		resp[3] = (STLINK_VID >> 8) & 0xff;
		resp[4] = STLINK_PID & 0xff;
		resp[5] = (STLINK_PID >> 8) & 0xff;
		n = 6;
		break;
	}

	case STLINK_DEBUG_COMMAND:
		n = debug_command(cmd, resp);
		break;

	case STLINK_GET_CURRENT_MODE:
		/* OpenOCD reads 2 bytes: mode + a reserved/status byte.
		 * 0x00 = DFU, 0x01 = MASS, 0x02 = DEBUG, 0x03 = SWIM, 0x04 =
		 * bootloader. We only ever report DEBUG (0x02): OpenOCD treats
		 * any other value as "unknown mode" and aborts init. */
		resp[0] = 0x02;
		resp[1] = 0x00;
		n = 2;
		break;

	case STLINK_GET_TARGET_VOLTAGE: {
		/* OpenOCD computes: V = 2 * r1 * 1.2 / r0.
		 * r0=1000, r1=1375 -> 3.3 V (a stable "target powered" report). */
		uint32_t r0 = 1000, r1 = 1375;

		for (int i = 0; i < 4; i++) {
			resp[i] = (r0 >> (8 * i)) & 0xff;
			resp[i + 4] = (r1 >> (8 * i)) & 0xff;
		}
		n = 8;
		break;
	}

	default:
		pthread_mutex_unlock(&g_lock);
		return -1;
	}

	*resp_len = n;
	pthread_mutex_unlock(&g_lock);
	return 0;
}

void stlink_reset(void)
{
	pthread_mutex_lock(&g_lock);
	g_mode_swd = 0;
	g_mode_jtag = 0;
	g_ap_open = 0;
	pthread_mutex_unlock(&g_lock);
}
