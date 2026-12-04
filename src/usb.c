/*
 * rpi-stlink — USB gadget front end (see usb.h).
 */
#include "usb.h"
#include "stlink.h"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#define CONFIGFS_ROOT   "/sys/kernel/config"
#define GADGET_DIR      CONFIGFS_ROOT "/usb_gadget/rpi-stlink"
#define FFS_MOUNT       "/tmp/rpi-stlink-ffs"
#define UDC_NAME        "fe980000.usb"

/* configfs function directories are named <type>.<instance>: the kernel
 * looks up the function *type* in the part before the dot. The mount(2)
 * source must equal the instance name (the kernel matches it against the
 * configfs-created ffs device). */
#define FFS_INST        "stlink"
#define FUNC_DIR        GADGET_DIR "/functions/ffs." FFS_INST

static atomic_int g_stop = 0;
static int g_ep0 = -1, g_ep_in = -1, g_ep_out = -1, g_ep_trace = -1;
static int g_udc_bound = 0;

/* SIGINT/SIGTERM: ask the service loops to unwind so the gadget is
 * torn down cleanly (a stale functionfs mount or configfs gadget would
 * block the next run). No SA_RESTART, so blocked ep reads return EINTR
 * and the threads exit on their own. */
static void on_stop_signal(int sig)
{
	(void)sig;
	atomic_store(&g_stop, 1);
}

static void install_stop_handlers(void)
{
	struct sigaction sa;

	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = on_stop_signal;
	sigemptyset(&sa.sa_mask);
	sa.sa_flags = 0;
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);
}

/* ------------------------------------------------------------------ */
/* configfs gadget setup                                                */
/* ------------------------------------------------------------------ */
static int write_file(const char *path, const char *fmt, ...)
{
	FILE *f = fopen(path, "w");

	if (!f)
		return -1;
	va_list ap;
	va_start(ap, fmt);
	vfprintf(f, fmt, ap);
	va_end(ap);
	fclose(f);
	return 0;
}

static int ensure_dir(const char *path)
{
	if (mkdir(path, 0755) && errno != EEXIST)
		return -1;
	return 0;
}

/* Enable the DWC2 peripheral-mode overlay at runtime so the UDC appears.
 * No-op if the UDC already exists. Best effort: if it fails the gadget
 * simply won't enumerate (TCP front end still works).
 *
 * The overlay is applied through configfs — no /boot changes:
 *   mkdir /sys/kernel/config/device-tree/overlays/<name>
 *   write the raw .dtbo blob to <name>/dtbo
 * The blob (build/dwc2-periph.dtbo, compiled from scripts/dwc2-periph.dts)
 * is looked up next to the executable. */
static void ensure_udc(void)
{
	const char *udc_path = "/sys/class/udc/" UDC_NAME;
	const char *ovl_dir = CONFIGFS_ROOT "/device-tree/overlays/rpi-stlink-dwc2";
	struct stat st;
	char exe[512];
	char dtbo_path[600];
	static uint8_t buf[1024];
	char *slash;
	int fd, src;
	ssize_t n, r;

	if (stat(udc_path, &st) == 0)
		return; /* already present */

	/* Load dwc2 if needed */
	if (system("modprobe dwc2 2>/dev/null") != 0) {
		/* ignore: may already be built in */
	}

	n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
	if (n < 0) {
		fprintf(stderr, "rpi-stlink: warning: cannot locate executable; "
			"USB gadget will not enumerate\n");
		return;
	}
	exe[n] = '\0';
	slash = strrchr(exe, '/');
	if (slash)
		slash[1] = '\0';
	else
		exe[0] = '\0';
	snprintf(dtbo_path, sizeof(dtbo_path), "%sdwc2-periph.dtbo", exe);

	src = open(dtbo_path, O_RDONLY);
	if (src < 0) {
		fprintf(stderr, "rpi-stlink: warning: %s not found; "
			"USB gadget will not enumerate\n", dtbo_path);
		return;
	}

	if (mkdir(ovl_dir, 0755) && errno != EEXIST) {
		fprintf(stderr, "rpi-stlink: cannot create %s: %s\n",
			ovl_dir, strerror(errno));
		close(src);
		return;
	}

	char dtbo_file[600];

	snprintf(dtbo_file, sizeof(dtbo_file), "%s/dtbo", ovl_dir);
	fd = open(dtbo_file, O_WRONLY);
	if (fd < 0) {
		fprintf(stderr, "rpi-stlink: cannot apply DT overlay: %s\n",
			strerror(errno));
		close(src);
		return;
	}

	/* Write the blob; the kernel applies it on close of the write. */
	while ((r = read(src, buf, sizeof(buf))) > 0) {
		n = write(fd, buf, (size_t)r);
		if (n != r) {
			fprintf(stderr, "rpi-stlink: overlay write failed: %s\n",
				strerror(errno));
			break;
		}
	}
	close(src);
	close(fd);

	/* Give the kernel a moment to create the UDC. */
	for (int i = 0; i < 20; i++) {
		if (stat(udc_path, &st) == 0)
			return;
		usleep(100000);
	}
	fprintf(stderr, "rpi-stlink: warning: UDC " UDC_NAME " not available; "
		"USB gadget will not enumerate\n");
}

static int gadget_setup(void)
{
	/* gadget root */
	if (ensure_dir(GADGET_DIR)) {
		fprintf(stderr, "rpi-stlink: cannot create %s: %s\n",
			GADGET_DIR, strerror(errno));
		return -1;
	}
	write_file(GADGET_DIR "/idVendor", "0x0483");
	write_file(GADGET_DIR "/idProduct", "0x3748");
	write_file(GADGET_DIR "/bcdDevice", "0x0100");

	/* strings */
	ensure_dir(GADGET_DIR "/strings/0x409");
	write_file(GADGET_DIR "/strings/0x409/serialnumber", "RPISTLINK0000");
	write_file(GADGET_DIR "/strings/0x409/manufacturer", "rpi-stlink");
	write_file(GADGET_DIR "/strings/0x409/product", "ST-Link V2 (emulated)");

	/* configuration */
	ensure_dir(GADGET_DIR "/configs/c.1");
	ensure_dir(GADGET_DIR "/configs/c.1/strings/0x409");
	write_file(GADGET_DIR "/configs/c.1/strings/0x409/configuration",
		   "stlink");
	write_file(GADGET_DIR "/configs/c.1/MaxPower", "100");

	/* function */
	ensure_dir(FUNC_DIR);

	return 0;
}

static int gadget_bind(void)
{
	char path[256];

	/* Link the function into the configuration. Must happen after the
	 * FFS descriptors/strings are written (the function is only
	 * registrable then) and before the UDC bind. Use an absolute
	 * target: configfs resolves relative targets against the process
	 * cwd (the documented flow cds into the gadget dir first), which a
	 * daemon cannot rely on; absolute targets are canonicalized. */
	if (symlink(FUNC_DIR, GADGET_DIR "/configs/c.1/ffs.stlink") &&
	    errno != EEXIST) {
		fprintf(stderr, "rpi-stlink: cannot link function into config: %s\n",
			strerror(errno));
		return -1;
	}

	snprintf(path, sizeof(path), GADGET_DIR "/UDC");
	if (write_file(path, "%s", UDC_NAME)) {
		fprintf(stderr, "rpi-stlink: cannot bind UDC: %s\n",
			strerror(errno));
		return -1;
	}
	g_udc_bound = 1;
	return 0;
}

static void gadget_teardown(void)
{
	if (g_udc_bound) {
		char path[256];

		snprintf(path, sizeof(path), GADGET_DIR "/UDC");
		write_file(path, "%s", "");
	}
	unlink(GADGET_DIR "/configs/c.1/ffs.stlink");
	rmdir(FUNC_DIR);
	rmdir(GADGET_DIR "/configs/c.1/strings/0x409");
	rmdir(GADGET_DIR "/configs/c.1");
	rmdir(GADGET_DIR "/strings/0x409");
	rmdir(GADGET_DIR);
}

/* ------------------------------------------------------------------ */
/* FunctionFS daemon                                                     */
/* ------------------------------------------------------------------ */

/* Write one FunctionFS chunk (16-byte header + payload) in a SINGLE
 * write() — the kernel treats each write() to ep0 as one complete chunk.
 *
 * The header is {magic, length, f3, f4} where the meaning of f3/f4 depends
 * on the chunk type:
 *   - descriptors V2 (magic 3): f3 = functionfs flags (1 = HAS_FS_DESC),
 *     f4 = fs_count (number of full-speed descriptors that follow).
 *   - strings (magic 2):        f3 = str_count, f4 = lang_count.
 * `length` must equal the whole chunk size (16 + payload_len). */
static int ffs_write_chunk(int fd, uint32_t type, uint32_t f3, uint32_t f4,
			   const void *payload, uint32_t payload_len)
{
	uint8_t buf[16 + 256];
	struct {
		uint32_t type;
		uint32_t length;
		uint32_t f3;
		uint32_t f4;
	} *hdr = (void *)buf;

	if (payload_len > sizeof(buf) - 16)
		return -1;

	hdr->type = type;
	hdr->length = 16 + payload_len;
	hdr->f3 = f3;
	hdr->f4 = f4;
	if (payload_len)
		memcpy(buf + 16, payload, payload_len);

	return write(fd, buf, 16 + payload_len) ==
	       (ssize_t)(16 + payload_len) ? 0 : -1;
}

/* Mount FunctionFS at FFS_MOUNT and write descriptors/strings.
 *
 * Note: the "functionfs" VFS is registered lazily by the kernel the first
 * time a configfs ffs function instance is created (gadget_setup does that)
 * and unregistered when the last one is removed — so gadget_setup must run
 * before this. The mount point directory must also exist. */
static int ffs_setup(void)
{
	char path[256];
	int ep0;

	if (mkdir(FFS_MOUNT, 0755) && errno != EEXIST) {
		fprintf(stderr, "rpi-stlink: cannot create %s: %s\n",
			FFS_MOUNT, strerror(errno));
		return -1;
	}

	if (mount(FFS_INST, FFS_MOUNT, "functionfs", 0, NULL)) {
		fprintf(stderr, "rpi-stlink: mount functionfs at %s: %s\n",
			FFS_MOUNT, strerror(errno));
		return -1;
	}

	snprintf(path, sizeof(path), FFS_MOUNT "/ep0");
	ep0 = open(path, O_RDWR);
	if (ep0 < 0) {
		fprintf(stderr, "rpi-stlink: open ep0: %s\n", strerror(errno));
		umount(FFS_MOUNT);
		rmdir(FFS_MOUNT);
		return -1;
	}
	g_ep0 = ep0;

	/* Descriptors chunk, FunctionFS V2 format:
	 *   {magic=3, length, flags=HAS_FS_DESC(1), fs_count, descs...}
	 * The device descriptor is built by the composite from the configfs
	 * idVendor/idProduct fields; the function supplies the interface and
	 * endpoint descriptors. One vendor-specific interface with the three
	 * ST-Link V2 bulk endpoints: 0x81 IN (command responses), 0x02 OUT
	 * (commands), 0x83 IN (trace). iInterface=0: no string references,
	 * which lets the strings chunk below be empty. */
	uint8_t descs[] = {
		9, 4, 0, 0, 3, 0xFF, 0xFF, 0xFF, 0,   /* interface */
		7, 5, 0x81, 0x02, 64, 0, 0,           /* bulk IN  */
		7, 5, 0x02, 0x02, 64, 0, 0,           /* bulk OUT */
		7, 5, 0x83, 0x02, 64, 0, 0,           /* bulk IN (trace) */
	};
	if (ffs_write_chunk(ep0, 3, 1, 4, descs, sizeof(descs))) {
		fprintf(stderr, "rpi-stlink: write descriptors failed\n");
		close(ep0);
		g_ep0 = -1;
		umount(FFS_MOUNT);
		rmdir(FFS_MOUNT);
		return -1;
	}

	/* Strings chunk: empty table {magic=2, length, str_count=0,
	 * lang_count=0}. The kernel requires a strings write to complete
	 * function registration (it creates the epN files and signals
	 * readiness); with iInterface=0 no strings are referenced, so an
	 * empty table is accepted. */
	if (ffs_write_chunk(ep0, 2, 0, 0, NULL, 0)) {
		fprintf(stderr, "rpi-stlink: write strings failed\n");
		close(ep0);
		g_ep0 = -1;
		umount(FFS_MOUNT);
		rmdir(FFS_MOUNT);
		return -1;
	}

	return 0;
}

static void ffs_teardown(void)
{
	if (g_ep_trace >= 0) close(g_ep_trace);
	if (g_ep_out >= 0) close(g_ep_out);
	if (g_ep_in >= 0) close(g_ep_in);
	if (g_ep0 >= 0) close(g_ep0);
	g_ep0 = g_ep_in = g_ep_out = g_ep_trace = -1;
	umount(FFS_MOUNT);
	rmdir(FFS_MOUNT);
}

/* Wait for the epN files to appear after UDC bind. */
static int ffs_wait_eps(void)
{
	char path[256];
	int tries = 0;

	while (tries++ < 100) {
		int ok = 1;

		snprintf(path, sizeof(path), FFS_MOUNT "/ep1");
		if (access(path, F_OK)) ok = 0;
		snprintf(path, sizeof(path), FFS_MOUNT "/ep2");
		if (access(path, F_OK)) ok = 0;
		snprintf(path, sizeof(path), FFS_MOUNT "/ep3");
		if (access(path, F_OK)) ok = 0;
		if (ok)
			break;
		usleep(50000);
	}

	snprintf(path, sizeof(path), FFS_MOUNT "/ep1");
	g_ep_in = open(path, O_RDWR);
	snprintf(path, sizeof(path), FFS_MOUNT "/ep2");
	g_ep_out = open(path, O_RDWR);
	snprintf(path, sizeof(path), FFS_MOUNT "/ep3");
	g_ep_trace = open(path, O_RDWR);

	if (g_ep_in < 0 || g_ep_out < 0 || g_ep_trace < 0) {
		fprintf(stderr, "rpi-stlink: ep open failed\n");
		return -1;
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* command servicing                                                     */
/* ------------------------------------------------------------------ */

/* True for ST-Link bulk memory-write commands: they carry a data payload
 * after the 16-byte command on EP2 and expect no response on EP1. */
static int is_mem_write_cmd(const uint8_t *cmd)
{
	return cmd[0] == 0xF2 &&
	       (cmd[1] == 0x08 /* MEM_WRITE_32 */ ||
		cmd[1] == 0x0D /* MEM_WRITE_8 */ ||
		cmd[1] == 0x48 /* MEM_WRITE_16 */ ||
		cmd[1] == 0x50 /* MEM_WRITE_32_NOINC */);
}

/* Read one command from ep2, execute it, write the response to ep1. */
static void *ep_out_thread(void *arg)
{
	(void)arg;
	uint8_t cmd[16];
	uint8_t resp[64];
	size_t cmdpos = 0;

	while (!atomic_load(&g_stop)) {
		/* Commands are exactly 16 bytes; accumulate in case the
		 * host's bulk writes arrive split across reads. */
		ssize_t n = read(g_ep_out, cmd + cmdpos, 16 - cmdpos);

		if (n <= 0) {
			if (n < 0 && errno == EINTR)
				continue;
			break; /* gadget disabled / error */
		}
		cmdpos += (size_t)n;
		if (cmdpos < 16)
			continue;
		cmdpos = 0;

		size_t resp_len = 0;
		int rc = stlink_exec(cmd, resp, &resp_len);

		if (is_mem_write_cmd(cmd)) {
			/* Drain the payload so the command stream stays
			 * in sync. (OpenOCD's dapdirect path never sends
			 * these; this keeps the front end honest if
			 * anything ever does.) */
			uint8_t dump[256];
			uint32_t left = (uint32_t)cmd[6] |
					((uint32_t)cmd[7] << 8);

			while (left) {
				ssize_t d = read(g_ep_out, dump,
						 left > sizeof(dump) ?
							 sizeof(dump) : (size_t)left);

				if (d <= 0)
					break;
				left -= (uint32_t)d;
			}
		} else if (rc == 0 && resp_len) {
			ssize_t w = write(g_ep_in, resp, resp_len);

			(void)w;
		}
	}

	atomic_store(&g_stop, 1);
	return NULL;
}

/* Drain ep0 events (bind/unbind/setup/suspend...) until stop. */
static void *ep0_thread(void *arg)
{
	(void)arg;
	uint8_t buf[64];

	while (!atomic_load(&g_stop)) {
		ssize_t n = read(g_ep0, buf, sizeof(buf));

		if (n <= 0) {
			if (n < 0 && errno == EINTR)
				continue;
			break;
		}
		/* events: 12-byte struct {u32 event, u32 length, u32 data} */
		if (n >= 12) {
			uint32_t ev = buf[0] | (buf[1] << 8) |
				      (buf[2] << 16) | ((uint32_t)buf[3] << 24);

			/* 4 = SETUP: ignore (host config writes handled by
			 * configfs); 0 = BIND, 1 = UNBIND: informational */
			(void)ev;
		}
	}
	return NULL;
}

int usb_gadget_run(void)
{
	pthread_t t_out, t_ep0;

	install_stop_handlers();
	ensure_udc();

	if (gadget_setup())
		return -1;
	if (ffs_setup()) {
		gadget_teardown();
		return -1;
	}
	if (gadget_bind()) {
		ffs_teardown();
		gadget_teardown();
		return -1;
	}
	if (ffs_wait_eps()) {
		gadget_teardown();
		ffs_teardown();
		return -1;
	}

	printf("rpi-stlink: USB gadget bound (%s)\n", UDC_NAME);
	fflush(stdout);

	pthread_create(&t_out, NULL, ep_out_thread, NULL);
	pthread_create(&t_ep0, NULL, ep0_thread, NULL);

	/* wait for stop */
	while (!atomic_load(&g_stop))
		sleep(1);

	pthread_cancel(t_out);
	pthread_cancel(t_ep0);
	pthread_join(t_out, NULL);
	pthread_join(t_ep0, NULL);

	ffs_teardown();
	gadget_teardown();
	return 0;
}
