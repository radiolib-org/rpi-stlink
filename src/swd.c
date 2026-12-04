/*
 * rpi-stlink — SWD bit-bang engine (see swd.h for hardware notes).
 */
#include "swd.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <lgpio.h>

/* ---- DP register offsets (ADIv5) ---- */
#define DP_IDCODE     0x0   /* read  */
#define DP_ABORT       0x0  /* write */
#define DP_CTRL_STAT   0x4
#define DP_SELECT      0x8  /* write (SWD) */
#define DP_RDBUFF      0xC  /* read  */

/* ---- CTRL/STAT bits ---- */
#define CST_CORUNDETECT   (1u<<0)
#define CST_STKCMPCLR     (1u<<1)
#define CST_STKERRCLR     (1u<<2)
#define CST_WDERRCLR      (1u<<3)
#define CST_ORUNERRCLR    (1u<<4)
#define CST_SSTICKYORUN   (1u<<1)
#define CST_SSTICKYERR    (1u<<5)
#define CST_CDBGPWRUPREQ  (1u<<28)
#define CST_CDBGPWRUPACK  (1u<<29)
#define CST_CSYSPWRUPREQ  (1u<<30)
#define CST_CSYSPWRUPACK  (1u<<31)

#define ABORT_CLEAR_STICKY (CST_STKCMPCLR|CST_STKERRCLR|CST_WDERRCLR|CST_ORUNERRCLR)

/* ---- SWD ACK values ---- */
#define ACK_OK    1
#define ACK_WAIT  2
#define ACK_FAULT 4

/* ---- module state ---- */
static int g_h = -1;          /* lgpio chip handle */
static int g_swdio = -1, g_swclk = -1, g_rst = -1;
static long g_half_ns = 5000; /* half SWCLK period; 5000ns ~ 100kHz */
static uint32_t g_dpidr = 0;
static int g_connected = 0;

/* ------------------------------------------------------------------ */
static inline long now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000000000L + ts.tv_nsec;
}

static void delay_ns(long ns)
{
    long t0 = now_ns();
    while (now_ns() - t0 < ns)
        ;
}

static inline void clk(int level)   { lgGpioWrite(g_h, g_swclk, level); }
static inline void io_write(int v)  { lgGpioWrite(g_h, g_swdio, v); }  /* open-drain: 1=HiZ */
static inline int  io_read(void)    { return lgGpioRead(g_h, g_swdio); }

static int parity_of(uint32_t v)
{
    int p = 0;
    while (v) { p ^= v & 1; v >>= 1; }
    return p;
}

/* Drive one bit: IO valid while clk low; target samples on clk rising edge. */
static void bit_out(int b)
{
    clk(0);
    io_write(b);
    delay_ns(g_half_ns);
    clk(1);
    delay_ns(g_half_ns);
}

/* Sample one bit. The target drives SWDIO on the clk falling edge, so we
 * give the line a moment to settle after the edge before sampling (still
 * within the clk-low phase, i.e. before the rising edge the receiver uses).
 * Sampling too close to the falling edge reads stale/mid-transition data and
 * corrupts the 32-bit data phase. */
static int bit_in(void)
{
    clk(0);
    delay_ns(g_half_ns);
    int b = io_read();
    clk(1);
    delay_ns(g_half_ns);
    return b;
}

/* One clock cycle with the line released (turnaround). */
static void bit_trn(void)
{
    clk(0);
    delay_ns(g_half_ns);
    clk(1);
    delay_ns(g_half_ns);
}

static void seq_bits(const uint8_t *s, int n)
{
    for (int i = 0; i < n; i++)
        for (int b = 0; b < 8; b++)
            bit_out((s[i] >> b) & 1);
}

/* Line reset: >=50 clk with SWDIO high, then idle-low cycles. */
static void line_reset(void)
{
    static const uint8_t seq[] = { 0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x00 };
    seq_bits(seq, sizeof(seq));
}

/* JTAG-to-SWD switch sequence (required if the target DP is in JTAG mode). */
static void jtag_to_swd(void)
{
    static const uint8_t seq[] = {
        0xff,0xff,0xff,0xff,0xff,0xff,0xff,
        0x9e, 0xe7,
        0xff,0xff,0xff,0xff,0xff,0xff,0xff,
        0x00,
    };
    seq_bits(seq, sizeof(seq));
}

/* ------------------------------------------------------------------ */
/* One complete SWD transaction (fixed-length frame, never truncated).
 * Returns ACK (ACK_OK/ACK_WAIT/ACK_FAULT) or 0 on an unparseable ACK. */
static int swd_trace;  /* cached RPI_STLINK_TRACE */

static int swd_once(int is_ap, int is_read, uint8_t addr4, uint32_t wdata,
                    uint32_t *rdata, int *perr)
{
    uint8_t cmd = 0x01 | 0x80;        /* START | PARK */
    if (is_ap)   cmd |= 0x02;         /* APnDP */
    if (is_read) cmd |= 0x04;         /* RnW   */
    cmd |= (uint8_t)((addr4 & 0xC) << 1);   /* A[3:2] */
    if (parity_of(cmd & 0x1E)) cmd |= 0x20; /* parity of bits 1..4 */
    if (perr) *perr = 0;

    for (int i = 0; i < 8; i++)       /* request phase (host driven) */
        bit_out((cmd >> i) & 1);
    /* line is now released (last request bit is PARK=1 -> HiZ) */

    int ack;
    if (is_read) {
        bit_in();                      /* TRN */
        int b0 = bit_in(), b1 = bit_in(), b2 = bit_in();
        ack = b0 | (b1 << 1) | (b2 << 2);
        uint32_t v = 0;
        for (int i = 0; i < 32; i++)   /* data phase (always clocked) */
            if (bit_in()) v |= (1U << i);
        int p = bit_in();              /* parity */
        bit_in();                       /* trailing TRN */
        if (ack == ACK_OK && perr && p != parity_of(v)) *perr = 1;
        if (rdata) *rdata = v;
        if (swd_trace)
            fprintf(stderr, "swd: [rd ap=%d a=%02x] ack=%d v=%08x perr=%d\n",
                    is_ap, addr4, ack, v, perr ? *perr : 0);
        return ack;
    } else {
        bit_in();                      /* TRN */
        int b0 = bit_in(), b1 = bit_in(), b2 = bit_in();
        ack = b0 | (b1 << 1) | (b2 << 2);
        bit_trn();                     /* released turnaround */
        for (int i = 0; i < 32; i++)   /* data phase (always driven) */
            bit_out((wdata >> i) & 1);
        bit_out(parity_of(wdata));
        io_write(1);                   /* release line for idle */
        if (swd_trace)
            fprintf(stderr, "swd: [wr ap=%d a=%02x w=%08x] ack=%d\n",
                    is_ap, addr4, wdata, ack);
        return ack;
    }
}

/* Transaction with retry, following the ADIv5 error-recovery rules
 * (IHI0031, "Protocol errors, SW-DP only") plus what this target needs:
 *
 *  - A WAIT/FAULT/junk ACK can leave the DP in a deferred state: sticky
 *    errors set, or a pending AP transaction that makes it defer or fault
 *    every later access. Only an ABORT write clears that state — but an
 *    ABORT sent immediately after the bad ACK gets no response at all.
 *  - The DP re-arms with an IDCODE read (ADIv5: "request a read of the
 *    IDCODE register to ensure the Debug Port is responsive"). After the
 *    IDCODE read the DP accepts the ABORT again.
 *
 * So the recovery for any non-OK ACK is: (line reset if the ACK was junk)
 * back off, IDCODE read, ABORT write, then retry the original access.
 * Returns 0 on success, negative on failure. */
static int swd_xfer(int is_ap, int is_read, uint8_t addr4, uint32_t wdata,
                    uint32_t *rdata, int *perr)
{
    for (int attempt = 0; attempt < 20; attempt++) {
        uint32_t v = 0;
        int ack = swd_once(is_ap, is_read, addr4, wdata, &v, perr);
        if (ack == ACK_OK) {
            if (rdata) *rdata = v;
            return 0;
        }

        if (ack != ACK_WAIT && ack != ACK_FAULT) {
            /* junk ACK (0/7): line desynced or DP not responding —
             * resync the SWD state machine first */
            line_reset();
            delay_ns(2000000);
        } else {
            delay_ns(1000000);
        }

        /* re-arm the DP, then clear sticky errors / pending AP state */
        {
            uint32_t id;
            int e = 0;
            swd_once(0, 1, DP_IDCODE, 0, &id, &e);
        }
        delay_ns(200000);
        {
            uint32_t d;
            int e = 0;
            swd_once(0, 0, DP_ABORT, ABORT_CLEAR_STICKY, &d, &e);
        }
        delay_ns(200000);
    }
    return -1;
}

/* ------------------------------------------------------------------ */
/* Posted-write barrier.
 *
 * AP register writes (and the DP SELECT that precedes them) are posted: the
 * target ACKs before the write has propagated. Reading DP RDBUFF while an AP
 * write is still in flight makes this target stop responding (hard hang), and
 * an AP read issued right after a SELECT write can observe the stale AP
 * selection. Inserting a pure-DP read (CTRL/STAT, which never touches the AP
 * bus) between writes and the next AP/RDBUFF access lets the posted write
 * settle and keeps the chain in sync. Best-effort: a failed sync is ignored. */
static void swd_posted_sync(void)
{
    uint32_t v;
    int e = 0;

    swd_xfer(0, 1, 0x04 /* CTRL/STAT */, 0, &v, &e);
}

int swd_dp_read(uint8_t addr, uint32_t *val)
{
    int e = 0;
    return swd_xfer(0, 1, addr, 0, val, &e) ? -1 : (e ? -2 : 0);
}

int swd_dp_write(uint8_t addr, uint32_t val)
{
    int e = 0; uint32_t d;
    return swd_xfer(0, 0, addr, val, &d, &e) ? -1 : 0;
}

int swd_ap_read(uint8_t apsel, uint8_t addr, uint32_t *val)
{
    int e = 0; uint32_t d;
    uint32_t sel = ((uint32_t)apsel << 24) | (addr & 0xF0);
    if (swd_xfer(0, 0, DP_SELECT, sel, &d, &e)) return -1;
    swd_posted_sync();   /* let the (posted) SELECT write apply */
    /*
     * ALL AP reads are posted on this target (verified on the wire): the
     * data phase of the read transaction carries the PREVIOUS result and
     * this read's value lands in DP RDBUFF once the access completes — an
     * IDR read returns a stale data phase while the real IDR appears only
     * in RDBUFF. Flush with a RDBUFF read so callers get the completed
     * value; this is what real ST-Link firmware does internally (ARM
     * IHI0031 / forum answer ka16363). A RDBUFF read after an AP *read*
     * is the safe pattern — the hard hang applies only to RDBUFF reads
     * while an AP *write* is in flight (swd_ap_write settles those via
     * its posted-write barrier).
     */
    if (swd_xfer(1, 1, addr, 0, &d, &e)) return -1;
    return swd_dp_read(DP_RDBUFF, val);
}

int swd_ap_write(uint8_t apsel, uint8_t addr, uint32_t val)
{
    int e = 0; uint32_t d;
    uint32_t sel = ((uint32_t)apsel << 24) | (addr & 0xF0);
    if (swd_xfer(0, 0, DP_SELECT, sel, &d, &e)) return -1;
    if (swd_xfer(1, 0, addr, val, &d, &e)) return -1;
    swd_posted_sync();   /* let the posted AP write settle */
    return 0;
}

uint32_t swd_dpidr(void) { return g_dpidr; }

/* Power up the debug/system domains and clear sticky errors (OpenOCD
 * dap_dp_init equivalent). Returns 0 on success.
 *
 * If the domains are already up, CTRL/STAT is left untouched: writing
 * the power-up bits has been observed to wedge this target's SWD port
 * (the DP answers WAIT and then stops responding until re-armed). */
static int dp_power_up(void)
{
    uint32_t v;
    if (swd_dp_read(DP_CTRL_STAT, &v) == 0 &&
        (v & (CST_CDBGPWRUPACK|CST_CSYSPWRUPACK)) ==
        (CST_CDBGPWRUPACK|CST_CSYSPWRUPACK))
        return 0;   /* already powered — do not touch CTRL/STAT */

    if (swd_dp_write(DP_CTRL_STAT,
            CST_CDBGPWRUPREQ|CST_CSYSPWRUPREQ|CST_SSTICKYERR|CST_SSTICKYORUN))
        return -1;
    swd_dp_read(DP_CTRL_STAT, &v);
    if (swd_dp_write(DP_CTRL_STAT, CST_CDBGPWRUPREQ|CST_CSYSPWRUPREQ))
        return -1;
    for (int i = 0; i < 1000; i++) {
        swd_dp_read(DP_CTRL_STAT, &v);
        if ((v & (CST_CDBGPWRUPACK|CST_CSYSPWRUPACK)) ==
            (CST_CDBGPWRUPACK|CST_CSYSPWRUPACK))
            return 0;
        delay_ns(100000);
    }
    return -1; /* power domains never acknowledged */
}

int swd_connect(void)
{
    int e = 0; uint32_t d;
    /* Switch the (possibly JTAG-mode) DP to SWD, then line reset. */
    jtag_to_swd();
    line_reset();
    /* Reading DPIDR takes the link out of reset. */
    if (swd_xfer(0, 1, DP_IDCODE, 0, &g_dpidr, &e)) return -1;
    if (e) return -2; /* parity */
    /* Clear any sticky errors from the connect sequences. */
    swd_once(0, 0, DP_ABORT, ABORT_CLEAR_STICKY, &d, &e);
    if (dp_power_up()) return -3;
    g_connected = 1;
    return 0;
}

void swd_drive_nrst(int level)
{
    if (g_rst >= 0) lgGpioWrite(g_h, g_rst, level ? 1 : 0);
}

int swd_nrst_level(void)
{
    return (g_rst >= 0) ? lgGpioRead(g_h, g_rst) : -1;
}

int swd_set_freq(int khz)
{
    if (khz <= 0) khz = 100;
    if (khz > 400) khz = 400;   /* lgpio bit-bang practical ceiling */
    if (khz < 20)  khz = 20;
    g_half_ns = 500000L / khz;   /* half period in ns */
    return khz;
}

int swd_init(int swdio, int swclk, int rst)
{
    g_swdio = swdio; g_swclk = swclk; g_rst = rst;
    swd_trace = getenv("RPI_STLINK_TRACE") ? 1 : 0;

    g_h = lgGpiochipOpen(0);
    if (g_h < 0) {
        fprintf(stderr, "rpi-stlink: lgGpiochipOpen failed (%d)\n", g_h);
        return -1;
    }
    /* SWDIO: open-drain + pull-up. MUST initialise to 0 so gpiolib applies
     * the bias (claiming an open-drain line high skips the pull-up). */
    if (lgGpioClaimOutput(g_h, LG_SET_OPEN_DRAIN | LG_SET_PULL_UP, g_swdio, 0) < 0) {
        fprintf(stderr, "rpi-stlink: claim SWDIO (gpio %d) failed\n", g_swdio);
        return -1;
    }
    if (lgGpioClaimOutput(g_h, 0, g_swclk, 0) < 0) {
        fprintf(stderr, "rpi-stlink: claim SWCLK (gpio %d) failed\n", g_swclk);
        return -1;
    }
    if (lgGpioClaimOutput(g_h, 0, g_rst, 1) < 0) {   /* nRST idle high */
        fprintf(stderr, "rpi-stlink: claim RST (gpio %d) failed\n", g_rst);
        return -1;
    }
    return 0;
}

void swd_deinit(void)
{
    if (g_h < 0) return;
    if (g_swdio >= 0) lgGpioFree(g_h, g_swdio);
    if (g_swclk >= 0) lgGpioFree(g_h, g_swclk);
    if (g_rst   >= 0) lgGpioFree(g_h, g_rst);
    lgGpiochipClose(g_h);
    g_h = g_swdio = g_swclk = g_rst = -1;
    g_connected = 0;
}
