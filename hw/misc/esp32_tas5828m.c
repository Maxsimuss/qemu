/*
 * Virtual TI TAS5828M Class-D amplifier for ESP32 board tests.
 *
 * Control port: TAS5828M datasheet SLASEX7 (DIE_ID 0x95; note TI E2E reports
 * silicon reading 0x98).
 * DSP data path: TAS5828M Process Flows SLUUDB4, Process
 * Flow 1 (48 kHz stereo): SDIN -> input mixer -> 12 BQs/channel -> volume.
 *
 * The device is an electrical peer. It never touches the ESP32 I2C or I2S
 * controllers: it listens to the *resolved* GPIO pad nodes (after GPIO matrix,
 * IO MUX, pulls and external drivers) and drives SDA only as open drain
 * through an external-driver slot of the GPIO model.
 *
 * I2C (7-bit address 0x61 by default): first byte
 * after the address phase is the register pointer with auto-increment
 * (sequential write/read). Register 0x00 selects the page in every book;
 * register 0x7F selects the book only on page 0. On nonzero DSP pages,
 * register 0x7F is data. At the page boundary, I2C_PAGE_AUTO_INC selects
 * either register 0x08 of the next page or register 0x00 of the same page.
 *
 * Book 0 page 0 (reset values): 0x01 RESET_CTRL (0x00) W auto-clear
 * only; 0x02 DEVICE_CTRL1 (0x00); 0x03 DEVICE_CTRL2 (0x10) DIS_DSP/MUTE/
 * STATE_CTL (00 Deep Sleep, 01 Sleep, 10 Hi-Z, 11 PLAY); 0x04 (0x00);
 * 0x05 (0x44); 0x0F (0x00); 0x28 SIG_CH_CTRL (0x00, 0 = auto);
 * 0x29 (0x00); 0x30 (0x00); 0x31 (0x00); 0x33 SAP_CTRL1 (0x02) I2S only,
 * 16/24/32-bit, shift 0; 0x34 (0x00); 0x35 SAP_CTRL3 (0x11);
 * 0x37 FS_MON / 0x38 BCK_MON / 0x39 CLKDET_STATUS (RO, measured);
 * 0x40 (0x01); 0x41/0x52/0x55-0x5D/0x6D-0x6F undocumented RW storage;
 * 0x46 (0x01); 0x4C DIG_VOL (0x30, 0 dB, 0.5 dB steps, 0xFF mute);
 * 0x4E (0x33); 0x4F (0x30); 0x50 (0x00); 0x51 (0x00); 0x53 (0x00);
 * 0x54 AGAIN (0x00, stored, not applied to WAV); 0x5E PVDD_ADC (RO 0);
 * 0x60-0x66 GPIO (0x00); 0x67 DIE_ID (RO 0x95); 0x68 POWER_STATE (RO,
 * mirrors STATE_CTL); 0x69 (RO 0); 0x6A-0x6C (0x00); 0x70/0x71/0x72/0x73
 * faults (RO 0 except latched clock fault in 0x71 bit 2); 0x74-0x77 (0x00);
 * 0x78 FAULT_CLEAR (W, 0x80 clears clock fault). Unlisted book-0 offsets
 * are reserved (write ignored, read 0, warning on every access).
 *
 * DSP books: 0x8C pages 0x06 (GangEQ 0x5C, BypassEQ 0x60, vol L 0x64 /
 * vol R 0x68 9.23 default 1.0), 0x09 (mixer ltl 0x74, rtl 0x78,
 * ltr 0x7C 9.23) + 0x0A (rtr 0x08 9.23); other 0x8C/0x78 locations are
 * stored RAM and read back verbatim (DRC/AGL/DPEQ/clipper/crossbar are
 * passthrough — explicit gaps). 0xAA pages 0x01-0x05 hold 12 BQs/channel,
 * 5 x 5.27 coefficients each (B0, B1, B2, A1, A2), default B0 = 1.0.
 * BQ layout: L BQ1-4 p1 0x30.., L BQ5-10 p2 0x08.., L BQ11-12 p3 0x08..,
 * R BQ1-4 p3 0x30.., R BQ5-10 p4 0x08.., R BQ11-12 p5 0x08...
 * Book 0x78 page 0x06 regs 0x54-0x5B report per-channel peak-hold level
 * meters (1.31, best effort — exact meter ballistics undocumented).
 *
 * DSP path per frame (float): I2S slots -> [-1,1) -> input mixer (9.23)
 * -> 12 x DF1 BQ per channel (Q5.27 coefficients apply directly:
 * y = B0*x0 + B1*x1 + B2*x2 + A1*y1 + A2*y2; skipped when BypassEQ,
 * right uses left bank when
 * GangEQ) -> channel volume (9.23) -> DIG_VOL -> SAP dpath -> hard clip ->
 * WAV. DPEQ/DRC/AGL/clipper/crossbar are passthrough; proprietary DSP
 * processing is outside this external-device model's scope.
 *
 * I2S (Philips slave, MSB first, BCLK rising edge, WS low = left): slot
 * width from SAP_CTRL1 (16/24/32). FS_MON/BCK_MON/CLKDET_STATUS derive
 * from measured WS/BCLK; a programmed SIG/SAP format disagreeing with
 * measurement latches the clock fault. Frames store to WAV only in PLAY
 * with DSP out of reset.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "hw/qdev-properties.h"
#include "hw/gpio/esp32_gpio.h"
#include "hw/irq.h"
#include "migration/vmstate.h"
#include "sysemu/sysemu.h"

#define TYPE_ESP32_TAS5828M "esp32-tas5828m"
OBJECT_DECLARE_SIMPLE_TYPE(Esp32Tas5828m, ESP32_TAS5828M)

#define R_RESET_CTRL      0x01
#define R_DEVICE_CTRL1    0x02
#define R_DEVICE_CTRL2    0x03
#define R_PAGE_AUTO_INC   0x0F
#define R_SIG_CH_CTRL     0x28
#define R_SAP_CTRL1       0x33
#define R_SAP_CTRL2       0x34
#define R_SAP_CTRL3       0x35
#define R_FS_MON          0x37
#define R_BCLK_MON        0x38
#define R_CLKDET_STATUS   0x39
#define R_DIG_VOL         0x4C
#define R_DIE_ID          0x67
#define R_POWER_STATE     0x68
#define R_GLOBAL_FAULT1   0x71
#define R_FAULT_CLEAR     0x78
#define R_SET_PAGE        0x00
#define R_SET_BOOK        0x7F

#define BOOK_CTRL 0x00
#define BOOK_LVL  0x78
#define BOOK_DSP  0x8C
#define BOOK_BQ   0xAA

#define STATE_DEEP_SLEEP 0x00
#define STATE_SLEEP      0x01
#define STATE_HIZ        0x02
#define STATE_PLAY       0x03

#define GF1_CLOCK_FAULT BIT(2)
#define CS_BCLK_VALID    BIT(1)
#define CS_FS_VALID      BIT(0)
#define CS_BCLK_MISSING  BIT(2)
#define CS_PLL_LOCKED    BIT(3)

#define WAV_HEADER_SIZE 44
#define STAGE_SIZE 65536
#define FLUSH_MS 250
#define GAP_BIT_PERIODS 16
#define NBQ 12

enum I2cPhase {
    I2C_IDLE, I2C_ADDRESS, I2C_WRITE, I2C_READ,
    I2C_ACK_SETUP, I2C_ACK_CLOCK, I2C_ACK_END,
    I2C_READ_ACK_SETUP, I2C_READ_ACK, I2C_READ_ACK_END, I2C_IGNORE,
};

enum PadIndex {
    PIN_SDA, PIN_SCL, PIN_BCLK, PIN_WS, PIN_DATA, PIN_COUNT,
};

enum PdnState { PDN_TIED_HIGH, PDN_LOW, PDN_HIGH, PDN_INDETERMINATE };


/* (page, base) of the 12 BQs per channel in book 0xAA. */
static const uint8_t bq_map[2][NBQ][2] = {
    {{1, 0x30}, {1, 0x44}, {1, 0x58}, {1, 0x6C},
     {2, 0x08}, {2, 0x1C}, {2, 0x30}, {2, 0x44},
     {2, 0x58}, {2, 0x6C}, {3, 0x08}, {3, 0x1C}},
    {{3, 0x30}, {3, 0x44}, {3, 0x58}, {3, 0x6C},
     {4, 0x08}, {4, 0x1C}, {4, 0x30}, {4, 0x44},
     {4, 0x58}, {4, 0x6C}, {5, 0x08}, {5, 0x1C}},
};

struct Esp32Tas5828m {
    DeviceState parent;

    Esp32GpioState *gpio;
    char *wav;
    uint32_t pad[PIN_COUNT];
    uint32_t pdn_pad;
    enum PdnState pdn_state;
    qemu_irq pdn_sink;
    uint32_t driver_slot;
    uint32_t address;
    uint64_t max_bytes;
    bool pullups;

    uint8_t ctrl[256];
    uint8_t cur_book, cur_page;
    bool clock_fault;
    /* DSP RAM: book 0x8C pages 0x00-0x0C, book 0xAA pages 0x00-0x08,
     * book 0x78 page 0x06 (level meters live here). */
    uint8_t ram8c[13][256];
    uint8_t ramaa[9][256];
    uint8_t ram78[256];
    char *coefficient_safety;
    uint8_t bq_write_page, bq_write_base, bq_write_start;
    unsigned bq_write_count;
    bool bq_write_active;
    bool trace_partial;     /* register write log: DSP word not complete */
    /* DF1 state per channel per BQ: x1, x2, y1, y2. */
    double bq_state[2][NBQ][4];
    bool dsp_dirty;
    bool bq_all_zero;
    bool bq_identity[2][NBQ];
    double bq_coef_cache[2][NBQ][5];
    double mix_ltl, mix_rtl, mix_ltr, mix_rtr;
    double ch_vol[2];
    uint32_t peak[2];

    uint8_t phase, next, bits, shift, pointer;
    bool ack, expect_pointer, first_data;

    uint8_t level[PIN_COUNT];
    qemu_irq sink[PIN_COUNT];

    uint64_t bclk_rises;
    int64_t last_bclk_ns;
    bool bclk_seen;
    uint32_t stream_edges;
    bool synced, provisional, ws_prev, left_valid, frame_bad, data_bad;
    bool snap_valid, interval_ok, pending_valid;
    bool right_slot;
    unsigned slot_bits;
    uint32_t slot_shift;
    uint32_t left_value, pending_left, pending_right;
    int64_t snap_ns;
    uint64_t snap_bclk;
    uint32_t meas_rate;
    uint32_t meas_bclk_ratio;
    bool meas_valid;

    int fd;
    bool header_failed;
    uint64_t data_bytes;
    uint32_t wav_rate;
    uint8_t *stage;
    uint32_t stage_len;
    QEMUTimer *flush_timer;
    Notifier exit_notifier;
    uint32_t frames;
};

static inline bool level_binary(uint8_t level)
{
    return level == ESP32_PAD_LOW || level == ESP32_PAD_HIGH;
}

static unsigned tas_depth(Esp32Tas5828m *s)
{
    switch (s->ctrl[R_SAP_CTRL1] & 3) {
    case 0: return 16;
    case 2: return 24;
    case 3: return 32;
    default: return 0;
    }
}

static uint32_t tas_rate_hz(Esp32Tas5828m *s)
{
    return s->wav_rate ? s->wav_rate : 48000;
}

static int32_t be32(const uint8_t *p)
{
    uint32_t v = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 |
                 (uint32_t)p[2] << 8 | p[3];
    return (int32_t)v;
}

static double f5_27(int32_t v) { return v / 134217728.0; }
static double f9_23(int32_t v) { return v / 8388608.0; }


/* ------------------------------------------------------------- WAV file */

static void wav_header(Esp32Tas5828m *s, uint8_t h[WAV_HEADER_SIZE], bool final)
{
    uint32_t rate = tas_rate_hz(s);
    unsigned depth = tas_depth(s);
    if (!depth) {
        depth = 32;
    }
    uint32_t bytes = depth / 8;
    uint32_t align = bytes * 2;
    uint64_t data = MIN(s->data_bytes, UINT32_MAX - 64);
    uint64_t riff = 36 + data + ((final && (data & 1)) ? 1 : 0);

    memcpy(h, "RIFF", 4);
    stl_le_p(h + 4, riff);
    memcpy(h + 8, "WAVEfmt ", 8);
    stl_le_p(h + 16, 16);
    stw_le_p(h + 20, 1);
    stw_le_p(h + 22, 2);
    stl_le_p(h + 24, rate);
    stl_le_p(h + 28, rate * align);
    stw_le_p(h + 32, align);
    stw_le_p(h + 34, depth);
    memcpy(h + 36, "data", 4);
    stl_le_p(h + 40, data);
}

static bool wav_write_header(Esp32Tas5828m *s, bool final)
{
    uint8_t h[WAV_HEADER_SIZE];

    wav_header(s, h, final);
    if (lseek(s->fd, 0, SEEK_SET) < 0 ||
        qemu_write_full(s->fd, h, sizeof(h)) != sizeof(h) ||
        lseek(s->fd, 0, SEEK_END) < 0) {
        return false;
    }
    return true;
}

static void wav_fail(Esp32Tas5828m *s, const char *what)
{
    if (!s->header_failed) {
        error_report("esp32-tas5828m: %s '%s': %s", what, s->wav,
                     strerror(errno));
    }
    s->header_failed = true;
}

static void wav_flush(Esp32Tas5828m *s)
{
    if (s->fd < 0) {
        return;
    }
    if (s->stage_len &&
        qemu_write_full(s->fd, s->stage, s->stage_len) != s->stage_len) {
        wav_fail(s, "cannot write");
    }
    s->stage_len = 0;
    if (!wav_write_header(s, false)) {
        wav_fail(s, "cannot update header of");
    }
    timer_del(s->flush_timer);
}

static void wav_close(Esp32Tas5828m *s)
{
    if (s->fd < 0) {
        return;
    }
    wav_flush(s);
    if (s->data_bytes & 1) {
        static const uint8_t pad;
        if (qemu_write_full(s->fd, &pad, 1) != 1) {
            wav_fail(s, "cannot pad");
        }
    }
    if (!wav_write_header(s, true)) {
        wav_fail(s, "cannot finalize header of");
    }
    if (close(s->fd) < 0) {
        wav_fail(s, "cannot close");
    }
    s->fd = -1;
}

static void wav_open(Esp32Tas5828m *s)
{
    s->data_bytes = 0;
    s->frames = 0;
    s->stage_len = 0;
    s->header_failed = false;
    if (!s->wav) {
        return;
    }
    s->fd = qemu_open_old(s->wav, O_WRONLY | O_CREAT | O_TRUNC | O_BINARY,
                          0644);
    if (s->fd < 0) {
        wav_fail(s, "cannot open");
        return;
    }
    if (!wav_write_header(s, false)) {
        wav_fail(s, "cannot write header of");
        close(s->fd);
        s->fd = -1;
    }
}

static void flush_timer_cb(void *opaque)
{
    wav_flush(opaque);
}

static void exit_notify(Notifier *n, void *data)
{
    Esp32Tas5828m *s = container_of(n, Esp32Tas5828m, exit_notifier);

    wav_close(s);
}

static void store_sample(Esp32Tas5828m *s, uint32_t value, unsigned bytes)
{
    for (unsigned i = 0; i < bytes; i++) {
        s->stage[s->stage_len++] = value >> (8 * i);
    }
}

static bool store_frame(Esp32Tas5828m *s, uint32_t left, uint32_t right)
{
    unsigned depth = tas_depth(s);
    unsigned bytes, size;

    if (!depth) {
        return true;
    }
    bytes = depth / 8;
    size = bytes * 2;
    if (s->data_bytes + size + WAV_HEADER_SIZE > s->max_bytes) {
        wav_close(s);
        return false;
    }
    s->frames++;
    s->data_bytes += size;
    if (s->fd < 0) {
        return true;
    }
    store_sample(s, left, bytes);
    store_sample(s, right, bytes);
    if (s->stage_len + 8 > STAGE_SIZE) {
        wav_flush(s);
    } else if (!timer_pending(s->flush_timer)) {
        timer_mod(s->flush_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + FLUSH_MS);
    }
    return true;
}

/* ---------------------------------------------------------- DSP path */

static double dig_vol_lut[256];
static bool dig_vol_lut_ready;

static void init_dig_vol_lut(void)
{
    if (dig_vol_lut_ready) {
        return;
    }
    for (unsigned dv = 0; dv < 256; dv++) {
        dig_vol_lut[dv] = (dv == 0xFF) ? 0.0 :
            pow(10.0, (0x30 - (int)dv) * 0.5 / 20.0);
    }
    dig_vol_lut_ready = true;
}

static void dsp_refresh_cache(Esp32Tas5828m *s)
{
    s->mix_ltl = f9_23(be32(&s->ram8c[9][0x74]));
    s->mix_rtl = f9_23(be32(&s->ram8c[9][0x78]));
    s->mix_ltr = f9_23(be32(&s->ram8c[9][0x7C]));
    s->mix_rtr = f9_23(be32(&s->ram8c[10][0x08]));
    s->ch_vol[0] = f9_23(be32(&s->ram8c[6][0x64]));
    s->ch_vol[1] = f9_23(be32(&s->ram8c[6][0x68]));
    for (unsigned bank = 0; bank < 2; bank++) {
        for (unsigned b = 0; b < NBQ; b++) {
            uint8_t page = bq_map[bank][b][0];
            uint8_t base = bq_map[bank][b][1];
            double *c = s->bq_coef_cache[bank][b];
            for (unsigned k = 0; k < 5; k++) {
                c[k] = f5_27(be32(&s->ramaa[page][base + 4 * k]));
            }
            s->bq_identity[bank][b] = c[0] == 1.0 && c[1] == 0.0 &&
                c[2] == 0.0 && c[3] == 0.0 && c[4] == 0.0;
        }
    }
    s->dsp_dirty = false;
}

static inline double run_bq(Esp32Tas5828m *s, unsigned ch, unsigned bank,
                            unsigned bq, double x)
{
    double *st = s->bq_state[ch][bq];
    if (s->bq_identity[bank][bq]) {
        st[1] = st[0];
        st[0] = x;
        st[3] = st[2];
        st[2] = x;
        return x;
    }
    const double *c = s->bq_coef_cache[bank][bq];
    double y = c[0] * x +
               c[1] * st[0] +
               c[2] * st[1] +
               c[3] * st[2] +
               c[4] * st[3];
    st[1] = st[0];
    st[0] = x;
    st[3] = st[2];
    st[2] = y;
    return y;
}

/* Full DSP path for one stereo frame. Returns 0 when muted/dpath-zeroed. */
static void dsp_process(Esp32Tas5828m *s, double inL, double inR,
                        double *outL, double *outR)
{
    if (s->dsp_dirty) {
        dsp_refresh_cache(s);
    }
    if (inL == 0.0 && inR == 0.0 && s->bq_all_zero) {
        *outL = 0.0;
        *outR = 0.0;
        return;
    }
    double l = inL * s->mix_ltl + inR * s->mix_rtl;
    double r = inL * s->mix_ltr + inR * s->mix_rtr;

    if (s->ram8c[6][0x60] == 0) {
        unsigned rbank = (s->ram8c[6][0x5C] != 0) ? 0 : 1;
        if (l != 0.0 || r != 0.0) {
            s->bq_all_zero = false;
        }
        for (unsigned b = 0; b < NBQ; b++) {
            l = run_bq(s, 0, 0, b, l);
        }
        for (unsigned b = 0; b < NBQ; b++) {
            r = run_bq(s, 1, rbank, b, r);
        }
    }
    l *= s->ch_vol[0];
    r *= s->ch_vol[1];
    uint8_t dv = s->ctrl[R_DIG_VOL];
    if (s->ctrl[R_DEVICE_CTRL2] & BIT(3)) {
        dv = 0xFF;
    }
    double dg = dig_vol_lut[dv];
    l *= dg;
    r *= dg;
    uint8_t dpath = s->ctrl[R_SAP_CTRL3];
    double sl = l, sr = r;
    switch ((dpath >> 4) & 3) {
    case 0: sl = 0.0; break;
    case 1: sl = l; break;
    case 2: sl = r; break;
    default: break;
    }
    switch (dpath & 3) {
    case 0: sr = 0.0; break;
    case 1: sr = r; break;
    case 2: sr = l; break;
    default: break;
    }
    /* Output clipper (passthrough model with hard clip). */
    *outL = CLAMP(sl, -1.0, 1.0 - 1.0 / 2147483648.0);
    *outR = CLAMP(sr, -1.0, 1.0 - 1.0 / 2147483648.0);
    /* Peak-hold level meters (1.31, best effort). */
    uint32_t pl = *outL < 0 ? (uint32_t)(-*outL * 2147483648.0) :
                              (uint32_t)(*outL * 2147483648.0);
    uint32_t pr = *outR < 0 ? (uint32_t)(-*outR * 2147483648.0) :
                              (uint32_t)(*outR * 2147483648.0);
    if (pl > s->peak[0]) {
        s->peak[0] = pl;
    }
    if (pr > s->peak[1]) {
        s->peak[1] = pr;
    }
}

/* -------------------------------------------------------------- decoding */

static void lose_sync(Esp32Tas5828m *s, bool noisy, const char *why)
{
    if (noisy) {
        qemu_log_mask(LOG_GUEST_ERROR, "esp32-tas5828m: %s\n", why);
    }
    s->synced = false;
    s->provisional = false;
    s->snap_valid = false;
    s->interval_ok = false;
    s->pending_valid = false;
    s->left_valid = false;
    s->frame_bad = false;
    s->data_bad = false;
    s->slot_bits = 0;
    s->slot_shift = 0;
}

static uint32_t rate_code(uint32_t hz)
{
    switch (hz) {
    case 8000: return 0x02;
    case 16000: return 0x04;
    case 32000: return 0x06;
    case 44100: return 0x08;
    case 48000: return 0x09;
    case 88200: return 0x0A;
    case 96000: return 0x0B;
    case 176400: return 0x0C;
    case 192000: return 0x0D;
    default: return 0x00;
    }
}

static void update_measurements(Esp32Tas5828m *s, uint32_t rate_hz,
                                uint32_t bclk_ratio)
{
    s->meas_rate = rate_hz;
    s->meas_bclk_ratio = bclk_ratio;
    s->meas_valid = rate_hz && bclk_ratio >= 32 && bclk_ratio <= 512;
    if (s->meas_valid) {
        s->wav_rate = rate_hz;
    }
    bool mismatch = false;
    uint8_t sig = s->ctrl[R_SIG_CH_CTRL];
    uint8_t bclk_cfg = (sig >> 4) & 0xF;
    uint8_t fs_cfg = sig & 0xF;
    if (bclk_cfg) {
        uint32_t expect = 0;
        switch (bclk_cfg) {
        case 0x3: expect = 32; break;
        case 0x5: expect = 64; break;
        case 0x7: expect = 128; break;
        case 0x9: expect = 256; break;
        case 0xB: expect = 512; break;
        default: expect = 0xFFFFFFFF; break;
        }
        if (expect != bclk_ratio) {
            mismatch = true;
        }
    }
    if (fs_cfg) {
        /* TAS5828M manual codes (0100/0010 reserved). */
        uint32_t expect_hz = 0xFFFFFFFF;
        switch (fs_cfg) {
        case 0x6: expect_hz = 32000; break;
        case 0x8: expect_hz = 44100; break;
        case 0x9: expect_hz = 48000; break;
        case 0xA: expect_hz = 88200; break;
        case 0xB: expect_hz = 96000; break;
        case 0xC: expect_hz = 176400; break;
        case 0xD: expect_hz = 192000; break;
        default: break;
        }
        if (expect_hz != rate_hz) {
            mismatch = true;
        }
    }
    if (((s->ctrl[R_SAP_CTRL1] >> 4) & 3) != 0 || tas_depth(s) == 0 ||
        s->ctrl[R_SAP_CTRL2] != 0) {
        mismatch = true;
    }
    if (s->meas_valid && tas_depth(s) && bclk_ratio != 2 * tas_depth(s)) {
        mismatch = true;
    }
    if (mismatch && s->meas_valid) {
        if (!s->clock_fault) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "esp32-tas5828m: clock/format mismatch "
                          "rate=%u ratio=%u\n", rate_hz, bclk_ratio);
        }
        s->clock_fault = true;
    }
}

static void ws_fell(Esp32Tas5828m *s, int64_t now)
{
    s->interval_ok = false;
    if (s->snap_valid) {
        uint64_t dt = now - s->snap_ns;
        uint64_t dbclk = s->bclk_rises - s->snap_bclk;
        uint32_t rate_hz = 0;
        if (dt > 0) {
            static const uint32_t rates[] = {8000, 16000, 32000, 44100,
                                             48000, 88200, 96000, 176400,
                                             192000};
            for (unsigned i = 0; i < ARRAY_SIZE(rates); i++) {
                uint64_t expect = 1000000000ull / rates[i];
                uint64_t diff = dt > expect ? dt - expect : expect - dt;
                if (diff * 100 <= expect) {
                    rate_hz = rates[i];
                    break;
                }
            }
        }
        if (rate_hz && dbclk >= 32 && dbclk <= 512) {
            update_measurements(s, rate_hz, dbclk);
            s->interval_ok = !s->clock_fault;
        } else {
            update_measurements(s, 0, dbclk);
        }
    }
    s->snap_valid = true;
    s->snap_ns = now;
    s->snap_bclk = s->bclk_rises;
}

static bool in_play(Esp32Tas5828m *s)
{
    return (s->pdn_state == PDN_TIED_HIGH || s->pdn_state == PDN_HIGH) &&
           (s->ctrl[R_DEVICE_CTRL2] & 3) == STATE_PLAY &&
           !(s->ctrl[R_DEVICE_CTRL2] & BIT(4));
}

static double slot_to_float(uint32_t slot, unsigned depth)
{
    int32_t v = slot << (32 - depth);
    return v / 2147483648.0;
}

static uint32_t float_to_slot(double x, unsigned depth)
{
    double c = CLAMP(x, -1.0, 1.0 - 1.0 / 2147483648.0);
    int64_t q = llround(c * 2147483648.0);
    uint32_t u = (uint32_t)(q >> (32 - depth));
    if (depth < 32) {
        u &= (depth == 32) ? 0xFFFFFFFFu : ((1u << depth) - 1);
    }
    return u;
}

static void frame_complete(Esp32Tas5828m *s, uint32_t right)
{
    bool good = s->left_valid && !s->frame_bad && !s->data_bad;
    uint32_t left = s->left_value;

    s->left_valid = false;
    s->frame_bad = false;
    s->data_bad = false;
    if (!good) {
        s->pending_valid = false;
        return;
    }
    if (s->provisional) {
        s->provisional = false;
        s->pending_valid = true;
        s->pending_left = left;
        s->pending_right = right;
        return;
    }
    if (!s->interval_ok || !in_play(s)) {
        s->pending_valid = false;
        return;
    }
    unsigned depth = tas_depth(s);
    double dl, dr, pl, pr;
    if (s->pending_valid) {
        s->pending_valid = false;
        dl = slot_to_float(s->pending_left, depth);
        dr = slot_to_float(s->pending_right, depth);
        dsp_process(s, dl, dr, &pl, &pr);
        uint32_t sl = s->fd >= 0 ? float_to_slot(pl, depth) : 0;
        uint32_t sr = s->fd >= 0 ? float_to_slot(pr, depth) : 0;
        if (!store_frame(s, sl, sr)) {
            return;
        }
    }
    dl = slot_to_float(left, depth);
    dr = slot_to_float(right, depth);
    dsp_process(s, dl, dr, &pl, &pr);
    store_frame(s, s->fd >= 0 ? float_to_slot(pl, depth) : 0,
                s->fd >= 0 ? float_to_slot(pr, depth) : 0);
}

static void slot_complete(Esp32Tas5828m *s)
{
    unsigned depth = tas_depth(s) ? tas_depth(s) : 32;
    if (s->slot_bits != depth) {
        s->frame_bad = true;
    }
    if (!s->right_slot) {
        s->left_value = s->slot_shift;
        s->left_valid = true;
    } else {
        frame_complete(s, s->slot_shift);
    }
}

static inline uint64_t nominal_bit_ns(unsigned depth)
{
    switch (depth) {
    case 16: return 1000000000ull / (48000ull * 32);
    case 24: return 1000000000ull / (48000ull * 48);
    default: return 1000000000ull / (48000ull * 64);
    }
}

static void bclk_rise(Esp32Tas5828m *s, int64_t now)
{
    unsigned depth = tas_depth(s) ? tas_depth(s) : 32;
    uint64_t nominal = nominal_bit_ns(depth);
    bool ws_high, bit, change;

    if (s->bclk_seen && (uint64_t)(now - s->last_bclk_ns) >
                        GAP_BIT_PERIODS * nominal) {
        lose_sync(s, false, NULL);
        s->stream_edges = 0;
    }
    s->bclk_seen = true;
    s->last_bclk_ns = now;
    s->stream_edges++;
    if (!level_binary(s->level[PIN_WS])) {
        lose_sync(s, false, NULL);
        return;
    }
    ws_high = s->level[PIN_WS] == ESP32_PAD_HIGH;
    change = ws_high != s->ws_prev;
    s->ws_prev = ws_high;
    bit = s->level[PIN_DATA] == ESP32_PAD_HIGH;

    if (!s->synced) {
        if (s->stream_edges == 1 && !ws_high) {
            s->synced = true;
            s->provisional = true;
            s->right_slot = false;
            s->slot_bits = 0;
            s->slot_shift = 0;
        } else if (change && !ws_high) {
            s->synced = true;
            s->provisional = false;
            s->right_slot = false;
            s->slot_bits = 0;
            s->slot_shift = 0;
            return;
        } else {
            return;
        }
        change = false;
    }
    if (!level_binary(s->level[PIN_DATA])) {
        s->data_bad = true;
    }

    if (change) {
        if (s->slot_bits < 32) {
            s->slot_shift = (s->slot_shift << 1) | bit;
            s->slot_bits++;
        }
        slot_complete(s);
        s->right_slot = ws_high;
        s->slot_bits = 0;
        s->slot_shift = 0;
        return;
    }
    if (s->slot_bits < depth) {
        s->slot_shift = (s->slot_shift << 1) | bit;
        s->slot_bits++;
    } else {
        s->frame_bad = true;
    }
}

static inline uint32_t rev32(uint32_t v)
{
    v = ((v & UINT32_C(0x55555555)) << 1) | ((v >> 1) & UINT32_C(0x55555555));
    v = ((v & UINT32_C(0x33333333)) << 2) | ((v >> 2) & UINT32_C(0x33333333));
    v = ((v & UINT32_C(0x0f0f0f0f)) << 4) | ((v >> 4) & UINT32_C(0x0f0f0f0f));
    v = ((v & UINT32_C(0x00ff00ff)) << 8) | ((v >> 8) & UINT32_C(0x00ff00ff));
    return (v << 16) | (v >> 16);
}

static inline uint64_t serial_half_step_fast(uint64_t *phase, uint64_t whole,
                                             uint64_t rem, uint64_t den)
{
    uint64_t ns = whole;
    if (rem >= den - *phase) {
        *phase -= den - rem;
        ns++;
    } else {
        *phase += rem;
    }
    return ns;
}

static void serial_frame(void *opaque, uint64_t data_bits, uint64_t ws_bits,
                         unsigned bit_count, int64_t first_rising_ns,
                         uint64_t half_num, uint64_t half_den,
                         uint64_t remainder, bool bclk_inverted)
{
    Esp32Tas5828m *s = opaque;

    if (s->pdn_state != PDN_TIED_HIGH && s->pdn_state != PDN_HIGH) {
        return;
    }

    uint64_t step_whole = half_num / half_den;
    uint64_t step_rem = half_num % half_den;
    uint64_t phase = remainder % half_den;
    int64_t now = first_rising_ns;

    /* Fast path for a complete synced standard-I2S frame with no bit gap. */
    unsigned depth = tas_depth(s);
    if (!bclk_inverted && depth && bit_count == 2 * depth &&
        s->synced && !s->provisional && !s->right_slot &&
        s->slot_bits == 0 && !s->ws_prev &&
        s->level[PIN_WS] == ESP32_PAD_LOW && s->bclk_seen) {
        uint64_t expected_ws = (((UINT64_C(1) << depth) - 1) << (depth - 1));
        uint64_t gap_limit = GAP_BIT_PERIODS * nominal_bit_ns(depth);
        if (ws_bits == expected_ws &&
            (uint64_t)(now - s->last_bclk_ns) <= gap_limit &&
            2 * (step_whole + (step_rem ? 1 : 0)) <= gap_limit) {
            __uint128_t ws_acc =
                (__uint128_t)(4 * depth - 3) * half_num + phase;
            __uint128_t last_acc = ws_acc + half_num;
            int64_t ws_falling_last = now + (int64_t)(ws_acc / half_den);
            int64_t now_last = now + (int64_t)(last_acc / half_den);
            uint32_t left_val, right_val;

            if (data_bits == 0) {
                left_val = 0;
                right_val = 0;
            } else if (data_bits == UINT64_MAX) {
                uint32_t full = depth == 32 ? UINT32_MAX :
                                ((UINT32_C(1) << depth) - 1);
                left_val = full;
                right_val = full;
            } else {
                left_val = rev32((uint32_t)data_bits) >> (32 - depth);
                right_val = rev32((uint32_t)(data_bits >> depth)) >>
                            (32 - depth);
            }

            s->bclk_rises += 2 * depth - 1;
            ws_fell(s, ws_falling_last);
            s->bclk_rises++;
            s->last_bclk_ns = now_last;
            s->stream_edges += 2 * depth;
            s->left_value = left_val;
            s->left_valid = true;
            frame_complete(s, right_val);
            s->ws_prev = false;
            s->right_slot = false;
            s->slot_bits = 0;
            s->slot_shift = 0;
            s->level[PIN_WS] = ESP32_PAD_LOW;
            s->level[PIN_DATA] = ((data_bits >> (2 * depth - 1)) & 1) ?
                                 ESP32_PAD_HIGH : ESP32_PAD_LOW;
            s->level[PIN_BCLK] = ESP32_PAD_LOW;
            return;
        }
    }

    uint64_t before_phase = phase;
    int64_t ws_falling = now - serial_half_step_fast(&before_phase, step_whole,
                                                     step_rem, half_den);

    if (bclk_inverted) {
        now += serial_half_step_fast(&phase, step_whole, step_rem, half_den);
    }
    for (unsigned i = 0; i < bit_count; i++) {
        bool ws = (ws_bits >> i) & 1;
        bool data = (data_bits >> i) & 1;
        bool old_ws = s->level[PIN_WS] == ESP32_PAD_HIGH;
        s->level[PIN_WS] = ws ? ESP32_PAD_HIGH : ESP32_PAD_LOW;
        s->level[PIN_DATA] = data ? ESP32_PAD_HIGH : ESP32_PAD_LOW;
        if (old_ws && !ws) {
            ws_fell(s, bclk_inverted ? now : ws_falling);
        }
        s->level[PIN_BCLK] = ESP32_PAD_HIGH;
        s->bclk_rises++;
        bclk_rise(s, now);
        uint64_t first_ns = serial_half_step_fast(&phase, step_whole, step_rem,
                                                  half_den);
        uint64_t second_ns = serial_half_step_fast(&phase, step_whole, step_rem,
                                                   half_den);
        ws_falling = now + first_ns;
        now += first_ns + second_ns;
    }
    s->level[PIN_BCLK] = bclk_inverted ? ESP32_PAD_HIGH : ESP32_PAD_LOW;
}

static void pad_event(void *opaque, int n, int value)
{
    Esp32Tas5828m *s = opaque;
    uint8_t previous = s->level[n];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    s->level[n] = value;
    if (s->pdn_state != PDN_TIED_HIGH && s->pdn_state != PDN_HIGH) {
        return;
    }
    switch (n) {
    case PIN_BCLK:
        if (!level_binary(value)) {
            s->stream_edges = 0;
            s->bclk_seen = false;
            if (in_play(s)) {
                lose_sync(s, false, NULL);
            }
        } else if (previous == ESP32_PAD_LOW && value == ESP32_PAD_HIGH) {
            s->bclk_rises++;
            bclk_rise(s, now);
        }
        break;
    case PIN_WS:
        if (!level_binary(value)) {
            lose_sync(s, false, NULL);
        } else if (previous == ESP32_PAD_HIGH && value == ESP32_PAD_LOW) {
            ws_fell(s, now);
        }
        break;
    default:
        break;
    }
}

/* ----------------------------------------------------------- registers */

static bool ctrl_is_ro(uint8_t reg)
{
    switch (reg) {
    case R_FS_MON: case R_BCLK_MON: case R_CLKDET_STATUS:
    case 0x5E: case R_DIE_ID: case R_POWER_STATE: case 0x69:
    case 0x70: case R_GLOBAL_FAULT1: case 0x72: case 0x73:
        return true;
    default:
        return false;
    }
}

static bool ctrl_is_rsv(uint8_t reg)
{
    switch (reg) {
    case 0x01: case 0x02: case 0x03: case 0x04: case 0x05: case 0x0F:
    case 0x28: case 0x29: case 0x30: case 0x31: case 0x33: case 0x34:
    case 0x35: case 0x37: case 0x38: case 0x39: case 0x40: case 0x41:
    case 0x46: case 0x4C: case 0x4E: case 0x4F: case 0x50: case 0x51:
    case 0x52: case 0x53: case 0x54: case 0x55: case 0x56: case 0x57:
    case 0x58: case 0x59: case 0x5A: case 0x5B: case 0x5C: case 0x5D:
    case 0x5E: case 0x60: case 0x61: case 0x62: case 0x63: case 0x64:
    case 0x65: case 0x66: case 0x67: case 0x68: case 0x69: case 0x6A:
    case 0x6B: case 0x6C: case 0x6D: case 0x6E: case 0x6F: case 0x70:
    case 0x71: case 0x72: case 0x73: case 0x74: case 0x75: case 0x76:
    case 0x77: case 0x78:
        return false;
    default:
        return true;
    }
}

static void tas_reset_regs(Esp32Tas5828m *s)
{
    memset(s->ctrl, 0, sizeof(s->ctrl));
    s->ctrl[0x05] = 0x44;
    s->ctrl[R_DEVICE_CTRL2] = 0x10;
    s->ctrl[R_SAP_CTRL1] = 0x02;
    s->ctrl[R_SAP_CTRL3] = 0x11;
    s->ctrl[0x40] = 0x01;
    s->ctrl[0x46] = 0x01;
    s->ctrl[R_DIG_VOL] = 0x30;
    s->ctrl[0x4E] = 0x33;
    s->ctrl[0x4F] = 0x30;
    s->clock_fault = false;
    s->cur_book = 0x00;
    s->cur_page = 0x00;
}

static void dsp_init_defaults(Esp32Tas5828m *s)
{
    memset(s->ram8c, 0, sizeof(s->ram8c));
    memset(s->ramaa, 0, sizeof(s->ramaa));
    memset(s->ram78, 0, sizeof(s->ram78));
    /* Book 0x8C defaults (Table 4-2): vol 1.0, mixer identity. */
    s->ram8c[6][0x64] = 0x00; s->ram8c[6][0x65] = 0x80;
    s->ram8c[6][0x66] = 0x00; s->ram8c[6][0x67] = 0x00;
    s->ram8c[6][0x68] = 0x00; s->ram8c[6][0x69] = 0x80;
    s->ram8c[6][0x6A] = 0x00; s->ram8c[6][0x6B] = 0x00;
    s->ram8c[6][0x6C] = 0x00; s->ram8c[6][0x6D] = 0xE2;
    s->ram8c[6][0x6E] = 0xC4; s->ram8c[6][0x6F] = 0x6B;
    s->ram8c[9][0x74] = 0x00; s->ram8c[9][0x75] = 0x80;
    s->ram8c[9][0x76] = 0x00; s->ram8c[9][0x77] = 0x00;
    s->ram8c[10][0x08] = 0x00; s->ram8c[10][0x09] = 0x80;
    s->ram8c[10][0x0A] = 0x00; s->ram8c[10][0x0B] = 0x00;
    /* Book 0xAA: every BQ identity (B0 = 1.0). */
    for (unsigned ch = 0; ch < 2; ch++) {
        for (unsigned b = 0; b < NBQ; b++) {
            uint8_t page = bq_map[ch][b][0];
            uint8_t base = bq_map[ch][b][1];
            s->ramaa[page][base] = 0x08;
        }
    }
    memset(s->bq_state, 0, sizeof(s->bq_state));
    s->bq_all_zero = true;
    s->dsp_dirty = true;
    s->peak[0] = s->peak[1] = 0;
}

/* Stored Q5.27 coefficients are applied directly in the recurrence. Jury's
 * strict second-order conditions for z^2 - A1*z - A2 are evaluated in integer
 * coefficient units after quantization. Equality is marginal; strict
 * inequality determines stability.
 */
static const char *bq_safety(Esp32Tas5828m *s, uint8_t page, uint8_t base)
{
    const int64_t scale = 1ll << 27;
    int64_t a1 = be32(&s->ramaa[page][base + 12]);
    int64_t a2 = be32(&s->ramaa[page][base + 16]);
    int64_t c1 = scale - a1 - a2;
    int64_t c2 = scale + a1 - a2;
    int64_t c3 = scale + a2;

    if (c1 < 0 || c2 < 0 || c3 < 0) {
        return "unstable";
    }
    if (c1 == 0 || c2 == 0 || c3 == 0) {
        return "marginal";
    }
    return "stable";
}

static bool bq_location(uint8_t page, uint8_t reg, uint8_t *base)
{
    for (unsigned ch = 0; ch < ARRAY_SIZE(bq_map); ch++) {
        for (unsigned i = 0; i < NBQ; i++) {
            uint8_t start = bq_map[ch][i][1];

            if (bq_map[ch][i][0] == page && reg >= start &&
                reg < start + 20) {
                *base = start;
                return true;
            }
        }
    }
    return false;
}

static void bq_write_byte(Esp32Tas5828m *s, uint8_t reg)
{
    if (!s->bq_write_active) {
        if (s->cur_book == BOOK_BQ &&
            bq_location(s->cur_page, reg, &s->bq_write_base)) {
            s->bq_write_page = s->cur_page;
            s->bq_write_start = reg;
            s->bq_write_count = 0;
            s->bq_write_active = true;
        } else {
            return;
        }
    }
    if (s->cur_book != BOOK_BQ || s->cur_page != s->bq_write_page ||
        reg != (uint8_t)(s->bq_write_start + s->bq_write_count) ||
        s->bq_write_count >= 20) {
        s->bq_write_count = 21;
        return;
    }
    s->bq_write_count++;
}

static void bq_write_end(Esp32Tas5828m *s)
{
    if (!s->bq_write_active) {
        return;
    }
    if (s->bq_write_count != 20 ||
        s->bq_write_start != s->bq_write_base) {
        g_free(s->coefficient_safety);
        s->coefficient_safety = g_strdup("incomplete");
    } else {
        const char *result = bq_safety(s, s->bq_write_page,
                                      s->bq_write_base);
        g_free(s->coefficient_safety);
        s->coefficient_safety = g_strdup(result);
        if (strcmp(result, "stable")) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "esp32-tas5828m: coefficient safety: %s "
                          "quantized BQ at %02x/%02x\n",
                          result, s->bq_write_page, s->bq_write_base);
        }
    }
    s->bq_write_active = false;
    s->bq_write_count = 0;
}

static uint8_t *dsp_ptr(Esp32Tas5828m *s, uint8_t book, uint8_t page,
                        uint8_t reg)
{
    if (book == BOOK_DSP && page < 13) {
        return &s->ram8c[page][reg];
    }
    if (book == BOOK_BQ && page < ARRAY_SIZE(s->ramaa)) {
        return &s->ramaa[page][reg];
    }
    if (book == BOOK_LVL && page == 0x06) {
        return &s->ram78[reg];
    }
    return NULL;
}

/* ------------------------------------------------------ register write log */

/*
 * Every register write is printed to stderr in readable form. This is
 * logging only: it never changes the model state.
 *
 * Control registers (book 0x00, page 0x00): names and bit fields come from
 * datasheet SLASEX7 section 8.1.
 * DSP RAM: names and number formats come from SLUUDB4 appendix A.2 (process
 * flows 2, 3, 6 and 7, 96 kHz). The firmware selects these flows with
 * DSP_CTRL.USER_DEFINED_PROCESSING_RATE = 96k. DSP RAM locations that are
 * not in this table are printed as raw 32-bit words.
 */

typedef struct {
    uint8_t reg;
    const char *name;
} CtrlRegName;

/* A bit field of a control register. values[] names the field values. */
typedef struct {
    uint8_t reg, lsb, width;
    const char *name;
    const char *const *values;
    uint8_t nvalues;
} CtrlField;

static const char *const v_fsw[] = {
    "384kHz", NULL, "480kHz", "576kHz", "768kHz",
};
static const char *const v_pbtl[] = { "BTL", "PBTL" };
static const char *const v_damp_mod[] = { "BD", "1SPW", "HYBRID" };
static const char *const v_state[] = { "DEEP_SLEEP", "SLEEP", "HIZ", "PLAY" };
static const char *const v_drop_state[] = { "KEEP_PLAY", "HIZ" };
static const char *const v_drop_avg[] = { "1", "16", "32", "64" };
static const char *const v_auto_inc[] = { "ENABLED", "DISABLED" };
static const char *const v_sclk_ratio[] = {
    [3] = "32FS", [5] = "64FS", [7] = "128FS", [9] = "256FS", [11] = "512FS",
};
static const char *const v_fsmode[] = {
    [0] = "AUTO", [6] = "32kHz", [8] = "44.1kHz", [9] = "48kHz",
    [10] = "88.2kHz", [11] = "96kHz", [12] = "176.4kHz", [13] = "192kHz",
};
static const char *const v_sdout[] = { "POST_DSP", "PRE_DSP" };
static const char *const v_format[] = { "I2S", "TDM", "RTJ", "LTJ" };
static const char *const v_wordlen[] = { "16bit", "20bit", "24bit", "32bit" };
static const char *const v_left_dac[] = { "ZERO", "LEFT", "RIGHT" };
static const char *const v_right_dac[] = { "ZERO", "RIGHT", "LEFT" };
static const char *const v_proc_rate[] = { "INPUT", "48k", "96k", "192k" };
static const char *const v_ramp_speed[] = { "1FS", "2FS", "4FS", "INSTANT" };
static const char *const v_ramp_step[] = { "4dB", "2dB", "1dB", "0.5dB" };
static const char *const v_mute_time[] = {
    "11.5ms", "53ms", "106.5ms", "266.5ms",
    "0.535s", "1.065s", "2.665s", "5.33s",
};
static const char *const v_bandwidth[] = {
    "100kHz", "80kHz", "120kHz", "175kHz",
};
static const char *const v_pwm_phase[] = { "OUT_OF_PHASE", "IN_PHASE" };
static const char *const v_gpio_sel[] = {
    [0] = "OFF_LOW", [8] = "WARNZ", [9] = "SDOUT", [11] = "FAULTZ",
    [12] = "PVDD_DROP", [13] = "CLASS_H",
};
static const char *const v_gpio_in[] = { "NA", "GPIO1", "GPIO2", "GPIO0" };
static const char *const v_sync_sel[] = { "GPIO", "INTERNAL" };
static const char *const v_cbc_level[] = { "80%", "40%", "60%" };

static const CtrlRegName ctrl_names[] = {
    {0x01, "RESET_CTRL"},
    {0x02, "DEVICE_CTRL1"},
    {0x03, "DEVICE_CTRL2"},
    {0x04, "PVDD_DROP_DETECTION_CTRL1"},
    {0x05, "PVDD_DROP_DETECTION_CTRL2"},
    {0x0F, "I2C_PAGE_AUTO_INC"},
    {0x28, "SIG_CH_CTRL"},
    {0x29, "CLOCK_DET_CTRL"},
    {0x30, "SDOUT_SEL"},
    {0x31, "I2S_CTRL"},
    {0x33, "SAP_CTRL1"},
    {0x34, "SAP_CTRL2"},
    {0x35, "SAP_CTRL3"},
    {0x37, "FS_MON"},
    {0x38, "BCK_MON"},
    {0x39, "CLKDET_STATUS"},
    {0x40, "DSP_PGM_MODE"},
    {0x46, "DSP_CTRL"},
    {0x4C, "DAC_GAIN"},
    {0x4E, "DIG_VOL_CTRL1"},
    {0x4F, "DIG_VOL_CTRL2"},
    {0x50, "AUTO_MUTE_CTRL"},
    {0x51, "AUTO_MUTE_TIME"},
    {0x53, "ANA_CTRL"},
    {0x54, "AGAIN"},
    {0x5E, "PVDD_ADC"},
    {0x60, "GPIO_CTRL"},
    {0x61, "GPIO1_SEL"},
    {0x62, "GPIO2_SEL"},
    {0x63, "GPIO0_SEL"},
    {0x64, "GPIO_INPUT_SEL"},
    {0x65, "GPIO_OUT"},
    {0x66, "GPIO_OUT_INV"},
    {0x67, "DIE_ID"},
    {0x68, "POWER_STATE"},
    {0x69, "AUTOMUTE_STATE"},
    {0x6A, "PHASE_CTRL"},
    {0x6B, "SS_CTRL0"},
    {0x6C, "SS_CTRL1"},
    {0x6D, "SS_CTRL2"},
    {0x6E, "SS_CTRL3"},
    {0x6F, "SS_CTRL4"},
    {0x70, "CHAN_FAULT"},
    {0x71, "GLOBAL_FAULT1"},
    {0x72, "GLOBAL_FAULT2"},
    {0x73, "WARNING"},
    {0x74, "PIN_CONTROL1"},
    {0x75, "PIN_CONTROL2"},
    {0x76, "MISC_CONTROL"},
    {0x77, "CBC_CONTROL"},
    {0x78, "FAULT_CLEAR"},
};

/* Reserved fields are left out. A field without values[] prints a number. */
static const CtrlField ctrl_fields[] = {
    {0x01, 4, 1, "RST_DIG_CORE", NULL, 0},
    {0x01, 0, 1, "RST_REG", NULL, 0},

    {0x02, 4, 3, "FSW_SEL", v_fsw, ARRAY_SIZE(v_fsw)},
    {0x02, 2, 1, "DAMP_PBTL", v_pbtl, ARRAY_SIZE(v_pbtl)},
    {0x02, 0, 2, "DAMP_MOD", v_damp_mod, ARRAY_SIZE(v_damp_mod)},

    {0x03, 4, 1, "DIS_DSP", NULL, 0},
    {0x03, 3, 1, "MUTE", NULL, 0},
    {0x03, 0, 2, "CTRL_STATE", v_state, ARRAY_SIZE(v_state)},

    {0x04, 3, 1, "DET_STATE_CTRL", v_drop_state, ARRAY_SIZE(v_drop_state)},
    {0x04, 1, 2, "DET_AVE_SAMPLES", v_drop_avg, ARRAY_SIZE(v_drop_avg)},
    {0x04, 0, 1, "DET_ENABLE", NULL, 0},

    {0x0F, 3, 1, "PAGE_AUTOINC_REG", v_auto_inc, ARRAY_SIZE(v_auto_inc)},

    {0x28, 4, 4, "SCLK_RATIO_CONFIGURE", v_sclk_ratio,
     ARRAY_SIZE(v_sclk_ratio)},
    {0x28, 0, 4, "FSMODE", v_fsmode, ARRAY_SIZE(v_fsmode)},

    {0x29, 6, 1, "DIS_DET_PLL", NULL, 0},
    {0x29, 5, 1, "DIS_DET_SCLK_RANGE", NULL, 0},
    {0x29, 4, 1, "DIS_DET_FS", NULL, 0},
    {0x29, 3, 1, "DIS_DET_SCLK", NULL, 0},
    {0x29, 2, 1, "DIS_DET_MISS", NULL, 0},

    {0x30, 0, 1, "SDOUT_SEL", v_sdout, ARRAY_SIZE(v_sdout)},

    {0x31, 5, 1, "SCLK_INV", NULL, 0},

    {0x33, 7, 1, "I2S_SHIFT_MSB", NULL, 0},
    {0x33, 4, 2, "DATA_FORMAT", v_format, ARRAY_SIZE(v_format)},
    {0x33, 2, 2, "I2S_LRCLK_PULSE", NULL, 0},
    {0x33, 0, 2, "WORD_LENGTH", v_wordlen, ARRAY_SIZE(v_wordlen)},

    {0x34, 0, 8, "I2S_SHIFT", NULL, 0},

    {0x35, 4, 2, "LEFT_DAC_DPATH", v_left_dac, ARRAY_SIZE(v_left_dac)},
    {0x35, 0, 2, "RIGHT_DAC_DPATH", v_right_dac, ARRAY_SIZE(v_right_dac)},

    {0x40, 3, 1, "CH1_HIZ", NULL, 0},
    {0x40, 2, 1, "CH2_HIZ", NULL, 0},

    {0x46, 3, 2, "USER_DEFINED_PROCESSING_RATE", v_proc_rate,
     ARRAY_SIZE(v_proc_rate)},

    {0x4E, 6, 2, "PGA_RAMP_DOWN_SPEED", v_ramp_speed,
     ARRAY_SIZE(v_ramp_speed)},
    {0x4E, 4, 2, "PGA_RAMP_DOWN_STEP", v_ramp_step, ARRAY_SIZE(v_ramp_step)},
    {0x4E, 2, 2, "PGA_RAMP_UP_SPEED", v_ramp_speed, ARRAY_SIZE(v_ramp_speed)},
    {0x4E, 0, 2, "PGA_RAMP_UP_STEP", v_ramp_step, ARRAY_SIZE(v_ramp_step)},

    {0x4F, 6, 2, "FAST_RAMP_DOWN_SPEED", v_ramp_speed,
     ARRAY_SIZE(v_ramp_speed)},
    {0x4F, 4, 2, "FAST_RAMP_DOWN_STEP", v_ramp_step,
     ARRAY_SIZE(v_ramp_step)},

    {0x50, 2, 1, "AUTO_MUTE_BOTH", NULL, 0},
    {0x50, 1, 1, "AUTO_MUTE_R", NULL, 0},
    {0x50, 0, 1, "AUTO_MUTE_L", NULL, 0},

    {0x51, 4, 3, "AUTOMUTE_TIME_LEFT", v_mute_time, ARRAY_SIZE(v_mute_time)},
    {0x51, 0, 3, "AUTOMUTE_TIME_RIGHT", v_mute_time,
     ARRAY_SIZE(v_mute_time)},

    {0x53, 5, 2, "CLASS_D_BANDWIDTH", v_bandwidth, ARRAY_SIZE(v_bandwidth)},
    {0x53, 0, 1, "PWM_PHASE", v_pwm_phase, ARRAY_SIZE(v_pwm_phase)},

    {0x54, 0, 5, "ANA_GAIN", NULL, 0},

    {0x60, 2, 1, "GPIO0_OE", NULL, 0},
    {0x60, 1, 1, "GPIO2_OE", NULL, 0},
    {0x60, 0, 1, "GPIO1_OE", NULL, 0},

    {0x61, 0, 4, "GPIO1_SEL", v_gpio_sel, ARRAY_SIZE(v_gpio_sel)},
    {0x62, 0, 4, "GPIO2_SEL", v_gpio_sel, ARRAY_SIZE(v_gpio_sel)},
    {0x63, 0, 4, "GPIO0_SEL", v_gpio_sel, ARRAY_SIZE(v_gpio_sel)},

    {0x64, 6, 2, "GPIO_SPI_POCI_SEL", v_gpio_in, ARRAY_SIZE(v_gpio_in)},
    {0x64, 4, 2, "GPIO_PHASE_SYNC_SEL", v_gpio_in, ARRAY_SIZE(v_gpio_in)},
    {0x64, 2, 2, "GPIO_RESETZ_SEL", v_gpio_in, ARRAY_SIZE(v_gpio_in)},
    {0x64, 0, 2, "GPIO_MUTEZ_SEL", v_gpio_in, ARRAY_SIZE(v_gpio_in)},

    {0x65, 2, 1, "GPIO0_OUT", NULL, 0},
    {0x65, 1, 1, "GPIO2_OUT", NULL, 0},
    {0x65, 0, 1, "GPIO1_OUT", NULL, 0},

    {0x66, 2, 1, "GPIO0_INV", NULL, 0},
    {0x66, 1, 1, "GPIO2_INV", NULL, 0},
    {0x66, 0, 1, "GPIO1_INV", NULL, 0},

    {0x6A, 2, 2, "RAMP_PHASE_SEL", NULL, 0},
    {0x6A, 1, 1, "PHASE_SYNC_SEL", v_sync_sel, ARRAY_SIZE(v_sync_sel)},
    {0x6A, 0, 1, "PHASE_SYNC_EN", NULL, 0},

    {0x6B, 5, 1, "SS_PRE_DIV_SEL", NULL, 0},
    {0x6B, 4, 1, "SS_MANUAL_MODE", NULL, 0},
    {0x6B, 1, 1, "SS_RDM_EN", NULL, 0},
    {0x6B, 0, 1, "SS_TRI_EN", NULL, 0},

    {0x6C, 4, 3, "SS_RDM_CTRL", NULL, 0},
    {0x6C, 0, 4, "SS_TRI_CTRL", NULL, 0},

    {0x6D, 0, 8, "TM_FREQ_CTRL", NULL, 0},

    {0x6E, 4, 4, "SS_TM_DSTEP_CTRL", NULL, 0},
    {0x6E, 0, 4, "SS_TM_USTEP_CTRL", NULL, 0},

    {0x6F, 5, 2, "TM_AMP_CTRL", NULL, 0},
    {0x6F, 0, 5, "SS_TM_PERIOD_BOUNDARY", NULL, 0},

    {0x74, 7, 1, "MASK_OTSD", NULL, 0},
    {0x74, 6, 1, "MASK_DVDD_UV", NULL, 0},
    {0x74, 5, 1, "MASK_DVDD_OV", NULL, 0},
    {0x74, 4, 1, "MASK_CLK_FAULT", NULL, 0},
    {0x74, 2, 1, "MASK_PVDD_UV", NULL, 0},
    {0x74, 1, 1, "MASK_DC", NULL, 0},
    {0x74, 0, 1, "MASK_OC", NULL, 0},

    {0x75, 7, 1, "CBC_FAULT_LATCH_EN", NULL, 0},
    {0x75, 6, 1, "CBC_WARN_LATCH_EN", NULL, 0},
    {0x75, 5, 1, "CLKFLT_LATCH_EN", NULL, 0},
    {0x75, 4, 1, "OTSD_LATCH_EN", NULL, 0},
    {0x75, 3, 1, "OTW_LATCH_EN", NULL, 0},
    {0x75, 2, 1, "MASK_OTW", NULL, 0},
    {0x75, 1, 1, "MASK_CBCW", NULL, 0},
    {0x75, 0, 1, "MASK_CBC_FAULT", NULL, 0},

    {0x76, 7, 1, "DET_STATUS_LATCH", NULL, 0},
    {0x76, 4, 1, "OTSD_AUTO_REC_EN", NULL, 0},

    {0x77, 3, 2, "CBC_LEVEL_SEL", v_cbc_level, ARRAY_SIZE(v_cbc_level)},
    {0x77, 2, 1, "CBC_EN", NULL, 0},
    {0x77, 1, 1, "CBC_WARN_EN", NULL, 0},
    {0x77, 0, 1, "CBC_FAULT_EN", NULL, 0},

    {0x78, 7, 1, "ANALOG_FAULT_CLEAR", NULL, 0},
};

enum { FMT_INT, FMT_Q9_23, FMT_Q1_31, FMT_Q5_27, FMT_Q2_30 };

/* Indexed by the FMT_ values: printed name and number of fraction bits. */
static const char *const fmt_name[] = {
    "int32", "Q9.23", "Q1.31", "Q5.27", "Q2.30",
};
static const uint8_t fmt_frac_bits[] = { 0, 23, 31, 27, 30 };

typedef struct {
    uint8_t book, page, reg;
    const char *name;
    uint8_t format;
} DspCoef;

/* SLUUDB4 tables A-4 (book 0x8C) and A-5 (book 0xAA). */
static const DspCoef dsp_coefs[] = {
    {0x8C, 0x06, 0x58, "Bypass DC block", FMT_INT},
    {0x8C, 0x06, 0x5C, "Gang EQ", FMT_INT},
    {0x8C, 0x06, 0x60, "Bypass EQ", FMT_INT},
    {0x8C, 0x06, 0x64, "CH-L Volume", FMT_Q9_23},
    {0x8C, 0x06, 0x68, "CH-R Volume", FMT_Q9_23},
    {0x8C, 0x06, 0x6C, "VOL Softening Filter Alpha", FMT_Q1_31},
    {0x8C, 0x08, 0x68, "DRC1 Energy", FMT_Q1_31},
    {0x8C, 0x08, 0x6C, "DRC1 Attack", FMT_Q1_31},
    {0x8C, 0x08, 0x70, "DRC1 Decay", FMT_Q1_31},
    {0x8C, 0x08, 0x74, "DRC K0_1", FMT_Q9_23},
    {0x8C, 0x08, 0x78, "DRC K1_1", FMT_Q9_23},
    {0x8C, 0x08, 0x7C, "DRC K2_1", FMT_Q9_23},
    {0x8C, 0x09, 0x08, "DRC T1_1", FMT_Q9_23},
    {0x8C, 0x09, 0x0C, "DRC T2_1", FMT_Q9_23},
    {0x8C, 0x09, 0x10, "DRC off1_1", FMT_Q9_23},
    {0x8C, 0x09, 0x14, "DRC off2_1", FMT_Q9_23},
    {0x8C, 0x09, 0x18, "DRC2 Energy", FMT_Q1_31},
    {0x8C, 0x09, 0x1C, "DRC2 Attack", FMT_Q1_31},
    {0x8C, 0x09, 0x20, "DRC2 Decay", FMT_Q1_31},
    {0x8C, 0x09, 0x24, "DRC k0_2", FMT_Q9_23},
    {0x8C, 0x09, 0x28, "DRC k1_2", FMT_Q9_23},
    {0x8C, 0x09, 0x2C, "DRC k2_2", FMT_Q9_23},
    {0x8C, 0x09, 0x30, "DRC t1_2", FMT_Q9_23},
    {0x8C, 0x09, 0x34, "DRC t2_2", FMT_Q9_23},
    {0x8C, 0x09, 0x38, "DRC off1_2", FMT_Q9_23},
    {0x8C, 0x09, 0x3C, "DRC off2_2", FMT_Q9_23},
    {0x8C, 0x09, 0x68, "DRC 1 Mixer Gain", FMT_Q9_23},
    {0x8C, 0x09, 0x6C, "DRC 2 Mixer Gain", FMT_Q9_23},
    {0x8C, 0x09, 0x74, "MIXER Left to Left", FMT_Q9_23},
    {0x8C, 0x09, 0x78, "MIXER Right to Left", FMT_Q9_23},
    {0x8C, 0x09, 0x7C, "MIXER Left to Right", FMT_Q9_23},
    {0x8C, 0x0A, 0x08, "MIXER Right to Right", FMT_Q9_23},
    {0x8C, 0x0A, 0x0C, "XBAR Digital Left from Left", FMT_Q9_23},
    {0x8C, 0x0A, 0x10, "XBAR Digital Left from Right", FMT_Q9_23},
    {0x8C, 0x0A, 0x1C, "XBAR Digital Right from Left", FMT_Q9_23},
    {0x8C, 0x0A, 0x20, "XBAR Digital Right from Right", FMT_Q9_23},
    {0x8C, 0x0A, 0x24, "XBAR Analog Left from Left", FMT_Q9_23},
    {0x8C, 0x0A, 0x28, "XBAR Analog Left from Right", FMT_Q9_23},
    {0x8C, 0x0A, 0x30, "XBAR Analog Right from Left", FMT_Q9_23},
    {0x8C, 0x0A, 0x34, "XBAR Analog Right from Right", FMT_Q9_23},
    {0x8C, 0x0A, 0x3C, "CH-LR THD Boost", FMT_Q9_23},
    {0x8C, 0x0A, 0x40, "CH-L Fine Volume", FMT_Q2_30},
    {0x8C, 0x0A, 0x44, "CH-R Fine Volume", FMT_Q2_30},
    {0x8C, 0x0A, 0x50, "CLASSH Bypass ClassH", FMT_INT},
    {0x8C, 0x0A, 0x5C, "CLASSH Delay Left", FMT_INT},
    {0x8C, 0x0A, 0x60, "CLASSH Delay Right", FMT_INT},
    {0x8C, 0x0A, 0x68, "CLASSH Max Detect Window", FMT_INT},
    {0x8C, 0x0A, 0x6C, "CLASSH Peak Hold", FMT_INT},
    {0x8C, 0x0A, 0x70, "CLASSH Peak Detect Offset", FMT_Q1_31},
    {0x8C, 0x0A, 0x74, "CLASSH Peak Decay", FMT_Q1_31},
    {0x8C, 0x0A, 0x78, "CLASSH Peak Smooth", FMT_Q1_31},
    {0x8C, 0x0A, 0x7C, "CLASSH State Threshold", FMT_Q5_27},
    {0x8C, 0x0C, 0x08, "AGL Softening Filter Alpha", FMT_Q1_31},
    {0x8C, 0x0C, 0x0C, "AGL Attack Rate", FMT_Q1_31},
    {0x8C, 0x0C, 0x10, "AGL Enable", FMT_Q1_31},
    {0x8C, 0x0C, 0x18, "AGL Softening Filter Omega", FMT_Q1_31},
    {0x8C, 0x0C, 0x1C, "AGL Release Rate", FMT_Q1_31},
    {0x8C, 0x0C, 0x24, "AGL Attack Threshold", FMT_Q1_31},
    {0xAA, 0x01, 0x30, "CH_L BQ1 B0", FMT_Q5_27},
    {0xAA, 0x01, 0x34, "CH_L BQ1 B1", FMT_Q5_27},
    {0xAA, 0x01, 0x38, "CH_L BQ1 B2", FMT_Q5_27},
    {0xAA, 0x01, 0x3C, "CH_L BQ1 A1", FMT_Q5_27},
    {0xAA, 0x01, 0x40, "CH_L BQ1 A2", FMT_Q5_27},
    {0xAA, 0x01, 0x44, "CH_L BQ2 B0", FMT_Q5_27},
    {0xAA, 0x01, 0x48, "CH_L BQ2 B1", FMT_Q5_27},
    {0xAA, 0x01, 0x4C, "CH_L BQ2 B2", FMT_Q5_27},
    {0xAA, 0x01, 0x50, "CH_L BQ2 A1", FMT_Q5_27},
    {0xAA, 0x01, 0x54, "CH_L BQ2 A2", FMT_Q5_27},
    {0xAA, 0x01, 0x58, "CH_L BQ3 B0", FMT_Q5_27},
    {0xAA, 0x01, 0x5C, "CH_L BQ3 B1", FMT_Q5_27},
    {0xAA, 0x01, 0x60, "CH_L BQ3 B2", FMT_Q5_27},
    {0xAA, 0x01, 0x64, "CH_L BQ3 A1", FMT_Q5_27},
    {0xAA, 0x01, 0x68, "CH_L BQ3 A2", FMT_Q5_27},
    {0xAA, 0x01, 0x6C, "CH_L BQ4 B0", FMT_Q5_27},
    {0xAA, 0x01, 0x70, "CH_L BQ4 B1", FMT_Q5_27},
    {0xAA, 0x01, 0x74, "CH_L BQ4 B2", FMT_Q5_27},
    {0xAA, 0x01, 0x78, "CH_L BQ4 A1", FMT_Q5_27},
    {0xAA, 0x01, 0x7C, "CH_L BQ4 A2", FMT_Q5_27},
    {0xAA, 0x02, 0x08, "CH_L BQ5 B0", FMT_Q5_27},
    {0xAA, 0x02, 0x0C, "CH_L BQ5 B1", FMT_Q5_27},
    {0xAA, 0x02, 0x10, "CH_L BQ5 B2", FMT_Q5_27},
    {0xAA, 0x02, 0x14, "CH_L BQ5 A1", FMT_Q5_27},
    {0xAA, 0x02, 0x18, "CH_L BQ5 A2", FMT_Q5_27},
    {0xAA, 0x02, 0x1C, "CH_L BQ6 B0", FMT_Q5_27},
    {0xAA, 0x02, 0x20, "CH_L BQ6 B1", FMT_Q5_27},
    {0xAA, 0x02, 0x24, "CH_L BQ6 B2", FMT_Q5_27},
    {0xAA, 0x02, 0x28, "CH_L BQ6 A1", FMT_Q5_27},
    {0xAA, 0x02, 0x2C, "CH_L BQ6 A2", FMT_Q5_27},
    {0xAA, 0x02, 0x30, "CH_L BQ7 B0", FMT_Q5_27},
    {0xAA, 0x02, 0x34, "CH_L BQ7 B1", FMT_Q5_27},
    {0xAA, 0x02, 0x38, "CH_L BQ7 B2", FMT_Q5_27},
    {0xAA, 0x02, 0x3C, "CH_L BQ7 A1", FMT_Q5_27},
    {0xAA, 0x02, 0x40, "CH_L BQ7 A2", FMT_Q5_27},
    {0xAA, 0x02, 0x44, "CH_L BQ8 B0", FMT_Q5_27},
    {0xAA, 0x02, 0x48, "CH_L BQ8 B1", FMT_Q5_27},
    {0xAA, 0x02, 0x4C, "CH_L BQ8 B2", FMT_Q5_27},
    {0xAA, 0x02, 0x50, "CH_L BQ8 A1", FMT_Q5_27},
    {0xAA, 0x02, 0x54, "CH_L BQ8 A2", FMT_Q5_27},
    {0xAA, 0x02, 0x58, "CH_L BQ9 B0", FMT_Q5_27},
    {0xAA, 0x02, 0x5C, "CH_L BQ9 B1", FMT_Q5_27},
    {0xAA, 0x02, 0x60, "CH_L BQ9 B2", FMT_Q5_27},
    {0xAA, 0x02, 0x64, "CH_L BQ9 A1", FMT_Q5_27},
    {0xAA, 0x02, 0x68, "CH_L BQ9 A2", FMT_Q5_27},
    {0xAA, 0x02, 0x6C, "CH_L BQ10 B0", FMT_Q5_27},
    {0xAA, 0x02, 0x70, "CH_L BQ10 B1", FMT_Q5_27},
    {0xAA, 0x02, 0x74, "CH_L BQ10 B2", FMT_Q5_27},
    {0xAA, 0x02, 0x78, "CH_L BQ10 A1", FMT_Q5_27},
    {0xAA, 0x02, 0x7C, "CH_L BQ10 A2", FMT_Q5_27},
    {0xAA, 0x03, 0x08, "CH_L BQ11 B0", FMT_Q5_27},
    {0xAA, 0x03, 0x0C, "CH_L BQ11 B1", FMT_Q5_27},
    {0xAA, 0x03, 0x10, "CH_L BQ11 B2", FMT_Q5_27},
    {0xAA, 0x03, 0x14, "CH_L BQ11 A1", FMT_Q5_27},
    {0xAA, 0x03, 0x18, "CH_L BQ11 A2", FMT_Q5_27},
    {0xAA, 0x03, 0x1C, "CH_L BQ12 B0", FMT_Q5_27},
    {0xAA, 0x03, 0x20, "CH_L BQ12 B1", FMT_Q5_27},
    {0xAA, 0x03, 0x24, "CH_L BQ12 B2", FMT_Q5_27},
    {0xAA, 0x03, 0x28, "CH_L BQ12 A1", FMT_Q5_27},
    {0xAA, 0x03, 0x2C, "CH_L BQ12 A2", FMT_Q5_27},
    {0xAA, 0x03, 0x30, "CH_R BQ1 B0", FMT_Q5_27},
    {0xAA, 0x03, 0x34, "CH_R BQ1 B1", FMT_Q5_27},
    {0xAA, 0x03, 0x38, "CH_R BQ1 B2", FMT_Q5_27},
    {0xAA, 0x03, 0x3C, "CH_R BQ1 A1", FMT_Q5_27},
    {0xAA, 0x03, 0x40, "CH_R BQ1 A2", FMT_Q5_27},
    {0xAA, 0x03, 0x44, "CH_R BQ2 B0", FMT_Q5_27},
    {0xAA, 0x03, 0x48, "CH_R BQ2 B1", FMT_Q5_27},
    {0xAA, 0x03, 0x4C, "CH_R BQ2 B2", FMT_Q5_27},
    {0xAA, 0x03, 0x50, "CH_R BQ2 A1", FMT_Q5_27},
    {0xAA, 0x03, 0x54, "CH_R BQ2 A2", FMT_Q5_27},
    {0xAA, 0x03, 0x58, "CH_R BQ3 B0", FMT_Q5_27},
    {0xAA, 0x03, 0x5C, "CH_R BQ3 B1", FMT_Q5_27},
    {0xAA, 0x03, 0x60, "CH_R BQ3 B2", FMT_Q5_27},
    {0xAA, 0x03, 0x64, "CH_R BQ3 A1", FMT_Q5_27},
    {0xAA, 0x03, 0x68, "CH_R BQ3 A2", FMT_Q5_27},
    {0xAA, 0x03, 0x6C, "CH_R BQ4 B0", FMT_Q5_27},
    {0xAA, 0x03, 0x70, "CH_R BQ4 B1", FMT_Q5_27},
    {0xAA, 0x03, 0x74, "CH_R BQ4 B2", FMT_Q5_27},
    {0xAA, 0x03, 0x78, "CH_R BQ4 A1", FMT_Q5_27},
    {0xAA, 0x03, 0x7C, "CH_R BQ4 A2", FMT_Q5_27},
    {0xAA, 0x04, 0x08, "CH_R BQ5 B0", FMT_Q5_27},
    {0xAA, 0x04, 0x0C, "CH_R BQ5 B1", FMT_Q5_27},
    {0xAA, 0x04, 0x10, "CH_R BQ5 B2", FMT_Q5_27},
    {0xAA, 0x04, 0x14, "CH_R BQ5 A1", FMT_Q5_27},
    {0xAA, 0x04, 0x18, "CH_R BQ5 A2", FMT_Q5_27},
    {0xAA, 0x04, 0x1C, "CH_R BQ6 B0", FMT_Q5_27},
    {0xAA, 0x04, 0x20, "CH_R BQ6 B1", FMT_Q5_27},
    {0xAA, 0x04, 0x24, "CH_R BQ6 B2", FMT_Q5_27},
    {0xAA, 0x04, 0x28, "CH_R BQ6 A1", FMT_Q5_27},
    {0xAA, 0x04, 0x2C, "CH_R BQ6 A2", FMT_Q5_27},
    {0xAA, 0x04, 0x30, "CH_R BQ7 B0", FMT_Q5_27},
    {0xAA, 0x04, 0x34, "CH_R BQ7 B1", FMT_Q5_27},
    {0xAA, 0x04, 0x38, "CH_R BQ7 B2", FMT_Q5_27},
    {0xAA, 0x04, 0x3C, "CH_R BQ7 A1", FMT_Q5_27},
    {0xAA, 0x04, 0x40, "CH_R BQ7 A2", FMT_Q5_27},
    {0xAA, 0x04, 0x44, "CH_R BQ8 B0", FMT_Q5_27},
    {0xAA, 0x04, 0x48, "CH_R BQ8 B1", FMT_Q5_27},
    {0xAA, 0x04, 0x4C, "CH_R BQ8 B2", FMT_Q5_27},
    {0xAA, 0x04, 0x50, "CH_R BQ8 A1", FMT_Q5_27},
    {0xAA, 0x04, 0x54, "CH_R BQ8 A2", FMT_Q5_27},
    {0xAA, 0x04, 0x58, "CH_R BQ9 B0", FMT_Q5_27},
    {0xAA, 0x04, 0x5C, "CH_R BQ9 B1", FMT_Q5_27},
    {0xAA, 0x04, 0x60, "CH_R BQ9 B2", FMT_Q5_27},
    {0xAA, 0x04, 0x64, "CH_R BQ9 A1", FMT_Q5_27},
    {0xAA, 0x04, 0x68, "CH_R BQ9 A2", FMT_Q5_27},
    {0xAA, 0x04, 0x6C, "CH_R BQ10 B0", FMT_Q5_27},
    {0xAA, 0x04, 0x70, "CH_R BQ10 B1", FMT_Q5_27},
    {0xAA, 0x04, 0x74, "CH_R BQ10 B2", FMT_Q5_27},
    {0xAA, 0x04, 0x78, "CH_R BQ10 A1", FMT_Q5_27},
    {0xAA, 0x04, 0x7C, "CH_R BQ10 A2", FMT_Q5_27},
    {0xAA, 0x05, 0x08, "CH_R BQ11 B0", FMT_Q5_27},
    {0xAA, 0x05, 0x0C, "CH_R BQ11 B1", FMT_Q5_27},
    {0xAA, 0x05, 0x10, "CH_R BQ11 B2", FMT_Q5_27},
    {0xAA, 0x05, 0x14, "CH_R BQ11 A1", FMT_Q5_27},
    {0xAA, 0x05, 0x18, "CH_R BQ11 A2", FMT_Q5_27},
    {0xAA, 0x05, 0x1C, "CH_R BQ12 B0", FMT_Q5_27},
    {0xAA, 0x05, 0x20, "CH_R BQ12 B1", FMT_Q5_27},
    {0xAA, 0x05, 0x24, "CH_R BQ12 B2", FMT_Q5_27},
    {0xAA, 0x05, 0x28, "CH_R BQ12 A1", FMT_Q5_27},
    {0xAA, 0x05, 0x2C, "CH_R BQ12 A2", FMT_Q5_27},
    {0xAA, 0x07, 0x40, "DRC_LOW_BQ1 B0", FMT_Q5_27},
    {0xAA, 0x07, 0x44, "DRC_LOW_BQ1 B1", FMT_Q5_27},
    {0xAA, 0x07, 0x48, "DRC_LOW_BQ1 B2", FMT_Q5_27},
    {0xAA, 0x07, 0x4C, "DRC_LOW_BQ1 A1", FMT_Q5_27},
    {0xAA, 0x07, 0x50, "DRC_LOW_BQ1 A2", FMT_Q5_27},
    {0xAA, 0x07, 0x54, "DRC_LOW_BQ2 B0", FMT_Q5_27},
    {0xAA, 0x07, 0x58, "DRC_LOW_BQ2 B1", FMT_Q5_27},
    {0xAA, 0x07, 0x5C, "DRC_LOW_BQ2 B2", FMT_Q5_27},
    {0xAA, 0x07, 0x60, "DRC_LOW_BQ2 A1", FMT_Q5_27},
    {0xAA, 0x07, 0x64, "DRC_LOW_BQ2 A2", FMT_Q5_27},
    {0xAA, 0x07, 0x68, "DRC_HIGH_BQ1 B0", FMT_Q5_27},
    {0xAA, 0x07, 0x6C, "DRC_HIGH_BQ1 B1", FMT_Q5_27},
    {0xAA, 0x07, 0x70, "DRC_HIGH_BQ1 B2", FMT_Q5_27},
    {0xAA, 0x07, 0x74, "DRC_HIGH_BQ1 A1", FMT_Q5_27},
    {0xAA, 0x07, 0x78, "DRC_HIGH_BQ1 A2", FMT_Q5_27},
    {0xAA, 0x07, 0x7C, "DRC_HIGH_BQ2 B0", FMT_Q5_27},
    {0xAA, 0x08, 0x08, "DRC_HIGH_BQ2 B1", FMT_Q5_27},
    {0xAA, 0x08, 0x0C, "DRC_HIGH_BQ2 B2", FMT_Q5_27},
    {0xAA, 0x08, 0x10, "DRC_HIGH_BQ2 A1", FMT_Q5_27},
    {0xAA, 0x08, 0x14, "DRC_HIGH_BQ2 A2", FMT_Q5_27},
};

static void trace_book_page(Esp32Tas5828m *s, const char *what, uint8_t value)
{
    /* Only selects that change the current book/page are printed. */
    fprintf(stderr, "tas5828m@0x%02x: %s 0x%02x selected\n",
            s->address, what, value);
}

/* Book 0x00 page 0x00: name and decoded bit fields. */
static void trace_ctrl(Esp32Tas5828m *s, uint8_t reg, uint8_t value)
{
    const char *name = NULL;
    GString *text = g_string_new("");

    for (size_t i = 0; i < ARRAY_SIZE(ctrl_names); i++) {
        if (ctrl_names[i].reg == reg) {
            name = ctrl_names[i].name;
        }
    }
    if (!name) {
        fprintf(stderr, "tas5828m@0x%02x: reg 0x%02x = 0x%02x (%s)\n",
                s->address, reg, value,
                ctrl_is_rsv(reg) ? "reserved, ignored" : "undocumented");
        g_string_free(text, true);
        return;
    }

    for (size_t i = 0; i < ARRAY_SIZE(ctrl_fields); i++) {
        const CtrlField *f = &ctrl_fields[i];
        unsigned v = (value >> f->lsb) & ((1u << f->width) - 1);

        if (f->reg != reg) {
            continue;
        }
        g_string_append_printf(text, "%s%s=", text->len ? " " : "", f->name);
        if (f->values && v < f->nvalues && f->values[v]) {
            g_string_append(text, f->values[v]);
        } else {
            g_string_append_printf(text, "%u", v);
        }
    }
    /* Registers that hold a number with a unit. */
    if (reg == 0x05) {
        g_string_append_printf(text, "%.2f V", value * 30.0 / 255.0);
    } else if (reg == 0x4C) {
        if (value == 0xFF) {
            g_string_append(text, "MUTE");
        } else {
            g_string_append_printf(text, "%+.1f dB", 24.0 - value * 0.5);
        }
    } else if (reg == 0x54) {
        g_string_append_printf(text, " -> %.1f dB",
                               0.0 - 0.5 * (value & 0x1F));
    }
    if (ctrl_is_ro(reg)) {
        g_string_append(text, text->len ? ", read-only, ignored" :
                        "read-only, ignored");
    }
    fprintf(stderr, "tas5828m@0x%02x: %s = 0x%02x%s%s%s\n", s->address, name,
            value, text->len ? " (" : "", text->str, text->len ? ")" : "");
    g_string_free(text, true);
}

/* DSP RAM: called for each written byte; 'byte' points at it in the RAM. */
static void trace_dsp(Esp32Tas5828m *s, uint8_t reg, const uint8_t *byte)
{
    const DspCoef *c = NULL;
    int32_t raw;

    s->trace_partial = (reg & 3) != 3;
    if (s->trace_partial) {
        return;
    }
    raw = be32(byte - 3);
    reg -= 3;
    for (size_t i = 0; i < ARRAY_SIZE(dsp_coefs); i++) {
        if (dsp_coefs[i].book == s->cur_book &&
            dsp_coefs[i].page == s->cur_page && dsp_coefs[i].reg == reg) {
            c = &dsp_coefs[i];
            break;
        }
    }
    if (!c) {
        fprintf(stderr, "tas5828m@0x%02x: %02x/%02x/%02x = 0x%08x\n",
                s->address, s->cur_book, s->cur_page, reg, (uint32_t)raw);
    } else if (c->format == FMT_INT) {
        fprintf(stderr, "tas5828m@0x%02x: %s = %d (%s) [%02x/%02x/%02x]\n",
                s->address, c->name, raw, fmt_name[c->format],
                s->cur_book, s->cur_page, reg);
    } else {
        fprintf(stderr, "tas5828m@0x%02x: %s = %f (%s) [%02x/%02x/%02x "
                "0x%08x]\n", s->address, c->name,
                ldexp(raw, -fmt_frac_bits[c->format]), fmt_name[c->format],
                s->cur_book, s->cur_page, reg, (uint32_t)raw);
    }
}

/* At I2C STOP or repeated START: report a DSP word that was cut short. */
static void trace_end(Esp32Tas5828m *s)
{
    if (s->trace_partial) {
        fprintf(stderr, "tas5828m@0x%02x: %02x/%02x/%02x incomplete word "
                "(write ended inside a 4-byte word)\n", s->address,
                s->cur_book, s->cur_page, (uint8_t)(s->pointer - 1) & ~3);
        s->trace_partial = false;
    }
}

static void reg_write(Esp32Tas5828m *s, uint8_t reg, uint8_t value)
{
    /*
     * Book/page selection vs DSP data: a write whose register pointer is
     * 0x00 selects the page; one whose pointer is 0x7F selects the book.
     * Sequential data bytes that merely pass through those offsets (e.g.
     * a 20-byte BQ write ending at 0x7F) are data. first_data marks the
     * first data byte after the pointer byte.
     */
    bool pointed = s->first_data;
    s->first_data = false;
    if (pointed && reg == R_SET_PAGE) {
        if (value != s->cur_page) {
            trace_book_page(s, "page", value);
        }
        s->cur_page = value;
        return;
    }
    if (pointed && reg == R_SET_BOOK && s->cur_page == 0) {
        if (value != s->cur_book) {
            trace_book_page(s, "book", value);
        }
        s->cur_book = value;
        s->cur_page = 0x00;
        return;
    }
    if (s->cur_book == BOOK_CTRL && s->cur_page == 0x00) {
        trace_ctrl(s, reg, value);
        if (ctrl_is_rsv(reg)) {
            warn_report("esp32-tas5828m I2C 0x%02x: write to unknown "
                        "register %02x/%02x/%02x = 0x%02x (reserved)",
                        s->address, s->cur_book, s->cur_page, reg, value);
            return;
        }
        if (ctrl_is_ro(reg)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "esp32-tas5828m: write to read-only 0x%02x\n", reg);
            return;
        }
        switch (reg) {
        case R_RESET_CTRL: {
            if (value & BIT(4)) {
                /* RST_DIG_CORE clears both the control registers and DSP RAM. */
                tas_reset_regs(s);
                dsp_init_defaults(s);
                memset(s->bq_state, 0, sizeof(s->bq_state));
                s->bq_all_zero = true;
                memset(s->peak, 0, sizeof(s->peak));
                g_free(s->coefficient_safety);
                s->coefficient_safety = g_strdup("not-checked");
                lose_sync(s, false, NULL);
            } else if (value & BIT(0)) {
                /* RST_REG leaves DSP coefficient/data RAM untouched. */
                tas_reset_regs(s);
            }
            break;
        }
        case R_FAULT_CLEAR:
            if (value & 0x80) {
                s->clock_fault = false;
            }
            break;
        case R_DEVICE_CTRL2: {
            bool was_play = (s->ctrl[R_DEVICE_CTRL2] & 3) == STATE_PLAY;
            bool will_play = (value & 3) == STATE_PLAY;
            s->ctrl[reg] = value;
            if (was_play && !will_play) {
                wav_flush(s);
            } else if (!was_play && will_play && s->data_bytes == 0 &&
                       s->fd >= 0) {
                wav_write_header(s, false);
            }
            break;
        }
        case R_SAP_CTRL1:
        case R_SIG_CH_CTRL:
            s->ctrl[reg] = value;
            if (s->meas_valid) {
                update_measurements(s, s->meas_rate, s->meas_bclk_ratio);
            }
            if (s->data_bytes == 0 && s->fd >= 0) {
                wav_write_header(s, false);
            }
            break;
        default:
            s->ctrl[reg] = value;
            break;
        }
        return;
    }
    /* DSP book/registers: plain RAM with readback. */
    uint8_t *p = dsp_ptr(s, s->cur_book, s->cur_page, reg);
    if (!p) {
        warn_report("esp32-tas5828m I2C 0x%02x: write to unknown "
                    "register %02x/%02x/%02x = 0x%02x (unmapped)",
                    s->address, s->cur_book, s->cur_page, reg, value);
        return;
    }
    *p = value;
    s->dsp_dirty = true;
    trace_dsp(s, reg, p);
}

static uint8_t reg_read(Esp32Tas5828m *s, uint8_t reg)
{
    if (reg == R_SET_PAGE) {
        return s->cur_page;
    }
    if (reg == R_SET_BOOK && s->cur_page == 0) {
        return s->cur_book;
    }
    if (s->cur_book == BOOK_CTRL && s->cur_page == 0x00) {
        if (ctrl_is_rsv(reg)) {
            warn_report("esp32-tas5828m I2C 0x%02x: read from unknown "
                        "register %02x/%02x/%02x (reserved)",
                        s->address, s->cur_book, s->cur_page, reg);
            return 0;
        }
        switch (reg) {
        case R_RESET_CTRL:
        case R_FAULT_CLEAR:
            return 0;
        case R_DIE_ID:
            return 0x95;
        case R_POWER_STATE:
            return s->ctrl[R_DEVICE_CTRL2] & 3;
        case R_FS_MON: {
            uint32_t code = s->meas_valid ? rate_code(s->meas_rate) : 0;
            uint32_t ratio = s->meas_valid ? s->meas_bclk_ratio : 0;
            return ((ratio >> 8) & 3) << 4 | (code & 0xF);
        }
        case R_BCLK_MON:
            return (s->meas_valid ? s->meas_bclk_ratio : 0) & 0xFF;
        case R_CLKDET_STATUS: {
            uint8_t v = 0;
            if (!s->meas_valid) {
                v |= CS_BCLK_MISSING | CS_BCLK_VALID | CS_FS_VALID |
                     CS_PLL_LOCKED;
            } else if (s->clock_fault) {
                v |= CS_BCLK_VALID | CS_FS_VALID;
            }
            return v;
        }
        case 0x70: case 0x72: case 0x73: case 0x69: case 0x5E:
            return 0;
        case R_GLOBAL_FAULT1:
            return s->clock_fault ? GF1_CLOCK_FAULT : 0;
        default:
            return s->ctrl[reg];
        }
    }
    /* Level meters are live. */
    if (s->cur_book == BOOK_LVL && s->cur_page == 0x06 &&
        reg >= 0x54 && reg < 0x5C) {
        unsigned ch = (reg - 0x54) / 4;
        uint32_t v = s->peak[ch];
        return (v >> (8 * (3 - ((reg - 0x54) % 4)))) & 0xFF;
    }
    uint8_t *p = dsp_ptr(s, s->cur_book, s->cur_page, reg);
    if (!p) {
        warn_report("esp32-tas5828m I2C 0x%02x: read from unknown "
                    "register %02x/%02x/%02x (unmapped)",
                    s->address, s->cur_book, s->cur_page, reg);
        return 0;
    }
    return *p;
}

/* ------------------------------------------------------------ I2C target */

static void sda_drive(Esp32Tas5828m *s, bool low)
{
    esp32_gpio_set_external_drive(s->gpio, s->pad[PIN_SDA], s->driver_slot,
                                  low ? ESP32_PAD_LOW : ESP32_PAD_Z);
}

static void tas_reset(DeviceState *dev);

static void pdn_event(void *opaque, int n, int value)
{
    Esp32Tas5828m *s = opaque;
    enum PdnState next = value == ESP32_PAD_HIGH ? PDN_HIGH :
                         value == ESP32_PAD_LOW ? PDN_LOW :
                         PDN_INDETERMINATE;

    if (s->pdn_state == next) {
        return;
    }
    s->pdn_state = next;
    if (next == PDN_LOW) {
        /* TI specifies all internal regulators are off in shutdown. Model the
         * resulting volatile-state loss as power-on defaults on re-enable. */
        wav_flush(s);
        tas_reset(DEVICE(s));
    } else if (next == PDN_HIGH) {
        /* A newly powered device starts from defaults; playback and clock
         * validity must be re-established by normal register/clock traffic. */
        tas_reset(DEVICE(s));
    } else if (next != PDN_HIGH) {
        /* A floating/contended pad is neither enabled nor a definite reset. */
        s->phase = I2C_IGNORE;
        s->pending_valid = false;
        sda_drive(s, false);
    }
}

static void advance_page(Esp32Tas5828m *s)
{
    if (s->pointer != 0x80) {
        return;
    }
    if (s->ctrl[R_PAGE_AUTO_INC] & BIT(3)) {
        s->pointer = 0;
    } else {
        s->cur_page++;
        s->pointer = 0x08;
    }
}

static void i2c_load(Esp32Tas5828m *s)
{
    advance_page(s);
    s->shift = reg_read(s, s->pointer++);
    s->bits = 0;
    s->phase = I2C_READ;
    sda_drive(s, !(s->shift & 0x80));
}

static void i2c_rise(Esp32Tas5828m *s)
{
    bool sda = s->level[PIN_SDA] == ESP32_PAD_HIGH;

    switch (s->phase) {
    case I2C_ADDRESS:
    case I2C_WRITE:
        s->shift = (s->shift << 1) | sda;
        if (++s->bits == 8) {
            if (s->phase == I2C_ADDRESS) {
                s->ack = (s->shift >> 1) == s->address;
                s->next = s->shift & 1 ? I2C_READ : I2C_WRITE;
                s->expect_pointer = !(s->shift & 1);
            } else {
                s->ack = true;
                if (s->expect_pointer) {
                    s->pointer = s->shift;
                    s->expect_pointer = false;
                    s->first_data = true;
                } else {
                    advance_page(s);
                    bq_write_byte(s, s->pointer);
                    reg_write(s, s->pointer++, s->shift);
                }
                s->next = I2C_WRITE;
            }
            if (!s->ack) {
                s->next = I2C_IGNORE;
            }
            s->phase = I2C_ACK_SETUP;
        }
        break;
    case I2C_ACK_CLOCK:
        s->phase = I2C_ACK_END;
        break;
    case I2C_READ:
        if (++s->bits == 8) {
            s->phase = I2C_READ_ACK_SETUP;
        }
        break;
    case I2C_READ_ACK:
        s->phase = sda ? I2C_IGNORE : I2C_READ_ACK_END;
        break;
    default:
        break;
    }
}

static void i2c_fall(Esp32Tas5828m *s)
{
    switch (s->phase) {
    case I2C_ACK_SETUP:
        s->phase = I2C_ACK_CLOCK;
        sda_drive(s, s->ack);
        break;
    case I2C_ACK_END:
        s->phase = s->next;
        s->bits = s->shift = 0;
        sda_drive(s, false);
        if (s->phase == I2C_READ) {
            i2c_load(s);
        }
        break;
    case I2C_READ:
        sda_drive(s, !(s->shift & (0x80 >> s->bits)));
        break;
    case I2C_READ_ACK_SETUP:
        s->phase = I2C_READ_ACK;
        sda_drive(s, false);
        break;
    case I2C_READ_ACK_END:
        i2c_load(s);
        break;
    default:
        break;
    }
}

static void i2c_event(void *opaque, int n, int value)
{
    Esp32Tas5828m *s = opaque;
    bool level, previous;

    if (s->pdn_state != PDN_TIED_HIGH && s->pdn_state != PDN_HIGH) {
        s->level[n] = value;
        s->phase = I2C_IGNORE;
        sda_drive(s, false);
        return;
    }

    if (!level_binary(value)) {
        s->level[n] = value;
        s->phase = I2C_IGNORE;
        return;
    }
    level = value == ESP32_PAD_HIGH;
    previous = s->level[n] == ESP32_PAD_HIGH;
    s->level[n] = value;
    if (n == PIN_SCL) {
        if (level != previous) {
            if (level) {
                i2c_rise(s);
            } else {
                i2c_fall(s);
            }
        }
    } else if (level != previous && s->level[PIN_SCL] == ESP32_PAD_HIGH) {
        /* Repeated START also closes the preceding write segment. */
        bq_write_end(s);
        trace_end(s);
        s->phase = level ? I2C_IDLE : I2C_ADDRESS;
        s->bits = s->shift = 0;
        s->first_data = false;
        sda_drive(s, false);
    }
}

/* ---------------------------------------------------------- QOM plumbing */

static void tas_reset(DeviceState *dev)
{
    Esp32Tas5828m *s = ESP32_TAS5828M(dev);

    tas_reset_regs(s);
    dsp_init_defaults(s);
    s->phase = I2C_IDLE;
    s->bits = s->shift = s->pointer = s->next = 0;
    s->ack = s->expect_pointer = s->first_data = false;
    s->bq_write_active = false;
    s->trace_partial = false;
    s->bq_write_count = 0;
    g_free(s->coefficient_safety);
    s->coefficient_safety = g_strdup("not-checked");
    s->stream_edges = 0;
    s->bclk_seen = false;
    s->meas_rate = s->meas_bclk_ratio = 0;
    s->meas_valid = false;
    s->wav_rate = 48000;
    lose_sync(s, false, NULL);
    if (s->gpio) {
        sda_drive(s, false);
    }
}

static char *tas_get_coefficient_safety(Object *obj, Error **errp)
{
    Esp32Tas5828m *s = ESP32_TAS5828M(obj);

    return g_strdup(s->coefficient_safety ? s->coefficient_safety :
                    "not-checked");
}

static char *tas_get_pdn_state(Object *obj, Error **errp)
{
    Esp32Tas5828m *s = ESP32_TAS5828M(obj);
    static const char *const names[] = {
        [PDN_TIED_HIGH] = "tied-high",
        [PDN_LOW] = "low",
        [PDN_HIGH] = "high",
        [PDN_INDETERMINATE] = "indeterminate",
    };

    return g_strdup(names[s->pdn_state]);
}

static bool tas_get_audio_active(Object *obj, Error **errp)
{
    Esp32Tas5828m *s = ESP32_TAS5828M(obj);

    return in_play(s) && s->interval_ok && s->synced;
}

static void tas_realize(DeviceState *dev, Error **errp)
{
    Esp32Tas5828m *s = ESP32_TAS5828M(dev);

    init_dig_vol_lut();

    if (!s->gpio) {
        error_setg(errp, "esp32-tas5828m needs the 'gpio' link");
        return;
    }
    for (unsigned i = 0; i < PIN_COUNT; i++) {
        if (s->pad[i] >= ESP32_GPIO_PADS) {
            error_setg(errp, "esp32-tas5828m: pad %u is out of range",
                       s->pad[i]);
            return;
        }
        for (unsigned j = 0; j < i; j++) {
            if (s->pad[i] == s->pad[j]) {
                error_setg(errp, "esp32-tas5828m: pad %u used for two signals",
                           s->pad[i]);
                return;
            }
        }
    }
    if (s->pdn_pad != UINT32_MAX) {
        if (s->pdn_pad >= ESP32_GPIO_PADS) {
            error_setg(errp, "esp32-tas5828m: PDN pad %u is out of range",
                       s->pdn_pad);
            return;
        }
        for (unsigned i = 0; i < PIN_COUNT; i++) {
            if (s->pdn_pad == s->pad[i]) {
                error_setg(errp, "esp32-tas5828m: PDN pad %u is also used for a signal",
                           s->pdn_pad);
                return;
            }
        }
    }
    if (s->driver_slot >= ESP32_GPIO_EXT_DRIVERS || s->address > 0x7f) {
        error_setg(errp, "esp32-tas5828m needs a valid driver-slot and a "
                   "7-bit address");
        return;
    }
    if (s->max_bytes < WAV_HEADER_SIZE || s->max_bytes > UINT32_MAX - 64) {
        error_setg(errp, "esp32-tas5828m max-bytes must be 44..4294967231");
        return;
    }
    s->fd = -1;
    s->pdn_state = s->pdn_pad == UINT32_MAX ? PDN_TIED_HIGH :
                   PDN_INDETERMINATE;
    object_property_add_str(OBJECT(dev), "coefficient-safety",
                            tas_get_coefficient_safety, NULL);
    object_property_add_str(OBJECT(dev), "pdn-state", tas_get_pdn_state, NULL);
    object_property_add_bool(OBJECT(dev), "audio-active",
                             tas_get_audio_active, NULL);
    s->stage = g_malloc(STAGE_SIZE);
    s->flush_timer = timer_new_ms(QEMU_CLOCK_REALTIME, flush_timer_cb, s);
    s->exit_notifier.notify = exit_notify;
    qemu_add_exit_notifier(&s->exit_notifier);
    for (unsigned i = 0; i < PIN_COUNT; i++) {
        s->level[i] = ESP32_PAD_Z;
        s->sink[i] = qemu_allocate_irq(i == PIN_SDA || i == PIN_SCL ?
                                       i2c_event : pad_event, s, i);
    }
    if (s->pdn_pad != UINT32_MAX) {
        s->pdn_sink = qemu_allocate_irq(pdn_event, s, 0);
    }
    tas_reset(dev);
    for (unsigned i = 0; i < PIN_COUNT; i++) {
        if (i == PIN_BCLK || i == PIN_WS || i == PIN_DATA) {
            esp32_gpio_add_analytic_pad_listener(s->gpio, s->pad[i], s->sink[i]);
        } else {
            esp32_gpio_add_pad_listener(s->gpio, s->pad[i], s->sink[i]);
        }
    }
    if (s->pdn_pad != UINT32_MAX) {
        esp32_gpio_add_pad_listener(s->gpio, s->pdn_pad, s->pdn_sink);
    }
    esp32_gpio_add_serial_frame_observer(s->gpio, s->pad[PIN_BCLK],
                                         s->pad[PIN_WS], s->pad[PIN_DATA],
                                         serial_frame, s);
    if (s->pullups) {
        /* Optional external I2C pull-up resistors. */
        esp32_gpio_set_board_pull(s->gpio, s->pad[PIN_SDA], true);
        esp32_gpio_set_board_pull(s->gpio, s->pad[PIN_SCL], true);
    }
    if (s->wav) {
        wav_open(s);
    }
}

static void tas_unrealize(DeviceState *dev)
{
    Esp32Tas5828m *s = ESP32_TAS5828M(dev);

    wav_close(s);
    qemu_remove_exit_notifier(&s->exit_notifier);
    esp32_gpio_remove_serial_frame_observer(s->gpio, serial_frame, s);
    if (s->pullups) {
        esp32_gpio_set_board_pull(s->gpio, s->pad[PIN_SDA], false);
        esp32_gpio_set_board_pull(s->gpio, s->pad[PIN_SCL], false);
    }
    for (unsigned i = 0; i < PIN_COUNT; i++) {
        esp32_gpio_remove_pad_listener(s->gpio, s->pad[i], s->sink[i]);
        qemu_free_irq(s->sink[i]);
    }
    if (s->pdn_pad != UINT32_MAX) {
        esp32_gpio_remove_pad_listener(s->gpio, s->pdn_pad, s->pdn_sink);
        qemu_free_irq(s->pdn_sink);
    }
    sda_drive(s, false);
    timer_free(s->flush_timer);
    g_free(s->stage);
}

static const VMStateDescription tas_vmstate = {
    .name = TYPE_ESP32_TAS5828M,
    .version_id = 1,
    .minimum_version_id = 1,
    .unmigratable = 1,
};

static const Property tas_properties[] = {
    DEFINE_PROP_LINK("gpio", Esp32Tas5828m, gpio, TYPE_ESP32_GPIO,
                     Esp32GpioState *),
    DEFINE_PROP_STRING("wav", Esp32Tas5828m, wav),
    DEFINE_PROP_UINT32("sda", Esp32Tas5828m, pad[PIN_SDA], UINT32_MAX),
    DEFINE_PROP_UINT32("scl", Esp32Tas5828m, pad[PIN_SCL], UINT32_MAX),
    DEFINE_PROP_UINT32("bclk", Esp32Tas5828m, pad[PIN_BCLK], UINT32_MAX),
    DEFINE_PROP_UINT32("ws", Esp32Tas5828m, pad[PIN_WS], UINT32_MAX),
    DEFINE_PROP_UINT32("data", Esp32Tas5828m, pad[PIN_DATA], UINT32_MAX),
    DEFINE_PROP_UINT32("pdn", Esp32Tas5828m, pdn_pad, UINT32_MAX),
    DEFINE_PROP_UINT32("driver-slot", Esp32Tas5828m, driver_slot, 2),
    DEFINE_PROP_UINT32("address", Esp32Tas5828m, address, 0x61),
    DEFINE_PROP_BOOL("pullups", Esp32Tas5828m, pullups, true),
    DEFINE_PROP_UINT64("max-bytes", Esp32Tas5828m, max_bytes, 1ull << 30),
    DEFINE_PROP_END_OF_LIST(),
};

static void tas_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = tas_realize;
    dc->unrealize = tas_unrealize;
    device_class_set_legacy_reset(dc, tas_reset);
    dc->vmsd = &tas_vmstate;
    dc->desc = "TI TAS5828M I2C-controlled I2S slave Class-D amplifier "
               "with DSP BQ path, recording WAV from resolved ESP32 pads";
    device_class_set_props(dc, tas_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo tas_type = {
    .name = TYPE_ESP32_TAS5828M,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(Esp32Tas5828m),
    .class_init = tas_class_init,
};

static void tas_register(void)
{
    type_register_static(&tas_type);
}

type_init(tas_register)
