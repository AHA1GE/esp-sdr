"""Exercise the ESP32-C5 OLED renderer, commands and sweep with stubbed ESP APIs."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

STUBS = {
    "driver/i2c_master.h": r'''
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define ESP_OK 0
#define I2C_CLK_SRC_DEFAULT 0
#define I2C_ADDR_BIT_LEN_7 0
typedef struct i2c_master_bus_t *i2c_master_bus_handle_t;
typedef struct i2c_master_dev_t *i2c_master_dev_handle_t;
typedef struct {
    int i2c_port, sda_io_num, scl_io_num, clk_source, glitch_ignore_cnt;
    struct { bool enable_internal_pullup; } flags;
} i2c_master_bus_config_t;
typedef struct { int dev_addr_length; uint16_t device_address; uint32_t scl_speed_hz; } i2c_device_config_t;
int i2c_new_master_bus(const i2c_master_bus_config_t *, i2c_master_bus_handle_t *);
int i2c_master_probe(i2c_master_bus_handle_t, uint16_t, int);
int i2c_master_bus_add_device(i2c_master_bus_handle_t, const i2c_device_config_t *, i2c_master_dev_handle_t *);
int i2c_master_transmit(i2c_master_dev_handle_t, const uint8_t *, size_t, int);
int i2c_master_bus_rm_device(i2c_master_dev_handle_t);
int i2c_del_master_bus(i2c_master_bus_handle_t);
''',
    "dsps_fft2r.h": r'''
#pragma once
#include <stdint.h>
static int16_t dsps_fft_w_table_sc16[2048];
''',
    "esp_heap_caps.h": r'''
#pragma once
#include <stddef.h>
#include <stdlib.h>
#define MALLOC_CAP_INTERNAL 0
#define MALLOC_CAP_8BIT 0
static inline void *heap_caps_calloc(size_t n, size_t s, int caps) { (void)caps; return calloc(n, s); }
static inline void heap_caps_free(void *p) { free(p); }
''',
    "esp_timer.h": r'''
#pragma once
#include <stdint.h>
int64_t esp_timer_get_time(void);
''',
    "sdkconfig.h": "#pragma once\n",
}

HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "oled_display.c"

static char reply[1 << 16];
static size_t reply_len;
unsigned spectrum_dc_mode = 1;
static int64_t fake_now;
static unsigned fake_lo;
static unsigned fake_tone_lo = 5658;
static double fake_tone_hz = 2500000.0;
static uint32_t fake_words[SNAPSHOT];
static unsigned fake_trait_kind, fake_trait_lo;
static uint32_t trait_rng;

bool burst_serial_send(const void *data, size_t size) {
    assert(reply_len + size < sizeof(reply));
    memcpy(reply + reply_len, data, size);
    reply_len += size;
    return true;
}
/* ESP-DSP's dsps_fft2r_init_sc16(twiddles, 2048): a 1024-entry twiddle
 * table in bit-reversed order (2048-point roots), which the 256-point kernel
 * consumes to produce bit-reversed output. */
static unsigned rev10(unsigned x) {
    unsigned r = 0;
    for (unsigned bits = 0; bits < 10; bits++, x >>= 1) r = (r << 1) | (x & 1);
    return r;
}
bool spectrum_fft_init(void) {
    for (unsigned j = 0; j < 1024; j++) {
        unsigned k = rev10(j);
        dsps_fft_w_table_sc16[2 * j] = (int16_t)(32767 * cosf(2 * (float)M_PI * k / 2048));
        dsps_fft_w_table_sc16[2 * j + 1] = (int16_t)(32767 * sinf(2 * (float)M_PI * k / 2048));
    }
    return true;
}
int64_t esp_timer_get_time(void) { return fake_now += 16000; }

int i2c_new_master_bus(const i2c_master_bus_config_t *c, i2c_master_bus_handle_t *b) {
    (void)c;
    *b = (i2c_master_bus_handle_t)1;
    return ESP_OK;
}
int i2c_master_probe(i2c_master_bus_handle_t b, uint16_t a, int t) {
    (void)b; (void)a; (void)t;
    return ESP_OK;
}
int i2c_master_bus_add_device(i2c_master_bus_handle_t b, const i2c_device_config_t *d,
                              i2c_master_dev_handle_t *h) {
    (void)b; (void)d;
    *h = (i2c_master_dev_handle_t)2;
    return ESP_OK;
}
int i2c_master_transmit(i2c_master_dev_handle_t h, const uint8_t *data, size_t n, int t) {
    (void)h; (void)data; (void)n; (void)t;
    return ESP_OK;
}
int i2c_master_bus_rm_device(i2c_master_dev_handle_t h) { (void)h; return ESP_OK; }
int i2c_del_master_bus(i2c_master_bus_handle_t b) { (void)b; return ESP_OK; }

static const char *say(const char *cmd) {
    reply_len = 0;
    memset(reply, 0, sizeof(reply));
    bool ok = oled_display_command(cmd);
    assert(ok);
    reply[reply_len] = 0;
    return reply;
}
static const char *ask(const char *cmd) {
    reply_len = 0;
    memset(reply, 0, sizeof(reply));
    bool ok = oled_display_passive(cmd);
    assert(ok);
    reply[reply_len] = 0;
    return reply;
}
static const char *dump_row(unsigned y) { return reply + y * (OLED_W + 1); }
static unsigned row_pixels(const char *row) {
    unsigned n = 0;
    for (unsigned x = 0; x < OLED_W; x++) n += row[x] == '#';
    return n;
}
static void apply_pano(const uint8_t pano[OLED_W]) {
    oled_metrics_t raw[OLED_CHANNELS];
    memcpy(s->col_db, pano, OLED_W);
    oled_probe(s->col_db, raw);
    memset(s->confirmed, 0, sizeof(s->confirmed));
    s->confirming = false;
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) {
        s->ema[ch] = raw[ch];
        s->kind[ch] = oled_classify(&raw[ch]);
    }
    s->col_valid = true;
    s->sweeps = 1;
    s->last_sweep_ffts = 40;
    render(false);
    panel_flush();
}
static void fill_noise(uint8_t pano[OLED_W], uint32_t seed) {
    for (unsigned x = 0; x < OLED_W; x++) {
        seed = seed * 1664525u + 1013904223u;
        pano[x] = (uint8_t)(100 + (int)((seed >> 16) % 5) - 2);
    }
}
static void fill_channel(uint8_t pano[OLED_W], unsigned ch, const float *rel) {
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++)
        pano[ch * OLED_COLS_PER_CHANNEL + j] = (uint8_t)lrintf(100.0f + rel[j]);
}
static double trait_rnd(void) {
    trait_rng = trait_rng * 1664525u + 1013904223u;
    return (double)(trait_rng >> 8) / (double)0xffffffu * 2.0 - 1.0;
}
static void trait_word(unsigned i, double iv, double qv) {
    if (iv > 511) iv = 511;
    if (iv < -512) iv = -512;
    if (qv > 511) qv = 511;
    if (qv < -512) qv = -512;
    fake_words[i] = ((uint32_t)lrint(iv) & 0x3ffu) | (((uint32_t)lrint(qv) & 0x3ffu) << 10);
}
static void fill_cvbs_words(unsigned n, double fs, uint32_t seed) {
    trait_rng = seed;
    const unsigned line = (unsigned)llround(64e-6 * fs);
    const unsigned sync = (unsigned)llround(4.7e-6 * fs);
    const unsigned blank = (unsigned)llround(10e-6 * fs);
    double phase = 0.0;
    for (unsigned i = 0; i < n; i++) {
        const unsigned p = i % line;
        double v;
        if (p < sync) v = -1.0;
        else if (p < blank) v = 0.0;
        else if (p < blank + sync) v = 0.2;
        else v = 0.2 + 0.6 * trait_rnd();
        phase += 2.0 * M_PI * 3.0e6 * v / fs;
        trait_word(i, 200.0 * cos(phase) + 8.0 * trait_rnd(), 200.0 * sin(phase) + 8.0 * trait_rnd());
    }
}
static void fill_cp_words(unsigned n, uint32_t seed) {
    trait_rng = seed;
    const double fs = (double)OLED_TRAIT_RATE_HZ;
    const unsigned body = (unsigned)lround((double)OLED_HDZ_FFT * fs / (double)OLED_HDZ_REF_HZ);
    const unsigned cp = (unsigned)lround((double)OLED_HDZ_CP * fs / (double)OLED_HDZ_REF_HZ);
    const unsigned symbol = body + cp;
    static double br[2048], bi[2048];
    unsigned at = 0;
    while (at < n) {
        for (unsigned j = 0; j < body; j++) { br[j] = trait_rnd(); bi[j] = trait_rnd(); }
        for (unsigned p = 0; p < symbol && at < n; p++, at++) {
            const unsigned j = p < cp ? body - cp + p : p - cp;
            trait_word(at, 200.0 * br[j] + 12.0 * trait_rnd(), 200.0 * bi[j] + 12.0 * trait_rnd());
        }
    }
}
static bool fake_acquire(unsigned n, unsigned rate, const uint32_t **data, unsigned *elapsed) {
    assert(n == SNAPSHOT && (rate == 0 || rate == 1));
    if (fake_trait_kind && fake_lo == fake_trait_lo) {
        if (fake_trait_kind == 1) {
            if (rate == 0) fill_cvbs_words(n, 80000000.0, 0x1234u ^ fake_lo);
            else fill_cvbs_words(n, 40000000.0, 0x1234u ^ fake_lo);
            *data = fake_words;
            *elapsed = 200;
            return true;
        }
        if (fake_trait_kind == 2 && rate == 1) {
            fill_cp_words(n, 0x5678u ^ fake_lo);
            *data = fake_words;
            *elapsed = 200;
            return true;
        }
    }
    uint32_t seed = 0x12345678u ^ fake_lo;
    for (unsigned i = 0; i < n; i++) {
        seed = seed * 1664525u + 1013904223u;
        int iv = (int)((seed >> 22) & 0x7f) - 64;
        seed = seed * 1664525u + 1013904223u;
        int qv = (int)((seed >> 22) & 0x7f) - 64;
        if (fake_lo == fake_tone_lo) {
            double ph = 2 * M_PI * fake_tone_hz * i / 80000000.0;
            iv += (int)lrint(30 * cos(ph));
            qv += (int)lrint(-30 * sin(ph));
        }
        fake_words[i] = (uint32_t)(iv & 0x3ff) | ((uint32_t)(qv & 0x3ff) << 10);
    }
    *data = fake_words;
    *elapsed = 200;
    return true;
}
static void fake_retune(unsigned mhz) { fake_lo = mhz; }
static void run_sweep(void) {
    for (unsigned step = 0; step < OLED_CHANNELS; step++) oled_display_step(false, fake_acquire, fake_retune);
    while (s->confirming) oled_display_step(false, fake_acquire, fake_retune);
}

int main(void) {
    setvbuf(stdout, NULL, _IONBF, 0);
    assert(oled_display_init());

    /* Initial frame: header, R labels, scanning message, all inside the panel. */
    assert(strcmp(say("OLED?"), "OLED PRESENT ON 0 0 -\n") == 0);
    const char *d = say("OLEDDUMP");
    assert(strcmp(d + 64 * (OLED_W + 1), "END 0\n") == 0);
    for (unsigned y = 0; y < 64; y++)
        if (y < 63) assert(d[y * (OLED_W + 1) + OLED_W] == '\n');
    assert(row_pixels(dump_row(0)) > 10); /* 5.8GHz */
    assert(row_pixels(dump_row(7)) > 10); /* R1..R8 */
    for (unsigned y = 13; y < 34; y++) assert(row_pixels(dump_row(y)) == 0);
    assert(row_pixels(dump_row(44)) > 10); /* SCANNING */
    assert(strcmp(ask("OLED?"), "OLED PRESENT ON 0 0 -\n") == 0);
    assert(!oled_display_passive("OLED ON"));

    const float analog[] = {0, 0, 1, 3, 8, 15, 24, 30, 32, 26, 16, 8, 3, 1, 0, 0};
    const float wide[] = {0, 0, 0, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 0, 0, 0};
    const float narrow[] = {0, 0, 0, 0, 13, 15, 15, 15, 15, 15, 15, 13, 0, 0, 0, 0};
    uint8_t pano[OLED_W];

    /* Candidates take 3-column rows at the bottom; nothing spills past row 63. */
    fill_noise(pano, 1);
    fill_channel(pano, 0, analog);
    fill_channel(pano, 4, wide);
    fill_channel(pano, 6, narrow);
    apply_pano(pano);
    assert(strcmp(say("OLED?"), "OLED PRESENT ON 1 40 R1=ANA?,R5=HDZ?,R7=HDZ?\n") == 0);
    d = say("OLEDDUMP");
    assert(row_pixels(dump_row(0)) > 10);
    for (unsigned y = 13; y < 34; y++) assert(row_pixels(dump_row(y)) > 0); /* R1, R5, R7 bars */
    for (unsigned y = 7; y < 12; y++) assert(row_pixels(dump_row(y)) > 20);
    assert(row_pixels(dump_row(44)) > 20);
    for (unsigned y = 51; y < 64; y++) assert(row_pixels(dump_row(y)) == 0);
    assert(row_pixels(dump_row(63)) == 0);

    /* All eight channels fill the 3x3 list grid; row 63 stays clear. */
    fill_noise(pano, 2);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) fill_channel(pano, ch, ch & 1 ? wide : analog);
    apply_pano(pano);
    const char *all = say("OLED?");
    assert(strstr(all, "R1=ANA?,R2=HDZ?,R3=ANA?,R4=HDZ?,") != 0);
    assert(strstr(all, "R7=ANA?,R8=HDZ?\n") != 0);
    d = say("OLEDDUMP");
    assert(row_pixels(dump_row(44)) > 20);
    assert(row_pixels(dump_row(51)) > 20);
    assert(row_pixels(dump_row(58)) > 20);
    assert(row_pixels(dump_row(63)) == 0);

    /* No candidate: NONE SEEN. */
    fill_noise(pano, 3);
    apply_pano(pano);
    assert(strcmp(say("OLED?"), "OLED PRESENT ON 1 40 -\n") == 0);
    d = say("OLEDDUMP");
    assert(row_pixels(dump_row(44)) > 10);
    for (unsigned y = 51; y < 64; y++) assert(row_pixels(dump_row(y)) == 0);

    /* OLEDLINE: 8 channel floors, then the exact panorama columns. */
    const char *line = say("OLEDLINE");
    assert(strncmp(line, "OLEDLINE ", 9) == 0);
    char *copy = strdup(line);
    assert(copy);
    unsigned tokens = 0;
    for (char *tok = strtok(copy, " \n"); tok; tok = strtok(NULL, " \n")) {
        if (tokens >= 1 && tokens <= 8) assert(atoi(tok) >= 97 && atoi(tok) <= 103);
        if (tokens >= 9) assert(atoi(tok) == pano[tokens - 9]);
        tokens++;
    }
    free(copy);
    assert(tokens == 1 + 8 + OLED_W);

    /* OFF blanks and resets; ON starts over; OLEDMODE no longer exists. */
    assert(strcmp(say("OLED OFF"), "OK\n") == 0);
    assert(strcmp(say("OLED?"), "OLED PRESENT OFF 0 0 -\n") == 0);
    d = say("OLEDDUMP");
    for (unsigned y = 0; y < 64; y++) assert(row_pixels(dump_row(y)) == 0);
    assert(strcmp(say("OLED ON"), "OK\n") == 0);
    assert(strcmp(say("OLED?"), "OLED PRESENT ON 0 0 -\n") == 0);
    assert(!oled_display_command("OLEDMODE 0"));

    /* Full sweep with fake RF: eight channel retunes, one sweep, and a CW
     * tone 2.5 MHz above R1 is a spectral candidate only: the trait pass
     * rejects it, so it stays R1=ANA?. */
    const unsigned want_lo[OLED_CHANNELS] = {5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917};
    fake_tone_lo = 5658;
    fake_tone_hz = 2500000.0;
    for (unsigned step = 0; step < OLED_CHANNELS - 1u; step++) {
        oled_display_step(false, fake_acquire, fake_retune);
        assert(fake_lo == want_lo[(step + 1) % OLED_CHANNELS]);
    }
    oled_display_step(false, fake_acquire, fake_retune);
    assert(s->confirming && s->confirm_ch == 0 && fake_lo == want_lo[7]);
    while (s->confirming) oled_display_step(false, fake_acquire, fake_retune);
    assert(fake_lo == want_lo[0]);
    assert(s->sweeps == 1);
    const char *q = say("OLED?");
    assert(strncmp(q, "OLED PRESENT ON 1 ", 18) == 0);
    assert(strstr(q, "R1=ANA?") != 0);
    assert(strstr(q, "HDZ") == 0);
    assert(strstr(q, "R2=") == 0 && strstr(q, "R3=") == 0 && strstr(q, "R4=") == 0 &&
           strstr(q, "R5=") == 0 && strstr(q, "R6=") == 0 && strstr(q, "R7=") == 0 &&
           strstr(q, "R8=") == 0);
    assert(s->kind[0] == OLED_VTX_ANALOG);
    assert(!s->confirmed[0]);
    for (unsigned ch = 1; ch < OLED_CHANNELS; ch++) assert(s->kind[ch] == OLED_VTX_NONE);
    /* The +2.5 MHz tone lands in column 9, the right of the two centre
     * columns: the display order and the I/Q conjugation are the right way
     * round, not mirrored. */
    unsigned peak_j = 0;
    for (unsigned j = 1; j < OLED_COLS_PER_CHANNEL; j++)
        if (s->col_db[j] > s->col_db[peak_j]) peak_j = j;
    assert(peak_j == 9);
    assert(s->ema[0].v[OLED_M_ANALOG_CENTER_MHZ] > 2.0f);
    assert(s->ema[0].v[OLED_M_ANALOG_CENTER_MHZ] < 5.0f);

    /* A CW tone 3 MHz above R8 is the C5's 5920 MHz board spur. Its column
     * (j9) is replaced by the quieter neighbour, so R8 is not a candidate. */
    fake_tone_lo = 5917;
    fake_tone_hz = 3000000.0;
    for (unsigned step = 0; step < OLED_CHANNELS; step++) {
        oled_display_step(false, fake_acquire, fake_retune);
        assert(fake_lo == want_lo[(step + 1) % OLED_CHANNELS]);
    }
    assert(s->sweeps == 2);
    assert(s->kind[7] == OLED_VTX_NONE);
    /* R1's raw metrics are now noise, so it clears at once although its EMA
     * is still above threshold. */
    assert(s->kind[0] == OLED_VTX_NONE);
    assert(strstr(say("OLED?"), "R1=") == 0 && strstr(say("OLED?"), "R8=") == 0);
    assert(s->col_db[7 * OLED_COLS_PER_CHANNEL + 9] ==
           (s->col_db[7 * OLED_COLS_PER_CHANNEL + 8] < s->col_db[7 * OLED_COLS_PER_CHANNEL + 10] ?
                s->col_db[7 * OLED_COLS_PER_CHANNEL + 8] :
                s->col_db[7 * OLED_COLS_PER_CHANNEL + 10]));

    /* A strong off-centre burst (7 MHz above R3) must not be listed even
     * when a lagging EMA centroid would pass: the raw sweep has to agree. */
    memset(&s->ema[2], 0, sizeof(s->ema[2]));
    s->ema[2].v[OLED_M_ANALOG_SNR_DB] = 30.0f;
    fake_tone_lo = 5732;
    fake_tone_hz = 7000000.0;
    for (unsigned step = 0; step < OLED_CHANNELS; step++) {
        oled_display_step(false, fake_acquire, fake_retune);
        assert(fake_lo == want_lo[(step + 1) % OLED_CHANNELS]);
    }
    assert(s->sweeps == 3);
    assert(oled_classify(&s->ema[2]) == OLED_VTX_ANALOG);
    assert(s->kind[2] == OLED_VTX_NONE);
    assert(strstr(say("OLED?"), "R3=") == 0);

    /* Real CVBS-like FM on R1 passes the line-sync trait check and drops
     * the '?'. */
    fake_tone_lo = 0;
    fake_trait_kind = 1;
    fake_trait_lo = 5658;
    for (unsigned step = 0; step < OLED_CHANNELS; step++) {
        oled_display_step(false, fake_acquire, fake_retune);
        if (step < OLED_CHANNELS - 1u) assert(fake_lo == want_lo[step + 1]);
    }
    assert(s->confirming && s->confirm_ch == 0);
    while (s->confirming) oled_display_step(false, fake_acquire, fake_retune);
    assert(s->sweeps == 4);
    assert(s->kind[0] == OLED_VTX_ANALOG && s->confirmed[0]);
    q = say("OLED?");
    assert(strstr(q, "R1=ANA") != 0 && strstr(q, "R1=ANA?") == 0);
    assert(strstr(q, "HDZ") == 0);

    /* Wide flat spectrum on R5 flags HDZERO; the CP trait confirms it.
     * The spectral shape was already covered above, so feed the panorama
     * straight into finish_sweep and exercise the confirmation pass. */
    fake_trait_kind = 2;
    fake_trait_lo = 5806;
    fill_noise(pano, 4);
    fill_channel(pano, 4, wide);
    memcpy(s->col_db, pano, OLED_W);
    oled_metrics_t raw[OLED_CHANNELS];
    oled_probe(s->col_db, raw);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) s->ema[ch] = raw[ch];
    s->confirming = false;
    finish_sweep();
    assert(s->confirming && s->confirm_ch == 4);
    while (s->confirming) oled_display_step(false, fake_acquire, fake_retune);
    assert(s->sweeps == 5);
    assert(s->kind[4] == OLED_VTX_HDZERO && s->confirmed[4]);
    q = say("OLED?");
    assert(strstr(q, "R5=HDZ") != 0 && strstr(q, "R5=HDZ?") == 0);
    assert(strstr(q, "R1=") == 0);

    /* A wide candidate whose IQ has no cyclic prefix stays unconfirmed. */
    fake_trait_kind = 3;
    fake_trait_lo = 5806;
    memcpy(s->col_db, pano, OLED_W);
    oled_probe(s->col_db, raw);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) s->ema[ch] = raw[ch];
    s->confirming = false;
    finish_sweep();
    assert(s->confirming && s->confirm_ch == 4);
    while (s->confirming) oled_display_step(false, fake_acquire, fake_retune);
    assert(s->sweeps == 6);
    assert(s->kind[4] == OLED_VTX_HDZERO && !s->confirmed[4]);
    assert(strstr(say("OLED?"), "R5=HDZ?") != 0);

    puts("oled display tests passed");
    return 0;
}
'''


class OledDisplay(unittest.TestCase):
    @unittest.skipUnless(shutil.which("cc"), "Host C compiler unavailable")
    def test_layout_commands_and_sweep(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name, content in STUBS.items():
                path = root / "stubs" / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(content)
            src = root / "oled_display_test.c"
            src.write_text(HARNESS)
            exe = root / "oled_display_test"
            subprocess.run(
                ["cc", "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Wno-unused-function",
                 "-fsanitize=undefined", "-fno-sanitize-recover=all",
                 "-I" + str(ROOT / "main/common"), "-I" + str(root / "stubs"),
                 str(src), "-lm", "-o", str(exe)],
                check=True,
            )
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
