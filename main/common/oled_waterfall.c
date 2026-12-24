/* ESP32-C5 128x64 SSD1306 (I2C 0x3C, SDA GPIO2 / SCL GPIO3) live spectrum
 * and waterfall.
 *
 * Each display line max-holds 256-point FFTs taken from 202 us, 80 MS/s
 * snapshots. FFTs are CPU-bound, so each snapshot is first scanned for
 * block energy and only its strongest blocks (plus one rotating block for
 * the floor) are transformed: short Wi-Fi/Bluetooth bursts are caught at
 * about ten times the duty cycle of transforming consecutive blocks. All 256
 * bins map to 128 columns, two 312.5 kHz bins per column over the full 80 MHz
 * span. Levels are relative to a tracked noise floor, which also hides
 * hardware AGC steps, and are ordered-dithered to 1 bit.
 *
 * Unlike the other targets, C5 static RAM has almost no headroom next to the
 * RF dump reservation, so every display buffer is allocated on the heap.
 * There is no board button: view modes and power change through OLEDMODE and
 * OLED ON/OFF, and tuning follows the receiver's current frequency. */
#include "oled_waterfall.h"
#include "burst_serial.h"
#include "spectrum_dc.h"
#include "spectrum_fft.h"
#include "spectrum_math.h"
#include "driver/i2c_master.h"
#include "dsps_fft2r.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define W             128
#define H             64
#define PAGES         (H / 8)
#define FFT_N         256u
#define BINS_PER_COL  2u
#define FIRST_BIN     (FFT_N / 2 - W * BINS_PER_COL / 2) /* display-order bin */
#define SNAPSHOT      (63u * FFT_N)                      /* 201.6 us; capture limit is 16380 */
#define BLOCKS        (SNAPSHOT / FFT_N)
#define STRONGEST     3u
#define SPAN_HALF_MHZ 40 /* 80 MHz span, +/-40 MHz labelled */
#define HISTORY       64
#define HEADER_ROWS   7
#define SPECTRUM_ROWS 18
#define TOAST_US      1500000

#ifndef CONFIG_ESP_SDR_OLED_SDA
#define CONFIG_ESP_SDR_OLED_SDA 2
#endif
#ifndef CONFIG_ESP_SDR_OLED_SCL
#define CONFIG_ESP_SDR_OLED_SCL 3
#endif
#ifndef CONFIG_ESP_SDR_OLED_COLUMN_OFFSET
#define CONFIG_ESP_SDR_OLED_COLUMN_OFFSET 0
#endif

typedef enum { MODE_SPLIT, MODE_FULL, MODE_SLOW, MODE_COUNT } view_mode_t;
static const unsigned line_period_us[MODE_COUNT] = {100000, 100000, 500000};

typedef struct {
    i2c_master_dev_handle_t panel;
    bool present, enabled;
    view_mode_t mode;
    uint8_t fb[PAGES][W];
    int16_t fft[2 * FFT_N] __attribute__((aligned(16)));
    int16_t window[FFT_N];
    uint8_t position[W * BINS_PER_COL]; /* FFT output index per display bin */
    uint32_t peak[W * BINS_PER_COL];
    spectrum_dc_t dc;
    uint8_t column_db[W]; /* last completed line, 0.5 dB codes */
    uint8_t history[HISTORY][(W + 7) / 8];
    unsigned history_head, line_seq;
    int floor_q4; /* noise floor estimate, 0.5 dB << 4 */
    int64_t line_start;
    unsigned line_ffts, last_line_ffts, rotating_block;
    char toast[24];
    int64_t toast_until;
} oled_state_t;

static oled_state_t *s;

/* ---- SSD1306 ---------------------------------------------------------- */

static bool command(const uint8_t *bytes, size_t count) {
    uint8_t buffer[32] = {0x00};
    if (count + 1 > sizeof(buffer)) return false;
    memcpy(buffer + 1, bytes, count);
    return i2c_master_transmit(s->panel, buffer, count + 1, 50) == ESP_OK;
}

static bool panel_flush(void) {
    static const uint8_t window_cmd[] = {0x21, CONFIG_ESP_SDR_OLED_COLUMN_OFFSET,
                                         CONFIG_ESP_SDR_OLED_COLUMN_OFFSET + W - 1, 0x22, 0, PAGES - 1};
    if (!command(window_cmd, sizeof(window_cmd))) return false;
    /* One page per transaction keeps the transmit buffer small; the GDDRAM
     * address pointer advances across the 128-byte page boundaries. */
    uint8_t data[1 + W];
    data[0] = 0x40;
    for (unsigned page = 0; page < PAGES; page++) {
        memcpy(data + 1, s->fb[page], W);
        if (i2c_master_transmit(s->panel, data, sizeof(data), 50) != ESP_OK) return false;
    }
    return true;
}

static bool panel_init(void) {
    i2c_master_bus_config_t bus_config = {
        .i2c_port = -1,
        .sda_io_num = CONFIG_ESP_SDR_OLED_SDA,
        .scl_io_num = CONFIG_ESP_SDR_OLED_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus = NULL;
    if (i2c_new_master_bus(&bus_config, &bus) != ESP_OK) return false;
    if (i2c_master_probe(bus, 0x3c, 50) != ESP_OK) {
        i2c_del_master_bus(bus);
        return false;
    }
    i2c_device_config_t device = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x3c,
        .scl_speed_hz = 400000,
    };
    if (i2c_master_bus_add_device(bus, &device, &s->panel) != ESP_OK) {
        i2c_del_master_bus(bus);
        return false;
    }
    /* Standard 128x64 SSD1306: 64-row multiplex, internal charge pump,
     * horizontal addressing. Set column offset 2 for SH1106 modules. */
    static const uint8_t init[] = {0xae, 0xd5, 0x80, 0xa8, H - 1, 0xd3, 0x00, 0x40, 0x8d, 0x14, 0x20, 0x00,
#if CONFIG_ESP_SDR_OLED_FLIP
                                   0xa0, 0xc0,
#else
                                   0xa1, 0xc8,
#endif
                                   0xda, 0x12, 0x81, 0xcf, 0xd9, 0xf1, 0xdb, 0x40, 0xa4, 0xa6, 0xaf};
    bool ok = command(init, sizeof(init));
    if (ok) {
        memset(s->fb, 0, sizeof(s->fb));
        ok = panel_flush();
    }
    if (!ok) {
        i2c_master_bus_rm_device(s->panel);
        s->panel = NULL;
        i2c_del_master_bus(bus);
    }
    return ok;
}

/* ---- Drawing ---------------------------------------------------------- */

static void pixel(int x, int y) {
    if ((unsigned)x < W && (unsigned)y < H) s->fb[y >> 3][x] |= 1u << (y & 7);
}

/* 3x5 glyphs, five 3-bit rows (MSB = left). */
static uint16_t glyph(char c) {
    static const uint16_t digits[10] = {075557, 026227, 071747, 071717, 055711,
                                        074717, 074757, 071122, 075757, 075717};
    static const uint16_t letters[26] = {025755, 065656, 034443, 065556, 074647, 074644, 034553,
                                         055755, 072227, 011152, 055655, 044447, 057755, 065555,
                                         025552, 065644, 025573, 065655, 034216, 072222, 055557,
                                         055552, 055775, 055255, 055222, 071247};
    if (c >= '0' && c <= '9') return digits[c - '0'];
    if (c >= 'a' && c <= 'z') c -= 32;
    if (c >= 'A' && c <= 'Z') return letters[c - 'A'];
    switch (c) {
    case '-': return 000700;
    case '+': return 002720;
    case '.': return 000002;
    case ':': return 002020;
    case '/': return 011244;
    default: return 0;
    }
}

static int text(int x, int y, const char *s) {
    for (; *s; s++, x += 4) {
        uint16_t g = glyph(*s);
        for (int row = 0; row < 5; row++)
            for (int col = 0; col < 3; col++)
                if (g & (1u << (14 - row * 3 - col))) pixel(x + col, y + row);
    }
    return x;
}

static int text_width(const char *s) {
    return s[0] ? (int)strlen(s) * 4 - 1 : 0;
}

static void set_toast(const char *message) {
    snprintf(s->toast, sizeof(s->toast), "%s", message);
    s->toast_until = esp_timer_get_time() + TOAST_US;
}

static void render(unsigned frequency_mhz, bool host_active) {
    memset(s->fb, 0, sizeof(s->fb));
    char label[20];
    if (host_active) {
        text((W - text_width("USB HOST")) / 2, 0, "USB HOST");
    } else if (esp_timer_get_time() < s->toast_until) {
        text((W - text_width(s->toast)) / 2, 0, s->toast);
    } else {
        unsigned left = frequency_mhz > SPAN_HALF_MHZ ? frequency_mhz - SPAN_HALF_MHZ : 0;
        snprintf(label, sizeof(label), "%u", left);
        text(0, 0, label);
        snprintf(label, sizeof(label), "%u", frequency_mhz);
        text((W - text_width(label)) / 2, 0, label);
        snprintf(label, sizeof(label), "%u", frequency_mhz + SPAN_HALF_MHZ);
        text(W - text_width(label), 0, label);
    }
    for (int x = 0; x < W; x += 9) pixel(x, 6);
    pixel(W - 1, 6);

    int waterfall_top = HEADER_ROWS;
    if (s->mode == MODE_SPLIT) {
        int bottom = HEADER_ROWS + SPECTRUM_ROWS - 1;
        int floor_db = s->floor_q4 >> 4;
        for (int x = 0; x < W; x++) {
            int height = ((int)s->column_db[x] - floor_db - 4) * SPECTRUM_ROWS / 50; /* 25 dB */
            if (height < 0) height = 0;
            if (height > SPECTRUM_ROWS) height = SPECTRUM_ROWS;
            for (int y = 0; y < height; y++) pixel(x, bottom - y);
        }
        waterfall_top += SPECTRUM_ROWS;
    }
    for (int y = waterfall_top; y < H; y++) {
        int age = y - waterfall_top;
        const uint8_t *row = s->history[(s->history_head + HISTORY - age) % HISTORY];
        for (int x = 0; x < W; x++)
            if (row[x >> 3] & (0x80u >> (x & 7))) pixel(x, y);
    }
}

/* ---- Signal processing ------------------------------------------------ */

static unsigned bit_reverse(unsigned value, unsigned bits) {
    unsigned result = 0;
    for (unsigned j = 0; j < bits; j++, value >>= 1) result = (result << 1) | (value & 1);
    return result;
}

/* ESP-WebSDR shows conj(I+jQ): display bin d holds FFT bin (n/2-d) mod n.
 * The radix-2 kernel leaves bins in bit-reversed order. */
static void build_tables(void) {
    unsigned bits = 0;
    while ((1u << bits) < FFT_N) bits++;
    for (unsigned j = 0; j < FFT_N; j++)
        s->window[j] = (int16_t)lrintf(16383.5f * (1 - cosf(2 * (float)M_PI * j / FFT_N)));
    for (unsigned d = 0; d < W * BINS_PER_COL; d++) {
        unsigned bin = (FFT_N / 2 - (FIRST_BIN + d)) & (FFT_N - 1);
        s->position[d] = bit_reverse(bin, bits);
    }
}

static void no_poll(void *context) {
    (void)context;
}

static void transform_block(const uint32_t *words) {
    for (unsigned j = 0; j < FFT_N; j++) {
        uint32_t w = words[j];
        int32_t i = (int32_t)(w << 22) >> 22, q = (int32_t)(w << 12) >> 22;
        s->fft[2 * j] = spectrum_sat16((i * s->window[j]) >> 9);
        s->fft[2 * j + 1] = spectrum_sat16((q * s->window[j]) >> 9);
    }
    spectrum_fft_poll(s->fft, FFT_N, dsps_fft_w_table_sc16, no_poll, NULL);
    spectrum_dc_apply(&s->dc, s->fft, FFT_N);
    for (unsigned d = 0; d < W * BINS_PER_COL; d++) {
        unsigned p = s->position[d];
        uint32_t power = spectrum_complex_power(s->fft[2 * p], s->fft[2 * p + 1]);
        if (power > s->peak[d]) s->peak[d] = power;
    }
    s->line_ffts++;
}

static void process_snapshot(const uint32_t *words, unsigned count) {
    unsigned blocks = count / FFT_N, chosen[STRONGEST + 1], picks = 0;
    uint32_t energy[BLOCKS];
    for (unsigned b = 0; b < blocks; b++) {
        uint32_t sum = 0;
        for (unsigned j = b * FFT_N; j < (b + 1) * FFT_N; j++) {
            int32_t i = (int32_t)(words[j] << 22) >> 22, q = (int32_t)(words[j] << 12) >> 22;
            sum += (uint32_t)(i * i + q * q); /* 256 * 2 * 512^2 fits */
        }
        energy[b] = sum;
    }
    for (; picks < STRONGEST && picks < blocks; picks++) {
        unsigned best = 0;
        for (unsigned b = 1; b < blocks; b++)
            if (energy[b] > energy[best]) best = b;
        chosen[picks] = best;
        energy[best] = 0;
    }
    s->rotating_block = (s->rotating_block + 1) % blocks;
    if (energy[s->rotating_block]) chosen[picks++] = s->rotating_block;
    for (unsigned k = 0; k < picks; k++) transform_block(words + chosen[k] * FFT_N);
}

static const uint8_t bayer[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};

static void finish_line(void) {
    /* Bins next to DC carry residual LO leakage; let the column's other
     * bins speak for it, bridging the all-skipped centre column. */
    unsigned dc_display = FFT_N / 2 - FIRST_BIN;
    unsigned histogram[256] = {0};
    for (unsigned x = 0; x < W; x++) {
        uint32_t best = 0;
        bool valid = false;
        for (unsigned k = 0; k < BINS_PER_COL; k++) {
            unsigned d = x * BINS_PER_COL + k;
            if (d + 1 >= dc_display && d <= dc_display + 1) continue;
            valid = true;
            if (s->peak[d] > best) best = s->peak[d];
        }
        s->column_db[x] = valid ? spectrum_power_code(best) : (x ? s->column_db[x - 1] : 0);
        histogram[s->column_db[x]]++;
    }
    memset(s->peak, 0, sizeof(s->peak));
    s->last_line_ffts = s->line_ffts;
    s->line_ffts = 0;

    /* 25th percentile tracks the floor even with a busy band. */
    unsigned count = 0, percentile = 0;
    while (percentile < 255 && (count += histogram[percentile]) < W / 4) percentile++;
    if (s->floor_q4 < 0)
        s->floor_q4 = percentile << 4;
    else
        s->floor_q4 += ((int)(percentile << 4) - s->floor_q4) / 2;

    /* 0..16 levels over 24 dB, starting 2 dB above the floor. */
    int floor_db = s->floor_q4 >> 4;
    s->history_head = (s->history_head + 1) % HISTORY;
    uint8_t *row = s->history[s->history_head];
    memset(row, 0, (W + 7) / 8);
    s->line_seq++;
    for (unsigned x = 0; x < W; x++) {
        int level = ((int)s->column_db[x] - floor_db - 4) * 16 / 48;
        if (level > bayer[s->line_seq & 3][x & 3]) row[x >> 3] |= 0x80u >> (x & 7);
    }
}

/* ---- Public ----------------------------------------------------------- */

bool oled_waterfall_init(unsigned frequency_mhz) {
    if (s) return s->present;
    s = heap_caps_calloc(1, sizeof(*s), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s) return false;
    s->enabled = true;
    s->mode = MODE_SPLIT;
    s->floor_q4 = -1;
    build_tables();
    spectrum_fft_init();
    s->present = panel_init();
    if (!s->present) {
        heap_caps_free(s);
        s = NULL;
        return false;
    }
    char message[24];
    snprintf(message, sizeof(message), "ESP-SDR %u", frequency_mhz);
    set_toast(message);
    render(frequency_mhz, false);
    panel_flush();
    s->line_start = esp_timer_get_time();
    return true;
}

void oled_waterfall_step(unsigned frequency_mhz, bool host_active, spectrum_acquire_fn acquire,
                         oled_retune_fn retune) {
    (void)retune;
    static bool host_shown;
    if (!s || !s->present || !s->enabled) return;
    if (host_active) {
        if (!host_shown) {
            render(frequency_mhz, true);
            panel_flush();
            host_shown = true;
        }
        s->line_start = esp_timer_get_time();
        return;
    }
    host_shown = false;

    const uint32_t *words;
    unsigned elapsed;
    if (acquire(SNAPSHOT, 0, &words, &elapsed)) process_snapshot(words, SNAPSHOT);

    int64_t now = esp_timer_get_time();
    if (now - s->line_start >= line_period_us[s->mode] && s->line_ffts) {
        s->line_start = now;
        finish_line();
        render(frequency_mhz, false);
        panel_flush();
    }
}

bool oled_waterfall_command(const char *line) {
    char reply[96];
    unsigned value;
    char extra;
    if (!strcmp(line, "OLED?")) {
        if (!s) {
            burst_serial_send("OLED ABSENT ON 0 -1 0 0\n", sizeof("OLED ABSENT ON 0 -1 0 0\n") - 1);
            return true;
        }
        snprintf(reply, sizeof(reply), "OLED %s %s %u %d %u %u\n", s->present ? "PRESENT" : "ABSENT",
                 s->enabled ? "ON" : "OFF", (unsigned)s->mode, s->floor_q4 >> 4, s->line_seq,
                 s->last_line_ffts);
        burst_serial_send(reply, strlen(reply));
        return true;
    }
    if (!strcmp(line, "OLEDDUMP")) {
        /* ASCII copy of the current frame buffer, for bench checks. */
        char row[W + 1];
        for (unsigned y = 0; y < H; y++) {
            for (unsigned x = 0; x < W; x++)
                row[x] = s && (s->fb[y >> 3][x] & (1u << (y & 7))) ? '#' : '.';
            row[W] = '\n';
            burst_serial_send(row, sizeof(row));
        }
        snprintf(reply, sizeof(reply), "END %u\n", s ? s->line_seq : 0u);
        burst_serial_send(reply, strlen(reply));
        return true;
    }
    if (!strcmp(line, "OLEDLINE")) {
        /* Last line's column levels in 0.5 dB codes plus the floor. */
        snprintf(reply, sizeof(reply), "OLEDLINE %d", s ? s->floor_q4 >> 4 : -1);
        burst_serial_send(reply, strlen(reply));
        for (unsigned x = 0; x < W; x++) {
            snprintf(reply, sizeof(reply), " %u", s ? (unsigned)s->column_db[x] : 0u);
            burst_serial_send(reply, strlen(reply));
        }
        burst_serial_send("\n", 1);
        return true;
    }
    if (!strcmp(line, "OLED ON") || !strcmp(line, "OLED OFF")) {
        bool on = line[6] == 'N';
        if (s) {
            s->enabled = on;
            if (s->present && !on) {
                memset(s->fb, 0, sizeof(s->fb));
                panel_flush();
            }
        }
        burst_serial_send("OK\n", 3);
        return true;
    }
    if (sscanf(line, "OLEDMODE %u %c", &value, &extra) == 1 && value < MODE_COUNT) {
        if (s) s->mode = (view_mode_t)value;
        burst_serial_send("OK\n", 3);
        return true;
    }
    return false;
}
