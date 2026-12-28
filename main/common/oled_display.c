/* ESP32-C5 128x64 SSD1306 (I2C 0x3C, SDA GPIO2 / SCL GPIO3) stand-alone
 * 5.8 GHz Raceband VTX monitor.
 *
 * While no host holds the serial lease the display tunes the C5 to each
 * Raceband channel in turn, keeping the LO on the channel centre so a HDZero
 * signal stays flat over its own tile. Each 80 MS/s snapshot is scanned for
 * block energy; its strongest 256-sample blocks plus one rotating block feed
 * max-held 256-point FFTs. Each channel's tile spans OLED_SLICE_HALF_MHZ
 * around its centre and is tiled by OLED_COLS_PER_CHANNEL columns; column
 * levels are the mean power of the FFT bins in them (DC neighbours left out).
 *
 * After a sweep, oled_probe.h turns the panorama into raw metrics, smooths
 * them with an EMA and classifies each channel as a possible ANALOG or HDZERO
 * VTX. A candidate then triggers a short confirmation pass on that channel:
 * oled_traits.h checks the IQ for CVBS line-sync periodicity or HDZero's
 * cyclic prefix. The top of the panel is the 5.8 GHz spectrum with R1-R8 on
 * the channel centres in place of frequency numbers; the lower part lists
 * candidates, with '?' until the trait check confirms them.
 *
 * Unlike the other targets, C5 static RAM has almost no headroom next to the
 * RF dump reservation, so every display buffer is allocated on the heap.
 * There is no board button: power changes through OLED ON/OFF. The receiver
 * saves and restores the host's tuning around this display's retunes. */
#include "oled_display.h"
#include "burst_serial.h"
#include "oled_probe.h"
#include "oled_traits.h"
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

#define W OLED_W
#define H OLED_H
#define PAGES (H / 8)
#define FFT_N OLED_FFT_N
#define SNAPSHOT (63u * FFT_N) /* 201.6 us; capture limit is 16380 */
#define BLOCKS (SNAPSHOT / FFT_N)
#define STRONGEST 3u
#define DWELL_US 15000
#define DISPLAY_FLOOR_DB 2.0f
#define DISPLAY_RANGE_DB 22.0f
#define CONFIRM_TRIES 6u
#define CONFIRM_PASSES 3u

/* Vertical layout, all rows 5 pixels tall (3x5 glyphs). */
#define RULE_Y 5
#define LABEL_Y 7
#define TICK_Y 12
#define GRAPH_BOTTOM 34
#define GRAPH_ROWS 21
#define LIST_Y 37
#define LIST_ROW_Y 44
#define LIST_ROW_STEP 7
#define LIST_COLUMNS 3u
#define LIST_COL_X 43

#ifndef CONFIG_ESP_SDR_OLED_SDA
#define CONFIG_ESP_SDR_OLED_SDA 2
#endif
#ifndef CONFIG_ESP_SDR_OLED_SCL
#define CONFIG_ESP_SDR_OLED_SCL 3
#endif
#ifndef CONFIG_ESP_SDR_OLED_COLUMN_OFFSET
#define CONFIG_ESP_SDR_OLED_COLUMN_OFFSET 0
#endif

typedef struct {
    i2c_master_dev_handle_t panel;
    bool present, enabled, host_shown, need_tune;
    uint8_t fb[PAGES][W];
    int16_t fft[2 * FFT_N] __attribute__((aligned(16)));
    int16_t window[FFT_N];
    uint8_t position[FFT_N]; /* FFT output index per display-order bin */
    uint32_t peak[FFT_N];
    spectrum_dc_t dc;
    uint8_t col_db[W]; /* last completed panorama, 1 dB power codes */
    bool col_valid;
    unsigned channel, snapshots, sweeps, sweep_ffts, last_sweep_ffts;
    int64_t dwell_start;
    unsigned rotating_block;
    oled_metrics_t ema[OLED_CHANNELS];
    oled_vtx_kind_t kind[OLED_CHANNELS];
    bool confirmed[OLED_CHANNELS];
    bool confirming, confirm_tune;
    unsigned confirm_ch, confirm_tries, confirm_passes;
    oled_trait_ws_t trait_ws;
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
    case '?': return 061202;
    default: return 0;
    }
}

static int text(int x, int y, const char *str) {
    for (; *str; str++, x += 4) {
        uint16_t g = glyph(*str);
        for (int row = 0; row < 5; row++)
            for (int col = 0; col < 3; col++)
                if (g & (1u << (14 - row * 3 - col))) pixel(x + col, y + row);
    }
    return x;
}

static int text_width(const char *str) {
    return str[0] ? (int)strlen(str) * 4 - 1 : 0;
}

static void render(bool host_active) {
    memset(s->fb, 0, sizeof(s->fb));
    if (host_active) {
        text((W - text_width("USB HOST")) / 2, 0, "USB HOST");
    } else {
        text(0, 0, "5.8GHz");
    }
    for (unsigned x = 0; x < W; x++) pixel((int)x, RULE_Y);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) {
        char label[3] = {'R', (char)('1' + ch), '\0'};
        const unsigned cx = oled_channel_center_x(ch);
        text((int)cx - 3, LABEL_Y, label);
        pixel((int)cx - 1, TICK_Y);
        pixel((int)cx, TICK_Y);
    }
    for (unsigned x = 0; x < W; x++) pixel((int)x, GRAPH_BOTTOM);
    if (s->col_valid) {
        for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) {
            const float floor_db = oled_channel_floor_db(s->col_db, ch);
            const unsigned base = ch * OLED_COLS_PER_CHANNEL;
            for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) {
                const float rel = (float)s->col_db[base + j] - floor_db;
                int height = (int)lroundf((rel - DISPLAY_FLOOR_DB) * GRAPH_ROWS / DISPLAY_RANGE_DB);
                if (height < 0) height = 0;
                if (height > GRAPH_ROWS) height = GRAPH_ROWS;
                for (int y = 0; y < height; y++) pixel((int)(base + j), GRAPH_BOTTOM - 1 - y);
            }
        }
    }
    text(0, LIST_Y, "MAYBE VTX");
    if (!s->col_valid) {
        text((W - text_width("SCANNING")) / 2, LIST_ROW_Y, "SCANNING");
        return;
    }
    unsigned shown = 0;
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) {
        if (s->kind[ch] == OLED_VTX_NONE) continue;
        char entry[16];
        snprintf(entry, sizeof(entry), "R%u %s%s", ch + 1, oled_vtx_name(s->kind[ch]),
                 s->confirmed[ch] ? "" : "?");
        const int x = (int)(shown % LIST_COLUMNS) * LIST_COL_X;
        const int y = (int)LIST_ROW_Y + (int)(shown / LIST_COLUMNS) * LIST_ROW_STEP;
        text(x, y, entry);
        shown++;
    }
    if (!shown) text((W - text_width("NONE SEEN")) / 2, LIST_ROW_Y, "NONE SEEN");
}

/* ---- Signal processing ------------------------------------------------ */

static unsigned bit_reverse(unsigned value, unsigned bits) {
    unsigned result = 0;
    for (unsigned j = 0; j < bits; j++, value >>= 1) result = (result << 1) | (value & 1);
    return result;
}

/* ESP-WebSDR shows conj(I+jQ): display bin d holds FFT bin (n/2-d) mod n.
 * The radix-2 kernel with ESP-DSP's bit-reversed twiddles leaves bins in
 * bit-reversed order. */
static void build_tables(void) {
    unsigned bits = 0;
    while ((1u << bits) < FFT_N) bits++;
    for (unsigned j = 0; j < FFT_N; j++)
        s->window[j] = (int16_t)lrintf(16383.5f * (1 - cosf(2 * (float)M_PI * j / FFT_N)));
    for (unsigned d = 0; d < FFT_N; d++) {
        unsigned bin = (FFT_N / 2 - d) & (FFT_N - 1);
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
    for (unsigned d = 0; d < FFT_N; d++) {
        unsigned p = s->position[d];
        uint32_t power = spectrum_complex_power(s->fft[2 * p], s->fft[2 * p + 1]);
        if (power > s->peak[d]) s->peak[d] = power;
    }
    s->sweep_ffts++;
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
    s->snapshots++;
}

/* Turn the max-held bins of the channel just captured into its panorama columns. */
static void finish_channel(void) {
    const unsigned base = s->channel * OLED_COLS_PER_CHANNEL;
    uint8_t db[OLED_COLS_PER_CHANNEL];
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) {
        unsigned first, end;
        oled_column_bins(j, &first, &end);
        uint64_t sum = 0;
        unsigned count = 0;
        for (unsigned d = first; d < end; d++) {
            if (oled_bin_is_dc(d)) continue;
            sum += s->peak[d];
            count++;
        }
        db[j] = count ? spectrum_mean_power_code((float)sum / (float)count) : 0;
    }
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) {
        if (!oled_column_has_spur(s->channel, j)) continue;
        unsigned quiet = 0xff;
        if (j) quiet = db[j - 1];
        if (j + 1 < OLED_COLS_PER_CHANNEL && db[j + 1] < quiet) quiet = db[j + 1];
        if (quiet != 0xff) db[j] = (uint8_t)quiet;
    }
    memcpy(s->col_db + base, db, sizeof(db));
    memset(s->peak, 0, sizeof(s->peak));
    memset(&s->dc, 0, sizeof(s->dc));
    s->snapshots = 0;
    s->channel = (s->channel + 1) % OLED_CHANNELS;
}

static void finish_sweep(void) {
    oled_metrics_t raw[OLED_CHANNELS];
    oled_probe(s->col_db, raw);
    memset(s->confirmed, 0, sizeof(s->confirmed));
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) {
        if (s->sweeps == 0)
            s->ema[ch] = raw[ch];
        else
            oled_ema_update(&s->ema[ch], &raw[ch]);
        /* The smoothed metrics debounce weak signals; the raw check keeps a
         * lagging centroid from accepting a strong off-centre burst (seen on
         * hardware). Both have to agree. */
        const oled_vtx_kind_t smoothed = oled_classify(&s->ema[ch]);
        s->kind[ch] = oled_classify(&raw[ch]) == smoothed ? smoothed : OLED_VTX_NONE;
    }
    s->confirming = false;
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) {
        if (s->kind[ch] == OLED_VTX_NONE) continue;
        s->confirming = true;
        s->confirm_ch = ch;
        s->confirm_tries = 0;
        s->confirm_passes = 0;
        s->confirm_tune = true;
        break;
    }
    s->col_valid = true;
    s->sweeps++;
    s->last_sweep_ffts = s->sweep_ffts;
    s->sweep_ffts = 0;
    render(false);
    panel_flush();
}

/* Drop all state of a sweep in progress; keep the last completed panorama. */
static void restart_dwell(void) {
    s->need_tune = true;
    s->confirming = false;
    s->confirm_tune = false;
    s->channel = 0;
    s->snapshots = 0;
    s->dwell_start = 0;
    s->rotating_block = 0;
    memset(s->peak, 0, sizeof(s->peak));
    memset(&s->dc, 0, sizeof(s->dc));
}

/* Stop the displayed data and start over, e.g. after OLED ON. */
static void reset_scan(void) {
    restart_dwell();
    s->sweeps = 0;
    s->sweep_ffts = 0;
    s->last_sweep_ffts = 0;
    s->col_valid = false;
    memset(s->col_db, 0, sizeof(s->col_db));
    memset(s->ema, 0, sizeof(s->ema));
    memset(s->kind, 0, sizeof(s->kind));
    memset(s->confirmed, 0, sizeof(s->confirmed));
}

static void maybe_text(char *out, size_t size) {
    size_t used = 0;
    out[0] = '\0';
    if (!s) return;
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) {
        if (s->kind[ch] == OLED_VTX_NONE) continue;
        int n = snprintf(out + used, size - used, "%sR%u=%s%s", used ? "," : "", ch + 1,
                         oled_vtx_name(s->kind[ch]), s->confirmed[ch] ? "" : "?");
        if (n < 0 || (size_t)n >= size - used) break;
        used += (size_t)n;
    }
    if (!used) snprintf(out, size, "-");
}

/* Move to the next spectral candidate, or finish the confirmation pass.
 * After the pass the normal scan restarts with a fresh tune of R1. */
static void confirm_advance(void) {
    s->confirming = false;
    for (unsigned ch = s->confirm_ch + 1u; ch < OLED_CHANNELS; ch++) {
        if (s->kind[ch] == OLED_VTX_NONE) continue;
        s->confirming = true;
        s->confirm_ch = ch;
        s->confirm_tries = 0;
        s->confirm_passes = 0;
        s->confirm_tune = true;
        return;
    }
    s->confirm_tune = false;
    s->need_tune = true;
    render(false);
    panel_flush();
}

/* One 40 MS/s snapshot per call keeps the loop responsive and lets the host
 * lease preempt the pass. A candidate is confirmed after CONFIRM_PASSES
 * passing snapshots, and given up after CONFIRM_TRIES attempts. */
static void confirm_step(spectrum_acquire_fn acquire, oled_retune_fn retune) {
    if (s->confirm_tune) {
        s->confirm_tune = false;
        retune(oled_channel_mhz[s->confirm_ch]);
        return;
    }
    const uint32_t *words = NULL;
    unsigned elapsed = 0;
    bool passed = false;
    if (acquire(SNAPSHOT, OLED_TRAIT_RATE_CODE, &words, &elapsed))
        passed = oled_trait_confirm(s->kind[s->confirm_ch], words, SNAPSHOT, &s->trait_ws, NULL);
    s->confirm_tries++;
    if (passed) s->confirm_passes++;
    if (s->confirm_passes >= CONFIRM_PASSES) {
        s->confirmed[s->confirm_ch] = true;
        confirm_advance();
    } else if (s->confirm_tries >= CONFIRM_TRIES) {
        confirm_advance();
    }
}

/* ---- Public ----------------------------------------------------------- */

bool oled_display_init(void) {
    if (s) return s->present;
    s = heap_caps_calloc(1, sizeof(*s), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s) return false;
    s->enabled = true;
    build_tables();
    spectrum_fft_init();
    s->present = panel_init();
    if (!s->present) {
        heap_caps_free(s);
        s = NULL;
        return false;
    }
    reset_scan();
    render(false);
    panel_flush();
    return true;
}

void oled_display_step(bool host_active, spectrum_acquire_fn acquire, oled_retune_fn retune) {
    if (!s || !s->present || !s->enabled) return;
    if (host_active) {
        if (!s->host_shown) {
            render(true);
            panel_flush();
            s->host_shown = true;
            restart_dwell();
        }
        return;
    }
    s->host_shown = false;

    if (s->confirming) {
        confirm_step(acquire, retune);
        return;
    }

    if (s->need_tune) {
        s->need_tune = false;
        memset(s->peak, 0, sizeof(s->peak));
        memset(&s->dc, 0, sizeof(s->dc));
        s->snapshots = 0;
        s->dwell_start = 0;
        retune(oled_channel_mhz[s->channel]);
    }

    const uint32_t *words;
    unsigned elapsed;
    if (acquire(SNAPSHOT, 0, &words, &elapsed)) {
        process_snapshot(words, SNAPSHOT);
        if (!s->dwell_start) s->dwell_start = esp_timer_get_time();
    }
    int64_t now = esp_timer_get_time();
    if (s->snapshots && s->dwell_start && now - s->dwell_start >= DWELL_US) {
        finish_channel();
        if (s->channel == 0) finish_sweep();
        if (!s->confirming) retune(oled_channel_mhz[s->channel]);
        s->dwell_start = 0;
    }
}

bool oled_display_command(const char *line) {
    char reply[192];
    if (!strcmp(line, "OLED?")) {
        if (!s) {
            burst_serial_send("OLED ABSENT ON 0 0 -\n", sizeof("OLED ABSENT ON 0 0 -\n") - 1);
            return true;
        }
        char maybe[96];
        maybe_text(maybe, sizeof(maybe));
        snprintf(reply, sizeof(reply), "OLED %s %s %u %u %s\n", s->present ? "PRESENT" : "ABSENT",
                 s->enabled ? "ON" : "OFF", s->sweeps, s->last_sweep_ffts, maybe);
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
        snprintf(reply, sizeof(reply), "END %u\n", s ? s->sweeps : 0u);
        burst_serial_send(reply, strlen(reply));
        return true;
    }
    if (!strcmp(line, "OLEDLINE")) {
        /* Per-channel floor and the completed panorama, in 1 dB codes. */
        snprintf(reply, sizeof(reply), "OLEDLINE");
        burst_serial_send(reply, strlen(reply));
        for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) {
            int floor_db = s && s->col_valid ? (int)lroundf(oled_channel_floor_db(s->col_db, ch)) : -1;
            snprintf(reply, sizeof(reply), " %d", floor_db);
            burst_serial_send(reply, strlen(reply));
        }
        for (unsigned x = 0; x < W; x++) {
            snprintf(reply, sizeof(reply), " %u", s ? (unsigned)s->col_db[x] : 0u);
            burst_serial_send(reply, strlen(reply));
        }
        burst_serial_send("\n", 1);
        return true;
    }
    if (!strcmp(line, "OLED ON") || !strcmp(line, "OLED OFF")) {
        bool on = line[6] == 'N';
        if (s) {
            s->enabled = on;
            s->host_shown = false;
            reset_scan();
            if (s->present) {
                if (on) {
                    render(false);
                    panel_flush();
                } else {
                    memset(s->fb, 0, sizeof(s->fb));
                    panel_flush();
                }
            }
        }
        burst_serial_send("OK\n", 3);
        return true;
    }
    return false;
}

bool oled_display_passive(const char *line) {
    if (strcmp(line, "OLED?") && strcmp(line, "OLEDLINE") && strcmp(line, "OLEDDUMP")) return false;
    return oled_display_command(line);
}
