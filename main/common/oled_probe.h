/* 5.8 GHz Raceband panorama layout and possible-VTX probes for the OLED.
 *
 * The display tunes each Raceband channel with the LO on its centre and tiles
 * OLED_COLS_PER_CHANNEL columns of the capture per channel. That keeps a
 * 23.4 MHz HDZero signal flat across the middle of its own span; a paired LO
 * puts half of it in the C5 filter skirt (widscan58's pair plan does this for
 * channel metrics, where only the RSSI window matters). The columns at the
 * two ends of a span are the noise-floor guard, the middle feeds two spectral
 * probes:
 *
 *  - ANALOG: power over +/-5 MHz above the guard floor, the RSSI window
 *    widscan58 flags as SIGNAL (its 6 dB signal threshold), with the excess
 *    power's centroid close to the channel.
 *  - HDZERO: a wide, flat block around the channel. The "worth trying" rule is
 *    fpvDROID's hdz_worth_trying (at least 60 % of the +/-10 MHz middle 6 dB
 *    over the floor); its digital judge's flat top and centre check are
 *    adapted here. A narrow 17 MHz HDZero fits the lower width bound.
 *
 * Both are candidates only: no decoder runs, and Wi-Fi, a spur or a strong
 * analog signal can look like one. The HDZero probe references (fpvDROID's
 * hdz::BandProbe, kepyur's detect.h) correlate the cyclic prefix over
 * milliseconds of contiguous samples; the C5 snapshot path only gives gapped
 * 0.2 ms bursts, so the display uses the spectrum shape those scans pre-filter
 * on instead. Thresholds are spectral heuristics, not calibrated on hardware.
 * The display and tests/test_oled_probe.py share this header, so no bound is
 * duplicated elsewhere.
 */
#pragma once
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define OLED_W 128u
#define OLED_H 64u
#define OLED_CHANNELS 8u
#define OLED_COLS_PER_CHANNEL (OLED_W / OLED_CHANNELS)
#define OLED_FFT_N 256u
#define OLED_FFT_BIN_MHZ 0.3125f
#define OLED_SLICE_HALF_MHZ 18.5f
#define OLED_COL_MHZ (2.0f * OLED_SLICE_HALF_MHZ / OLED_COLS_PER_CHANNEL)

_Static_assert(OLED_COLS_PER_CHANNEL % 2 == 0, "a channel needs a centre between two columns");
_Static_assert(OLED_CHANNELS * OLED_COLS_PER_CHANNEL == OLED_W, "one channel tile per span");

/* Raceband R1-R8, the same channel table as widscan58's channelPlan.ts. */
static const uint16_t oled_channel_mhz[OLED_CHANNELS] = {5658, 5695, 5732, 5769,
                                                          5806, 5843, 5880, 5917};

/* C5 board spurs from widscan58's c5_spurs_khz, at fixed RF wherever the LO
 * tunes. 5920 MHz is 3 MHz from R8; left in, its column mean still looks like
 * an analog signal there. finish_channel replaces a spur's column with the
 * quieter adjacent column. 5600 and 5712 sit outside or at a tile edge. */
static const uint16_t oled_spur_mhz[] = {5600, 5680, 5712, 5760, 5840, 5920};

/* HDZero's wide mode is specified at 27 MHz and measured filling about
 * 23.4 MHz; its narrow mode is 17 MHz. The guard starts outside even the full
 * 27 MHz channel width, so a wide signal cannot lift its own noise floor. */
#define OLED_GUARD_OFF_MHZ 14.0f
#define OLED_WIDE_OFF_MHZ 10.0f

/* widscan58 SIGNAL is SNR >= 6 dB in its +/-5 MHz RSSI window, over a floor
 * taken from the whole passband. Here the floor is the lower of two 2-column
 * guard means and sits below the mean noise; noise-only frames on the bench
 * C5 reached 6.7 dB. 9 dB leaves margin while staying far below a real VTX
 * (tens of dB over the floor). The centroid of the real R1 VTX on the bench
 * stayed within 1.4 MHz; off-Raceband signals and nearby Wi-Fi were 5 MHz or
 * more off, so 4 MHz separates them. */
#define OLED_ANALOG_WINDOW_MHZ 5.0f
#define OLED_ANALOG_MIN_DB 9.0f
#define OLED_ANALOG_CENTER_MAX_MHZ 4.0f

/* fpvDROID: kHdzLook = 10 MHz, kHdzMinDb = 6 dB, kHdzShare = 0.6. Its judge
 * wants a flat block 12-31 MHz wide (22-31 MHz for HDZero wide, 14-22 MHz for
 * narrow), within 2 MHz of the channel. 13.5 MHz is six columns: the smallest
 * block the 16-column tile can resolve for narrow HDZero; column edges add up
 * to 1.4 MHz, so the upper bound is 33 MHz rather than 31. */
#define OLED_HDZ_COL_DB 6.0f
#define OLED_HDZ_SHARE_MIN 0.60f
#define OLED_HDZ_WIDTH_MIN_MHZ 13.5f
#define OLED_HDZ_WIDTH_MAX_MHZ 33.0f
#define OLED_HDZ_FLAT_DB 3.0f
#define OLED_HDZ_FLAT_MIN 0.70f
#define OLED_HDZ_MEDIAN_MIN_DB 7.0f
#define OLED_HDZ_CENTER_MAX_MHZ 3.0f

/* Per-sweep exponential smoothing of the metrics below. One sweep is ~0.2 s;
 * a single noisy frame must not flicker a channel in or out of the list. */
#define OLED_EMA_ALPHA 0.4f

enum {
    OLED_M_ANALOG_SNR_DB,   /* mean power in +/-5 MHz over the guard floor */
    OLED_M_ANALOG_CENTER_MHZ, /* centroid of excess power over the whole tile */
    OLED_M_HDZ_SHARE,       /* fraction of +/-10 MHz columns >= 6 dB over floor */
    OLED_M_HDZ_WIDTH_MHZ,   /* continuous >= 6 dB block containing the channel */
    OLED_M_HDZ_FLAT,        /* fraction of the block within 3 dB of its median */
    OLED_M_HDZ_MEDIAN_DB,   /* median level of the block */
    OLED_M_HDZ_CENTER_MHZ,  /* block centre minus the channel centre */
    OLED_M_COUNT,
};

typedef struct {
    float v[OLED_M_COUNT];
} oled_metrics_t;

typedef enum { OLED_VTX_NONE = 0, OLED_VTX_ANALOG, OLED_VTX_HDZERO } oled_vtx_kind_t;

static inline const char *oled_vtx_name(oled_vtx_kind_t kind) {
    return kind == OLED_VTX_ANALOG ? "ANALOG" : kind == OLED_VTX_HDZERO ? "HDZERO" : "-";
}

/* Offset of column j's centre from its channel's nominal frequency. */
static inline float oled_column_offset_mhz(unsigned j) {
    return ((float)j - 0.5f * (OLED_COLS_PER_CHANNEL - 1)) * OLED_COL_MHZ;
}

/* x of the boundary between a channel tile's two centre columns; the R label
 * and its tick sit on this boundary. */
static inline unsigned oled_channel_center_x(unsigned ch) {
    return ch * OLED_COLS_PER_CHANNEL + OLED_COLS_PER_CHANNEL / 2;
}

static inline bool oled_column_has_spur(unsigned ch, unsigned j) {
    const float center = (float)oled_channel_mhz[ch] + oled_column_offset_mhz(j);
    const float lo = center - 0.5f * OLED_COL_MHZ;
    const float hi = center + 0.5f * OLED_COL_MHZ;
    for (unsigned k = 0; k < sizeof(oled_spur_mhz) / sizeof(oled_spur_mhz[0]); k++) {
        const float spur = (float)oled_spur_mhz[k];
        if (spur >= lo && spur < hi) return true;
    }
    return false;
}

/* Display-order FFT bins (offset = (d - N/2) * bin) whose centres fall in column j. */
static inline void oled_column_bins(unsigned j, unsigned *first, unsigned *end) {
    const float off = oled_column_offset_mhz(j);
    const float scale = 1.0f / OLED_FFT_BIN_MHZ;
    int a = (int)ceilf((off - 0.5f * OLED_COL_MHZ) * scale + OLED_FFT_N / 2.0f - 1e-3f);
    int b = (int)ceilf((off + 0.5f * OLED_COL_MHZ) * scale + OLED_FFT_N / 2.0f - 1e-3f);
    if (a < 0) a = 0;
    if (b > (int)OLED_FFT_N) b = (int)OLED_FFT_N;
    *first = (unsigned)a;
    *end = (unsigned)b;
}

/* The DC tracker's neighbours carry residual LO leakage; leave them out of
 * both the spectrum and the probes (columns 7 and 8 still have 6 bins each). */
static inline bool oled_bin_is_dc(unsigned d) {
    return d + 1 >= OLED_FFT_N / 2 && d <= OLED_FFT_N / 2 + 1;
}

static inline float oled_db_to_lin(float db) { return powf(10.0f, db * 0.1f); }
static inline float oled_lin_to_db(float lin) { return 10.0f * log10f(lin + 1e-30f); }

/* The local noise floor: the lower of the two guard means. The guard is
 * symmetric about the centred LO, so the two sides should agree; taking the
 * lower one keeps an off-channel signal in one guard from lifting the floor. */
static inline float oled_channel_floor_db(const uint8_t col_db[OLED_W], unsigned ch) {
    float sum[2] = {0, 0};
    unsigned count[2] = {0, 0};
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) {
        const float off = oled_column_offset_mhz(j);
        if (fabsf(off) < OLED_GUARD_OFF_MHZ) continue;
        const unsigned side = off > 0 ? 1u : 0u;
        sum[side] += oled_db_to_lin((float)col_db[ch * OLED_COLS_PER_CHANNEL + j]);
        count[side]++;
    }
    const float lo = count[0] ? sum[0] / (float)count[0] : 0.0f;
    const float hi = count[1] ? sum[1] / (float)count[1] : 0.0f;
    float guard = lo < hi ? lo : hi;
    /* Power codes are 20*log10(power) clamped at zero, so 0 dB is the lowest
     * floor that can be represented; a dead capture (all-zero codes) must not
     * turn every column into a 300 dB signal. */
    if (guard < 1.0f) guard = 1.0f;
    return oled_lin_to_db(guard);
}

static inline float oled_median(const float *values, unsigned n) {
    float sorted[OLED_COLS_PER_CHANNEL];
    for (unsigned i = 0; i < n; i++) sorted[i] = values[i];
    for (unsigned i = 1; i < n; i++) {
        const float v = sorted[i];
        unsigned j = i;
        while (j && sorted[j - 1] > v) {
            sorted[j] = sorted[j - 1];
            j--;
        }
        sorted[j] = v;
    }
    return n & 1u ? sorted[n / 2] : 0.5f * (sorted[n / 2 - 1] + sorted[n / 2]);
}

/* One channel's raw probe metrics from the completed panorama. */
static inline void oled_probe_channel(const uint8_t col_db[OLED_W], unsigned ch, oled_metrics_t *out) {
    const unsigned base = ch * OLED_COLS_PER_CHANNEL;
    const float floor_db = oled_channel_floor_db(col_db, ch);
    float rel[OLED_COLS_PER_CHANNEL];
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++)
        rel[j] = (float)col_db[base + j] - floor_db;

    float num = 0, den = 0, moment = 0, mass = 0;
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) {
        const float off = oled_column_offset_mhz(j);
        const float a = fmaxf(off - 0.5f * OLED_COL_MHZ, -OLED_ANALOG_WINDOW_MHZ);
        const float b = fminf(off + 0.5f * OLED_COL_MHZ, OLED_ANALOG_WINDOW_MHZ);
        if (b > a) {
            num += (b - a) * oled_db_to_lin(rel[j]);
            den += b - a;
        }
        const float excess = fmaxf(oled_db_to_lin(rel[j]) - 1.0f, 0.0f);
        moment += off * excess;
        mass += excess;
    }
    out->v[OLED_M_ANALOG_SNR_DB] = oled_lin_to_db(den ? num / den : 0.0f);
    out->v[OLED_M_ANALOG_CENTER_MHZ] = mass > 1e-9f ? moment / mass : 0.0f;

    unsigned wide[OLED_COLS_PER_CHANNEL], nwide = 0, anchor = 0;
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) {
        if (fabsf(oled_column_offset_mhz(j)) > OLED_WIDE_OFF_MHZ) continue;
        wide[nwide++] = j;
        if (rel[j] > rel[wide[anchor]]) anchor = nwide - 1;
    }
    unsigned over = 0;
    for (unsigned k = 0; k < nwide; k++)
        if (rel[wide[k]] >= OLED_HDZ_COL_DB) over++;
    out->v[OLED_M_HDZ_SHARE] = nwide ? (float)over / (float)nwide : 0.0f;

    out->v[OLED_M_HDZ_WIDTH_MHZ] = 0;
    out->v[OLED_M_HDZ_FLAT] = 0;
    out->v[OLED_M_HDZ_MEDIAN_DB] = 0;
    out->v[OLED_M_HDZ_CENTER_MHZ] = 0;
    if (nwide && rel[wide[anchor]] >= OLED_HDZ_COL_DB) {
        unsigned left = wide[anchor], right = wide[anchor];
        while (left && rel[left - 1] >= OLED_HDZ_COL_DB) left--;
        while (right + 1 < OLED_COLS_PER_CHANNEL && rel[right + 1] >= OLED_HDZ_COL_DB) right++;
        const float lo = oled_column_offset_mhz(left) - 0.5f * OLED_COL_MHZ;
        const float hi = oled_column_offset_mhz(right) + 0.5f * OLED_COL_MHZ;
        const float median = oled_median(rel + left, right - left + 1);
        unsigned flat = 0;
        for (unsigned j = left; j <= right; j++)
            if (fabsf(rel[j] - median) <= OLED_HDZ_FLAT_DB) flat++;
        out->v[OLED_M_HDZ_WIDTH_MHZ] = hi - lo;
        out->v[OLED_M_HDZ_FLAT] = (float)flat / (float)(right - left + 1);
        out->v[OLED_M_HDZ_MEDIAN_DB] = median;
        out->v[OLED_M_HDZ_CENTER_MHZ] = 0.5f * (lo + hi);
    }
}

static inline void oled_probe(const uint8_t col_db[OLED_W], oled_metrics_t out[OLED_CHANNELS]) {
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) oled_probe_channel(col_db, ch, &out[ch]);
}

static inline oled_vtx_kind_t oled_classify(const oled_metrics_t *m) {
    const bool hdzero = m->v[OLED_M_HDZ_SHARE] >= OLED_HDZ_SHARE_MIN &&
                        m->v[OLED_M_HDZ_WIDTH_MHZ] >= OLED_HDZ_WIDTH_MIN_MHZ &&
                        m->v[OLED_M_HDZ_WIDTH_MHZ] <= OLED_HDZ_WIDTH_MAX_MHZ &&
                        m->v[OLED_M_HDZ_FLAT] >= OLED_HDZ_FLAT_MIN &&
                        m->v[OLED_M_HDZ_MEDIAN_DB] >= OLED_HDZ_MEDIAN_MIN_DB &&
                        fabsf(m->v[OLED_M_HDZ_CENTER_MHZ]) <= OLED_HDZ_CENTER_MAX_MHZ;
    if (hdzero) return OLED_VTX_HDZERO;
    const bool analog = m->v[OLED_M_ANALOG_SNR_DB] >= OLED_ANALOG_MIN_DB &&
                        fabsf(m->v[OLED_M_ANALOG_CENTER_MHZ]) <= OLED_ANALOG_CENTER_MAX_MHZ;
    return analog ? OLED_VTX_ANALOG : OLED_VTX_NONE;
}

static inline float oled_ema_step(float previous, float current) {
    return previous + OLED_EMA_ALPHA * (current - previous);
}

static inline void oled_ema_update(oled_metrics_t *ema, const oled_metrics_t *raw) {
    for (unsigned i = 0; i < OLED_M_COUNT; i++) ema->v[i] = oled_ema_step(ema->v[i], raw->v[i]);
}
