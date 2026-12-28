/* Trait confirmation for the spectral ANALOG and HDZERO candidates.
 *
 * The spectral probes in oled_probe.h only say that a channel's power shape
 * could be a VTX.  A candidate is confirmed here by looking at the IQ itself:
 *
 *  - ANALOG: an analog VTX is FM over composite video, so its discriminator
 *    output repeats the horizontal line waveform.  The score is the peak
 *    normalized autocorrelation of the squashed discriminator at PAL/NTSC
 *    line lags.  It is invariant to polarity, level and carrier offset.
 *  - HDZERO: HDZero is 1024-point OFDM with a 32-sample cyclic prefix at
 *    27 MS/s.  The score correlates the prefix with the symbol tail at the
 *    corresponding lag, finds the best symbol phase, and averages the peak
 *    over the symbols in the snapshot.  A single accidental correlation
 *    (e.g. in analog video) is rejected by the symbol-to-symbol minimum.
 *
 * A snapshot is only 0.2 ms at 80 MS/s; the confirmation pass captures at
 * 40 MS/s so it spans twice as many symbols/lines.  This is still a trait
 * check, not a decoder: no video, FEC or packet data is recovered.
 */
#pragma once
#include "oled_probe.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define OLED_TRAIT_RATE_CODE 1u
#define OLED_TRAIT_RATE_HZ 40000000u

/* ---- ANALOG / CVBS ---------------------------------------------------- */

/* Boxcar-average the discriminator to OLED_CVBS_BLOCK_HZ.  The lag range
 * brackets both 15.625 kHz PAL and 15.734 kHz NTSC horizontal rates with
 * margin; the block rate keeps this range small enough to compute every lag
 * in one streaming pass. */
#define OLED_CVBS_DECIM 8u
#define OLED_CVBS_LAG_MIN 310u
#define OLED_CVBS_LAG_MAX 330u
#define OLED_CVBS_LAG_COUNT (OLED_CVBS_LAG_MAX - OLED_CVBS_LAG_MIN + 1u)
#define OLED_CVBS_MIN_CORR 0.20f
#define OLED_CVBS_MIN_RMS 16.0f

typedef struct {
    int16_t hist[OLED_CVBS_LAG_MAX + 1u];
    int64_t acc[OLED_CVBS_LAG_COUNT];
    int64_t e_left[OLED_CVBS_LAG_COUNT];
} oled_cvbs_ws_t;

/* ---- HDZERO / OFDM ---------------------------------------------------- */

#define OLED_HDZ_REF_HZ 27000000u
#define OLED_HDZ_FFT 1024u
#define OLED_HDZ_CP 32u
#define OLED_HDZ_LAG ((unsigned)(((unsigned long long)OLED_HDZ_FFT * OLED_TRAIT_RATE_HZ + \
                                  OLED_HDZ_REF_HZ / 2u) / OLED_HDZ_REF_HZ))
#define OLED_HDZ_CP_LEN ((unsigned)(((unsigned long long)OLED_HDZ_CP * OLED_TRAIT_RATE_HZ + \
                                     OLED_HDZ_REF_HZ / 2u) / OLED_HDZ_REF_HZ))
#define OLED_HDZ_SYMBOL ((float)(OLED_HDZ_FFT + OLED_HDZ_CP) * (float)OLED_TRAIT_RATE_HZ / \
                         (float)OLED_HDZ_REF_HZ)
#define OLED_HDZ_CP_AVG_MIN 0.55f
#define OLED_HDZ_CP_MIN_MIN 0.35f
#define OLED_HDZ_CP_MID_MAX 0.50f
#define OLED_HDZ_CP_MIN_SYMBOLS 4u
#define OLED_HDZ_CP_SEARCH 2
#define OLED_HDZ_SYMBOL_SPAN 12

typedef struct {
    int32_t re[OLED_HDZ_CP_LEN];
    int32_t im[OLED_HDZ_CP_LEN];
    int32_t e1[OLED_HDZ_CP_LEN];
    int32_t e2[OLED_HDZ_CP_LEN];
} oled_hdz_ws_t;

typedef union {
    oled_cvbs_ws_t cvbs;
    oled_hdz_ws_t hdz;
} oled_trait_ws_t;

typedef struct {
    float primary;   /* CVBS line correlation, or HDZero mean CP correlation */
    float secondary; /* HDZero minimum CP correlation; unused for CVBS */
    unsigned count;  /* HDZero symbols evaluated; unused for CVBS */
} oled_trait_result_t;

static inline void oled_trait_iq(uint32_t word, int32_t *i, int32_t *q) {
    *i = (int32_t)(word << 22) >> 22;
    *q = (int32_t)(word << 12) >> 22;
}

static inline int32_t oled_cvbs_block_f(const uint32_t *words, unsigned b, unsigned n, int32_t mean_i,
                                       int32_t mean_q) {
    const unsigned start = b * OLED_CVBS_DECIM;
    const unsigned end = start + OLED_CVBS_DECIM < n ? start + OLED_CVBS_DECIM : n;
    int32_t pi = 0, pq = 0;
    bool have = false;
    if (start) {
        oled_trait_iq(words[start - 1], &pi, &pq);
        pi -= mean_i;
        pq -= mean_q;
        have = true;
    }
    int64_t cross = 0, energy = 0;
    for (unsigned j = start; j < end; j++) {
        int32_t i, q;
        oled_trait_iq(words[j], &i, &q);
        i -= mean_i;
        q -= mean_q;
        if (have) cross += (int64_t)pq * i - (int64_t)pi * q;
        energy += (int64_t)i * i + (int64_t)q * q;
        pi = i;
        pq = q;
        have = true;
    }
    if (energy <= 0) return 0;
    int64_t f = (cross * 1024) / energy;
    if (f < -2048) f = -2048;
    if (f > 2047) f = 2047;
    return (int32_t)f;
}

/* Peak normalized autocorrelation of the FM discriminator at line lags. */
static inline float oled_cvbs_score(const uint32_t *words, unsigned n, oled_cvbs_ws_t *ws) {
    if (!words || !ws || n < OLED_CVBS_DECIM || n / OLED_CVBS_DECIM <= OLED_CVBS_LAG_MAX + 16u) return 0.0f;
    const unsigned blocks = n / OLED_CVBS_DECIM;
    int64_t sum_i = 0, sum_q = 0;
    for (unsigned j = 0; j < n; j++) {
        int32_t i, q;
        oled_trait_iq(words[j], &i, &q);
        sum_i += i;
        sum_q += q;
    }
    const int32_t mean_i = (int32_t)(sum_i / (int64_t)n);
    const int32_t mean_q = (int32_t)(sum_q / (int64_t)n);
    int64_t sum = 0, sumsq = 0;
    for (unsigned b = 0; b < blocks; b++) {
        const int32_t f = oled_cvbs_block_f(words, b, n, mean_i, mean_q);
        sum += f;
        sumsq += (int64_t)f * f;
    }
    const int32_t mean = (int32_t)(sum / (int64_t)blocks);
    const int64_t var = sumsq - (sum * sum) / (int64_t)blocks;
    if (var <= 0) return 0.0f;
    const float rms = sqrtf((float)var / (float)blocks);
    if (rms < OLED_CVBS_MIN_RMS) return 0.0f;
    memset(ws->acc, 0, sizeof(ws->acc));
    memset(ws->e_left, 0, sizeof(ws->e_left));
    const unsigned ring = OLED_CVBS_LAG_MAX + 1u;
    int64_t energy = 0;
    for (unsigned b = 0; b < blocks; b++) {
        const int32_t f = oled_cvbs_block_f(words, b, n, mean_i, mean_q);
        int32_t x = f - mean;
        if (x < -2048) x = -2048;
        if (x > 2047) x = 2047;
        ws->hist[b % ring] = (int16_t)x;
        if (b < OLED_CVBS_LAG_MAX) continue;
        energy += (int64_t)x * x;
        for (unsigned lag = OLED_CVBS_LAG_MIN; lag <= OLED_CVBS_LAG_MAX; lag++) {
            const int16_t old = ws->hist[(b - lag) % ring];
            const unsigned k = lag - OLED_CVBS_LAG_MIN;
            ws->acc[k] += (int64_t)x * old;
            ws->e_left[k] += (int64_t)old * old;
        }
    }
    const unsigned pairs = blocks - OLED_CVBS_LAG_MAX;
    if (pairs < 32u || energy <= 0) return 0.0f;
    float best = 0.0f;
    for (unsigned k = 0; k < OLED_CVBS_LAG_COUNT; k++) {
        if (ws->e_left[k] <= 0) continue;
        const float den = sqrtf((float)energy * (float)ws->e_left[k]);
        const float c = (float)ws->acc[k] / den;
        if (c > best) best = c;
    }
    if (best > 1.0f) best = 1.0f;
    return best;
}

/* ---- HDZERO cyclic prefix -------------------------------------------- */

static inline void oled_hdz_term(const uint32_t *words, unsigned at, int32_t *re, int32_t *im, int32_t *e1,
                                 int32_t *e2) {
    int32_t ai, aq, bi, bq;
    oled_trait_iq(words[at], &ai, &aq);
    oled_trait_iq(words[at + OLED_HDZ_LAG], &bi, &bq);
    *re = bi * ai + bq * aq;
    *im = bq * ai - bi * aq;
    *e1 = ai * ai + aq * aq;
    *e2 = bi * bi + bq * bq;
}

static inline float oled_hdz_corr_at(const uint32_t *words, unsigned start) {
    int64_t cre = 0, cim = 0, e1 = 0, e2 = 0;
    for (unsigned m = 0; m < OLED_HDZ_CP_LEN; m++) {
        int32_t re, im, a, b;
        oled_hdz_term(words, start + m, &re, &im, &a, &b);
        cre += re;
        cim += im;
        e1 += a;
        e2 += b;
    }
    if (e1 <= 0 || e2 <= 0) return 0.0f;
    return sqrtf((float)(cre * cre + cim * cim)) / sqrtf((float)e1 * (float)e2);
}

/* Mean and minimum normalized CP correlation over the symbols in a snapshot.
 * Returns 0 unless both thresholds pass. */
static inline float oled_hdz_score(const uint32_t *words, unsigned n, oled_hdz_ws_t *ws,
                                   oled_trait_result_t *out) {
    if (out) memset(out, 0, sizeof(*out));
    if (!words || !ws || n <= OLED_HDZ_LAG + OLED_HDZ_CP_LEN + OLED_HDZ_CP_LEN) return 0.0f;
    const unsigned last = n - OLED_HDZ_LAG - OLED_HDZ_CP_LEN;
    int64_t cre = 0, cim = 0, se1 = 0, se2 = 0;
    for (unsigned m = 0; m < OLED_HDZ_CP_LEN; m++) {
        int32_t re, im, a, b;
        oled_hdz_term(words, m, &re, &im, &a, &b);
        ws->re[m] = re;
        ws->im[m] = im;
        ws->e1[m] = a;
        ws->e2[m] = b;
        cre += re;
        cim += im;
        se1 += a;
        se2 += b;
    }
    float best_ratio = -1.0f;
    unsigned best_start = 0;
    for (unsigned start = 0; start <= last; start++) {
        if (start) {
            const unsigned slot = (start - 1u) % OLED_HDZ_CP_LEN;
            cre -= ws->re[slot];
            cim -= ws->im[slot];
            se1 -= ws->e1[slot];
            se2 -= ws->e2[slot];
            int32_t re, im, a, b;
            oled_hdz_term(words, start + OLED_HDZ_CP_LEN - 1u, &re, &im, &a, &b);
            ws->re[slot] = re;
            ws->im[slot] = im;
            ws->e1[slot] = a;
            ws->e2[slot] = b;
            cre += re;
            cim += im;
            se1 += a;
            se2 += b;
        }
        if (se1 <= 0 || se2 <= 0) continue;
        const int64_t mag2 = cre * cre + cim * cim;
        const float den = (float)se1 * (float)se2;
        if (den <= 0.0f) continue;
        const float ratio = (float)mag2 / den;
        if (ratio > best_ratio) {
            best_ratio = ratio;
            best_start = start;
        }
    }
    if (best_ratio <= 0.0f) return 0.0f;
    unsigned count = 0;
    float sum = 0.0f, minimum = 1.0f;
    float mid_sum = 0.0f;
    unsigned mid_count = 0;
    for (int k = -OLED_HDZ_SYMBOL_SPAN; k <= OLED_HDZ_SYMBOL_SPAN; k++) {
        const int64_t target = (int64_t)best_start + (int64_t)lrintf((float)k * OLED_HDZ_SYMBOL);
        if (target < 0 || target > (int64_t)last) continue;
        float best = 0.0f;
        for (int off = -OLED_HDZ_CP_SEARCH; off <= OLED_HDZ_CP_SEARCH; off++) {
            const int64_t s = target + off;
            if (s < 0 || s > (int64_t)last) continue;
            const float c = oled_hdz_corr_at(words, (unsigned)s);
            if (c > best) best = c;
        }
        sum += best;
        if (best < minimum) minimum = best;
        count++;
        const int64_t mid = target + (int64_t)lrintf(0.5f * OLED_HDZ_SYMBOL);
        if (mid >= 0 && mid <= (int64_t)last) {
            mid_sum += oled_hdz_corr_at(words, (unsigned)mid);
            mid_count++;
        }
    }
    if (out) {
        out->primary = count ? sum / (float)count : 0.0f;
        out->secondary = count ? minimum : 0.0f;
        out->count = count;
    }
    if (count < OLED_HDZ_CP_MIN_SYMBOLS) return 0.0f;
    if (mid_count && mid_sum / (float)mid_count > OLED_HDZ_CP_MID_MAX) return 0.0f;
    const float avg = sum / (float)count;
    if (avg < OLED_HDZ_CP_AVG_MIN || minimum < OLED_HDZ_CP_MIN_MIN) return 0.0f;
    return avg;
}

static inline bool oled_trait_confirm(oled_vtx_kind_t kind, const uint32_t *words, unsigned n,
                                      oled_trait_ws_t *ws, oled_trait_result_t *out) {
    if (out) memset(out, 0, sizeof(*out));
    if (!ws) return false;
    if (kind == OLED_VTX_ANALOG) {
        const float score = oled_cvbs_score(words, n, &ws->cvbs);
        if (out) out->primary = score;
        return score >= OLED_CVBS_MIN_CORR;
    }
    if (kind == OLED_VTX_HDZERO) {
        const float score = oled_hdz_score(words, n, &ws->hdz, out);
        return score > 0.0f;
    }
    return false;
}
