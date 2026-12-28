"""CVBS line-sync and HDZero cyclic-prefix confirmation on synthetic IQ."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "oled_traits.h"

#define N 16128u
static uint32_t rng_state;
static double rnd(void) {
    rng_state = rng_state * 1664525u + 1013904223u;
    return (double)(rng_state >> 8) / (double)0xffffffu * 2.0 - 1.0;
}
static void put_word(uint32_t *w, unsigned i, double iv, double qv) {
    if (iv > 511) iv = 511;
    if (iv < -512) iv = -512;
    if (qv > 511) qv = 511;
    if (qv < -512) qv = -512;
    w[i] = ((uint32_t)lrint(iv) & 0x3ffu) | (((uint32_t)lrint(qv) & 0x3ffu) << 10);
}
static void fill_cvbs(uint32_t *w, uint32_t seed, double fs, double dev_hz, double noise) {
    rng_state = seed;
    const unsigned line = (unsigned)lround(64e-6 * fs);
    const unsigned sync = (unsigned)lround(4.7e-6 * fs);
    const unsigned blank = (unsigned)lround(10e-6 * fs);
    double phase = 0.0;
    for (unsigned i = 0; i < N; i++) {
        const unsigned p = i % line;
        double v;
        if (p < sync) v = -1.0;
        else if (p < blank) v = 0.0;
        else if (p < blank + sync) v = 0.2;
        else v = 0.2 + 0.6 * rnd();
        phase += 2.0 * M_PI * dev_hz * v / fs;
        put_word(w, i, 200.0 * cos(phase) + noise * rnd(), 200.0 * sin(phase) + noise * rnd());
    }
}
static void fill_hdzero(uint32_t *w, uint32_t seed, double noise, double cfo_hz) {
    rng_state = seed;
    const double fs = (double)OLED_TRAIT_RATE_HZ;
    const unsigned body_len = (unsigned)lround((double)OLED_HDZ_FFT * fs / (double)OLED_HDZ_REF_HZ);
    const unsigned cp_len = (unsigned)lround((double)OLED_HDZ_CP * fs / (double)OLED_HDZ_REF_HZ);
    const unsigned symbol = body_len + cp_len;
    static double br[2048], bi[2048];
    unsigned at = 0;
    double phase = 0.0;
    while (at < N) {
        for (unsigned j = 0; j < body_len; j++) {
            br[j] = rnd();
            bi[j] = rnd();
        }
        for (unsigned p = 0; p < symbol && at < N; p++, at++) {
            const unsigned j = p < cp_len ? body_len - cp_len + p : p - cp_len;
            phase += 2.0 * M_PI * cfo_hz / fs;
            const double c = cos(phase), s = sin(phase);
            const double re = 200.0 * (br[j] * c - bi[j] * s) + noise * rnd();
            const double im = 200.0 * (br[j] * s + bi[j] * c) + noise * rnd();
            put_word(w, at, re, im);
        }
    }
}
static void fill_noise(uint32_t *w, uint32_t seed, double sigma) {
    rng_state = seed;
    for (unsigned i = 0; i < N; i++)
        put_word(w, i, sigma * rnd(), sigma * rnd());
}
static void fill_cw(uint32_t *w, uint32_t seed, double hz, double noise) {
    rng_state = seed;
    double phase = 0.0;
    for (unsigned i = 0; i < N; i++) {
        phase += 2.0 * M_PI * hz / (double)OLED_TRAIT_RATE_HZ;
        put_word(w, i, 200.0 * cos(phase) + noise * rnd(), 200.0 * sin(phase) + noise * rnd());
    }
}

int main(void) {
    setvbuf(stdout, NULL, _IONBF, 0);
    static uint32_t w[N];
    oled_trait_ws_t ws;
    oled_trait_result_t res;
    assert(sizeof(oled_trait_ws_t) <= 1024u);

    /* FM video at PAL and NTSC line rates confirms ANALOG only. */
    fill_cvbs(w, 11, (double)OLED_TRAIT_RATE_HZ, 3.0e6, 10.0);
    assert(oled_trait_confirm(OLED_VTX_ANALOG, w, N, &ws, &res));
    assert(res.primary >= OLED_CVBS_MIN_CORR);
    const bool cvbs_as_hdz = oled_trait_confirm(OLED_VTX_HDZERO, w, N, &ws, &res);
    assert(!cvbs_as_hdz);

    fill_cvbs(w, 12, (double)OLED_TRAIT_RATE_HZ, 2.0e6, 30.0);
    assert(oled_trait_confirm(OLED_VTX_ANALOG, w, N, &ws, &res));

    /* HDZero CP-OFDM confirms HDZERO only, including a carrier offset. */
    fill_hdzero(w, 21, 15.0, 0.0);
    assert(oled_trait_confirm(OLED_VTX_HDZERO, w, N, &ws, &res));
    assert(res.primary >= OLED_HDZ_CP_AVG_MIN && res.secondary >= OLED_HDZ_CP_MIN_MIN);
    assert(res.count >= OLED_HDZ_CP_MIN_SYMBOLS);
    assert(!oled_trait_confirm(OLED_VTX_ANALOG, w, N, &ws, &res));

    fill_hdzero(w, 22, 25.0, 120000.0);
    assert(oled_trait_confirm(OLED_VTX_HDZERO, w, N, &ws, &res));

    /* Noise, CW, and a dead capture are not confirmed as either kind. */
    fill_noise(w, 31, 60.0);
    assert(!oled_trait_confirm(OLED_VTX_ANALOG, w, N, &ws, &res));
    assert(!oled_trait_confirm(OLED_VTX_HDZERO, w, N, &ws, &res));
    fill_cw(w, 32, 2.5e6, 10.0);
    assert(!oled_trait_confirm(OLED_VTX_ANALOG, w, N, &ws, &res));
    assert(!oled_trait_confirm(OLED_VTX_HDZERO, w, N, &ws, &res));
    memset(w, 0, sizeof(w));
    assert(!oled_trait_confirm(OLED_VTX_ANALOG, w, N, &ws, &res));
    assert(!oled_trait_confirm(OLED_VTX_HDZERO, w, N, &ws, &res));
    puts("oled trait tests passed");
    return 0;
}
'''


class OledTraits(unittest.TestCase):
    @unittest.skipUnless(shutil.which("cc"), "Host C compiler unavailable")
    def test_cvbs_and_ofdm_traits(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            src = root / "oled_traits_test.c"
            src.write_text(HARNESS)
            exe = root / "oled_traits_test"
            subprocess.run(
                ["cc", "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Wno-unused-function",
                 "-fsanitize=undefined", "-fno-sanitize-recover=all",
                 "-I" + str(ROOT / "main/common"), str(src), "-lm", "-o", str(exe)],
                check=True,
            )
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
