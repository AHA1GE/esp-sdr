"""Raceband tile layout and possible-VTX probes for the ESP32-C5 OLED display."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class OledProbe(unittest.TestCase):
    @unittest.skipUnless(shutil.which("cc"), "Host C compiler unavailable")
    def test_tiles_probes_and_ema(self):
        source = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "oled_probe.h"

static uint8_t pano[OLED_W];
static int failures;

static void noise_all(uint32_t seed) {
    for (unsigned x = 0; x < OLED_W; x++) {
        seed = seed * 1664525u + 1013904223u;
        pano[x] = (uint8_t)(100 + (int)((seed >> 16) % 5) - 2);
    }
}

static void set_channel(unsigned ch, const float *rel) {
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) {
        float v = rel ? rel[j] : 0.0f;
        pano[ch * OLED_COLS_PER_CHANNEL + j] = (uint8_t)lrintf(100.0f + v);
    }
}

static void expect_kind(const char *what, unsigned ch, oled_vtx_kind_t want) {
    oled_metrics_t m[OLED_CHANNELS];
    oled_probe(pano, m);
    oled_vtx_kind_t got = oled_classify(&m[ch]);
    if (got != want) {
        printf("FAIL %s: R%u kind %d, want %d (analog %.1f dB, HDZ share %.2f, width %.1f, flat %.2f, "
               "median %.1f, centre %.1f)\n",
               what, ch + 1, (int)got, (int)want, m[ch].v[OLED_M_ANALOG_SNR_DB],
               m[ch].v[OLED_M_HDZ_SHARE], m[ch].v[OLED_M_HDZ_WIDTH_MHZ],
               m[ch].v[OLED_M_HDZ_FLAT], m[ch].v[OLED_M_HDZ_MEDIAN_DB],
               m[ch].v[OLED_M_HDZ_CENTER_MHZ]);
        failures++;
    }
}

int main(void) {
    /* Tiles: 16 columns per channel, symmetric about the channel centre, all
     * FFT bins inside the column, 127..129 left out, at least 6 usable bins. */
    assert(OLED_COLS_PER_CHANNEL == 16 && OLED_CHANNELS == 8);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) {
        assert(oled_channel_center_x(ch) == 16 * ch + 8);
        for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) {
            assert(fabsf(oled_column_offset_mhz(j) + oled_column_offset_mhz(15 - j)) < 1e-5f);
            unsigned first, end, used = 0;
            oled_column_bins(j, &first, &end);
            assert(end > first && end <= OLED_FFT_N);
            for (unsigned d = first; d < end; d++) {
                float off = ((float)d - OLED_FFT_N / 2.0f) * OLED_FFT_BIN_MHZ;
                float lo = oled_column_offset_mhz(j) - 0.5f * OLED_COL_MHZ;
                float hi = lo + OLED_COL_MHZ;
                assert(off >= lo - 1e-4f && off < hi - 1e-4f);
                if (!oled_bin_is_dc(d)) used++;
            }
            assert(used >= 6);
            if (j == 0) assert(first == 69 && end == 77);
            if (j == 7) assert(first == 121 && end == 128);
            if (j == 8) assert(first == 128 && end == 136);
            if (j == 15) assert(first == 180 && end == 188);
        }
    }
    assert(oled_bin_is_dc(127) && oled_bin_is_dc(128) && oled_bin_is_dc(129));
    assert(!oled_bin_is_dc(126) && !oled_bin_is_dc(130));

    /* C5 board spurs land in these columns; 5920 is the one 3 MHz from R8. */
    assert(oled_column_has_spur(7, 9));  /* 5920 */
    assert(oled_column_has_spur(3, 4));  /* 5760 */
    assert(oled_column_has_spur(5, 6));  /* 5840 */
    assert(oled_column_has_spur(1, 1));  /* 5680 */
    assert(oled_column_has_spur(1, 15)); /* 5712 */
    assert(!oled_column_has_spur(7, 8) && !oled_column_has_spur(0, 0));

    /* Noise alone, 500 frames: nothing is listed. */
    for (uint32_t seed = 1; seed <= 500; seed++) {
        noise_all(seed);
        oled_metrics_t m[OLED_CHANNELS];
        oled_probe(pano, m);
        for (unsigned ch = 0; ch < OLED_CHANNELS; ch++)
            if (oled_classify(&m[ch]) != OLED_VTX_NONE) {
                printf("FAIL noise seed %u R%u analog %.1f dB HDZ share %.2f width %.1f flat %.2f\n",
                       seed, ch + 1, m[ch].v[OLED_M_ANALOG_SNR_DB], m[ch].v[OLED_M_HDZ_SHARE],
                       m[ch].v[OLED_M_HDZ_WIDTH_MHZ], m[ch].v[OLED_M_HDZ_FLAT]);
                failures++;
            }
    }
    /* A dead capture (all-zero codes) is no signal either. */
    memset(pano, 0, sizeof(pano));
    {
        oled_metrics_t m[OLED_CHANNELS];
        oled_probe(pano, m);
        for (unsigned ch = 0; ch < OLED_CHANNELS; ch++)
            assert(oled_classify(&m[ch]) == OLED_VTX_NONE);
    }

    /* Analog FM video at R1: a hump 28 dB over the floor with a peaked top
     * (sync/black). Only R1 is listed, as ANALOG. */
    noise_all(11);
    const float analog[OLED_COLS_PER_CHANNEL] = {0, 0, 1, 3, 8, 15, 24, 30, 32, 26, 16, 8, 3, 1, 0, 0};
    set_channel(0, analog);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) expect_kind("analog R1", ch, ch == 0 ? OLED_VTX_ANALOG : OLED_VTX_NONE);

    /* Real captures from the bench C5: an analog VTX on R1 (left) and Wi-Fi
     * around 5745 MHz landing 7 MHz above R3's centre (right). The VTX has a
     * peaking, asymmetric spectrum, so it must not be called HDZERO; the
     * Wi-Fi burst is rejected by its centre, not by its strength. */
    noise_all(21);
    const float real_r1[OLED_COLS_PER_CHANNEL] = {9,   8,  6,  6, 12, 16, 33, 44,
                                                   44, 32, 34, 20,  8, -5, -1,  0};
    set_channel(0, real_r1);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++)
        expect_kind("bench analog R1", ch, ch == 0 ? OLED_VTX_ANALOG : OLED_VTX_NONE);
    noise_all(22);
    const float bench_wifi[OLED_COLS_PER_CHANNEL] = {0, 0, 0, -2, -1, -4, -1, -1,
                                                      1, 26, 49, 49, 23, 40, 3, -4};
    set_channel(2, bench_wifi);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) expect_kind("off-centre Wi-Fi R3", ch, OLED_VTX_NONE);

    /* A moderate on-channel burst (about 8 dB over the floor) sits below the
     * calibrated analog threshold; noise-only frames on the bench C5 reached
     * 6.7 dB, so it must not be listed. */
    noise_all(20);
    const float burst[OLED_COLS_PER_CHANNEL] = {0, 0, 0, 1, 2, 4, 6, 8, 10, 8, 6, 4, 2, 1, 0, 0};
    set_channel(0, burst);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) expect_kind("moderate burst", ch, OLED_VTX_NONE);

    /* HDZero wide on R5: 23.4 MHz of flat OFDM, about 20 dB over the floor.
     * Only R5 is listed, as HDZERO. */
    noise_all(12);
    const float wide[OLED_COLS_PER_CHANNEL] = {0, 0, 0, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 0, 0, 0};
    set_channel(4, wide);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) expect_kind("wide R5", ch, ch == 4 ? OLED_VTX_HDZERO : OLED_VTX_NONE);
    {
        oled_metrics_t m[OLED_CHANNELS];
        oled_probe(pano, m);
        assert(fabsf(m[4].v[OLED_M_HDZ_WIDTH_MHZ] - 23.125f) < 0.01f);
        assert(fabsf(m[4].v[OLED_M_HDZ_CENTER_MHZ]) < 0.01f);
        assert(m[4].v[OLED_M_HDZ_FLAT] == 1.0f);
        assert(m[4].v[OLED_M_HDZ_SHARE] == 1.0f);
    }

    /* HDZero at its full 27 MHz channel width: the inner guard columns are
     * inside the signal now, but the outer guard columns stay clean. */
    noise_all(19);
    float wide27[OLED_COLS_PER_CHANNEL];
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) wide27[j] = (j >= 2 && j <= 13) ? 20.0f : 0.0f;
    set_channel(0, wide27);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++)
        expect_kind("27 MHz HDZero R1", ch, ch == 0 ? OLED_VTX_HDZERO : OLED_VTX_NONE);

    /* HDZero narrow (17 MHz, about 14.7 MHz occupied) on R3. */
    noise_all(13);
    const float narrow[OLED_COLS_PER_CHANNEL] = {0, 0, 0, 0, 13, 15, 15, 15, 15, 15, 15, 13, 0, 0, 0, 0};
    set_channel(2, narrow);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) expect_kind("narrow R3", ch, ch == 2 ? OLED_VTX_HDZERO : OLED_VTX_NONE);

    /* Both kinds can be listed in one frame. */
    noise_all(14);
    set_channel(1, analog);
    set_channel(6, wide);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++)
        expect_kind("analog R2 + HDZero R7", ch, ch == 1 ? OLED_VTX_ANALOG : ch == 6 ? OLED_VTX_HDZERO : OLED_VTX_NONE);

    /* An HDZero VTX on F4 (5800 MHz) is 6 MHz below R5; it must not be
     * reported as R5, although it fills the lower guard of R5's tile. */
    noise_all(15);
    float f4[OLED_COLS_PER_CHANNEL];
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) {
        float d = oled_column_offset_mhz(j) + 6.0f;
        f4[j] = fabsf(d) <= 11.7f ? 20.0f : 0.0f;
    }
    set_channel(4, f4);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) expect_kind("F4 HDZero is not R5", ch, OLED_VTX_NONE);

    /* An analog F4 VTX is 6 MHz off R5's centre: its centroid rejects R5. */
    noise_all(16);
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) {
        float d = oled_column_offset_mhz(j) + 6.0f;
        f4[j] = fabsf(d) < 8.0f ? fmaxf(0.0f, 30.0f - 0.5f * d * d) : 0.0f;
    }
    set_channel(4, f4);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) expect_kind("F4 analog is not R5", ch, OLED_VTX_NONE);

    /* An HDZero E1 VTX at 5705 MHz, 10 MHz above R2: no R2 candidate. */
    noise_all(17);
    for (unsigned j = 0; j < OLED_COLS_PER_CHANNEL; j++) {
        float d = oled_column_offset_mhz(j) - 10.0f;
        f4[j] = fabsf(d) <= 11.7f ? 20.0f : 0.0f;
    }
    set_channel(1, f4);
    for (unsigned ch = 0; ch < OLED_CHANNELS; ch++) expect_kind("E1 HDZero is not R2", ch, OLED_VTX_NONE);

    /* A signal in one guard lowers the floor only if both guards are high;
     * the min-of-guards floor keeps the other side's noise. */
    noise_all(18);
    set_channel(4, wide);
    pano[4 * 16 + 0] = 140; /* below HDZero, in R5's low guard */
    expect_kind("one guard lifted", 4, OLED_VTX_HDZERO);

    /* Smoothing: alpha 0.4; a steady metric converges, a gone one decays. */
    assert(fabsf(oled_ema_step(20.0f, 0.0f) - 12.0f) < 1e-6f);
    assert(fabsf(oled_ema_step(0.0f, 20.0f) - 8.0f) < 1e-6f);
    oled_metrics_t ema, raw;
    memset(&ema, 0, sizeof(ema));
    for (unsigned i = 0; i < OLED_M_COUNT; i++) raw.v[i] = (float)i;
    oled_ema_update(&ema, &raw);
    assert(fabsf(ema.v[3] - 1.2f) < 1e-6f);

    if (failures) return 1;
    puts("oled probe tests passed");
    return 0;
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "oled_probe_test.c"
            src.write_text(source)
            exe = Path(tmp) / "oled_probe_test"
            subprocess.run(
                ["cc", "-std=gnu11", "-O2", "-Wall", "-Wextra", "-fsanitize=undefined",
                 "-fno-sanitize-recover=all", "-I" + str(ROOT / "main/common"), str(src), "-lm", "-o", str(exe)],
                check=True,
            )
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
