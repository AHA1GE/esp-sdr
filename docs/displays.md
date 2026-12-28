# Stand-alone display

An optional ESP32-C5 build turns a 128×64 SSD1306 OLED into a 5.8 GHz Raceband
VTX monitor, with no host computer. While a host talks to the receiver over USB
or UART (ESP-WebSDR, esp-sdr-bridge, scripts), the display pauses and every
protocol command behaves as in the standard firmware. The display resumes when
the host's five-second serial lease expires.

The feature is off by default and is enabled with an extra defaults file.

## ESP32-C5 with 128×64 SSD1306 OLED

A 128×64 monochrome SSD1306 on I²C (address 0x3C; SDA and SCL pins from the
Kconfig options below). There is no board button: power changes through
`OLED ON` / `OLED OFF`.

While idle the display scans the Raceband R1–R8 channels defined in
`main/common/oled_probe.h`, each with the LO on the channel centre. It uses the
C5's wide receive path while doing so. The host's tuning, `BANDWIDTH` and
`ALPF` choices are saved on entry and restored before any host command runs.
The idle scan therefore does not change what the host receives.

```
5.8GHz
R1  R2  R3  R4  R5  R6  R7  R8
      spectrum, R1-R8 on the channel centres
----------------------------------------
MAYBE VTX
R1 ANA?   R5 HDZ?
R6 ANA
```

The top line names the band. R1–R8 label the channel centres in place of
frequency numbers, with a tick under each label. The graph is a max-held
panorama built from each channel's capture: one display column per group of
FFT bins, normalised to that channel's own noise floor (the guard columns at
the ends of its tile).

The lower part lists the Raceband channels whose smoothed spectrum passes one
of two spectral probes, shown as `ANA?` or `HDZ?`:

- **ANA** is the RSSI-window probe from widscan58: power around the channel
  over its floor, with the excess power centred on the channel.
- **HDZ** is a wide, flat block on the channel, adapted from fpvDROID's
  HDZero scan (`hdz_worth_trying`) and its flat-block judge. Both HDZero's wide
  and narrow modes fit its width bounds.

Known C5 board spurs (the widscan58 list in `oled_probe.h`) are masked per
column, so the strong spur beside R8 is not read as an analog VTX.

The probes, thresholds, columns and EMA are in `oled_probe.h`; the layout and
drawing are in `oled_display.c`. A candidate needs both the smoothed metrics
and the current sweep's raw metrics to agree: the EMA debounces weak signals,
while the raw check stops a strong off-centre burst from being carried by a
lagging centroid.

After a sweep, each candidate triggers a confirmation pass on that channel.
It captures short 40 MS/s IQ snapshots and checks a coding trait in
`oled_traits.h`:

- **ANA** is confirmed when the FM discriminator repeats at a CVBS horizontal
  line period (PAL or NTSC).
- **HDZ** is confirmed when the IQ has a repeated cyclic-prefix correlation at
  HDZero's OFDM symbol geometry.

A passing trait drops the `?`; a failing candidate keeps it, and is retried on
the next sweep. This is trait confirmation only — no video, FEC or packet
decoder runs — so entries under `MAYBE VTX` still prompt where to tune rather
than recover the stream.

While a host holds the lease the panel shows `USB HOST` and no RF capture is
made for the display. Read-only OLED queries (below) are passive: they neither
take the lease nor pause the display.

`menuconfig` has the I²C pins, a 180° flip and the first visible column
(default 0; SH1106 modules often use 2 for their 132-column RAM, and may need
different addressing commands).

```bash
idf.py -B build-c5oled -DIDF_TARGET=esp32c5 -DSDKCONFIG=build-c5oled/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.esp32c5-oled" build
idf.py -B build-c5oled -p PORT flash
```

The display's buffers are allocated from the heap. C5 static RAM has almost no
headroom next to the RF dump reservation, so they must not become static
globals. The I²C GPIOs are removed from browser GPIO control.

## Serial commands

| Command | Reply |
| --- | --- |
| `OLED?` | Panel presence, on/off, completed sweeps, FFTs in the last sweep, candidate list (`-` or `R1=ANA?,R5=HDZ`) |
| `OLEDLINE` | The 8 channel floors followed by the 128 panorama columns, in 1 dB codes |
| `OLEDDUMP` | The frame buffer as 64 lines of `#`/`.`, then `END <sweeps>` |
| `OLED ON` / `OLED OFF` | Enable or blank the panel; the next scan starts fresh |

`OLED?`, `OLEDLINE` and `OLEDDUMP` are passive: they answer on either serial
port without taking the lease, pausing the display or changing RF state.
`OLED ON` / `OLED OFF` are ordinary commands.

`CAPS` adds `OLED` when the feature is built in.
