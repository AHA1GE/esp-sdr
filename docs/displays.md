# Stand-alone display

An optional ESP32-C5 build draws a live spectrum and waterfall on a 128×64
monochrome OLED, with no host computer. While a host talks to the receiver
over USB or UART (ESP-WebSDR, esp-sdr-bridge, scripts), the display pauses and
every protocol command behaves as in the standard firmware. The display
resumes when the host's five-second serial lease expires.

The feature is off by default and is enabled with an extra defaults file.

## ESP32-C5 with 128×64 SSD1306 OLED

128×64 monochrome OLED (SSD1306, I2C SDA GPIO2 / SCL GPIO3, address 0x3C).
There is no board button: the display follows the receiver's current
frequency (2412 MHz after boot, or the last host `FREQ`) and starts in the
split view. The view and power state can be changed with `OLEDMODE` and
`OLED ON` / `OLED OFF`.

Each display line max-holds 256-point FFTs taken from 202 µs, 80 MS/s
snapshots. FFTs are CPU-bound, so each snapshot is first scanned for block
energy. Only its three strongest 256-sample blocks, plus one rotating block
for the floor, are transformed. Short Wi-Fi and Bluetooth bursts are therefore
caught far more often than by transforming consecutive blocks. All 256 bins
map to 128 columns, two 312.5 kHz bins per column over the 80 MHz span. Levels
are relative to a tracked noise floor and ordered-dithered to one bit.

While the display is active it selects the C5's widest PHY bandwidth path
(mode 1, about 48 MHz), so the outer columns show the analog filter rolloff.
The host's `BANDWIDTH` / `ALPF` setting is restored before any host command
runs.

```
2372 ... 2412 ... 2452      frequency labels: centre and ±40 MHz
|    |    |    |            ticks every ninth column
spectrum                    18 rows, 25 dB tall
waterfall                   39 rows, 24 dB range above the tracked floor, newest line on top
```

| Mode | Action |
| --- | --- |
| 0 (`SPLIT`) | Spectrum above waterfall (default) |
| 1 (`FULL`) | Waterfall only |
| 2 (`SLOW`) | Waterfall only, 2 lines per second |

While a host holds the lease the panel shows `USB HOST`. If no panel answers
on I2C, the feature stays idle.

The display's buffers (~5 KiB) are allocated from the heap. C5 static RAM has
almost no headroom next to the RF dump reservation, so they must not become
static globals. The I2C GPIOs are removed from browser GPIO control.

```bash
idf.py -B build-c5oled -DIDF_TARGET=esp32c5 -DSDKCONFIG=build-c5oled/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.esp32c5-oled" build
idf.py -B build-c5oled -p PORT flash
```

`menuconfig` has the I2C pins, a 180° flip and the first visible column
(default 0; SH1106 modules often use 2 for their 132-column RAM, and may need
different addressing commands).

## Serial commands

| Command | Reply |
| --- | --- |
| `OLED?` | Panel presence, on/off, view mode, floor, line count, FFTs in the last line |
| `OLED ON` / `OLED OFF`, `OLEDMODE 0..2` | Blank the panel, select the view |
| `OLEDDUMP` | The frame buffer as 64 lines of `#`/`.` |
| `OLEDLINE` | Noise floor and the latest 128 column levels in 0.5 dB codes |

`CAPS` adds `OLED` when the feature is built in.
