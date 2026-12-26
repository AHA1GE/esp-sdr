/* Stand-alone 5.8 GHz Raceband VTX monitor on an ESP32-C5 128x64 SSD1306 OLED.
 * Runs from the receiver's idle loop whenever no serial host holds the lease,
 * so the burst protocol and ESP-WebSDR keep working unchanged. */
#pragma once
#include <stdbool.h>
#include "spectrum.h"

typedef void (*oled_retune_fn)(unsigned mhz);

bool oled_display_init(void);
/* One bounded slice of work (at most one RF snapshot, its FFTs, and one
 * display refresh when a sweep completes). host_active pauses RF use and
 * shows a status banner. The display tunes itself per Raceband channel via
 * retune while active; the receiver restores the host's tuning on leave. */
void oled_display_step(bool host_active, spectrum_acquire_fn acquire, oled_retune_fn retune);
/* OLED ON|OFF. Read-only OLED?, OLEDLINE and OLEDDUMP live in
 * oled_display_passive() so they work without pausing the display. */
bool oled_display_command(const char *line);
bool oled_display_passive(const char *line);
