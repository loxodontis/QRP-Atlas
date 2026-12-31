#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
/* G106 via the DE-19: its C-Media sound card gives 16-bit MONO receive audio
 * at 48 kHz. Same treatment as line_in.c: I = audio delayed by the Hilbert
 * group delay, Q = Hilbert output, pushed as pairs; DSP runs as a real
 * source (dsp_set_usb_real_source). audio_task only. */
bool g106_rx_feed(const uint8_t *le16, size_t frames, int16_t *peak);
