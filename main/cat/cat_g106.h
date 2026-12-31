#pragma once
/* cat_g106 - the Xiegu G106 (g106-open or stock) behind a Xiegu DE-19.
 *
 * The DE-19 is a USB hub with a CH340 serial port (1A86:7523) wired to the
 * G106's COM jack and a C-Media sound card (0D8C:0012) wired to its ACC jack.
 * The G106 speaks Icom CI-V at 19200 8N1, address 0x70 (g106-open src/cat.c).
 *
 * The QDX path in cat.c already does what a G106 beacon needs: key with
 * "TX;", play tones over USB audio, unkey with "RX;". This file sits under
 * that path: every Kenwood command cat.c writes is turned into a CI-V frame
 * or answered locally, and every CI-V reply is turned back into the Kenwood
 * text cat.c's parser already understands. Nothing above it knows. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "usb/cdc_acm_host.h"

#define G106_CIV_ADDR   0x70
#define G106_CIV_CTRL   0xE0
#define G106_BAUD       19200

/* Called with synthesised Kenwood text ("FA00014095600;") to hand to the
 * CAT parser as if the radio had sent it. */
typedef void (*cat_g106_inject_t)(const char *kenwood, size_t len);

void cat_g106_begin(cdc_acm_dev_hdl_t dev, cat_g106_inject_t inject);
void cat_g106_end(void);
bool cat_g106_active(void);

/* Kenwood text in, CI-V out (or a local answer). Same contract as
 * cdc_acm_host_data_tx_blocking(). */
esp_err_t cat_g106_write(const char *kw, size_t len, uint32_t timeout_ms);

/* Raw bytes from the CH340, CI-V in, Kenwood out through inject. */
void cat_g106_rx(const uint8_t *data, size_t len);

/* Pure helpers, exposed for the host test. */
size_t   cat_g106_frame(uint8_t *out, uint8_t cmd, const uint8_t *d, size_t n);
void     cat_g106_put_freq(uint8_t *bcd5, uint32_t hz);
uint32_t cat_g106_get_freq(const uint8_t *bcd5);
