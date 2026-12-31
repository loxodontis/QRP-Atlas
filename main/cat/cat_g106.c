#include "cat_g106.h"
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "cat_g106";

/* g106-open drops a CAT PTT after CAT_PTT_MS = 60000 without a frame
 * (src/cat.c; stock does the same). A WSPR transmission is 110.6 s, and the
 * QDX path pauses its poll while keyed, so this sends a PTT read every 10 s
 * for as long as the radio is keyed. */
#define G106_KEEPALIVE_US  (10 * 1000000LL)

static volatile cdc_acm_dev_hdl_t s_dev;
static cat_g106_inject_t s_inject;
static esp_timer_handle_t s_keepalive;
static volatile bool s_keyed;

/* Locally answered state. The G106 has no IQ mode or VOX setting over CAT;
 * the QDX path asks for both and must get consistent answers. Q9 starts at
 * 1 so the QDX path does not "align" the dial 12 kHz (cat.c skips that when
 * the radio reports it was already in IQ mode); radio_vfo_offset_hz() is 0
 * for a G106 in any case. */
static char s_q9 = '1';
static char s_q3 = '0';

/* ---- CI-V framing (g106-open src/cat.c: FE FE to from cmd data FD,
 *      frequencies 5 BCD bytes, least significant first) ---- */

void cat_g106_put_freq(uint8_t *b, uint32_t hz)
{
    for (int i = 0; i < 5; i++) {
        uint8_t lo = hz % 10; hz /= 10;
        uint8_t hi = hz % 10; hz /= 10;
        b[i] = (uint8_t)((hi << 4) | lo);
    }
}

uint32_t cat_g106_get_freq(const uint8_t *b)
{
    uint32_t hz = 0;
    for (int i = 4; i >= 0; i--)
        hz = hz * 100 + (uint32_t)((b[i] >> 4) * 10 + (b[i] & 0x0F));
    return hz;
}

size_t cat_g106_frame(uint8_t *o, uint8_t cmd, const uint8_t *d, size_t n)
{
    size_t k = 0;
    o[k++] = 0xFE; o[k++] = 0xFE;
    o[k++] = G106_CIV_ADDR; o[k++] = G106_CIV_CTRL;
    o[k++] = cmd;
    for (size_t i = 0; i < n; i++) o[k++] = d[i];
    o[k++] = 0xFD;
    return k;
}

static esp_err_t send_civ(uint8_t cmd, const uint8_t *d, size_t n, uint32_t to_ms)
{
    cdc_acm_dev_hdl_t dev = s_dev;
    if (!dev) return ESP_ERR_INVALID_STATE;
    uint8_t f[24];
    size_t k = cat_g106_frame(f, cmd, d, n);
    return cdc_acm_host_data_tx_blocking(dev, f, k, to_ms);
}

static void inject(const char *s)
{
    if (s_inject) s_inject(s, strlen(s));
}

static void keepalive_cb(void *arg)
{
    (void)arg;
    if (!s_keyed) return;
    static const uint8_t ptt_read[] = { 0x00 };
    (void)send_civ(0x1C, ptt_read, 1, 100);
}

void cat_g106_begin(cdc_acm_dev_hdl_t dev, cat_g106_inject_t inj)
{
    s_inject = inj;
    s_dev = dev;
    s_keyed = false;
    s_q9 = '1';
    s_q3 = '0';
    if (!s_keepalive) {
        const esp_timer_create_args_t a = { .callback = keepalive_cb, .name = "g106_ka" };
        if (esp_timer_create(&a, &s_keepalive) == ESP_OK)
            esp_timer_start_periodic(s_keepalive, G106_KEEPALIVE_US);
    }
    /* USB data mode: 06 01 (USB), then 1A 06 01 00 (data on -> U-D). */
    static const uint8_t usb[] = { 0x01 };
    static const uint8_t data_on[] = { 0x06, 0x01, 0x00 };
    (void)send_civ(0x06, usb, 1, 200);
    (void)send_civ(0x1A, data_on, 3, 200);
    ESP_LOGI(TAG, "G106 link up: CI-V 0x%02X at %d baud, mode U-D requested",
             G106_CIV_ADDR, G106_BAUD);
}

void cat_g106_end(void)
{
    s_keyed = false;
    s_dev = NULL;
    s_inject = NULL;
}

bool cat_g106_active(void) { return s_dev != NULL; }

static bool eq(const char *a, size_t n, const char *lit)
{
    return n == strlen(lit) && memcmp(a, lit, n) == 0;
}

esp_err_t cat_g106_write(const char *kw, size_t n, uint32_t to_ms)
{
    if (!s_dev) return ESP_ERR_INVALID_STATE;

    if (eq(kw, n, "TX;")) {
        static const uint8_t on[] = { 0x00, 0x01 };
        esp_err_t e = send_civ(0x1C, on, 2, to_ms);
        if (e == ESP_OK) s_keyed = true;
        return e;
    }
    if (eq(kw, n, "RX;") || eq(kw, n, "TA0;RX;")) {
        static const uint8_t off[] = { 0x00, 0x00 };
        esp_err_t e = send_civ(0x1C, off, 2, to_ms);
        s_keyed = false;
        return e;
    }
    if (eq(kw, n, "FA;"))
        return send_civ(0x03, NULL, 0, to_ms);
    if (n == 14 && kw[0] == 'F' && kw[1] == 'A' && kw[13] == ';') {
        uint32_t hz = 0;
        for (int i = 2; i < 13; i++) {
            if (kw[i] < '0' || kw[i] > '9') return ESP_ERR_INVALID_ARG;
            hz = hz * 10 + (uint32_t)(kw[i] - '0');
        }
        uint8_t b[5];
        cat_g106_put_freq(b, hz);
        return send_civ(0x05, b, 5, to_ms);
    }
    /* Answered here: the G106 is held in U-D for the whole link. */
    if (eq(kw, n, "MD;"))  { inject("MD2;"); return ESP_OK; }
    if (eq(kw, n, "FW;"))  { inject("FW2700;"); return ESP_OK; }
    /* VN; is answered only when the G106 itself answers its ID read (19 00 ->
     * 19 00 70), so a DE-19 with the radio off never looks like a radio. */
    if (eq(kw, n, "VN;"))  { static const uint8_t id[] = { 0x00 }; return send_civ(0x19, id, 1, to_ms); }
    if (eq(kw, n, "ID;"))  { inject("ID106;"); return ESP_OK; }
    if (eq(kw, n, "Q9;"))  { char r[5] = { 'Q', '9', s_q9, ';', 0 }; inject(r); return ESP_OK; }
    if (eq(kw, n, "Q9 0;") || eq(kw, n, "Q90;")) { s_q9 = '0'; return ESP_OK; }
    if (eq(kw, n, "Q9 1;") || eq(kw, n, "Q91;")) { s_q9 = '1'; return ESP_OK; }
    if (eq(kw, n, "Q3;"))  { char r[5] = { 'Q', '3', s_q3, ';', 0 }; inject(r); return ESP_OK; }
    if (eq(kw, n, "Q3 0;") || eq(kw, n, "Q30;")) { s_q3 = '0'; return ESP_OK; }
    if (eq(kw, n, "FR0;") || eq(kw, n, "FT0;") || eq(kw, n, "IF;")) return ESP_OK;

    ESP_LOGW(TAG, "no CI-V mapping for '%.*s' - not sent", (int)(n > 24 ? 24 : n), kw);
    return ESP_OK;
}

/* ---- CI-V receive ---- */

static enum { S_IDLE, S_PRE, S_TO, S_FROM, S_CMD, S_DATA } s_st;
static uint8_t s_to, s_from, s_cmd, s_d[16];
static size_t  s_n;

static void frame_done(void)
{
    /* Our own frame echoed on the CI-V line, or one addressed elsewhere. */
    if (s_from != G106_CIV_ADDR || s_to != G106_CIV_CTRL) return;
    if ((s_cmd == 0x03 || s_cmd == 0x00) && s_n == 5) {
        char r[20];
        snprintf(r, sizeof r, "FA%011lu;", (unsigned long)cat_g106_get_freq(s_d));
        inject(r);
    } else if (s_cmd == 0x19 && s_n == 2 && s_d[0] == 0x00 && s_d[1] == G106_CIV_ADDR) {
        inject("VN1_06;");   /* two version fields: cat.c takes its QDX path */
    } else if (s_cmd == 0xFA) {
        ESP_LOGW(TAG, "G106 answered NG (FA) to the last command");
    }
}

void cat_g106_rx(const uint8_t *p, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        uint8_t c = p[i];
        if (c == 0xFE) { s_st = (s_st == S_PRE || s_st == S_TO) ? S_TO : S_PRE; continue; }
        if (c == 0xFD) { if (s_st == S_DATA) frame_done(); s_st = S_IDLE; continue; }
        switch (s_st) {
        case S_TO:   s_to = c; s_st = S_FROM; break;
        case S_FROM: s_from = c; s_st = S_CMD; break;
        case S_CMD:  s_cmd = c; s_n = 0; s_st = S_DATA; break;
        case S_DATA: if (s_n < sizeof s_d) s_d[s_n++] = c; break;
        default:     s_st = S_IDLE; break;
        }
    }
}
