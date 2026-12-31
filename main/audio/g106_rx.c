#include "g106_rx.h"
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "dsps_fir.h"
#include "line_in_hilbert.h"
#include "audio.h"
#include "dsp.h"   /* dsp_rxaudio_forward - the speaker / listen feed */

static const char *TAG = "g106_rx";
#define G_CHUNK 256
#define G_FIR_DELAY_N (LI_HILBERT_N + 4)

static float   *s_in, *s_q, *s_coeffs, *s_delay;
static int16_t *s_idelay, *s_iq;
static uint32_t s_idelay_pos;
static fir_f32_t s_fir;
static bool s_ok, s_failed;

static bool init_once(void)
{
    if (s_ok) return true;
    if (s_failed) return false;
    const uint32_t cap = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    s_in     = heap_caps_malloc(G_CHUNK * sizeof(float), cap);
    s_q      = heap_caps_malloc(G_CHUNK * sizeof(float), cap);
    s_coeffs = heap_caps_malloc(LI_HILBERT_N * sizeof(float), cap);
    s_delay  = heap_caps_malloc(G_FIR_DELAY_N * sizeof(float), cap);
    s_idelay = heap_caps_calloc(LI_HILBERT_MID + 1, sizeof(int16_t), cap);
    s_iq     = heap_caps_malloc(G_CHUNK * 2 * sizeof(int16_t), cap);
    if (!s_in || !s_q || !s_coeffs || !s_delay || !s_idelay || !s_iq) {
        ESP_LOGE(TAG, "scratch alloc failed - G106 RX unavailable");
        s_failed = true;
        return false;
    }
    li_build_hilbert(s_coeffs);
    if (dsps_fir_init_f32(&s_fir, s_coeffs, s_delay, LI_HILBERT_N) != ESP_OK) {
        ESP_LOGE(TAG, "Hilbert FIR init failed - G106 RX unavailable");
        s_failed = true;
        return false;
    }
    s_ok = true;
    ESP_LOGW(TAG, "G106 RX: 16-bit mono USB audio, Hilbert %d taps (delay %d smp)",
             LI_HILBERT_N, LI_HILBERT_MID);
    return true;
}

bool g106_rx_feed(const uint8_t *le16, size_t frames, int16_t *peak)
{
    if (!init_once()) return false;
    while (frames) {
        const size_t n = frames < G_CHUNK ? frames : G_CHUNK;
        for (size_t i = 0; i < n; i++) {
            const int16_t v = (int16_t)((uint16_t)le16[2*i] | ((uint16_t)le16[2*i+1] << 8));
            const int16_t a = v < 0 ? (int16_t)(v == -32768 ? 32767 : -v) : v;
            if (a > *peak) *peak = a;
            s_in[i] = (float)v;
        }
        dsps_fir_f32(&s_fir, s_in, s_q, (int)n);
        for (size_t i = 0; i < n; i++) {
            /* I: the input delayed to line up with the Hilbert output. */
            const int16_t d = s_idelay[s_idelay_pos];
            s_idelay[s_idelay_pos] = (int16_t)s_in[i];
            s_idelay_pos = (s_idelay_pos + 1) % (LI_HILBERT_MID + 1);
            float q = s_q[i];
            if (q > 32767.f) q = 32767.f; else if (q < -32768.f) q = -32768.f;
            s_iq[2*i]     = d;
            s_iq[2*i + 1] = (int16_t)q;
        }
        audio_push_pairs(s_iq, n);
        /* Same feed the 24-bit path gives the speaker demodulator. */
        dsp_rxaudio_forward(s_iq, n);
        le16 += 2 * n;
        frames -= n;
    }
    return true;
}
