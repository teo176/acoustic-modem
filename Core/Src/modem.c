#include "modem.h"
#include <math.h>
#include <string.h>

#define FS_HZ               48000.0
#define SAMPLES_PER_SYMBOL  ((uint32_t)(48000 / MODEM_BAUD))
#define PHASE_INC(f)        ((uint32_t)((f) / FS_HZ * 4294967296.0))
#define RAMP_SAMPLES        240.0f

#define PREAMBLE_BYTES      4
#define SYNC_H              0x2D
#define SYNC_L              0xD4
#define SYNC_WORD           0x2DD4

#define FS_RX       16000
#define RX_SYMBOL   (FS_RX / MODEM_BAUD)   /* 320 örnek */
#define SUB_N       (RX_SYMBOL / 4)        /* 80 örnek = 5 ms */

typedef enum { RX_HUNT, RX_LEN, RX_DATA, RX_CRC } rx_state_t;

/* ---- Verici durumu ---- */
static int16_t  sine_lut[1024];
static uint32_t phase;
static volatile uint32_t phase_inc;
static float    amp;

static uint8_t  tx_pkt[PREAMBLE_BYTES + 2 + 1 + MODEM_MAX_PAYLOAD + 2];
static volatile uint32_t tx_bits;
static volatile uint32_t bit_idx;
static volatile uint32_t sym_cnt;
static volatile uint8_t  tx_active;
static volatile uint8_t  tone_on;

/* ---- Alici durumu ---- */
static float    g_c0, g_c1;
static float    q0_1, q0_2, q1_1, q1_2;
static uint32_t sub_n, sub_tick;
static float    e0h[4], e1h[4];
static uint32_t hist[4];
static bool     loopback = true;
static uint32_t lb_div;

static rx_state_t rx_state = RX_HUNT;
static uint8_t  lock_ph;
static uint16_t rx_shift;
static uint8_t  rx_bitcnt;
static uint8_t  rx_buf[MODEM_MAX_PAYLOAD + 1];   /* [0]=uzunluk, sonra veri */
static uint8_t  rx_n, rx_idx;
static uint16_t rx_crc;

static volatile uint8_t rx_ready;
static bool     rx_ok;
static uint8_t  rx_len;
static char     rx_msg[MODEM_MAX_PAYLOAD + 1];
static float    mg_sum, mg_min = 1.0f, rx_mavg, rx_mmin;
static uint32_t mg_n, st_sync, st_ok, st_crc;

/* ------------------------------------------------------------------ */

static uint16_t crc16_ccitt(const uint8_t *d, uint32_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*d++) << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
    }
    return crc;
}

void modem_init(void)
{
    for (int i = 0; i < 1024; i++) {
        sine_lut[i] = (int16_t)(6000.0 * sin(2.0 * M_PI * i / 1024.0));
    }
    g_c0 = 2.0f * cosf(2.0f * (float)M_PI * (float)MODEM_F_BIT0 / (float)FS_RX);
    g_c1 = 2.0f * cosf(2.0f * (float)M_PI * (float)MODEM_F_BIT1 / (float)FS_RX);
    phase_inc = 0;
}

/* ---------------------------- Verici ------------------------------- */

modem_status_t modem_send(const char *msg, uint8_t n, bool corrupt)
{
    if (msg == NULL || n == 0 || n > MODEM_MAX_PAYLOAD) return MODEM_ERR_PARAM;
    if (tx_active) return MODEM_ERR_BUSY;

    uint16_t k = 0;
    for (int i = 0; i < PREAMBLE_BYTES; i++) tx_pkt[k++] = 0xAA;
    tx_pkt[k++] = SYNC_H;
    tx_pkt[k++] = SYNC_L;

    uint16_t start = k;                       /* CRC: uzunluk + veri */
    tx_pkt[k++] = n;
    memcpy(&tx_pkt[k], msg, n);
    k += n;

    uint16_t crc = crc16_ccitt(&tx_pkt[start], (uint32_t)n + 1U);
    tx_pkt[k++] = (uint8_t)(crc >> 8);
    tx_pkt[k++] = (uint8_t)(crc & 0xFF);

    if (corrupt) tx_pkt[start + 1] ^= 0x01;   /* ilk veri baytinda 1 bit boz */

    tx_bits   = (uint32_t)k * 8U;
    bit_idx   = 0;
    sym_cnt   = 0;
    tx_active = 1;                            /* en son: kesme artik okuyabilir */
    return MODEM_OK;
}

bool modem_tx_busy(void)    { return tx_active != 0; }
uint32_t modem_tx_bits(void) { return tx_bits; }

void modem_tone_on(double f_hz)
{
    phase_inc = PHASE_INC(f_hz);
    tone_on = 1;
}

void modem_tone_off(void) { tone_on = 0; }

/* ----------------------------- Alici ------------------------------- */

static void rx_bit(uint8_t b)
{
    rx_shift = (uint16_t)((rx_shift << 1) | b);
    if (++rx_bitcnt < 8) return;
    rx_bitcnt = 0;
    uint8_t by = (uint8_t)rx_shift;

    switch (rx_state) {
    case RX_LEN:
        if (by == 0 || by > MODEM_MAX_PAYLOAD) { rx_state = RX_HUNT; break; }
        rx_buf[0] = by; rx_n = by; rx_idx = 0; rx_state = RX_DATA;
        break;
    case RX_DATA:
        rx_buf[1 + rx_idx++] = by;
        if (rx_idx >= rx_n) { rx_idx = 0; rx_crc = 0; rx_state = RX_CRC; }
        break;
    case RX_CRC:
        rx_crc = (uint16_t)((rx_crc << 8) | by);
        if (++rx_idx >= 2) {
            rx_ok = (crc16_ccitt(rx_buf, (uint32_t)rx_n + 1U) == rx_crc);
            if (rx_ok) st_ok++; else st_crc++;
            rx_mavg = mg_n ? (mg_sum / (float)mg_n) : 0.0f;
            rx_mmin = mg_min;
            memcpy(rx_msg, &rx_buf[1], rx_n);
            rx_msg[rx_n] = 0;
            rx_len = rx_n;
            rx_ready = 1;
            rx_state = RX_HUNT;
            hist[0] = hist[1] = hist[2] = hist[3] = 0;
        }
        break;
    default:
        break;
    }
}

static void rx_process(int16_t xi)
{
    float x = (float)xi * (1.0f / 32768.0f);

    float t0 = x + g_c0 * q0_1 - q0_2;  q0_2 = q0_1;  q0_1 = t0;
    float t1 = x + g_c1 * q1_1 - q1_2;  q1_2 = q1_1;  q1_1 = t1;

    if (++sub_n < SUB_N) return;
    sub_n = 0;

    uint32_t ph = sub_tick & 3U;
    e0h[ph] = q0_1 * q0_1 + q0_2 * q0_2 - g_c0 * q0_1 * q0_2;
    e1h[ph] = q1_1 * q1_1 + q1_2 * q1_2 - g_c1 * q1_1 * q1_2;
    q0_1 = q0_2 = q1_1 = q1_2 = 0.0f;
    sub_tick++;

    float s0 = e0h[0] + e0h[1] + e0h[2] + e0h[3];
    float s1 = e1h[0] + e1h[1] + e1h[2] + e1h[3];
    uint8_t d = (s1 > s0) ? 1U : 0U;

    hist[ph] = (hist[ph] << 1) | d;

    if (rx_state == RX_HUNT) {
        if ((hist[ph] & 0xFFFFU) == SYNC_WORD) {
            lock_ph = (uint8_t)ph;
            rx_state = RX_LEN;
            rx_bitcnt = 0;
            rx_shift = 0;
            st_sync++;
            mg_sum = 0.0f; mg_n = 0; mg_min = 1.0f;
        }
    } else if (ph == lock_ph) {
        float tot = s0 + s1;
        float m = (tot > 1e-9f) ? fabsf(s1 - s0) / tot : 0.0f;
        mg_sum += m; mg_n++;
        if (m < mg_min) mg_min = m;
        rx_bit(d);
    }
}
/* Mikrofon buraya besler; loopback açıkken yok sayılır */
void modem_rx_sample(int16_t s)
{
    if (!loopback) rx_process(s);
}

void modem_set_loopback(bool on) { loopback = on; }

bool modem_rx_poll(modem_rx_t *out)
{
    if (!rx_ready) return false;
    out->crc_ok = rx_ok;
    out->len = rx_len;
    out->margin_avg = rx_mavg;
    out->margin_min = rx_mmin;
    memcpy(out->msg, rx_msg, (size_t)rx_len + 1U);
    rx_ready = 0;
    return true;
}

void modem_get_stats(uint32_t *sync, uint32_t *ok, uint32_t *crc)
{
    *sync = st_sync; *ok = st_ok; *crc = st_crc;
}

void modem_clear_stats(void)
{
    st_sync = st_ok = st_crc = 0;
}

/* --------------------------- Ses uretimi --------------------------- */

void modem_render(int16_t *dst, uint32_t frames)
{
    for (uint32_t i = 0; i < frames; i++) {
        if (tx_active) {
            if (sym_cnt == 0) {               /* yeni sembol: tonu sec */
                uint8_t bit = (tx_pkt[bit_idx >> 3] >> (7 - (bit_idx & 7))) & 1U;
                phase_inc = bit ? PHASE_INC(MODEM_F_BIT1) : PHASE_INC(MODEM_F_BIT0);
            }
            if (++sym_cnt >= SAMPLES_PER_SYMBOL) {
                sym_cnt = 0;
                if (++bit_idx >= tx_bits) tx_active = 0;
            }
        }

        float target = (tx_active || tone_on) ? 1.0f : 0.0f;
        if (amp < target)      { amp += 1.0f / RAMP_SAMPLES; if (amp > target) amp = target; }
        else if (amp > target) { amp -= 1.0f / RAMP_SAMPLES; if (amp < target) amp = target; }

        int16_t s = (int16_t)((float)sine_lut[phase >> 22] * amp);
        if (loopback && ++lb_div >= 3U) { lb_div = 0; rx_process(s); }
        phase += phase_inc;
        dst[2 * i]     = s;
        dst[2 * i + 1] = s;
    }
}
