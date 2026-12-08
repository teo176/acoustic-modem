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

typedef enum { RX_HUNT, RX_WAIT, RX_BLK } rx_state_t;
#define CODED_MAX  104      /* en büyük kodlanmış veri: 13 blok x 8 bayt */

/* ---- Verici durumu ---- */
static int16_t  sine_lut[1024];
static uint32_t phase;
static volatile uint32_t phase_inc;
static float    amp;

static uint8_t  tx_pkt[PREAMBLE_BYTES + 2 + CODED_MAX];
static volatile uint32_t tx_bits;
static volatile uint32_t bit_idx;
static volatile uint32_t sym_cnt;
static volatile uint8_t  tx_active;
static volatile uint8_t  tone_on;

/* ---- Alici durumu ---- */
static float    g_c0, g_c1;
#define NPH      8
#define RX_N     RX_SYMBOL            /* pencere = 1 sembol (100 baud: 160 örnek) */
#define RX_STEP  (RX_N / NPH)         /* 20 örnek = 1,25 ms */

static float    gq[NPH][4];           /* [faz]{q0_1, q0_2, q1_1, q1_2} */
static float    ema[NPH];             /* faz başına marj ortalaması */
static uint32_t hist[NPH];
static uint32_t rx_cnt, rx_tick;
static uint8_t  wait_left, best_ph, skip_next;
static float    best_m;


static bool     loopback = true;
static uint32_t lb_div;

static rx_state_t rx_state = RX_HUNT;
static uint8_t  lock_ph;
static uint16_t rx_shift;
static uint8_t  rx_bitcnt;
static uint8_t  rx_coded[CODED_MAX];
static uint8_t  rx_cn, rx_total, rx_fixed;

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

/* ---- Hamming(8,4) + interleaving ---- */
static uint8_t ham_enc(uint8_t n)
{
    uint8_t d1 = n & 1U, d2 = (n >> 1) & 1U, d3 = (n >> 2) & 1U, d4 = (n >> 3) & 1U;
    uint8_t p1 = d1 ^ d2 ^ d4, p2 = d1 ^ d3 ^ d4, p3 = d2 ^ d3 ^ d4;
    uint8_t c = (uint8_t)(p1 | (p2 << 1) | (d1 << 2) | (p3 << 3) |
                          (d2 << 4) | (d3 << 5) | (d4 << 6));
    if (__builtin_parity(c)) c |= 0x80U;          /* toplam parite biti */
    return c;
}

static uint8_t ham_dec(uint8_t c, uint8_t *fixed)
{
    uint8_t b[8];
    for (int i = 0; i < 8; i++) b[i] = (c >> i) & 1U;
    uint8_t syn = (uint8_t)((b[0] ^ b[2] ^ b[4] ^ b[6]) |
                            ((b[1] ^ b[2] ^ b[5] ^ b[6]) << 1) |
                            ((b[3] ^ b[4] ^ b[5] ^ b[6]) << 2));
    if (__builtin_parity(c)) {                    /* tek sayıda hata: düzeltilebilir */
        if (syn) c ^= (uint8_t)(1U << (syn - 1U));
        (*fixed)++;
    }                                             /* parite tamam + syn != 0: çift hata, CRC yakalar */
    return (uint8_t)(((c >> 2) & 1U) | (((c >> 4) & 1U) << 1) |
                     (((c >> 5) & 1U) << 2) | (((c >> 6) & 1U) << 3));
}

static void interleave8(const uint8_t *in, uint8_t *out)
{
    for (int i = 0; i < 8; i++) {
        out[i] = 0;
        for (int j = 0; j < 8; j++) out[i] |= (uint8_t)(((in[j] >> i) & 1U) << (7 - j));
    }
}

/* 8 kodlanmış bayt -> 4 ham bayt */
static void dec_block(const uint8_t *coded, uint8_t *raw, uint8_t *fixed)
{
    uint8_t cw[8];
    for (int j = 0; j < 8; j++) {
        cw[j] = 0;
        for (int i = 0; i < 8; i++) cw[j] |= (uint8_t)(((coded[i] >> (7 - j)) & 1U) << i);
    }
    for (int k = 0; k < 4; k++) {
        uint8_t hi = ham_dec(cw[2 * k], fixed);
        uint8_t lo = ham_dec(cw[2 * k + 1], fixed);
        raw[k] = (uint8_t)((hi << 4) | lo);
    }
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

    uint8_t raw[52] = {0};
    raw[0] = n;
    memcpy(&raw[1], msg, n);
    uint16_t crc = crc16_ccitt(raw, (uint32_t)n + 1U);
    raw[n + 1] = (uint8_t)(crc >> 8);
    raw[n + 2] = (uint8_t)(crc & 0xFF);

    uint16_t k = 0;
    for (int i = 0; i < PREAMBLE_BYTES; i++) tx_pkt[k++] = 0xAA;
    tx_pkt[k++] = SYNC_H;
    tx_pkt[k++] = SYNC_L;

    uint8_t blocks = (uint8_t)((n + 3U + 3U) / 4U);
    for (uint8_t b = 0; b < blocks; b++) {
        uint8_t cw[8];
        for (int j = 0; j < 4; j++) {
            uint8_t by = raw[4U * b + (uint8_t)j];
            cw[2 * j]     = ham_enc(by >> 4);
            cw[2 * j + 1] = ham_enc(by & 0x0FU);
        }
        interleave8(cw, &tx_pkt[k]);
        k += 8;
    }

    if (corrupt) {                               /* 6 bitlik ardışık hata (burst) */
        for (int i = 20; i < 26; i++)
            tx_pkt[PREAMBLE_BYTES + 2 + (i >> 3)] ^= (uint8_t)(0x80U >> (i & 7));
    }

    tx_bits   = (uint32_t)k * 8U;
    bit_idx   = 0;
    sym_cnt   = 0;
    tx_active = 1;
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

static void hist_clear(void)
{
    for (int i = 0; i < NPH; i++) hist[i] = 0;
}

static void rx_bit(uint8_t b)
{
    rx_shift = (uint16_t)((rx_shift << 1) | b);
    if (++rx_bitcnt < 8) return;
    rx_bitcnt = 0;
    rx_coded[rx_cn++] = (uint8_t)rx_shift;

    if (rx_cn == 8 && rx_total == 0) {            /* ilk blok: uzunluğu öğren */
        uint8_t raw[4], fx = 0;
        dec_block(rx_coded, raw, &fx);
        uint8_t len = raw[0];
        if (len == 0 || len > MODEM_MAX_PAYLOAD) {
            rx_state = RX_HUNT;
            hist_clear();
            return;
        }
        rx_total = (uint8_t)(((len + 3U + 3U) / 4U) * 8U);
    }

    if (rx_total && rx_cn >= rx_total) {          /* tüm bloklar geldi */
        uint8_t raw[52], fixed = 0;
        for (uint8_t k = 0; k < rx_total / 8U; k++)
            dec_block(&rx_coded[8U * k], &raw[4U * k], &fixed);

        uint8_t n = raw[0];
        uint16_t crc = (uint16_t)((raw[n + 1] << 8) | raw[n + 2]);
        rx_ok = (crc16_ccitt(raw, (uint32_t)n + 1U) == crc);
        if (rx_ok) st_ok++; else st_crc++;
        rx_mavg = mg_n ? (mg_sum / (float)mg_n) : 0.0f;
        rx_mmin = mg_min;

        memcpy(rx_msg, &raw[1], n);
        rx_msg[n] = 0;
        rx_len = n;
        rx_fixed = fixed;
        rx_ready = 1;
        rx_state = RX_HUNT;
        hist_clear();
    }
}

static void rx_process(int16_t xi)
{
    float x = (float)xi * (1.0f / 32768.0f);

    for (int k = 0; k < NPH; k++) {               /* 8 dedektör her örnekte ilerler */
        float *q = gq[k];
        float t0 = x + g_c0 * q[0] - q[1];  q[1] = q[0];  q[0] = t0;
        float t1 = x + g_c1 * q[2] - q[3];  q[3] = q[2];  q[2] = t1;
    }

    if (++rx_cnt < RX_STEP) return;
    rx_cnt = 0;

    uint32_t ph = rx_tick++ & (NPH - 1U);         /* penceresi biten dedektör */
    float *q = gq[ph];
    float s0 = q[0] * q[0] + q[1] * q[1] - g_c0 * q[0] * q[1];
    float s1 = q[2] * q[2] + q[3] * q[3] - g_c1 * q[2] * q[3];
    q[0] = q[1] = q[2] = q[3] = 0.0f;             /* yeni pencere başlar */

    float tot = s0 + s1;
    float m = (tot > 1e-9f) ? fabsf(s1 - s0) / tot : 0.0f;
    uint8_t d = (s1 > s0) ? 1U : 0U;

    ema[ph] += 0.25f * (m - ema[ph]);
    hist[ph] = (hist[ph] << 1) | d;
    bool sync = ((hist[ph] & 0xFFFFU) == SYNC_WORD);

    switch (rx_state) {
    case RX_HUNT:
        if (sync) {
            best_ph = (uint8_t)ph;
            best_m = ema[ph];
            wait_left = NPH - 1U;
            rx_state = RX_WAIT;
        }
        break;

    case RX_WAIT:                                  /* sync'i gören fazlar arasında en iyisi */
        if (sync && ema[ph] > best_m) { best_ph = (uint8_t)ph; best_m = ema[ph]; }
        if (--wait_left == 0U) {
            lock_ph = best_ph;
            rx_state = RX_BLK;
            rx_bitcnt = 0; rx_shift = 0; rx_cn = 0; rx_total = 0; skip_next = 0;
            st_sync++;
            mg_sum = 0.0f; mg_n = 0; mg_min = 1.0f;
        }
        break;

    case RX_BLK:
        if (ph == lock_ph) {
            if (skip_next) { skip_next = 0; break; }
            mg_sum += m; mg_n++;
            if (m < mg_min) mg_min = m;
            rx_bit(d);

            if (rx_state == RX_BLK) {              /* komşu fazları izle */
                uint8_t pl = (uint8_t)((lock_ph + NPH - 1U) & (NPH - 1U));
                uint8_t pn = (uint8_t)((lock_ph + 1U) & (NPH - 1U));
                if (ema[pn] > ema[lock_ph] + 0.03f && ema[pn] >= ema[pl]) {
                    lock_ph = pn; skip_next = 1;   /* ileri kayma: aynı sembolün kopyasını atla */
                } else if (ema[pl] > ema[lock_ph] + 0.03f) {
                    lock_ph = pl;
                }
            }
        }
        break;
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
    out->fixed = rx_fixed;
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
