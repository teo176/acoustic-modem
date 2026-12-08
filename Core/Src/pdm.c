#include "pdm.h"
#include <math.h>

#define PDM_BUF_HW   512U      /* 512 yarim kelime = 8192 bit */
#define DECIM        64U

static uint16_t pdm_buf[PDM_BUF_HW];
static pdm_sink_t s_sink;

/* CIC durumu (uint32: tasma bilerek sarar, sonuc yine dogru) */
static uint32_t i1, i2, i3;
static uint32_t c1, c2, c3;
static uint32_t bit_cnt;

/* DC engelleyici */
static float hp_x, hp_y;

/* Istatistik */
static uint32_t ones_acc, bits_acc, n_acc;
static float    sq_acc;
static int16_t  peak_acc;

static void process(const uint16_t *p, uint32_t n)
{
    for (uint32_t k = 0; k < n; k++) {
        uint16_t w = p[k];
        ones_acc += (uint32_t)__builtin_popcount(w);
        bits_acc += 16U;

        for (int b = 15; b >= 0; b--) {          /* ilk gelen bit = MSB */
            uint32_t x = ((w >> b) & 1U) ? 1U : (uint32_t)-1;

            i1 += x;  i2 += i1;  i3 += i2;       /* integratorler */

            if (++bit_cnt < DECIM) continue;
            bit_cnt = 0;

            uint32_t d1 = i3 - c1;  c1 = i3;     /* combler */
            uint32_t d2 = d1 - c2;  c2 = d1;
            uint32_t d3 = d2 - c3;  c3 = d2;

            float f = (float)((int32_t)d3 >> 3); /* 64^3 kazanc = 2^18 -> 15 bit */
            float o = f - hp_x + 0.995f * hp_y;
            hp_x = f;
            hp_y = o;

            if (o >  32767.0f) o =  32767.0f;
            if (o < -32768.0f) o = -32768.0f;
            int16_t s = (int16_t)o;

            sq_acc += o * o;
            n_acc++;
            int16_t a = (s < 0) ? (int16_t)-s : s;
            if (a > peak_acc) peak_acc = a;

            if (s_sink) s_sink(s);
        }
    }
}

void pdm_start(I2S_HandleTypeDef *hi2s, pdm_sink_t sink)
{
    s_sink = sink;
    HAL_I2S_Receive_DMA(hi2s, pdm_buf, PDM_BUF_HW);
}

void pdm_half_cplt(void) { process(&pdm_buf[0], PDM_BUF_HW / 2U); }
void pdm_cplt(void)      { process(&pdm_buf[PDM_BUF_HW / 2U], PDM_BUF_HW / 2U); }

void pdm_stats(float *ones_pct, float *rms, int16_t *peak)
{
    __disable_irq();
    uint32_t o = ones_acc, bt = bits_acc, n = n_acc;
    float sq = sq_acc;
    int16_t pk = peak_acc;
    ones_acc = bits_acc = n_acc = 0;
    sq_acc = 0.0f;
    peak_acc = 0;
    __enable_irq();

    *ones_pct = bt ? 100.0f * (float)o / (float)bt : 0.0f;
    *rms      = n  ? sqrtf(sq / (float)n) : 0.0f;
    *peak     = pk;
}
