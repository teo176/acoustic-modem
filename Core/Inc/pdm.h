#ifndef PDM_H
#define PDM_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

typedef void (*pdm_sink_t)(int16_t sample);

void pdm_start(I2S_HandleTypeDef *hi2s, pdm_sink_t sink);
void pdm_half_cplt(void);    /* HAL_I2S_RxHalfCpltCallback'ten */
void pdm_cplt(void);         /* HAL_I2S_RxCpltCallback'ten */

/* Son sorgudan beri istatistik, okuyunca sifirlanir */
void pdm_stats(float *ones_pct, float *rms, int16_t *peak);

#endif
