#ifndef CODEC_H
#define CODEC_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

void    codec_init(I2C_HandleTypeDef *hi2c);   /* reset birak + ayarlar */
void    codec_power_on(void);                  /* I2S akisi basladiktan sonra */
uint8_t codec_read_id(void);                   /* init'ten SONRA oku: ~0xE3 */

#endif
