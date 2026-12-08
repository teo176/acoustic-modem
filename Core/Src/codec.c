#include "codec.h"

#define CODEC_ADDR  (0x4A << 1)

static I2C_HandleTypeDef *s_hi2c;

static void wr(uint8_t reg, uint8_t val)
{
    HAL_I2C_Mem_Write(s_hi2c, CODEC_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 50);
}

static uint8_t rd(uint8_t reg)
{
    uint8_t v = 0;
    HAL_I2C_Mem_Read(s_hi2c, CODEC_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 50);
    return v;
}

void codec_init(I2C_HandleTypeDef *hi2c)
{
    s_hi2c = hi2c;

    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_SET);   /* reset'i birak */
    HAL_Delay(10);

    wr(0x02, 0x01);   /* power down */
    wr(0x04, 0xAF);   /* sadece kulaklik cikisi */
    wr(0x05, 0x81);   /* saat otomatik algilama */
    wr(0x06, 0x04);   /* I2S, Philips */

    /* Datasheet acilis dizisi */
    wr(0x00, 0x99);
    wr(0x47, 0x80);
    wr(0x32, rd(0x32) | 0x80);
    wr(0x32, rd(0x32) & (uint8_t)~0x80);
    wr(0x00, 0x00);
}

void codec_power_on(void) { wr(0x02, 0x9E); }

uint8_t codec_read_id(void) { return rd(0x01); }
