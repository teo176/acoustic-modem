#ifndef MODEM_H
#define MODEM_H

#include <stdint.h>
#include <stdbool.h>

/* ---- Ayarlar ---- */
#define MODEM_BAUD          100
#define MODEM_F_BIT0        1200.0
#define MODEM_F_BIT1        2000.0
#define MODEM_MAX_PAYLOAD   48

typedef enum {
    MODEM_OK = 0,
    MODEM_ERR_BUSY,
    MODEM_ERR_PARAM
} modem_status_t;

typedef struct {
    bool    crc_ok;
    uint8_t len;
    uint8_t fixed;
    float   margin_avg;
    float   margin_min;
    char    msg[MODEM_MAX_PAYLOAD + 1];
} modem_rx_t;

void           modem_init(void);

/* DMA callback'inden cagrilir: stereo, interleaved 'frames' cerceve uretir */
void           modem_render(int16_t *dst, uint32_t frames);

/* Verici */
modem_status_t modem_send(const char *msg, uint8_t n, bool corrupt);
bool           modem_tx_busy(void);
uint32_t       modem_tx_bits(void);

/* Surekli ton (test icin) */
void           modem_tone_on(double f_hz);
void           modem_tone_off(void);

/* Alici */
void           modem_rx_sample(int16_t s);
void           modem_set_loopback(bool on);   /* true: kendi ciktisini dinler */
bool           modem_rx_poll(modem_rx_t *out); /* mesaj varsa true doner */

void modem_get_stats(uint32_t *sync, uint32_t *ok, uint32_t *crc);
void modem_clear_stats(void);

#endif
