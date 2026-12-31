#include "ws2812.h"

#define WS2812_LowLevel    0xC0U    /* 0 bit pattern */
#define WS2812_HighLevel   0xF0U    /* 1 bit pattern */

void WS2812_Ctrl(uint8_t r, uint8_t g, uint8_t b)
{
    static uint8_t reset_buf[100];
    uint8_t txbuf[24];

    for (int i = 0; i < 8; i++)
    {
        txbuf[7 - i]  = (uint8_t)((((g >> i) & 0x01U) ? WS2812_HighLevel : WS2812_LowLevel) >> 1);
        txbuf[15 - i] = (uint8_t)((((r >> i) & 0x01U) ? WS2812_HighLevel : WS2812_LowLevel) >> 1);
        txbuf[23 - i] = (uint8_t)((((b >> i) & 0x01U) ? WS2812_HighLevel : WS2812_LowLevel) >> 1);
    }

    if (WS2812_SPI_UNIT.State != HAL_SPI_STATE_READY)
    {
        return;
    }

    HAL_SPI_Transmit(&WS2812_SPI_UNIT, txbuf, sizeof(txbuf), 10U);
    HAL_SPI_Transmit(&WS2812_SPI_UNIT, reset_buf, sizeof(reset_buf), 20U);
}
