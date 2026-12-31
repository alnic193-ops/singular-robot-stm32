#include "bsp_user_key.h"

KeyState keyState = NO_DETECT;
static uint32_t pressStartTick = 0U;

int8_t BSP_UserKey_Detect(void)
{
    GPIO_PinState pinSta = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15);
    uint32_t nowTick = HAL_GetTick();

    if (keyState == NO_DETECT)
    {
        if (pinSta == GPIO_PIN_RESET)
        {
            keyState = DETECTING;
            pressStartTick = nowTick;
        }
        return BUTTON_NOT_PRESSED;
    }
    else if (keyState == DETECTING)
    {
        /* Unsigned difference avoids 49.7-day HAL_GetTick wrap-around issue */
        if ((uint32_t)(nowTick - pressStartTick) >= 100U)
        {
            if (pinSta == GPIO_PIN_RESET)
            {
                keyState = DETECTED;
                return BUTTON_PRESSED;
            }
            else
            {
                keyState = NO_DETECT;
                return BUTTON_NOT_PRESSED;
            }
        }
        return BUTTON_NOT_PRESSED;
    }
    else if (keyState == DETECTED)
    {
        if (pinSta == GPIO_PIN_SET)
        {
            keyState = NO_DETECT;
        }
        return BUTTON_NOT_PRESSED;
    }
    return BUTTON_NOT_PRESSED;
}
