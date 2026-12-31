#ifndef __KEY_TASK_H__
#define __KEY_TASK_H__

#include <stdint.h>

#define KEY_ON          1
#define KEY_OFF         0

/* 板载电源电压(V)与声光报警控制(全局变量, 可在Keil Watch直接查看/静音) */
extern volatile float   vbus;
extern volatile uint8_t g_vbus_valid;
extern volatile uint8_t g_buzzer_mute;

#endif

