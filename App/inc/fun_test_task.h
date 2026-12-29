#ifndef __FUN_TEST_TASK_H__
#define __FUN_TEST_TASK_H__

#include "cmsis_os.h"
#include <stdint.h>

/* 协议解析(USB CDC中断中调用) */
void Chassis_Parse_Buffer(uint8_t* buf, uint32_t len);

#endif
