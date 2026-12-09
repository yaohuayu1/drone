#ifndef __SYS_H__
#define __SYS_H__

#include "stm32f1xx.h"
#include "framework.h"
#include "FreeRTOS.h"
#include "taskall.h"
#include "task.h"
#include "queue.h"
extern void Error_Handler(void);
extern void stm32_clock_init(uint32_t plln);
extern void myprintf(char *format, ...);
#endif


