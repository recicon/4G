#ifndef __TIME_CONFIG_H__
#define __TIME_CONFIG_H__

#include "n32wb43x_tim.h"

void Clk_Init(void);
void Clk_RestoreAfterStop2(void);   /* STOP2 唤醒后切回开机同一时钟配置(HSE/2 → PLL 108MHz) */
void Clk_EnterLpRun(void);          /* 浅休眠：切 MSI 4MHz + 低功耗调压器(LP RUN)，SysTick 按 MSI 重配回 1ms */
void Clk_ExitLpRun(void);           /* 浅休眠唤醒：退出 LP RUN，切回 PLL 108MHz，SysTick 1ms */

#endif
