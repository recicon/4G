/*****************************************************************************
 * Copyright (c) 2022, Nations Technologies Inc.
 *
 * All rights reserved.
 * ****************************************************************************
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * - Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the disclaimer below.
 *
 * Nations' name may not be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * DISCLAIMER: THIS SOFTWARE IS PROVIDED BY NATIONS "AS IS" AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT ARE
 * DISCLAIMED. IN NO EVENT SHALL NATIONS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA,
 * OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
 * LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
 * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * ****************************************************************************/

/**
 * @file n32wb43x_it.c
 * @author Nations
 * @version V1.2.2
 *
 * @copyright Copyright (c) 2022, Nations Technologies Inc. All rights reserved.
 */
#include "n32wb43x_it.h"
#include "n32wb43x.h"
#include"Usart_Com.h"
#include "bms_config.h"   /* EN_4GCOMM：下面 4G 字节超时递减要用；
                             n32wb43x_it.h / n32wb43x.h / Usart_Com.h 都不带出它，
                             缺了它 #if EN_4GCOMM 会被当成 #if 0 静默失效 */
/* 新板已移除 CAN */


/** @addtogroup n32wb43x_StdPeriph_Template
 * @{
 */

volatile uint64_t Tick_us = 0;  
volatile uint64_t Tick_ms = 0;    



/******************************************************************************/
/*            Cortex-M4 Processor Exceptions Handlers                         */
/******************************************************************************/

/**
 * @brief  This function handles NMI exception.
 */
void NMI_Handler(void)
{
}

/**
 * @brief  This function handles Hard Fault exception.
 */
void HardFault_Handler(void)
{
    /* Go to infinite loop when Hard Fault exception occurs */
    while (1)
    {
    }
}

/**
 * @brief  This function handles Memory Manage exception.
 */
void MemManage_Handler(void)
{
    /* Go to infinite loop when Memory Manage exception occurs */
    while (1)
    {
    }
}

/**
 * @brief  This function handles Bus Fault exception.
 */
void BusFault_Handler(void)
{
    /* Go to infinite loop when Bus Fault exception occurs */
    while (1)
    {
    }
}

/**
 * @brief  This function handles Usage Fault exception.
 */
void UsageFault_Handler(void)
{
    /* Go to infinite loop when Usage Fault exception occurs */
    while (1)
    {
    }
}

/**
 * @brief  This function handles SVCall exception.
 */
void SVC_Handler(void)
{
}

/**
 * @brief  This function handles Debug Monitor exception.
 */
void DebugMon_Handler(void)
{
}

/**
 * @brief  This function handles SysTick Handler.
 */
void SysTick_Handler(void)
{
    Tick_ms++;
    if (g_sMainRtxMsg.Timeout_ms > 0)
        g_sMainRtxMsg.Timeout_ms--;
    if (g_sBleRtxMsg.Timeout_ms > 0)
        g_sBleRtxMsg.Timeout_ms--;
    if (g_sUartRtxMsg.Timeout_ms > 0)
        g_sUartRtxMsg.Timeout_ms--;
#if EN_4GCOMM
    /* g_s4GRtxMsg 定义在 Comm4G.c，整个文件受 #if EN_4GCOMM 保护；
       此处若不加同样的守卫，EN_4GCOMM=0 时会链接报 Undefined symbol。 */
    if (g_s4GRtxMsg.Timeout_ms > 0)
        g_s4GRtxMsg.Timeout_ms--;
#endif
}

extern volatile bool g_bWakeAfe;
extern volatile bool g_bWake485;
extern volatile bool g_bWake485_2;
extern volatile bool g_bWakeChg;
extern volatile bool g_bWakeCrg;
extern volatile bool g_bWake4G;
extern volatile bool g_bExti12On4G;

/* 充电器接入检测(PB2 → EXTI2)：低有效，下降沿 = 插入。
   EXTI 线 2 是独立向量(EXTI2_IRQn=8)，不与其它线共用，无需担心「共用向量不清 pending
   → 中断风暴」那类问题。 */
void EXTI2_IRQHandler(void)
{
    if(RESET != EXTI_GetITStatus(WAKE_CHG_EXTI_LINE))
    {
        EXTI_ClrITPendBit(WAKE_CHG_EXTI_LINE);
        g_bWakeChg = true;
    }
}

/* AFE 中断(GP3 = PA7 → EXTI7),低有效 */
void EXTI9_5_IRQHandler(void)
{
    if(RESET != EXTI_GetITStatus(WAKE_AFE_EXTI_LINE))
    {
        EXTI_ClrITPendBit(WAKE_AFE_EXTI_LINE);
        if(!GPIO_ReadInputDataBit(WAKE_AFE_PORT, WAKE_AFE_PIN))
            g_bWakeAfe = true;
    }
}

/* 硬件看门狗 TPL5010 WAKE(PC0 → EXTI0):上升沿,喂狗防复位 + 请求关闭前保存 */
void EXTI0_IRQHandler(void)
{
    if(RESET != EXTI_GetITStatus(WAKE_HWDG_EXTI_LINE))
    {
        HWDG_Wake_ISR();
    }
}

/* 两路 485 总线唤醒(PC13/PC14 经光耦 → EXTI13/EXTI14) */
void EXTI15_10_IRQHandler(void)
{
    if(RESET != EXTI_GetITStatus(WAKE_485_EXTI_LINE))
    {
        EXTI_ClrITPendBit(WAKE_485_EXTI_LINE);
        g_bWake485 = true;
    }
    if(RESET != EXTI_GetITStatus(WAKE_485_2_EXTI_LINE))
    {
        EXTI_ClrITPendBit(WAKE_485_2_EXTI_LINE);
        g_bWake485_2 = true;
    }
    /* EXTI12：深休眠绑 PA12 CRG_WK(充电唤醒)，浅休眠绑 PB12 4G RI，均为低有效、下降沿。
       同一条线只能接一个端口，按 Sleep_WakeupConfig() 记下的当前绑定 g_bExti12On4G 分派。
       与 485 共用 EXTI15_10 向量，各线独立判 pending、独立清 —— 漏清会在 STOP2 里造成反复空唤醒。 */
    if(RESET != EXTI_GetITStatus(WAKE_CRG_EXTI_LINE))
    {
        EXTI_ClrITPendBit(WAKE_CRG_EXTI_LINE);
        if (g_bExti12On4G) { g_bWake4G  = true; }
        else               { g_bWakeCrg = true; }
    }
}

/*
 */
void DMA_IRQ_HANDLER(void)
{
}

void Delay_us(uint32_t us)
{
    volatile uint32_t loop_count;
    us *= 10; 
    for(loop_count = 0; loop_count < us; loop_count++)
    {
        __NOP(); // 执行空操作，消耗一个周期，使循环更稳定
    }

}

uint64_t GetTick_ms(void)
{
    return Tick_ms;
}

/* STOP2 下 SysTick 时钟停掉、Tick_ms 冻结。醒来后由调用者按「TPL5010 脉冲数 × 实测周期」
   把睡掉的时长补进来，让下游所有超时/计时逻辑与「休眠期间 Tick 照走」时行为一致。
   64 位加法在 M4 上不是原子操作，SysTick 中断里又在 ++，所以关中断做，并按原 PRIMASK 恢复。 */
void Tick_AdvanceMs(uint64_t ms)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Tick_ms += ms;
    if (0u == primask)
    {
        __enable_irq();
    }
}


void Delay_ms(uint32_t ms)
{
     uint64_t start = GetTick_ms();
    while (GetTick_ms()  < start + ms) {
     
    }
}

