/**
 * @file Comm4G_uart.h
 * @brief 4G(A7670C)物理层串口 —— USART1(PB6=TX / PB7=RX),全双工中断收发(无 DE)
 *
 * 与 485 同款:RXDNE 中断直写 g_s4GRtxMsg.rbuf + 刷 Timeout_ms;TXDE/TXC 中断发 wbuf。
 * 仅在 EN_4GCOMM=1 时编译。引脚依据原理图 HTBLEBMSALLCtrl_4G&AB:MBUTx=PB6, MBURx=PB7。
 */
#ifndef __COMM4G_UART_H__
#define __COMM4G_UART_H__

#include "bms_config.h"

#if EN_4GCOMM

/* USART1 初始化(时钟/GPIO/NVIC/RXDNE 中断) */
void Comm4G_UartInit(void);

/* 启动发送:g_s4GRtxMsg.wbuf/w_num 已由 SCI_GeneralSendParamOut 装好,开 TXDE 中断逐字节发 */
void Comm4G_UartTxStart(void);

#endif /* EN_4GCOMM */
#endif /* __COMM4G_UART_H__ */
