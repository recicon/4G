/**
 * @file Comm4G.h
 * @brief 4G(UMA223-H)顶层:模块供电/上电时序 + USART1 纯透传桥接
 *
 * 新板 24S80A_4G 控制脚(来自 PCB 网表,极性待硬件复核):
 *   模块供电   = PC2   →R34→NPN Q15→R13→PMOS Q13(12V 高边)，高=供电
 *   PWRKEY     = PA0   →R106→NPN QA3→U15.7，高=PWRKEY 被拉低(开机低脉冲)
 *   RESET_N    = PB11  →R121→NPN QA15→U15.15，高=复位
 * UART = USART1(PB6=TX / PB7=RX)，见 Comm4G_uart。
 *
 * 模块由 OPEN 方案预配置为"上电自动联网 + 连服务器 + 透传"，MCU 只负责供电+透传。
 */
#ifndef __COMM4G_H__
#define __COMM4G_H__

#include "bms_config.h"

#if EN_4GCOMM

#include <stdint.h>

void    Comm4G_Init(void);                                 /* 上电初始化 + 走上电时序 */
void    Comm4G_Loop(void);                                 /* 主循环每拍推进上电时序 */
void    Comm4G_SocketSend(const uint8_t *buf, uint16_t len);/* 启动 TXDE 中断发 */
uint8_t Comm4G_IsPassthru(void);                           /* 是否已进入透传(AT 交互期间为假) */
uint8_t Comm4G_IsOnline(void);                             /* 模块是否已就绪(供休眠判据) */
void    Comm4G_RequestUniqueId(void);                      /* Modbus 读到唯一ID 时调用:触发一次后台 AT 查询 */
void    Comm4G_SleepDisable(void);                         /* 休眠前:断4G电源 + 停 USART1 */
void    Comm4G_SleepRestore(void);                         /* 唤醒后:重上电 */

#endif /* EN_4GCOMM */
#endif /* __COMM4G_H__ */
