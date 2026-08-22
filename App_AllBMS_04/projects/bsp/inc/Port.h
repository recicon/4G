#ifndef __PORT_H__
#define __PORT_H__


#include "n32wb43x.h"
#include "n32wb43x_gpio.h"
#include "n32wb43x_it.h"

/*============================================================================
 *  新板 24S80A_4G 引脚定义（MCU = N32WB436RFQ7 / QFN64，PCB 位号 U3）
 *  依据：HTBLEBMSALL24S80A_4G.PcbDoc 网表(Pads6/Nets6/Components6)逐脚解析
 *  ⚠ QFN64 封装无 PB14/PB15/PC4/PC6/PC8/PC9，勿使用
 *============================================================================*/

/* ---------- 电源与休眠控制 ---------- */
/* PC3：进入深度休眠（主电源/自锁断电） */
#define DEEP_SLP_PORT      GPIOC
#define DEEP_SLP_PIN       GPIO_PIN_3
/* PA1：5V 轨使能（浅休眠断此路） */
#define M5V_CTRL_PORT      GPIOA
#define M5V_CTRL_PIN       GPIO_PIN_1
/* PC15：3V3 轨使能（浅休眠断此路） */
#define M3V3_CTRL_PORT     GPIOC
#define M3V3_CTRL_PIN      GPIO_PIN_15
/* PC2：4G 模块供电/唤醒（→Q15→PMOS Q13 高边，高=供电；供电后须补 PWRKEY 脉冲） */
#define G4_PWR_PORT        GPIOC
#define G4_PWR_PIN         GPIO_PIN_2

/* ---------- 指示与提示 ---------- */
/* PB13：指示 LED（MLedDox）。注意 02 的 PB13 是硬狗喂狗脚，新板已挪到 PC1 */
#define LED_PORT           GPIOB
#define LED_PIN            GPIO_PIN_13
/* PA11：蜂鸣器（→QA1→Beep-） */
#define BEEP_PORT          GPIOA
#define BEEP_PIN           GPIO_PIN_11

/* ---------- 硬件看门狗 TPL5010 ---------- */
/* PC1：DONE 喂狗输出 */
#define HWDG_DONE_PORT     GPIOC
#define HWDG_DONE_PIN      GPIO_PIN_1
/* PC0：WAKE 输入 → EXTI0 上升沿，唤醒后保存运行数据 */
#define WAKE_HWDG_PORT        GPIOC
#define WAKE_HWDG_PIN         GPIO_PIN_0
#define WAKE_HWDG_EXTI_LINE   EXTI_LINE0
#define WAKE_HWDG_PORT_SRC    GPIOC_PORT_SOURCE
#define WAKE_HWDG_PIN_SRC     GPIO_PIN_SOURCE0

/* ---------- 充放电 MOS 使能（MCU 侧总使能，与 AFE R81 串联） ---------- */
#define MCHG_EN_PORT       GPIOC
#define MCHG_EN_PIN        GPIO_PIN_7     /* PC7 = MChgEnCt 充电使能 */
#define MDSG_EN_PORT       GPIOD
#define MDSG_EN_PIN        GPIO_PIN_8     /* PD8 = MDsgEnCt 放电使能 */

/* ---------- 加热 ---------- */
/* PC5：加热控制输出（→QA51→HTD） */
#define HEAT_PORT              GPIOC
#define HEAT_HTCTRL_PIN        GPIO_PIN_5
/* PB0：加热检测输入（HTD 经 RA134 分压） */
#define HTDET_PORT             GPIOB
#define HTDET_PIN              GPIO_PIN_0

/* ---------- 休眠唤醒源 ---------- */
#define TIME_1S           1000
#define SHALLOW_SLEEP_TIMEOUT  (300 * TIME_1S)   /* 300s 空闲 -> 浅休眠 */

/* AFE 中断 GP3 = PA7 → EXTI7 下降沿 */
#define WAKE_AFE_PORT         GPIOA
#define WAKE_AFE_PIN          GPIO_PIN_7
#define WAKE_AFE_EXTI_LINE    EXTI_LINE7
#define WAKE_AFE_PORT_SRC     GPIOA_PORT_SOURCE
#define WAKE_AFE_PIN_SRC      GPIO_PIN_SOURCE7

/* 485#1 总线唤醒 = PC13(经光耦 U14) → EXTI13 */
#define WAKE_485_PORT         GPIOC
#define WAKE_485_PIN          GPIO_PIN_13
#define WAKE_485_EXTI_LINE    EXTI_LINE13
#define WAKE_485_PORT_SRC     GPIOC_PORT_SOURCE
#define WAKE_485_PIN_SRC      GPIO_PIN_SOURCE13

/* 485#2 总线唤醒 = PC14(经光耦 U11) → EXTI14 */
#define WAKE_485_2_PORT       GPIOC
#define WAKE_485_2_PIN        GPIO_PIN_14
#define WAKE_485_2_EXTI_LINE  EXTI_LINE14
#define WAKE_485_2_PORT_SRC   GPIOC_PORT_SOURCE
#define WAKE_485_2_PIN_SRC    GPIO_PIN_SOURCE14

/* PA8：外部按键 EKEY（低有效，轮询） */
#define WAKE_KEY_PORT         GPIOA
#define WAKE_KEY_PIN          GPIO_PIN_8

/* PB2：充电器检测（低有效，轮询） */
#define WAKE_CHG_PORT         GPIOB
#define WAKE_CHG_PIN          GPIO_PIN_2
/* PB10：负载检测（低有效，轮询） */
#define WAKE_LOAD_PORT        GPIOB
#define WAKE_LOAD_PIN         GPIO_PIN_10
/* PA12：充电唤醒 CRG（P4.1 经 QA64，轮询） */
#define WAKE_CRG_PORT         GPIOA
#define WAKE_CRG_PIN          GPIO_PIN_12

/* UART5(485#2) RX = PD2，靠 RX 中断唤醒 */
#define WAKE_UART_PORT        GPIOD
#define WAKE_UART_PIN         GPIO_PIN_2

void PortInit(GPIO_Module* GPIOx, uint16_t Pin, GPIO_ModeType GPIO_Mode);
void Port_Config(void);
void System_operation(void);
void Sleep_WakeupConfig(void);
void Sleep_PeripheralDisable(void);
void Sleep_PeripheralRestore(void);
void Shallow_Sleep(void);
void Deep_Sleep(void);
void HWDG_Feed(void);
void HWDG_Wake_Init(void);
void HWDG_Wake_ISR(void);
void HWDG_SaveRunData(void);
void Beep_Set(bool bOn);          /* 蜂鸣器(PA11)开关 */

extern bool shallow_sleeping;
extern bool deep_sleeping;
extern volatile bool g_bHwdgSaveReq;

#endif
