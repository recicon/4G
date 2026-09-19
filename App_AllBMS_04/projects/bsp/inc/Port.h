#ifndef __PORT_H__
#define __PORT_H__


#include "n32wb43x.h"
#include "n32wb43x_gpio.h"
#include "n32wb43x_it.h"

/*============================================================================
 *  新板 24S80A_4G 引脚定义（MCU = N32WB436RFQ7 / QFN64，PCB 位号 U3）
 *  依据：HTBLEBMSALL24S80A_4G.PcbDoc 网表(Pads6/Nets6/Components6)逐脚解析
 *  ⚠ QFN64 封装无 PB14/PB15/PC6/PC7/PC8/PC9，勿使用
 *  ⚠ 原理图符号的引脚名不可尽信：第 22 脚被误标为 PC7，实际是 PC4(MChgEnCt)。
 *    佐证：符号里 GPIOC 按脚号应为 11=PC3 -> 22=PC4 -> 23=PC5 -> 50=PC10，连号被该笔误打断；
 *    且 PC7 在本系列封装中应落在 37-40 区，而那片已被射频块 RFIO/VCCRF/XO32M 占用。
 *    PA/PB 两口按同法核对顺序正常；PD 口无连号规律、无法自证，改动前需实测确认。
 *============================================================================*/

/* ---------- 电源与休眠控制 ---------- */
/* PC3(网络名 M12VCtrl)：主电源自锁控制。实测：高 = 维持自锁（12V 及其派生的 5V/外围3V3 供电），
   低 = 释放自锁（外围掉电，即进入深度休眠）。MCU 的 3V3 独立供电，不受此脚影响。
   ⚠ 高有效，勿写反：写低会在上电瞬间切掉 485 收发器与 SPI Flash 的电。 */
#define PWR_LATCH_PORT     GPIOC
#define PWR_LATCH_PIN      GPIO_PIN_3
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
#define MCHG_EN_PIN        GPIO_PIN_4     /* PC4 = MChgEnCt 充电使能（原理图符号第 22 脚误标为 PC7，实为 PC4）*/
#define MDSG_EN_PORT       GPIOD
#define MDSG_EN_PIN        GPIO_PIN_8     /* PD8 = MDsgEnCt 放电使能 */

/* ---------- AFE 启动 / 加热丝检测使能 ---------- */
/* PA2：AFE 启动脚（旧板为 PC2，即 02 里的 AFE_MCUIO）。上电必须置高把 AFE 点亮：
   PA2 -D20(1N5819)-> 节点 -RA84(1K)-> Q10(BSS123)栅 -> Q9 -> QA33(FCX495TA) -> VREG
   -> AFE 内部 LDO -> V3P3；V3P3 再经 D19 回灌同一节点自保持。
   ⚠ 必须早于 AFE_Iicinit()，否则 AFE 数字核不上电(V3P3=0)、I2C 永远不应答。
   ⚠ 这不是温度采样脚：真 NTC 输入必有"钳位二极管+电容+分压电阻"，此脚只有串阻直通 MOS 栅。 */
#define AFE_MCUIO_PORT     GPIOA
#define AFE_MCUIO_PIN      GPIO_PIN_2
/* PA3：FSEN（旧板为 PB1）。加热关断后置高，配合 HTDET(PB0) 检测加热丝是否仍导通。
   经 RA145(10K) 驱动 QA53(MMBT5551)，同样是控制输出而非温度采样脚。 */
#define FSEN_PORT          GPIOA
#define HEAT_FSEN_PIN      GPIO_PIN_3

/* ---------- 加热 ---------- */
/* PC5：加热控制输出（→QA51→HTD） */
#define HEAT_PORT              GPIOC
#define HEAT_HTCTRL_PIN        GPIO_PIN_5
/* PB0：加热检测输入（HTD 经 RA134 分压） */
#define HTDET_PORT             GPIOB
#define HTDET_PIN              GPIO_PIN_0

/* ---------- 休眠唤醒源 ---------- */
#define TIME_1S           1000
#define SHALLOW_SLEEP_TIMEOUT  (60UL * TIME_1S)   /* 静止(无充放电、无均衡)1 分钟 -> 浅休眠 */
/* 浅休眠(LP_SLEEP)不再定时自醒：12V 不断、4G 保持在线，服务器来数据时由 PB12(RI) 或 USART1
   收到字节把芯片叫醒；通信完成且仍静置就继续睡(见 Shallow_Sleep)。
   下面三个是「在 MSI 上把数据收完再醒」的等待参数：退出 LP 时 SetSysClockToPLL() 先改 APB 分频
   再等 PLL 锁定，这段时间串口波特率不对，跨在中间的帧会被打坏(主站看到「唤醒了但第一帧不应答」)。 */
#define SLEEP_G4_QUIET_MS      30u    /* 4G 最后一个字节后静默这么久才放行(≥ 字节超时 Need_ms=20) */
#define SLEEP_G4_RI_WAIT_MS    500u   /* 只见 RI、尚无数据时最多等这么久，之后的数据在 PLL 上照常收 */
#define SLEEP_BLE_QUIET_MS     3u     /* BLE DMA 静默 3ms(约 35 字节@115200)才放行 */

/* ---------- 深度休眠 ---------- */
#define DEEP_SLEEP_ENTER_MS     (300UL * TIME_1S)  /* 欠压(无充放电)持续 5 分钟 -> 深休眠 */
#define DEEP_SLEEP_WAKE_MS      (3600UL * TIME_1S)  /* 无外部唤醒时每 1 小时主动醒一次，给服务器轮询窗口 */
#define DEEP_G4_IDLE_MS         (30UL    * TIME_1S)  /* 透传就绪后 30 秒无新帧 = 本次通信完成(深休眠心跳与浅休眠 4G 唤醒共用) */
#define DEEP_G4_MAX_AWAKE_MS    (180UL  * TIME_1S)  /* 4G 注册不上的兜底上限：3 分钟无条件回睡 */

/* 休眠唤醒源编码（g_byWakeSrc）。唤醒后不清零，可在调试器/Watch 里直接看
   是谁把板子叫醒的 —— “一入睡就醒”这类问题不用再猜。 */
#define WAKE_SRC_NONE     0u
#define WAKE_SRC_KEY      1u   /* 外部按键 EKEY   PA8  (MEKeyO) */
#define WAKE_SRC_AFE      2u   /* AFE GP3           PA7  EXTI7 */
#define WAKE_SRC_485_1    3u   /* 485#1 光耦      PC13 EXTI13 */
#define WAKE_SRC_485_2    4u   /* 485#2 光耦      PC14 EXTI14 */
#define WAKE_SRC_CHG      5u   /* 充电器接入      PB2  EXTI2 (Charger_DET) */
#define WAKE_SRC_LOAD     6u   /* 负载接入        PB10 (Load_DET) */
#define WAKE_SRC_CRG      7u   /* 充电唤醒        PA12 (CRG_WK) */
#define WAKE_SRC_BLE      8u   /* 蓝牙 UART4 DMA 有新数据 */
#define WAKE_SRC_HEART    9u   /* 心跳到点自醒 */
#define WAKE_SRC_4G      10u  /* 4G：PB12(RI) 下降沿或 USART1 收到数据(浅休眠) */
extern volatile uint8_t g_byWakeSrc;

/* 入睡瞬间的电平型唤醒源快照（g_byWakeLvlBase，位定义见下）。
   这四条脚在休眠期间做的是边沿判断，静态一直有效的不算唤醒 —— 好处是充电器
   插着、负载挂着也能正常入睡；代价是某条脚若被硬件卡死在有效电平（例如 QA2 的
   C-E 短路把 MEKeyO/PA8 恒拉到地），表现会变成「该唤醒源静默失效」而不是
   「一进休眠就醒」，反而更难发现。所以把入睡基线单独留一份：唤醒后不清零，
   哪一位是 1 就说明那条脚在入睡时已经是有效电平。整机静置、不插充电器不挂负载
   时应当读到 0；读到非 0 就去查对应那条检测电路。 */
#define LVL_KEY    0x01u   /* PA8  MEKeyO      上拉 R58 → U3V3，下拉 QA2 */
#define LVL_CHG    0x02u   /* PB2  Charger_DET 上拉 R2  → U3V3，下拉 QA11 */
#define LVL_LOAD   0x04u   /* PB10 Load_DET    上拉 R54 → U3V3，下拉 QA14 */
#define LVL_CRG    0x08u   /* PA12 CRG_WK      上拉 R88 → U3V3，下拉 QA64 */
extern volatile uint8_t g_byWakeLvlBase;

/* ---------- STOP2 深度休眠 ---------- */
/* TPL5010 可设周期范围 100ms~7200s。HWDG_Wake_ISR() 醒着时实测相邻两次 WAKE 的间隔，
   落在此范围内才采信，作为 STOP2 下 1 小时心跳的时基(STOP2 中 SysTick 停、Tick 冻结)。 */
#define HWDG_PERIOD_MIN_MS    100UL
#define HWDG_PERIOD_MAX_MS    7200000UL
/* TPL5010 周期缺省值。DELAY 脚电阻是 R36=30k/1%（R32=271k 超出允许范围 500Ω~170kΩ，不可能是它）。
   TI 手册 Equation 1 反解为 T = (a·x² + b·x + c)/100，x = REXT/100；30k 落在第 4 组
   (a=0.2617, b=−56.2407, c=5957.7934) → T ≈ 126.4s，误差约 ±1.6%（电阻 1% + 设定精度 0.6%）。
   开机就用这个值：上一版要等两次 WAKE(约 4.2 分钟)测出周期才允许进深休眠，表现为「进不去」。
   HWDG_Wake_ISR() 实测到周期后自动覆盖。 */
#define HWDG_PERIOD_DEFAULT_MS 126400UL
/* 调试开关：1 = STOP2/SLEEP 期间保持 SWD 调试连接(DBG_ConfigPeriph)，否则进 STOP2 后 J-Link 会掉线。
   ⚠ 保持调试会让相关时钟不关，测功耗与量产必须为 0。 */
#define SLEEP_DBG_KEEP        0
extern volatile bool     g_bWakeCrg;          /* PA12 CRG_WK EXTI12 唤醒标志 */
extern volatile bool     g_bWake4G;           /* PB12 4G RI EXTI12 唤醒标志(浅休眠) */
extern volatile bool     g_bExti12On4G;       /* EXTI12 当前绑定：true=PB12(4G)，false=PA12(CRG) */
extern volatile uint32_t g_dwHwdgPeriodMs;    /* TPL5010 周期(ms)：开机为推算缺省值，实测后覆盖 */
extern volatile uint32_t g_dwHwdgWakeCnt;     /* STOP2 期间累计的 TPL5010 WAKE 次数 */
extern volatile bool     g_bStop2Active;      /* 正处于 STOP2 等待循环(Tick 冻结，不可测周期) */
/* STOP2 唤醒路径埋点(g_byStop2Stage)。唤醒后不清零，下次入睡重置为 1。
   唤醒后若 485 无应答，J-Link 热连接(不复位)读它即知卡在哪一步 —— 这条路径上任何一处死等
   都会被 TPL5010 中断无限续命、看门狗永不复位，外表看就是「叫不醒」。 */
#define STOP2_STAGE_NONE      0u   /* 本次上电还没进过 STOP2 */
#define STOP2_STAGE_WAIT      1u   /* 进入 STOP2 等待循环 */
#define STOP2_STAGE_WOKE      2u   /* 跳出等待循环(外部唤醒或心跳) */
#define STOP2_STAGE_CLOCK     3u   /* 时钟已切回 PLL 108MHz、SysTick 已重配 */
#define STOP2_STAGE_TICK      4u   /* 首个 Delay_ms 返回 = SysTick 确实在走 */
#define STOP2_STAGE_PERIPH    5u   /* Sleep_PeripheralRestore() 返回 */
#define STOP2_STAGE_ADC       6u   /* ADC_Initial() 返回 */
#define STOP2_STAGE_UART4     7u   /* app_uart_init() 返回 */
#define STOP2_STAGE_DONE      8u   /* cfg_ble() 与广播恢复均已返回，全部完成 */
extern volatile uint8_t  g_byStop2Stage;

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

/* PB2：充电器检测（低有效）→ EXTI2 下降沿，深休眠唤醒源；浅休眠仍走电平轮询。
   ⚠ EXTI 线 2 在 PA2/PB2/PC2/PD2 之间四选一，绑到 PB2 后其余三脚不可再用 EXTI2。 */
#define WAKE_CHG_PORT         GPIOB
#define WAKE_CHG_PIN          GPIO_PIN_2
#define WAKE_CHG_EXTI_LINE    EXTI_LINE2
#define WAKE_CHG_PORT_SRC     GPIOB_PORT_SOURCE
#define WAKE_CHG_PIN_SRC      GPIO_PIN_SOURCE2
/* PB10：负载检测（低有效，轮询） */
#define WAKE_LOAD_PORT        GPIOB
#define WAKE_LOAD_PIN         GPIO_PIN_10
/* PA12：充电唤醒 CRG（P4.1 经 QA64，低有效）→ EXTI12 下降沿。
   STOP2 下主循环不跑、电平轮询失效，必须靠中断把芯片叫醒；浅休眠仍保留电平边沿判据兜底。
   ⚠ EXTI 线 12 在 PA12/PB12/PC12/PD12 之间四选一，而本板 PA12(CRG) 与 PB12(4G RI) 都要用：
     深休眠绑 PA12(4G 已断电)，浅休眠绑 PB12(4G 在线；CRG 在浅休眠本来就只走电平轮询)。
     由 Sleep_WakeupConfig() 按模式切换，EXTI15_10_IRQHandler 按 g_bExti12On4G 分派。 */
#define WAKE_CRG_PORT         GPIOA
#define WAKE_CRG_PIN          GPIO_PIN_12
#define WAKE_CRG_EXTI_LINE    EXTI_LINE12
#define WAKE_CRG_PORT_SRC     GPIOA_PORT_SOURCE
#define WAKE_CRG_PIN_SRC      GPIO_PIN_SOURCE12

/* PB12：4G 模组 RI(M_4GWK：经 QA65 电平转换，R71 上拉 U3V3，低有效)→ EXTI12 下降沿，浅休眠唤醒源。
   与上面的 PA12 共用 EXTI12，同一时刻只绑一个，见 Sleep_WakeupConfig()。 */
#define WAKE_4G_PORT          GPIOB
#define WAKE_4G_PIN           GPIO_PIN_12
#define WAKE_4G_EXTI_LINE     EXTI_LINE12
#define WAKE_4G_PORT_SRC      GPIOB_PORT_SOURCE
#define WAKE_4G_PIN_SRC       GPIO_PIN_SOURCE12

/* UART5(485#2) RX = PD2，靠 RX 中断唤醒 */
#define WAKE_UART_PORT        GPIOD
#define WAKE_UART_PIN         GPIO_PIN_2

void PortInit(GPIO_Module* GPIOx, uint16_t Pin, GPIO_ModeType GPIO_Mode);
void Port_Config(void);
void System_operation(void);
void Sleep_WakeupConfig(bool bDeep);
void Sleep_PeripheralDisable(bool bDeep);
void Sleep_PeripheralRestore(bool bDeep);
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
