#include"port.h"
#include"DVC1124.h"
#include"n32wb43x_pwr.h"
#include"app_io.h"
#include"Soc.h"
#include"app_proto_cmn.h"
#include"Comm4G.h"
#include"Usart_Com.h"    /* 485 TX 引脚与 AF 编号：熄灯/复原用 */
#include <string.h>      /* memcmp：HWDG_SaveRunData 判断内容有没有变 */
#include "time_config.h" /* Clk_RestoreAfterStop2：STOP2 唤醒后切回 PLL */
#include "Comm4G_uart.h" /* g_dw4GRxCnt：浅休眠用 USART1 收字节判 4G 唤醒 */

bool shallow_sleeping = false;
bool deep_sleeping = false;
bool g_bSleepActive = false;
static bool deepsleep_started = false;
volatile bool g_bWakeAfe  = false;
volatile bool g_bWake485   = false;     // 485#1 总线唤醒(PC13/EXTI13)
volatile bool g_bWake485_2 = false;     // 485#2 总线唤醒(PC14/EXTI14)
volatile bool g_bWakeChg  = false;     // 充电器接入(PB2/EXTI2 下降沿)
volatile uint8_t g_byWakeSrc = WAKE_SRC_NONE;   /* 本次是谁把板子叫醒的，唤醒后不清 */
volatile uint8_t g_byWakeLvlBase = 0;           /* 入睡瞬间四条电平检测脚的快照，唤醒后不清 */
volatile bool g_bHwdgSaveReq = false;   // PC0 硬件看门狗WAKE：请求主循环保存运行数据
volatile bool     g_bWakeCrg       = false;  // PA12 CRG_WK 充电唤醒(EXTI12 下降沿)
volatile bool     g_bWake4G        = false;  // PB12 4G RI 唤醒(EXTI12 下降沿，浅休眠)
volatile bool     g_bExti12On4G    = false;  // EXTI12 当前绑定：true=PB12(4G)，false=PA12(CRG)
volatile uint32_t g_dwHwdgPeriodMs = HWDG_PERIOD_DEFAULT_MS;  // TPL5010 周期(ms)：先用 R36 推算值，实测后覆盖
volatile uint32_t g_dwHwdgWakeCnt  = 0;      // STOP2 期间 TPL5010 WAKE 计数，作心跳时基
volatile bool     g_bStop2Active   = false;  // 正处于 STOP2 等待循环
volatile uint8_t  g_byStop2Stage   = STOP2_STAGE_NONE;  // STOP2 唤醒路径埋点，见 Port.h

static void Sleep_GpioQuiesce(bool bDeep);   /* 定义在文件后半，供 Sleep_PeripheralDisable 调用 */
static void Sleep_GpioRestore(void);   /* 同上，供 Sleep_PeripheralRestore 调用 */
extern uint16_t get_unhdl_data_len(void);   /* ble/app_uart.c：BLE 的 UART4 DMA 未处理字节数 */
extern void app_uart_init(void);            /* ble/app_uart.c：UART4 + DMA 整套初始化 */
extern void cfg_ble(void);                  /* ble/ble.c：BLE AT 握手，限时 BLE_CFG_TIMEOUT_MS */
extern void ADC_Initial(void);              /* Temperature.c：ADC 去初始化 + 初始化 + 校准，可重入 */
extern bool ble_set_adv(bool bOn);          /* ble/ble.c：开/关 BLE 广播并等 OK，深休眠入睡前关、唤醒后开 */
/**
 * @brief  Configures JTAG as GPIO.
 */
void JTAGPortDisableInit(void)
{
    GPIO_InitType GPIO_InitStructure;

    GPIO_InitStruct(&GPIO_InitStructure);
    
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_GPIOA | RCC_APB2_PERIPH_GPIOB, ENABLE);
    
    // /* Configure PA.13 (JTMS/SWDIO) and PA.15 (JTDI) as gpio */
    // GPIO_InitStructure.Pin        = GPIO_PIN_13 | GPIO_PIN_15;
    // GPIO_InitStructure.GPIO_Pull = GPIO_No_Pull;
    // GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    // GPIO_InitPeripheral(GPIOA, &GPIO_InitStructure);

    /* Configure PB.04 (JTRST) as gpio */
    GPIO_InitStructure.Pin = GPIO_PIN_4;
    GPIO_InitPeripheral(GPIOB, &GPIO_InitStructure);

    // /* Configure  PA.14 (JTCK/SWCLK) as gpio */
    // GPIO_InitStructure.Pin        = GPIO_PIN_14;
    // GPIO_InitPeripheral(GPIOA, &GPIO_InitStructure);

    /* Configure PB.03 (JTDO) as gpio */
    GPIO_InitStructure.Pin        = GPIO_PIN_3;
    GPIO_InitPeripheral(GPIOB, &GPIO_InitStructure);

}

/**
 * @brief  Configures GPIO.
 * @param GPIOx x can be A to G to select the GPIO port.
 * @param Pin This parameter can be GPIO_PIN_0~GPIO_PIN_15.
 */
void PortInit(GPIO_Module* GPIOx, uint16_t Pin, GPIO_ModeType GPIO_Mode)
{
    GPIO_InitType GPIO_InitStructure;

    /* Check the parameters */
    assert_param(IS_GPIO_ALL_PERIPH(GPIOx));

    /* Enable the GPIO Clock */
    if (GPIOx == GPIOA)
    {
        RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_GPIOA, ENABLE);
    }
    else if (GPIOx == GPIOB)
    {
        RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_GPIOB, ENABLE);
    }
    else if (GPIOx == GPIOC)
    {
        RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_GPIOC, ENABLE);
    }
    else
    {
        if (GPIOx == GPIOD)
        {
            RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_GPIOD, ENABLE);
        }
    }

    /* Configure the GPIO pin */
    if (Pin <= GPIO_PIN_ALL)
    {
        GPIO_InitStruct(&GPIO_InitStructure);
        GPIO_InitStructure.Pin        = Pin;
		GPIO_InitStructure.GPIO_Current = GPIO_DC_4mA;
        GPIO_InitStructure.GPIO_Pull    = GPIO_No_Pull;
        GPIO_InitStructure.GPIO_Mode  = GPIO_Mode;
        GPIO_InitPeripheral(GPIOx, &GPIO_InitStructure);
    }


}

void LedBlink(GPIO_Module* GPIOx, uint16_t Pin)
{
    GPIOx->POD ^= Pin;
}

void LedInit(GPIO_Module* GPIOx, uint16_t Pin)
{
    PortInit(GPIOx, Pin, GPIO_Mode_Out_PP);
}

void Port_Config(void)
{

  /* ---- 电源轨：上电顺序 自锁 -> 5V -> 3V3（断电时严格反序，见 Sleep_PeripheralDisable/Deep_Sleep）
     有效电平已实测确认：自锁 PC3 高有效 / 5V PA1 高有效 / 3V3 PC15 低有效 ---- */
  /* 先写 ODR 再切输出：PortInit 切成推挽时 ODR 复位值为 0，若先切输出会在 PC3 上打出一个
     低电平毛刺，等于对自锁电路发一次"释放"脉冲。故必须先置位、后切换方向。 */
  GPIO_SetBits(PWR_LATCH_PORT, PWR_LATCH_PIN);      /* 维持自锁（高有效），外围 12V/5V/3V3 保持供电 */
  PortInit(PWR_LATCH_PORT, PWR_LATCH_PIN, GPIO_Mode_Out_PP);
  PortInit(M5V_CTRL_PORT, M5V_CTRL_PIN, GPIO_Mode_Out_PP);
  GPIO_SetBits(M5V_CTRL_PORT, M5V_CTRL_PIN);        /* 5V 开 */
  Delay_ms(5);
  PortInit(M3V3_CTRL_PORT, M3V3_CTRL_PIN, GPIO_Mode_Out_PP);
  GPIO_ResetBits(M3V3_CTRL_PORT, M3V3_CTRL_PIN);    /* 3V3 开（低有效） */

  /* ---- AFE 启动（AFE_MCUIO = PA2，高有效）----
     必须早于 Init_Handle() 第 7 位的 AFE_Iicinit()：AFE 靠这一脚点火，
     起来后由 V3P3 经 D19 回灌自保持，本脚保持高即可（与量产 02 的 AFE_MCUIO 行为一致）。
     漏掉这句的后果：AFE 数字核不上电(V3P3=0)，I2C 对任何地址都不应答。 */
  PortInit(AFE_MCUIO_PORT, AFE_MCUIO_PIN, GPIO_Mode_Out_PP);
  GPIO_SetBits(AFE_MCUIO_PORT, AFE_MCUIO_PIN);

  /* ---- FSEN（PA3）：默认低，由 Heating_Ctr() 在加热关断后置高做加热丝检测 ---- */
  PortInit(FSEN_PORT, HEAT_FSEN_PIN, GPIO_Mode_Out_PP);
  GPIO_ResetBits(FSEN_PORT, HEAT_FSEN_PIN);

  /* ---- 4G 模块供电（高=供电；开机脉冲由 Comm4G 层负责） ---- */
  PortInit(G4_PWR_PORT, G4_PWR_PIN, GPIO_Mode_Out_PP);
  GPIO_SetBits(G4_PWR_PORT, G4_PWR_PIN);

  /* ---- 指示 ---- */
  PortInit(LED_PORT, LED_PIN, GPIO_Mode_Out_PP);
  PortInit(BEEP_PORT, BEEP_PIN, GPIO_Mode_Out_PP);
  GPIO_ResetBits(BEEP_PORT, BEEP_PIN);              /* 蜂鸣器默认关 */

  /* ---- 硬件看门狗 DONE 喂狗脚 ---- */
  PortInit(HWDG_DONE_PORT, HWDG_DONE_PIN, GPIO_Mode_Out_PP);

  /* ---- 充放电 MOS 总使能：上电即允许，与 AFE R81 串联（第4层接入控制逻辑） ---- */
  PortInit(MCHG_EN_PORT, MCHG_EN_PIN, GPIO_Mode_Out_PP);
  GPIO_SetBits(MCHG_EN_PORT, MCHG_EN_PIN);
  PortInit(MDSG_EN_PORT, MDSG_EN_PIN, GPIO_Mode_Out_PP);
  GPIO_SetBits(MDSG_EN_PORT, MDSG_EN_PIN);

  /* ---- 加热 ---- */
  PortInit(HEAT_PORT, HEAT_HTCTRL_PIN, GPIO_Mode_Out_PP);
  GPIO_ResetBits(HEAT_PORT, HEAT_HTCTRL_PIN);
  PortInit(HTDET_PORT, HTDET_PIN, GPIO_Mode_Input);

  /* ---- 输入类唤醒源 ---- */
  PortInit(WAKE_CHG_PORT,  WAKE_CHG_PIN,  GPIO_Mode_Input);   /* PB2  充电器检测 */
  PortInit(WAKE_LOAD_PORT, WAKE_LOAD_PIN, GPIO_Mode_Input);   /* PB10 负载检测 */
  PortInit(WAKE_CRG_PORT,  WAKE_CRG_PIN,  GPIO_Mode_Input);   /* PA12 充电唤醒 */
  PortInit(WAKE_KEY_PORT,  WAKE_KEY_PIN,  GPIO_Mode_Input);   /* PA8  外部按键 */
  PortInit(WAKE_AFE_PORT,  WAKE_AFE_PIN,  GPIO_Mode_Input);   /* PA7  AFE GP3 中断 */
  PortInit(WAKE_485_PORT,  WAKE_485_PIN,  GPIO_Mode_Input);   /* PC13 485#1 唤醒 */
  PortInit(WAKE_485_2_PORT,WAKE_485_2_PIN,GPIO_Mode_Input);   /* PC14 485#2 唤醒 */
}

/* 蜂鸣器(PA11)：高=响。由 System_operation 按故障等级驱动，也可被诊断命令直接调用 */
void Beep_Set(bool bOn)
{
    if (bOn) GPIO_SetBits(BEEP_PORT, BEEP_PIN);
    else     GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
}

void System_operation(void)
{
    static uint16_t num = 0;
    static uint8_t YDG_num = 0;
    if (num++ >= 30) //300ms
    {
        num = 0;
        LedBlink(LED_PORT, LED_PIN);

        /* 告警提示：3 级故障时蜂鸣器随 300ms 节拍间歇鸣叫，其余情况静音。
           注：这是新板新增功能的缺省策略，具体鸣叫规则可按产品要求调整。 */
        if (eBmFltLevel3 == g_tBatPackInfo.eFltLevel)
            BEEP_PORT->POD ^= BEEP_PIN;      /* 与 LED 同拍取反，形成 300ms 通/断 */
        else
            Beep_Set(false);

        if (++YDG_num > 5) //1500ms 硬狗
        {
        //    IWDG_ReloadKey(); //软狗
        
           YDG_num = 0;
           HWDG_Feed();
        }
    }
}

/* 硬件看门狗 TPL5010 喂狗脉冲 (DONE=PC1)：拉高约300us再拉低 */
void HWDG_Feed(void)
{
    GPIO_SetBits(HWDG_DONE_PORT, HWDG_DONE_PIN);
    Delay_us(300);
    GPIO_ResetBits(HWDG_DONE_PORT, HWDG_DONE_PIN);
}

/* PC0 硬件看门狗WAKE输入初始化：EXTI0 上升沿中断，唤醒后请求主循环保存运行数据(关闭前存数据) */
void HWDG_Wake_Init(void)
{
    EXTI_InitType EXTI_InitStructure;
    NVIC_InitType NVIC_InitStructure;

    /* AFIO 时钟(EXTI 线选择需要) + PC0 配置为输入 */
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_AFIO, ENABLE);
    PortInit(WAKE_HWDG_PORT, WAKE_HWDG_PIN, GPIO_Mode_Input);

    /* 清残留 -> 映射 EXTI0 到 PC0 -> 上升沿中断 */
    EXTI_ClrITPendBit(WAKE_HWDG_EXTI_LINE);
    GPIO_ConfigEXTILine(WAKE_HWDG_PORT_SRC, WAKE_HWDG_PIN_SRC);
    EXTI_InitStructure.EXTI_Line    = WAKE_HWDG_EXTI_LINE;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_InitPeripheral(&EXTI_InitStructure);

    /* SIF 已移除，EXTI0 为硬狗 WAKE 独占向量 */
    NVIC_InitStructure.NVIC_IRQChannel                   = EXTI0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x06;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0x0F;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/* 由 EXTI0_IRQHandler 调用：先喂狗防复位，再请求保存。
   同时兼作 STOP2 深休眠的时钟：STOP2 中 SysTick 停、Tick_ms 冻结，但 TPL5010 的 WAKE 每个周期
   照样把芯片叫醒来喂狗，数这个脉冲就能计时(数据手册 §8.3：WAKE 每个周期都发，DONE 只复位
   看门狗计数)。周期开机先用 R36 推算的 HWDG_PERIOD_DEFAULT_MS，醒着时用 Tick 实测相邻两次
   WAKE 的间隔后覆盖。 */
void HWDG_Wake_ISR(void)
{
    static uint64_t s_tsLastWake = 0;

    EXTI_ClrITPendBit(WAKE_HWDG_EXTI_LINE);
    HWDG_Feed();
    g_bHwdgSaveReq = true;
    g_dwHwdgWakeCnt++;

    if (g_bStop2Active)
    {
        s_tsLastWake = 0;        /* Tick 冻结中，跨睡眠的间隔不可信，醒后重新起算 */
    }
    else
    {
        uint64_t now = GetTick_ms();
        if (0u != s_tsLastWake)
        {
            uint64_t d = now - s_tsLastWake;
            if ((d >= HWDG_PERIOD_MIN_MS) && (d <= HWDG_PERIOD_MAX_MS))
            {
                g_dwHwdgPeriodMs = (uint32_t)d;
            }
        }
        s_tsLastWake = now;
    }
}

/* 全量保存运行数据(SOC/Ah/循环/运行时间)。byEEMemoryWrite阻塞~30-40ms且不可重入，只能主上下文调用 */
void HWDG_SaveRunData(void)
{
    static tEERunParam s_tLastSaved;
    static bool        s_bLastValid = false;

    g_tBatPackCtrl.tEERun.wSocRef  = g_tBatPackInfo.wSocRef;
    g_tBatPackCtrl.tEERun.wSocShow = g_tBatPackInfo.wSocShow;

    /* TPL5010 的 WAKE 是周期性的，HWDG_Wake_ISR() 每个脉冲都置 g_bHwdgSaveReq，
       原来主循环跟着无条件写一次 EEPROM —— 同一固定地址、无磨损均衡，按周期长短
       几十天到几个月就能把 AT24C02 写穿；每次还阻塞 30~40ms 让主循环规律性卡顿。
       内容没变就不落盘。
       ⚠ Sleep_PowerDownWait() 入睡前那次存盘是另一个调用点、直接调 byEEMemoryWrite，
         不走本函数 —— 那一次无条件写是对的，不要照搬这里的比对。 */
    if (s_bLastValid && (0 == memcmp(&s_tLastSaved, &g_tBatPackCtrl.tEERun, EE_RUN_LEN)))
    {
        return;
    }

    byEEMemoryWrite(EE_RUN_ADDR, (uint8_t *)&g_tBatPackCtrl.tEERun, EE_RUN_LEN);
    s_tLastSaved = g_tBatPackCtrl.tEERun;
    s_bLastValid = true;
}

/* ---- 电平型唤醒源：一律做边沿判断，不能直接看电平 ----
   MEKeyO(PA8) / Charger_DET(PB2) / Load_DET(PB10) / CRG_WK(PA12) 四条网络的上拉
   (R58/R2/R54/R88)全接在常通的 U3V3 上，激励也都来自板外，休眠期间依然有效；
   但只要充电器一直插着、或负载一直挂着，对应脚就恒为低。原来直接轮询电平，
   第一次 __WFI() 返回(1ms 后)就 return true —— 表现就是「一进休眠立刻醒，
   总线上却什么都没有」，与当初 g_bWakeUart 那个误触发是同一类错。
   深休眠曾用 s_bCrgAtEntry 做过一次性基线，这里统一成连续边沿检测：
   每拍与上一拍比，只认「由无效变有效」；静态一直有效的不再触发，
   而拔掉再插上仍然能醒(一次性基线做不到这点)。 */
static uint8_t  s_byLvlPrev   = 0;   /* 上一拍的电平快照，1=有效(低) */
static uint16_t s_wBleLenPrev = 0;   /* 上一拍的 BLE 未处理字节数 */
static bool     s_bBlePend    = false;   /* BLE 已有新字节，等它静默 SLEEP_BLE_QUIET_MS 再醒 */
static uint64_t s_tsBleEvt    = 0;       /* BLE 最后一次出现新字节的时刻 */
#if EN_4GCOMM
static uint32_t s_dw4GRxPrev  = 0;       /* 上一拍的 USART1 累计收字节数 */
static bool     s_b4GPend     = false;   /* 已见 RI 或 4G 数据，等这一帧收完再醒 */
static bool     s_b4GData     = false;   /* 本次待定期间是否真的收到过字节 */
static uint64_t s_ts4GEvt     = 0;       /* 最近一次 RI 或新字节的时刻 */
#endif

static uint8_t Sleep_LevelRead(void)
{
    uint8_t v = 0;
    if (GPIO_ReadInputDataBit(WAKE_KEY_PORT,  WAKE_KEY_PIN)  == RESET) { v |= LVL_KEY;  }
    if (GPIO_ReadInputDataBit(WAKE_CHG_PORT,  WAKE_CHG_PIN)  == RESET) { v |= LVL_CHG;  }
    if (GPIO_ReadInputDataBit(WAKE_LOAD_PORT, WAKE_LOAD_PIN) == RESET) { v |= LVL_LOAD; }
    if (GPIO_ReadInputDataBit(WAKE_CRG_PORT,  WAKE_CRG_PIN)  == RESET) { v |= LVL_CRG;  }
    return v;
}

/* 返回「本拍新出现的有效位」，并把快照推进一拍。每次休眠只有一个判据
   函数在跑，不存在两个调用者互相吃掉边沿的问题。 */
static uint8_t Sleep_LevelEdge(void)
{
    uint8_t lvl  = Sleep_LevelRead();
    uint8_t edge = (uint8_t)(lvl & (uint8_t)(~s_byLvlPrev));
    s_byLvlPrev = lvl;
    return edge;
}

static bool Sleep_WakeEventCheck(void)
{
    uint8_t  edge = Sleep_LevelEdge();
    uint64_t now  = GetTick_ms();
    uint16_t wBleLen;

    /* 外部按键 EKEY (PA8) */
    if (edge & LVL_KEY) {
        g_byWakeSrc = WAKE_SRC_KEY;
        return true;
    }
    /* AFE GP3 中断 (PA7) EXTI7 下降沿 */
    if (g_bWakeAfe) {
        g_bWakeAfe = false;
        g_byWakeSrc = WAKE_SRC_AFE;
        return true;
    }
    /* 485#1 总线唤醒 (PC13) EXTI13 */
    if (g_bWake485) {
        g_bWake485 = false;
        g_byWakeSrc = WAKE_SRC_485_1;
        return true;
    }
    /* 485#2 总线唤醒 (PC14) EXTI14 */
    if (g_bWake485_2) {
        g_bWake485_2 = false;
        g_byWakeSrc = WAKE_SRC_485_2;
        return true;
    }
    /* 充电器接入 (PB2)：用 EXTI2 硬件下降沿，与深休眠一致，比 1ms 采样更可靠 */
    if (g_bWakeChg) {
        g_bWakeChg = false;
        g_byWakeSrc = WAKE_SRC_CHG;
        return true;
    }
    /* 负载接入 (PB10) */
    if (edge & LVL_LOAD) {
        g_byWakeSrc = WAKE_SRC_LOAD;
        return true;
    }
    /* 充电唤醒 CRG (PA12) */
    if (edge & LVL_CRG) {
        g_byWakeSrc = WAKE_SRC_CRG;
        return true;
    }
#if EN_4GCOMM
    /* 4G：PB12(RI) 下降沿，或 USART1 收到了字节 —— RI 在透传下拉不拉没有文档担保，两条都认。
       不立刻醒，而是等这一帧在 MSI 上收完：退出 LP 时 SetSysClockToPLL() 先改 APB 分频再等
       PLL 锁定，这段时间波特率不对，帧若跨在中间会被打坏，主站看到的就是「唤醒了但第一帧
       不应答」。USART1 是 9600，Sleep_LpEnter() 已按 MSI 缩放波特率(误差 -0.08%)，收得住。
       只见 RI、没见数据时最多等 SLEEP_G4_RI_WAIT_MS，之后来的数据在 PLL 上照常收。 */
    if (g_bWake4G) {
        g_bWake4G = false;
        s_b4GPend = true;
        s_ts4GEvt = now;
    }
    if (g_dw4GRxCnt != s_dw4GRxPrev) {
        s_dw4GRxPrev = g_dw4GRxCnt;
        s_b4GPend = true;
        s_b4GData = true;
        s_ts4GEvt = now;
    }
    if (s_b4GPend && ((now - s_ts4GEvt) >= (s_b4GData ? SLEEP_G4_QUIET_MS : SLEEP_G4_RI_WAIT_MS))) {
        g_byWakeSrc = WAKE_SRC_4G;
        return true;
    }
#endif
    /* BLE：片内控制器经 UART4 的 DMA 送来 HCI 数据即视为“有通信”。
       这里用轮询而不是 RXDNE 中断 —— BLE 收数走 DMA，若再开 RXDNE，DMA 与中断会抢着读 DAT，
       谁先谁后是竞态、唤醒不可靠；而 SysTick 休眠期间照常跑，WFI 每 1ms 返回一次，
       轮询的唤醒延迟 ≤1ms，足够。深休眠的 DeepSleep_WakeCheck 不含本条（按规格只认 485 与充电）。 */
    /* 同样要基线：ble_loop() 在休眠期间不跑、rx_out_pos 不前进，所以入睡时
       缓冲里若还有残留字节，get_unhdl_data_len() 会恒为非 0，
       直接判非 0 同样是「一进就醒」。改判长度是否发生变化。 */
    /* LP_SLEEP 下同样等数据收完再醒(原因同上面 4G)：长度一变先记下，静默 SLEEP_BLE_QUIET_MS 再放行，
       让 +CONN= 这类整条事件在 MSI 上收完。UART4 115200 按 MSI 缩放后误差 -0.79%，再叠加 MSI
       自身精度，常温够用，高低温边缘需台架确认。 */
    wBleLen = get_unhdl_data_len();
    if (wBleLen != s_wBleLenPrev) {
        s_wBleLenPrev = wBleLen;
        s_bBlePend = true;
        s_tsBleEvt = now;
    }
    if (s_bBlePend && ((now - s_tsBleEvt) >= SLEEP_BLE_QUIET_MS)) {
        g_byWakeSrc = WAKE_SRC_BLE;
        return true;
    }
    return false;
}

/* bDeep = true：深休眠(STOP2)只认充电 + 485，AFE 的 EXTI7 屏蔽，免得 AFE 告警把芯片空唤醒；
   浅休眠(bDeep = false)照旧打开 EXTI7。
   EXTI12 一条线只能接一个端口：深休眠给 PA12(CRG，4G 已断电)，浅休眠给 PB12(4G RI，4G 在线)。
   浅休眠里 CRG 本来就只走电平边沿轮询(Sleep_WakeEventCheck 不看 g_bWakeCrg)，让出去不影响它。 */
void Sleep_WakeupConfig(bool bDeep)
{
    EXTI_InitType EXTI_InitStructure;
    NVIC_InitType NVIC_InitStructure;

    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_AFIO | RCC_APB2_PERIPH_GPIOA
                          | RCC_APB2_PERIPH_GPIOB | RCC_APB2_PERIPH_GPIOC
                          | RCC_APB2_PERIPH_GPIOD, ENABLE);

    /* Clear any stale pending bits before re-mapping EXTI lines */
    EXTI_ClrITPendBit(WAKE_AFE_EXTI_LINE);
    EXTI_ClrITPendBit(WAKE_485_EXTI_LINE);
    EXTI_ClrITPendBit(WAKE_485_2_EXTI_LINE);
    EXTI_ClrITPendBit(WAKE_CHG_EXTI_LINE);
    EXTI_ClrITPendBit(WAKE_CRG_EXTI_LINE);

    /* 充电器接入 (PB2) -> EXTI2 下降沿（低有效=插入）。边沿触发天然免疫
       「充电器一直插着」造成的反复自唤醒，故深休眠里不再需要进入基线。 */
    GPIO_ConfigEXTILine(WAKE_CHG_PORT_SRC, WAKE_CHG_PIN_SRC);
    EXTI_InitStructure.EXTI_Line    = WAKE_CHG_EXTI_LINE;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_InitPeripheral(&EXTI_InitStructure);

    /* AFE GP3 (PA7) -> EXTI7 下降沿。深休眠屏蔽：规格只认充电 + 485 */
    GPIO_ConfigEXTILine(WAKE_AFE_PORT_SRC, WAKE_AFE_PIN_SRC);
    EXTI_InitStructure.EXTI_Line    = WAKE_AFE_EXTI_LINE;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
    EXTI_InitStructure.EXTI_LineCmd = bDeep ? DISABLE : ENABLE;
    EXTI_InitPeripheral(&EXTI_InitStructure);

    /* 485#1 唤醒 (PC13) -> EXTI13 上升沿 */
    GPIO_ConfigEXTILine(WAKE_485_PORT_SRC, WAKE_485_PIN_SRC);
    EXTI_InitStructure.EXTI_Line    = WAKE_485_EXTI_LINE;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_InitPeripheral(&EXTI_InitStructure);

    /* 485#2 唤醒 (PC14) -> EXTI14 上升沿 */
    GPIO_ConfigEXTILine(WAKE_485_2_PORT_SRC, WAKE_485_2_PIN_SRC);
    EXTI_InitStructure.EXTI_Line    = WAKE_485_2_EXTI_LINE;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_InitPeripheral(&EXTI_InitStructure);

    /* EXTI12 归属先定下来再映射，EXTI15_10_IRQHandler 据此把中断分派给 g_bWake4G / g_bWakeCrg。
       无 4G 时两种休眠都给 PA12，行为与原来完全一致。 */
#if EN_4GCOMM
    g_bExti12On4G = !bDeep;
#else
    g_bExti12On4G = false;
#endif

    /* 充电唤醒 CRG (PA12)：输入配置两种模式都要 —— 浅休眠的电平轮询也读它 */
    PortInit(WAKE_CRG_PORT, WAKE_CRG_PIN, GPIO_Mode_Input);
    if (g_bExti12On4G)
    {
        /* 4G RI (PB12) -> EXTI12 下降沿(低有效，外部上拉 R71 → U3V3)。浅休眠 4G 在线 */
        PortInit(WAKE_4G_PORT, WAKE_4G_PIN, GPIO_Mode_Input);
        GPIO_ConfigEXTILine(WAKE_4G_PORT_SRC, WAKE_4G_PIN_SRC);
    }
    else
    {
        /* CRG (PA12) -> EXTI12 下降沿(低有效，外部上拉 R88)。STOP2 下电平轮询不跑，必须靠中断唤醒 */
        GPIO_ConfigEXTILine(WAKE_CRG_PORT_SRC, WAKE_CRG_PIN_SRC);
    }
    /* WAKE_4G_EXTI_LINE 与 WAKE_CRG_EXTI_LINE 同为 EXTI_LINE12；与 485 共用 EXTI15_10 向量，下面 NVIC 已使能 */
    EXTI_InitStructure.EXTI_Line    = WAKE_CRG_EXTI_LINE;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_InitPeripheral(&EXTI_InitStructure);

    /* NVIC：EXTI9_5(AFE PA7) + EXTI15_10(485 PC13/PC14 + EXTI12：PA12 CRG / PB12 4G)。硬狗 WAKE 的 EXTI0 在 HWDG_Wake_Init 里已使能 */
    NVIC_InitStructure.NVIC_IRQChannel                   = EXTI9_5_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel                   = EXTI15_10_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel                   = EXTI2_IRQn;   /* 充电器 PB2 */
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/* 醒后立即关闭唤醒用的 EXTI 线：充电器 PB2(EXTI2)、AFE GP3 PA7(EXTI7)、EXTI12(PA12 CRG / PB12 4G RI)、
   485 光耦 PC13/PC14(EXTI13/14)。它们只在休眠期间有用；Sleep_WakeupConfig() 入睡时打开，原来醒后从不关 ——
   此后 485 总线上每个跳变都进一次 EXTI15_10 中断：正常运行时白占 CPU，更要命的是退出 LP RUN 的那几毫秒里，
   一帧长写参数帧的跳变会连续打断 SDK 的切换序列(见 time_config.c Clk_EnterLpRun 上方说明)。
   EXTI0(TPL5010 WAKE)不在此列，照常工作；下次入睡由 Sleep_WakeupConfig() 重新打开。 */
static void Sleep_WakeupDisable(void)
{
    static const uint32_t c_dwLines[] = { WAKE_CHG_EXTI_LINE, WAKE_AFE_EXTI_LINE, WAKE_CRG_EXTI_LINE,
                                          WAKE_485_EXTI_LINE, WAKE_485_2_EXTI_LINE };
    EXTI_InitType EXTI_InitStructure;
    uint8_t i;

    for (i = 0; i < (uint8_t)(sizeof(c_dwLines) / sizeof(c_dwLines[0])); i++)
    {
        EXTI_InitStructure.EXTI_Line    = c_dwLines[i];
        EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
        EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
        EXTI_InitStructure.EXTI_LineCmd = DISABLE;
        EXTI_InitPeripheral(&EXTI_InitStructure);
        EXTI_ClrITPendBit(c_dwLines[i]);
    }
}

void Sleep_PeripheralDisable(bool bDeep)
{
    /* 两路 485 休眠时都关闭，唤醒统一走光耦 → PC13/EXTI13、PC14/EXTI14。
       曾经保留 UART5 用 RXDNE 唤醒，但隔离收发器 U13 的 VDDL 在 M3V3 上，断轨后 RO
       不再驱动 PD2，浮空即被认成起始位 → 一入睡就自醒，而总线上并无帧。
       EXTI 通路的集电极上拉在常通的 U3V3 上，不依赖 M3V3，无此问题。 */
    /* 关串口时钟前先给发送收尾。若此刻正在发(如 LogMemorySendPoll 分批发日志，它不刷新 6 秒总线闸门)，
       TXDE 中断一直有效；时钟关掉后中断处理读不到、也清不掉标志，会反复进中断，主循环和 TPL5010 的
       WAKE 中断都轮不到执行，表现同样是「宕机到硬件狗复位」。方向脚回接收，未发完的内容作废。 */
    USART_ConfigInt(USART485, USART_INT_TXDE, DISABLE);
    USART_ConfigInt(USART485, USART_INT_TXC,  DISABLE);
    GPIO_ResetBits(UARTTxRxm_PORT, UARTTxRxm_PIN);
    g_sMainRtxMsg.w_index = 0;  g_sMainRtxMsg.w_num = 0;
    USART_ConfigInt(UART, USART_INT_TXDE, DISABLE);
    USART_ConfigInt(UART, USART_INT_TXC,  DISABLE);
    GPIO_ResetBits(RS485_2_DE_PORT, RS485_2_DE_PIN);
    g_sUartRtxMsg.w_index = 0;  g_sUartRtxMsg.w_num = 0;

    USART_Enable(USART485, DISABLE);
    RCC_EnableAPB1PeriphClk(USART485_CLK, DISABLE);
    USART_Enable(UART, DISABLE);
    RCC_EnableAPB2PeriphClk(UART_CLK, DISABLE);   /* 注意：UART5 在 APB2，USART3 在 APB1 */

    /* UART4(BLE HCI)保持使能：本芯片的 BLE 射频集成在片内、吃常通的 U3V3，休眠期间控制器
       照常广播；UART4 是主机与片内控制器之间的内部 HCI 链路（app_uart.h 里那套 PB14/PB15
       的 GPIO 配置在 QFN64 上落不到焊盘，是外挂方案的残留，不影响内部链路）。
       关掉它只会让主机听不见、并不省射频那部分电，反而使蓝牙无法唤醒。 */

    /* 新板无 CAN，原 CAN_DeInit 已移除 */

    /* Disable ADC */
    ADC_Enable(ADC, DISABLE);
    RCC_EnableAHBPeriphClk(RCC_AHB_PERIPH_ADC, DISABLE);

    /* Disable TIM1 */
    TIM_ConfigInt(TIM1, TIM_INT_UPDATE, DISABLE);
    TIM_Enable(TIM1, DISABLE);
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_TIM1, DISABLE);

    /* TIM2 原为 SIF 专用，SIF 已移除，无需开关 */

    DVC1124_Sleep();

#if EN_4GCOMM
    /* 只有深休眠给 4G 断电。浅休眠 12V 不断、4G 保持在线，靠 PB12(RI)/USART1 收字节唤醒，
       USART1 也不能停 —— LP_SLEEP 期间它按 MSI 缩放过的波特率照常收数。 */
    if (bDeep)
    {
        Comm4G_SleepDisable();   /* 断 PC2 高边给 4G 断电 + 停 USART1 */
    }
#endif

    /* 断 3V3(PC15) 与 5V(PA1)；12V 总闸 PC3 仅深休眠由 Sleep_PowerDownWait() 在其后断，
       断电顺序严格与上电反序：下游先断、主使能最后。 */
    Sleep_GpioQuiesce(bDeep);   /* 熄灯必须在断轨之前，且在 DVC1124_Sleep() 之后 */
    GPIO_SetBits(M3V3_CTRL_PORT, M3V3_CTRL_PIN);
    GPIO_ResetBits(M5V_CTRL_PORT, M5V_CTRL_PIN);
		Delay_ms(1);
}

void Sleep_PeripheralRestore(bool bDeep)
{
    /* Clear all wake-up EXTI pending bits from the sleep wake event */
    EXTI_ClrITPendBit(WAKE_485_EXTI_LINE);
    EXTI_ClrITPendBit(WAKE_CHG_EXTI_LINE);
    EXTI_ClrITPendBit(WAKE_485_2_EXTI_LINE);
    EXTI_ClrITPendBit(WAKE_CRG_EXTI_LINE);

    /* Power up sequence: 5V first, then 3.3V */
    GPIO_SetBits(M5V_CTRL_PORT, M5V_CTRL_PIN);
    Delay_ms(5);
    GPIO_ResetBits(M3V3_CTRL_PORT, M3V3_CTRL_PIN);
    Delay_ms(5);

    /* ⚠ 必须在这里：电轨已回来，而下面 DVC1124_WakeUp() 要走 AFE 的 I2C。
       引脚若还停在熄灯时的低电平，AFE 事务全部失败 —— 表现就是「唤醒后 AFE 通信故障」。 */
    Sleep_GpioRestore();

    /* Re-enable TIM1 */
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_TIM1, ENABLE);
    TIM_Enable(TIM1, ENABLE);
    //TIM_ConfigInt(TIM1, TIM_INT_UPDATE, ENABLE);

    /* TIM2 原为 SIF 专用，已移除 */

    /* Re-enable ADC */
    RCC_EnableAHBPeriphClk(RCC_AHB_PERIPH_ADC, ENABLE);
    ADC_Enable(ADC, ENABLE);

    /* 新板无 CAN */

    /* UART4(BLE HCI) 休眠期间未关，此处无需重开 —— 见 Sleep_PeripheralDisable 的说明 */

    /* 两路 485 对称重开。不需要重跑串口初始化：门控 APB 时钟不复位外设寄存器
       (那是 RCC_EnableAPBxPeriphReset 的事)，波特率/帧格式都还在。
       PC12(485#2 TX)由 Sleep_GpioRestore() 已复原成 AF，PD2(RX)全程是输入、未被动过。 */
    RCC_EnableAPB1PeriphClk(USART485_CLK, ENABLE);
    USART_Enable(USART485, ENABLE);
    RCC_EnableAPB2PeriphClk(UART_CLK, ENABLE);
    USART_Enable(UART, ENABLE);
    /* 入睡若掐断了一次发送：发送路径关掉的 RXDNE 要到 TXC 才重开，这里补开，否则醒后 485 接收一直是关的 */
    USART_ConfigInt(USART485, USART_INT_RXDNE, ENABLE);
    USART_ConfigInt(UART, USART_INT_RXDNE, ENABLE);

    /* M3V3 上电瞬间 U4/U13 的 RO 有一段电平不定期，若落进已使能的 UART 会在 rbuf
       头部留半个字节，把主站唤醒后的第一帧顶偏、CRC 失败 —— 主站看到的仍是
       「唤醒了但不应答」。此处把两路接收缓冲清掉。 */
    g_sMainRtxMsg.r_index = 0;  g_sMainRtxMsg.Timeout_ms = 0;   /* 485#1 */
    g_sUartRtxMsg.r_index = 0;  g_sUartRtxMsg.Timeout_ms = 0;   /* 485#2 */

    /* Re-init BLE GPIO（AFE 中断已改 PA7/EXTI7，由 Sleep_WakeupConfig 配置） */
    app_io_init();

    /* AFE 从休眠唤回并整套重配 —— 见 DVC1124_WakeRestore() 内说明。
       原先这里是 DVC1124_WakeUp()，它从第一行 AFE_RST() 起全是 I2C 事务，而 AFE 在
       CST=0x0E 下根本不应答，整条链失败 → u1AfeCommFlg 置位，就是「唤醒后 AFE 通信故障」。
       中间试过只发总线唤醒电平、不重配：通信是回来了，但温度恒为 215℃ —— 台架证明
       AFE 的配置不保留，必须重配。 */
    /* 重新点火：深休眠入口把 PA2 撤了、AFE 已整个断电，这里拉高才会重新上电。
       浅休眠 PA2 本来就是高，重复置位无害。DVC1124_WakeRestore() 在 DVC1124_Init() 之前
       有 300ms 延时，足够 AFE 上电稳定、熔丝修调值装载。 */
    GPIO_SetBits(AFE_MCUIO_PORT, AFE_MCUIO_PIN);
    DVC1124_WakeRestore();

    /* Recalibrate SOC from OCV after wake-up (coulomb counter was stopped) */
    CurDriftCalib_Init();
    SOC_WakeupCalibrate();

#if EN_4GCOMM
    /* 只有深休眠断过 4G。浅休眠模组一直在线，这里若照样走 G4_PWR_ON 补 PWRKEY 脉冲，
       对正在运行的模组等于长按关机。 */
    if (bDeep)
    {
        Comm4G_SleepRestore();   /* 4G 重新供电 + 补 PWRKEY 脉冲 */
    }
#else
    (void)bDeep;
#endif

    g_bSleepActive = false;
}

/* ---- 休眠期间把「朝 M3V3 / VDD_EXT 域器件」的输出脚驱低 ----
   M3V3 不是从 M12V 派生，而是 U3V3 经 Q5(S9012 PNP，PC15 控制) 开出来的 —— 关断后源侧
   仍挂着常通的 3.3V，只靠 Q5 截止拦着，任何注入都会把整条轨抬起来。而四只 I2C 上拉
   (R41/R42/R43/R45) 与两颗隔离 485 收发器 U4/U13 的 VDDL 全在 M3V3 上。
   最强的一条是 PA9(MSCL)→R43(4.7k)→M3V3：软件 I2C 的 SCL 是推挽输出且停在高，
   连二极管压降都没有，约 0.7mA 直接把 M3V3 顶到 2~3V，休眠功耗根本降不下来。
   驱低而不是置高阻：上拉已随 M3V3 掉电，驱低不产生任何电流，且电平确定、无浮空串扰。
   调用点在 Sleep_PeripheralDisable() 断轨之前 —— 那时 DVC1124_Sleep() 已经用完 I2C。 */
static void Sleep_GpioQuiesce(bool bDeep)
{
    /* EEPROM 软 I2C：PA9=SCL / PA10=SDA */
    PortInit(GPIOA, GPIO_PIN_9,  GPIO_Mode_Out_PP); GPIO_ResetBits(GPIOA, GPIO_PIN_9);
    PortInit(GPIOA, GPIO_PIN_10, GPIO_Mode_Out_PP); GPIO_ResetBits(GPIOA, GPIO_PIN_10);
    /* AFE 软 I2C：PB8=SCL / PB9=SDA —— 高阻，不要驱低。
       原来驱低并注释成「无害」，是错的：SDA 被长时间按在低电平，对 AFE 就是总线上一直
       有动静(DVC1124.h 对 CST 的说明里 0001 正是「从休眠被 I2C 通信唤醒」)，AFE 会被
       反复叫醒、一直没真正睡着 —— 既多耗电，配置也保不住(唤醒后温度曾恒为 215℃)。
       也不能改成驱高：上拉 R41/R42 接在 M3V3 上，驱高会经上拉倒灌进已断电的 M3V3，
       那正是本函数要修的问题。只能高阻：不灌电流，也不主动干扰 AFE。
       下面 EEPROM 的 PA9/PA10 保持驱低不动 —— 最强的倒灌路径是 PA9→R43(4.7k)→M3V3。 */
    PortInit(GPIOB, GPIO_PIN_8,  GPIO_Mode_Analog);   /* 用模拟而非浮空输入：关掉数字输入缓冲，引脚飘到中间电平也不产生穿通电流 */
    PortInit(GPIOB, GPIO_PIN_9,  GPIO_Mode_Analog);
    /* SPI Flash：PD4=CS / PB3=SCK / PB5=MOSI 驱低；PB4=MISO 在下面随接收脚一起改模拟 */
    PortInit(GPIOD, GPIO_PIN_4,  GPIO_Mode_Out_PP); GPIO_ResetBits(GPIOD, GPIO_PIN_4);
    PortInit(GPIOB, GPIO_PIN_3,  GPIO_Mode_Out_PP); GPIO_ResetBits(GPIOB, GPIO_PIN_3);
    PortInit(GPIOB, GPIO_PIN_5,  GPIO_Mode_Out_PP); GPIO_ResetBits(GPIOB, GPIO_PIN_5);
    /* 两路 485 的 TX：USART_Enable(DISABLE) 不改 GPIO，仍停在 AF 推挽、空闲高，
       照样经 U4/U13 的 DI 脚灌 VDDL(=M3V3) */
    PortInit(GPIOC, GPIO_PIN_10, GPIO_Mode_Out_PP); GPIO_ResetBits(GPIOC, GPIO_PIN_10);
    PortInit(GPIOC, GPIO_PIN_12, GPIO_Mode_Out_PP); GPIO_ResetBits(GPIOC, GPIO_PIN_12);
    /* 接收脚改模拟：485#1 RX(PC11)、485#2 RX(PD2) 运行时都开着内部上拉，休眠时对面的
       收发器 U4/U13 已断电，上拉会经对方 ESD 二极管往死轨里灌电流；SPI MISO(PB4)
       对面 Flash 也断电、为浮空输入。模拟模式既去掉上拉又关掉输入缓冲。唤醒时 Sleep_GpioRestore()
       按原始初始化还原。 */
    PortInit(USART485_GPIO, USART485_RxPin, GPIO_Mode_Analog);
    PortInit(UART_RxPort,   UART_RxPin,     GPIO_Mode_Analog);
    PortInit(GPIOB,         GPIO_PIN_4,     GPIO_Mode_Analog);
    /* 4G 的 TX(PB6)/RX(PB7)：只有深休眠(4G 已断电)才处理 —— TX 空闲高会经 QA78 基极的
       R129(4.7k) 灌 VDD_EXT(4G 模组 IO 轨)，RX 的内部上拉同样经对方 ESD 往死轨里灌电流；
       唤醒时由 Comm4G_SleepRestore() 里的 Comm4G_UartInit() 还原。
       浅休眠 4G 在线：TX 必须保持 AF 空闲高(驱低 = 给模组发 break)，RX 必须保持 AF + 上拉
       (改模拟就收不到数据)，都不能动。 */
#if EN_4GCOMM
    if (bDeep)
#else
    (void)bDeep;
#endif
    {
        PortInit(GPIOB, GPIO_PIN_6, GPIO_Mode_Out_PP); GPIO_ResetBits(GPIOB, GPIO_PIN_6);
        PortInit(GPIOB, GPIO_PIN_7, GPIO_Mode_Analog);
    }
    /* 熄灭运行指示灯：PB13 是 D15 的阴极，阳极经 R39(47k) 接常通的 U3V3，置高即灭。
       休眠期间主循环停在 WFI，LedBlink 不会再把它点回来；唤醒后由 10ms 任务自然恢复。 */
    GPIO_SetBits(LED_PORT, LED_PIN);
    /* 关掉三只驱动管的基极驱动。蜂鸣器：PA11 → R50(1kΩ) → QA1(MMBT5551) 基极，蜂鸣器本体吃 M5V。
       深休眠由欠压触发 = 3 级故障，System_operation() 每 300ms 翻转一次 PA11，入睡时有一半概率
       停在高电平；STOP2 保持 GPIO，于是整夜 (3.3−0.7)/1kΩ ≈ 2.6mA 灌进基极 —— M5V 已断所以不响，
       电却一直在耗，与实测深休眠约 3mA 吻合。FSEN(PA3) 会被加热丝检测置高后留在高电平，
       HTCTRL(PC5) 同理一并拉低。唤醒后由 System_operation() / Heating_Ctr() 按当前状态重新驱动。 */
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
    GPIO_ResetBits(HEAT_PORT, HEAT_HTCTRL_PIN);
    GPIO_ResetBits(FSEN_PORT, HEAT_FSEN_PIN);
}

/* 唤醒后复原上面驱低的脚。直接重设引脚而不去调 AFE_Iicinit() —— 后者含 303ms 阻塞。
   (无关的另一条：AX24_SI2CInit() 只是 SI2C_Init() 的薄封装，并不阻塞。)
   这里设的模式/上下拉/压摆率与 SI2C_Init() 一致，只是驱动电流 4mA 对 2mA；
   且 SI2C_Start() 每次事务开头都会重设 SDA 的 MODE/POTYPE，不依赖此处的初始配置。
   ⚠ 调用点必须在 Sleep_PeripheralRestore() 的电轨恢复之后、DVC1124_WakeRestore() 之前：
     后者要走 AFE 的 I2C，引脚若还停在低电平，AFE 事务全部失败。 */
static void Sleep_GpioRestore(void)
{
    GPIO_InitType io;

    /* 两条软 I2C：SCL 推挽、SDA 开漏，均置高（与 SI2C_Init 的设定一致） */
    PortInit(GPIOA, GPIO_PIN_9,  GPIO_Mode_Out_PP); GPIO_SetBits(GPIOA, GPIO_PIN_9);
    PortInit(GPIOA, GPIO_PIN_10, GPIO_Mode_Out_OD); GPIO_SetBits(GPIOA, GPIO_PIN_10);
    PortInit(GPIOB, GPIO_PIN_8,  GPIO_Mode_Out_PP); GPIO_SetBits(GPIOB, GPIO_PIN_8);
    PortInit(GPIOB, GPIO_PIN_9,  GPIO_Mode_Out_OD); GPIO_SetBits(GPIOB, GPIO_PIN_9);

    /* SPI Flash：CS 推挽置高(片选无效)，SCK/MOSI 回 AF（照 spi_flash.c 的原设定：
       SCK/MISO=GPIO_AF1_SPI1，MOSI=GPIO_AF0_SPI1） */
    PortInit(GPIOD, GPIO_PIN_4, GPIO_Mode_Out_PP); GPIO_SetBits(GPIOD, GPIO_PIN_4);
    GPIO_InitStruct(&io);
    io.GPIO_Mode      = GPIO_Mode_AF_PP;
    io.GPIO_Pull      = GPIO_No_Pull;
    io.Pin            = GPIO_PIN_3 | GPIO_PIN_4;   /* SCK + MISO，同 spi_flash.c 原配(AF1、无上下拉) */
    io.GPIO_Alternate = GPIO_AF1_SPI1;
    GPIO_InitPeripheral(GPIOB, &io);
    io.Pin            = GPIO_PIN_5;
    io.GPIO_Alternate = GPIO_AF0_SPI1;
    GPIO_InitPeripheral(GPIOB, &io);

    /* 两路 485 的 TX 回 AF 推挽 */
    io.GPIO_Mode      = GPIO_Mode_AF_PP;
    io.Pin            = USART485_TxPin;
    io.GPIO_Alternate = USART485_Tx_GPIO_AF;
    GPIO_InitPeripheral(USART485_GPIO, &io);
    io.Pin            = UART_TxPin;
    io.GPIO_Alternate = UART_Tx_GPIO_AF;
    GPIO_InitPeripheral(UART_TxPort, &io);

    /* 两路 485 的 RX 回 AF 推挽 + 上拉(照 Usart_Com.c 原配：RX 继承 TX 的 AF_PP，另开上拉) */
    io.GPIO_Mode      = GPIO_Mode_AF_PP;
    io.GPIO_Pull      = GPIO_Pull_Up;
    io.Pin            = USART485_RxPin;
    io.GPIO_Alternate = USART485_Rx_GPIO_AF;
    GPIO_InitPeripheral(USART485_GPIO, &io);
    io.Pin            = UART_RxPin;
    io.GPIO_Alternate = UART_Rx_GPIO_AF;
    GPIO_InitPeripheral(UART_RxPort, &io);

    /* PB6/PB7(4G)：深休眠由 Comm4G_SleepRestore() 里的 Comm4G_UartInit() 还原；浅休眠 4G 在线，这两脚根本没动过 */
}

/* 4G 通信窗口是否结束：深休眠心跳自醒后、浅休眠被 4G(PB12/USART1)唤醒后共用。
   计时基准取「透传就绪时刻」与「最后收帧时刻」中较晚的一个：
     前者保证不会在模块开机/注册途中被误判为完成（G4_BOOT_WAIT_MS 就有 5 秒）；
     后者保证服务器多帧交互时不会中途回睡。
   本固件的 4G 是纯 Modbus 透传从机、自己不主动上报，所以就绪后要空等一个窗口
   让服务器来问，而不是等自己发完。 */
static bool SleepG4ReportDone(uint64_t tsWake)
{
#if EN_4GCOMM
    static bool     s_bPassSeen = false;
    static uint64_t s_tsPass    = 0;
    uint64_t now = GetTick_ms();

    if (now - tsWake >= DEEP_G4_MAX_AWAKE_MS) { s_bPassSeen = false; return true; }  /* 兜底 */
    if (!Comm4G_IsPassthru()) { s_bPassSeen = false; return false; }   /* 还在开机/注册 */
    /* 透传就绪那一刻起算。s_tsPass 早于本次唤醒，说明是上一个窗口的残留(窗口被充放电打断时
       走不到下面的清零)，按新窗口重新起算，否则刚醒就会被判「通信完成」。 */
    if (!s_bPassSeen || (s_tsPass < tsWake)) { s_bPassSeen = true; s_tsPass = now; }
    {
        uint64_t tsLast = (g_u64Last4GRxMs > s_tsPass) ? g_u64Last4GRxMs : s_tsPass;
        if (now - tsLast < DEEP_G4_IDLE_MS) { return false; }
    }
    s_bPassSeen = false;
    return true;
#else
    (void)tsWake;
    return true;    /* 无 4G 时心跳唤醒无事可做，立刻回睡 */
#endif
}

/* STOP2 唤醒后补上它不保持的外设(数据手册：STOP2 只保 CPU 寄存器、GPIO、SRAM、
   SPI/USART/UART/I2C、WWDG)。必须在 Clk_RestoreAfterStop2() 之后调 —— 下面几个函数都用
   Delay_ms/GetTick_ms。SPI Flash、两路 485、USART1(4G) 的寄存器都在，不必重配；
   TIM1 全工程从未配置(SIF 遗留)，不用管。 */
static void Sleep_Stop2Reinit(void)
{
    ADC_Initial();      /* ADC 寄存器不保持：去初始化 + 初始化 + 校准 */
    g_byStop2Stage = STOP2_STAGE_ADC;
    app_uart_init();    /* UART4 寄存器虽保持，但 RX 走的 DMA 不保持，整套重来并清 rx_out_pos */
    g_byStop2Stage = STOP2_STAGE_UART4;
    cfg_ble();          /* BLE 核不在保持清单，重新握手；限时 BLE_CFG_TIMEOUT_MS(2s)，超时置
                           g_bBleInitOk=false。若实测总是超时，说明 BLE 核在 STOP2 掉电且无复位脚
                           可用(app_reset_ble 驱动的 PC6 在 QFN64 上不存在)，再议软复位兜底。 */
    (void)ble_set_adv(true);   /* 入睡前关了广播，必须显式重开：cfg_pos 已到尾，cfg_ble() 不会重发 ADVEN=1 */
    g_byStop2Stage = STOP2_STAGE_DONE;
}

/* ---- 浅休眠 LP_SLEEP 的时钟切换 + 串口波特率跟随 ----
   Clk_EnterLpRun() 把时钟切到 MSI 4MHz，PCLK2 由 54MHz 变成 4MHz；而 UART4(BLE)与 USART1(4G)
   的 BRCF 是按 54MHz 算的，不跟着改，LP_SLEEP 期间 BLE/4G 收到的全是乱码(差 13.5 倍)。
   这里按新旧 PCLK2 之比缩放 BRCF(12.4 定点分频值，四舍五入)；退出时把原值原样写回，
   不做反向缩放，免得舍入误差累积。缩放结果：USART1 9600 → 9592bps(-0.08%)，
   UART4 115200 → 114286bps(-0.79%)。UART4 即 ble/app_uart.h 里的 USARTy(Port.c 不包含
   该头文件，免得宏冲突)。两路 485 休眠时已关，BRCF 不动，回到 PLL 后原值即对。 */
static uint16_t s_wBrcfBle = 0;
#if EN_4GCOMM
static uint16_t s_wBrcf4G  = 0;
#endif

static uint16_t Sleep_BrcfScale(uint16_t wBrcf, uint32_t dwFrom, uint32_t dwTo)
{
    return (uint16_t)((((uint64_t)wBrcf * dwTo) + (dwFrom / 2u)) / dwFrom);
}

static void Sleep_LpEnter(void)
{
    RCC_ClocksType l_tClk;
    uint32_t       l_dwRun;

    RCC_GetClocksFreqValue(&l_tClk);
    l_dwRun    = l_tClk.Pclk2Freq;
    s_wBrcfBle = (uint16_t)UART4->BRCF;
#if EN_4GCOMM
    s_wBrcf4G  = (uint16_t)USART1->BRCF;
#endif

    Clk_EnterLpRun();                 /* MSI 4MHz + LP RUN，SysTick 已重配为 1ms */

    RCC_GetClocksFreqValue(&l_tClk);
    UART4->BRCF  = Sleep_BrcfScale(s_wBrcfBle, l_dwRun, l_tClk.Pclk2Freq);
#if EN_4GCOMM
    USART1->BRCF = Sleep_BrcfScale(s_wBrcf4G,  l_dwRun, l_tClk.Pclk2Freq);
#endif
}

static void Sleep_LpExit(void)
{
    Clk_ExitLpRun();                  /* 退 LP RUN → PLL 108MHz，SysTick 1ms */
    UART4->BRCF  = s_wBrcfBle;
#if EN_4GCOMM
    USART1->BRCF = s_wBrcf4G;
#endif
}

/* ---- 休眠内核：断电 → 等唤醒 → 恢复。深浅休眠共用 ----
   两者差在「断哪些电」「入睡条件」与「等待方式」：
     浅休眠：LP_SLEEP(官方 PWR/LP_SLEEP 例程)，MSI 4MHz，SysTick 按 MSI 重配仍为 1ms；
             断 5V/3V3，12V 不断、4G 保持在线；无心跳，靠 PB12/USART1/485/BLE/充放电/按键等唤醒。
     深休眠：STOP2(SysTick 冻结，按 TPL5010 脉冲计时)；12V 与 4G 一并断。
   合并于此是为了避免两处各写一遍后漂移 —— 之前「先恢复外设再复原引脚」导致
   DVC1124_WakeUp() 拿不到 I2C、唤醒后报 AFE 通信故障，就是这么来的。
     pfnWake   : 唤醒判据（浅休眠用 Sleep_WakeEventCheck，深休眠用 DeepSleep_WakeCheck）
     dwHeartMs : 无外部唤醒时主动醒来做 4G 通信的周期，仅深休眠使用
     bStop2    : true = 深休眠进 STOP2；false = 浅休眠进 LP_SLEEP
   返回 true 表示本次是心跳到点自醒，false 表示被外部事件唤醒(是谁见 g_byWakeSrc)。 */
static bool Sleep_PowerDownWait(bool (*pfnWake)(void), uint32_t dwHeartMs, bool bStop2)
{
    static uint16_t s_wWdtCnt = 0;
    bool     bSelfWake = false;

    byEEMemoryWrite(EE_RUN_ADDR, (uint8_t *)&g_tBatPackCtrl.tEERun, EE_RUN_LEN);
    Sleep_WakeupConfig(bStop2);
    if (bStop2)
    {
        (void)ble_set_adv(false);   /* 深休眠关广播：BLE 核吃常通电，不关就整夜 100ms 广播；浅休眠要靠蓝牙唤醒，不关 */
    }
    Sleep_PeripheralDisable(bStop2);   /* 含 DVC1124_Sleep()、(深休眠)4G 断电、Sleep_GpioQuiesce()、断 3V3/5V */

    /* 断 12V 总闸只在深休眠：PC3 低 → Q3(PMOS) 截止 → SP0M18 停。MCU 自己的 U3V3 走
       BV+→Q7→U12V→D25→U8 那条常通涓流，不受影响，所以下面这段代码跑得到。
       浅休眠 12V 不断：4G 模组吃 12V 高边(PC2)，要保持在线等服务器来数据。 */
    if (bStop2)
    {
        GPIO_ResetBits(PWR_LATCH_PORT, PWR_LATCH_PIN);
    }

    /* 等一小会儿让 12V/5V/3V3 泄放到位，再取基线与清中断标志：
       断电过程本身产生的边沿不会被当成唤醒事件。 */
    Delay_ms(10);

    /* 浅休眠在清标志、取基线之前切到 LP RUN(MSI)：切时钟瞬间串口可能收进一两个乱码字节、
       引脚可能有毛刺，放在基线之前就不会被当成唤醒事件 */
    if (!bStop2)
    {
        Sleep_LpEnter();
    }

    g_bWake485   = false;
    g_bWake485_2 = false;
    g_bWakeAfe   = false;
    g_bWakeChg   = false;
    g_bWakeCrg   = false;
    s_wWdtCnt    = 0;
    g_byWakeSrc   = WAKE_SRC_NONE;
    s_byLvlPrev   = Sleep_LevelRead();      /* 电平型唤醒源的基线：静态一直有效的不算唤醒 */
    g_byWakeLvlBase = s_byLvlPrev;          /* 同一份基线留给外部看：非 0 = 有检测脚入睡时就是有效电平 */
    s_wBleLenPrev = get_unhdl_data_len();   /* 同上，残留字节不算新数据 */
    s_bBlePend    = false;
    g_bWake4G     = false;
#if EN_4GCOMM
    s_dw4GRxPrev  = g_dw4GRxCnt;            /* 同上，入睡前收到的 4G 字节不算 */
    s_b4GPend     = false;
    s_b4GData     = false;
#endif

#if SLEEP_DBG_KEEP
    DBG_ConfigPeriph(DBG_STOP | DBG_SLEEP, ENABLE);   /* 调试用：保持 SWD 连接。测功耗与量产必须关 */
#endif

    if (!bStop2)
    {
        /* ---- 浅休眠：LP_SLEEP 模式(官方 PWR/LP_SLEEP 例程) ----
           上面 Sleep_LpEnter() 已进 LP RUN(MSI 4MHz、低功耗调压器、PLL/HSE 关)，这里的
           PWR_EnterSLEEPMode() 停 CPU 即为 LP_SLEEP(例程 = PWR_EnterLowPowerRunMode +
           PWR_EnterSLEEPMode，拆开是为了中间重配 SysTick 与串口波特率)。外设照跑：SysTick 已按
           MSI 重配为 1ms，每拍叫醒一次做电平轮询；UART4/USART1 波特率已按 MSI 缩放，BLE/4G
           数据照收；EXTI 照常。例程实测 LP_SLEEP 约 198µA，对比 SLEEP@108MHz 的 4.7~7.8mA。
           没有心跳：4G 在线，服务器来数据时由 PB12(RI) 或 USART1 收到字节唤醒。 */
        for (;;)
        {
            PWR_EnterSLEEPMode(SLEEP_OFF_EXIT, PWR_SLEEPENTRY_WFI);
            if (pfnWake()) { break; }
            /* 喂狗主要靠 TPL5010 的 WAKE 中断(EXTI0→HWDG_Wake_ISR)，此处按 SysTick 再兜一道。
               HWDG_Feed() 里的 Delay_us(300) 是按 108MHz 标定的空循环，MSI 下约 8ms，无害
               (STOP2 路径的 WAKE 中断里早已如此) */
            if (++s_wWdtCnt >= 1500) { s_wWdtCnt = 0; HWDG_Feed(); }
        }
        Sleep_WakeupDisable();   /* 已决定醒来：先关唤醒 EXTI，别让 485 跳变在退出 LP RUN 时连续打断 */
        Sleep_LpExit();   /* 退 LP RUN → PLL 108MHz → SysTick 1ms → 串口波特率原值写回 */
    }
    else
    {
        /* ---- 深休眠：STOP2 模式(官方 PWR/STOP2 例程，数据手册 IDD_STOP2 典型 3µA) ----
           MR 与 HSE/HSI/MSI/PLL 全关；CPU 寄存器、全部 GPIO、SPI/USART/UART/I2C 保持；
           DMA/ADC/BLE 不保持(醒后由 Sleep_Stop2Reinit 补)。任一 EXTI 唤醒，醒来跑在 MSI 上。
           SysTick 在 STOP2 里停、Tick_ms 冻结，所以心跳改数 TPL5010 的 WAKE：它每个周期都会把
           芯片叫醒喂狗(HWDG_Wake_ISR 里计数)。周期由 Deep_Sleep 保证已经实测到(非 0)。 */
        uint32_t dwPeriod = (0u != g_dwHwdgPeriodMs) ? g_dwHwdgPeriodMs : HWDG_PERIOD_DEFAULT_MS;   /* 防除零 */
        uint32_t dwTarget = (dwHeartMs + dwPeriod - 1u) / dwPeriod;

        RCC_EnableAPB1PeriphClk(RCC_APB1_PERIPH_PWR, ENABLE);   /* 写 PWR 寄存器需要；不依赖 app_io_init 顺带打开 */
        /* SLEEPONEXIT 若被置位，唤醒中断返回后内核会直接回睡，线程里永远看不到唤醒标志 —— 显式清掉 */
        SCB->SCR &= (uint32_t)~((uint32_t)SCB_SCR_SLEEPONEXIT);
        g_dwHwdgWakeCnt = 0;
        g_bStop2Active  = true;
        g_byStop2Stage  = STOP2_STAGE_WAIT;
        for (;;)
        {
            /* SRAM1、SRAM2 都保持：官方例程只保 SRAM1，而当前 RW+ZI+栈虽在 SRAM1(24K)内，
               链接器 IRAM 却允许到 32K，一旦增长就会落进不保持的 SRAM2 静默损坏。 */
            PWR_EnterSTOP2Mode(PWR_STOPENTRY_WFI, PWR_CTRL3_RAM1RET | PWR_CTRL3_RAM2RET);
            /* ⚠ 此处跑在 MSI 上、Tick 冻结：只看标志、读 GPIO，不许调任何依赖 SysTick 的函数(Delay_ms 等) */
            if (pfnWake()) { break; }
            if (g_dwHwdgWakeCnt >= dwTarget) { bSelfWake = true; g_byWakeSrc = WAKE_SRC_HEART; break; }
        }
        g_bStop2Active = false;
        g_byStop2Stage = STOP2_STAGE_WOKE;
        Sleep_WakeupDisable();                                     /* 同上：先关唤醒 EXTI，再恢复时钟 */

        Clk_RestoreAfterStop2();                                   /* 切回 PLL 108MHz 并重配 SysTick，之后 Delay_ms 才可用 */
        g_byStop2Stage = STOP2_STAGE_CLOCK;
        Tick_AdvanceMs((uint64_t)g_dwHwdgWakeCnt * dwPeriod);      /* 补回睡掉的时长，误差 < 1 个看门狗周期 */
    }

    if (bStop2)
    {
        GPIO_SetBits(PWR_LATCH_PORT, PWR_LATCH_PIN);   /* 12V 回来 */
        Delay_ms(10);                                  /* 等 SP0M18 软启动 */
        g_byStop2Stage = STOP2_STAGE_TICK;             /* 走到这里 = SysTick 在走，Delay_ms 没死等 */
    }
    Sleep_PeripheralRestore(bStop2);               /* 内含 Sleep_GpioRestore()，在 DVC1124_WakeRestore() 之前 */
    if (bStop2)
    {
        g_byStop2Stage = STOP2_STAGE_PERIPH;
        Sleep_Stop2Reinit();                       /* STOP2 不保持的 ADC / DMA / BLE */
    }
    else
    {
        /* LP RUN 入口的 RCC_DeInit() 复位了 CFG2：ADC_RCC_Configuration() 设的 ADC1M 时钟
           (HSE/8)已丢，重跑一遍初始化 + 校准。DMA、BLE、广播在 LP_SLEEP 期间一直在跑，不用动。 */
        ADC_Initial();
    }

    /* 退出休眠一律回到正常模式。eDiagMode 在 tBatPackCtrl 里与 tEERun/tEESpec 并列、不落盘，
       而休眠并不复位 MCU，所以它会原样带过来：eBasicDiag 会让 Current_Acquisition 把
       eCtrlMode 置成 eBmDiag（MosCtrl 直接 return，MOS 失控）；eProDiag 则置成 eBmPowerOff
       （MOS 被强制常闭）。顺带把 eCtrlMode 也拨回 eBmWaiting，免得下一拍采样前还残留旧值。 */
    if (eNoDiag != g_tBatPackCtrl.eDiagMode)
    {
        g_tBatPackCtrl.eDiagMode = eNoDiag;
        g_tBatPackInfo.eCtrlMode = eBmWaiting;
    }
    g_bHwdgSaveReq = false;   /* WFI 期间硬狗 WAKE 中断已置过它；Restore 里刚把 AFE 唤回来，
                                 不必让主循环紧接着再存一次盘 */
    return bSelfWake;
}

void Shallow_Sleep(void)
{
    static uint64_t s_tsIdle     = 0;     /* 最近一次「有动作」的时刻 = 静置计时基准 */
    static bool     s_bIdleInit  = false;
    static bool     s_bG4Report  = false; /* 被 4G 唤醒后的通信窗口 */
    static uint64_t s_tsG4Wake   = 0;
    static uint8_t  s_byPlugPrev = 0;     /* 负载/充电检测脚上一拍电平，独立于休眠期间的基线 s_byLvlPrev */
    uint8_t  byPlug;
    uint64_t now;

    /* 电池欠压时交给 Deep_Sleep，浅休眠让路 */
    if (deepsleep_started) { return; }

    now    = GetTick_ms();
    byPlug = (uint8_t)(Sleep_LevelRead() & (LVL_LOAD | LVL_CHG | LVL_CRG));
    if (!s_bIdleInit) { s_tsIdle = now; s_byPlugPrev = byPlug; s_bIdleInit = true; }

    /* 静置计时规则：以下任一「动作」都重新计 SHALLOW_SLEEP_TIMEOUT，并撤销 4G 通信窗口 ——
         ① 充电 / 放电 / 均衡中(|电流| > 0.4A，见 Current_Acquisition)；
         ② 蓝牙连接中(断开后还要再静置满一轮)；
         ③ 负载接入 / 充电器接入 / 充电唤醒：PB10 / PB2 / PA12 由无效变有效的那一下(边沿)，一直插着不算；
         ④ 485 / 蓝牙收到发给本机的有效帧(ExecModbusMasterProcess 刷新 g_u64LastLocalCommMs)。
       只有 4G 通信不算动作：被 4G 唤醒且上述都没发生时，通信完成就继续休眠。 */
    if (bDSGING || bCHGING || g_tBatPackInfo.tBmDiagVal.tBits.u2BalanceFlg
        || (app_cmn_env.conn_stat == AT_STAT_CONN)
        || (0u != (byPlug & (uint8_t)(~s_byPlugPrev))))
    {
        s_byPlugPrev = byPlug;
        s_tsIdle     = now;
        s_bG4Report  = false;
        return;
    }
    s_byPlugPrev = byPlug;
    if (g_u64LastLocalCommMs > s_tsIdle)
    {
        s_tsIdle    = g_u64LastLocalCommMs;
        s_bG4Report = false;
    }

    /* 闸门：只挡入睡，不重置计时 */
    if (now - g_u64LastCommMs < 6000)               { return; }  /* 总线还在忙(含 4G)，别切断在途帧 */
#if EN_4GCOMM
    /* 4G 状态机在上电(PWRKEY 按住 550ms)或取唯一 ID(+++/AT 序列)途中不睡：浅休眠 4G 不断电，
       半路睡下去会把 PWRKEY 一直按住(= 长按关机)或把模组留在 AT 模式。典型场景是深休眠刚醒、
       4G 正在重新开机。状态机最长约 5s 必回透传(G4_BOOT_WAIT_MS 兜底)。 */
    if (!Comm4G_IsPassthru())                        { return; }
#endif

    /* 到点判据，两条都要满足：
       ① 若是被 4G 唤醒的：4G 通信已完成(透传就绪后 DEEP_G4_IDLE_MS 无新帧，DEEP_G4_MAX_AWAKE_MS 兜底)；
       ② 静置满 SHALLOW_SLEEP_TIMEOUT。4G 唤醒不重置 s_tsIdle，所以期间没有别的动作时，通信一完成就回睡。 */
    if (s_bG4Report && !SleepG4ReportDone(s_tsG4Wake))      { return; }
    if (now - s_tsIdle < SHALLOW_SLEEP_TIMEOUT)             { return; }

    /* ---- 真正入睡 ----
       shallow_sleeping 只在这段期间为真：原实现在空闲窗口一开就置位，而 AFE_Handle 看到它
       就 return，等于真正入睡前的整个 dwell 都不采样不保护 —— dwell 改成 1 小时后这会是事故。 */
    shallow_sleeping = true;
    g_bSleepActive   = true;

    (void)Sleep_PowerDownWait(Sleep_WakeEventCheck, 0u, false);   /* 浅休眠无心跳，dwHeartMs 不用 */
    if (WAKE_SRC_4G == g_byWakeSrc)
    {
        s_bG4Report = true;  s_tsG4Wake = GetTick_ms();   /* 4G 唤醒：期间无其他动作、通信完成就回睡 */
    }
    else
    {
        s_bG4Report = false; s_tsIdle = GetTick_ms();     /* 其他外部唤醒本身就是动作：重新计时 */
    }

    shallow_sleeping = false;
    g_bSleepActive   = false;
}

/* 深休眠唤醒源：只认 485 与充电。
   485 走 PC13/PC14 的 EXTI 中断（光耦 U14/U11，集电极上拉在常通的 U3V3 上，
   LED 直接跨在隔离侧总线 A/B 由外部主机驱动，休眠期间照常工作）。
   UART5 RX 在此不可用 —— 隔离收发器 U13 由 M5V/M3V3 供电，两条轨已断，PD2 上没有数据。
   PA12(CRG) 仍是电平判据，走与浅休眠同一套 Sleep_LevelEdge() 连续边沿检测，
   只认「由高变低」；原来的一次性基线 s_bCrgAtEntry 已并入那套机制。 */
static bool DeepSleep_WakeCheck(void)
{
    uint8_t edge = Sleep_LevelEdge();
    if (g_bWake485)   { g_bWake485   = false; g_byWakeSrc = WAKE_SRC_485_1; return true; }   /* 485#1 PC13/EXTI13 */
    if (g_bWake485_2) { g_bWake485_2 = false; g_byWakeSrc = WAKE_SRC_485_2; return true; }   /* 485#2 PC14/EXTI14 */
    if (g_bWakeChg)   { g_bWakeChg   = false; g_byWakeSrc = WAKE_SRC_CHG;   return true; }   /* 充电器 PB2/EXTI2 下降沿 */
    if (g_bWakeCrg)   { g_bWakeCrg   = false; g_byWakeSrc = WAKE_SRC_CRG;   return true; }   /* 充电唤醒 PA12/EXTI12 下降沿 */
    if (edge & LVL_CRG) { g_byWakeSrc = WAKE_SRC_CRG; return true; }   /* 电平边沿兜底(只在芯片醒着时评估) */
    return false;
}

void Deep_Sleep(void)
{
   static uint64_t sleep_time = 0;
   static bool     s_bG4Report = false;   /* 由 1 小时心跳唤醒，正处于 4G 通信窗口 */
   static uint64_t s_tsG4Wake  = 0;

    if ((!bDSGING && !bCHGING && g_tBatPackInfo.tCell.wVolMin < g_tBatPackCtrl.tEESpec.wCellVolMin)||g_tDiagnosticMsg.uRelaySt.tBits.bBm2) //
    {
        if (!deepsleep_started)
        {
            sleep_time = GetTick_ms();
            deepsleep_started = true;
        }
        else if(!deep_sleeping)
        {
            bool bDue = s_bG4Report
                      ? SleepG4ReportDone(s_tsG4Wake)      /* 心跳唤醒后的通信窗口：判完即回睡 */
                      : ((GetTick_ms() >= sleep_time + DEEP_SLEEP_ENTER_MS)
                         || g_tDiagnosticMsg.uRelaySt.tBits.bBm2);
            /* 不再等周期实测：TPL5010 周期约 126s，开机要等两次 WAKE(约 4.2 分钟)才测得出，
               上一版在这里设闸门，表现就是「深休眠进不去」。g_dwHwdgPeriodMs 开机即为按 R36
               推算的 HWDG_PERIOD_DEFAULT_MS，实测到后由 HWDG_Wake_ISR() 自动覆盖。 */
            if (bDue)
            {
                deep_sleeping = true;
                g_tDiagnosticMsg.uRelaySt.tBits.bBm2 = 0;
                /* AFE 彻底断电：先撤点火脚 PA2，再发关断命令。原理图 V3P3→D19、PA2→D20 二极管或，
                   经 RA84 驱 Q10，Q10 再打开 Q9/QA33 这条 AFE 从电池取电的通路。PA2 若保持高，
                   点火条件一直在，关断命令不生效(AFE 甚至会被重新拉起按正常模式跑)；
                   先撤 PA2，AFE 靠 D19 自保持撑到关断命令，之后 V3P3 塌掉、自保持解除，
                   AFE 连同外部稳压一起断电。唤醒时由 Sleep_PeripheralRestore() 重新点火。 */
                GPIO_ResetBits(AFE_MCUIO_PORT, AFE_MCUIO_PIN);
                DVC1124_Offmos();
                /* 撤 MCU 侧充放电总使能(DVC1124_Offmos 已撤过，此处兜底) */
                GPIO_ResetBits(MCHG_EN_PORT, MCHG_EN_PIN);
                GPIO_ResetBits(MDSG_EN_PORT, MDSG_EN_PIN);

                if (Sleep_PowerDownWait(DeepSleep_WakeCheck, DEEP_SLEEP_WAKE_MS, true))
                {
                    s_bG4Report = true;  s_tsG4Wake = GetTick_ms();
                }
                else
                {
                    s_bG4Report = false;   /* 485/充电唤醒：走常规 DEEP_SLEEP_ENTER_MS(5 分钟) dwell */
                }

                deep_sleeping     = false;
                deepsleep_started = false;
            }
        }
    }
    else
    {
        deep_sleeping = false;
        s_bG4Report   = false;   /* 恢复充放电/电压回升：心跳通信窗口一并撤销 */
        deepsleep_started = false;
    }
}
