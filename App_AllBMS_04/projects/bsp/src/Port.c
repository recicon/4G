#include"port.h"
#include"DVC1124.h"
#include"n32wb43x_pwr.h"
#include"app_io.h"
#include"Soc.h"
#include"app_proto_cmn.h"
#include"Comm4G.h"

bool shallow_sleeping = false;
bool deep_sleeping = false;
bool g_bSleepActive = false;
static bool deepsleep_started = false;
volatile bool g_bWakeAfe  = false;
volatile bool g_bWake485   = false;     // 485#1 总线唤醒(PC13/EXTI13)
volatile bool g_bWake485_2 = false;     // 485#2 总线唤醒(PC14/EXTI14)
volatile bool g_bWakeUart = false;
volatile bool g_bHwdgSaveReq = false;   // PC0 硬件看门狗WAKE：请求主循环保存运行数据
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

  /* ---- 电源轨：上电顺序 主使能 -> 5V -> 3V3（断电时严格反序，见 Sleep_PeripheralDisable/Deep_Sleep）
     ⚠ 各脚有效电平待新板实测复核（当前沿用 02：5V 高有效 / 3V3 低有效） ---- */
  PortInit(DEEP_SLP_PORT, DEEP_SLP_PIN, GPIO_Mode_Out_PP);
  GPIO_ResetBits(DEEP_SLP_PORT, DEEP_SLP_PIN);      /* PC3 = 进入深度休眠，运行期保持"不休眠"态 */
  PortInit(M5V_CTRL_PORT, M5V_CTRL_PIN, GPIO_Mode_Out_PP);
  GPIO_SetBits(M5V_CTRL_PORT, M5V_CTRL_PIN);        /* 5V 开 */
  Delay_ms(5);
  PortInit(M3V3_CTRL_PORT, M3V3_CTRL_PIN, GPIO_Mode_Out_PP);
  GPIO_ResetBits(M3V3_CTRL_PORT, M3V3_CTRL_PIN);    /* 3V3 开（低有效） */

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

/* 由 EXTI0_IRQHandler 调用：先喂狗防复位，再请求保存 */
void HWDG_Wake_ISR(void)
{
    EXTI_ClrITPendBit(WAKE_HWDG_EXTI_LINE);
    HWDG_Feed();
    g_bHwdgSaveReq = true;
}

/* 全量保存运行数据(SOC/Ah/循环/运行时间)。byEEMemoryWrite阻塞~30-40ms且不可重入，只能主上下文调用 */
void HWDG_SaveRunData(void)
{
    g_tBatPackCtrl.tEERun.wSocRef  = g_tBatPackInfo.wSocRef;
    g_tBatPackCtrl.tEERun.wSocShow = g_tBatPackInfo.wSocShow;
    byEEMemoryWrite(EE_RUN_ADDR, (uint8_t *)&g_tBatPackCtrl.tEERun, EE_RUN_LEN);
}

static bool Sleep_WakeEventCheck(void)
{
    /* 外部按键 EKEY (PA8) 低有效，轮询 */
    if (GPIO_ReadInputDataBit(WAKE_KEY_PORT, WAKE_KEY_PIN) == RESET) {
        return true;
    }
    /* AFE GP3 中断 (PA7) EXTI7 下降沿 */
    if (g_bWakeAfe) {
        g_bWakeAfe = false;
        return true;
    }
    /* 485#1 总线唤醒 (PC13) EXTI13 */
    if (g_bWake485) {
        g_bWake485 = false;
        return true;
    }
    /* 485#2 总线唤醒 (PC14) EXTI14 */
    if (g_bWake485_2) {
        g_bWake485_2 = false;
        return true;
    }
    /* UART5(485#2) RX 中断置位 */
    if (g_bWakeUart) {
        g_bWakeUart = false;
        return true;
    }
    /* 充电器检测 (PB2) 低有效 */
    if (GPIO_ReadInputDataBit(WAKE_CHG_PORT, WAKE_CHG_PIN) == RESET) {
        return true;
    }
    /* 负载检测 (PB10) 低有效 */
    if (GPIO_ReadInputDataBit(WAKE_LOAD_PORT, WAKE_LOAD_PIN) == RESET) {
        return true;
    }
    /* 充电唤醒 CRG (PA12) 低有效 */
    if (GPIO_ReadInputDataBit(WAKE_CRG_PORT, WAKE_CRG_PIN) == RESET) {
        return true;
    }
    /* 注：BLE 唤醒源待第5层确定物理接法后补入（02 用的 PC7/PB15 在 QFN64 上不存在） */
    return false;
}

void Sleep_WakeupConfig(void)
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

    /* AFE GP3 (PA7) -> EXTI7 下降沿 */
    GPIO_ConfigEXTILine(WAKE_AFE_PORT_SRC, WAKE_AFE_PIN_SRC);
    EXTI_InitStructure.EXTI_Line    = WAKE_AFE_EXTI_LINE;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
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

    /* NVIC：EXTI9_5(AFE PA7) + EXTI15_10(485 PC13/PC14)。硬狗 WAKE 的 EXTI0 在 HWDG_Wake_Init 里已使能 */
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
}

void Sleep_PeripheralDisable(void)
{
    /* 两路 485 的唤醒能力(新板):
     *   485#1 = USART3：休眠时关闭，靠光耦总线唤醒 PC13/EXTI13 唤醒
     *   485#2 = UART5 ：保持使能，RX 中断(g_bWakeUart)可直接唤醒，另有 PC14/EXTI14 兜底
     * 两路都能唤醒，只是路径不同；EXTI 由 Sleep_WakeupConfig 配置。 */
    USART_Enable(USART485, DISABLE);
    RCC_EnableAPB1PeriphClk(USART485_CLK, DISABLE);

    /* Disable UART4 (BLE HCI) */
    USART_Enable(UART4, DISABLE);
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_UART4, DISABLE);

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
    Comm4G_SleepDisable();   /* 断 PC2 高边给 4G 断电 + 停 USART1 */
#endif

    /* 浅休眠只断 3V3(PC15) 与 5V(PA1)，主使能 PC3 保持；断电顺序与上电严格反序 */
    GPIO_SetBits(M3V3_CTRL_PORT, M3V3_CTRL_PIN);
    GPIO_ResetBits(M5V_CTRL_PORT, M5V_CTRL_PIN);
		Delay_ms(1);
}

void Sleep_PeripheralRestore(void)
{
    /* Clear all wake-up EXTI pending bits from the sleep wake event */
    EXTI_ClrITPendBit(WAKE_485_EXTI_LINE);
    EXTI_ClrITPendBit(WAKE_485_2_EXTI_LINE);

    /* Power up sequence: 5V first, then 3.3V */
    GPIO_SetBits(M5V_CTRL_PORT, M5V_CTRL_PIN);
    Delay_ms(5);
    GPIO_ResetBits(M3V3_CTRL_PORT, M3V3_CTRL_PIN);
    Delay_ms(5);

    /* Re-enable TIM1 */
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_TIM1, ENABLE);
    TIM_Enable(TIM1, ENABLE);
    //TIM_ConfigInt(TIM1, TIM_INT_UPDATE, ENABLE);

    /* TIM2 原为 SIF 专用，已移除 */

    /* Re-enable ADC */
    RCC_EnableAHBPeriphClk(RCC_AHB_PERIPH_ADC, ENABLE);
    ADC_Enable(ADC, ENABLE);

    /* 新板无 CAN */

    /* Re-enable UART4 (BLE) */
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_UART4, ENABLE);
    USART_Enable(UART4, ENABLE);

    /* NOTE: UART5 was kept enabled during sleep for wake-up */

    /* Re-enable USART3 (RS485) */
    RCC_EnableAPB1PeriphClk(USART485_CLK, ENABLE);
    USART_Enable(USART485, ENABLE);

    /* Re-init BLE GPIO（AFE 中断已改 PA7/EXTI7，由 Sleep_WakeupConfig 配置） */
    app_io_init();

    /* Re-init AFE */
		DVC1124_WakeUp();

    /* Recalibrate SOC from OCV after wake-up (coulomb counter was stopped) */
    CurDriftCalib_Init();
    SOC_WakeupCalibrate();

#if EN_4GCOMM
    Comm4G_SleepRestore();   /* 4G 重新供电 + 补 PWRKEY 脉冲 */
#endif

    g_bSleepActive = false;
}

void Shallow_Sleep(void)
{
    static uint64_t Shallow_time = 0;

		 /* 电池欠压时只进入Deep_Sleep，不进入Shallow_Sleep */
    if (deepsleep_started)
    {
        /* 如果当前正在浅休眠，先退出（先唤醒AFE消除INT，再改状态防止ISR复位） */
        if (shallow_sleeping)
        {
            /* Real wake event: restore peripherals */
            Sleep_PeripheralRestore();
            shallow_sleeping = false;
        }
        return;
    }
    if (!bDSGING && !bCHGING && app_cmn_env.conn_stat != AT_STAT_CONN
#if EN_4GCOMM
        && !Comm4G_IsOnline()      /* 4G 就绪时抑制浅睡，保持模块供电 */
#endif
        && GetTick_ms() - g_u64LastCommMs > 6000)
    {
        if (!shallow_sleeping)
        {
            Shallow_time = GetTick_ms();
            shallow_sleeping = true;
            g_bSleepActive = false;
        }
        else if (!g_bSleepActive)
        {
            if (GetTick_ms() >= Shallow_time + SHALLOW_SLEEP_TIMEOUT)
            {
                g_bSleepActive = true;
                byEEMemoryWrite(EE_RUN_ADDR, (uint8_t *)&g_tBatPackCtrl.tEERun, EE_RUN_LEN);

                Sleep_WakeupConfig();
                Sleep_PeripheralDisable();

                /* Ensure UART5 RX interrupt is enabled for sleep wake-up */
                USART_ConfigInt(UART, USART_INT_RXDNE, ENABLE);
                g_bWakeUart = false;
								g_bWake485   = false;
								g_bWake485_2 = false;
								g_bWakeAfe  = false;
								
								 GPIO_SetBits(LED_PORT, LED_PIN);
                /* Sleep loop: WFI sleeps until any NVIC interrupt.
                 * SysTick fires every 1ms but we check for real wake events
                 * and go right back to sleep if only SysTick woke us. */
                while (g_bSleepActive)
                {
                    static uint16_t s_wSleepWdtCnt = 0;

                    __WFI();

                    if (Sleep_WakeEventCheck())
                    {
                        break;
                    }

                    /* Feed hardware watchdog (TPL5010 DONE=PC1) during sleep.
                     * SysTick wakes us every 1ms; feed every ~1500ms. */
                    if (++s_wSleepWdtCnt >= 1500)
                    {
                        s_wSleepWdtCnt = 0;
                        HWDG_Feed();
                    }
                }

                /* Real wake event: restore peripherals */
                Sleep_PeripheralRestore();
                shallow_sleeping = false;
            }
        }
    }
    else
    {
        shallow_sleeping = false;
        g_bSleepActive = false;
    }
}


void Deep_Sleep(void)
{
   static uint64_t sleep_time = 0;
  
    if ((!bDSGING && !bCHGING && g_tBatPackInfo.tCell.wVolMin < g_tBatPackCtrl.tEESpec.wCellVolMin)||g_tDiagnosticMsg.uRelaySt.tBits.bBm2) //
    {
        if (!deepsleep_started)
        {
            sleep_time = GetTick_ms();
            deepsleep_started = true;
        }
        else if(!deep_sleeping)
        {
            if ((GetTick_ms()  >= sleep_time+ 180 * TIME_1S) ||g_tDiagnosticMsg.uRelaySt.tBits.bBm2) 
            {
                deep_sleeping = true;
                g_tDiagnosticMsg.uRelaySt.tBits.bBm2=0;
                byEEMemoryWrite(EE_RUN_ADDR, (uint8_t *)& g_tBatPackCtrl.tEERun, EE_RUN_LEN);
                DVC1124_Offmos();
							 /* TIM1 enable update irq */
								TIM_ConfigInt(TIM1, TIM_INT_UPDATE, DISABLE);

								/* TIM1 enable counter */
								TIM_Enable(TIM1, DISABLE); 
							  Delay_ms(2);
                /* 撤 MCU 侧充放电总使能(DVC1124_Offmos 已撤过，此处兜底) */
                GPIO_ResetBits(MCHG_EN_PORT, MCHG_EN_PIN);
                GPIO_ResetBits(MDSG_EN_PORT, MDSG_EN_PIN);
                /* 断电顺序必须"下游先断、主使能最后"：
                   02 原实现先断总闸再断子轨，总闸一断 MCU 即掉电、后两句未必执行到。 */
                GPIO_ResetBits(G4_PWR_PORT, G4_PWR_PIN);          /* 先断 4G 模块供电 */
                GPIO_SetBits(M3V3_CTRL_PORT, M3V3_CTRL_PIN);      /* 断 3V3（低有效→置高关闭） */
                GPIO_ResetBits(M5V_CTRL_PORT, M5V_CTRL_PIN);      /* 断 5V */
                Delay_ms(2);
                GPIO_SetBits(DEEP_SLP_PORT, DEEP_SLP_PIN);        /* 最后触发 PC3 进入深度休眠（主电源自锁断开） */
            }
        }
    }
    else
    {
        deep_sleeping = false;
				deepsleep_started=false;
    }
}
