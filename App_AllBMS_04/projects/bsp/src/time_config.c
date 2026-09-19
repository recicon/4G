#include"time_config.h"

RCC_ClocksType RCC_ClockFreq;
ErrorStatus HSEStartUpStatus;
ErrorStatus HSIStartUpStatus;

TIM_TimeBaseInitType TIM_TimeBaseStructure;

typedef enum
{
    SYSCLK_PLLSRC_HSI,
    SYSCLK_PLLSRC_HSIDIV2,
    SYSCLK_PLLSRC_HSI_PLLDIV2,
    SYSCLK_PLLSRC_HSIDIV2_PLLDIV2,
    SYSCLK_PLLSRC_HSE,
    SYSCLK_PLLSRC_HSEDIV2,
    SYSCLK_PLLSRC_HSE_PLLDIV2,
    SYSCLK_PLLSRC_HSEDIV2_PLLDIV2,
}SYSCLK_PLL_TYPE;


/**
 * @brief  Selects HSE as System clock source and configure HCLK, PCLK2
 *         and PCLK1 prescalers.
 */
void SetSysClockToHSE(void)
{
    /* SYSCLK, HCLK, PCLK2 and PCLK1 configuration
     * -----------------------------*/

    uint32_t msi_ready_flag = RESET;

    /* Enable HSE */
    RCC_ConfigHse(RCC_HSE_ENABLE);

    /* Wait till HSE is ready */
    HSEStartUpStatus = RCC_WaitHseStable();

    if (HSEStartUpStatus == SUCCESS)
    {
        /* Enable Prefetch Buffer */
        FLASH_PrefetchBufSet(FLASH_PrefetchBuf_EN);
        
        if(((*(__IO uint8_t*)((UCID_BASE + 0x2))) == 0x01)
        || ((*(__IO uint8_t*)((UCID_BASE + 0x2))) == 0x11)
        || ((*(__IO uint8_t*)((UCID_BASE + 0x2))) == 0xFF))
        {
            /* Cheak if MSI is Ready */
            if(RESET == RCC_GetFlagStatus(RCC_CTRLSTS_FLAG_MSIRD))
            {
                /* Enable MSI and Config Clock */
                RCC_ConfigMsi(RCC_MSI_ENABLE, RCC_MSI_RANGE_4M);
                /* Waits for MSI start-up */
                while(SUCCESS != RCC_WaitMsiStable());

                msi_ready_flag = SET;
            }

            /* Select MSI as system clock source */
            RCC_ConfigSysclk(RCC_SYSCLK_SRC_MSI);

            /* Disable PLL */
            RCC_EnablePll(DISABLE);

            RCC_ConfigPll(RCC_PLL_SRC_HSE_DIV2, RCC_PLL_MUL_2, RCC_PLLDIVCLK_DISABLE);

            /* Enable PLL */
            RCC_EnablePll(ENABLE);

            /* Wait till PLL is ready */
            while (RCC_GetFlagStatus(RCC_CTRL_FLAG_PLLRDF) == RESET);

            /* Select PLL as system clock source */
            RCC_ConfigSysclk(RCC_SYSCLK_SRC_PLLCLK);

            /* Wait till PLL is used as system clock source */
            while (RCC_GetSysclkSrc() != 0x0C);

            if(msi_ready_flag == SET)
            {
                /* MSI oscillator OFF */
                RCC_ConfigMsi(RCC_MSI_DISABLE, RCC_MSI_RANGE_4M);
            }
        }
        else
        {
            /* Select HSE as system clock source */
            RCC_ConfigSysclk(RCC_SYSCLK_SRC_HSE);

            /* Wait till HSE is used as system clock source */
            while (RCC_GetSysclkSrc() != 0x08)
            {
            }
        }

        if (HSE_Value <= 32000000)
        {
            /* Flash 0 wait state */
            FLASH_SetLatency(FLASH_LATENCY_0);
        }
        else
        {
            /* Flash 1 wait state */
            FLASH_SetLatency(FLASH_LATENCY_1);
        }

        /* HCLK = SYSCLK */
        RCC_ConfigHclk(RCC_SYSCLK_DIV1);

        /* PCLK2 = HCLK */
        RCC_ConfigPclk2(RCC_HCLK_DIV1);

        /* PCLK1 = HCLK */
        RCC_ConfigPclk1(RCC_HCLK_DIV1);
    }
    else
    {
        /* If HSE fails to start-up, the application will have wrong clock
           configuration. User can add here some code to deal with this error */

        /* Go to infinite loop */
        while (1)
        {
        }
    }
}


/**
*\*\name    SetSysClockToPLL.
*\*\fun     Selects PLL clock as System clock source and configure HCLK, PCLK2
*\*\         and PCLK1 prescalers.
*\*\param   none
*\*\note    PLL frequency must be greater than or equal to 32MHz.
*\*\return  none 
**/
void SetSysClockToPLL(uint32_t freq, SYSCLK_PLL_TYPE src)
{
    uint32_t pllsrcclk;
    uint32_t pllsrc;
    uint32_t pllmul;
    uint32_t plldiv = RCC_PLLDIVCLK_DISABLE;
    uint32_t latency;
    uint32_t pclk1div, pclk2div;
    uint32_t msi_ready_flag = RESET;
    ErrorStatus HSEStartUpStatus;
    ErrorStatus HSIStartUpStatus;
    
    
    if (HSE_VALUE != 8000000)
    {
        /* HSE_VALUE == 8000000 is needed in this project! */
        while (1);
    }

    /* SYSCLK, HCLK, PCLK2 and PCLK1 configuration
     * -----------------------------*/

    if ((src == SYSCLK_PLLSRC_HSI)         || (src == SYSCLK_PLLSRC_HSIDIV2) 
     || (src == SYSCLK_PLLSRC_HSI_PLLDIV2) || (src == SYSCLK_PLLSRC_HSIDIV2_PLLDIV2))
    {
        /* Enable HSI */
        RCC_ConfigHsi(RCC_HSI_ENABLE);

        /* Wait till HSI is ready */
        HSIStartUpStatus = RCC_WaitHsiStable();

        if (HSIStartUpStatus != SUCCESS)
        {
            /* If HSI fails to start-up, the application will have wrong clock
               configuration. User can add here some code to deal with this
               error */

            /* Go to infinite loop */
            while (1);
        }

        if ((src == SYSCLK_PLLSRC_HSIDIV2) || (src == SYSCLK_PLLSRC_HSIDIV2_PLLDIV2))
        {
            pllsrc = RCC_PLL_HSI_PRE_DIV2;
            pllsrcclk = HSI_VALUE/2;

            if(src == SYSCLK_PLLSRC_HSIDIV2_PLLDIV2)
            {
                plldiv = RCC_PLLDIVCLK_ENABLE;
                pllsrcclk = HSI_VALUE/4;
            }
        } else if ((src == SYSCLK_PLLSRC_HSI) || (src == SYSCLK_PLLSRC_HSI_PLLDIV2))
        {
            pllsrc = RCC_PLL_HSI_PRE_DIV1;
            pllsrcclk = HSI_VALUE;

            if(src == SYSCLK_PLLSRC_HSI_PLLDIV2)
            {
                plldiv = RCC_PLLDIVCLK_ENABLE;
                pllsrcclk = HSI_VALUE/2;
            }
        }

    } else if ((src == SYSCLK_PLLSRC_HSE)         || (src == SYSCLK_PLLSRC_HSEDIV2) 
            || (src == SYSCLK_PLLSRC_HSE_PLLDIV2) || (src == SYSCLK_PLLSRC_HSEDIV2_PLLDIV2))
    {
        /* Enable HSE */
        RCC_ConfigHse(RCC_HSE_ENABLE);

        /* Wait till HSE is ready */
        HSEStartUpStatus = RCC_WaitHseStable();

        if (HSEStartUpStatus != SUCCESS)
        {
            /* If HSE fails to start-up, the application will have wrong clock
               configuration. User can add here some code to deal with this
               error */

            /* Go to infinite loop */
            while (1);
        }

        if ((src == SYSCLK_PLLSRC_HSEDIV2) || (src == SYSCLK_PLLSRC_HSEDIV2_PLLDIV2))
        {
            pllsrc = RCC_PLL_SRC_HSE_DIV2;
            pllsrcclk = HSE_VALUE/2;

            if(src == SYSCLK_PLLSRC_HSEDIV2_PLLDIV2)
            {
                plldiv = RCC_PLLDIVCLK_ENABLE;
                pllsrcclk = HSE_VALUE/4;
            }
        } else if ((src == SYSCLK_PLLSRC_HSE) || (src == SYSCLK_PLLSRC_HSE_PLLDIV2))
        {
            pllsrc = RCC_PLL_SRC_HSE_DIV1;
            pllsrcclk = HSE_VALUE;

            if(src == SYSCLK_PLLSRC_HSE_PLLDIV2)
            {
                plldiv = RCC_PLLDIVCLK_ENABLE;
                pllsrcclk = HSE_VALUE/2;
            }
        }
    }

    latency = (freq/32000000);
    
    if(freq > 54000000)
    {
        pclk1div = RCC_HCLK_DIV4;
        pclk2div = RCC_HCLK_DIV2;
    }
    else
    {
        if(freq > 27000000)
        {
            pclk1div = RCC_HCLK_DIV2;
            pclk2div = RCC_HCLK_DIV1;
        }
        else
        {
            pclk1div = RCC_HCLK_DIV1;
            pclk2div = RCC_HCLK_DIV1;
        }
    }
    
    if(((freq % pllsrcclk) == 0) && ((freq / pllsrcclk) >= 2) && ((freq / pllsrcclk) <= 32))
    {
        pllmul = (freq / pllsrcclk);
        if(pllmul <= 16)
        {
            pllmul = ((pllmul - 2) << 18);
        }
        else
        {
            pllmul = (((pllmul - 17) << 18) | (1 << 27));
        }
    }
    else
    {
        /* Cannot make a PLL multiply factor to freq. */
    
        while(1);
    }

    /* Cheak if MSI is Ready */
    if(RESET == RCC_GetFlagStatus(RCC_CTRLSTS_FLAG_MSIRD))
    {
        /* Enable MSI and Config Clock */
        RCC_ConfigMsi(RCC_MSI_ENABLE, RCC_MSI_RANGE_4M);
        /* Waits for MSI start-up */
        while(SUCCESS != RCC_WaitMsiStable());

        msi_ready_flag = SET;
    }

    /* Select MSI as system clock source */
    RCC_ConfigSysclk(RCC_SYSCLK_SRC_MSI);

    FLASH_SetLatency(latency);

    /* HCLK = SYSCLK */
    RCC_ConfigHclk(RCC_SYSCLK_DIV1);

    /* PCLK2 = HCLK */
    RCC_ConfigPclk2(pclk2div);

    /* PCLK1 = HCLK */
    RCC_ConfigPclk1(pclk1div);

    /* Disable PLL */
    RCC_EnablePll(DISABLE);

    RCC_ConfigPll(pllsrc, pllmul, plldiv);

    /* Enable PLL */
    RCC_EnablePll(ENABLE);

    /* Wait till PLL is ready */
    while (RCC_GetFlagStatus(RCC_CTRL_FLAG_PLLRDF) == RESET);

    /* Select PLL as system clock source */
    RCC_ConfigSysclk(RCC_SYSCLK_SRC_PLLCLK);

    /* Wait till PLL is used as system clock source */
    while (RCC_GetSysclkSrc() != 0x0C);

    if(msi_ready_flag == SET)
    {
        /* MSI oscillator OFF */
        RCC_ConfigMsi(RCC_MSI_DISABLE, RCC_MSI_RANGE_4M);
    }
}

RCC_ClocksType RCC_ClockFreq;

/* 108MHz 必须运行在主调压器 1.1V 档(system_n32wb43x.c：SYSCLK >= 64MHz 须 1.1V)。
   SDK 的 PWR_ExitLowPowerRunMode() 最后执行 _SetLprunSwitch(2)：该宏写的 0x40007000 就是 PWR->CTRL1，
   bit9~10 为主调压器电压档 MRSEL(MR_1V0 = 2 / MR_1V1 = 3)，也就是把电压留在了 1.0V；随后直接切 PLL
   108MHz 等于超规格运行。此时若再软件复位(写参数后 / 蓝牙 OTA 后)，启动代码见到 1.0V 档才临时抬压，
   而且不等稳定就上 108MHz —— 表现为「复位后起不来，只能等 TPL5010 硬件狗」。
   这里在切 PLL 之前(还跑在 MSI 上)把电压档抬回 1.1V 并等 MRF(电压就绪)。已是 1.1V 时直接返回。 */
static void Clk_EnsureMr1V1(void)
{
    uint32_t l_dwPrimask;
    uint32_t l_dwWait;

    RCC_EnableAPB1PeriphClk(RCC_APB1_PERIPH_PWR, ENABLE);
    if ((PWR->CTRL1 & PWR_CTRL1_MRSEL) == PWR_CTRL1_MRSEL1)
    {
        return;
    }
    l_dwPrimask = __get_PRIMASK();
    __disable_irq();                     /* MRF 落下的时间可能极短，被中断打断就看不到 */
    PWR_MRconfig(MR_1V1);
    for (l_dwWait = 2000u; (0u != (PWR->STS2 & PWR_STS2_MRF)) && (0u != l_dwWait); l_dwWait--)
    {
        /* 先等 MRF 落下(开始调压)；可能快到看不到，有上限 */
    }
    for (l_dwWait = 400000u; (0u == (PWR->STS2 & PWR_STS2_MRF)) && (0u != l_dwWait); l_dwWait--)
    {
        /* 再等 MRF 置位(电压就绪)；有上限，异常时不死等 */
    }
    if (0u == l_dwPrimask)
    {
        __enable_irq();
    }
}

void Clk_Init(void)
{
    
    Clk_EnsureMr1V1();   /* 保险：正常开机时启动代码已把电压档置为 1.1V，这里直接返回 */
    SetSysClockToPLL(SYSCLK_FREQ, SYSCLK_PLLSRC_HSEDIV2);
    if(SysTick_Config(SystemCoreClock / 1000))
    {
        while (1);
    }
   RCC_GetClocksFreqValue(&RCC_ClockFreq);
}

/* STOP2 唤醒后 HSE/HSI/PLL 全是关的，芯片跑在 MSI(4MHz) 上。按开机 Clk_Init() 的同一配置
   切回 HSE/2 → PLL 108MHz —— src 必须一致：官方 STOP2 例程写的是 SYSCLK_PLLSRC_HSE_PLLDIV2，
   照抄会与开机配置不同。
   SysTick 与 Clk_Init() 一样重配一次：上一版假设「SysTick 属内核寄存器、STOP2 下保持」，没有
   依据(官方例程根本没用 SysTick)。万一 SysTick 没跑起来，后面每个 Delay_ms 都会死等，而 TPL5010
   中断照常喂狗、看门狗永不复位，外表就是「叫不醒」。重配只是复位计数器，无副作用；
   108MHz/1000 的重装值恒合法，故不必像 Clk_Init() 那样判返回值死循环。 */
void Clk_RestoreAfterStop2(void)
{
    Clk_EnsureMr1V1();   /* 先抬回 1.1V 再上 108MHz：LP RUN 退出后电压档停在 1.0V；STOP2 醒来一并检查 */
    SetSysClockToPLL(SYSCLK_FREQ, SYSCLK_PLLSRC_HSEDIV2);
    (void)SysTick_Config(SystemCoreClock / 1000);
}

/* 浅休眠 LP_SLEEP 的前半段(官方 PWR/LP_SLEEP 例程：PWR_EnterLowPowerSleepMode =
   PWR_EnterLowPowerRunMode + PWR_EnterSLEEPMode；这里拆开，中间插一步 SysTick 重配)。
   PWR_EnterLowPowerRunMode() 内部 SetSysClock_MSI() → RCC_DeInit()：SYSCLK 切 MSI 4MHz、
   HCLK/PCLK1/PCLK2 全 /1、HSE/PLL 关，并复位 CFG2(ADC 时钟配置)，唤醒后需重跑 ADC_Initial()。
   SysTick 重装值原按 108MHz 算，在 MSI 上每拍会变成 27ms，所以按当前 HCLK 重配回 1ms。 */
/* ⚠ PWR_EnterLowPowerRunMode() / PWR_ExitLowPowerRunMode() 必须关中断执行。
   这两个 SDK 函数要切调压器、SRAM 电压与 FLASH 低压模式，退出时最后还按「先等 STS2.MF=0、
   再等 MF=1」捕捉一次跳变。开着中断，一个中断恰好落进切换窗口，要么错过 MF 的 0 相位而死等，
   要么在 SRAM/调压器切换瞬间压栈出错进 HardFault —— 表现为浅休眠中用 485 写参数(长帧，退出期间
   PC13 光耦的每个跳变都进一次中断)后宕机，只能等 TPL5010 硬件狗复位。临界区很短，期间挂起的
   中断(含 TPL5010 WAKE)出临界区后立即执行。 */
void Clk_EnterLpRun(void)
{
    RCC_ClocksType l_tClk;
    uint32_t       l_dwPrimask;

    RCC_EnableAPB1PeriphClk(RCC_APB1_PERIPH_PWR, ENABLE);   /* 写 PWR 寄存器需要 */
    l_dwPrimask = __get_PRIMASK();
    __disable_irq();
    PWR_EnterLowPowerRunMode();
    RCC_GetClocksFreqValue(&l_tClk);
    (void)SysTick_Config(l_tClk.HclkFreq / 1000);   /* 切到 MSI 后先把节拍重配回 1ms，再开中断 */
    if (0u == l_dwPrimask)
    {
        __enable_irq();
    }
}

/* 浅休眠唤醒：按例程顺序先退出 LP RUN(回主调压器、FLASH 退出低压模式)，再切回 PLL 108MHz */
void Clk_ExitLpRun(void)
{
    uint32_t l_dwPrimask = __get_PRIMASK();

    __disable_irq();                     /* 原因见 Clk_EnterLpRun() 上方说明 */
    PWR_ExitLowPowerRunMode();
    if (0u == l_dwPrimask)
    {
        __enable_irq();
    }
    Clk_RestoreAfterStop2();             /* HSE/PLL 都按电平等待、没有跳变竞争，开着中断即可 */
}



