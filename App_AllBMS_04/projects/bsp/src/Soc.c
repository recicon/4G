/*********************************************************************************************
**  Copyright (C), 2022, HT Technology INC.
**  All rights reserved.
**
**  File Name: 	    xxx .h
**  File Number:
**  Author:		     lxk
**  Version: 	     V1.0
**  Date:   		 2023.04.01
**  Description:
**  Others:
**  Function List:
**********************************************************************************************
**  Revision History
**  1
**  Date:
**  Author:
**  Modification:
**  2
**********************************************************************************************/

/**********************************************************************************************
 *                             Include File
**********************************************************************************************/
#include "MemoryModule.h"
#include "UserDef.h"
#include "Soc.h"
//#include "PowerEstimation.h"
#include "n32wb43x_it.h"
#include "App.h"
#include <stdlib.h>
#include "TimeModule.h"   /* DATE_DateToUtc / DATE_UtcToDate：开机按历史日志推进运行时间 */

extern bool g_bCellCountDone;
bool g_bSocRestored = false;   /* SOC 已完成开机恢复；置位前禁止写历史日志(见 App.c ExecLogBmStRecord) */

/**********************************************************************************************
*							   Macro Define
**********************************************************************************************/
#define  TIME_WAIT_CONNECT          (1000)     // 等待通信的时间 
#define  SOC_REF_CORRLIM            (2000u)     //SOC启动修正阈值(0.01%/bit) -- 准确应用应结合时间因素
#define  SOC_SHOW_CORRLIM           (4000u)     //SOC误差太大 直接修正
/**********************************************************************************************
*							   		Type Define
**********************************************************************************************/

typedef enum
{
    eSocEE = 0,
    eSocTable,
}eSocStep;

typedef struct
{
    float fRefFactor;
    float fShowFactor;
}tSocParam;

///**********************************************************************************************
//*							   Variable Declaration
//**********************************************************************************************/

tSocParam g_tSocParam;

//static uint32_t s_dwTimeOutChk = 0;

// 只在前段部分查表标定，后面平台区，太平缓，不查表
//#if (BAT_TYPE == FeLi90Ah)
    #define FELI_N_OCV_SOC               21
    #define FELI_N_LINEAR_OCV_SOC        11      // 非平台区，查表值基本准确

    #define FELI_OCV_SOC_PRECISE_SATRT   19      // 精准平台区起始
    #define FELI_N_OCV_SOC_PRECISE       3

    const uint16_t c_szOcvFeli[FELI_N_OCV_SOC] =
    {
        2499, 2798, 3002, 3121, 3219, 3234, 3250, 3258, 3264, 3270,
        3275, 3283, 3289, 3295, 3302, 3311, 3320, 3326, 3341, 3382,
        3430
    };

    const uint16_t c_szSocFeli[FELI_N_OCV_SOC] =
        {
            0, 500, 1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500,
            5000, 5500, 6000, 6500, 7000, 7500, 8000, 8500, 9000, 9500,
            10000
        };

//#endif

//#if (BAT_TYPE == NcmLi90Ah)
     #define NCM_N_OCV_SOC               21
    #define NCM_N_LINEAR_OCV_SOC        11      // 非平台区，查表值基本准确

    #define NCM_OCV_SOC_PRECISE_SATRT   19      // 精准平台区起始
    #define NCM_N_OCV_SOC_PRECISE       3

    const uint16_t c_szOcvNcm[NCM_N_OCV_SOC] =
    {
        2750, 3215, 3348, 3436, 3501, 3552, 3595, 3631, 3663, 3692,
        3744, 3789, 3829, 3867, 3903, 3939, 3976, 4017, 4065, 4126,
        4198
    };

    const uint16_t c_szSocNcm[NCM_N_OCV_SOC] =
    {
        0, 500, 1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500,
        5000, 5500, 6000, 6500, 7000, 7500, 8000, 8500, 9000, 9500,
        10000
    };

//#endif


tOcvSocTable g_tOcvSocTable;
float g_fRefSoc;                     //SOC计算值
float g_fShowSoc;                    //SOC计算值
static bool s_bFullLatch  = false;   //SOC locked at 100% (full), suppress float-charge creep
static bool s_bEmptyLatch = false;   //SOC locked at 0% (empty), suppress bounce-back
///**********************************************************************************************
//*                              Function Declaration
//*********************************************************************************************/
    //动态修正SOC因子参数
void SetFactor(uint16_t wBatCapacity)
{
     /* 容量为 0 会得到 inf/NaN 并污染整条 SOC 积分，回落到额定 */
     if (0 == wBatCapacity)
         wBatCapacity = (uint16_t)(N_BATT_PARALLEL * N_BATT_CAPACITY);
     g_tSocParam.fRefFactor = 5.0f / wBatCapacity / 3600;
     g_tSocParam.fShowFactor = g_tSocParam.fRefFactor;
}
void SetSoc(uint16_t wSoc)
{
   g_fRefSoc = wSoc;
   g_fShowSoc = wSoc;
}

uint8_t LookUpTable16Bit(const uint16_t *pData, uint8_t byLen, uint16_t byVal, int8_t *byPosi)
{
    uint8_t i;

    /* byLen==0 时下面的 for 一次都不进，i 停在 1，后面 pData[byLen-1] 会因 uint8 回绕
       变成 pData[255] —— 越界读。空表直接判失败。 */
    if (0u == byLen)
    {
        *byPosi = 0;
        return ERROR;
    }

    for (i = 1; i < byLen; i++)
    {
        if (byVal >= pData[i - 1] && byVal < pData[i])
        {
            *byPosi = i - 1;
            return SUCCESS;
        }
    }
    if (byVal < pData[i - 1])
    {
        *byPosi = 0;
        return ERROR;
    }
    else if (byVal >= pData[byLen - 1])
    {
        *byPosi = byLen - 1;
        return ERROR;
    }
    else
    {
        *byPosi = -1;
        return ERROR;
    }
}

/*
 * 根据电池类型和OCV曲线整体特征，判断当前电压是否落在可做OCV校准的区间
 * 磷酸铁锂：中间平台段(3200-3340mV, SOC 20%-90%)电压极其平坦，ADC噪声即可导致
 *           数%的SOC偏差，此区间不启用OCV校准；仅两端陡坡段可做校准
 * 三元锂：  全段斜率较好，均可做OCV校准
 */
static bool IsOcvCalibReliable(uint16_t wCellVoltMin, uint8_t byBatType)
{
    if (byBatType == FeLi90Ah)
    {
        if (wCellVoltMin >= 3200 && wCellVoltMin <= 3340)   /* 磷酸铁锂平台区，OCV查表不可靠 */
            return false;
    }
    return true;
}

/* 读 EEPROM 里的 OCV 表(可能是标定过的)，读不到按电池类型装内置默认表。
   开机 SOC_Init() 与写参数后的 Param_ApplyAfterWrite()(App.c)共用 —— 后者让新写入的电池类型不复位也生效。 */
uint8_t SOC_LoadOcvTable(void)
{
    uint8_t l_byResult;

    l_byResult = byEEMemoryRead(EE_SOV_ADDR, (uint8_t *)&g_tOcvSocTable, EE_SOV_LEN);
    if(Ok != l_byResult)
    {
        if(g_tBatPackCtrl.tEESpec.byBatType == FeLi90Ah)
        {
            g_tOcvSocTable.byLinearOcv = FELI_N_LINEAR_OCV_SOC;
            g_tOcvSocTable.byOcvCount = FELI_N_OCV_SOC;
            g_tOcvSocTable.byOcvPrecise = FELI_N_OCV_SOC_PRECISE;
            g_tOcvSocTable.byOcvStart =FELI_OCV_SOC_PRECISE_SATRT;
            for(uint8_t i=0;i<N_OCV_SOC_MAX && i < g_tOcvSocTable.byOcvCount;i++)
            {
                g_tOcvSocTable.szOcv[i] = c_szOcvFeli[i];
                g_tOcvSocTable.szSoc[i] = c_szSocFeli[i];
            }
        }
        else
        {
            g_tOcvSocTable.byLinearOcv = NCM_N_LINEAR_OCV_SOC;
            g_tOcvSocTable.byOcvCount = NCM_N_OCV_SOC;
            g_tOcvSocTable.byOcvPrecise = NCM_N_OCV_SOC_PRECISE;
            g_tOcvSocTable.byOcvStart = NCM_OCV_SOC_PRECISE_SATRT;
            for(uint8_t i=0;i<N_OCV_SOC_MAX && i < g_tOcvSocTable.byOcvCount;i++)
            {
                g_tOcvSocTable.szOcv[i] = c_szOcvNcm[i];
                g_tOcvSocTable.szSoc[i] = c_szSocNcm[i];
            }
        }
    }
    return l_byResult;
}

static bool l_bAfeInit=false;
  
static uint64_t g_u64SocTickMs=0;
uint8_t SOC_Init(uint8_t *pSocInit)
{
    uint8_t l_byResult;
    int8_t l_byIndex = 0;
    uint16_t wSocRef;
    static eSocStep l_eSocStep = eSocEE; 
    tEERunParam l_tEERunParam;
    if(0xFFFF == g_tBatPackInfo.tCell.wVolMin) { return ERROR; }//无效温度和单体电压则退出
	  if(0xFF == g_tBatPackInfo.tCell.byTempMin) { return ERROR; }
    
    if(GetTick_ms()>g_u64SocTickMs+TIME_WAIT_CONNECT&&!g_tBatPackInfo.tBmDiagVal.tBits.u1AfeCommFlg)
        l_bAfeInit  = true;     
    switch (l_eSocStep)
    {
        case eSocEE:
            l_byResult = SOC_LoadOcvTable();   /* 读 EEPROM OCV 表，读不到按电池类型装默认表 */
            {
                /* 复位后的 SOC 优先从历史日志最后一条恢复(参照 App_BleBMS_01 V4.13)。
                   EE_RUN 只在入睡、硬件看门狗 WAKE 时落盘，任何一次复位(断电、欠压、看门狗、OTA)都会把 SOC
                   拉回那一刻；历史日志每 30 秒或 SOC 变化 1% 追加一条、带 CRC，更接近复位前一刻。
                   开机只读不写，不增加任何 Flash 擦写。日志为空或校验失败时退回 EE_RUN。 */
                tLogBmStItem l_tLastLog;
                uint32_t     l_dwNowUtc;

                if ((1u == LOG_BmsStGetLatest(&l_tLastLog)) && (l_tLastLog.wSoc <= 10000u))
                {
                    g_tBatPackInfo.wSocRef  = l_tLastLog.wSoc;
                    g_tBatPackInfo.wSocShow = l_tLastLog.wSoc;
                    g_tBatPackCtrl.tEERun.wSocRef  = (int16_t)l_tLastLog.wSoc;
                    g_tBatPackCtrl.tEERun.wSocShow = (int16_t)l_tLastLog.wSoc;
                    /* 运行时间同样是从 EE_RUN 恢复的旧值：推进到日志最后一条的时刻，避免复位后日志时间倒退 */
                    l_dwNowUtc = DATE_DateToUtc(g_tBatPackCtrl.tEERun.tRunTime);
                    if (l_tLastLog.dwUtcTime > l_dwNowUtc)
                    {
                        (void)DATE_UtcToDate(l_tLastLog.dwUtcTime - l_dwNowUtc, &g_tBatPackCtrl.tEERun.tRunTime);
                    }
                }
                else
                {
                    g_tBatPackInfo.wSocRef  = g_tBatPackCtrl.tEERun.wSocRef;
                    g_tBatPackInfo.wSocShow = g_tBatPackCtrl.tEERun.wSocShow;
                }
                g_bSocRestored = true;   /* 此后才允许写历史日志，见 App.c ExecLogBmStRecord() */
            }
            l_eSocStep = eSocTable;
            break;

        case eSocTable:
            if (l_bAfeInit)
            {
                if (!(g_tBatPackInfo.tBmDiagVal.tBits.u1AfeCommFlg))
                {
                    if (g_bCellCountDone && g_fSampleCur > -0.4f && g_fSampleCur < 0.4f
                        && IsOcvCalibReliable(g_tBatPackInfo.tCell.wVolMin, g_tBatPackCtrl.tEESpec.byBatType))
                    {
                        /* 电压在OCV曲线陡坡段，查表可靠，执行OCV校准 */
											l_byResult = LookUpTable16Bit(g_tOcvSocTable.szOcv, g_tOcvSocTable.byOcvCount<N_OCV_SOC_MAX?g_tOcvSocTable.byOcvCount:N_OCV_SOC_MAX, g_tBatPackInfo.tCell.wVolMin, &l_byIndex);
											if (SUCCESS == l_byResult)
											{
													 if (g_tOcvSocTable.szOcv[l_byIndex + 1] != g_tOcvSocTable.szOcv[l_byIndex])
													{
															wSocRef = g_tOcvSocTable.szSoc[l_byIndex] + ((uint32_t)(g_tOcvSocTable.szSoc[l_byIndex + 1] - g_tOcvSocTable.szSoc[l_byIndex]) * (uint32_t)(g_tBatPackInfo.tCell.wVolMin - g_tOcvSocTable.szOcv[l_byIndex]) \
																	/ (uint32_t)(g_tOcvSocTable.szOcv[l_byIndex + 1] - g_tOcvSocTable.szOcv[l_byIndex])); 
													}
													else
													{
															 wSocRef = g_tOcvSocTable.szSoc[l_byIndex];   /* 原为 szOcv：相邻两点电压相等时把毫伏值当成了 SOC */
													} 
													/* 只收敛，不跳变(参照 App_BleBMS_01)：OCV 查表结果只更新参考值 wSocRef，显示值 wSocShow 由
													   SocEstimation() 在有电流时按 1.5x/0.5x 因子向参考值收敛。原来查表偏差超过门槛就直接改写显示值，
													   休眠唤醒后显示会突变；而平台区电压对应的 SOC 本就不可靠，不应直接改写用户看到的值。
													   充满/放空端点锁定(SocEstimation)与上位机设 SOC 指令不受此约束。 */
													if(g_tBatPackCtrl.tEESpec.byBatType == FeLi90Ah)
													{
													    if(wSocRef<=2000&&wSocRef>0)
													    {
													        g_tBatPackInfo.wSocRef = wSocRef;
													    }
													    else if(wSocRef<=9000&&wSocRef>2000)
													    {
													        if(ABS((int16_t)wSocRef - (int16_t)g_tBatPackInfo.wSocRef) >= SOC_REF_CORRLIM)
													            g_tBatPackInfo.wSocRef = wSocRef;
													    }
													    else if(wSocRef>9000&&wSocRef<10000)
													    {
													        g_tBatPackInfo.wSocRef = wSocRef;
													    }
													}
													else
													{
													    if(wSocRef<=2000&&wSocRef>0)
													    {
													        g_tBatPackInfo.wSocRef = wSocRef;
													    }
													    else if(wSocRef<=8000&&wSocRef>2000)
													    {
													        if(ABS((int16_t)wSocRef - (int16_t)g_tBatPackInfo.wSocRef) >= SOC_REF_CORRLIM)
													            g_tBatPackInfo.wSocRef = wSocRef;
													    }
													    else if(wSocRef>8000&&wSocRef<10000)
													    {
													        g_tBatPackInfo.wSocRef = wSocRef;
													    }
													}
													*pSocInit = 1;		
											}		
											else
											{
                       // 无法初始化,
													*pSocInit = 2;
													if(l_byIndex>=0 && l_byIndex <g_tOcvSocTable.byOcvCount && l_byIndex <N_OCV_SOC_MAX)
													{
														g_tBatPackInfo.wSocRef =  g_tOcvSocTable.szSoc[l_byIndex];
														/* 查表失败同样只更新参考值，显示值不跳 */
													}                        
											}											
		                }  /* end: no current + cell count done */
                    else if (g_bCellCountDone)
                    {
                        *pSocInit = 3;
                    }
                }
                else
                {
                    *pSocInit = 4;
                    /* AFE 通信失败：保持已恢复的 SOC，不再清零(原来会把显示值直接砸到 0) */
                }
            }
            break;

        default:

            break;

    }

    // 初始化成功, 重新写入到EEPROM
    if (1 == (*pSocInit))
    {
        g_tBatPackCtrl.tEERun.wSocRef = g_tBatPackInfo.wSocRef;
        g_tBatPackCtrl.tEERun.wSocShow = g_tBatPackInfo.wSocShow;
        // l_byResult = byEEMemoryWrite(EE_SOC_ADDR, (uint8_t *)&l_tEESoc, EE_SOC_LEN);
    }
    // 无论失败成功， 初始化参数表
    if ((*pSocInit))
    {
        // SOC参数初始化
        if (!g_tBatPackCtrl.bySocStep)      /* 只在首次初始化因子，避免覆盖已学习容量 */
            SetFactor(BatCapacityCacl());
        g_tBatPackCtrl.bySocStep = l_eSocStep;
        g_fRefSoc = g_tBatPackInfo.wSocRef;
        g_fShowSoc = g_tBatPackInfo.wSocShow;

        //DS3231_ReadTime(&l_tEECurTime.tCurTime);
        //l_byResult = byEEMemoryWrite(EE_CUR_TIME_ADDR, (uint8_t *)&l_tEECurTime, EE_TIME_LEN);
    }

    return l_byResult;
}

#define PRECISION_FACTOR 1000L

/* 把"一次完整充放"测得的容量换算并钳位后再喂给 SetFactor。
   1) 单位：wSingleChgAhrs/wSingleDisChgAhrs 每格 = 0.01Ah，而 SetFactor 期望 0.1Ah
      （与 BatCapacityCacl 返回的 byBatParallel*wBatCapacity 一致），故需 /10。
   2) 钳位：大于额定按额定算，小于额定一半按一半算。端点误触发、中途复位都会得到
      异常小的值，直接用会让 fRefFactor 变大导致 SOC 乱跳，为 0 时更会除零。 */
static uint16_t MeasuredCapClamp(uint16_t wMeasured)
{
    uint16_t wRated = (uint16_t)(g_tBatPackCtrl.tEESpec.byBatParallel * g_tBatPackCtrl.tEESpec.wBatCapacity); /* 0.1Ah */
    uint16_t wCap   = wMeasured / 10;   /* 0.01Ah -> 0.1Ah */

    if (0 == wRated)                   /* EEPROM 异常兜底，避免除零 */
        wRated = (uint16_t)(N_BATT_PARALLEL * N_BATT_CAPACITY);

    if (wCap > wRated)
        wCap = wRated;
    else if (wCap < wRated / 2)
        wCap = wRated / 2;

    return wCap;
}

void SohAccAhCacl(void)
{
    /* SM-06: 原为 uint32_t，每拍浮点增量(0.1389*wAbsCur)被截断且不留余数，
       |I|<0.8A 恒加 0、1.4A 只计约 51%。改 float 后余数得以累积。 */
    static float s_fChgAhrs = 0;
    static float s_fDisChgAhrs = 0;
    static  uint8_t bInitChg =0,bInitDsg=0;
    if (g_tBatPackInfo.wCur < -2)
    {
        // 充电
        s_fChgAhrs += (0.05f * 10/3600) * g_tBatPackInfo.wAbsCur*PRECISION_FACTOR;
        if (s_fChgAhrs >= PRECISION_FACTOR)
        {
            s_fChgAhrs -= PRECISION_FACTOR;
            g_tBatPackCtrl.wSingleChgAhrs++;
            if (g_tBatPackCtrl.wSingleDisChgAhrs > 0)   /* 防 uint16 下溢回绕到 65535 */
                g_tBatPackCtrl.wSingleDisChgAhrs--;
            g_tBatPackCtrl.tEERun.dwChgAhrs++;
        }
        /* 充满 放电清0：移出上面的 if —— 小电流下 0.01Ah 增量很久才满一次，
           端点处理若留在里面会长时间不执行。 */
        if (s_bFullLatch)
        {
            g_tBatPackCtrl.wSingleDisChgAhrs = 0;
            bInitChg = 1;
            if(bInitDsg)
            {
                SetFactor(MeasuredCapClamp(g_tBatPackCtrl.wSingleChgAhrs));//放空充满一次的容量
                bInitDsg =0;
            }
        }
    }
    else if (g_tBatPackInfo.wCur > 2)
    {
        // 放电
        s_fDisChgAhrs += (0.05f * 10/3600) * g_tBatPackInfo.wAbsCur*PRECISION_FACTOR;
        if (s_fDisChgAhrs >= PRECISION_FACTOR)
        {
            s_fDisChgAhrs -= PRECISION_FACTOR;
            g_tBatPackCtrl.wSingleDisChgAhrs++;
            if (g_tBatPackCtrl.wSingleChgAhrs > 0)      /* 防 uint16 下溢回绕到 65535 */
                g_tBatPackCtrl.wSingleChgAhrs--;
            g_tBatPackCtrl.tEERun.dwDisChgAhrs++;
        }
        // 放空 充电清0（同上，移出增量判断）
        if (s_bEmptyLatch)
        {
            g_tBatPackCtrl.wSingleChgAhrs = 0;
            bInitDsg = 1;
            if(bInitChg)
            {
                SetFactor(MeasuredCapClamp(g_tBatPackCtrl.wSingleDisChgAhrs));//充满放空一次的容量
                bInitChg =0;
            }
        }
    }

    /* wBatCapacity 可经 Modbus 写成 0 -> 整数除零 */
    if (g_tBatPackCtrl.tEESpec.wBatCapacity > 0)
        g_tBatPackCtrl.tEERun.dvBatCycleCnt =  (g_tBatPackCtrl.tEERun.dwChgAhrs+g_tBatPackCtrl.tEERun.dwDisChgAhrs)/g_tBatPackCtrl.tEESpec.wBatCapacity/20;
}

uint16_t BatCapacityCacl(void)
{
    /* SM-07: 原式三处问题 —— dwChgAhrs 每格 0.01Ah 而 wBaseCap 单位 0.1Ah(十倍单位错，
       衰减放大 10 倍)、wBaseCap/wHoldingTime 为 0 时整数除零、结果可为负再转 uint16 回绕。 */
    uint16_t wBaseCap = (uint16_t)(g_tBatPackCtrl.tEESpec.byBatParallel * g_tBatPackCtrl.tEESpec.wBatCapacity); /* 0.1Ah */
    uint32_t dwFullCycles;
    float    fCap;

    if (0 == wBaseCap)
        wBaseCap = (uint16_t)(N_BATT_PARALLEL * N_BATT_CAPACITY);
    if (0 == g_tBatPackCtrl.tEESpec.wHoldingTime)
        return wBaseCap;                       /* 无循环寿命参数则不做衰减 */

    dwFullCycles = (g_tBatPackCtrl.tEERun.dwChgAhrs / 10u) / wBaseCap;   /* 0.01Ah->0.1Ah 后折算满充次数 */
    fCap = wBaseCap * (1.0f - N_PACK_LOOP_DEC * (float)dwFullCycles / g_tBatPackCtrl.tEESpec.wHoldingTime);

    /* 与学习路径 MeasuredCapClamp 一致：钳位到 [额定/2, 额定] */
    if (fCap > (float)wBaseCap)        fCap = (float)wBaseCap;
    else if (fCap < wBaseCap / 2.0f)   fCap = wBaseCap / 2.0f;
    return (uint16_t)fCap;
}

void SOC_WakeupCalibrate(void)
{
    /* Reset SOC init state to force OCV-SOC table lookup on next estimate.
     * Used after wake-up from sleep since coulomb counter was stopped. */
    g_tBatPackCtrl.bySocInit = 0;
    /* 不重置 bySocStep：它是「因子已初始化」的标记，重置会让唤醒后 SetFactor 覆盖已学习容量 */
//    g_tBatPackCtrl.bySocStep = 0;
    g_fRefSoc = g_tBatPackInfo.wSocRef;
    g_fShowSoc = g_tBatPackInfo.wSocShow;
    s_bFullLatch  = false;
    s_bEmptyLatch = false;
}

void SocEstimation(void)
{
    static uint16_t s_wLastSoc = 0;
    static uint8_t hcnt, lcnt= 0;
    static bool soc=false;
		
    if (!g_tBatPackCtrl.bySocInit)
    {
				if(!soc)
				{
					l_bAfeInit=false;
					g_u64SocTickMs=GetTick_ms();
					soc=true;
					s_bFullLatch  = false;  /* clear endpoint latches on re-init */
					s_bEmptyLatch = false;
				}
        SOC_Init(&g_tBatPackCtrl.bySocInit);         // 初始化SOC

        return;
    }
		if(soc)
			soc=false;

        SohAccAhCacl();
        // 在SocShow 和 SocRef接近时，两个因子一致
        if (abs(g_tBatPackInfo.wSocRef - g_tBatPackInfo.wSocShow) < 300)
        {
            g_tSocParam.fShowFactor = g_tSocParam.fRefFactor;
        }
        else
        {
            // 放电
            if (g_tBatPackInfo.wCur > 0)
            {
                if (g_tBatPackInfo.wSocShow > g_tBatPackInfo.wSocRef)
                {
                    // 放电时，需要SocShow快速下降接近SocRef
                    g_tSocParam.fShowFactor = g_tSocParam.fRefFactor * 1.5f;
                }
                else
                {
                    // 放电时，需要SocShow缓慢下降接近SocRef
                    g_tSocParam.fShowFactor = g_tSocParam.fRefFactor * 0.5f;
                }
            }
            else
            {
                if (g_tBatPackInfo.wSocShow > g_tBatPackInfo.wSocRef)
                {
                    g_tSocParam.fShowFactor = g_tSocParam.fRefFactor * 0.5f;
                }
                else
                {
                    // 充电时，需要SocShow快速上升接近SocRef
                    g_tSocParam.fShowFactor = g_tSocParam.fRefFactor * 1.5f;
                }
            }
        }


        // 电流积分计算SOC        50ms计算一次
        g_fRefSoc += g_fSampleCur * g_tSocParam.fRefFactor * -1000;   // 充电为负 SOC增加
        g_fShowSoc += g_fSampleCur * g_tSocParam.fShowFactor * -1000; // 放电为正 SOC减少


       

        if (s_bFullLatch && g_tBatPackInfo.eCtrlMode == eBmQdsg
            && g_tBatPackInfo.tCell.wVolMax < g_tFaultDataParam.tCellVolt[2].wLowerVal)
        {
            s_bFullLatch = false;   // 放电且最高单体回落，满充解除，恢复向下计量
        }
        if (s_bEmptyLatch && g_tBatPackInfo.eCtrlMode == eBmQchg
            && g_tBatPackInfo.tCell.wVolMin > g_tFaultDataParam.tCellVolt[5].wLowerVal)
        {
            s_bEmptyLatch = false;  // 充电且最低单体回升，放空解除，恢复向上计量
        }
        if (g_tBatPackInfo.eCtrlMode == eBmQchg)
        {
            if (g_tBatPackInfo.tCell.wVolMax > g_tBatPackCtrl.tEESpec.wCellVolMax|| g_tBatPackInfo.tCell.wVolMax >  g_tFaultDataParam.tCellVolt[2].wUpperVal)
            {
                if (hcnt++ > 20)
                {
                    hcnt = 0;
                    s_bFullLatch  = true;
                    s_bEmptyLatch = false;
                }
            }
            else
            {
                hcnt = 0;
                if (!s_bFullLatch && g_fShowSoc >= 9900)
            {
                g_fShowSoc = 9900;
                g_fRefSoc = 9900;
                }
            }
        }
        else if (g_tBatPackInfo.eCtrlMode == eBmQdsg)
        {
            if (g_tBatPackInfo.tCell.wVolMin < g_tBatPackCtrl.tEESpec.wCellVolMin || g_tBatPackInfo.tCell.wVolMin <g_tFaultDataParam.tCellVolt[5].wUpperVal )
            {
                if (lcnt++ > 20)
                {
                    lcnt = 0;
                    s_bEmptyLatch = true;
                    s_bFullLatch  = false;
                }
            }
            else
            {
                lcnt = 0;
                if (!s_bEmptyLatch && g_fShowSoc <= 100)
            {
                g_fShowSoc = 100;
                g_fRefSoc = 100;
                }
            }
        }
        else
        {
					/* SM-10: 离开充/放电模式时清端点去抖，避免跨模式零散样本累积到 21 次误触发 */
					hcnt = 0;
					lcnt = 0;
					if (g_fRefSoc > 10000)
					{
							g_fRefSoc = 10000;
					}
					else if (g_fRefSoc < 0)
					{
							g_fRefSoc = 0;
					}
					if (g_fShowSoc > 10000)
					{
							g_fShowSoc = 10000;
					}
					else if (g_fShowSoc < 0)
					{
							g_fShowSoc = 0;
					}
				}
        if (s_bFullLatch)
        {
            g_fShowSoc = 10000;     // 充满后不允许浮充：恒定100%
            g_fRefSoc  = 10000;
        }
        else if (s_bEmptyLatch)
        {
            g_fShowSoc = 0;         // 放空后不允许回退：恒定0%
            g_fRefSoc  = 0;
        }
        else
        {
            /* SM-10: !(x>=0) 先行，NaN 落进第一分支被钳到 0；
               原写法 NaN 既不 >10000 也不 <0，会被原样赋给 wSocRef/wSocShow。 */
            if (!(g_fRefSoc  >= 0.0f)) g_fRefSoc  = 0.0f; else if (g_fRefSoc  > 10000.0f) g_fRefSoc  = 10000.0f;
            if (!(g_fShowSoc >= 0.0f)) g_fShowSoc = 0.0f; else if (g_fShowSoc > 10000.0f) g_fShowSoc = 10000.0f;
        }
        g_tBatPackInfo.wSocRef = g_fRefSoc;
        g_tBatPackInfo.wSocShow = g_fShowSoc;
				g_tBatPackCtrl.tEERun.wSocRef = g_tBatPackInfo.wSocRef;
				g_tBatPackCtrl.tEERun.wSocShow = g_tBatPackInfo.wSocShow;
        // SOC每变化3%保存一次
        if (abs(s_wLastSoc - g_tBatPackInfo.wSocRef) > 300)
        {
            s_wLastSoc = g_tBatPackInfo.wSocRef;
            // byEEMemoryWrite(EE_RUN_ADDR, (uint8_t *)& g_tBatPackCtrl.tEERun, EE_RUN_LEN);
        }
    }

/**********************************************************************************************
 * EOF
**********************************************************************************************/
