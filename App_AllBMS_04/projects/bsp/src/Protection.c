#include"Protection.h"
/* 新板已移除 CAN */

uint16_t	usUVDelayCnt = 0;			// 单节UV恢复延时计数
uint16_t	usUVRDelayCnt = 0;			// 单节UV恢复延时计数
uint16_t	usOVRDelayCnt = 0;			// 单节OV恢复延时计数

uint16_t	usUTCDelayCnt = 0;     //充电低温保护延时计时
uint16_t	usUTCRDelayCnt = 0;     //充电低温恢复延时计时
uint16_t	usOTCDelayCnt = 0;     //充电高温保护延时计时
uint16_t	usOTCRDelayCnt = 0;     //充电高温恢复延时计时

uint16_t	usUTDDelayCnt = 0;     //放电低温保护延时计时
uint16_t	usUTDRDelayCnt = 0;     //放电低温恢复延时计时
uint16_t	usOTDDelayCnt = 0;     //放电高温保护延时计时
uint16_t	usOTDRDelayCnt = 0;     //放电高温恢复延时计时

uint16_t	usVDiffDelayCnt = 0;     //压差3级保护延时计时
uint16_t	usVDiffRDelayCnt = 0;     //压差3级恢复延时计时

uint16_t	usOCCDelayCnt[N_OC_LEVEL] = {0};	// 充电过流 1/2/3 级触发延时计数
uint16_t	usOCDDelayCnt[N_OC_LEVEL] = {0};	// 放电过流 1/2/3 级触发延时计数
/* 三级反时限跳闸拍数:阈值越高跳得越快。下标 0/1/2 = 保护 1/2/3 级 */
static const uint16_t c_wOccTripCnt[N_OC_LEVEL] = { OCC_L1_DELAY_CNT, OCC_L2_DELAY_CNT, OCC_L3_DELAY_CNT };
static const uint16_t c_wOcdTripCnt[N_OC_LEVEL] = { OCD_L1_DELAY_CNT, OCD_L2_DELAY_CNT, OCD_L3_DELAY_CNT };
uint16_t	usOCC1RDelayCnt = 0;			// OCC1恢复延时计数
uint16_t	usOCD1RDelayCnt = 0;			// OCD1恢复延时计数
uint16_t	usOCC2RDelayCnt = 0;			// OCC2恢复延时计数
uint16_t	usOCD2RDelayCnt = 0;			// OCD2恢复延时计数

uint8_t waitpro = 0;

static ScdRecoveryState g_eScdState = SCD_STATE_IDLE;
static uint64_t g_u64ScdTimer = 0;
static uint8_t  g_byScdRetryCount = 0;
bool g_bScdRecoveryActive = false;
bool g_bMosReady = false;   /* 首次有效采样完成前不得开通路，见 Protection_handle 末尾 */

/* 统一三级电压框架状态(文件级) */
static bool s_bChgL2       = false;   // 充电2级(容量参考):cell 达 tCellVolt[1]
static bool s_bDsgL2       = false;   // 放电2级(容量参考):cell 达 tCellVolt[4]
static bool s_bChgCutAlarm = false;   // 充电截止告警:cell 达 wCellVolMax
static bool s_bDsgCutAlarm = false;   // 放电截止告警:cell 达 wCellVolMin
static bool Load_IsRemoved(void);     // 前置声明(定义在文件后部,ProtectUV/ProtectSCD 均调用)

bool CleanFlg(AFE_ProtectType AFE_Protect)
{

  switch (AFE_Protect)
  {
  case AFE_FLAG_UV:
    g_AfeRegs.R0.bitmap.CUV = 0;
    break;
      case AFE_FLAG_OV:
     g_AfeRegs.R0.bitmap.COV = 0;
    break;
      case AFE_FLAG_OCD1:
     g_AfeRegs.R0.bitmap.OCD1 = 0;
    break;
      case AFE_FLAG_OCD2:
  g_AfeRegs.R0.bitmap.OCD2 = 0;
    break;
      case AFE_FLAG_OCC1:
  g_AfeRegs.R0.bitmap.OCC1 = 0;
    break; 
          case AFE_FLAG_OCC2:
  g_AfeRegs.R0.bitmap.OCC2 = 0;
    break;
      case AFE_FLAG_SCD:
  g_AfeRegs.R0.bitmap.SCD = 0;
    break;
  default:
    break;
  }
	while(!DVC1124_WriteRegs(AFE_ADDR_R(0),1))
  {
      return ERROR;
  }
  return SUCCESS;
}

bool CellNum_Config(uint8_t num)
{
#if (BMS_MODEL == MODEL_17S100AQ)
  /* 17S: Use lookup table for cells 14-17 */
  uint8_t cm_l_table[] = {0x55, 0xD5, 0xF5, 0xFD, 0x54, 0xD4, 0xF4, 0xFC, 0xFE};

  if (num >= 4 && num <= 17)
  {
    if (num >= 14 && num <= 17)
    {
      g_AfeRegs.R106.CM_H = cm_l_table[17 - num];
      g_AfeRegs.R107.CM_M = 0x54;
      g_AfeRegs.R108.CM_L = 0;
    }
    else if (num >= 9 && num <= 13)
    {
      g_AfeRegs.R106.CM_H = 0xFF;
      g_AfeRegs.R107.CM_M = cm_l_table[17 - num];
      g_AfeRegs.R108.CM_L = 0;
    }
    else if (num >= 5 && num <= 8)
    {
      g_AfeRegs.R106.CM_H = 0xFF;
      g_AfeRegs.R107.CM_M = 0xFF;
      g_AfeRegs.R108.CM_L = (1 << 8) - (1 << num);
    }
    return DVC1124_WriteRegs(AFE_ADDR_R(106), 3);
  }
  else
    return ERROR;
#else
  /* 24S: Use direct bit calculation */
  if (num >= 4 && num <= 24)
  {
    if (num >= 17 && num <= 24)
    {
      g_AfeRegs.R106.CM_H = (1 << 8) - (1 << (num - 16));
      g_AfeRegs.R107.CM_M = 0;
      g_AfeRegs.R108.CM_L = 0;
    }
    else if (num >= 9 && num <= 16)
    {
      g_AfeRegs.R106.CM_H = 0xFF;
      g_AfeRegs.R107.CM_M = (1 << 8) - (1 << (num - 8));
      g_AfeRegs.R108.CM_L = 0;
    }
    else if (num >= 4 && num <= 8)
    {
      g_AfeRegs.R106.CM_H = 0xFF;
      g_AfeRegs.R107.CM_M = 0xFF;
      g_AfeRegs.R108.CM_L = (1 << 4) - (1 << (num - 4));
    }
    return DVC1124_WriteRegs(AFE_ADDR_R(106), 3);
  }
  else
    return ERROR;
#endif
}

/**
	* @说明	一级放电过流配置
	* @参数	u16 阈值 250-63750uv 步进 250uv
					u16 DLY  8-2040ms 步进 8ms
	* @返回值	成功/失败
	* @注	
*/
float ReverseCurrent(u16 nfCurrent)
{
    float cal_current;
    cal_current  = ((uint32_t)nfCurrent<<12) / g_tBatPackCtrl.tEESpec.wCapVoltOffset;
    cal_current += (g_tBatPackCtrl.tEESpec.wBatCurOffset + g_wBatCurDrift);
    return cal_current;
}

bool OCD1_Config(u16 TH,u16 DLY){
uint32_t u32TH;
if (TH == 0)
{
  u32TH = 0;
}
else{
  u32TH  =(uint32_t)ReverseCurrent(TH) * CurrentSenseResistance_mR * 100 - CURoffset; 
}

if(u32TH>63750)
    TH =  63750;
else
    TH =  u32TH;
if(TH>=250&&TH<=63750&&DLY>=8&&DLY<=2040){//未超量程
g_AfeRegs.R89.OCD1T=TH/250;
g_AfeRegs.R91.OCD1D=DLY/8-1;
return DVC1124_WriteRegs(AFE_ADDR_R(89),1)&DVC1124_WriteRegs(AFE_ADDR_R(91),1);
}
else if(TH==0){
g_AfeRegs.R89.OCD1T=0;
return DVC1124_WriteRegs(AFE_ADDR_R(89),1);
}
else
return ERROR;
}
/**
	* @说明	二级放电过流配置
	* @参数	u16 TH 4-256mv 步进4mv
					u16 DLY 4-1020ms 步进4ms
					bool enable enable/disable
	* @返回值	成功/失败
	* @注	
*/
bool OCD2_Config(u16 TH,u16 DLY,bool enable){//
    
TH = (u16)ReverseCurrent(TH) * CurrentSenseResistance_mR/10;
if(TH>256)//最大值
       TH=256; 
if(!enable){//关闭OCD2
	g_AfeRegs.R94.OCD2E=0;
	return DVC1124_WriteRegs(AFE_ADDR_R(94),1);
}
else{
	if(TH<=256&&DLY<=1020){//未超量程
	g_AfeRegs.R94.OCD2T=TH/4-1;
	g_AfeRegs.R96.OCD2D=DLY/4-1;
	g_AfeRegs.R94.OCD2E=enable;
	return DVC1124_WriteRegs(AFE_ADDR_R(94),1)&DVC1124_WriteRegs(AFE_ADDR_R(96),1);
	}
	else
	return ERROR;
}
}
/**
	* @说明	一级充电过流配置
	* @参数	u16 阈值 250-63750uv 步进 250uv
					u16 DLY  8-2040ms 步进 8ms
	* @返回值	成功/失败
	* @注	
*/
bool OCC1_Config(u16 TH,u16 DLY){
 uint32_t u32TH;
 if (TH == 0)
{
  u32TH = 0;
}
else{
  u32TH  =(u16)ReverseCurrent(TH) * CurrentSenseResistance_mR * 100 - CURoffset; 
}
if(u32TH>63750)
    TH =  63750;
else
    TH =  u32TH;
if(TH>=250&&TH<=63750&&DLY>=8&&DLY<=2040){//未超量程
g_AfeRegs.R90.OCC1T=TH/250;
g_AfeRegs.R92.OCC1D=DLY/8-1;
return DVC1124_WriteRegs(AFE_ADDR_R(90),1)&DVC1124_WriteRegs(AFE_ADDR_R(92),1);
}
else if(TH==0)//关闭
{
g_AfeRegs.R90.OCC1T=0;
return DVC1124_WriteRegs(AFE_ADDR_R(90),1);
}
else
return ERROR;
}
/**
	* @说明	二级充电过流配置
	* @参数	u16 TH 4-128mv 步进4mv
					u16 DLY 4-1020ms 步进4ms
					bool enable enable/disable
	* @返回值	成功/失败
	* @注	
*/
bool OCC2_Config(u16 TH,u16 DLY,bool enable){//
    TH = (u16)ReverseCurrent(TH) * CurrentSenseResistance_mR/10;
    if(TH>128)//最大值
       TH=128; 
if(!enable){//关闭OCC2
	g_AfeRegs.R95.OCC2E=0;
	return DVC1124_WriteRegs(AFE_ADDR_R(95),1);
}
else{
	if(TH<=128&&DLY<=1020){//未超量程
	g_AfeRegs.R95.OCC2T=TH/4-1;
	g_AfeRegs.R97.OCC2D=DLY/4-1;
	g_AfeRegs.R95.OCC2E=enable;
	return DVC1124_WriteRegs(AFE_ADDR_R(95),1)&DVC1124_WriteRegs(AFE_ADDR_R(97),1);
	}
	else
	return ERROR;
}
}

/**
	* @说明	过压配置
	* @参数	u16 TH 501-4595mv 步进1mv
					u16 DLY 200-8000ms 200-1000步进100, 1000-8000步进1000
	* @返回值	成功/失败
	* @注	
*/
bool OV_Config(u16 TH,u16 DLY,bool enable){
	if(!enable)
	{
		g_AfeRegs.R112.COVT_H=0;
		g_AfeRegs.R113.COVT_L=0;
		return DVC1124_WriteRegs(AFE_ADDR_R(112),2);
	}
	else
	{
	if(TH>500&&TH<=4595&&DLY>=200&&DLY<=8000){//未超量程
		TH=TH-500;
		if(DLY>1000)//1s以上步进1s
		g_AfeRegs.R113.COVD=DLY/1000+7;	
		else
		g_AfeRegs.R113.COVD=DLY/100-2;	//1s以下步进100ms	
	g_AfeRegs.R112.COVT_H=TH>>4;//u12 高8位
	g_AfeRegs.R113.COVT_L=TH&0x0f;//u12 低4位
	return DVC1124_WriteRegs(AFE_ADDR_R(112),2);
	}
	else
	return ERROR;
	}
}
/**
	* @说明	欠压配置
	* @参数	u16 TH 1-4095mv 步进1mv
					u16 DLY 200-8000ms 200-1000步进100, 1000-8000步进1000
	* @返回值	成功/失败
	* @注	
*/
bool UV_Config(u16 TH,u16 DLY,bool enable){
	if(!enable)
	{
		g_AfeRegs.R114.CUVT_H=0;
		g_AfeRegs.R115.CUVT_L=0;
		return DVC1124_WriteRegs(AFE_ADDR_R(114),2);
	}
	else{
	if(TH>=1&&TH<=4095&&DLY>=200&&DLY<=8000){//未超量程
		if(DLY>1000)//1s以上步进1s
		g_AfeRegs.R115.CUVD=DLY/1000+7;	
		else
		g_AfeRegs.R115.CUVD=DLY/100-2;//1s以下步进100ms	
		g_AfeRegs.R114.CUVT_H=TH>>4;//u12 高8位
		g_AfeRegs.R115.CUVT_L=TH&0x0f;//u12 低4位
		return DVC1124_WriteRegs(AFE_ADDR_R(114),2);
	}
	else
	return ERROR;
	}

}
/**
	* @说明	放电短路配置
	* @参数	u16 阈值 10-640mv 步进 10mv
					float DLY  0-1992us 步进 7.81us
	* @返回值	成功/失败
	* @注	
*/
bool SCD_Config(u16 TH,float DLY,bool enable){
    
    TH = (u16)ReverseCurrent(TH) * CurrentSenseResistance_mR/10;    
    if(TH>310)//最大值
       TH=310; 
	if(!enable){//关闭SCD
		g_AfeRegs.R98.SCDE=0;
		return DVC1124_WriteRegs(AFE_ADDR_R(98),1);
	}
	else{
		if(TH>=10&&TH<=310&&DLY<=1992){//未超量程
		g_AfeRegs.R98.SCDT=TH/10;
		g_AfeRegs.R99.SCDD=DLY/7.81f;
		g_AfeRegs.R98.SCDE=enable;
		return DVC1124_WriteRegs(AFE_ADDR_R(98),2);
		}
		else
		return ERROR;
}

}

/**
	* @说明	功能参数配置
	* @参数	
	* @返回值	
	* @注	
*/
bool AFEParam_Config(void){
  bool Result = SUCCESS;

  if (CellNum_Config(g_tBatPackCtrl.tEESpec.byPackCell) == ERROR) //串数
    Result = ERROR;
  if (OCD1_Config(0, 2000) == ERROR) //  一级放电过流关闭，使用软件方式
    Result = ERROR;
  if (OCC1_Config(0, 2000) == ERROR) //一级充电过流关闭，使用软件方式
    Result = ERROR;
  if (OV_Config(g_tFaultDataParam.tCellVolt[2].wUpperVal>g_tBatPackCtrl.tEESpec.wCellVolMax?g_tBatPackCtrl.tEESpec.wCellVolMax:g_tFaultDataParam.tCellVolt[2].wUpperVal, OV_DELAY_CNT, ENABLE) == ERROR) // 3750mv 2000ms 过压
    Result = ERROR;
  if (UV_Config(g_tFaultDataParam.tCellVolt[5].wUpperVal<g_tBatPackCtrl.tEESpec.wCellVolMin?g_tBatPackCtrl.tEESpec.wCellVolMin:g_tFaultDataParam.tCellVolt[5].wUpperVal, UV_DELAY_CNT, ENABLE) == ERROR) // 2300mv 2000ms   欠压
    Result = ERROR;
  if (SCD_Config(2*g_tBatPackCtrl.tEESpec.wPackDischgMax>2*PACK_DSG_MAX_CUR?2*PACK_DSG_MAX_CUR:2*g_tBatPackCtrl.tEESpec.wPackDischgMax, 12, ENABLE) == ERROR) // 150mv 0ms ��路600A
    Result = ERROR;
  if (OCD2_Config(g_tBatPackCtrl.tEESpec.wPackDischgMax, 500, ENABLE) == ERROR) //  500ms 二级放电过流 220A
    Result = ERROR;
  if (OCC2_Config(g_tBatPackCtrl.tEESpec.wPackChgMax, 500, ENABLE) == ERROR) //  500ms 二级充电过流 220A
    Result = ERROR;
  CleanError();
   return Result;
}
/**
	* @˵��	�������ܲδ���
	* @����	
	* @����ֵ	
	* @ע	
*/
uProFlgVal pro_flg;
static bool s_bReChgInhibit = false;   // 复充禁止锁存：过压后禁充(掉电不保存)



/**
	* @说明	预充驱动开关
	* @参数	bool 开/关
	* @返回值	成功/失败
	* @注	
*/
bool PCHG_FETControl(bool abel){

	g_AfeRegs.R81.PCHGC=abel;

	return DVC1124_WriteRegs(AFE_ADDR_R(81),1);
}
/**
	* @说明	预放驱动开关
	* @参数	bool 开/关
	* @返回值	成功/失败
	* @注	
*/
bool PDSG_FETControl(bool abel){

	g_AfeRegs.R81.PDSGC=abel;

	return DVC1124_WriteRegs(AFE_ADDR_R(81),1);
}

/**
	* @说明	充电驱动开关
	* @参数	u8 模式
	* @返回值	成功/失败
	* @注	
*/
bool CHG_FETControl(u8 mode){
	bool bRet;

	if(mode==2)
	g_AfeRegs.R84.CBDM=0;

	/* 新板：MCU 侧充电总使能(PC4)与 AFE R81.CHGC 串联。
	 * 关断：先撤 MCU 使能再关 AFE —— 最快进入安全态，不依赖 I2C 事务成功。
	 * 开通：先配好 AFE 再给 MCU 使能 —— 避免 AFE 状态未定就放行电流。
	 * FET_Close_BFCO(=2) 是"关闭但允许续流时自动开启"，故仍保持 MCU 使能。 */
	if (FET_Close == mode)
		GPIO_ResetBits(MCHG_EN_PORT, MCHG_EN_PIN);

	g_AfeRegs.R81.CHGC=mode;
	bRet = DVC1124_WriteRegs(AFE_ADDR_R(81),4);

	if (FET_Close != mode)
		GPIO_SetBits(MCHG_EN_PORT, MCHG_EN_PIN);

	return bRet;
}

/**
	* @说明	放电驱动开关
	* @参数	u8 模式
	* @返回值	成功/失败
	* @注	
*/
bool DSG_FETControl(u8 mode){
	bool bRet;

	if(mode==2)
	g_AfeRegs.R83.DBDM=0;

	/* 放电侧同理：MCU 总使能 = MDsgEnCt(PD8)，与 AFE R81.DSGC 串联 */
	if (FET_Close == mode)
		GPIO_ResetBits(MDSG_EN_PORT, MDSG_EN_PIN);

	g_AfeRegs.R81.DSGC=mode;
	bRet = DVC1124_WriteRegs(AFE_ADDR_R(81),3);

	if (FET_Close != mode)
		GPIO_SetBits(MDSG_EN_PORT, MDSG_EN_PIN);

	return bRet;
}



bool dsg,chg,pdsg;
void Fet_Status(void)
{
  
	if (DVC1124_ReadRegs(AFE_ADDR_R(6), 1))
	{
		if (g_AfeRegs.R4_6.DSGF)
		{
			dsg = true;
		}
		else
		{
			dsg = false;
		}

		if (g_AfeRegs.R4_6.CHGF)
		{
			chg = true;
		}
		else
		{
      chg = false;
    }
    if (g_AfeRegs.R4_6.PDSGF)
    {
      pdsg = true;
    }
    else
    {

      pdsg = false;
    }
  }

  if (g_tBatPackInfo.tBmDiagVal.tBits.u1AfeCommFlg == 0)
  {
    g_tDiagnosticMsg.uRelaySt.tBits.bPos = chg;
    g_tDiagnosticMsg.uRelaySt.tBits.bNeg = dsg;
		g_tDiagnosticMsg.uRelaySt.tBits.bPre = pdsg;
  }
  
 

}

void MosCtrl(void)
{
	if(eBmDiag==g_tBatPackInfo.eCtrlMode)
	{
		/* 诊断模式不自动恢复(设计如此)，但硬件保护优先 —— AFE 硬件已报故障时
		   不再维持强制导通，把控制权交还硬件。只关断、不重开，故不破坏语义。 */
		if (g_AfeRegs.R0.bitmap.SCD  || g_AfeRegs.R0.bitmap.OCD2 || g_AfeRegs.R0.bitmap.OCC2
		 || g_AfeRegs.R0.bitmap.COV  || g_AfeRegs.R0.bitmap.CUV)
		{
			if (dsg) { dsg = 0; DSG_FETControl(FET_Close); }
			if (chg) { chg = 0; CHG_FETControl(FET_Close); }
		}
		return;
	}
	if (!g_bMosReady)      /* 首次有效采样完成前一律不开通路 */
	{
		if (chg)  { chg = 0;  CHG_FETControl(FET_Close); }
		if (dsg)  { dsg = 0;  DSG_FETControl(FET_Close); }
		if (pdsg) { pdsg = 0; PDSG_FETControl(false); }
		return;
	}
	if(eBmPowerOff==g_tBatPackInfo.eCtrlMode)
  {
    CHG_FETControl(FET_Close);
    DSG_FETControl(FET_Close);
    PDSG_FETControl(false);
  }
  else
  {
  static uint64_t pdsg_time = 0;
  if (!g_bScdRecoveryActive)
  {
  if ((pro_flg.tBits.ShortFlg || g_tBatPackInfo.tBmDiagVal.tBits.u1AfeCommFlg || pro_flg.tBits.Uv_Flg || pro_flg.tBits.Ocd1_Flg || pro_flg.tBits.Ocd2_Flg  || pro_flg.tBits.Utd_Flg || pro_flg.tBits.Otd_Flg || pro_flg.tBits.DiffV_Flg
  || (waitpro &(0x01 << waitpro_temp)) || (waitpro & (0x01 << waitpro_Vol)))&&!bCHGING)
  {
    if (dsg)
    {
      dsg = 0;
      DSG_FETControl(FET_Close);
    }
    if (pdsg && GetTick_ms()  > pdsg_time + 500) //预放超时
    {
       pdsg = 0;
        PDSG_FETControl(false);
    }
  }
  else
  {
    if (!dsg)
    {
      
      if (!pdsg)
      {
        pdsg_time = GetTick_ms();
        pdsg = 1;
        PDSG_FETControl(true);
          }
          else if (GetTick_ms() > pdsg_time + 200)
      {
        pdsg = 0;
        PDSG_FETControl(false);
        dsg = 1;
        DSG_FETControl(FET_OPEN);
      }
        }else if(pdsg)
        {
          pdsg = 0;
          PDSG_FETControl(false);
    }
  }
 }
  if ((pro_flg.tBits.Ov_Flg || s_bReChgInhibit|| pro_flg.tBits.Occ1_Flg || g_tBatPackInfo.tBmDiagVal.tBits.u1AfeCommFlg || pro_flg.tBits.Occ2_Flg || pro_flg.tBits.DiffV_Flg || pro_flg.tBits.Utc_Flg 
  || pro_flg.tBits.Otc_Flg || (waitpro &(0x01 << waitpro_temp)) || (waitpro & (0x01 << waitpro_Vol)))&&!bDSGING)
  {
    if (chg)
    {
      chg = 0;
      CHG_FETControl(FET_Close);
    }
  }
  else
  {
    if (!chg)
    {
      chg = 1;
      CHG_FETControl(FET_OPEN);
    }
  }
}
  
}

/* 通用去抖锁存:bCond 连续满 byTrip 次置位;连续不满 byRel 次清位 */
static void VGrd_Latch(bool *pbLatch, uint8_t *pbyCnt, bool bCond, uint8_t byTrip, uint8_t byRel)
{
	if (bCond)
	{
		if (!*pbLatch) { if (++(*pbyCnt) >= byTrip) { *pbLatch = true;  *pbyCnt = 0; } }
		else           { *pbyCnt = 0; }
	}
	else
	{
		if (*pbLatch)  { if (++(*pbyCnt) >= byRel)  { *pbLatch = false; *pbyCnt = 0; } }
		else           { *pbyCnt = 0; }
	}
}

/* 分级告警锁存：每项两档，各自独立去抖 */
typedef struct { bool bL1, bL2; uint8_t byC1, byC2; } tAlmLatch;

/* 两档分级告警：bRising 为真时"越大越严"(val>Upper 触发、val<Lower 恢复)，为假时反之
   —— 与本工程"Upper=触发、Lower=恢复"的既有约定一致(欠压/低温档 Upper 比 Lower 小是刻意的)。
   三元式给数值回差，VGrd_Latch 给时间去抖(触发2拍/释放3拍)。
   bValid=false(采样失效)或 Upper==0(该档禁用) 时该档恒不触发。返回 0/1/2。 */
static uint8_t Alm_Grade2(tAlmLatch *pt, int32_t lVal,
                          int32_t lUp1, int32_t lLo1,
                          int32_t lUp2, int32_t lLo2, bool bRising, bool bValid)
{
	bool bC1, bC2;

	if (bRising)
	{
		bC1 = bValid && (0 != lUp1) && (pt->bL1 ? (lVal > lLo1) : (lVal > lUp1));
		bC2 = bValid && (0 != lUp2) && (pt->bL2 ? (lVal > lLo2) : (lVal > lUp2));
	}
	else
	{
		bC1 = bValid && (0 != lUp1) && (pt->bL1 ? (lVal < lLo1) : (lVal < lUp1));
		bC2 = bValid && (0 != lUp2) && (pt->bL2 ? (lVal < lLo2) : (lVal < lUp2));
	}

	VGrd_Latch(&pt->bL1, &pt->byC1, bC1, VGRD_TRIP_CNT, VGRD_REL_CNT);
	VGrd_Latch(&pt->bL2, &pt->byC2, bC2, VGRD_TRIP_CNT, VGRD_REL_CNT);

	return pt->bL2 ? 2u : (pt->bL1 ? 1u : 0u);
}

/* 统一三级电压框架(充放对称)：2级(容量参考,仅标志)、软件总压3级(置Ov/Uv,清位交ProtectOV/UV)、截止(仅告警)。
   单体3级(=AFE COV/CUV)由硬件置 Ov_Flg/Uv_Flg,不在此处理。触发阈值==0 表示该档禁用。 */
void ProtectVoltGraded(void)
{
	static uint8_t byChgL2Cnt = 0, byDsgL2Cnt = 0, byChgCutCnt = 0, byDsgCutCnt = 0;
	static uint8_t byOvTotCnt = 0, byUvTotCnt = 0;

	uint16_t wVolMax = g_tBatPackInfo.tCell.wVolMax;
	uint16_t wVolMin = g_tBatPackInfo.tCell.wVolMin;
	uint16_t wBatV   = g_tBatPackInfo.wBatVolt;

	uint16_t wChgL2  = g_tFaultDataParam.tCellVolt[1].wUpperVal;   /* 充电2级 */
	uint16_t wDsgL2  = g_tFaultDataParam.tCellVolt[4].wUpperVal;   /* 放电2级 */
	uint16_t wChgCut = g_tBatPackCtrl.tEESpec.wCellVolMax;         /* 充电截止(单体上限) */
	uint16_t wDsgCut = g_tBatPackCtrl.tEESpec.wCellVolMin;         /* 放电截止(单体下限) */
	uint16_t wOvTot  = g_tFaultDataParam.tBattVolt[2].wUpperVal;   /* 总压过压(3级等效) */
	uint16_t wUvTot  = g_tFaultDataParam.tBattVolt[5].wUpperVal;   /* 总压欠压(3级等效) */

	/* ---- 2级(容量参考) ---- */
	if (0 == wChgL2) { s_bChgL2 = false; byChgL2Cnt = 0; }
	else VGrd_Latch(&s_bChgL2, &byChgL2Cnt, (wVolMax > wChgL2) && !bDSGING, VGRD_TRIP_CNT, VGRD_REL_CNT);

	if (0 == wDsgL2) { s_bDsgL2 = false; byDsgL2Cnt = 0; }
	else VGrd_Latch(&s_bDsgL2, &byDsgL2Cnt, (wVolMin < wDsgL2) && !bCHGING, VGRD_TRIP_CNT, VGRD_REL_CNT);

	/* ---- 软件总压3级:只置位,清位由 ProtectOV/ProtectUV 负责(带总压守卫) ---- */
	if (0 != wOvTot && wBatV > wOvTot) { if (++byOvTotCnt >= VGRD_OVUV_TRIP_CNT) { pro_flg.tBits.Ov_Flg = 1; byOvTotCnt = 0; } }
	else byOvTotCnt = 0;

	if (0 != wUvTot && wBatV < wUvTot) { if (++byUvTotCnt >= VGRD_OVUV_TRIP_CNT) { pro_flg.tBits.Uv_Flg = 1; byUvTotCnt = 0; } }
	else byUvTotCnt = 0;

	/* ---- 截止(仅告警) ---- */
	if (0 == wChgCut) { s_bChgCutAlarm = false; byChgCutCnt = 0; }
	else VGrd_Latch(&s_bChgCutAlarm, &byChgCutCnt, (wVolMax > wChgCut) && !bDSGING, VGRD_TRIP_CNT, VGRD_REL_CNT);

	if (0 == wDsgCut) { s_bDsgCutAlarm = false; byDsgCutCnt = 0; }
	else VGrd_Latch(&s_bDsgCutAlarm, &byDsgCutCnt, (wVolMin < wDsgCut) && !bCHGING, VGRD_TRIP_CNT, VGRD_REL_CNT);
}

/* 2级(容量参考)到点:供 SOC/SOH 交叉校验 */
bool Prot_ChgL2Reached(void) { return s_bChgL2; }
bool Prot_DsgL2Reached(void) { return s_bDsgL2; }
/* 3级到点(=AFE COV/CUV 或软件总压 的 Ov_Flg/Uv_Flg):供 SOC 端点标定 */
bool Prot_ChgL3Reached(void) { return pro_flg.tBits.Ov_Flg; }
bool Prot_DsgL3Reached(void) { return pro_flg.tBits.Uv_Flg; }

//  单节电池欠压保护检测
void ProtectUV(void)
{
	if(!pro_flg.tBits.Uv_Flg)
	{
        //低温欠压软件保护
     if(g_tBatPackInfo.tCell.wVolMin < g_tBatPackCtrl.tEESpec.wCellVolMin&& g_tBatPackInfo.tCell.byTempMin <  TEMP_BOUND_ALARM&&!bCHGING)
     {
        if (++usUVDelayCnt >= 20)
        {
          pro_flg.tBits.Uv_Flg = 1;
          usUVDelayCnt = 0;
          usUVRDelayCnt = 0;
        }
      }
      else
      {
        usUVDelayCnt = 0;   /* 修正:未命中应清触发计数(原误清 usUVRDelayCnt,致2s去抖退化成累计20次) */
      }  
	}
	else
	{
        /* 总压守卫:软件总压欠压(tBattVolt[5])仍越限时不清 Uv_Flg;阈值==0(未标定)则短路,行为不变 */
        bool bTotUvOk = (0 == g_tFaultDataParam.tBattVolt[5].wUpperVal)
                        || (g_tBatPackInfo.wBatVolt >= g_tFaultDataParam.tBattVolt[5].wUpperVal);
        if((bCHGING || Load_IsRemoved()) && bTotUvOk)//充电或负载解除(DSGDET高)立即解除
        {
             if(CleanFlg(AFE_FLAG_UV))		// 清零AFE中的标志位
            {
                pro_flg.tBits.Uv_Flg = 0; 
                usUVRDelayCnt = 0;
            }
        }
		else if(bTotUvOk && g_tBatPackInfo.tCell.wVolMin > g_tFaultDataParam.tCellVolt[5].wLowerVal)				// UV恢复电压判定 
        {			
            if(++usUVRDelayCnt >= UVR_DELAY_CNT)				// UV恢复延时判定  
            {
                if(CleanFlg(AFE_FLAG_UV))		// 清零AFE中的标志位
                {
                    pro_flg.tBits.Uv_Flg = 0; 
                    usUVRDelayCnt = 0;
                }
            }
        }
        else
        {
            usUVRDelayCnt = 0;
        }
	}  
}

//单节电池过压保护检测
void ProtectOV(void)
{
	if(!pro_flg.tBits.Ov_Flg)
	{
		usOVRDelayCnt = 0;
	}
	else
	{
		/* 总压守卫:软件总压过压(tBattVolt[2])仍越限时不清 Ov_Flg;阈值==0(未标定)则短路,行为不变 */
		bool bTotOvOk = (0 == g_tFaultDataParam.tBattVolt[2].wUpperVal)
		                || (g_tBatPackInfo.wBatVolt <= g_tFaultDataParam.tBattVolt[2].wUpperVal);
		if(bDSGING && bTotOvOk)//放电解除 ReadDsgDet()||
        {
             if(CleanFlg(AFE_FLAG_OV))		// 清零AFE中的标志位
            {
                pro_flg.tBits.Ov_Flg = 0;
                usOVRDelayCnt = 0;   /* 修正:应清OV恢复计数(原误清 usUVRDelayCnt) */
            }
        }
        else if(!chg && !bCHGING && bTotOvOk)   /* 满充静置3级快速恢复:充MOS已关且充流截止时清Ov_Flg,避免误报eBmErr */
        {
             if(CleanFlg(AFE_FLAG_OV))
            {
                pro_flg.tBits.Ov_Flg = 0;
                usOVRDelayCnt = 0;
            }
        }
		else if(bTotOvOk && g_tBatPackInfo.tCell.wVolMax < g_tFaultDataParam.tCellVolt[2].wLowerVal)				// OV恢复电压判定 
        {			
            if(++usOVRDelayCnt >= OVR_DELAY_CNT)				// OV恢复延时判定  
            {
                if(CleanFlg(AFE_FLAG_OV))		// 清零AFE中的标志位
                {
                    pro_flg.tBits.Ov_Flg = 0; 
                    usOVRDelayCnt = 0;
                }
            }
        }
        else
        {
            usOVRDelayCnt = 0;
        }
	}  
}
void ProtectReChgInhibit(void)
{
	if (pro_flg.tBits.Ov_Flg)          // 出现过压即锁存禁止复充
	{
		s_bReChgInhibit = true;
	}
	else if (s_bReChgInhibit)          // OV 解除后才判定解除条件
	{
		if (g_tBatPackInfo.wCur > RECHG_DSGCUR_REL      // 放电>2A
			|| g_tBatPackInfo.wSocRef < RECHG_SOC_REL)  // 或 SOC<98%
		{
			s_bReChgInhibit = false;
        }
	}  
}

/* 过流三次闩锁：充电侧(1级+2级合计)与放电侧各自统计「触发上升沿」次数，
   连续达到 OC_LATCH_TRIP_CNT 次即闩锁 —— 此后延时恢复路径一律不放行，
   充电过流只能由「放电」解除，放电过流只能由「充电」解除。
   计数只在反向动作真正解除保护时清零，故体现的是「连续」触发。 */
static uint8_t s_byOccTripCnt = 0;
static uint8_t s_byOcdTripCnt = 0;
static bool    s_bOccLatch    = false;
static bool    s_bOcdLatch    = false;

static void OC_TripCount(bool bNow, bool *pbPrev, uint8_t *pbyCnt, bool *pbLatch)
{
    if (bNow && !(*pbPrev))          /* 上升沿才计数，避免标志持续为 1 时反复累加 */
    {
        if (*pbyCnt < OC_LATCH_TRIP_CNT)
            (*pbyCnt)++;
        if (*pbyCnt >= OC_LATCH_TRIP_CNT)
            *pbLatch = true;
    }
    *pbPrev = bNow;
}

static void ProtectOCLatch(void)
{
    static bool s_bPrevOcc1 = false, s_bPrevOcc2 = false;
    static bool s_bPrevOcd1 = false, s_bPrevOcd2 = false;

    OC_TripCount(pro_flg.tBits.Occ1_Flg, &s_bPrevOcc1, &s_byOccTripCnt, &s_bOccLatch);
    OC_TripCount(pro_flg.tBits.Occ2_Flg, &s_bPrevOcc2, &s_byOccTripCnt, &s_bOccLatch);
    OC_TripCount(pro_flg.tBits.Ocd1_Flg, &s_bPrevOcd1, &s_byOcdTripCnt, &s_bOcdLatch);
    OC_TripCount(pro_flg.tBits.Ocd2_Flg, &s_bPrevOcd2, &s_byOcdTripCnt, &s_bOcdLatch);
}

/* SCD 预充试探期间若冒出这些独立故障，说明采样不可信或本就不该放电，
   应退回冷却而不是把它当成「试探失败」计入重试次数。 */
static bool ScdBlockingFault(void)
{
    return (pro_flg.tBits.Uv_Flg ||                            /* 欠压 */
            pro_flg.tBits.Utd_Flg || pro_flg.tBits.Otd_Flg ||  /* 放电高/低温 */
            (0 != (waitpro & (0x01 << waitpro_temp))) ||       /* 温度采样异常 */
            (0 != (waitpro & (0x01 << waitpro_Vol)))  ||       /* 断线 */
            g_tBatPackInfo.tBmDiagVal.tBits.u1AfeCommFlg)      /* AFE 通信失效，采样不可信 */
           ? true : false;
}

void ProtectOCC1(void)
{
	if(!pro_flg.tBits.Occ1_Flg)
	{
		uint8_t i;
		bool bTrip = false;
		/* 三级反时限:三档并行独立计时,谁先满谁跳闸,共用 Occ1_Flg 一个故障位。
		   阈值为 C 率,×wBatCapacity(0.1Ah) 得 0.1A 门限;阈值==0 表示该档禁用。 */
		for (i = 0; i < N_OC_LEVEL; i++)
		{
			float fTh = g_tFaultDataParam.tBattCurr[i].fUpperVal * g_tBatPackCtrl.tEESpec.wBatCapacity;
			if (bCHGING && (fTh > 0.0f) && ((float)g_tBatPackInfo.wAbsCur > fTh))
			{
				if (++usOCCDelayCnt[i] >= c_wOccTripCnt[i]) { bTrip = true; }
			}
			else
			{
				usOCCDelayCnt[i] = 0;
			}
		}
		if (bTrip)
		{
			pro_flg.tBits.Occ1_Flg = 1;
			for (i = 0; i < N_OC_LEVEL; i++) { usOCCDelayCnt[i] = 0; }
			usOCC1RDelayCnt = 0;
		}
	}
	else
	{

        if(bDSGING)//放电解除	ReadDsgDet()||
        {
             if(CleanFlg(AFE_FLAG_OCC1))		// 清零AFE中的标志位
                {
                    pro_flg.tBits.Occ1_Flg = 0; 
                    usOCC1RDelayCnt = 0;
                    s_byOccTripCnt = 0;   /* 反向动作解除：连续计数清零 */
                    s_bOccLatch    = false;
                }
        }   
        else if (s_bOccLatch) { usOCC1RDelayCnt = 0; }   /* 已闩锁：延时恢复不放行 */
		else if(g_tBatPackInfo.wAbsCur < g_tFaultDataParam.tBattCurr[0].fLowerVal * g_tBatPackCtrl.tEESpec.wBatCapacity)			
        {			
            if(++usOCC1RDelayCnt >= OCC1R_DELAY_CNT)				
            {
                if(CleanFlg(AFE_FLAG_OCC1))		// 清零AFE中的标志位
                {
                    pro_flg.tBits.Occ1_Flg = 0; 
                    usOCC1RDelayCnt = 0;
                }
            }
        }
        else
        {
          usOCC1RDelayCnt = 0;
        }
	}  
}

void ProtectOCD1(void)
{
	if(!pro_flg.tBits.Ocd1_Flg)
	{
		uint8_t i;
		bool bTrip = false;
		/* 三级反时限:三档并行独立计时,谁先满谁跳闸,共用 Ocd1_Flg 一个故障位。
		   阈值为 C 率,×wBatCapacity(0.1Ah) 得 0.1A 门限;阈值==0 表示该档禁用。 */
		for (i = 0; i < N_OC_LEVEL; i++)
		{
			float fTh = g_tFaultDataParam.tBattCurr[i + N_OC_LEVEL].fUpperVal * g_tBatPackCtrl.tEESpec.wBatCapacity;
			if (bDSGING && (fTh > 0.0f) && ((float)g_tBatPackInfo.wAbsCur > fTh))
			{
				if (++usOCDDelayCnt[i] >= c_wOcdTripCnt[i]) { bTrip = true; }
			}
			else
			{
				usOCDDelayCnt[i] = 0;
			}
		}
		if (bTrip)
		{
			pro_flg.tBits.Ocd1_Flg = 1;
			for (i = 0; i < N_OC_LEVEL; i++) { usOCDDelayCnt[i] = 0; }
			usOCD1RDelayCnt = 0;
		}
	}
	else
	{
  
        if(bCHGING)//充电解除 ReadChgDet()||
        {
             if(CleanFlg(AFE_FLAG_OCD1))		// 清零AFE中的标志位
            {
                pro_flg.tBits.Ocd1_Flg = 0;   /* 修正:充电解除应清OCD1标志(原误清Uv_Flg,致OCD1永不经充电解除且误清欠压) */
                usOCD1RDelayCnt = 0;
                s_byOcdTripCnt = 0;   /* 反向动作解除：连续计数清零 */
                s_bOcdLatch    = false;
            }
        }
        else if (s_bOcdLatch) { usOCD1RDelayCnt = 0; }   /* 已闩锁：延时恢复不放行 */
		else if(g_tBatPackInfo.wAbsCur < g_tFaultDataParam.tBattCurr[3].fLowerVal * g_tBatPackCtrl.tEESpec.wBatCapacity)			
        {			
            if(++usOCD1RDelayCnt >= OCD1R_DELAY_CNT)				
            {
                if(CleanFlg(AFE_FLAG_OCD1))		// 清零AFE中的标志位
                {
                    pro_flg.tBits.Ocd1_Flg = 0; 
                    usOCD1RDelayCnt = 0;
                }
            }
        }
        else
        {
          usOCD1RDelayCnt = 0;
        }
	}  
}

void ProtectOCC2(void)
{
 	if(!pro_flg.tBits.Occ2_Flg)
	{
		usOCC2RDelayCnt = 0;
	}
	else
	{
    if ( bDSGING ) //放电解除 ReadDsgDet() ||
    {
      if (CleanFlg(AFE_FLAG_OCC2)) // 清零AFE中的标志位
      {
        pro_flg.tBits.Occ2_Flg = 0;
        usOCC2RDelayCnt = 0;
        s_byOccTripCnt = 0;   /* 反向动作解除：连续计数清零 */
        s_bOccLatch    = false;
      }
    }
    else if (s_bOccLatch) { usOCC2RDelayCnt = 0; }   /* 已闩锁：延时恢复不放行 */

     else if(!bCHGING)				// && !ReadChgDet()
        {			
            if(++usOCC2RDelayCnt >= OCC2R_DELAY_CNT)				
            {
                if(CleanFlg(AFE_FLAG_OCC2))		// 清零AFE中的标志位
                {
                    pro_flg.tBits.Occ2_Flg = 0; 
                    usOCC2RDelayCnt = 0;
                }
            }
        }
        else
        {
          usOCC2RDelayCnt = 0;
        }
	}  
}


void ProtectOCD2(void)
{
 	if(!pro_flg.tBits.Ocd2_Flg)
	{
		usOCD2RDelayCnt = 0;
	}
	else
	{
        if(bCHGING)//充电解除 ReadChgDet()||
        {
             if(CleanFlg(AFE_FLAG_OCD2))		// 清零AFE中的标志位
            {
                pro_flg.tBits.Ocd2_Flg = 0;   /* 修正:充电解除应清OCD2标志(原误清Uv_Flg) */
                usOCD2RDelayCnt = 0;
                s_byOcdTripCnt = 0;   /* 反向动作解除：连续计数清零 */
                s_bOcdLatch    = false;
            }
        }
        else if (s_bOcdLatch) { usOCD2RDelayCnt = 0; }   /* 已闩锁：延时恢复不放行 */
		else if(!bDSGING )		//		&& !ReadDsgDet()
        {			
            if(++usOCD2RDelayCnt >= OCD2R_DELAY_CNT)				
            {
                if(CleanFlg(AFE_FLAG_OCD2))		// 清零AFE中的标志位
                {
                    pro_flg.tBits.Ocd2_Flg = 0; 
                    usOCD2RDelayCnt = 0;
                }
            }
        }
        else
        {
          usOCD2RDelayCnt = 0;
        }
	}  
}

//充电温度
void ProtectUTC_OTC(void)
{

    if (!pro_flg.tBits.Utc_Flg)
    {
      if (g_tBatPackInfo.tCell.byTempMin <  g_tFaultDataParam.tCellTemp[9].byUpperVal && bCHGING)
      {
        if (++usUTCDelayCnt >= UTC_DELAY_CNT)
        {
          pro_flg.tBits.Utc_Flg = 1;
          usUTCDelayCnt = 0;
          usUTCRDelayCnt = 0;
        }
      }
      else
      {
        usUTCDelayCnt = 0;
      }
    }
    else
    {
      if (g_tBatPackInfo.tCell.byTempMin > g_tFaultDataParam.tCellTemp[9].byLowerVal)
      {
        if (++usUTCRDelayCnt >= UTCR_DELAY_CNT)
        {
          pro_flg.tBits.Utc_Flg = 0;
          usUTCDelayCnt = 0;
          usUTCRDelayCnt = 0;
        }
      }
      else
      {
        usUTCRDelayCnt = 0;
      }
    }
    //OTC 充电高温
      if (!pro_flg.tBits.Otc_Flg)
    {
      if (g_tBatPackInfo.tCell.byTempMax > g_tFaultDataParam.tCellTemp[8].byUpperVal && !(waitpro &(0x01 << waitpro_temp))&& bCHGING)
      {
        if (++usOTCDelayCnt >= OTC_DELAY_CNT)
        {
          pro_flg.tBits.Otc_Flg = 1;
          usOTCDelayCnt = 0;
          usOTCRDelayCnt = 0;
        }
      }
      else
      {
        usOTCDelayCnt = 0;
      }
    }
    else
    {
      if (g_tBatPackInfo.tCell.byTempMax < g_tFaultDataParam.tCellTemp[8].byLowerVal)
      {
        if (++usOTCRDelayCnt >= OTCR_DELAY_CNT)
        {
          pro_flg.tBits.Otc_Flg = 0;
          usOTCDelayCnt = 0;
          usOTCRDelayCnt = 0;
        }
      }
      else
      {
        usOTCRDelayCnt = 0;
      }
    }
  }



//放电温度
void ProtectUTD_OTD(void)
{

    if (!pro_flg.tBits.Utd_Flg )
    {
      if (g_tBatPackInfo.tCell.byTempMin < g_tFaultDataParam.tCellTemp[5].byUpperVal && bDSGING)
      {
        if (++usUTDDelayCnt >= UTD_DELAY_CNT)
        {
          pro_flg.tBits.Utd_Flg = 1;
          usUTDDelayCnt = 0;
          usUTDRDelayCnt = 0;
        }
      }
      else
      {
        usUTDDelayCnt = 0;
      }
    }
    else
    {
      if (g_tBatPackInfo.tCell.byTempMin > g_tFaultDataParam.tCellTemp[5].byLowerVal)
      {
        if (++usUTDRDelayCnt >= UTDR_DELAY_CNT)
        {
          pro_flg.tBits.Utd_Flg = 0;
          usUTDDelayCnt = 0;
          usUTDRDelayCnt = 0;
        }
      }
      else
      {
        usUTDRDelayCnt = 0;
      }
    }
    //OTD 放电高温
      if (!pro_flg.tBits.Otd_Flg)
    {
      if (g_tBatPackInfo.tCell.byTempMax > (g_tFaultDataParam.tCellTemp[2].byUpperVal - 2) && !(waitpro &(0x01 << waitpro_temp)) && bDSGING)
      {
        if (++usOTDDelayCnt >= OTD_DELAY_CNT)
        {
          pro_flg.tBits.Otd_Flg = 1;
          usOTDDelayCnt = 0;
          usOTDRDelayCnt = 0;
        }
      }
      else
      {
        usOTDDelayCnt = 0;
      }
    }
    else
    {
      if (g_tBatPackInfo.tCell.byTempMax < g_tFaultDataParam.tCellTemp[2].byLowerVal)
      {
        if (++usOTDRDelayCnt >= OTDR_DELAY_CNT)
        {
          pro_flg.tBits.Otd_Flg = 0;
          usOTDDelayCnt = 0;
          usOTDRDelayCnt = 0;
        }
      }
      else
      {
        usOTDRDelayCnt = 0;
      }
    }
}


void ProtectWait(void)
{
  static uint8_t time = 0;
  if (++time >= 20) //1.4S
  {
    time = 0;
  if(g_tBatPackInfo.eCtrlMode > eBmPowerOn)
  {
    if ( g_tBatPackInfo.tCell.byTempMax == 0XFF || g_tBatPackInfo.byTemp1 == 0XFF ||  g_tBatPackInfo.byTemp1 > MOSTEMP_PRO) //温度
    {
      waitpro |= (0x01 << waitpro_temp);
    }else if(g_tBatPackInfo.byTemp1 < MOSTEMP_RE){

      waitpro &= ~(0x01 << waitpro_temp);
    }    
  }
	
  }
  
}

/* 单体压差3级保护：充放都关。1/2 级(tCellVolt[6]/[7])仍只告警，见 DIAG_GradedAlarm()。
   纯软件故障，AFE 的 R0 没有压差位，故不调 CleanFlg()（同温度类保护的既有做法）。
   阈值==0 表示禁用 —— tCellVolt[8] 此前一直闲置，老板子 EEPROM 里很可能是 0，必须守卫。 */
void ProtectVoltDiff(void)
{
	uint16_t wVMax = g_tBatPackInfo.tCell.wVolMax;
	uint16_t wVMin = g_tBatPackInfo.tCell.wVolMin;
	uint16_t wDiff = (wVMax > wVMin) ? (uint16_t)(wVMax - wVMin) : 0u;
	bool     bOk   = (0u != wVMax) && (0u != wVMin);   /* 采样有效，同 DIAG_GradedAlarm 判据 */

	if (!pro_flg.tBits.DiffV_Flg)
	{
		if (bOk && (0u != g_tFaultDataParam.tCellVolt[8].wUpperVal)
		        && (wDiff > g_tFaultDataParam.tCellVolt[8].wUpperVal))
		{
			if (++usVDiffDelayCnt >= VDIFF_DELAY_CNT)
			{
				pro_flg.tBits.DiffV_Flg = 1;
				usVDiffDelayCnt = 0;
				usVDiffRDelayCnt = 0;
			}
		}
		else { usVDiffDelayCnt = 0; }
	}
	else
	{
		if (!bOk || (wDiff < g_tFaultDataParam.tCellVolt[8].wLowerVal))
		{
			if (++usVDiffRDelayCnt >= VDIFFR_DELAY_CNT)
			{
				pro_flg.tBits.DiffV_Flg = 0;
				usVDiffDelayCnt = 0;
				usVDiffRDelayCnt = 0;
			}
		}
		else { usVDiffRDelayCnt = 0; }
	}
}


/* 分级告警(1/2级只上报不动作)：填 g_tBatPackInfo.tFaultLevel，**绝不写 pro_flg**，
   因此 MosCtrl() 完全不受影响 —— 1/2 级不会关任何 MOS。
   3 级用既有保护结果回填，使字段语义 0/1/2/3 连贯。
   阈值分档见 App.c 的 FaultLevelInit()：tCellTemp[0][1]=高温1/2级、[3][4]=低温1/2级、
   [6][7]=温差1/2级；tCellVolt[0][1]=过压1/2级、[3][4]=欠压1/2级、[6][7]=压差1/2级；
   tBattVolt[0][1]=总压过压1/2级、[3][4]=总压欠压1/2级。 */
static void DIAG_GradedAlarm(void)
{
	static tAlmLatch s_tAlm[8];   /* 0温高 1温低 2压高 3压低 4总压高 5总压低 6温差 7压差 */
	tBatFaultLevel  *pt = &g_tBatPackInfo.tFaultLevel;
	tFaultDataParam *pd = &g_tFaultDataParam;

	uint8_t  byTMax = g_tBatPackInfo.tCell.byTempMax;
	uint8_t  byTMin = g_tBatPackInfo.tCell.byTempMin;
	uint16_t wVMax  = g_tBatPackInfo.tCell.wVolMax;
	uint16_t wVMin  = g_tBatPackInfo.tCell.wVolMin;
	uint16_t wBatV  = g_tBatPackInfo.wBatVolt;

	/* 差值就地算，不落结构体：温度带 +40 偏移，相减后偏移相消；压差单位 mV */
	uint8_t  byTDiff = (byTMax > byTMin) ? (uint8_t)(byTMax - byTMin) : 0u;
	uint16_t wVDiff  = (wVMax  > wVMin)  ? (uint16_t)(wVMax - wVMin)  : 0u;

	/* 采样失效时不判，避免误报：温度 0xFF = 采样无效(同 ProtectWait 的判据)，
	   电压 0 = 断线(同 BrokenDetect 的 broken 判据)。失效期间锁存器照常释放，等级回 0。 */
	bool bTempOk = (0xFFu != byTMax) && (0xFFu != byTMin);
	bool bVoltOk = (0u != wVMax) && (0u != wVMin) && (0u != wBatV);

	/* ---- 1/2 级（只告警，不动 MOS） ---- */
	pt->byECellTempHigh     = Alm_Grade2(&s_tAlm[0], (int32_t)byTMax,
		pd->tCellTemp[0].byUpperVal, pd->tCellTemp[0].byLowerVal,
		pd->tCellTemp[1].byUpperVal, pd->tCellTemp[1].byLowerVal, true,  bTempOk);
	pt->byECellTempLow      = Alm_Grade2(&s_tAlm[1], (int32_t)byTMin,
		pd->tCellTemp[3].byUpperVal, pd->tCellTemp[3].byLowerVal,
		pd->tCellTemp[4].byUpperVal, pd->tCellTemp[4].byLowerVal, false, bTempOk);
	pt->byECellVoltHigh     = Alm_Grade2(&s_tAlm[2], (int32_t)wVMax,
		pd->tCellVolt[0].wUpperVal,  pd->tCellVolt[0].wLowerVal,
		pd->tCellVolt[1].wUpperVal,  pd->tCellVolt[1].wLowerVal,  true,  bVoltOk);
	pt->byECellVoltLow      = Alm_Grade2(&s_tAlm[3], (int32_t)wVMin,
		pd->tCellVolt[3].wUpperVal,  pd->tCellVolt[3].wLowerVal,
		pd->tCellVolt[4].wUpperVal,  pd->tCellVolt[4].wLowerVal,  false, bVoltOk);
	pt->byEBatVoltHigh      = Alm_Grade2(&s_tAlm[4], (int32_t)wBatV,
		pd->tBattVolt[0].wUpperVal,  pd->tBattVolt[0].wLowerVal,
		pd->tBattVolt[1].wUpperVal,  pd->tBattVolt[1].wLowerVal,  true,  bVoltOk);
	pt->byEBatVoltLow       = Alm_Grade2(&s_tAlm[5], (int32_t)wBatV,
		pd->tBattVolt[3].wUpperVal,  pd->tBattVolt[3].wLowerVal,
		pd->tBattVolt[4].wUpperVal,  pd->tBattVolt[4].wLowerVal,  false, bVoltOk);
	pt->byECellDiffTempMuch = Alm_Grade2(&s_tAlm[6], (int32_t)byTDiff,
		pd->tCellTemp[6].byUpperVal, pd->tCellTemp[6].byLowerVal,
		pd->tCellTemp[7].byUpperVal, pd->tCellTemp[7].byLowerVal, true,  bTempOk);
	pt->byECellDiffVoltMuch = Alm_Grade2(&s_tAlm[7], (int32_t)wVDiff,
		pd->tCellVolt[6].wUpperVal,  pd->tCellVolt[6].wLowerVal,
		pd->tCellVolt[7].wUpperVal,  pd->tCellVolt[7].wLowerVal,  true,  bVoltOk);

	/* ---- 3 级：用既有保护结果回填，不重复判定 ---- */
	if (pro_flg.tBits.Otc_Flg || pro_flg.tBits.Otd_Flg) { pt->byECellTempHigh = 3u; }
	if (pro_flg.tBits.Utc_Flg || pro_flg.tBits.Utd_Flg) { pt->byECellTempLow  = 3u; }
	if (pro_flg.tBits.Ov_Flg)                           { pt->byECellVoltHigh = 3u; }
	if (pro_flg.tBits.Uv_Flg)                           { pt->byECellVoltLow  = 3u; }
	/* 总压 3 级直接比阈值：Ov_Flg/Uv_Flg 由"AFE单体"和"软件总压"两条路共置，无法区分来源 */
	if (bVoltOk && (0u != pd->tBattVolt[2].wUpperVal) && (wBatV > pd->tBattVolt[2].wUpperVal))
		{ pt->byEBatVoltHigh = 3u; }
	if (bVoltOk && (0u != pd->tBattVolt[5].wUpperVal) && (wBatV < pd->tBattVolt[5].wUpperVal))
		{ pt->byEBatVoltLow  = 3u; }
	if (pro_flg.tBits.DiffV_Flg) { pt->byECellDiffVoltMuch = 3u; }
	/* 温差无对应保护动作，故止于 2 级；数组里本就没有温差 3 级槽位。 */
}

/* 只升不降：改前每个分支都是无条件赋值，"最后命中的 if 覆盖前面"，
   低SOC(1级)排在 SCD(3级)之后，短路+低SOC 并存时会把等级压成 1 级，
   而 Port.c 的蜂鸣器只在 3 级鸣叫 —— 等于短路不报警。 */
#define FLT_RAISE(lv)   do { if ((uint32_t)(lv) > (uint32_t)eMax) { eMax = (eBatFaultLevel)(lv); } } while (0)

void DIAG_FaultLevelTranProcess(void)
{
    eBatFaultLevel  eMax = eBmFltNone;
    tBatFaultLevel *pt   = &g_tBatPackInfo.tFaultLevel;

    memset((uint8_t *)&g_tBatPackInfo.tBmFltVal, 0x00, sizeof(g_tBatPackInfo.tBmFltVal) / sizeof(uint8_t));
    /* protect_sata 是 CAN 帧(data_303)专用的保护状态位图，随 CAN 一并移除；此处及以下各处赋值均为死存储 */

    DIAG_GradedAlarm();   /* 先算分级告警填 tFaultLevel；它不碰 pro_flg，1/2 级不关 MOS */

    if (g_AfeRegs.R0.bitmap.SCD)
    {
        g_tBatPackInfo.tBmFltVal.tBits.u1ShortFlg = 1;
        FLT_RAISE(eBmFltLevel3);
    }
    else
    {
      pro_flg.tBits.ShortFlg = 0;
    }

    if (g_tBatPackInfo.wSocShow < (g_tFaultDataParam.tBattSoc[0].byUpperVal*100)&&!bCHGING)
    {
        g_tBatPackInfo.tBmFltVal.tBits.uSOCFlg = 1;
        pt->byESocLow = 1u;          /* 让 tFaultLevel 与 eFltLevel 自洽 */
        FLT_RAISE(eBmFltLevel1);
				if(g_tBatPackInfo.wSocShow < (g_tFaultDataParam.tBattSoc[1].byUpperVal*100))
				{
					pt->byESocLow=2u;
					FLT_RAISE(eBmFltLevel2);	
				}
				if(g_tBatPackInfo.wSocShow < (g_tFaultDataParam.tBattSoc[2].byUpperVal*100))
				{
					pt->byESocLow=3u;
					FLT_RAISE(eBmFltLevel3);
				}
    }
    else
    {
        pt->byESocLow = 0u;
    }


    // 温度故障
    if (pro_flg.tBits.Utc_Flg || pro_flg.tBits.Otc_Flg || pro_flg.tBits.Utd_Flg || pro_flg.tBits.Otd_Flg || (waitpro &(0x01 << waitpro_temp)))
    {
        g_tBatPackInfo.tBmFltVal.tBits.u1TempFlg = 1;
        FLT_RAISE(eBmFltLevel3);
    }

    // 放电故障

    if (pro_flg.tBits.Ocd1_Flg || pro_flg.tBits.Ocd2_Flg || pro_flg.tBits.Utd_Flg || pro_flg.tBits.Otd_Flg)
    {
        g_tBatPackInfo.tBmFltVal.tBits.u1DisChgFlg = 1;
        FLT_RAISE(eBmFltLevel3);
    }

    // 充电故障
    if (pro_flg.tBits.Occ1_Flg || pro_flg.tBits.Occ2_Flg || pro_flg.tBits.Utc_Flg || pro_flg.tBits.Otc_Flg)
    {
        g_tBatPackInfo.tBmFltVal.tBits.u1ChgFlg = 1;
        FLT_RAISE(eBmFltLevel3);
    }

      // 总电压故障
      if (s_bChgCutAlarm || s_bDsgCutAlarm)   /* 总压故障镜像单体截止告警:软件总压3级只关MOS不告警 */
       {
           g_tBatPackInfo.tBmFltVal.tBits.u1BatFlg = 1;
           FLT_RAISE(eBmFltLevel3);
       }

    // 单体电压故障

    if (s_bChgCutAlarm || s_bDsgCutAlarm || (waitpro &(0x01 << waitpro_Vol)) || pro_flg.tBits.DiffV_Flg)   /* 单体3级(Ov/Uv)只关MOS+标定SOC不告警,截止才告警 */
    {
        g_tBatPackInfo.tBmFltVal.tBits.u1CellFlg = 1;
        FLT_RAISE(eBmFltLevel3);
    }

    /* 分级告警并入整机等级：1/2 级能抬高 eFltLevel(供上报/日志)，但不关任何 MOS */
    FLT_RAISE(pt->byECellTempHigh);
    FLT_RAISE(pt->byECellTempLow);
    FLT_RAISE(pt->byECellVoltHigh);
    FLT_RAISE(pt->byECellVoltLow);
    FLT_RAISE(pt->byEBatVoltHigh);
    FLT_RAISE(pt->byEBatVoltLow);
    FLT_RAISE(pt->byECellDiffTempMuch);
    FLT_RAISE(pt->byECellDiffVoltMuch);

    g_tBatPackInfo.eFltLevel = eMax;

    ExecLogErrStRecord();

}
#undef FLT_RAISE

static uint8_t s_byScdLoadOffCnt = 0;
/* 负载移除检测防抖：PA7 高=负载断开，连续 SCD_LOADOFF_CNT 次(×100ms)才确认，滤除抖动 */
static void Load_DebounceSample(void)
{
    if (GPIO_ReadInputDataBit(WAKE_LOAD_PORT, WAKE_LOAD_PIN))   /* 高电平=负载断开 */
    {
        if (s_byScdLoadOffCnt < SCD_LOADOFF_CNT) s_byScdLoadOffCnt++;
    }
    else
    {
        s_byScdLoadOffCnt = 0;
    }
}
static bool Load_IsRemoved(void) { return (s_byScdLoadOffCnt >= SCD_LOADOFF_CNT); }

void ProtectSCD(void)
{
    DVC1124_ReadRegs(AFE_ADDR_R(0), 1);

    switch (g_eScdState)
    {
    case SCD_STATE_IDLE:
        if (pro_flg.tBits.ShortFlg)
        {
            g_byScdRetryCount = 0;
            g_u64ScdTimer = GetTick_ms();
            g_eScdState = SCD_STATE_COOLDOWN;
						s_byScdLoadOffCnt=0;
        }
        break;

    case SCD_STATE_COOLDOWN:
        if (GetTick_ms() < g_u64ScdTimer + SCD_COOLDOWN_MS)
            break;
        if (Load_IsRemoved())
        {
            pro_flg.tBits.ShortFlg = 0;
						CleanFlg(AFE_FLAG_SCD);
            g_byScdRetryCount = 0;
            g_bScdRecoveryActive = false;
            g_eScdState = SCD_STATE_IDLE;
            break;
        }
        if (ScdBlockingFault())     /* 有独立故障时不做预充试探，重新计时等待 */
        {
            g_u64ScdTimer = GetTick_ms();
            break;
        }
        g_bScdRecoveryActive = true;
        CleanFlg(AFE_FLAG_SCD);        /* 清陈旧短路锁存:本次预充探测从"清零后重新检测"开始 */
        PDSG_FETControl(true);
        g_u64ScdTimer = GetTick_ms();
        g_eScdState = SCD_STATE_PDSG_CHECK;
        break;

    case SCD_STATE_PDSG_CHECK:
        if (ScdBlockingFault())     /* 试探中出现别的故障：采样不可信，退回冷却且不计重试 */
        {
            PDSG_FETControl(false);
            g_bScdRecoveryActive = false;
            g_u64ScdTimer = GetTick_ms();
            g_eScdState = SCD_STATE_COOLDOWN;
            break;
        }
        if (g_AfeRegs.R0.bitmap.SCD)
        {
            PDSG_FETControl(false);
            g_bScdRecoveryActive = false;
            g_byScdRetryCount++;
            if (g_byScdRetryCount < SCD_MAX_RETRIES)
            {
                g_u64ScdTimer = GetTick_ms();
                g_eScdState = SCD_STATE_COOLDOWN;
            }
            else
            {
                pro_flg.tBits.ShortFlg = 1;
                g_eScdState = SCD_STATE_LATCHED;
            }
            break;
        }
        if (GetTick_ms() >= g_u64ScdTimer + SCD_PDSG_CHECK_MS)
        {
            PDSG_FETControl(false);          /* 关预充;DSG 仍由 g_bScdRecoveryActive 压住关断 → 两 MOS 全关 */
            pro_flg.tBits.ShortFlg = 0;      /* 预充无短路 */
						CleanFlg(AFE_FLAG_SCD);
            s_byScdLoadOffCnt = 0;           /* 全关下重新采样负载去抖 */
            g_u64ScdTimer = GetTick_ms();
            g_eScdState = SCD_STATE_LOADCHK;  /* 不清 g_bScdRecoveryActive:窗口内保持两 MOS 全关 */
        }
        break;

    case SCD_STATE_LOADCHK:                  /* 预充后两 MOS 全关:判负载是否解除 */
        if (Load_IsRemoved())                /* 负载已拔:短路源移除,恢复 */
        {
            CleanFlg(AFE_FLAG_SCD);
            pro_flg.tBits.ShortFlg = 0;
            g_byScdRetryCount = 0;
            g_bScdRecoveryActive = false;
            g_eScdState = SCD_STATE_IDLE;
            break;
        }
        if (GetTick_ms() >= g_u64ScdTimer + SCD_LOADCHK_MS)   /* 负载仍在:交回 MosCtrl 开 DSG 进验证 */
        {
            g_bScdRecoveryActive = false;
            g_u64ScdTimer = GetTick_ms();
            g_eScdState = SCD_STATE_DSG_VERIFY;
        }
        break;

    case SCD_STATE_DSG_VERIFY:
        if (g_AfeRegs.R0.bitmap.SCD)
        {
            pro_flg.tBits.ShortFlg = 1;
            g_byScdRetryCount++;
            if (g_byScdRetryCount < SCD_MAX_RETRIES)
            {
							  CleanFlg(AFE_FLAG_SCD);
                g_u64ScdTimer = GetTick_ms();
                g_eScdState = SCD_STATE_COOLDOWN;
            }
            else
            {
                g_eScdState = SCD_STATE_LATCHED;
            }
            break;
        }
        if (GetTick_ms() >= g_u64ScdTimer + SCD_DSG_VERIFY_MS)
        {
						CleanFlg(AFE_FLAG_SCD);
            pro_flg.tBits.ShortFlg = 0;
            g_byScdRetryCount = 0;
            g_bScdRecoveryActive = false;
            g_eScdState = SCD_STATE_IDLE;
        }
        break;

    case SCD_STATE_LATCHED:
        if (bCHGING || Load_IsRemoved())
        {
						CleanFlg(AFE_FLAG_SCD);
            pro_flg.tBits.ShortFlg = 0;
            g_byScdRetryCount = 0;
            g_bScdRecoveryActive = false;
            g_eScdState = SCD_STATE_IDLE;
        }
        break;
		default:
			break;
    }
}


void Protection_handle(void)
{
  if (DVC1124_ReadRegs(AFE_ADDR_R(0), 1))
  {                                   // ������Ϣ
    if (g_AfeRegs.R0.bitmap.SCD == 1) // 短路
      pro_flg.tBits.ShortFlg = 1;
    if (g_AfeRegs.R0.bitmap.OCC2 == 1) // 2级充电
      pro_flg.tBits.Occ2_Flg = 1;
    if (g_AfeRegs.R0.bitmap.OCD2 == 1) // 2级放电
      pro_flg.tBits.Ocd2_Flg = 1;
    // if (g_AfeRegs.R0.bitmap.OCC1 == 1) // 1级充电
    //   pro_flg.tBits.Occ1_Flg = 1;
    // if (g_AfeRegs.R0.bitmap.OCD1 == 1) // 1���ŵ�
    //   pro_flg.tBits.Ocd1_Flg = 1;
    if (g_AfeRegs.R0.bitmap.CUV == 1) // Ƿѹ
      pro_flg.tBits.Uv_Flg = 1;
    if (g_AfeRegs.R0.bitmap.COV == 1) // 过压
      pro_flg.tBits.Ov_Flg = 1;
  }

  Load_DebounceSample();   /* 负载移除防抖采样，每100ms一次 */
  ProtectSCD();
  ProtectVoltGraded();   /* 三级电压框架:算2级/软件总压3级/截止,须在 UV/OV 之前 */
  ProtectUV();
  ProtectOV();
  ProtectReChgInhibit();   // 复充禁止锁存判定
  ProtectUTC_OTC();
  ProtectUTD_OTD();
  ProtectOCLatch();   /* 过流触发次数统计，须在四个过流保护之前 */
  ProtectOCC1();
  ProtectOCD1();
  ProtectOCC2();   /* 原缺失:AFE二级充电过流置位后无人清,Occ2_Flg 永久锁死 */
  ProtectOCD2();
  ProtectWait();
  ProtectVoltDiff();   /* 压差3级：须在 DIAG_* 之前，同拍内被 3 级回填读到 */
  DIAG_FaultLevelTranProcess();

  /* 首次拿到一整套有效采样后才允许开通路：App_Init 对 g_tBatPackInfo 整体 memset 后
     故障位全 0，而主循环首轮 execute_timer_tasks 还没跑采样任务，MosCtrl 会拿全零
     数据走「无故障」分支把 MOS 开出去。 */
  if (!g_bMosReady
      && 0 == g_tBatPackInfo.tBmDiagVal.tBits.u1AfeCommFlg
      && g_tBatPackInfo.tCell.wVolMin != 0 && g_tBatPackInfo.tCell.wVolMin != 0xFFFF
      && g_tBatPackInfo.tCell.byTempMin != 0xFF)
  {
    g_bMosReady = true;
  }
}


