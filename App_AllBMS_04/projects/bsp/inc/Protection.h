#ifndef __PROTECTION_H__
#define __PROTECTION_H__
#include"DVC1124.h"
#include "Temperature.h"

//单节欠压释放电压
#define OVRVOL 2400         //2400mv

//单节过压保护释放延时(100mS)
#define OVR_DELAY_CNT    20 //2S
#define OV_DELAY_CNT     2000 //AFE 2S
//单节过压释放电压
#define UVRVOL 3600         //3600mv
//单节欠压保护释放延时(100mS)
#define UVR_DELAY_CNT 600    //60S
#define UV_DELAY_CNT 2000    //2S

//充电低温
#define UTC_TEMP        30  //偏移40，-10℃
#define UTC_DELAY_CNT   50    //5S 保护
#define UTCR_TEMP       35   //-5℃
#define UTCR_DELAY_CNT  71    //5S 恢复
//充电高温
#define OTC_TEMP       105  //偏移， 65℃
#define OTC_DELAY_CNT   50    //5S 保护
#define OTCR_TEMP       95   //55℃
#define OTCR_DELAY_CNT  50   //5S 恢复
//放电低温
#define UTD_TEMP      20  //偏移40，-20℃
#define UTD_DELAY_CNT 20    //2S 保护
#define UTDR_TEMP     30   //-10℃
#define UTDR_DELAY_CNT 20    //2S 恢复
//放电高温
#define OTD_TEMP       115  //偏移， 75℃
#define OTD_DELAY_CNT 20    //2S 保护
#define OTDR_TEMP       105   //65℃
#define OTDR_DELAY_CNT 20    //2S 恢复

//充电过流:三级反时限触发延时(×100ms)，等级 n 对应阈值 tBattCurr[n-1]
#define OCC_L1_DELAY_CNT  1200   //120S
#define OCC_L2_DELAY_CNT   300   // 30S
#define OCC_L3_DELAY_CNT   100   // 10S
#define OCC1R_DELAY_CNT    300   // 30S  三级共用的恢复延时
#define OCC2R_DELAY_CNT    300   // 30S（与1级统一）
/* 过流三次闩锁：连续触发达此次数即闩锁，此后延时恢复一律不放行，
   充电过流只能由「放电」解除，放电过流只能由「充电」解除。 */
#define OC_LATCH_TRIP_CNT    3
//放电过流:三级反时限触发延时(×100ms)，等级 n 对应阈值 tBattCurr[2+n]
#define OCD_L1_DELAY_CNT   600   // 60S
#define OCD_L2_DELAY_CNT   100   // 10S
#define OCD_L3_DELAY_CNT    50   //  5S
#define OCD1R_DELAY_CNT    300   // 30S
#define OCD2R_DELAY_CNT    300   // 30S（与1级统一）
#define N_OC_LEVEL           3   // 过流保护级数(= tBattCurr 每方向的档位数)

//单体压差3级：充放都关(1/2级 tCellVolt[6]/[7] 仍只告警)
#define VDIFF_DELAY_CNT   50    // 5S  触发：压差是慢变量，短了易被采样跳变误触
#define VDIFFR_DELAY_CNT 300    // 30S 恢复：给均衡留出消差时间

#define MOSTEMP_PRO    (105 + 40)    //mos高温105
#define MOSTEMP_RE     (60 + 40)    //mos高温恢复60
#define TEMP_BOUND_ALARM            (-5 + 40)    

#define CURoffset    1000

//复充禁止解除阈值
#define RECHG_SOC_REL      9800   //SOC<98% 解除禁充 (0-10000 量纲)
#define RECHG_DSGCUR_REL   20     //放电>2A 解除禁充 (0.1A 量纲, 正=放电)
#define SCD_COOLDOWN_MS          1000    // 冷却 1s（每秒重试一次）
#define SCD_PDSG_CHECK_MS         200
#define SCD_DSG_VERIFY_MS        1000
#define SCD_MAX_RETRIES             5
#define SCD_LOADOFF_CNT             3    // 负载移除防抖：连续 3×100ms 判定负载断开
#define SCD_LOADCHK_MS            500    // 预充后"两MOS全关"负载检测窗口(须>=端口沉降+3×100ms去抖)

//统一三级电压框架(充放对称)：2级=容量参考 / 软件总压3级=置Ov/Uv关MOS不告警 / 截止=仅告警。触发阈值==0 该档禁用
#define VGRD_TRIP_CNT               2    // 2级/截止档触发去抖 (×100ms)
#define VGRD_REL_CNT                3    // 各档释放去抖 (×100ms)
#define VGRD_OVUV_TRIP_CNT         20    // 软件总压过压/欠压触发去抖 (×100ms = 2000ms)
                                         // 必须与 AFE 的 COV/CUV 延时(OV/UV_DELAY_CNT=2000ms)一致：
                                         // Ov_Flg/Uv_Flg 由"AFE硬件单体"和"软件总压"两条路径共同置位，
                                         // 谁先到谁触发；此处若短于 AFE，总压路径会抢跳，
                                         // 实际保护时间就远短于设定值(曾为 2 拍=200ms)。

enum{
	waitpro_temp = 0, 
	waitpro_Vol,      
};

typedef enum    // SCD恢复状态
{
	SCD_STATE_IDLE = 0,
	SCD_STATE_COOLDOWN,
	SCD_STATE_PDSG_CHECK,
	SCD_STATE_LOADCHK,      // 预充后:两MOS全关,采DSGDET判负载解除
	SCD_STATE_DSG_VERIFY,
	SCD_STATE_LATCHED,
}ScdRecoveryState;

typedef enum						// AFE保护类型
{
	AFE_FLAG_UV = 0,  //欠压
	AFE_FLAG_OV ,			//过压
	AFE_FLAG_OCD1,		//1级放电
	AFE_FLAG_OCD2	,		//2级放电
	AFE_FLAG_OCC1	,		//1级充电
	AFE_FLAG_OCC2	,		//2级充电
	AFE_FLAG_UTC,			//充电低温
	AFE_FLAG_OTC,			//充电高温
	AFE_FLAG_UTD,			//放电低温
	AFE_FLAG_OTD,			//放电高温
	AFE_FLAG_SCD,			//短路
}AFE_ProtectType;

typedef union
{
    uint16_t ProByte;
    struct
    {
			uint16_t ShortFlg : 1; // 短路故障
			uint16_t Ov_Flg : 1;	 // 过压故障
			uint16_t Uv_Flg : 1;	 // 欠压故障
			uint16_t Occ1_Flg : 1; // 充电1级故障
			uint16_t Occ2_Flg : 1; // 充电2级故障
			uint16_t Ocd1_Flg : 1; // 放电1级故障
			uint16_t Ocd2_Flg : 1; // 放电2级故障
			uint16_t Utc_Flg : 1;	 // 充电低温
			uint16_t Otc_Flg : 1;	 // 充电高温
			uint16_t Utd_Flg : 1;	 // 放电低温
			uint16_t Otd_Flg : 1;	 // 放电高温
			uint16_t DiffV_Flg : 1;  // 单体压差3级(纯软件故障，AFE 无对应锁存位)
			uint16_t Rsv : 4;		 // 保留
		}tBits;
}uProFlgVal;   

bool AFEParam_Config(void);
void Protection_handle(void);

bool CHG_FETControl(u8 mode);
bool DSG_FETControl(u8 mode);

void Fet_Status(void);

void MosCtrl(void);
void ProtectSCD(void);
void ProtectVoltGraded(void);
bool Prot_ChgL2Reached(void);
bool Prot_DsgL2Reached(void);
bool Prot_ChgL3Reached(void);
bool Prot_DsgL3Reached(void);

extern uProFlgVal pro_flg;
extern uint8_t waitpro;
extern bool g_bScdRecoveryActive;
extern bool g_bMosReady;   /* 首次有效采样完成前不得开通路 */

#endif
