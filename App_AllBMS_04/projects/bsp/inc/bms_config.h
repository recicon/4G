/**
 * @file bms_config.h
 * @brief BMS产品型号配置文件
 *
 * 通过定义BMS_MODEL选择产品型号，编译时自动配置相应参数
 *
 * 使用方法：
 *   方式1：在编译选项中定义 -DBMS_MODEL=MODEL_24S100AQ
 *   方式2：取消下方注释选择型号
 */

#ifndef __BMS_CONFIG_H__
#define __BMS_CONFIG_H__

/*============================================================================
 *                          产品型号选择
 *============================================================================*/
// 取消注释选择对应型号（仅选择一个）
// 注意：正常由 Keil 各 target 的 -D BMS_MODEL=... 注入，此处必须保持注释状态，
//       否则会覆盖命令行定义，导致所有 target 都编成同一型号。
// #define BMS_MODEL           MODEL_17S100AQ
// #define BMS_MODEL           MODEL_24S80A

/*============================================================================
 *                          型号定义
 *============================================================================*/
#define MODEL_17S100AQ       1
#define MODEL_24S100AQ       2
#define MODEL_24S80A         3          /* 新板 24S80A 4G（2026-08 原理图） */

// 默认型号（未定义时使用）
#ifndef BMS_MODEL
    #define BMS_MODEL       MODEL_24S80A
    #warning "BMS_MODEL未定义，使用默认型号 MODEL_24S80A"
#endif

/*============================================================================
 *                          产品配置表
 *============================================================================*/
#if (BMS_MODEL == MODEL_17S100AQ)
    /* ========== 17S100AQ 配置 ========== */
    #define PRODUCT_VER                 1u
    #define VERSION_PRODUCT             {"H17S100A4TA"}
    #define VERSION_MAJOR               0
    #define VERSION_MINOR               1
    #define VERSION_BUILD               5

    /* 硬件参数 */
    #define N_PACK_CELL                 17          /* 电芯数量 */
    #define N_PACK_TEMP                 4           /* 温度采集点数 */
    #define N_BATT_CAPACITY             750         /* 电池容量 0.1Ah */
    #define PACK_CHG_MAX_CUR            3200        /* 最大充电电流 0.1A */
    #define PACK_DSG_MAX_CUR            3200        /* 最大放电电流 0.1A */

    /* AFE电流采样参数 */
    #define CURR_LSB_CC2               (0.3125e-6)  /* CC2 LSB: V/bit */
    #define CURR_SENSE_RESISTANCE_mR   (0.25)       /* 采样电阻 mR */

    /* 温度采集参数 */
    #define TEMP_REGAI_VOLT            3300         /* 温度基准电压 mV */

#elif (BMS_MODEL == MODEL_24S100AQ)
    /* ========== 24S100AQ 配置 ========== */
    #define PRODUCT_VER                 1u
    #define VERSION_PRODUCT             {"H24S100A4TA"}
    #define VERSION_MAJOR               0
    #define VERSION_MINOR               0
    #define VERSION_BUILD               1

    /* 硬件参数 */
    #define N_PACK_CELL                 24          /* 电芯数量 */
    #define N_PACK_TEMP                 4           /* 温度采集点数 */
    #define N_BATT_CAPACITY             750         /* 电池容量 0.1Ah */
    #define PACK_CHG_MAX_CUR            3200        /* 最大充电电流 0.1A */
    #define PACK_DSG_MAX_CUR            3200        /* 最大放电电流 0.1A */

    /* AFE电流采样参数 */
    #define CURR_LSB_CC2               (0.3125e-6)  /* CC2 LSB: V/bit */
    #define CURR_SENSE_RESISTANCE_mR   (0.25)       /* 采样电阻 mR */

    /* 温度采集参数 */
    #define TEMP_REGAI_VOLT            3300         /* 温度基准电压 mV */

#elif (BMS_MODEL == MODEL_24S80A)
    /* ========== 24S80A 配置（新板 24S80A 4G，2026-08 原理图） ========== */
    #define PRODUCT_VER                 1u
    #define VERSION_PRODUCT             {"H24S80A4TA"}
    #define VERSION_MAJOR               0
    #define VERSION_MINOR               1
    #define VERSION_BUILD               1

    /* 硬件参数 */
    #define N_PACK_CELL                 24          /* 电芯数量 */
    #define N_PACK_TEMP                 4           /* 温度采集点数：AFE 2 + MNTC3/4。PA2=AFE点火、PA3=FSEN，均非温度输入 */
    /* 以下电气参数取自 D:/AIcode/ble/App_BleBMS_01 的 MODEL_24S80A 块(同一 80A 硬件规格) */
    #define N_BATT_CAPACITY             500         /* 电池容量 0.1Ah */
    #define PACK_CHG_MAX_CUR            2500        /* 最大充电电流 0.1A */
    #define PACK_DSG_MAX_CUR            2500        /* 最大放电电流 0.1A */

    /* AFE电流采样参数 */
    #define CURR_LSB_CC2               (0.33e-6f)   /* CC2 LSB: V/bit */
    #define CURR_SENSE_RESISTANCE_mR   (0.4f)       /* 采样电阻 mR */

    /* 温度采集参数 */
    #define TEMP_REGAI_VOLT            3300         /* 温度基准电压 mV */

#else
    #error "未知的BMS型号，请检查BMS_MODEL定义"
#endif

/*============================================================================
 *                          公共配置
 *============================================================================*/
/* AFE配置 */
#define N_PACK_CELL_MIN          4              /* 最小电芯数：AFE 第1~4节无屏蔽位、硬件恒使能，
                                                   自动识别串数时的下界，防止识别成 0 后除零/负下标 */
#define N_LECU_NUM              1               /* AFE数量 */

/* 功能开关 */
#define EN_BOOTLOADER           1               /* 使能Bootloader */
#define EN_BLUCOMM              1               /* 使能蓝牙 */
#define EN_4GCOMM               1               /* 使能4G */

/* 蓝牙通信超时 1 分钟。仅在连接态计时：conn_stat != CONN 时 ExecBleMsgProcess 每拍刷新
 * 基准并清故障，断开期间完全不做时间判断（蓝牙非常驻连接，无条件超时会在平时无人
 * 连接时持续误报）。连接中超过本时长没收到合法帧才置 u1BluCommFlg。 */
#define BLU_COMM_TIMEOUT_MS      60000UL

/*============================================================================
 *              4G(UMA223-H)通信配置 —— 仅 EN_4GCOMM=1 时生效
 *  模块由 OPEN 方案预配置为"上电自动联网+连服务器+透传"，MCU 只负责供电与透传，
 *  故 APN/服务器地址/心跳/重连退避等均由模块侧固件管理，此处不再需要。
 *============================================================================*/
#if EN_4GCOMM
#define G4_UART_BAUD            9600            /* USART1 波特率，须与模块 OPEN 固件一致 */
#define G4_COMM_TIMEOUT_MS      600000UL        /* 通信超时 10 分钟(置4G故障)。透传下看不到
                                                   连接状态，故无条件计时，超时即视为掉线 */
#endif

/* 循环配置 */
#define N_PACK_LOOP_TIME        3000            /* 主循环周期ms */
#define N_PACK_LOOP_DEC         0.8f

/* 并联数 */
#define N_BATT_PARALLEL         1

/* 电池包类型 */
#define BATTERY_PACK_EV         1               /* 电动车电池包 */
#define BATTERY_PACK_HS         2               /* 储能电池包 */
#define BATTERY_PACK_TYPE       BATTERY_PACK_HS

/* 电池类型 */
#define BAT_TYPE_FELI           0               /* 磷酸铁锂 */
#define BAT_TYPE_NCM            1               /* 三元锂 */
#define BAT_TYPE                BAT_TYPE_FELI

/* 兼容旧定义 */
#define FeLi90Ah                BAT_TYPE_FELI
#define NcmLi90Ah               BAT_TYPE_NCM

/* 最大值定义 */
#define N_PACK_CELL_MAX         32              /* 最大电芯数 */
#define N_PACK_TEMP_MAX         12              /* 最大温度采集点 */

/* 密码定义 */
#define PASSWORD_DIAG           0xC051
#define PASSWORD_PRO_DIAG       0xC052
#define PASSWORD_XCP            0xF051
#define PASSWORD_BMS_ID         0xF052

/* 版本号计算宏 */
#define PROCESS_VERSION(cbMainVer,cbSubVer,cbBuildVer)    \
    ((uint32_t)(((PRODUCT_VER) << 24) | ((cbMainVer) << 16) | ((cbSubVer) << 8) | (cbBuildVer)))

#define VERSION_PROCESS         PROCESS_VERSION(VERSION_MAJOR, VERSION_MINOR, VERSION_BUILD)

/*============================================================================
 *                          电池参数配置
 *============================================================================*/
 #define MAX_VOLT_BATT_HIGH_UPPER				876
#define MAX_VOLT_BATT_HIGH_LOWER				852
/* 磷酸铁锂参数 */
#define FELI_RATED_CELL_VOLT            3200
#define FELI_BMS_BALANCE_VOLT           3300
#define FELI_BMS_BALANCE_DIFF           15
#define FELI_SLEFCHEK_CELL_VOLTAGE_UPPER    3800
#define FELI_SLEFCHEK_CELL_VOLTAGE_LOWER    2200
#define FELI_SLEFCHEK_TEMPERATURE_UPPER      (75 + 40)
#define FELI_SLEFCHEK_TEMPERATURE_LOWER      (-20 + 40)
#define FELI_VOLT_CELL_LOW_CHG          2000

/* 三元锂参数 */
#define NCM_RATED_CELL_VOLT             3800
#define NCM_BMS_BALANCE_VOLT            3910
#define NCM_BMS_BALANCE_DIFF            50
#define NCM_SLEFCHEK_CELL_VOLTAGE_UPPER     4300
#define NCM_SLEFCHEK_CELL_VOLTAGE_LOWER     2600
#define NCM_SLEFCHEK_TEMPERATURE_UPPER       (63 + 40)
#define NCM_SLEFCHEK_TEMPERATURE_LOWER       (-20 + 40)
#define NCM_VOLT_CELL_LOW_CHG           2500

/* SOC配置 */
#define SOC_CHG_COMP_LIGHTLY_LOWER      95

/*============================================================================
 *                          常用宏定义
 *============================================================================*/
#ifndef ABS
#define ABS(x)                  ((x) > 0 ? (x) : -(x))
#endif
#ifndef MIN
#define MIN(x, y)               ((x) < (y) ? (x) : (y))
#endif
#ifndef MAX
#define MAX(x, y)               ((x) > (y) ? (x) : (y))
#endif

/*============================================================================
 *                          调试信息
 *============================================================================*/
#if (BMS_MODEL == MODEL_17S100AQ)
    #define BMS_MODEL_NAME      "BMS_17S100AQ"
#elif (BMS_MODEL == MODEL_24S100AQ)
    #define BMS_MODEL_NAME      "BMS_24S100AQ"
#endif

#endif /* __BMS_CONFIG_H__ */
