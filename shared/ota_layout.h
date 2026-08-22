/**
 * @file ota_layout.h
 * @brief App 与 BootLoader 共用的存储分区定义 —— 单一真相源
 *
 * ⚠ 本文件同时被 App_AllBMS_04 与 BootLoader_24S80A 引用，改动会同时影响两侧，
 *   两边必须重新编译并配套烧录，否则 OTA 会因分区不一致而失败。
 */
#ifndef __OTA_LAYOUT_H__
#define __OTA_LAYOUT_H__

/*===========================================================================
 *  外部 SPI Flash (ZD25Q16, 2MB, 4KB 扇区)
 *  0x000000-0x00FFFF  告警日志   64KB   2048 条 x 32B
 *  0x010000-0x1DFFFF  历史日志 1856KB  59392 条 x 32B
 *  0x1E0000-0x1FFFFF  OTA 暂存  128KB   ← 从历史日志尾部切出
 *===========================================================================*/
#define FLASH_ERR_LOG_START      0x000000UL
#define FLASH_ERR_LOG_END        0x00FFFFUL
#define FLASH_ERR_LOG_COUNT      2048

#define FLASH_BMS_LOG_START      0x010000UL
#define FLASH_BMS_LOG_END        0x1DFFFFUL   /* 原 0x1FFFFF，尾部 128KB 让给 OTA */
#define FLASH_BMS_LOG_COUNT      59392        /* (0x1E0000-0x010000)/32 */

#define FLASH_OTA_START          0x1E0000UL   /* OTA 镜像暂存区起址(SPI Flash 偏移) */
#define FLASH_OTA_END            0x1FFFFFUL
#define FLASH_OTA_SIZE           0x020000UL   /* 128KB，可容纳 110KB 满镜像 */

#define SPI_FLASH_SECTOR_SIZE    4096UL       /* ZD25Q16 扇区，擦除粒度 */

/*===========================================================================
 *  OTA 元数据 —— 放在内部 Flash 参数页(0x0801F800 那 2KB)的空闲区
 *  该页已有: F800=APP_RUN_ADDR F804=UPGRADE_FLAG F808=BOOT_PARA
 *            F810/F814/F818 = 上述三项的 _BLE 变体
 *  故元数据从 F820 起，互不冲突。
 *  ⚠ flash_Erase_Sector(…,4) 会擦掉整个 2KB 页 —— 写标志与写元数据必须在
 *    同一次"擦除后"的序列里完成；boot 侧必须先把元数据读进 RAM 再擦页。
 *===========================================================================*/
#define OTA_META_BASE            0x0801F820UL   /* = FLASH_BASE + 0x1F820，写绝对值避免包含顺序依赖 */
#define OTA_META_MAGIC_ADDR      (OTA_META_BASE + 0U)   /* = OTA_META_MAGIC 表示元数据有效 */
#define OTA_META_LEN_ADDR        (OTA_META_BASE + 4U)   /* 镜像字节数 */
#define OTA_META_CRC_ADDR        (OTA_META_BASE + 8U)   /* 镜像 CRC16(低16位有效) */
#define OTA_META_MAGIC           ((uint32_t)0x4F544131UL)   /* 'OTA1' */

#endif /* __OTA_LAYOUT_H__ */
