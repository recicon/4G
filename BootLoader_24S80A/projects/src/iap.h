/*******************************************************************************
 * Copyright (C) 2016, Huada Semiconductor Co., Ltd. All rights reserved.
 *
 * This software is owned and published by:
 * Huada Semiconductor Co., Ltd. ("HDSC").
 *
 * BY DOWNLOADING, INSTALLING OR USING THIS SOFTWARE, YOU AGREE TO BE BOUND
 * BY ALL THE TERMS AND CONDITIONS OF THIS AGREEMENT.
 *
 * This software contains source code for use with HDSC
 * components. This software is licensed by HDSC to be adapted only
 * for use in systems utilizing HDSC components. HDSC shall not be
 * responsible for misuse or illegal use of this software for devices not
 * supported herein. HDSC is providing this software "AS IS" and will
 * not be responsible for issues arising from incorrect user implementation
 * of the software.
 *
 * Disclaimer:
 * HDSC MAKES NO WARRANTY, EXPRESS OR IMPLIED, ARISING BY LAW OR OTHERWISE,
 * REGARDING THE SOFTWARE (INCLUDING ANY ACCOMPANYING WRITTEN MATERIALS),
 * ITS PERFORMANCE OR SUITABILITY FOR YOUR INTENDED USE, INCLUDING,
 * WITHOUT LIMITATION, THE IMPLIED WARRANTY OF MERCHANTABILITY, THE IMPLIED
 * WARRANTY OF FITNESS FOR A PARTICULAR PURPOsSE OR USE, AND THE IMPLIED
 * WARRANTY OF NONINFRINGEMENT.
 * HDSC SHALL HAVE NO LIABILITY (WHETHER IN CONTRACT, WARRANTY, TORT,
 * NEGLIGENCE OR OTHERWISE) FOR ANY DAMAGES WHATSOEVER (INCLUDING, WITHOUT
 * LIMITATION, DAMAGES FOR LOSS OF BUSINESS PROFITS, BUSINESS INTERRUPTION,
 * LOSS OF BUSINESS INFORMATION, OR OTHER PECUNIARY LOSS) ARISING FROM USE OR
 * INABILITY TO USE THE SOFTWARE, INCLUDING, WITHOUT LIMITATION, ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL OR CONSEQUENTIAL DAMAGES OR LOSS OF DATA,
 * SAVINGS OR PROFITS,
 * EVEN IF Disclaimer HAS BEEN ADVISED OF THE POSSIBILITY OF SUCH DAMAGES.
 * YOU ASSUME ALL RESPONSIBILITIES FOR SELECTION OF THE SOFTWARE TO ACHIEVE YOUR
 * INTENDED RESULTS, AND FOR THE INSTALLATION OF, USE OF, AND RESULTS OBTAINED
 * FROM, THE SOFTWARE.
 *
 * This software may be replicated in part or whole for the licensed use,
 * with the restriction that this Disclaimer and Copyright notice must be
 * included with each copy of this software, whether used in part or whole,
 * at all times.
 */
/******************************************************************************/
/** \file iap.h
 **
 **   - 2019-08-21  1.0  Chenw  First version for IAP function.
 **
 ******************************************************************************/
#ifndef __IAP_H__
#define __IAP_H__

/*******************************************************************************
 * Include files
 ******************************************************************************/

/* C binding of definitions if building with C++ compiler */
#ifdef __cplusplus
extern "C"
{
#endif

/*******************************************************************************
 * Global type definitions ('typedef')
 ******************************************************************************/

/*******************************************************************************
 * Global pre-processor symbols/macros ('#define')
 ******************************************************************************/
#include "n32wb43x.h"
/*******************************************************************************
 * Global type definitions ('typedef')
 ******************************************************************************/
/**
 *******************************************************************************
 ** \brief Packet status enumeration
 ******************************************************************************/
typedef enum
{
    FRAME_RECV_IDLE_STATUS       = 0x00,
    FRAME_RECV_HEADER_STATUS     = 0x01,
    FRAME_RECV_DATA_STATUS       = 0x02,
    FRAME_RECV_PROC_STATUS       = 0x03,
} en_frame_recv_status_t;

/**
 *******************************************************************************
 ** \brief Packet status enumeration
 ******************************************************************************/
typedef enum
{
    PACKET_ACK_OK                = 0x00,
    PACKET_ACK_ERROR             = 0x01,
    PACKET_ACK_ABORT             = 0x02,
    PACKET_ACK_TIMEOUT           = 0x03,
    PACKET_ACK_ADDR_ERROR        = 0x04,
    PACKET_ACK_FLASH_SIZE_ERROR  = 0x05,
} en_packet_status_t;

/**
 *******************************************************************************
 ** \brief Packet command enumeration
 ******************************************************************************/
typedef enum
{
    PACKET_CMD_HANDSHAKE       = 0x20,
    PACKET_CMD_JUMP_TO_APP     = 0x21,
    PACKET_CMD_APP_DOWNLOAD    = 0x22,
    PACKET_CMD_APP_UPLOAD      = 0x23,
    PACKET_CMD_ERASE_FLASH     = 0x24,
    PACKET_CMD_CRC_FLASH       = 0x25,
    PACKET_CMD_START_UPDATE    = 0x26,
} en_packet_cmd_t;

/**
 * @brief Generic error codes
 */
typedef enum
{
    Ok                       = 0u,   /*!< No error */
    Error                    = 1u,   /*!< Non-specific error code */
    ErrorAddressAlignment    = 2u,   /*!< Address alignment does not match */
    ErrorAccessRights        = 3u,   /*!< Wrong mode (e.g. user/system) mode is set */
    ErrorInvalidParameter    = 4u,   /*!< Provided parameter is not valid */
    ErrorOperationInProgress = 5u,   /*!< A conflicting or requested operation is still in progress */
    ErrorInvalidMode         = 6u,   /*!< Operation not allowed in current mode */
    ErrorUninitialized       = 7u,   /*!< Module (or part of it) was not initialized properly */
    ErrorBufferFull          = 8u,   /*!< Circular buffer can not be written because the buffer is full */
    ErrorTimeout             = 9u,   /*!< Time Out error occurred (e.g. I2C arbitration lost, Flash time-out, etc.) */
    ErrorNotReady            = 10u,  /*!< A requested final state is not reached */
    OperationInProgress      = 11u,  /*!< Indicator for operation in progress (e.g. ADC conversion not finished, DMA channel used, etc.) */
} en_result_t;
/**
 *******************************************************************************
 ** \brief Packet command type enumeration
 ******************************************************************************/
typedef enum
{
    PACKET_CMD_TYPE_CONTROL     = 0x11,
    PACKET_CMD_TYPE_DATA        = 0x12,
} en_packet_cmd_type_t;

/*******************************************************************************
 * Global pre-processor symbols/macros ('#define')
 ******************************************************************************/
#define FRAME_HEAD_L                        0x6Du
#define FRAME_HEAD_H                        0xACu

/* Frame and packet size */
#define FRAME_SHELL_SIZE                    8
#define PACKET_INSTRUCT_SEGMENT_SIZE        10
#define PACKET_DATA_SEGMENT_SIZE            512
#define FRAME_MIN_SIZE                      PACKET_INSTRUCT_SEGMENT_SIZE
#define FRAME_MAX_SIZE                      (PACKET_DATA_SEGMENT_SIZE + PACKET_INSTRUCT_SEGMENT_SIZE + FRAME_SHELL_SIZE)

/* Frame structure defines */
#define FRAME_HEAD_H_INDEX                  0x00
#define FRAME_HEAD_L_INDEX                  0x01
#define FRAME_NUM_INDEX                     0x02
#define FRAME_XORNUM_INDEX                  0x03
#define FRAME_LENGTH_INDEX                  0x04
#define FRAME_PACKET_INDEX                  0x06

#define FRAME_RECV_TIMEOUT                  5               // ms
#define FRAME_NUM_XOR_BYTE                  0xFF

/* Packet structure defines */
#define PACKET_CMD_INDEX                   (FRAME_PACKET_INDEX + 0x00)
#define PACKET_TYPE_INDEX                  (FRAME_PACKET_INDEX + 0x01)
#define PACKET_RESULT_INDEX                (FRAME_PACKET_INDEX + 0x01)
#define PACKET_ADDRESS_INDEX               (FRAME_PACKET_INDEX + 0x02)
#define PACKET_FLASH_CRC_INDEX             (FRAME_PACKET_INDEX + 0x0A)
#define PACKET_DATA_INDEX                  (FRAME_PACKET_INDEX + PACKET_INSTRUCT_SEGMENT_SIZE)

#define FLASH_PAGE_SIZE             64u
#define FLASH_SECTOR_SIZE           0x800

/* Flash相关宏定义 */
#define FLASH_SIZE                  (FLASH_PAGE_SIZE * FLASH_SECTOR_SIZE)        //flash尺寸

/* BootLoader flash相关宏定义 */
#define BOOT_SIZE                   ( 0x4000ul )                        //BootLoader flash尺寸
/* DEPRECATED：OTA 暂存区已移至外部 SPI Flash，见 shared/ota_layout.h */
#define UPDATE_SIZE                 (0xC800ul) 
#define UPDATE_PRAM                  (0X1F800)

#define BOOT_PARA_ADDRESS           (FLASH_BASE + UPDATE_PRAM + 8U)   //BootLoader para存储地址
#define APP_UPGRADE_FLAG_ADDR       (FLASH_BASE + UPDATE_PRAM + 4U)   //更新标志
#define APP_RUN_ADDR                (FLASH_BASE + UPDATE_PRAM )  //启动地址存储

#define BLE_ADDRESS                  16U
#define BOOT_PARA_ADDRESS_BLE           (FLASH_BASE + UPDATE_PRAM + 8U + BLE_ADDRESS)   //BootLoader para存储地址
#define APP_UPGRADE_FLAG_ADDR_BLE       (FLASH_BASE + UPDATE_PRAM + 4U + BLE_ADDRESS)   //更新标志
#define APP_RUN_ADDR_BLE                (FLASH_BASE + UPDATE_PRAM + BLE_ADDRESS)  //启动地址存储

/* APP flash相关宏定义 */
#define APP_FLAG                    ((uint32_t)0x67890123UL)         //从BootLoader para区读到此值，表示APP需要更新
#define APP_UPGRADE_FLAG            ((uint32_t)0xA5B6C7FFUL)         //更新标志
#define APP_ADDRESS                 (FLASH_BASE + BOOT_SIZE)          //APP程序存储基地址
/*******************************************************************************
 * Global variable definitions ('extern')
 ******************************************************************************/

/*******************************************************************************
  Global function prototypes (definition in C source)
 ******************************************************************************/
extern void IAP_Init(void);
extern void IAP_Main(void);
extern void IAP_UpdateCheck(void);

#ifdef __cplusplus
}
#endif

#endif /* __IAP_H__ */

/*******************************************************************************
 * EOF (not truncated)
 ******************************************************************************/
