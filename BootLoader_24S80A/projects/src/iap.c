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
 * WARRANTY OF FITNESS FOR A PARTICULAR PURPOSE OR USE, AND THE IMPLIED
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
/** \file iap.c
 **
 **   - 2019-05-29  1.0  yangjp  First version for IAP function.
 **
 ******************************************************************************/

/*******************************************************************************
 * Include files
 ******************************************************************************/
#include "iap.h"
#include <string.h>
#include "spi_flash.h"
#include "ota_layout.h"   /* 与 App 共用的分区/元数据定义 */

#include "n32wb43x_crc.h"
#include "n32wb43x_tim.h"


/********************************************
***********************************
 * Local type definitions ('typedef')
 ******************************************************************************/

/*******************************************************************************
 * Local pre-processor symbols/macros ('#define')
 ******************************************************************************/
#define MODEM_USART_BAUD_RATE           (115200UL)
#define FRAME_CRC16_INIT_VALUE          (0xA28C)
/*******************************************************************************
 * Global variable definitions (declared in header file with 'extern')
 ******************************************************************************/
typedef void (*pFunction)(void);


//func_ptr_t JumpToApplication;
uint8_t u8FrameData[FRAME_MAX_SIZE];       //帧存储缓存
uint32_t u32FrameDataIndex;                //帧存储缓存索引
uint32_t  u32FrameSize;

uint32_t u32FrameRecvOverTime;             //帧接收超时计数器，在(1ms)定时器中断中计数，在串口中断中清零

en_frame_recv_status_t enFrameRecvStatus;

uint8_t u8FrameData_Tx[FRAME_MAX_SIZE];       //帧存储缓存
uint32_t u32FrameDataIndex_Tx;                //帧存储缓存索引
uint32_t  u32FrameSize_Tx;
/*******************************************************************************
 * Local function prototypes ('static')
 ******************************************************************************/
static void IAP_ResetConfig(void);

/*******************************************************************************
 * Local variable definitions ('static')
 ******************************************************************************/


#define USART485            USART3
#define USART485_GPIO       GPIOC
#define USART485_CLK        RCC_APB1_PERIPH_USART3
#define USART485_GPIO_CLK   RCC_APB2_PERIPH_GPIOC
#define USART485_RxPin      GPIO_PIN_11
#define USART485_TxPin      GPIO_PIN_10
#define USART485_Rx_GPIO_AF GPIO_AF5_USART3
#define USART485_Tx_GPIO_AF GPIO_AF5_USART3
#define USART485_APBxClkCmd RCC_EnableAPB1PeriphClk
#define USART485_IRQn       USART3_IRQn
#define USART485_IRQHandler USART3_IRQHandler
#define UARTTxRxm_PORT    GPIOA
#define UARTTxRxm_PIN     GPIO_PIN_15   
/* ===== 新板 24S80A 电源控制脚 =====
 * PC3  = 主电源自锁(实测：高=维持自锁，12V 及其派生的 5V/外围3V3 保持供电；
 *        低=释放自锁，外围掉电)。MCU 的 3V3 独立供电，此脚不会关掉 MCU。
 *        boot 必须置高，否则外围掉电、读不到挂在 3.3V 域上的 SPI Flash
 * PA1  = 5V 轨使能 (高有效)   PC15 = 3V3 轨使能 (低有效)
 *        复位后 GPIO 浮空，boot 必须显式驱动，否则 SPI Flash 可能没电
 * 注: 三路有效电平均已上板实测确认 */
#define PWR_LATCH_PORT GPIOC
#define PWR_LATCH_PIN  GPIO_PIN_3
#define M5V_CTRL_PORT  GPIOA
#define M5V_CTRL_PIN   GPIO_PIN_1
#define M3V3_CTRL_PORT GPIOC
#define M3V3_CTRL_PIN  GPIO_PIN_15

/* DEPRECATED：搬运长度改由 OTA 元数据给出，不再用固定扇区数 */
#define ERASE_MAX 25

/**
 * @brief dealy cycles.
 */
__ASM  void delay_cycles(uint32_t i)
{
    SUBS r0, #1
    BNE delay_cycles
    BX LR
}

void delay_n_10us(uint32_t value)
{
    delay_cycles(400*value);
}

uint16_t Cal_CRC16(uint8_t * p_data, uint16_t offset, uint16_t size)
{
	uint8_t u8Cnt;
	uint16_t u16CrcResult = FRAME_CRC16_INIT_VALUE;
	int u32Offset = offset;

	while (size != 0)
	{
		u16CrcResult ^= p_data[u32Offset++];
		for (u8Cnt = 0; u8Cnt < 8; u8Cnt++)
		{
			if ((u16CrcResult & 0x1) == 0x1)
			{
				u16CrcResult >>= 1;
				u16CrcResult ^= 0x8408;
			}
			else
			{
				u16CrcResult >>= 1;
			}
		}
		size--;
	}
	u16CrcResult = (uint16_t)(~u16CrcResult);

	return u16CrcResult;
}



void RCC_Configuration(void)
{
	
    /* Enable GPIO clock */
    RCC_EnableAPB2PeriphClk(USART485_GPIO_CLK, ENABLE);
    /* Enable USART485 and USARTz Clock */
    USART485_APBxClkCmd(USART485_CLK, ENABLE);
}

/**
 * @brief  Configures the different GPIO ports.
 */
void GPIO_Configuration(void)
{
    GPIO_InitType GPIO_InitStructure;

    /* Initialize GPIO_InitStructure */
    GPIO_InitStruct(&GPIO_InitStructure);

    /* Configure USART485 Tx as alternate function push-pull */
    GPIO_InitStructure.Pin            = USART485_TxPin;    
    GPIO_InitStructure.GPIO_Mode      = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Alternate = USART485_Tx_GPIO_AF;
    GPIO_InitPeripheral(USART485_GPIO, &GPIO_InitStructure);

    /* Configure USART485 Rx as alternate function push-pull and pull-up */
    GPIO_InitStructure.Pin            = USART485_RxPin;
    GPIO_InitStructure.GPIO_Pull      = GPIO_Pull_Up;
    GPIO_InitStructure.GPIO_Alternate = USART485_Rx_GPIO_AF;
    GPIO_InitPeripheral(USART485_GPIO, &GPIO_InitStructure);    



}

/**
 * @brief  Configures the nested vectored interrupt controller.
 */
static void NVIC_Configuration(void)
{
    NVIC_InitType NVIC_InitStructure;

    /* Configure the NVIC Preemption Priority Bits */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_0);

    /* Enable the USART485 Interrupt */
    NVIC_InitStructure.NVIC_IRQChannel            = USART485_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd         = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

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
        GPIO_InitStructure.GPIO_Mode  = GPIO_Mode;
        GPIO_InitPeripheral(GPIOx, &GPIO_InitStructure);
    }


}

void Usart_Init(void)
{
    USART_InitType USART_InitStructure;
    RCC_Configuration();

    /* NVIC configuration */
    NVIC_Configuration();

    /* Configure the GPIO ports */
    GPIO_Configuration();
    PortInit(UARTTxRxm_PORT, UARTTxRxm_PIN, GPIO_Mode_Out_PP); 

    /* LPUARTy and USARTz configuration ------------------------------------------------------*/

    USART_InitStructure.BaudRate            = MODEM_USART_BAUD_RATE;
    USART_InitStructure.WordLength          = USART_WL_8B;
    USART_InitStructure.StopBits            = USART_STPB_1;
    USART_InitStructure.Parity              = USART_PE_NO;
    USART_InitStructure.HardwareFlowControl = USART_HFCTRL_NONE;
    USART_InitStructure.Mode                = USART_MODE_RX | USART_MODE_TX;
    /* Configure USART485 and USARTz */
    USART_Init(USART485, &USART_InitStructure);


    /* Enable USART485 Receive and Transmit interrupts */
    USART_ConfigInt(USART485, USART_INT_RXDNE, ENABLE);

    /* Enable the USART485 and USARTz */
    USART_Enable(USART485, ENABLE);

    GPIO_ResetBits(UARTTxRxm_PORT, UARTTxRxm_PIN);

}

void USART3_Usart_send(uint8_t *p_data, uint32_t len)
{

    memcpy(u8FrameData_Tx, p_data, len);
    u32FrameDataIndex_Tx = 0;
    u32FrameSize_Tx = len;
    GPIO_SetBits(UARTTxRxm_PORT, UARTTxRxm_PIN);
    delay_n_10us(10);
    USART_ConfigInt(USART485, USART_INT_TXDE, ENABLE);
}
void Usart_Denit(void)  
{
    USART485_APBxClkCmd(USART485_CLK, DISABLE);
    USART_DeInit(USART485);    
}
/**
 *******************************************************************************
 ** \brief modem文件中相关变量参数初始化
 **
 ** \param [out] None
 ** \param [in]  None
 **
 ** \retval None
 **
 ******************************************************************************/
void Modem_RamInit(void)
{    
    uint32_t i;
    
    enFrameRecvStatus = FRAME_RECV_IDLE_STATUS;                         //帧状态初始化为空闲状态
    
    for (i=0; i<FRAME_MAX_SIZE; i++)
    {
        u8FrameData[i] = 0;                                             //帧数据缓存初始化为零
    }
    
    u32FrameDataIndex = 0;                                              //帧缓存数组索引值初始化为零
}

/**
 *******************************************************************************
 ** \brief 应答帧处理
 **
 ** \param [out] u8TxBuff               发送缓存指针
 ** \param [in] u16TxLength             待发送数据长度
 **
 ** \retval None
 **
 ******************************************************************************/
void Modem_SendFrame(uint8_t *u8TxBuff, uint16_t u16TxLength)
{
    uint16_t u16Crc16;

    u8TxBuff[FRAME_LENGTH_INDEX] = u16TxLength & 0x00FF;                   //存储数据包长度
    u8TxBuff[FRAME_LENGTH_INDEX + 1] = u16TxLength >> 8;
    u16Crc16 = Cal_CRC16(u8TxBuff,FRAME_PACKET_INDEX, u16TxLength);      //计算数据包的CRC校验值
    u8TxBuff[FRAME_PACKET_INDEX + u16TxLength] = u16Crc16 & 0x00FF;        //存储CRC至数据包
    u8TxBuff[FRAME_PACKET_INDEX + u16TxLength + 1] = u16Crc16 >> 8;
    
    USART3_Usart_send(&u8TxBuff[0], FRAME_PACKET_INDEX + u16TxLength + 2);     //发送应答帧
    
}

static uint16_t FLASH_PageNumber(uint32_t u32Size)
{
    uint16_t u32PageNum = u32Size / FLASH_SECTOR_SIZE;

    if ((u32Size % FLASH_SECTOR_SIZE) != 0)
    {
        u32PageNum += 1u;
    }

    return u32PageNum;
}

static void Tim_init()
{
    TIM_TimeBaseInitType TIM_TimeBaseStructure;
    uint16_t PrescalerValue = 0;
    NVIC_InitType NVIC_InitStructure;
      //tim初始化
    RCC_ClocksType RCC_Clocks;

    /* PCLK2 = HCLK/4 */
    RCC_ConfigPclk2(RCC_HCLK_DIV4);

    /* TIM1 clock enable */
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_TIM1, ENABLE);
    
    /* Enable the TIM1 global Interrupt */
    NVIC_InitStructure.NVIC_IRQChannel                   = TIM1_UP_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    
    RCC_GetClocksFreqValue(&RCC_Clocks);
    /* Compute the prescaler value */
    PrescalerValue = 0;

    /* Time base configuration */
    TIM_TimeBaseStructure.Period    = 65535;
    TIM_TimeBaseStructure.Prescaler = 0;
    TIM_TimeBaseStructure.ClkDiv    = 0;
    TIM_TimeBaseStructure.CntMode   = TIM_CNT_MODE_UP;
    
    PrescalerValue = RCC_Clocks.Pclk2Freq/1000; //1ms

    TIM_InitTimeBase(TIM1, &TIM_TimeBaseStructure);

    /* Prescaler configuration */
    TIM_ConfigPrescaler(TIM1, PrescalerValue, TIM_PSC_RELOAD_MODE_IMMEDIATE);

    /* TIM1 enable update irq */
    TIM_ConfigInt(TIM1, TIM_INT_UPDATE, ENABLE);

    /* TIM1 enable counter */
    TIM_Enable(TIM1, ENABLE);
}
static void Tim_Deinit()
{
        
    RCC->APB2PRST |= RCC_APB2_PERIPH_TIM1;
    RCC->APB2PRST &= ~(RCC_APB2_PERIPH_TIM1);
    RCC->APB2PCLKEN &= ~(RCC_APB2_PERIPH_TIM1);
}

uint32_t flash_Erase_Sector(uint32_t address, uint32_t size)
{
    uint32_t error = 0;
    uint32_t offset = 0;
    FLASH_Unlock();
    if(FLASH_HSICLOCK_DISABLE == FLASH_ClockInit())
    {
 
        while(1);
    }    
    while(offset < size){
        
        if(FLASH_COMPL != FLASH_EraseOnePage(address + offset))
        {
            error = 1;
            break;
        }
        offset += 512;
    }
    
    
    FLASH_Lock();
    return error;
}

uint32_t flash_Write(uint32_t address, uint8_t* p_data, uint32_t len)
{
    uint32_t error = 0;
    uint32_t offset = 0;
        if(FLASH_HSICLOCK_DISABLE == FLASH_ClockInit())
    {
        while(1);
    }  
    FLASH_Unlock();
   
    while(offset < len){
        if(FLASH_COMPL != FLASH_ProgramWord(address + offset,  *(uint32_t *)(p_data + offset)))
        {
            error = 1;
            break;
        }
        offset += 4;
    }
    FLASH_Lock();

    return error;

}

void read_flash(uint32_t addr, uint8_t *buffer, uint32_t byte_count)
{
    volatile uint8_t *flash_ptr = (volatile uint8_t*)addr;
    
    for(uint32_t i = 0; i < byte_count; i++)
    {
        buffer[i] = flash_ptr[i];
    }
}

/*******************************************************************************
 * Function implementation - global ('extern') and local ('static')
 ******************************************************************************/
/**
 *******************************************************************************
 ** \brief  IAP 初始化
 **
 ** \param  [in] None
 **
 ** \retval None
 **
 ******************************************************************************/
void IAP_Init(void)
{
    /* PC3 置高 = 维持主电源自锁，保证 12V/5V/3.3V 外围域不被切断。
       先写 ODR 再切输出：PortInit 切推挽时 ODR 复位值为 0，若先切输出会在 PC3 上
       打出一个低电平毛刺，等于对自锁电路发一次释放脉冲。 */
    GPIO_SetBits(PWR_LATCH_PORT, PWR_LATCH_PIN);
    PortInit(PWR_LATCH_PORT, PWR_LATCH_PIN, GPIO_Mode_Out_PP);
    /* 显式使能外围轨：5V 先起，延时后再起 3V3(与 App Port_Config 同序)，
       SPI Flash 挂在 3.3V 域，不供电则读不到 OTA 镜像 */
    PortInit(M5V_CTRL_PORT, M5V_CTRL_PIN, GPIO_Mode_Out_PP);
    GPIO_SetBits(M5V_CTRL_PORT, M5V_CTRL_PIN);
    delay_n_10us(500);      /* 5ms：boot 无 Delay_ms，用自带的 10us 延时 */
    PortInit(M3V3_CTRL_PORT, M3V3_CTRL_PIN, GPIO_Mode_Out_PP);
    GPIO_ResetBits(M3V3_CTRL_PORT, M3V3_CTRL_PIN);
    delay_n_10us(500);      /* 5ms：boot 无 Delay_ms，用自带的 10us 延时 */

    Usart_Init();
    Modem_RamInit(); 
    Tim_init();
    SpiFlash_Init();          /* OTA 暂存区在外部 SPI Flash，boot 需读取 */
}
/**
 *******************************************************************************
 ** \brief 上位机数据帧解析及处理
 **
 ** \param [in] None             
 **
 ** \retval Ok                          APP程序升级完成，并接受到跳转至APP命令
 ** \retval OperationInProgress         数据处理中
 ** \retval Error                       通讯错误
 **
 ******************************************************************************/

en_result_t Modem_Process(void)
{
    uint8_t  u8Cmd, u8FlashAddrValid, u8Cnt, u8Ret;
    uint16_t u16DataLength, u16PageNum, u16Ret,t1;
    static uint32_t u32FlashAddr, u32FlashLength, u32Temp;
    static uint32_t u32AppAddr  = APP_ADDRESS;
    uint32_t u32Appflg  = APP_FLAG;
    uint32_t u32updata = APP_UPGRADE_FLAG;

    if (enFrameRecvStatus == FRAME_RECV_PROC_STATUS)                //有数据帧待处理, enFrameRecvStatus值在串口中断中调整
    {
        u8Cmd = u8FrameData[PACKET_CMD_INDEX];                      //获取帧指令码
        if (PACKET_CMD_TYPE_DATA == u8FrameData[PACKET_TYPE_INDEX]) //如果是数据指令
        {
            u8FlashAddrValid = 0u;
            
            u32FlashAddr = FLASH_BASE+u8FrameData[PACKET_ADDRESS_INDEX] +      //读取地址值
                           (u8FrameData[PACKET_ADDRESS_INDEX + 1] << 8)  +
                           (u8FrameData[PACKET_ADDRESS_INDEX + 2] << 16) +
                           (u8FrameData[PACKET_ADDRESS_INDEX + 3] << 24);
            if ((u32FlashAddr >= (FLASH_BASE + BOOT_SIZE)) && (u32FlashAddr < (FLASH_BASE + FLASH_SIZE)))  //如果地址值在有效范围内
            {
                u8FlashAddrValid = 1u;                              //标记地址有效
            }
        }
        
        switch (u8Cmd)                                              //根据指令码跳转执行
        {
            case  PACKET_CMD_HANDSHAKE    :                         //握手帧 指令码
                u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_OK;   //返回状态为：正确
                Modem_SendFrame(&u8FrameData[0], PACKET_INSTRUCT_SEGMENT_SIZE);   //发送应答帧给上位机
                break;
            case  PACKET_CMD_ERASE_FLASH  :                         //擦除flash 指令码
                if ((u32FlashAddr % FLASH_SECTOR_SIZE) != 0)        //如果擦除地址不是页首地址
                {
                    u8FlashAddrValid = 0u;                          //标记地址无效
                }

                if (1u == u8FlashAddrValid)                         //如果地址有效
                {
                    u32Temp = u8FrameData[PACKET_DATA_INDEX] +      //获取待擦除flash尺寸
                              (u8FrameData[PACKET_DATA_INDEX + 1] << 8)  +
                              (u8FrameData[PACKET_DATA_INDEX + 2] << 16) +
                              (u8FrameData[PACKET_DATA_INDEX + 3] << 24);
                    u16PageNum = FLASH_PageNumber(u32Temp);          //计算需擦除多少页
                    u32AppAddr = u32FlashAddr;
                        u8Ret = flash_Erase_Sector(u32FlashAddr,(u16PageNum * FLASH_SECTOR_SIZE));
                        if (Ok != u8Ret)                             //如果擦除失败，反馈上位机错误代码
                        {
                            u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_ERROR;
                            break;
                        }
    
                    if (Ok == u8Ret)                                 //如果全部擦除成功，反馈上位机成功
                    {
                        u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_OK;
                    }else                                            //如果擦除失败，反馈上位机错误超时标志
                    {
                        u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_TIMEOUT;
                    }
                }
                else                                                 //地址无效，反馈上位机地址错误
                {
                    u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_ADDR_ERROR;
                }
                Modem_SendFrame(&u8FrameData[0], PACKET_INSTRUCT_SEGMENT_SIZE);             //发送应答帧到上位机
                break;
            case  PACKET_CMD_APP_DOWNLOAD :                          //数据下载 指令码
                if (1u == u8FlashAddrValid)                          //如果地址有效
                {
                    u16DataLength = u8FrameData[FRAME_LENGTH_INDEX] + (u8FrameData[FRAME_LENGTH_INDEX + 1] << 8)
                                     - PACKET_INSTRUCT_SEGMENT_SIZE; //获取数据包中的数据长度(不包含指令码指令类型等等)
                    if (u16DataLength > PACKET_DATA_SEGMENT_SIZE)    //如果数据长度大于最大长度
                    {
                        u16DataLength = PACKET_DATA_SEGMENT_SIZE;    //设置数据最大值
                    }
                    u8Ret = flash_Write(u32FlashAddr, (uint8_t *)&u8FrameData[PACKET_DATA_INDEX], u16DataLength); //把所有数据写入flash
                    if (Ok != u8Ret)                                 //如果写数据失败       
                    {
                        u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_ERROR;                //反馈上位机错误 标志
                    }
                    else                                             //如果写数据成功
                    {
                        u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_OK;                   //反馈上位机成功 标志
                    }
                }
                else                                                 //如果地址无效
                {
                    u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_ADDR_ERROR;               //反馈上位机地址错误
                }
                Modem_SendFrame(&u8FrameData[0], PACKET_INSTRUCT_SEGMENT_SIZE);             //发送应答帧到上位机
                break;
            case  PACKET_CMD_CRC_FLASH    :                          //查询flash校验值 指令码
                if (1u == u8FlashAddrValid)                          //如果地址有效
                {
                    u32FlashLength =  u8FrameData[PACKET_DATA_INDEX] +                 
                                    (u8FrameData[PACKET_DATA_INDEX + 1] << 8)  +
                                    (u8FrameData[PACKET_DATA_INDEX + 2] << 16) +
                                    (u8FrameData[PACKET_DATA_INDEX + 3] << 24);             //获取待校验flash大小
                    if ((u32FlashLength + u32FlashAddr) > (FLASH_BASE + FLASH_SIZE))        //如果flash长度超出有效范围
                    {
                        u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_FLASH_SIZE_ERROR;     //反馈上位机flash尺寸错误
                    }else
                    {
             
                        u16Ret = Cal_CRC16(((unsigned char *)u32FlashAddr),0, u32FlashLength);//读取flash指定区域的值并计算crc值
                        u8FrameData[PACKET_FLASH_CRC_INDEX] = (uint8_t)u16Ret;              //把crc值存储到应答帧
                        u8FrameData[PACKET_FLASH_CRC_INDEX+1] = (uint8_t)(u16Ret>>8);
                        u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_OK;                   //反馈上位机成功 标志
                    }
                }
                else                                                                        //如果地址无效
                {
                    u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_ADDR_ERROR;               //反馈上位机地址错误
                }
                Modem_SendFrame(&u8FrameData[0], PACKET_INSTRUCT_SEGMENT_SIZE+2);           //发送应答帧到上位机
                break;
            case  PACKET_CMD_JUMP_TO_APP  :                          //跳转至APP 指令码     
                flash_Erase_Sector(APP_UPGRADE_FLAG_ADDR, 4);
                u8Ret = flash_Write(BOOT_PARA_ADDRESS, (uint8_t*)&u32updata, 4);
                u8Ret =  flash_Write(APP_RUN_ADDR, (uint8_t*)&u32AppAddr, 4);

                u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_OK;    //反馈上位机成功
                Modem_SendFrame(&u8FrameData[0], PACKET_INSTRUCT_SEGMENT_SIZE);             //发送应答帧到上位机
                return Ok;                                           //APP更新完成，返回OK，接下来执行跳转函数，跳转至APP
            case  PACKET_CMD_APP_UPLOAD   :                          //数据上传
                if (1u == u8FlashAddrValid)                          //如果地址有效
                {
                    u32Temp = u8FrameData[PACKET_DATA_INDEX] +
                              (u8FrameData[PACKET_DATA_INDEX + 1] << 8)  +
                              (u8FrameData[PACKET_DATA_INDEX + 2] << 16) +
                              (u8FrameData[PACKET_DATA_INDEX + 3] << 24);                   //读取上传数据长度
                    if (u32Temp > PACKET_DATA_SEGMENT_SIZE)                                 //如果数据长度大于最大值
                    {
                        u32Temp = PACKET_DATA_SEGMENT_SIZE;                                 //设置数据长度为最大值
                    }
                    read_flash(u32FlashAddr, (uint8_t *)&u8FrameData[PACKET_DATA_INDEX], u32Temp); //读flash数据
                    u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_OK;                       //反馈上位机成功 标志
                    Modem_SendFrame(&u8FrameData[0], PACKET_INSTRUCT_SEGMENT_SIZE + u32Temp);//发送应答帧到上位机
                }
                else                                                  //如果地址无效
                {
                    u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_ADDR_ERROR;               //反馈上位机地址错误 标志
                    Modem_SendFrame(&u8FrameData[0], PACKET_INSTRUCT_SEGMENT_SIZE);         //发送应答帧到上位机
                }
                break;
            case  PACKET_CMD_START_UPDATE :                           //启动APP更新(此指令正常在APP程序中调用)
                u8FrameData[PACKET_RESULT_INDEX] = PACKET_ACK_OK;     //反馈上位机成功 标志
                u8FrameData[PACKET_DATA_INDEX]      = (uint8_t)(( BOOT_SIZE) & 0xFFU);
                u8FrameData[PACKET_DATA_INDEX + 1U] = (uint8_t)((( BOOT_SIZE) >> 8U) & 0xFFU);
                Modem_SendFrame(&u8FrameData[0], PACKET_INSTRUCT_SEGMENT_SIZE+2);             //发送应答帧到上位机
                break;
        }
        enFrameRecvStatus = FRAME_RECV_IDLE_STATUS;                   //帧数据处理完成，帧接收状态恢复到空闲状态
    }
    
    return OperationInProgress;                                       //返回，APP更新中。。。
}
//串口中断
void  USART485_IRQHandler(void)
{

   static uint8_t   recvData;
    static uint16_t  u16Crc16 ,u3;
    
     if (USART_GetIntStatus(USART485, USART_INT_RXDNE) != RESET)                                   //获取串口数据接收标志位
    {
                                              //清除串口数据接收标志位
        
        u32FrameRecvOverTime = 0;                                       //帧接收超时计数器，清零
        recvData = (uint8_t)USART_ReceiveData(USART485);                                  //获取串口接收数据
        switch(enFrameRecvStatus)
        {
            case FRAME_RECV_IDLE_STATUS     :                           //当前处于空闲状态
                if (recvData == FRAME_HEAD_L)                           //收到帧头第一个字节
                {
                    u8FrameData[FRAME_HEAD_H_INDEX] = recvData;         //保存数据
                    enFrameRecvStatus = FRAME_RECV_HEADER_STATUS;       //帧接收进入下一状态:  空闲状态
                }
                break;
            case FRAME_RECV_HEADER_STATUS   :                           //当前处于接收帧头状态
                if (recvData == FRAME_HEAD_H)                           //收到帧头第二个字节
                {
                    u8FrameData[FRAME_HEAD_L_INDEX] = recvData;         //保存数据
                    u32FrameDataIndex = FRAME_NUM_INDEX;                //数组下标从帧头的下一位置开始计数
                    enFrameRecvStatus = FRAME_RECV_DATA_STATUS;         //帧接收进入下一状态:  接收帧数据状态
                }else if (recvData == FRAME_HEAD_L)                     //收到帧头第一个字节
                {
                    u8FrameData[FRAME_HEAD_H_INDEX] = recvData;         //保存数据
                    enFrameRecvStatus = FRAME_RECV_HEADER_STATUS;       //帧接收进入下一状态
                }else                                                   //数据错误
                {
                    enFrameRecvStatus = FRAME_RECV_IDLE_STATUS;         //帧接收恢复到初始状态:  空闲状态
                }
                break;
            case FRAME_RECV_DATA_STATUS     :                           //当前处于接收帧数据状态
                u8FrameData[u32FrameDataIndex++] = recvData;
                if (u32FrameDataIndex == (FRAME_NUM_INDEX+2))           //已经接收到数据帧序号及校验值
                {
                    if ((u8FrameData[FRAME_NUM_INDEX] != (u8FrameData[FRAME_XORNUM_INDEX] ^ FRAME_NUM_XOR_BYTE)))                    //数据帧序号及校验值不匹配
                    {
                        enFrameRecvStatus = FRAME_RECV_IDLE_STATUS;     //帧接收恢复到初始状态
                        return;                                         //错误返回
                    }
                }else if (u32FrameDataIndex == (FRAME_LENGTH_INDEX+2))  //已经收到包长度数据
                {
                    u32FrameSize = u8FrameData[FRAME_LENGTH_INDEX] + (u8FrameData[FRAME_LENGTH_INDEX + 1] << 8) + FRAME_SHELL_SIZE;  //计算此帧的长度
                    if ((u32FrameSize < FRAME_MIN_SIZE) || (u32FrameSize > FRAME_MAX_SIZE))  //帧长度不在有效范围内
                    {
                        enFrameRecvStatus = FRAME_RECV_IDLE_STATUS;     //帧接收恢复到初始状态
                        return;                                         //错误返回
                    }
                }else if ((u32FrameDataIndex > (FRAME_LENGTH_INDEX+2)) && (u32FrameDataIndex == u32FrameSize))                       //帧数据接收完毕
                {
                     u16Crc16 = u8FrameData[u32FrameDataIndex-2] + (u8FrameData[u32FrameDataIndex-1]<<8);
                    //if (CRC16_CalcBufCrc(&u8FrameData[FRAME_PACKET_INDEX], (u32FrameSize-FRAME_SHELL_SIZE)) == u16Crc16)                    //如果CRC校验通过
                    if (Cal_CRC16(u8FrameData,FRAME_PACKET_INDEX, (u32FrameSize-FRAME_SHELL_SIZE)) == u16Crc16)                    //如果CRC校验通过
                    {
                        enFrameRecvStatus = FRAME_RECV_PROC_STATUS;     //帧接收进入下一状态:  帧处理状态                    
                    }else                                               //校验失败
                    {
                        enFrameRecvStatus = FRAME_RECV_IDLE_STATUS;     //帧接收恢复到初始状态
                        return;                                         //错误返回
                    }
                }
                break;
            case FRAME_RECV_PROC_STATUS     :                           //当前处于帧处理状态
                break;
        }
    }
     if (USART_GetIntStatus(USART485, USART_INT_TXDE) != RESET)                                   //获取串口数据接收标志位
    { 
        if (u32FrameDataIndex_Tx < u32FrameSize_Tx)
        {
           USART_SendData(USART485,u8FrameData_Tx[u32FrameDataIndex_Tx++]);
        }
        else
        {
            USART_ConfigInt(USART485, USART_INT_TXC, ENABLE);
            USART_ConfigInt(USART485, USART_INT_TXDE, DISABLE);
            u32FrameDataIndex_Tx = 0;
            u32FrameSize_Tx = 0;
        }  
   }

       if (USART_GetIntStatus(USART485, USART_INT_TXC) == SET)
    {
        GPIO_ResetBits(UARTTxRxm_PORT, UARTTxRxm_PIN);
        USART_ClrIntPendingBit(USART485, USART_INT_TXC);
        USART_ConfigInt(USART485, USART_INT_RXDNE, ENABLE);
      
    }
}

/**
 *******************************************************************************
 ** \brief 定时器中断函数，1ms中断一次，用于监测串口数据接收超时，及帧数据处理超时
 **
 ** \param [out] None
 ** \param [in]  None
 **
 ** \retval None
 **
 ******************************************************************************/
void TIM1_UP_IRQHandler(void)
{
    
    if (TIM_GetIntStatus(TIM1, TIM_INT_UPDATE) != RESET)
    {
        TIM_ClrIntPendingBit(TIM1, TIM_INT_UPDATE);

         u32FrameRecvOverTime++;        
        if ((enFrameRecvStatus == FRAME_RECV_HEADER_STATUS) || (enFrameRecvStatus == FRAME_RECV_DATA_STATUS))   //处于帧接收过程中
        {
            if (u32FrameRecvOverTime++ > 10)                            //超过10ms没有收到到数据，异常
            {
                enFrameRecvStatus = FRAME_RECV_IDLE_STATUS;             //帧接收恢复到初始状态
            }
        }else if (enFrameRecvStatus == FRAME_RECV_PROC_STATUS)          //处于帧处理状态
        {
            if (u32FrameRecvOverTime++ > 4500)                          //超过4.5s没有收到到数据，异常 (上位机超过5s没收到应答帧，会重发数据帧)
            {
                enFrameRecvStatus = FRAME_RECV_IDLE_STATUS;             //帧接收恢复到初始状态
            }
        }
    }
}

/**
 * @brief   Actually jumps to the user application.
* @param   address: 
 * @return  void
 */
void flash_jump_to_app(uint32_t address)
{
    pFunction Jump_To_Application;
    uint32_t JumpAddress;
    /* 栈顶合法性校验：空片/擦除后首字为 0xFFFFFFFF，跳过去必然跑飞。
       N32WB436 SRAM 为 0x20000000 起 32KB，故要求栈顶落在 SRAM 区间内。 */
    if (((*(__IO uint32_t*)address) & 0x2FFE0000) == 0x20000000)
    {
        /* Jump to user application */
        JumpAddress = *(__IO uint32_t*) (address + 4);
        Jump_To_Application = (pFunction) JumpAddress;
			


        /* Initialize user application's Stack Pointer */
        __set_MSP(*(__IO uint32_t*) address);
        
        Jump_To_Application();
    }
}

#define BUFFER_SIZE  1024  // 分块搬运，减少 RAM 占用

/* CRC16 分块累算：与本文件 Cal_CRC16 同算法(多项式 0x8408 / 初值 0xA28C / 末尾取反)，
 * 拆出初值与取反，便于对外部 SPI Flash 分块计算。必须与 App 侧 OtaSpiCrc16 结果一致。 */
static uint16_t Crc16Feed(uint16_t u16Crc, const uint8_t *p, uint32_t size)
{
    uint8_t u8Cnt;
    while (size--)
    {
        u16Crc ^= *p++;
        for (u8Cnt = 0; u8Cnt < 8; u8Cnt++)
            u16Crc = (u16Crc & 0x1u) ? (uint16_t)((u16Crc >> 1) ^ 0x8408) : (uint16_t)(u16Crc >> 1);
    }
    return u16Crc;
}

/* 计算 SPI Flash 暂存区一段数据的 CRC16 */
static uint16_t OtaSpiCrc16(uint32_t dwSpiAddr, uint32_t dwLen)
{
    uint8_t  buf[64];
    uint16_t u16Crc = FRAME_CRC16_INIT_VALUE;
    while (dwLen)
    {
        uint32_t chunk = (dwLen > sizeof buf) ? (uint32_t)sizeof buf : dwLen;
        SpiFlash_Read(dwSpiAddr, buf, chunk);
        u16Crc = Crc16Feed(u16Crc, buf, chunk);
        dwSpiAddr += chunk;
        dwLen     -= chunk;
    }
    return (uint16_t)(~u16Crc);
}

/* 把外部 SPI Flash 暂存区的镜像搬进内部 App 区。
 * 与原 ram_based_copy 的区别：源从内部 Flash 改为 SPI Flash，
 * 且长度由 OTA 元数据给出，不再是固定的 ERASE_MAX*FLASH_SECTOR_SIZE。 */
static void ota_copy_from_spi(uint32_t dwLen)
{
    static uint8_t buffer[BUFFER_SIZE];
    uint32_t offset = 0;

    dwLen = (dwLen + 3u) & ~3u;          /* flash_Write 按 4 字节编程 */
    while (offset < dwLen)
    {
        uint32_t chunk = (dwLen - offset > BUFFER_SIZE) ? BUFFER_SIZE : (dwLen - offset);
        SpiFlash_Read(FLASH_OTA_START + offset, buffer, chunk);
        flash_Write(APP_ADDRESS + offset, buffer, chunk);
        offset += chunk;
    }
}  

/**
 *******************************************************************************
 ** \brief  IAP APP程序升级主函数.
 **
 ** \param  None
 **
 ** \retval None
 **
 ******************************************************************************/
void IAP_Main(void)
{
    en_result_t enRet;         
    while (1)
    {
        enRet = Modem_Process();                       //APP程序更新处理
        
        if (Ok == enRet)
        {
            delay_n_10us(1000);                 //等待
            IAP_ResetConfig();                         //复位所有外设模块
            NVIC_SystemReset();
        }
    }
}

/**
 *******************************************************************************
 ** \brief  检查BootPara标记区数据值，判断是否需要升级APP程序.
 **
 ** \param  None
 **
 ** \retval None
 **
 ******************************************************************************/
void IAP_UpdateCheck(void)
{
    uint32_t u32AppAddr;

    if(APP_UPGRADE_FLAG != *(__IO uint32_t *)APP_UPGRADE_FLAG_ADDR)
    {
         if ((APP_FLAG == *(__IO uint32_t *)BOOT_PARA_ADDRESS))
         {
             u32AppAddr = *(__IO uint32_t *)APP_RUN_ADDR;
             if ((u32AppAddr >= (FLASH_BASE + BOOT_SIZE)) && (u32AppAddr < (FLASH_BASE + FLASH_SIZE))) 
             {
                 flash_Erase_Sector(BOOT_PARA_ADDRESS, 4);
                IAP_ResetConfig();
                flash_jump_to_app(u32AppAddr);
             }
         }else if(APP_FLAG == *(__IO uint32_t *)(BOOT_PARA_ADDRESS_BLE))
         {
             u32AppAddr = *(__IO uint32_t *)(APP_RUN_ADDR_BLE);
             if ((u32AppAddr >= (FLASH_BASE + BOOT_SIZE)) && (u32AppAddr < (FLASH_BASE + FLASH_SIZE)))
             {
                 /* 元数据必须先读进 RAM —— 下面擦参数页会把它一并擦掉 */
                 uint32_t dwMagic = *(__IO uint32_t *)OTA_META_MAGIC_ADDR;
                 uint32_t dwLen   = *(__IO uint32_t *)OTA_META_LEN_ADDR;
                 uint16_t wCrcExp = (uint16_t)(*(__IO uint32_t *)OTA_META_CRC_ADDR);

                 flash_Erase_Sector(BOOT_PARA_ADDRESS_BLE, 4);

                 /* 搬运前自校：magic/长度合法且 CRC 相符才搬，否则跳回旧 App 不变砖 */
                 if ((dwMagic == OTA_META_MAGIC) && (dwLen > 0u) && (dwLen <= FLASH_OTA_SIZE)
                     && (OtaSpiCrc16(FLASH_OTA_START, dwLen) == wCrcExp))
                 {
                     /* 按实际镜像长度线性擦 App 区。
                        原实现 flash_Erase_Sector(APP_ADDRESS, u8Cnt*FLASH_SECTOR_SIZE) 是
                        从同一基址反复擦增长区间：最大只到 48KB，却要写 50KB，
                        末尾 2KB 扇区从未擦除导致字编程静默失败，且擦除次数为 O(n^2)。 */
                     flash_Erase_Sector(APP_ADDRESS,
                                        ((dwLen + FLASH_SECTOR_SIZE - 1u) / FLASH_SECTOR_SIZE) * FLASH_SECTOR_SIZE);
                     ota_copy_from_spi(dwLen);
                     IAP_ResetConfig();
                     flash_jump_to_app(u32AppAddr);
                 }
                 else
                 {
                     IAP_ResetConfig();
                     flash_jump_to_app(APP_ADDRESS);   /* 镜像无效：跳旧 App */
                 }
             }
         }
        else
        {

            IAP_ResetConfig();
            flash_jump_to_app(APP_ADDRESS);
        }
    }
    
  
}


/**
 *******************************************************************************
 ** \brief BootLoader复位配置
 **
 ** \param [in] None
 **
 ** \retval None
 **
 ******************************************************************************/
static void IAP_ResetConfig(void)
{
    Usart_Denit();
    Tim_Deinit();
}

/******************************************************************************
 * EOF (not truncated)
 *****************************************************************************/
