/**
 * @file Comm4G_uart.c
 * @brief 4G(A7670C)物理层:USART1 与 485 同款中断收发(全双工,无 DE 方向控制)
 *
 * 收:RXDNE 中断逐字节直写 g_s4GRtxMsg.rbuf[r_index++] + 刷 Timeout_ms,
 *     由 Exec4GMsgProcess(App.c)按字节超时完帧(照抄 USART485_IRQHandler,去 DE)。
 * 发:SCI_GeneralSendParamOut 装帧进 g_s4GRtxMsg.wbuf 后 Comm4G_UartTxStart 开 TXDE
 *     中断逐字节发,TXC 收尾。4G 为全双工,发送期间 RXDNE 保持使能(收发可并行)。
 */
#include "Comm4G_uart.h"

#if EN_4GCOMM

#include "n32wb43x.h"
#include "Usart_Com.h"      /* g_s4GRtxMsg / sUARTMsgType / UART_RD_MAX_SIZE */

/* ===== USART1 资源(按原理图:PB6=TX, PB7=RX) ===== */
#define G4U_USART            USART1
#define G4U_USART_CLK        RCC_APB2_PERIPH_USART1
#define G4U_GPIO_PORT        GPIOB
#define G4U_GPIO_CLK         RCC_APB2_PERIPH_GPIOB
#define G4U_TX_PIN           GPIO_PIN_6
#define G4U_RX_PIN           GPIO_PIN_7
#define G4U_IRQn             USART1_IRQn
/* !!! 待数据手册核对:PB6/PB7 上 USART1 的复用编号(候选 GPIO_AF0/AF1/AF4_USART1) */
#define G4U_GPIO_AF          GPIO_AF0_USART1

void Comm4G_UartInit(void)
{
    GPIO_InitType  GPIO_InitStructure;
    USART_InitType USART_InitStructure;
    NVIC_InitType  NVIC_InitStructure;

    /* 时钟 */
    RCC_EnableAPB2PeriphClk(G4U_GPIO_CLK, ENABLE);
    RCC_EnableAPB2PeriphClk(G4U_USART_CLK, ENABLE);

    /* GPIO:TX = AF 推挽,RX = AF 上拉 */
    GPIO_InitStruct(&GPIO_InitStructure);
    GPIO_InitStructure.Pin            = G4U_TX_PIN;
    GPIO_InitStructure.GPIO_Mode      = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Alternate = G4U_GPIO_AF;
    GPIO_InitPeripheral(G4U_GPIO_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.Pin            = G4U_RX_PIN;
    GPIO_InitStructure.GPIO_Mode      = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pull      = GPIO_Pull_Up;
    GPIO_InitStructure.GPIO_Alternate = G4U_GPIO_AF;
    GPIO_InitPeripheral(G4U_GPIO_PORT, &GPIO_InitStructure);

    /* NVIC */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_0);
    NVIC_InitStructure.NVIC_IRQChannel                   = G4U_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 3;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* USART1:G4_UART_BAUD 8N1 */
    USART_InitStructure.BaudRate            = G4_UART_BAUD;
    USART_InitStructure.WordLength          = USART_WL_8B;
    USART_InitStructure.StopBits            = USART_STPB_1;
    USART_InitStructure.Parity              = USART_PE_NO;
    USART_InitStructure.HardwareFlowControl = USART_HFCTRL_NONE;
    USART_InitStructure.Mode                = USART_MODE_RX | USART_MODE_TX;
    USART_Init(G4U_USART, &USART_InitStructure);

    USART_ConfigInt(G4U_USART, USART_INT_RXDNE, ENABLE);
    USART_Enable(G4U_USART, ENABLE);
}

/* 启动发送:g_s4GRtxMsg.wbuf/w_num 已装好,开 TXDE 中断逐字节发(不阻塞超级循环) */
void Comm4G_UartTxStart(void)
{
    g_s4GRtxMsg.w_index = 0;
    USART_ConfigInt(G4U_USART, USART_INT_TXDE, ENABLE);
}

/* USART1 中断:RXDNE 直写 rbuf + 刷 Timeout;TXDE 逐字节发 wbuf;TXC 收尾。全双工,无 DE。 */
/* USART1 累计收字节数。仅供 Comm4G 状态机判断模块开机横幅是否已结束 —— 
   横幅期间该值快速增长，模块说完话就停住，据此提前进入透传而不必死等固定秒数。 */
volatile uint32_t g_dw4GRxCnt = 0;

void USART1_IRQHandler(void)
{
    if (USART_GetIntStatus(G4U_USART, USART_INT_RXDNE) != RESET)
    {
        uint8_t d = (uint8_t)USART_ReceiveData(G4U_USART);   /* 读 DAT 清 RXDNE */
        g_dw4GRxCnt++;
        if (g_s4GRtxMsg.r_index < UART_RD_MAX_SIZE)
        {
            g_s4GRtxMsg.rbuf[g_s4GRtxMsg.r_index++] = d;
            g_s4GRtxMsg.Timeout_ms = g_s4GRtxMsg.Need_ms;
        }
    }

    if (USART_GetIntStatus(G4U_USART, USART_INT_TXDE) != RESET)
    {
        if (g_s4GRtxMsg.w_index < g_s4GRtxMsg.w_num)
        {
            USART_SendData(G4U_USART, g_s4GRtxMsg.wbuf[g_s4GRtxMsg.w_index++]);
        }
        else
        {
            USART_ConfigInt(G4U_USART, USART_INT_TXC, ENABLE);
            USART_ConfigInt(G4U_USART, USART_INT_TXDE, DISABLE);
            g_s4GRtxMsg.w_index = 0;
            g_s4GRtxMsg.w_num   = 0;
        }
    }

    if (USART_GetIntStatus(G4U_USART, USART_INT_TXC) == SET)
    {
        USART_ClrIntPendingBit(G4U_USART, USART_INT_TXC);
        USART_ConfigInt(G4U_USART, USART_INT_TXC, DISABLE);
    }
}

#endif /* EN_4GCOMM */
