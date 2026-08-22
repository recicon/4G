/**
 * @file Comm4G.c
 * @brief 4G(A7670C)顶层:模块供电/上电时序 + USART1 纯透传桥接
 *
 * 模块由 OPEN 方案预配置为"上电自动联网 + 连服务器 + 透传",MCU 只负责:
 *   1) 给模块供电并走上电时序(LTEPWON 供电 + PWRKEY 开机低脉冲);
 *   2) USART1 与 485 同款收发裸 Modbus 字节——收由 USART1 ISR 直写
 *      g_s4GRtxMsg.rbuf(Comm4G_uart.c),Exec4GMsgProcess(App.c)按字节超时完帧;
 *      发由 SCI_GeneralSendParamOut 装帧后 Comm4G_SocketSend 启动 TXDE 中断发。
 * 无 AT 命令 / 无联网状态机 / 无 CIPSEND-CIPRXGET。
 */
#include "Comm4G.h"

#if EN_4GCOMM

#include "Comm4G_uart.h"
#include "n32wb43x.h"
#include "App.h"                 /* sUARTMsgType / 全局 */
#include <string.h>

extern uint64_t GetTick_ms(void);

/* g_s4GRtxMsg 的定义(声明在 Usart_Com.h),仅 EN_4GCOMM 时占 RAM */
sUARTMsgType g_s4GRtxMsg;

/* ===== 控制脚(PC13/14/15) ===== */
#define G4_PWREN_PORT    GPIOC
#define G4_PWREN_PIN     GPIO_PIN_14     /* LTEPWON: 高=使能4G电源 */
#define G4_PWRKEY_PORT   GPIOC
#define G4_PWRKEY_PIN    GPIO_PIN_13     /* →PWRKEY: 高=PWRKEY拉低(开机低脉冲) */
#define G4_RESET_PORT    GPIOC
#define G4_RESET_PIN     GPIO_PIN_15     /* →RESET_N: 高=复位 */

/* ===== 主状态(纯透传:只做供电/上电时序) ===== */
typedef enum {
    G4_OFF = 0,
    G4_PWR_ON,      /* 电源使能 + PWRKEY 开机脉冲 */
    G4_WAIT_READY,  /* 等模块启动 */
    G4_PASSTHRU     /* 就绪:USART1 透传收发 */
} eG4State;

static eG4State s_state   = G4_OFF;
static uint64_t s_tsEnter = 0;      /* 进入当前状态时刻 */
static uint8_t  s_step    = 0;      /* 上电时序子步骤 */

#define G4_SET_STATE(st)  do { s_state=(st); s_tsEnter=GetTick_ms(); s_step=0; } while(0)

/* ===== 控制脚 IO ===== */
static void g4_power(uint8_t on)   { if(on) GPIO_SetBits(G4_PWREN_PORT,G4_PWREN_PIN);  else GPIO_ResetBits(G4_PWREN_PORT,G4_PWREN_PIN); }
static void g4_pwrkey(uint8_t act) { if(act) GPIO_SetBits(G4_PWRKEY_PORT,G4_PWRKEY_PIN); else GPIO_ResetBits(G4_PWRKEY_PORT,G4_PWRKEY_PIN); }
static void g4_reset(uint8_t act)  { if(act) GPIO_SetBits(G4_RESET_PORT,G4_RESET_PIN);  else GPIO_ResetBits(G4_RESET_PORT,G4_RESET_PIN); }

static void g4_io_init(void)
{
    GPIO_InitType io;
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_GPIOC, ENABLE);
    /* PC13/14/15 是 RTC/OSC32/TAMPER(backup 域)复用脚:确保 backup 域可写并关掉 LSE,
       避免曾被其它固件/厂测使能过 LSE/RTC 时这三脚被占用,导致 4G 控制脚静默失效 */
    RCC_EnableAPB1PeriphClk(RCC_APB1_PERIPH_PWR, ENABLE);
    PWR_BackupAccessEnable(ENABLE);
    RCC_ConfigLse(RCC_LSE_DISABLE, 0);
    GPIO_InitStruct(&io);
    io.GPIO_Mode = GPIO_Mode_Out_PP;
    io.GPIO_Pull = GPIO_No_Pull;
    io.Pin = G4_PWREN_PIN;  GPIO_InitPeripheral(G4_PWREN_PORT,  &io);
    io.Pin = G4_PWRKEY_PIN; GPIO_InitPeripheral(G4_PWRKEY_PORT, &io);
    io.Pin = G4_RESET_PIN;  GPIO_InitPeripheral(G4_RESET_PORT,  &io);
    g4_power(0);
    g4_pwrkey(0);
    g4_reset(0);
}

void Comm4G_Init(void)
{
    Comm4G_UartInit();
    g4_io_init();

    memset(&g_s4GRtxMsg, 0, sizeof g_s4GRtxMsg);
    g_s4GRtxMsg.Need_ms = 20;     /* TCP 透传分段可能到达,字节超时放宽到 20ms 完帧 */

    G4_SET_STATE(G4_PWR_ON);
}

void Comm4G_Loop(void)
{
    uint64_t now = GetTick_ms();

    switch (s_state)
    {
    case G4_OFF:
        break;

    case G4_PWR_ON:
        /* 上电时序:使能电源→100ms后拉PWRKEY(低脉冲)→保持~1.3s→释放 */
        if (s_step == 0) { g4_power(1); g4_reset(0); s_step = 1; }
        else if (s_step == 1) { if (now - s_tsEnter > 100)  { g4_pwrkey(1); s_step = 2; } }
        else                  { if (now - s_tsEnter > 1400) { g4_pwrkey(0); G4_SET_STATE(G4_WAIT_READY); } }
        break;

    case G4_WAIT_READY:
        /* 等模块内部启动/联网就绪(OPEN 方案自完成),超时即进入透传 */
        if (now - s_tsEnter > 8000) G4_SET_STATE(G4_PASSTHRU);
        break;

    case G4_PASSTHRU:
        /* 纯透传:收发由 USART1 ISR / Exec4GMsgProcess / SocketSend 直接完成,本处空转 */
        break;

    default:
        G4_SET_STATE(G4_PWR_ON);
        break;
    }
}

/* 发送:帧+CRC 已由 SCI_GeneralSendParamOut 装入 g_s4GRtxMsg.wbuf/w_num,
   此处启动 TXDE 中断发(全双工,无 DE)。buf==g_s4GRtxMsg.wbuf,len==w_num。 */
void Comm4G_SocketSend(const uint8_t *buf, uint16_t len)
{
    (void)buf;
    if (s_state != G4_PASSTHRU) return;   /* 未上电就绪则丢弃应答 */
    if (len == 0) return;
    Comm4G_UartTxStart();
}

uint8_t Comm4G_IsOnline(void)
{
    return (uint8_t)(s_state == G4_PASSTHRU);   /* 模块已上电就绪即视为在线(抑制浅睡,保持供电) */
}

void Comm4G_SleepDisable(void)
{
    g4_power(0);                              /* 拉低 LTEPWON,4G 整机断电省电 */
    USART_Enable(USART1, DISABLE);
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_USART1, DISABLE);
    s_state = G4_OFF;
}

void Comm4G_SleepRestore(void)
{
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_USART1, ENABLE);
    Comm4G_UartInit();
    G4_SET_STATE(G4_PWR_ON);                  /* 唤醒后重新上电 */
}

#endif /* EN_4GCOMM */
