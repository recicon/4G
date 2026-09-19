/**
 * @file Comm4G.c
 * @brief 4G(UMA223-H)顶层:模块供电/上电时序 + USART1 纯透传桥接
 *
 * 模块由 OPEN 方案预配置为"上电自动联网 + 连服务器 + 透传",MCU 只负责:
 *   1) 给模块供电(PC2 高边)并走开机时序(PA0 PWRKEY 脉冲);
 *   2) USART1 与 485 同款收发裸 Modbus 字节——收由 USART1 ISR 直写
 *      g_s4GRtxMsg.rbuf(Comm4G_uart.c),Exec4GMsgProcess(App.c)按字节超时完帧;
 *      发由 SCI_GeneralSendParamOut 装帧后 Comm4G_SocketSend 启动 TXDE 中断发。
 * 无 AT 命令 / 无联网状态机 / 无 CIPSEND-CIPRXGET。
 */
#include "Comm4G.h"

#if EN_4GCOMM

#include "Comm4G_uart.h"
#include "n32wb43x.h"
#include "Port.h"                /* G4_PWR_PORT/PIN(PC2) */
#include "App.h"                 /* sUARTMsgType / 全局 */
#include <string.h>

extern uint64_t GetTick_ms(void);

/* g_s4GRtxMsg 的定义(声明在 Usart_Com.h),仅 EN_4GCOMM 时占 RAM */
sUARTMsgType g_s4GRtxMsg;

/* ===== 控制脚(供电脚 PC2 复用 Port.h 的 G4_PWR_*) ===== */
#define G4_PWRKEY_PORT   GPIOA
#define G4_PWRKEY_PIN    GPIO_PIN_0      /* →QA3→PWRKEY: 高=PWRKEY被拉低(开机低脉冲) */
#define G4_RESET_PORT    GPIOB
#define G4_RESET_PIN     GPIO_PIN_11     /* →QA15→RESET_N: 高=复位 */

/* 开机时序参数(取自同款 UMA223-H 的 TT 参考项目实测值) */
#define G4_PWRKEY_PRE_MS    2u           /* 供电后先保持 PWRKEY 释放态 */
#define G4_PWRKEY_HOLD_MS   550u         /* PWRKEY 有效保持时长 */
#define G4_BOOT_WAIT_MS     5000u        /* 兜底上限:模块一声不吭时最多等这么久 */
#define G4_QUIET_MS          600u        /* 连续这么久没有新字节 = 开机横幅已吐完 */

/* 唯一ID 查询时序:+++ 退出透传 → AT+DEVSET=? 取 ID → ATO 回到透传 */
#define G4_ESC_GUARD_MS     1200u        /* 发 +++ 之前必须的静默(AT 转义序列要求) */
#define G4_ESC_WAIT_MS      1500u        /* 发完 +++ 等模块切到命令模式 */
#define G4_DEVSET_WAIT_MS    800u        /* 等 AT+DEVSET=? 的回复 */
#define G4_EXIT_WAIT_MS      500u        /* 发完 AT+TS=1 等模块切回数据模式 */
#define G4_ID_RETRY_MS     30000u        /* 取值失败后的最短重试间隔(避免每次读都断链路) */

/* ===== 主状态(纯透传:只做供电/上电时序) ===== */
typedef enum {
    G4_OFF = 0,
    G4_PWR_ON,      /* 供电 + PWRKEY 开机脉冲 */
    G4_WAIT_READY,  /* 等模块启动 */
    G4_QUERY_ID,    /* +++ → AT+DEVSET=? → ATO:取唯一ID 并回到透传 */
    G4_PASSTHRU     /* 就绪:USART1 透传收发 */
} eG4State;

static eG4State s_state   = G4_OFF;
static uint64_t s_tsEnter = 0;      /* 进入当前状态时刻 */
static uint8_t  s_step    = 0;      /* 上电时序子步骤 */
static uint64_t s_tsSub   = 0;      /* 子步骤时间戳(G4_SET_STATE 只刷 s_tsEnter) */
static bool     s_bIdReq  = false;  /* Modbus 已请求取唯一ID */
static uint64_t s_tsIdTry = 0;      /* 上次尝试取唯一ID 的时刻(节流用) */
static uint32_t s_dwRxSeen = 0;     /* G4_WAIT_READY:上一拍看到的收字节数 */
static uint64_t s_tsRxLast = 0;     /* G4_WAIT_READY:最后一次有新字节的时刻 */

/* 发一小段 AT 文本:装进 wbuf 后开 TXDE 中断逐字节发出。
   此时 s_state != G4_PASSTHRU,Comm4G_SocketSend() 会提前 return,不会与业务应答抢 wbuf。 */
static void g4_at_send(const char *str)
{
    uint16_t n = 0;
    while (str[n] != '\0' && n < (uint16_t)sizeof(g_s4GRtxMsg.wbuf))
    {
        g_s4GRtxMsg.wbuf[n] = (uint8_t)str[n];
        n++;
    }
    g_s4GRtxMsg.w_num = n;
    Comm4G_UartTxStart();
}

/* 解析 AT+DEVSET=? 的回复:纯 ASCII、无前缀。
   按行扫描,跳过空行、命令回显、OK/ERROR,取第一行可打印 ASCII 作为唯一ID。
   解析为空时不覆盖 g_tUniqueId —— 一次查询失败不该抹掉已有值。 */
static void g4_parse_devset(void)
{
    const uint8_t *p   = g_s4GRtxMsg.rbuf;
    uint16_t       len = g_s4GRtxMsg.r_index;
    uint16_t       i   = 0;

    while (i < len)
    {
        uint16_t s0, e0, n, k;
        char     tmp[MAX_UNIQUE_ID];

        while (i < len && (p[i] == '\r' || p[i] == '\n')) i++;   /* 跳过行分隔 */
        s0 = i;
        while (i < len && p[i] != '\r' && p[i] != '\n') i++;
        e0 = i;
        if (e0 <= s0) continue;                                /* 空行 */

        n = 0;
        for (k = s0; (k < e0) && (n < (uint16_t)(MAX_UNIQUE_ID - 1)); k++)
        {
            if (p[k] >= 0x20u && p[k] <= 0x7Eu) tmp[n++] = (char)p[k];
        }
        tmp[n] = '\0';
        if (0u == n) continue;

        /* 跳过命令回显与状态行(AT+DEVSET=? / ATO 的回显都以 AT 开头) */
        if (0 == strncmp(tmp, "AT", 2))  continue;
        if (0 == strcmp(tmp, "OK"))      continue;
        if (0 == strcmp(tmp, "ERROR"))   continue;

        memset(&g_tUniqueId, 0, sizeof(g_tUniqueId));
        memcpy(g_tUniqueId.szUniqueId, tmp, n);
        return;                                                /* 取第一条有效行即可 */
    }
}

#define G4_SET_STATE(st)  do { s_state=(st); s_tsEnter=GetTick_ms(); s_step=0; } while(0)

/* ===== 控制脚 IO ===== */
static void g4_power(uint8_t on)   { if(on) GPIO_SetBits(G4_PWR_PORT,G4_PWR_PIN);       else GPIO_ResetBits(G4_PWR_PORT,G4_PWR_PIN); }
static void g4_pwrkey(uint8_t act) { if(act) GPIO_SetBits(G4_PWRKEY_PORT,G4_PWRKEY_PIN); else GPIO_ResetBits(G4_PWRKEY_PORT,G4_PWRKEY_PIN); }
static void g4_reset(uint8_t act)  { if(act) GPIO_SetBits(G4_RESET_PORT,G4_RESET_PIN);   else GPIO_ResetBits(G4_RESET_PORT,G4_RESET_PIN); }

static void g4_io_init(void)
{
    GPIO_InitType io;
    /* 新板三个控制脚分处 GPIOA(PA0)/GPIOB(PB11)/GPIOC(PC2)，均为普通 IO，
       无需 02/03 上 PC13/14/15 那套 backup 域解锁与关 LSE。 */
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_GPIOA | RCC_APB2_PERIPH_GPIOB
                          | RCC_APB2_PERIPH_GPIOC, ENABLE);
    GPIO_InitStruct(&io);
    io.GPIO_Mode = GPIO_Mode_Out_PP;
    io.GPIO_Pull = GPIO_No_Pull;
    io.Pin = G4_PWR_PIN;    GPIO_InitPeripheral(G4_PWR_PORT,    &io);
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

/* Modbus 读到唯一ID 寄存器时调用。只置请求标志,真正的 AT 序列在 Comm4G_Loop 里跑。
   三重条件才允许触发,避免每次读都把 4G 链路拉出数据模式:
     1) 尚未取到(取到后永不再查)  2) 链路已就绪  3) 距上次尝试超过 G4_ID_RETRY_MS */
void Comm4G_RequestUniqueId(void)
{
    if (g_tUniqueId.szUniqueId[0] != '\0') return;      /* 已取到 */
    if (s_state != G4_PASSTHRU)            return;      /* 链路未就绪 */
    if ((0u != s_tsIdTry) && (GetTick_ms() - s_tsIdTry < G4_ID_RETRY_MS)) return;
    s_bIdReq = true;
}

void Comm4G_Loop(void)
{
    uint64_t now = GetTick_ms();

    switch (s_state)
    {
    case G4_OFF:
        break;

    case G4_PWR_ON:
        /* 上电时序(TT 实测):供电 → 2ms 后拉 PWRKEY → 保持 550ms → 释放
           ⚠ 模块不会因来电自动开机，重新供电后必须补这一次 PWRKEY 脉冲 */
        if (s_step == 0) { g4_power(1); g4_reset(0); s_step = 1; }
        else if (s_step == 1) { if (now - s_tsEnter > G4_PWRKEY_PRE_MS)  { g4_pwrkey(1); s_step = 2; } }
        else                  { if (now - s_tsEnter > (G4_PWRKEY_PRE_MS + G4_PWRKEY_HOLD_MS))
                                { g4_pwrkey(0); s_dwRxSeen = g_dw4GRxCnt; s_tsRxLast = now;
                                  G4_SET_STATE(G4_WAIT_READY); } }
        break;

    case G4_WAIT_READY:
        /* 等模块把开机横幅吐完,而不是死等一个固定秒数。
           判据:已经收到过字节 且 连续 G4_QUIET_MS 没有新字节 —— 横幅结束本身
           就是模块启动完成的直接证据,比拍一个数字可靠,通常 2~3s 即可就绪。
           模块一声不吭时由 G4_BOOT_WAIT_MS 兜底,不会卡死。
           ⚠ 进透传前必须清 rbuf:横幅残留会与第一帧真实 Modbus 数据拼接,导致首帧解析失败。 */
        {
            uint32_t l_dwCnt = g_dw4GRxCnt;
            if (l_dwCnt != s_dwRxSeen) { s_dwRxSeen = l_dwCnt; s_tsRxLast = now; }

            if (((0u != s_dwRxSeen) && (now - s_tsRxLast > G4_QUIET_MS))
                || (now - s_tsEnter > G4_BOOT_WAIT_MS))
            {
                g_s4GRtxMsg.r_index = 0;
                G4_SET_STATE(G4_PASSTHRU);
            }
        }
        break;

    case G4_QUERY_ID:
        /* 取唯一ID:+++ 退出数据模式 → AT+DEVSET=? 读 ID → ATO 回到数据模式。
           ⚠ ATO 是功能必需:少了它模块会停在 AT 命令模式,4G 透传彻底失效。
           ⚠ 非阻塞:整段约 4s,而喂狗节拍 1.86s,阻塞会触发硬件看门狗复位。 */
        if (s_step == 0)
        {
            if (now - s_tsEnter > G4_ESC_GUARD_MS)
            { g4_at_send("+++"); s_tsSub = now; s_step = 1; }
        }
        else if (s_step == 1)
        {
            if (now - s_tsSub > G4_ESC_WAIT_MS)
            {
                g_s4GRtxMsg.r_index = 0;              /* 丢掉 +++ 的回应,只留 DEVSET 回复 */
                g4_at_send("at+devset=?\r\n");
                s_tsSub = now; s_step = 2;
            }
        }
        else if (s_step == 2)
        {
            if (now - s_tsSub > G4_DEVSET_WAIT_MS)
            {
                g4_parse_devset();
                g4_at_send("AT+TS=1\r\n");
                s_tsSub = now; s_step = 3;
            }
        }
        else
        {
            if (now - s_tsSub > G4_EXIT_WAIT_MS)
            {
                /* AT 残留若不清,会与第一帧真实 Modbus 数据拼接,导致首帧解析失败 */
                g_s4GRtxMsg.r_index = 0;
                G4_SET_STATE(G4_PASSTHRU);
            }
        }
        break;

    case G4_PASSTHRU:
        /* 纯透传:收发由 USART1 ISR / Exec4GMsgProcess / SocketSend 直接完成。
           唯一ID 采"惰性取值":Modbus 读到该寄存器时置 s_bIdReq,这里才去跑 AT 序列,
           以免占用开机时间。查询期间 4G 链路会离开数据模式约 4s。 */
        if (s_bIdReq)
        {
            s_bIdReq  = false;
            s_tsIdTry = now;
            G4_SET_STATE(G4_QUERY_ID);
        }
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

/* 是否处于透传态。只有此时收到的字节才是 Modbus 数据 ——
   G4_WAIT_READY(模块开机横幅)与 G4_QUERY_ID(+++ / AT+DEVSET=? / AT+TS=1 的回应)
   收到的都是 AT 文本，必须留给本文件的状态机解析，不能让 Exec4GMsgProcess 当成帧清掉。 */
uint8_t Comm4G_IsPassthru(void)
{
    return (uint8_t)(s_state == G4_PASSTHRU);
}

uint8_t Comm4G_IsOnline(void)
{
    return Comm4G_IsPassthru();   /* 语义等价:模块已上电就绪即视为在线(抑制浅睡,保持供电) */
}

void Comm4G_SleepDisable(void)
{
    g4_power(0);                              /* 断 PC2 高边,4G 整机断电省电 */
    USART_Enable(USART1, DISABLE);
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_USART1, DISABLE);
    s_state = G4_OFF;
}

void Comm4G_SleepRestore(void)
{
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_USART1, ENABLE);
    Comm4G_UartInit();
    G4_SET_STATE(G4_PWR_ON);                  /* 唤醒后重新供电 + 补 PWRKEY 脉冲 */
}

#endif /* EN_4GCOMM */
