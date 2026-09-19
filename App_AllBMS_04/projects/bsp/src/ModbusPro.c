/**********************************************************************************************
 *                             Include File
**********************************************************************************************/
#include "ModbusPro.h"
#include "Comm4G.h"     /* 4G(USART1) 发送分流: Comm4G_SocketSend */
#include "CrcCfg.h"  
#include "MemoryModule.h" 
#include <string.h>
#include"UserDef.h"
#include"App.h"
#include"port.h"
#include "n32wb43x_it.h"
#include "app_proto_cmn.h"
#include "app_proto_cmd.h"
#include "app_uart.h"
/**********************************************************************************************
*							   Macro Define
**********************************************************************************************/

#define ADDR_MODBUS_START        1
#define ADDR_MODBUS_END          12
#define ADDR_MODBUS_BAMS         0x1

#define T_R                      0             
#define T_W                      1             

#define ADDR_REGISTER_OFFSET           0x1000u
#define ADDR_WRITE_REGISTER_OFFSET     0x2000u

#define CMD_READ_COIL_STATUS     0x01
#define CMD_READ_INPUT_STATUS    0x02
#define CMD_READ_HOLDING_REGS    0x03
#define CMD_READ_INPUT_REGS      0x04
#define CMD_WRITE_SINGLE_COIL    0x05
#define CMD_WRITE_SINGLE_REG     0x06
#define CMD_WRITE_COILS          0x0F
#define CMD_WRITE_REGS           0x10

#define E_MODBUS_FUNC_CODE       0x01
#define E_MODBUS_ILLEGAL_ADDR    0x02
#define E_MODBUS_ILLEGAL_DATA    0x03
#define E_MODBUS_EXEC_CMD        0x04
#define E_MODBUS_SLAVE_ADDR      0x05

#define N_READ_DATA_LEN         (127 * 2)


/*extern uint8_t c_szBamsPermissionRW[31];

const uint8_t c_szBamsPermissionRW[31] = {
     T_W, T_R, T_R, T_R, T_R, T_R, T_R, T_R, T_R, T_R,
     T_R, T_R, T_R, T_R, T_R, T_R, T_R, T_R, T_R, T_R,     
     T_R, T_R, T_R, T_R, T_R, T_R, T_R, T_R, T_R, T_R,
     T_R,
};
*/
#define  BMS_ADDRESS			 1
#define E_MODBUS_MAX_READ      (60)
#define E_MODBUS_MAX_WRITE     (60)
/**********************************************************************************************
*							   		Type Define
**********************************************************************************************/

///**********************************************************************************************
//*							   Variable Declaration
//**********************************************************************************************/

///**********************************************************************************************
//*                              Function Declaration
//**********************************************************************************************/
static en_result_t  SCI_GeneralSendParamOut(USART_Module* USART, uint8_t *ptrData, uint16_t wDataLen)
{

    uint8_t l_bySendBuf[2];
    uint16_t l_wCrc;

    if (wDataLen > N_READ_DATA_LEN - 2)
        return Error;
    l_wCrc = App_Crc16Calculate(ptrData, wDataLen);
    l_bySendBuf[0] = (uint8_t)(l_wCrc);
    l_bySendBuf[1] = (uint8_t)(l_wCrc >> 8);
    switch ((uint32_t)USART)
    {
    case (uint32_t)USART485:
        memcpy(g_sMainRtxMsg.wbuf, ptrData, wDataLen);
        memcpy(&g_sMainRtxMsg.wbuf[wDataLen], l_bySendBuf, 2);
        g_sMainRtxMsg.w_num = wDataLen + 2;
        // 启动发送中断
        GPIO_SetBits(UARTTxRxm_PORT, UARTTxRxm_PIN);
        Delay_us(3);
        USART_ConfigInt(USART485, USART_INT_TXDE, ENABLE);
        break;
    case (uint32_t)UART:
        memcpy(g_sUartRtxMsg.wbuf, ptrData, wDataLen);
        memcpy(&g_sUartRtxMsg.wbuf[wDataLen], l_bySendBuf, 2);
        g_sUartRtxMsg.w_num = wDataLen + 2;
        /* 485#2 半双工：先拉 DE 切发送，待收发器建立后再开 TXDE 中断 */
        GPIO_SetBits(RS485_2_DE_PORT, RS485_2_DE_PIN);
        Delay_us(3);
        USART_ConfigInt(UART, USART_INT_TXDE, ENABLE);
        break;
#if EN_4GCOMM
    case (uint32_t)USART1:
        memcpy(g_s4GRtxMsg.wbuf, ptrData, wDataLen);
        memcpy(&g_s4GRtxMsg.wbuf[wDataLen], l_bySendBuf, 2);
        g_s4GRtxMsg.w_num = wDataLen + 2;
        Comm4G_SocketSend(g_s4GRtxMsg.wbuf, g_s4GRtxMsg.w_num);  /* 启动 USART1 TXDE 中断发 */
        break;
#endif
     case (uint32_t)USARTy:
        if(app_cmn_slv_env.tx_stat == TX_STAT_IDLE)
        {
            memcpy(g_sBleRtxMsg.wbuf,ptrData,wDataLen);
            memcpy(&g_sBleRtxMsg.wbuf[wDataLen],l_bySendBuf,2);
            g_sBleRtxMsg.w_num =  wDataLen+2;   
            at_blesend(g_sBleRtxMsg.wbuf, g_sBleRtxMsg.w_num);
        }
        break;
    default:
        break;
    }
    return Ok;
}

static en_result_t SUNSPEC_ErrFuncSend(USART_Module* USART, uint8_t bySlaveAddr, uint8_t byFuncCode, uint8_t byErrCode)
{
   uint8_t l_bySendBuf[4];
    uint16_t  wLen;

    wLen = 0;
    l_bySendBuf[wLen++] = bySlaveAddr;
    l_bySendBuf[wLen++] = byFuncCode;
    l_bySendBuf[wLen++] = byErrCode;

    return SCI_GeneralSendParamOut(USART, l_bySendBuf,wLen) ;        
}

static en_result_t SUNSPEC_ReadHoldingRegister(USART_Module* USART, uint8_t bySlaveAddr, uint16_t wAddr, uint16_t wReadLen)
{
 
    uint16_t wSendLen,wSendAddr;    
    uint16_t i;
    uint8_t l_bySendBuf[N_READ_DATA_LEN + 3];
    bool l_bIdTouched = false;   /* 本帧是否读到了唯一ID(用于惰性触发 AT 查询) */
    
   if(wAddr < ADDR_WRITE_REGISTER_OFFSET)
    {
        if (wAddr < ADDR_REGISTER_OFFSET)
        {
            return  ErrorAddressAlignment;
        }
        wAddr -= ADDR_REGISTER_OFFSET; 

        if ((wAddr + wReadLen) > REG_HOLDING_END)
        {
            return  ErrorAddressAlignment;
        }
        if (wReadLen > E_MODBUS_MAX_READ)
        {
            return ErrorInvalidParameter;
        }
         wSendLen = 0;
        l_bySendBuf[wSendLen++] = bySlaveAddr;   
        l_bySendBuf[wSendLen++] = CMD_READ_HOLDING_REGS;    
        l_bySendBuf[wSendLen++] = wReadLen << 1;  
       
        wAddr -= REG_HOLDING_START;
        for(i=0;i< (wReadLen<<1);i++)
        {
            wSendAddr = wAddr * 2 + i;
            if(wSendAddr < sizeof(tBatPackInfo))
                l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tBatPackInfo + wSendAddr);
            else
            {
                wSendAddr -= sizeof(tBatPackInfo);
                if(wSendAddr < sizeof(tBatPackCtrl))
                    l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tBatPackCtrl + wSendAddr);
                else
                {
                   wSendAddr -= sizeof(tBatPackCtrl); 
                   if(wSendAddr < sizeof(tFaultBitInfo))
                        l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tFaultBitInfo + wSendAddr);
                   else
                   {
                        wSendAddr -= sizeof(tFaultBitInfo); 
                        if(wSendAddr < sizeof(tDiagnosticMsg))
                        l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tDiagnosticMsg + wSendAddr);
                   }
                }
            }
            
        }
    }
    else
    {
        wAddr -= ADDR_WRITE_REGISTER_OFFSET; 

        if ((wAddr + wReadLen) > WRITE_HOLDING_END)
        {
            return  ErrorAddressAlignment;
        }
        if (wReadLen > E_MODBUS_MAX_READ)
        {
            return ErrorInvalidParameter;
        }
          wSendLen = 0;
        l_bySendBuf[wSendLen++] = bySlaveAddr;   
        l_bySendBuf[wSendLen++] = CMD_READ_HOLDING_REGS;    
        l_bySendBuf[wSendLen++] = wReadLen << 1;  
       
        wAddr -= WRITE_HOLDING_START;
        l_bIdTouched = false;
        for(i=0;i< (wReadLen<<1);i++)
        {
            wSendAddr = wAddr * 2 + i;          
            if(wSendAddr < sizeof(tHcuPowerCmd))
                l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tHcuPowerCmd + wSendAddr);
             else
            {
                 wSendAddr -= sizeof(tHcuPowerCmd); 
                if(wSendAddr < sizeof(tDignoseParamIn))
                    l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tProDignoseCtrl + wSendAddr);                                    
                else
                {    
                    wSendAddr -= sizeof(tDignoseParamIn);
                    if(wSendAddr < sizeof(tFaultDataParam))
                        l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tFaultDataParam + wSendAddr);  
                    else
                    {
                        wSendAddr -= sizeof(tFaultDataParam);
                        if(wSendAddr < sizeof(tEERunParam))
                            l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tBatPackCtrl.tEERun + wSendAddr);
                        else
                        {
                           wSendAddr -= sizeof(tEERunParam); 
                           if(wSendAddr < sizeof(tEESpecParam))
                                l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tBatPackCtrl.tEESpec + wSendAddr);
                           else
                           {
                                wSendAddr -= sizeof(tEESpecParam); 
                                 if(wSendAddr < sizeof(tBleName))
                                     l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tBleName + wSendAddr);
                                 else
                                 {
                                     /* 唯一ID(只读)：由 4G 模块 AT+DEVSET=? 查询获得 */
                                     wSendAddr -= sizeof(tBleName);
                                     if(wSendAddr < sizeof(tUniqueId))
                                     {
                                         l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tUniqueId + wSendAddr);
                                         l_bIdTouched = true;
                                     }
                                 }
                           }
                        //    else
                        //    {
                        //         wSendAddr -= sizeof(tEESpecParam); 
                        //         if(wSendAddr < sizeof(tPT100RTable))
                        //             l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tPT100RTable + wSendAddr);
                        //         else
                        //        {
                        //             wSendAddr -= sizeof(tPT100RTable); 
                        //             if(wSendAddr < sizeof(tOcvSocTable))
                        //                 l_bySendBuf[wSendLen++] = *((uint8_t *)&g_tOcvSocTable + wSendAddr);                               
                        //        }
                        //    }
                        }
                    } 
                }   
            }                
        } 
    }
#if EN_4GCOMM
    /* 唯一ID 惰性取值:本帧读到了唯一ID 就触发一次后台 AT 查询(不占开机时间)。
       本帧仍用当前值应答 —— AT 序列约 4s，不可能在同步的 Modbus 应答里现查现回，
       故首次读返回全 0，约 5s 后再读即可取到。函数内部有"已取到/未就绪/节流"三重判断。 */
    if (l_bIdTouched) Comm4G_RequestUniqueId();
#else
    (void)l_bIdTouched;   /* 未使能 4G 时无处可查，避免 "set but never used" 警告 */
#endif
    return SCI_GeneralSendParamOut(USART, l_bySendBuf,wSendLen);     
}
/* 规格参数值域校验。bComplete = 本次写正好写到结构末尾(也就是要落盘的那一次)。
   上位机可能分几次写不同字段，中间态出现 max<min 是正常的，所以关联关系只在落盘那次查；
   而会立刻造成越界/除零/走错分支的那几项，任何一次写都要查。 */
static bool SpecParamValid(const tEESpecParam *p, bool bComplete)
{
    if ((p->byPackCell < N_PACK_CELL_MIN) || (p->byPackCell > N_PACK_CELL))
        return false;                   /* 串数决定 AFE 屏蔽位和各处数组下标 */
    if (p->byPackTemp > N_PACK_TEMP_MAX)
        return false;                   /* 温度点数用作数组上界 */
    if (0u == p->wBatCapacity)
        return false;                   /* SOC/SOH/循环次数都拿它做除数 */
    if ((p->byBatType != BAT_TYPE_FELI) && (p->byBatType != BAT_TYPE_NCM))
        return false;                   /* 越界会让 FaultLevelOneKey 落到错误分支 */
    if ((0u == p->byBmsId) || (p->byBmsId > 247u))
        return false;                   /* 0 是广播、248~255 保留，写进去设备就再也叫不应 */

    if (bComplete)
    {
        if (p->wCellVolMax <= p->wCellVolMin)
            return false;               /* 反序会让过压/欠压保护恒触发或恒不触发 */
        if (p->byCellTempMax <= p->byCellTempMin)
            return false;
    }
    return true;
}

static en_result_t SUNSPEC_WriteHoldingRegisterSingle(USART_Module* USART, uint8_t bySlaveAddr, uint16_t wAddr, uint16_t wData)
{
    uint8_t l_bySendBuf[6],l_byResult = Error;
    uint8_t l_bySect = PARAM_SECT_NONE;   /* 本次写的是哪个结构体，写完据此让新参数生效 */
    uint16_t wSendLen,wWriteAddr;

    if (wAddr < ADDR_WRITE_REGISTER_OFFSET)
    { 
        return  ErrorAddressAlignment;
    }
    wAddr -= ADDR_WRITE_REGISTER_OFFSET; 
    
    if ((wAddr + 0) > WRITE_HOLDING_END)   /* 原误用读区上界 REG_HOLDING_END，可越界写 */
    {
        return ErrorAddressAlignment;
    }

    wSendLen = 0;
    l_bySendBuf[wSendLen++] = bySlaveAddr;   
    l_bySendBuf[wSendLen++] = CMD_WRITE_SINGLE_REG;    
    /* 原用读区基址 ADDR_REGISTER_OFFSET，回显地址恒偏 -0x1000；FC10 早已是写区基址 */
    l_bySendBuf[wSendLen++] = (uint8_t)((wAddr  + ADDR_WRITE_REGISTER_OFFSET) >> 8);
    l_bySendBuf[wSendLen++] = (uint8_t)(wAddr  + ADDR_WRITE_REGISTER_OFFSET);


    wWriteAddr = wAddr*2;
    if(wWriteAddr<sizeof(tHcuPowerCmd)) 
    {
       memcpy(((uint8_t *)&g_tHcuPowerCmd) + wWriteAddr, &wData, 2);
       wData = *((uint16_t *)&g_tHcuPowerCmd + (wWriteAddr>>1));
       if(wWriteAddr + 2 == sizeof(g_tHcuPowerCmd))
           ;
    }
    else
    {
        wWriteAddr -= sizeof(tHcuPowerCmd);
        if(wWriteAddr < sizeof(tDignoseParamIn)) 
        {
            memcpy(((uint8_t *)&g_tProDignoseCtrl) + wWriteAddr, &wData, 2);
            wData = *((uint16_t *)&g_tProDignoseCtrl + (wWriteAddr>>1));
            if(wWriteAddr + 2 == sizeof(tDignoseParamIn))
                ExecDiagnoseCmd();
        }                            
        else
        {
            wWriteAddr -= sizeof(tDignoseParamIn);
            if(wWriteAddr<sizeof(tFaultDataParam))
            {
                memcpy(((uint8_t *)&g_tFaultDataParam) + wWriteAddr, &wData, 2);
                l_bySect = PARAM_SECT_FAULT;
                
                wData = *((uint16_t *)&g_tFaultDataParam + (wWriteAddr>>1));
                if(wWriteAddr + 2 == sizeof(tFaultDataParam))
                    l_byResult = byEEMemoryWrite(EE_FAULT_LEVEL_PARAM_START_ADDR, (uint8_t *)&g_tFaultDataParam, sizeof(tFaultDataParam) / sizeof(uint8_t));
            }
            else
            {
                wWriteAddr -= sizeof(tFaultDataParam);
                if(wWriteAddr<sizeof(tEERunParam)) 
                {
                   memcpy(((uint8_t *)&g_tBatPackCtrl.tEERun) + wWriteAddr, &wData, 2);
                   l_bySect = PARAM_SECT_RUN;
                   wData = *((uint16_t *)&g_tBatPackCtrl.tEERun + (wWriteAddr>>1));
                   if(wWriteAddr + 2 == sizeof(tEERunParam))
                        l_byResult = byEEMemoryWrite(EE_RUN_ADDR, (uint8_t *)&g_tBatPackCtrl.tEERun, sizeof(tEERunParam) / sizeof(uint8_t));
                }
                else
                {
                     wWriteAddr -= sizeof(tEERunParam);
                    if(wWriteAddr < sizeof(tEESpecParam)) 
                    {
                         uint8_t byBatType=g_tBatPackCtrl.tEESpec.byBatType;  
                         {
                            tEESpecParam l_tSpecTry = g_tBatPackCtrl.tEESpec;
                            bool l_bComplete = (wWriteAddr + 2 == sizeof(tEESpecParam)) ? true : false;
                            memcpy(((uint8_t *)&l_tSpecTry) + wWriteAddr, &wData, 2);
                            l_bySect = PARAM_SECT_SPEC;
                            if (!SpecParamValid(&l_tSpecTry, l_bComplete))
                                return ErrorInvalidParameter;
                            g_tBatPackCtrl.tEESpec = l_tSpecTry;
                         }
                         wData = *((uint16_t *)&g_tBatPackCtrl.tEESpec + (wWriteAddr>>1)) = wData;                                             
                        if(byBatType!=g_tBatPackCtrl.tEESpec.byBatType)//电池类型变化
                        {
                           FaultLevelOneKey(g_tBatPackCtrl.tEESpec.byBatType); 
                        }
                        if(wWriteAddr + 2 == sizeof(tEESpecParam))
                           l_byResult = byEEMemoryWrite(EE_SPECIAL_ADDR, (uint8_t *)&g_tBatPackCtrl.tEESpec, sizeof(tEESpecParam) / sizeof(uint8_t));
                    }
                     else
                    {
                         wWriteAddr -= sizeof(tEESpecParam);
                        /* 蓝牙名与唯一ID 均为只读：明确拒绝，而不是静默丢弃。
                           (原实现还把蓝牙名写到了 EE_BLENAME_END_ADDR —— 错误地址，随本次删除一并消失) */
                        if(wWriteAddr < sizeof(tBleName) + sizeof(tUniqueId))
                            return ErrorInvalidParameter;
                      
                    }
                  
                }
            }
        }
    }
    l_bySendBuf[wSendLen++] = (uint8_t)(wData >> 8);
    l_bySendBuf[wSendLen++] = (uint8_t)(wData);

    
   if(Ok== SCI_GeneralSendParamOut(USART, l_bySendBuf,wSendLen)&&Ok ==l_byResult)
    {
         Delay_ms(20); 
         Param_ApplyAfterWrite(l_bySect);   /* 写参数后不整机复位：按写入的结构体让新参数生效，见 App.c */
    }
   return Ok;
}

static en_result_t  SUNSPEC_WriteHoldingRegisterMulti(USART_Module* USART, uint8_t bySlaveAddr, uint16_t wAddr, uint16_t wWriteLen, uint8_t *ptrData)
{
    uint8_t l_bySendBuf[N_READ_DATA_LEN],l_byResult = Error;
    uint8_t l_bySect = PARAM_SECT_NONE;   /* 本次写的是哪个结构体，写完据此让新参数生效 */
    uint16_t wSendLen,wWriteAddr;
    

    if (wAddr < ADDR_WRITE_REGISTER_OFFSET)
    {
        return  ErrorAddressAlignment;
    }
    wAddr -= ADDR_WRITE_REGISTER_OFFSET; 
    if ((wAddr + wWriteLen) > WRITE_HOLDING_END)   /* A1:写映射用 WRITE_HOLDING_END;原误用 REG_HOLDING_END(读映射,远大)会放行越界写 */
    {
        return ErrorAddressAlignment;
    }
    if (wWriteLen > E_MODBUS_MAX_WRITE)
    {
        return ErrorInvalidParameter;
    }     
    
    wWriteAddr = wAddr*2;  
    if(wWriteAddr<sizeof(tHcuPowerCmd)) 
    {
       if (wWriteAddr + (wWriteLen << 1) > sizeof(tHcuPowerCmd)) return ErrorInvalidParameter;   /* A2:越界写拒绝 */
       memcpy(((uint8_t *)&g_tHcuPowerCmd) + wWriteAddr, ptrData, wWriteLen << 1);       
       g_tHcuPowerCmd.uStatusCtrl.tBits.bUpdate = 1;
    }
    else
    {
        wWriteAddr -= sizeof(tHcuPowerCmd);
        if(wWriteAddr < sizeof(tDignoseParamIn)) 
        {
            if (wWriteAddr + (wWriteLen << 1) > sizeof(tDignoseParamIn)) return ErrorInvalidParameter;   /* A2 */
            memcpy(((uint8_t *)&g_tProDignoseCtrl) + wWriteAddr, ptrData, wWriteLen << 1);
            if(wWriteAddr + (wWriteLen << 1) == sizeof(tDignoseParamIn))
                ExecDiagnoseCmd();
        } 
        else
        {
            wWriteAddr -= sizeof(tDignoseParamIn);
            if(wWriteAddr<sizeof(tFaultDataParam))
            {
                if (wWriteAddr + (wWriteLen << 1) > sizeof(tFaultDataParam)) return ErrorInvalidParameter;   /* A2 */
                memcpy(((uint8_t *)&g_tFaultDataParam) + wWriteAddr,ptrData, wWriteLen << 1);      
                l_bySect = PARAM_SECT_FAULT;
                if(wWriteAddr + (wWriteLen << 1) == sizeof(tFaultDataParam))
                    l_byResult = byEEMemoryWrite(EE_FAULT_LEVEL_PARAM_START_ADDR, (uint8_t *)&g_tFaultDataParam, sizeof(tFaultDataParam) / sizeof(uint8_t));
            }
            else
            {
                wWriteAddr -= sizeof(tFaultDataParam);
                if(wWriteAddr<sizeof(tEERunParam)) 
                {
                   if (wWriteAddr + (wWriteLen << 1) > sizeof(tEERunParam)) return ErrorInvalidParameter;   /* A2 */
                   memcpy(((uint8_t *)&g_tBatPackCtrl.tEERun) + wWriteAddr,ptrData, wWriteLen << 1);
                   l_bySect = PARAM_SECT_RUN;
                   if(wWriteAddr + (wWriteLen << 1) == sizeof(tEERunParam))
                        l_byResult = byEEMemoryWrite(EE_RUN_ADDR, (uint8_t *)&g_tBatPackCtrl.tEERun, sizeof(tEERunParam) / sizeof(uint8_t));   /* 原未赋值：写后处理从不执行 */
                }
                else
                {
                     wWriteAddr -= sizeof(tEERunParam);
                    if(wWriteAddr < sizeof(tEESpecParam)) 
                    {
                        uint8_t byBatType=g_tBatPackCtrl.tEESpec.byBatType;                        
                        if (wWriteAddr + (wWriteLen << 1) > sizeof(tEESpecParam)) return ErrorInvalidParameter;   /* A2 */
                        {
                            tEESpecParam l_tSpecTry = g_tBatPackCtrl.tEESpec;
                            bool l_bComplete = (wWriteAddr + (wWriteLen << 1) == sizeof(tEESpecParam)) ? true : false;
                            /* 先在副本上改，校验通过才提交：非法值一旦进了活参数，
                               别的结构存盘时也会顺手把它固化下来，必须挡在写入之前。 */
                            memcpy(((uint8_t *)&l_tSpecTry) + wWriteAddr, ptrData, wWriteLen << 1);
                            l_bySect = PARAM_SECT_SPEC;
                            if (!SpecParamValid(&l_tSpecTry, l_bComplete))
                                return ErrorInvalidParameter;
                            g_tBatPackCtrl.tEESpec = l_tSpecTry;
                        }
                        if(byBatType!=g_tBatPackCtrl.tEESpec.byBatType)//电池类型变化
                        {
                           FaultLevelOneKey(g_tBatPackCtrl.tEESpec.byBatType); 
                        }
                        if(wWriteAddr + (wWriteLen << 1) == sizeof(tEESpecParam))
                            l_byResult = byEEMemoryWrite(EE_SPECIAL_ADDR, (uint8_t *)&g_tBatPackCtrl.tEESpec, sizeof(tEESpecParam) / sizeof(uint8_t));
                    }
                    else
                    {
                          wWriteAddr -= sizeof(tEESpecParam);
                          /* 蓝牙名与唯一ID 均为只读：明确拒绝 */
                          if(wWriteAddr < sizeof(tBleName) + sizeof(tUniqueId))
                              return ErrorInvalidParameter;
                    }
                    
                }
            }
        }
    }
    //memcpy(((uint8_t *)&g_tFaultDataParam) + wAddr * 2, ptrData, wWriteLen << 1);
        
    wSendLen = 0;
    l_bySendBuf[wSendLen++] = bySlaveAddr;   
    l_bySendBuf[wSendLen++] = CMD_WRITE_REGS;     
    l_bySendBuf[wSendLen++] = (uint8_t)((wAddr  + ADDR_WRITE_REGISTER_OFFSET) >> 8);
    l_bySendBuf[wSendLen++] = (uint8_t)((wAddr  + ADDR_WRITE_REGISTER_OFFSET));
    l_bySendBuf[wSendLen++] = (uint8_t)(wWriteLen >> 8);
    l_bySendBuf[wSendLen++] = (uint8_t)(wWriteLen);       
    
    
    if(Ok ==SCI_GeneralSendParamOut(USART, l_bySendBuf,wSendLen)&&l_byResult == Ok)
    {
         Delay_ms(20); 
         Param_ApplyAfterWrite(l_bySect);   /* 写参数后不整机复位：按写入的结构体让新参数生效，见 App.c */
    }
    return Ok;
}

en_result_t ExecModbusMasterProcess(USART_Module* USART, sUARTMsgType* sRxMsg)
{
    uint16_t  l_wRecivCrc,l_wCrc;
    uint16_t l_wAddress, l_wDataLen;  
    en_result_t l_byResult = ErrorInvalidParameter;   /* 原未初始化：未实现的功能码走完返回栈垃圾 */
  
    if (sRxMsg->r_index < 4)
    {
        return ErrorInvalidParameter;
    }
    
    if (sRxMsg->rbuf[0] < ADDR_MODBUS_START || sRxMsg->rbuf[0] > ADDR_MODBUS_END)
    {
        return ErrorAddressAlignment;
    } 
    
    if (sRxMsg->rbuf[0] != g_tBatPackCtrl.tEESpec.byBmsId)
    {
        return ErrorAddressAlignment;
    } 
    
    l_wRecivCrc = ((uint16_t)sRxMsg->rbuf[sRxMsg->r_index - 1] << 8) | sRxMsg->rbuf[sRxMsg->r_index - 2];   
    l_wCrc= App_Crc16Calculate((uint8_t*)sRxMsg->rbuf,sRxMsg->r_index - 2);
    if(l_wRecivCrc!=l_wCrc)
        return Error;
    /* 发给本机、校验通过的帧才算一次有效通信：485 / 蓝牙据此让浅休眠重新计时(见 Port.c Shallow_Sleep)。
       4G 通道不计 —— 按需求 4G 唤醒通信完成后继续休眠。乱码和发给其他从机的帧在上面已被挡掉，
       所以 4G 唤醒时 485 收发器上电产生的杂波不会把回睡窗口误打断。 */
#if EN_4GCOMM
    if (USART != USART1)
#endif
    {
        g_u64LastLocalCommMs = GetTick_ms();
    }
    l_wAddress = ((uint16_t)sRxMsg->rbuf[2] << 8) | (uint16_t)sRxMsg->rbuf[3];
    l_wDataLen = ((uint16_t)sRxMsg->rbuf[4] << 8) | (uint16_t)sRxMsg->rbuf[5];
     switch(sRxMsg->rbuf[1])
    {
        case CMD_READ_COIL_STATUS:
            
            break;

        case CMD_READ_INPUT_STATUS:
            SCLogMemorySendData(USART, sRxMsg->rbuf[0], LOG_CMD_ERRST, l_wDataLen);
            l_byResult = Ok;
            break;

        case CMD_READ_HOLDING_REGS:
            l_byResult = SUNSPEC_ReadHoldingRegister(USART, sRxMsg->rbuf[0], l_wAddress, l_wDataLen);            
           deep_sleeping = false;
//            shallow_sleeping = false;
            break;

        case CMD_READ_INPUT_REGS:
            SCLogMemorySendData(USART, sRxMsg->rbuf[0], LOG_CMD_BMST, l_wDataLen);
            l_byResult = Ok;
            break;

        case CMD_WRITE_SINGLE_COIL:
            break;

        case CMD_WRITE_SINGLE_REG:                
            l_byResult = SUNSPEC_WriteHoldingRegisterSingle(USART, sRxMsg->rbuf[0], l_wAddress, *(uint16_t *)&sRxMsg->rbuf[4]); 
            
            break;

        case CMD_WRITE_COILS:

            break;

        case CMD_WRITE_REGS:                
            if (sRxMsg->r_index < 9 + l_wDataLen * 2 || sRxMsg->rbuf[6] != l_wDataLen * 2)   /* 帧长/字节数校验:防越界读取 rbuf */
            {
                l_byResult = ErrorInvalidParameter;
                break;
            }
            l_byResult = SUNSPEC_WriteHoldingRegisterMulti(USART, sRxMsg->rbuf[0], l_wAddress, l_wDataLen, (uint8_t *)&sRxMsg->rbuf[7]);
            break;

        default:
            SUNSPEC_ErrFuncSend(USART, sRxMsg->rbuf[0], sRxMsg->rbuf[1] + 0x80, E_MODBUS_FUNC_CODE);
            break;
    } 

    if (Ok != l_byResult && ErrorInvalidMode != l_byResult && ErrorAddressAlignment!=l_byResult) 
    {
        SUNSPEC_ErrFuncSend(USART, sRxMsg->rbuf[0],  sRxMsg->rbuf[1]  + 0x80, l_byResult);
        return Error;
    }
    return l_byResult;    
}
/**********************************************************************************************
 * EOF
**********************************************************************************************/


/* 日志帧改用 SCI_GeneralSendParamOut 发送(自带 CRC16)，原 LogSendResponse(不含 CRC)已弃用删除 */

/*===========================================================================
 *  日志记录(历史/告警) 300ms 周期分批发送
 *  收到读命令后启动对应通道的状态机，由 LogMemorySendPoll 每 300ms 倒序发一条，
 *  发完全部记录补一帧 0xFF 0xFF 结束。485/BLE/UART 各一份状态机，互不干扰，
 *  命令从哪个通道来就从哪个通道发回。
 *===========================================================================*/
#define LOG_SEND_INTERVAL_MS   300

typedef struct {
    uint8_t  byActive;     /* 0=空闲 1=逐条发送中 2=发结束帧 */
    uint16_t wCmd;         /* LOG_CMD_BMST / LOG_CMD_ERRST (16位，不能截断成 uint8) */
    uint8_t  bySlaveAddr;  /* 回帧从机地址 */
    uint32_t dwSendIdx;    /* 已发游标 0..dwTotal */
    uint32_t dwTotal;      /* 本轮要发的条数 = min(wCount, dwAvail) */
    uint32_t dwAvail;      /* 启动时实际记录总数(定位最新记录) */
    uint64_t u64LastTick;  /* 上次发送时刻(300ms 节流) */
} tLogSendCtrl;

#if EN_4GCOMM
static tLogSendCtrl s_aLogSend[4];   /* 0=485 1=BLE 2=UART 3=4G */
#else
static tLogSendCtrl s_aLogSend[3];   /* 0=485 1=BLE 2=UART */
#endif

static uint8_t LogChIndex(USART_Module* USART)
{   /* 与 SCI_GeneralSendParamOut 的通道分流口径保持一致 */
    if ((uint32_t)USART == (uint32_t)USARTy) return 1;   /* BLE */
    if ((uint32_t)USART == (uint32_t)UART)   return 2;   /* UART */
#if EN_4GCOMM
    if ((uint32_t)USART == (uint32_t)USART1) return 3;   /* 4G */
#endif
    return 0;                                            /* 485 (default) */
}

/* 收到 Modbus 读日志命令时调用：启动该通道的分批发送状态机（不再一次性全发）。
 * 发送条数由请求的 wCount 决定（取最新的 wCount 条，不超过实际记录数）。 */
void SCLogMemorySendData(USART_Module* USART, uint8_t bySlaveAddr, uint16_t wCmd, uint16_t wCount)
{
    tLogSendCtrl* p = &s_aLogSend[LogChIndex(USART)];
    uint32_t dwAvail = (wCmd == LOG_CMD_ERRST) ? LOG_ErrStItemCount() : LOG_BmsStItemCount();
    p->wCmd        = wCmd;
    p->bySlaveAddr = bySlaveAddr;
    p->dwAvail     = dwAvail;
    p->dwTotal     = (wCount < dwAvail) ? wCount : dwAvail;  /* 发送条数由 wCount 决定，不超过实际记录数 */
    p->dwSendIdx   = 0;
    p->u64LastTick = GetTick_ms() - LOG_SEND_INTERVAL_MS;    /* 让首条立即发 */
    p->byActive    = (p->dwTotal > 0) ? 1 : 2;               /* 无记录/请求0条则直接发结束帧 */
}

/* 挂在各消息泵的空闲分支：每 300ms 推进一步——倒序发一条记录，发完补结束帧。 */
void LogMemorySendPoll(USART_Module* USART)
{
    tLogSendCtrl* p = &s_aLogSend[LogChIndex(USART)];
    uint8_t aBuf[3 + LOG_ITEM_SIZE];
    uint8_t byFunc;

    if (p->byActive == 0) return;
    if (GetTick_ms() - p->u64LastTick < LOG_SEND_INTERVAL_MS) return;
    p->u64LastTick = GetTick_ms();

    byFunc = (p->wCmd == LOG_CMD_ERRST) ? CMD_READ_INPUT_STATUS : CMD_READ_INPUT_REGS;

    if (p->byActive == 1)   /* 逐条发送，倒序：最新在前 */
    {
        uint32_t dwIdx = p->dwAvail - 1 - p->dwSendIdx;   /* 从最新记录往旧发 wCount 条 */
        uint8_t  byOk;
        aBuf[0] = p->bySlaveAddr;
        aBuf[1] = byFunc;
        aBuf[2] = LOG_ITEM_SIZE;
        byOk = (p->wCmd == LOG_CMD_ERRST)
             ? LOG_ErrStItemReadByIndex((uint16_t)dwIdx, (tLogErrStItem *)&aBuf[3])
             : LOG_BmsStItemReadByIndex((uint16_t)dwIdx, (tLogBmStItem *)&aBuf[3]);
        if (byOk)
            SCI_GeneralSendParamOut(USART, aBuf, 3 + LOG_ITEM_SIZE);   /* 含 CRC16；读失败则本拍跳过 */

        if (++p->dwSendIdx >= p->dwTotal)
            p->byActive = 2;
    }
    else                    /* byActive==2：结束帧 */
    {
        aBuf[0] = p->bySlaveAddr;
        aBuf[1] = byFunc;
        aBuf[2] = 0x02;
        aBuf[3] = 0xFF;
        aBuf[4] = 0xFF;
        SCI_GeneralSendParamOut(USART, aBuf, 5);   /* 含 CRC16 */
        p->byActive = 0;
    }
}
