
#include "ch32v30x_usbhs_device.h"
#include "ch32v30x_flash.h"


void USBHS_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

/* USB缓冲区定义 */
__attribute__ ((aligned(4))) UINT8 EP0_Databuf[ DEF_USBD_UEP0_SIZE ]; /* 端点0数据收发缓冲区 */

#define pMySetupReqPak        ((PUSB_SETUP_REQ)EP0_Databuf)/*SETUP的数据*/

const UINT8 *pDescr;
volatile UINT8  USBHS_Dev_SetupReqCode = 0xFF;                                  /* USB2.0高速设备Setup包命令码 */
volatile UINT16 USBHS_Dev_SetupReqLen = 0x00;                                   /* USB2.0高速设备Setup包长度 */
volatile UINT8  USBHS_Dev_SetupReqValueH = 0x00;                                /* USB2.0高速设备Setup包Value高字节 */
volatile UINT8  USBHS_Dev_Config = 0x00;                                        /* USB2.0高速设备配置值 */
volatile UINT8  USBHS_Dev_Address = 0x00;                                       /* USB2.0高速设备地址值 */
volatile UINT8  USBHS_Dev_SleepStatus = 0x00;                                   /* USB2.0高速设备睡眠状态 */
volatile UINT8  USBHS_Dev_EnumStatus = 0x00;                                    /* USB2.0高速设备枚举状态 */
volatile UINT8  USBHS_Dev_Endp0_Tog = 0x01;                                     /* USB2.0高速设备端点0同步标志 */
volatile UINT8  USBHS_Dev_Speed = 0x01;                                         /* USB2.0高速设备速度 */
volatile UINT8  USBHS_Int_Flag  = 0x00;                                         /* USB2.0高速设备中断标志 */


/* 麦克风USB IN发送缓冲(独立于ADC环形缓冲)；比标称包多1个立体声帧(8字节)，
 * 用于异步IN按环形缓冲水位偶发±1帧来吸收ADC时钟与USB主机时钟的ppm频差 */
__attribute__ ((aligned(4))) static UINT8 EP3_Tx_Zero[ EP3_PACKET_SIZE + 8U ];

static UINT8 Mic_Warmup = 0;              /* 开流后前若干包为缓冲建立阶段，不计入稳态统计 */

static void Mic_ResetStreamState( void )
{
    /* 清空ADC环形读侧，丢弃重置前的陈旧数据，保证录音从下一包开始连续 */
    I2S_Adc_ResetRead( );
    Mic_Warmup = 64U;
}

/* 播放样点环形缓冲：每样点2通道各32bit(8字节)，共2048样点(16KB)
 * 写侧为USB OUT中断，读侧为I2S2 DMA中断；双方各持单调累计计数，无锁访问
 * 水位伺服吸收USB主机时钟与本机I2S时钟的ppm频差；2048样点比原1024样点
 * 多一倍抗主机调度抖动余量(96K目标水位10.7ms，192K约5.3ms，384K约2.7ms) */
#define TX_RING_SAMPLES   2048U
#define TX_RING_MASK      (TX_RING_SAMPLES - 1U)
#define TX_TARGET_SAMPLES (TX_RING_SAMPLES / 2U)   /* 目标水位：1024样点 */
#define TX_SLEW_TH        8192                     /* 水位伺服累加阈值 */
#define TX_SLEW_WIN       256                      /* 每次±1样点滑移分摊到256个输出样点内完成 */
#define TX_SLEW_CORR      (65536 / TX_SLEW_WIN)    /* 滑移期间每样点分数步进修正量 */

static __attribute__ ((aligned(4))) UINT32 EP3_TxRing[ TX_RING_SAMPLES * 2U ];   /* 已按I2S半字序存放 */
static volatile UINT32 EP3_TxWrTotal = 0;       /* 已写入累计样点数 */
static volatile UINT32 EP3_TxRdTotal = 0;       /* 已读出累计样点数 */
static INT32  EP3_AvailFiltQ8 = TX_TARGET_SAMPLES << 8; /* 水位低通滤波值(Q8)，滤除逐包+/-N量化噪声 */
static INT32  EP3_TxSlewAcc = 0;               /* 水位伺服累加器 */
static UINT32 EP3_RdFracQ16 = 0;               /* 读位置16位小数部分(滑移过渡期间) */
static UINT16 EP3_SlewCnt = 0;                 /* 当前滑移过渡剩余输出样点数 */
static INT32  EP3_SlewCorr = 0;                /* 当前滑移过渡步进修正(Q16) */
static UINT8  EP3_TxPlaying = 0;                /* 是否已预填到目标水位并开始播放 */

/* USB OUT接收缓冲(固定单缓冲，硬件DMA写入后由中断转入样点环)
 * 异步模式下主机包长可变(384K时可能到49样点=392字节)，故按512字节分配 */
#define EP3_OUT_BUF_SIZE  512U
static __attribute__ ((aligned(4))) UINT8 EP3_Out_Temp[ EP3_OUT_BUF_SIZE ];
static UINT8 EP3_Out_Cur = 0;

/* 播放异步反馈端点(EP2 IN)的4字节反馈包(16.16 定点，每微帧样点数) */
static __attribute__ ((aligned(4))) UINT8 EP2_Fb_Databuf[ 4 ];

/* 调试计数(可用WCH-Link OpenOCD读RAM查看播放链路运行状态) */
volatile UINT32 Dbg_FillCalls = 0;      /* DMA乒乓填充调用次数 */
volatile UINT32 Dbg_SlewIns = 0;        /* 插入/丢弃1样点滑移次数 */
volatile UINT32 Dbg_Overflow = 0;       /* 写侧溢出丢包次数 */
volatile UINT32 Dbg_Underrun = 0;       /* 读侧欠载回退静音次数 */
volatile UINT32 Dbg_AvailMin = 0xFFFFFFFF;
volatile UINT32 Dbg_AvailMax = 0;
volatile INT32  Dbg_LastErr = 0;
volatile INT32  Dbg_SlewAcc = 0;
volatile UINT32 Dbg_PlayFills = 0;      /* 播放状态下DMA填充调用次数 */

/* 最小定位计数：区分USB OUT丢包 / IN事件丢包 / 录音ADC取空 */
volatile UINT32 Dbg_InEvt = 0;          /* EP3 IN完成事件次数 */
volatile UINT32 Dbg_OutEvt = 0;         /* EP3 OUT完成事件次数 */
volatile UINT32 Dbg_OutLenBad = 0;      /* OUT包长非法(非8字节倍数或超缓冲)次数 */
volatile UINT32 Dbg_OutBytes = 0;       /* OUT累计接收字节数(用于算平均包长) */
volatile UINT16 Dbg_OutLenMin = 0xFFFF; /* OUT最小包长(异步模式下可变) */
volatile UINT16 Dbg_OutLenMax = 0;      /* OUT最大包长 */
volatile UINT32 Dbg_FbEvt = 0;          /* EP2 IN反馈端点完成事件次数(主机轮询次数) */
volatile INT32  Dbg_FbVal = 0;          /* 最近一次发送的反馈值(16.16) */
volatile INT32  Dbg_FbMin = 0x7FFFFFFF; /* 反馈值最小值 */
volatile INT32  Dbg_FbMax = 0;          /* 反馈值最大值 */
volatile UINT16 Dbg_BadLenMin = 0xFFFF; /* 异常包长最小值 */
volatile UINT16 Dbg_BadLenMax = 0;      /* 异常包长最大值 */
volatile UINT16 Dbg_BadLenLast = 0;     /* 最近一次异常包长 */
volatile UINT32 Dbg_OutGapCnt = 0;      /* OUT事件间隔>1微帧的次数 */
volatile UINT32 Dbg_OutGapSum = 0;      /* OUT缺失微帧总数(sum(gap-1)) */
volatile UINT32 Dbg_OutGapMax = 0;      /* OUT最大间隔(微帧) */
volatile UINT32 Dbg_InGapCnt = 0;       /* IN事件间隔>1微帧的次数 */
volatile UINT32 Dbg_InGapSum = 0;       /* IN缺失微帧总数(sum(gap-1)) */
volatile UINT32 Dbg_InGapMax = 0;       /* IN最大间隔(微帧) */
volatile UINT32 Dbg_MicZero = 0;        /* 麦克风取ADC包为空回退静音次数 */
/* 主机下发内容异常检测(主机CPU高负载时区分“USB丢包”与“主机送来重复/静音数据”) */
volatile UINT32 Dbg_PktDup = 0;         /* 与上一包完全相同的非静音包次数 */
volatile UINT32 Dbg_PktZero = 0;        /* 全零(静音)包次数 */
volatile UINT16 Dbg_PktDupRunMax = 0;   /* 连续重复包最大长度 */
volatile UINT32 Dbg_ZeroRunCnt = 0;     /* 非零包流中出现全零静音段的次数 */
volatile UINT16 Dbg_LastZeroRun = 0;    /* 最近一次全零静音段的连续包数 */
static UINT32 EP3_LastPktHash = 0;
static UINT16 EP3_LastPktLen = 0;
static UINT8  EP3_LastPktValid = 0;
static UINT16 EP3_PktDupRun = 0;
static UINT32 EP3_ZeroRun = 0;
volatile UINT16 Dbg_LastInFr = 0;       /* 上次IN事件的FRAME_NO */
volatile UINT16 Dbg_LastOutFr = 0;      /* 上次OUT事件的FRAME_NO */
volatile UINT8  Dbg_InFrValid = 0;
volatile UINT8  Dbg_OutFrValid = 0;

static volatile UINT8 Audio_ItfAlt[ 2 ] = { 0, 0 };                      /* AS接口1(播放)/接口2(录音)当前备用设置 */

/* 播放/录音独立采样率与I2S主从配置(存Flash，可由HID接口修改) */
volatile UINT32 Audio_OutFreq = USBD_AUDIO_FREQ_DEF;
volatile UINT32 Audio_InFreq  = USBD_AUDIO_FREQ_DEF;
volatile UINT8  Audio_OutReinitFlag = 0;
volatile UINT8  Audio_InReinitFlag  = 0;
volatile UINT8  Audio_InI2sSlave  = 0;
volatile UINT8  Audio_OutMclkEnable = 0;
volatile UINT8  Audio_InMclkEnable  = 0;
volatile UINT8  Audio_UsbReenumReq = 0;
volatile UINT8  Audio_RecActive = 0;      /* 录音接口(接口2 alt=1)是否处于活动流状态 */
volatile UINT16 Audio_RecSinceInPkts = 0; /* 距上次EP3 IN完成事件收到的ADC包数(用于区分流中溢出与停流堆积) */
volatile UINT32 Dbg_MicPlus = 0;          /* 异步IN发送多1帧(包长+8字节)次数 */
volatile UINT32 Dbg_MicMinus = 0;         /* 异步IN发送少1帧(包长-8字节)次数 */

static volatile UINT8 Audio_FreqSetFlag = 0;
static volatile UINT8 Audio_FreqSetClock = 0;      /* 0无 1=Out时钟 2=In时钟 */
static volatile UINT8 Audio_CfgApplyPending = 0;
static volatile UINT8 Audio_CfgDescDirty = 0;
static volatile UINT8 Hid_SetReportFlag = 0;
static volatile UINT8 Hid_DataInEP0 = 0;          /* GET_REPORT数据已直接填入EP0_Databuf */

/* Feature Unit 音量/静音状态(UAC2 2字节 8.8dB 定点数, 0=0dB, -15360=-60dB) */
static volatile INT16 Audio_OutVolRaw = 0;
static volatile INT16 Audio_InVolRaw = 0;
static volatile UINT8 Audio_OutMute = 0;
volatile UINT8 Audio_InMute = 0;
static volatile UINT32 Audio_OutGainQ15 = 32768U;
volatile UINT32 Audio_InGainQ15 = 32768U;
static volatile UINT8 Audio_CtlSetFlag = 0;       /* 1=VOLUME 2=MUTE 待EP0 OUT数据解析 */
static volatile UINT8 Audio_CtlSetOut = 0;        /* 1=播放Feature Unit(ID2) 0=录音(ID5) */

/* 0dB~-60dB (1dB步进) 线性增益Q15查表 */
static const UINT16 Audio_VolGainQ15[ 61 ] =
{
    32768, 29205, 26029, 23198, 20675, 18427, 16423, 14637,
    13045, 11627, 10362,  9235,  8231,  7336,  6538,  5827,
     5193,  4629,  4125,  3677,  3277,  2920,  2603,  2320,
     2068,  1843,  1642,  1464,  1305,  1163,  1036,   924,
      823,   734,   654,   583,   519,   463,   413,   368,
      328,   292,   260,   232,   207,   184,   164,   146,
      130,   116,   104,    92,    82,    73,    65,    58,
       52,    46,    41,    37,    33
};

static UINT32 Audio_VolumeToGain( INT16 raw )
{
    UINT32 neg, idx, frac, g0, g1;
    if( raw >= 0 ) return 32768U;
    if( raw <= -15360 ) return Audio_VolGainQ15[ 60 ];
    neg  = (UINT32)( -( (INT32)raw ) );
    idx  = neg >> 8;
    frac = neg & 0xFFU;
    if( idx >= 60U ) return Audio_VolGainQ15[ 60 ];
    g0 = Audio_VolGainQ15[ idx ];
    g1 = Audio_VolGainQ15[ idx + 1U ];
    return g0 - ( ( ( g0 - g1 ) * frac ) >> 8 );
}

/* 采样率索引表: 0=48K 1=96K 2=192K 3=384K */
static const UINT32 Audio_FreqTable[ 4 ] = {
    USBD_AUDIO_FREQ_48K, USBD_AUDIO_FREQ_96K, USBD_AUDIO_FREQ_192K, USBD_AUDIO_FREQ_HS
};

/* 每125us微帧音频包大小(字节): 采样率 * 2通道 * 4字节 / 8000 = 采样率 / 1000 */
UINT16 Audio_Out_Packet_Size( void )
{
    return (UINT16)( Audio_OutFreq / 1000U );
}

UINT16 Audio_In_Packet_Size( void )
{
    return (UINT16)( Audio_InFreq / 1000U );
}

/* 32bit样点半字序互换(高16位与低16位交换) */
static inline UINT32 Sw16( UINT32 v )
{
    return ( v >> 16 ) | ( v << 16 );
}

/* USB OUT音频包写入播放样点环(转换为I2S半字序) */
static void Audio_Play_Push( const UINT8 *pSrc, UINT16 bytes )
{
    const UINT32 *src = (const UINT32 *)pSrc;
    UINT16 i, n = bytes >> 3;                       /* 每样点8字节 */
    UINT32 wr, rd, avail;

    if( n == 0 )
    {
        return;
    }
    /* 内容检测：全零包/与上一包完全相同的非静音包(定位主机高负载时内容级异常) */
    {
        UINT32 h = 0;
        UINT32 nz = 0;
        UINT32 words = (UINT32)n * 2U;
        UINT32 k;
        for( k = 0; k < words; k++ )
        {
            UINT32 w = src[ k ];
            h = ( ( h << 5 ) | ( h >> 27 ) ) ^ w;
            nz |= w;
        }
        if( nz == 0U )
        {
            Dbg_PktZero++;
            EP3_PktDupRun = 0;
            if( EP3_ZeroRun < 0xFFFFU ) EP3_ZeroRun++;
        }
        else
        {
            if( EP3_ZeroRun > 0U )
            {
                Dbg_ZeroRunCnt++;
                Dbg_LastZeroRun = (UINT16)EP3_ZeroRun;
                EP3_ZeroRun = 0;
            }
            if( EP3_LastPktValid && EP3_LastPktLen == bytes && EP3_LastPktHash == h )
            {
                Dbg_PktDup++;
                EP3_PktDupRun++;
                if( EP3_PktDupRun > Dbg_PktDupRunMax ) Dbg_PktDupRunMax = EP3_PktDupRun;
            }
            else
            {
                EP3_PktDupRun = 0;
            }
        }
        EP3_LastPktHash = h;
        EP3_LastPktLen = bytes;
        EP3_LastPktValid = 1;
    }
    wr = EP3_TxWrTotal;
    rd = EP3_TxRdTotal;
    avail = wr - rd;
    if( avail + n > TX_RING_SAMPLES )
    {
        Dbg_Overflow++;
        return;                                     /* 极端溢出丢弃本包，正常伺服不会触发 */
    }
    {
        UINT32 gain = Audio_OutMute ? 0U : Audio_OutGainQ15;
        if( gain == 32768U )
        {
            for( i = 0; i < n; i++ )
            {
                UINT32 slot = ( wr + i ) & TX_RING_MASK;
                EP3_TxRing[ slot * 2 ]     = Sw16( src[ i * 2 ] );
                EP3_TxRing[ slot * 2 + 1 ] = Sw16( src[ i * 2 + 1 ] );
            }
        }
        else
        {
            for( i = 0; i < n; i++ )
            {
                UINT32 slot = ( wr + i ) & TX_RING_MASK;
                INT32 s0 = (INT32)src[ i * 2 ];
                INT32 s1 = (INT32)src[ i * 2 + 1 ];
                if( gain == 0U )
                {
                    s0 = 0;
                    s1 = 0;
                }
                else
                {
                    s0 = (INT32)( ( (long long)s0 * (long long)(INT32)gain ) >> 15 );
                    s1 = (INT32)( ( (long long)s1 * (long long)(INT32)gain ) >> 15 );
                }
                EP3_TxRing[ slot * 2 ]     = Sw16( (UINT32)s0 );
                EP3_TxRing[ slot * 2 + 1 ] = Sw16( (UINT32)s1 );
            }
        }
    }
    __asm__ volatile( "" ::: "memory" );
    EP3_TxWrTotal = wr + n;
    __asm__ volatile( "" ::: "memory" );
}

/* 16位小数线性插值(返回原始32bit样点域)：有符号32bit差值分解为高/低16位做乘法，
 * 避免64bit软乘；要求相邻样点差值在int32范围内(正常音频满足) */
static inline INT32 InterpFrac( INT32 a, INT32 b, UINT32 frac )
{
    INT32 d = (INT32)( (UINT32)b - (UINT32)a );
    INT32 q = ( d >> 16 ) * (INT32)frac + (INT32)( ( ( (UINT32)d & 0xFFFFU ) * frac ) >> 16 );
    return (INT32)( (UINT32)a + (UINT32)q );
}

/* I2S2 DMA乒乓中断调用：填充一包(125us)输出样点，内部完成水位伺服与滑移 */
void Audio_Play_FillOutput( UINT8 *pDst, UINT16 samples )
{
    UINT32 rd = EP3_TxRdTotal;
    UINT32 wr = EP3_TxWrTotal;
    UINT32 avail = wr - rd;
    UINT32 *out = (UINT32 *)pDst;
    INT32 err;

    if( samples < 6 )
    {
        memset( pDst, 0, (UINT32)samples * 8U );
        return;
    }
    Dbg_FillCalls++;

    if( EP3_TxPlaying == 0 )
    {
        /* 先静音预填到目标水位，再开始播放，避免启动阶段频繁欠载 */
        if( avail >= TX_TARGET_SAMPLES )
        {
            EP3_TxPlaying = 1;
        }
        else
        {
            memset( pDst, 0, (UINT32)samples * 8U );
            return;
        }
    }
    if( avail < (UINT32)samples + 2U )
    {
        /* 严重欠载保护：重新等待预填 */
        Dbg_Underrun++;
        EP3_TxPlaying = 0;
        EP3_RdFracQ16 = 0;
        EP3_SlewCnt = 0;
        EP3_TxSlewAcc = 0;
        EP3_AvailFiltQ8 = TX_TARGET_SAMPLES << 8;
        memset( pDst, 0, (UINT32)samples * 8U );
        return;
    }

    if( avail < Dbg_AvailMin ) Dbg_AvailMin = avail;
    if( avail > Dbg_AvailMax ) Dbg_AvailMax = avail;
    /* 水位1阶低通(时间常数约64个微帧=8ms) */
    EP3_AvailFiltQ8 += ( (INT32)( avail << 8 ) - EP3_AvailFiltQ8 ) >> 6;
    err = ( EP3_AvailFiltQ8 >> 8 ) - (INT32)TX_TARGET_SAMPLES;
    Dbg_LastErr = err;
    Dbg_PlayFills++;
    EP3_TxSlewAcc += err;
    Dbg_SlewAcc = EP3_TxSlewAcc;

    /* 平时直接整数拷贝；每次±1样点频差补偿分摊到256个输出样点内用分数插值完成，
     * 过渡仅占约 ppm*256 的时间，兼顾平滑与CPU开销(避免长时间占用I2S中断导致USB丢事件) */
    if( EP3_SlewCnt == 0 )
    {
        if( EP3_TxSlewAcc > TX_SLEW_TH )
        {
            EP3_TxSlewAcc -= TX_SLEW_TH;
            EP3_SlewCnt   = TX_SLEW_WIN;
            EP3_SlewCorr  = TX_SLEW_CORR;
            EP3_RdFracQ16 = 0;
            Dbg_SlewIns++;
        }
        else if( EP3_TxSlewAcc < -TX_SLEW_TH )
        {
            EP3_TxSlewAcc += TX_SLEW_TH;
            EP3_SlewCnt   = TX_SLEW_WIN;
            EP3_SlewCorr  = -TX_SLEW_CORR;
            EP3_RdFracQ16 = 0;
            Dbg_SlewIns++;
        }
    }

    {
        UINT32 frac = EP3_RdFracQ16;
        UINT32 pos = rd;
        UINT16 i;

        for( i = 0; i < samples; i++ )
        {
            UINT32 idx0 = ( pos & TX_RING_MASK ) * 2U;

            if( EP3_SlewCnt > 0 )
            {
                UINT32 idx1 = ( ( pos + 1U ) & TX_RING_MASK ) * 2U;
                INT32 a0 = (INT32)Sw16( EP3_TxRing[ idx0 ] );
                INT32 b0 = (INT32)Sw16( EP3_TxRing[ idx1 ] );
                INT32 a1 = (INT32)Sw16( EP3_TxRing[ idx0 + 1U ] );
                INT32 b1 = (INT32)Sw16( EP3_TxRing[ idx1 + 1U ] );
                INT32 nf = (INT32)frac + EP3_SlewCorr;

                out[ i * 2 ]     = Sw16( (UINT32)InterpFrac( a0, b0, frac ) );
                out[ i * 2 + 1 ] = Sw16( (UINT32)InterpFrac( a1, b1, frac ) );

                if( nf >= 65536 )
                {
                    nf -= 65536;
                    pos += 2U;
                }
                else if( nf < 0 )
                {
                    nf += 65536;
                }
                else
                {
                    pos += 1U;
                }
                frac = (UINT32)nf;
                EP3_SlewCnt--;
                if( EP3_SlewCnt == 0 )
                {
                    frac = 0;
                }
            }
            else
            {
                out[ i * 2 ]     = EP3_TxRing[ idx0 ];
                out[ i * 2 + 1 ] = EP3_TxRing[ idx0 + 1U ];
                pos += 1U;
            }
        }
        EP3_RdFracQ16 = frac;
        EP3_TxRdTotal = pos;
    }

}

/* 播放缓冲复位 */
static void Audio_Play_ResetBuffers( void )
{
    EP3_TxWrTotal = 0;
    EP3_TxRdTotal = 0;
    EP3_RdFracQ16 = 0;
    EP3_SlewCnt = 0;
    EP3_SlewCorr = 0;
    EP3_TxSlewAcc = 0;
    EP3_AvailFiltQ8 = TX_TARGET_SAMPLES << 8;
    EP3_TxPlaying = 0;
    EP3_Out_Cur   = 0;
    Dbg_InFrValid = 0;
    Dbg_OutFrValid = 0;
    EP3_LastPktHash = 0;
    EP3_LastPktLen  = 0;
    EP3_LastPktValid = 0;
    EP3_PktDupRun = 0;
    EP3_ZeroRun = 0;
    USBHSD->UEP3_RX_DMA = (UINT32)(UINT8 *)EP3_Out_Temp;
}

/******************************************************************************/
/* USB设备描述符 */
const UINT8  MyDevDescr[ ] =
{
    0x12, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40,
    0x73, 0x1A, 0xE9, 0xE3,
    DEF_IC_PRG_VER2, DEF_IC_PRG_VER, 0x01, 0x02, 0x00, 0x01
};

/* USB配置描述符(低速) */
UINT8  MyCfgDescr_LS[ ] =
{

};



/* HID 配置接口报告描述符：无Report ID，64字节 Feature Report(供应商自定义) */
const UINT8 MyHidReportDesc[ ] =
{
    0x06, 0x00, 0xFF,       /* Usage Page (Vendor Defined 0xFF00) */
    0x09, 0x01,             /* Usage (0x01) */
    0xA1, 0x01,             /* Collection (Application) */
    0x09, 0x01,             /*   Usage (0x01) */
    0x15, 0x00,             /*   Logical Minimum (0) */
    0x26, 0xFF, 0x00,       /*   Logical Maximum (255) */
    0x75, 0x08,             /*   Report Size (8) */
    0x95, 0x40,             /*   Report Count (64) */
    0xB1, 0x02,             /*   Feature (Data,Var,Abs) */
    0xC0                    /* End Collection */
};

const UINT8  MyCfgDescr_HS[ ] =
{
#if 1
#if 1     //HS audio 配置描述符
          //配置描述符
          0x09,                                 /* bLength */
          USB_DESC_TYPE_CONFIGURATION,    /* bDescriptorType */
          LOBYTE(0x141),HIBYTE(0x141),          /* wTotalLength(模板最大值,运行时动态重建) */
          0x04,                                 /* bNumInterfaces: Audio3 + HID1 */
          0x01,                                 /* bConfigurationValue */
          0x00,                                 /* iConfiguration */
          0xC0,                                 /* bmAttributes BUS Powered*/
          0x32,                                 /* bMaxPower = 100 mA*/
          /* 09 byte*/
#endif

#if 1
          //Standard Interface Association Descriptor
          AUDIO_INTERFACE_ASSOCIATION_DESC_SIZE,
          0x0B,                          /*Standard Interface Association Descriptor*/
          0x00,                          /*bFirstInterface*/
          0x03,                          /*bInterfaceCount有改动时，注意修改*/
          0x01,                          /*bFunctionClass*/
          0x00,                          /*bFunctionSubClass*/
          AUDIO_IP_VERSION_02_00,        /*bFunctionProtocol*/
          0x00,                          /*iFunction*/
          /* 08 byte */

          /* Standard AC Interface Descriptor */
          AUDIO_INTERFACE_DESC_SIZE,            /* bLength */
          USB_INTERFACE_DESCRIPTOR_TYPE,        /* bDescriptorType */
          0x00,                                 /* bInterfaceNumber */
          0x00,                                 /* bAlternateSetting */
          0x00,                                 /* bNumEndpoints */
          USB_DEVICE_CLASS_AUDIO,               /* bInterfaceClass */
          AUDIO_SUBCLASS_AUDIOCONTROL,          /* bInterfaceSubClass */
          AUDIO_IP_VERSION_02_00,               /* bInterfaceProtocol */
          0x00,                                 /* iInterface */
          /* 09 byte*/

          /* Class-specific AC Interface Descriptor */
          AUDIO_INTERFACE_DESC_SIZE,            /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_CONTROL_HEADER,                 /* bDescriptorSubtype */
          0x00,                                 /* bcdADC */
          0x02,                                 /* 2.00 */
          0x01,                                 /* bCategory */
          (47+47+AUDIO_20_CLK_SOURCE_DESC_SIZE+AUDIO_20_CLK_SOURCE_DESC_SIZE+AUDIO_INTERFACE_DESC_SIZE),  /* wTotalLength */
          0x00,
          0x00,                                 /* bmControls */
          /* 09 byte*/
#endif

#if 1
          /* 播放时钟源 Clock Source Descriptor */
          AUDIO_20_CLK_SOURCE_DESC_SIZE,        /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_CONTROL_CLOCK_SOURCE,           /* bDescriptorSubtype */
          AUDIO_OUT_CLOCK_ID,                   /* bClockID: 播放独立时钟 */
          0x03,                                 /* bmAttributes */
          0x07,                                 /* bmControls TODO */
          0x00,                                 /* bAssocTerminal */
          0x00,                                 /* iClockSource */
          /* 08 byte*/

          /* 录音时钟源 Clock Source Descriptor */
          AUDIO_20_CLK_SOURCE_DESC_SIZE,        /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_CONTROL_CLOCK_SOURCE,           /* bDescriptorSubtype */
          AUDIO_IN_CLOCK_ID,                    /* bClockID: 录音独立时钟 */
          0x03,                                 /* bmAttributes */
          0x07,                                 /* bmControls TODO */
          0x00,                                 /* bAssocTerminal */
          0x00,                                 /* iClockSource */
          /* 08 byte*/
#endif

#if 1       //HeadSet 终端  47
          /* USB HeadSet Input Terminal Descriptor */
          AUDIO_20_IT_DESC_SIZE,                /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_CONTROL_INPUT_TERMINAL,         /* bDescriptorSubtype */
          AUDIO_HEADSET_IN_TERMINAL_ID,                          /* bTerminalID */
          0x01,                                 /* wTerminalType AUDIO_TERMINAL_USB_STREAMING   0x0101 */
          0x01,
          0x00,                                 /* bAssocTerminal */
          AUDIO_OUT_CLOCK_ID,                   /* bCSourceID: 播放时钟 */
          0x02,                                 /* bNrChannels */
          0x03,                                 /* wChannelConfig 0x00000003  Stereo */
          0x00,
          0x00,
          0x00,
          0x00,                                 /* iChannelNames */
          0x00,                                 /* bmControls */
          0x00,
          0x00,                                 /* iTerminal */
          /* 17 byte*/

          /* USB HeadSet Audio Feature Unit Descriptor */
          0x12,                                 /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_CONTROL_FEATURE_UNIT,           /* bDescriptorSubtype */
          AUDIO_HEADSET_FEATURE_UNIT_ID,                          /* bUnitID */
          AUDIO_HEADSET_IN_TERMINAL_ID,                          /* bSourceID */
          AUDIO_20_CTL_MUTE(CONTROL_BITMAP_PROG)/* bmaControls(0) */
          | AUDIO_20_CTL_VOLUME(CONTROL_BITMAP_PROG),
          0x00,
          0x00,
          0x00,
          0x00,                                 /* bmaControls(1) */
          0x00,
          0x00,
          0x00,
          0x00,                                 /* bmaControls(2) */
          0x00,
          0x00,
          0x00,
          0x00,                                 /* iFeature */
          /* 18 byte*/

          /*USB HeadSet Output Terminal Descriptor */
          AUDIO_20_OT_DESC_SIZE,                /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_CONTROL_OUTPUT_TERMINAL,        /* bDescriptorSubtype */
          AUDIO_HEADSET_OUT_TERMINAL_ID,        /* bTerminalID */
          0x02,                                 /* wTerminalType  0x0302: Headphone*/
          0x03,
          0x00,                                 /* bAssocTerminal */
          AUDIO_HEADSET_FEATURE_UNIT_ID,        /* bSourceID */
          AUDIO_OUT_CLOCK_ID,                   /* bCSourceID: 播放时钟 */
          0x00,                                 /* bmControls */
          0x00,
          0x00,                                 /* iTerminal */
          /* 12 byte*/
#endif

#if 1       //mic 终端  47
          /* USB mic Input Terminal Descriptor */
          AUDIO_20_IT_DESC_SIZE,                /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_CONTROL_INPUT_TERMINAL,         /* bDescriptorSubtype */
          AUDIO_MICPHONE_IN_TERMINAL_ID,        /* bTerminalID */
          0x01,                                 /* wTerminalType AUDIO_TERMINAL_USB_STREAMING */
          0x02,                                 /*0201-mic*/
          0x00,                                 /* bAssocTerminal */
          AUDIO_IN_CLOCK_ID,                    /* bCSourceID: 录音时钟 */
          0x02,                                 /* bNrChannels */
          0x03,                                 /* wChannelConfig 0x00000003  Stereo */
          0x00,
          0x00,
          0x00,
          0x00,                                 /* iChannelNames */
          0x00,                                 /* bmControls */
          0x00,
          0x00,                                 /* iTerminal */
          /* 17 byte*/

          /* USB HeadSet Audio Feature Unit Descriptor */
          0x12,                                 /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_CONTROL_FEATURE_UNIT,           /* bDescriptorSubtype */
          AUDIO_MICPHONE_FEATURE_UNIT_ID,       /* bUnitID */
          AUDIO_MICPHONE_IN_TERMINAL_ID,        /* bSourceID */
          AUDIO_20_CTL_MUTE(CONTROL_BITMAP_PROG)/* bmaControls(0) */
          | AUDIO_20_CTL_VOLUME(CONTROL_BITMAP_PROG),
          0x00,
          0x00,
          0x00,
          0x00,                                 /* bmaControls(1) */
          0x00,
          0x00,
          0x00,
          0x00,                                 /* bmaControls(2) */
          0x00,
          0x00,
          0x00,
          0x00,                                 /* iFeature */
          /* 18 byte*/

          /*USB HeadSet Output Terminal Descriptor */
          AUDIO_20_OT_DESC_SIZE,                /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_CONTROL_OUTPUT_TERMINAL,        /* bDescriptorSubtype */
          AUDIO_MICPHONE_OUT_TERMINAL_ID,       /* bTerminalID */
          0x01,                                 /* wTerminalType 0101-音频流*/
          0x01,
          0x00,                                 /* bAssocTerminal */
          AUDIO_MICPHONE_FEATURE_UNIT_ID,       /* bSourceID */
          AUDIO_IN_CLOCK_ID,                    /* bCSourceID: 录音时钟 */
          0x00,                                 /* bmControls */
          0x00,
          0x00,                                 /* iTerminal */
          /* 12 byte*/
#endif

#if 1     //HeadSet 音频流 55
          /* USB HeadSet Standard AS Interface Descriptor - Audio Streaming Zero Bandwidth */
          /* Interface 1, Alternate Setting 0                                              */
          AUDIO_INTERFACE_DESC_SIZE,            /* bLength */
          USB_INTERFACE_DESCRIPTOR_TYPE,        /* bDescriptorType */
          0x01,                                 /* bInterfaceNumber */
          0x00,                                 /* bAlternateSetting */
          0x00,                                 /* bNumEndpoints */
          USB_DEVICE_CLASS_AUDIO,               /* bInterfaceClass */
          AUDIO_SUBCLASS_AUDIOSTREAMING,        /* bInterfaceSubClass */
          AUDIO_IP_VERSION_02_00,               /* bInterfaceProtocol */
          0x00,                                 /* iInterface */
          /* 09 byte*/

          /* USB Speaker Standard AS Interface Descriptor - Audio Streaming Operational */
          /* Interface 1, Alternate Setting 1                                           */
          AUDIO_INTERFACE_DESC_SIZE,            /* bLength */
          USB_INTERFACE_DESCRIPTOR_TYPE,        /* bDescriptorType */
          0x01,                                 /* bInterfaceNumber */
          0x01,                                 /* bAlternateSetting */
          0x02,                                 /* bNumEndpoints: 数据OUT + 反馈IN */
          USB_DEVICE_CLASS_AUDIO,               /* bInterfaceClass */
          AUDIO_SUBCLASS_AUDIOSTREAMING,        /* bInterfaceSubClass */
          AUDIO_IP_VERSION_02_00,               /* bInterfaceProtocol */
          0x00,                                 /* iInterface */
          /* 09 byte*/

          /* USB HeadSet Audio Streaming Interface Descriptor */
          AUDIO_20_STREAMING_INTERFACE_DESC_SIZE,  /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_STREAMING_GENERAL,              /* bDescriptorSubtype */
          AUDIO_HEADSET_IN_TERMINAL_ID,                          /* 0x01: bTerminalLink */
          0x00,                                 /* bmControls */
          AUDIO_FORMAT_TYPE_I,                  /* bFormatType */
          0x01,                                 /* bmFormats PCM */
          0x00,
          0x00,
          0x00,
          0x02,                                 /* bNrChannels */
          0x03,                                 /* bmChannelConfig */
          0x00,
          0x00,
          0x00,
          0x00,                                 /* iChannelNames */
          /* 16 byte*/

          /* USB Speaker Audio Type I Format Interface Descriptor */
          0x17,                                 /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_STREAMING_FORMAT_TYPE,          /* bDescriptorSubtype */
          AUDIO_FORMAT_TYPE_I,                  /* bFormatType */
          HALF_WORD_BYTES,                      /* bSubslotSize */
          SAMPLE_BITS,                          /* bBitResolution */
          0x04,                                 /* bSamFreqType: 4个离散采样率 */
          SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_48K ),
          SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_96K ),
          SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_192K ),
          SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_HS ),
          /* 23 byte*/

          /* Endpoint 1 - Standard Descriptor */
          AUDIO_20_STANDARD_ENDPOINT_DESC_SIZE, /* bLength */
          USB_ENDPOINT_DESCRIPTOR_TYPE,         /* bDescriptorType */
          0x03,                                 /* bEndpointAddress 3 out endpoint for Audio */
          USB_ENDPOINT_TYPE_ASYNCHRONOUS,       /* bmAttributes: 异步OUT端点(Asynchronous,数据) */
          0x00,0x04,//1024 /*AUDIO_PACKET_SZE(USBD_AUDIO_FREQ_HS),*/    /* XXXX wMaxPacketSize in Bytes (Freq(Samples)*2(Stereo)*2(HalfWord)) */
          0x01,                                 /* bInterval */
          /* 07 byte*/

          /* Endpoint - Audio Streaming Descriptor*/
          AUDIO_20_STREAMING_ENDPOINT_DESC_SIZE,/* bLength */
          AUDIO_ENDPOINT_DESCRIPTOR_TYPE,       /* bDescriptorType */
          AUDIO_ENDPOINT_GENERAL,               /* bDescriptor */
          0x00,                                 /* bmAttributes */
          0x00,                                 /* bmControls */
          0x00,                                 /* bLockDelayUnits */
          0x00,                                 /* wLockDelay */
          0x00,
          /* 08 byte*/

          /* Feedback IN Endpoint - Standard Descriptor (EP2 IN, Isochronous No-Sync Feedback) */
          AUDIO_20_STANDARD_ENDPOINT_DESC_SIZE, /* bLength 7 */
          USB_ENDPOINT_DESCRIPTOR_TYPE,         /* bDescriptorType */
          0x82,                                 /* bEndpointAddress: EP2 IN */
          0x11,                                 /* bmAttributes: Iso(01)+NoSync(00)+Feedback(01<<4) */
          0x04,0x00,                            /* wMaxPacketSize = 4 bytes (16.16) */
          0x04,                                 /* bInterval = 4 (1ms轮询，减少等时完成事件对EP0的挤占) */
          /* 07 byte*/

#endif

#if 1       //mic 音频流 55
          /* USB HeadSet Standard AS Interface Descriptor - Audio Streaming Zero Bandwidth */
          /* Interface 1, Alternate Setting 0                                              */
          AUDIO_INTERFACE_DESC_SIZE,            /* bLength */
          USB_INTERFACE_DESCRIPTOR_TYPE,        /* bDescriptorType */
          0x02,                                 /* bInterfaceNumber */
          0x00,                                 /* bAlternateSetting */
          0x00,                                 /* bNumEndpoints */
          USB_DEVICE_CLASS_AUDIO,               /* bInterfaceClass */
          AUDIO_SUBCLASS_AUDIOSTREAMING,        /* bInterfaceSubClass */
          AUDIO_IP_VERSION_02_00,               /* bInterfaceProtocol */
          0x00,                                 /* iInterface */
          /* 09 byte*/

          /* USB Speaker Standard AS Interface Descriptor - Audio Streaming Operational */
          /* Interface 1, Alternate Setting 1                                           */
          AUDIO_INTERFACE_DESC_SIZE,            /* bLength */
          USB_INTERFACE_DESCRIPTOR_TYPE,        /* bDescriptorType */
          0x02,                                 /* bInterfaceNumber */
          0x01,                                 /* bAlternateSetting */
          0x01,                                 /* bNumEndpoints */
          USB_DEVICE_CLASS_AUDIO,               /* bInterfaceClass */
          AUDIO_SUBCLASS_AUDIOSTREAMING,        /* bInterfaceSubClass */
          AUDIO_IP_VERSION_02_00,               /* bInterfaceProtocol */
          0x00,                                 /* iInterface */
          /* 09 byte*/

          /* USB HeadSet Audio Streaming Interface Descriptor */
          AUDIO_20_STREAMING_INTERFACE_DESC_SIZE,  /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_STREAMING_GENERAL,              /* bDescriptorSubtype */
          AUDIO_MICPHONE_OUT_TERMINAL_ID,       /*  bTerminalLink */
          0x00,                                 /* bmControls */
          AUDIO_FORMAT_TYPE_I,                  /* bFormatType */
          0x01,                                 /* bmFormats PCM */
          0x00,
          0x00,
          0x00,
          0x02,                                 /* bNrChannels */
          0x03,                                 /* bmChannelConfig */
          0x00,
          0x00,
          0x00,
          0x00,                                 /* iChannelNames */
          /* 16 byte*/

          /* USB Speaker Audio Type I Format Interface Descriptor */
          0x17,                                 /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_STREAMING_FORMAT_TYPE,          /* bDescriptorSubtype */
          AUDIO_FORMAT_TYPE_I,                  /* bFormatType */
          HALF_WORD_BYTES,                      /* bSubslotSize */
          SAMPLE_BITS,                          /* bBitResolution */
          0x04,                                 /* bSamFreqType: 4个离散采样率 */
          SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_48K ),
          SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_96K ),
          SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_192K ),
          SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_HS ),
          /* 23 byte*/

          /* Endpoint 1 - Standard Descriptor */
          AUDIO_20_STANDARD_ENDPOINT_DESC_SIZE, /* bLength */
          USB_ENDPOINT_DESCRIPTOR_TYPE,         /* bDescriptorType */
          0x83,                         /* bEndpointAddress 3 out endpoint for Audio */
          USB_ENDPOINT_TYPE_ASYNCHRONOUS,       /* bmAttributes: 同步IN端点(异步,数据) */
          0x00,0x04,//AUDIO_PACKET_SZE(USBD_AUDIO_FREQ_HS),    /* XXXX wMaxPacketSize in Bytes (Freq(Samples)*2(Stereo)*2(HalfWord)) */
          0x01,                                 /* bInterval */
          /* 07 byte*/

          /* Endpoint - Audio Streaming Descriptor*/
          AUDIO_20_STREAMING_ENDPOINT_DESC_SIZE,/* bLength */
          AUDIO_ENDPOINT_DESCRIPTOR_TYPE,       /* bDescriptorType */
          AUDIO_ENDPOINT_GENERAL,               /* bDescriptor */
          0x00,                                 /* bmAttributes */
          0x00,                                 /* bmControls */
          0x00,                                 /* bLockDelayUnits */
          0x00,                                 /* wLockDelay */
          0x00,                                 /* 末尾字节 */
          /* 08 byte*/
#endif

          /* HID 配置接口 (接口3): 用于电脑端写入配置 */
          0x09,                                 /* bLength */
          USB_INTERFACE_DESCRIPTOR_TYPE,        /* bDescriptorType */
          0x03,                                 /* bInterfaceNumber */
          0x00,                                 /* bAlternateSetting */
          0x01,                                 /* bNumEndpoints */
          0x03,                                 /* bInterfaceClass: HID */
          0x00,                                 /* bInterfaceSubClass */
          0x00,                                 /* bInterfaceProtocol */
          0x00,                                 /* iInterface */

          0x09,                                 /* bLength: HID Descriptor */
          0x21,                                 /* bDescriptorType: HID */
          0x11,0x01,                            /* bcdHID 1.11 */
          0x00,                                 /* bCountryCode */
          0x01,                                 /* bNumDescriptors */
          0x22,                                 /* bDescriptorType: Report */
          LOBYTE(0x15),HIBYTE(0x15),            /* wDescriptorLength = sizeof(MyHidReportDesc)=21 */

          0x07,                                 /* bLength: Endpoint Descriptor */
          USB_ENDPOINT_DESCRIPTOR_TYPE,         /* bDescriptorType */
          0x81,                                 /* bEndpointAddress: EP1 IN */
          0x03,                                 /* bmAttributes: Interrupt */
          0x40,0x00,                            /* wMaxPacketSize = 64 */
          0x0A,                                 /* bInterval = 10ms */

#endif
};


/* ---------------- 运行时配置描述符 / Flash持久化配置 / HID Feature Report ---------------- */
#define AUDIO_CFG_FLASH_ADDR   0x08047000U       /* CH32V307 288K Flash 最后一页(4KB) */

static Audio_Cfg_t Audio_Cfg;
static UINT8 ActiveCfgDescr[ sizeof(MyCfgDescr_HS) ];
static UINT16 ActiveCfgDescrLen = 0;
static UINT8 ActiveDevDescr[ 18 ];
static UINT8 ActiveSerDescr[ 18 ];    /* 序列号字符串: "C307" + out_min/out_max/in_min/in_max */

static UINT32 Audio_Cfg_Checksum( const UINT8 *p, UINT16 len )
{
    UINT32 sum = 0;
    UINT16 i;
    for( i = 0; i < len; i++ )
    {
        sum += (UINT32)p[ i ] * (UINT32)( i + 1U );
    }
    return sum;
}

static UINT8 Audio_Freq_ToIndex( UINT32 freq )
{
    UINT8 i;
    for( i = 0; i < 4U; i++ )
    {
        if( Audio_FreqTable[ i ] == freq ) return i;
    }
    return 0xFFU;
}

static void Audio_Cfg_SetDefaults( void )
{
    memset( &Audio_Cfg, 0, sizeof( Audio_Cfg ) );
    Audio_Cfg.magic   = AUDIO_CFG_MAGIC;
    Audio_Cfg.version = AUDIO_CFG_VERSION;
    Audio_Cfg.flags   = 0;
    Audio_Cfg.out_min = 0;
    Audio_Cfg.out_max = 3;
    Audio_Cfg.in_min  = 0;
    Audio_Cfg.in_max  = 3;
    Audio_Cfg.out_def = 2;                       /* 默认192K */
    Audio_Cfg.in_def  = 2;
    Audio_Cfg.checksum = Audio_Cfg_Checksum( (const UINT8 *)&Audio_Cfg, 16 );
}

static UINT8 Audio_Cfg_IsValid( const Audio_Cfg_t *c )
{
    if( c->magic != AUDIO_CFG_MAGIC || c->version != AUDIO_CFG_VERSION ) return 0;
    if( c->checksum != Audio_Cfg_Checksum( (const UINT8 *)c, 16 ) ) return 0;
    if( c->flags & ~( AUDIO_CFG_FLAG_IN_SLAVE | AUDIO_CFG_FLAG_IN_SINGLE |
                      AUDIO_CFG_FLAG_OUT_MCLK | AUDIO_CFG_FLAG_IN_MCLK ) ) return 0;
    if( c->out_min > 3 || c->out_max > 3 || c->in_min > 3 || c->in_max > 3 ) return 0;
    if( c->out_min > c->out_max || c->in_min > c->in_max ) return 0;
    if( c->out_def < c->out_min || c->out_def > c->out_max ) return 0;
    if( c->in_def < c->in_min || c->in_def > c->in_max ) return 0;
    /* 单频率锁定: 输入只允许一个采样率(min=max=def) */
    if( ( c->flags & AUDIO_CFG_FLAG_IN_SINGLE ) &&
        ( c->in_min != c->in_max || c->in_def != c->in_min ) ) return 0;
    /* ADC外部时钟输入(从)模式要求同步开启单频率锁定 */
    if( ( c->flags & AUDIO_CFG_FLAG_IN_SLAVE ) && !( c->flags & AUDIO_CFG_FLAG_IN_SINGLE ) ) return 0;
    /* ADC从机模式(外部时钟输入)时CH32不能再向外部输出MCLK */
    if( ( c->flags & AUDIO_CFG_FLAG_IN_SLAVE ) && ( c->flags & AUDIO_CFG_FLAG_IN_MCLK ) ) return 0;
    return 1;
}

/* 根据配置重建运行时配置描述符：按输入/输出各自范围过滤 Type I 采样率列表 */
static void Audio_Cfg_BuildDescriptor( void )
{
    const UINT8 *src = MyCfgDescr_HS;
    UINT16 src_len = sizeof( MyCfgDescr_HS );
    UINT16 si = 0, di = 0;
    UINT8 cur_itf = 0;

    while( si + 1U < src_len )
    {
        UINT8 dlen = src[ si ];
        UINT8 dtype = src[ si + 1U ];
        if( dlen == 0 ) break;

        if( dtype == USB_INTERFACE_DESCRIPTOR_TYPE && dlen >= 9U )
        {
            cur_itf = src[ si + 2U ];
        }

        if( ( cur_itf == 0x01U || cur_itf == 0x02U ) &&
            dtype == AUDIO_INTERFACE_DESCRIPTOR_TYPE && dlen >= 7U &&
            src[ si + 2U ] == AUDIO_STREAMING_FORMAT_TYPE && src[ si + 3U ] == AUDIO_FORMAT_TYPE_I )
        {
            UINT8 min_i, max_i, n, k;
            if( cur_itf == 0x01U )
            {
                min_i = Audio_Cfg.out_min;
                max_i = Audio_Cfg.out_max;
            }
            else
            {
                min_i = Audio_Cfg.in_min;
                max_i = Audio_Cfg.in_max;
            }
            if( min_i > max_i ) { min_i = 0; max_i = 3; }
            n = (UINT8)( max_i - min_i + 1U );
            if( di + 7U + 4U * n <= sizeof( ActiveCfgDescr ) )
            {
                ActiveCfgDescr[ di++ ] = (UINT8)( 7U + 4U * n );
                ActiveCfgDescr[ di++ ] = src[ si + 1U ];
                ActiveCfgDescr[ di++ ] = src[ si + 2U ];
                ActiveCfgDescr[ di++ ] = src[ si + 3U ];
                ActiveCfgDescr[ di++ ] = src[ si + 4U ];
                ActiveCfgDescr[ di++ ] = src[ si + 5U ];
                ActiveCfgDescr[ di++ ] = n;
                for( k = 0; k < n; k++ )
                {
                    UINT32 f = Audio_FreqTable[ min_i + k ];
                    ActiveCfgDescr[ di++ ] = (UINT8)f;
                    ActiveCfgDescr[ di++ ] = (UINT8)( f >> 8 );
                    ActiveCfgDescr[ di++ ] = (UINT8)( f >> 16 );
                    ActiveCfgDescr[ di++ ] = (UINT8)( f >> 24 );
                }
            }
        }
        else
        {
            UINT8 k;
            if( di + dlen <= sizeof( ActiveCfgDescr ) )
            {
                for( k = 0; k < dlen; k++ )
                {
                    ActiveCfgDescr[ di++ ] = src[ si + k ];
                }
            }
        }
        si += dlen;
    }
    ActiveCfgDescr[ 2 ] = (UINT8)di;
    ActiveCfgDescr[ 3 ] = (UINT8)( di >> 8 );
    ActiveCfgDescrLen = di;
}

/* 根据采样率范围生成设备序列号字符串描述符:
 * 范围变化时序列号变化，Windows 会将其作为新的USB设备实例并重建音频端点属性，
 * 避免缓存旧的默认格式/采样率列表导致打开录音/播放设备报错。
 * 串号格式: "C307" + out_min/out_max/in_min/in_max (每位字符'0'~'3')
 */
static void Audio_Cfg_BuildSerial( void )
{
    UINT8 i;
    UINT8 s[ 8 ];
    memcpy( ActiveDevDescr, MyDevDescr, sizeof( ActiveDevDescr ) );
    ActiveDevDescr[ 16 ] = 3;                  /* iSerialNumber = 字符串索引3 */
    s[ 0 ] = 'C';
    s[ 1 ] = '3';
    s[ 2 ] = '0';
    s[ 3 ] = '7';
    s[ 4 ] = (UINT8)( '0' + Audio_Cfg.out_min );
    s[ 5 ] = (UINT8)( '0' + Audio_Cfg.out_max );
    s[ 6 ] = (UINT8)( '0' + Audio_Cfg.in_min );
    s[ 7 ] = (UINT8)( '0' + Audio_Cfg.in_max );
    ActiveSerDescr[ 0 ] = sizeof( ActiveSerDescr );
    ActiveSerDescr[ 1 ] = USB_DESCR_TYP_STRING;
    for( i = 0; i < 8U; i++ )
    {
        ActiveSerDescr[ 2U + i * 2U ] = s[ i ];
        ActiveSerDescr[ 3U + i * 2U ] = 0x00;
    }
}

void Audio_Cfg_Init( void )
{
    Audio_Cfg_t tmp;
    memcpy( &tmp, (const void *)AUDIO_CFG_FLASH_ADDR, sizeof( tmp ) );
    if( Audio_Cfg_IsValid( &tmp ) )
    {
        Audio_Cfg = tmp;
    }
    else
    {
        Audio_Cfg_SetDefaults();
    }
    Audio_InI2sSlave  = ( Audio_Cfg.flags & AUDIO_CFG_FLAG_IN_SLAVE ) ? 1U : 0U;
    Audio_OutMclkEnable = ( Audio_Cfg.flags & AUDIO_CFG_FLAG_OUT_MCLK ) ? 1U : 0U;
    Audio_InMclkEnable  = ( Audio_Cfg.flags & AUDIO_CFG_FLAG_IN_MCLK ) ? 1U : 0U;
    Audio_OutFreq = Audio_FreqTable[ Audio_Cfg.out_def ];
    Audio_InFreq  = Audio_FreqTable[ Audio_Cfg.in_def ];
    Audio_Cfg_BuildDescriptor();
    Audio_Cfg_BuildSerial();
}

static void Audio_Cfg_SaveFlash( void )
{
    UINT8 *p = (UINT8 *)&Audio_Cfg;
    UINT16 i;
    __disable_irq();
    FLASH_Unlock();
    FLASH_ErasePage( AUDIO_CFG_FLASH_ADDR );
    for( i = 0; i < sizeof( Audio_Cfg_t ); i += 2U )
    {
        UINT16 hw = (UINT16)p[ i ] | (UINT16)( (UINT16)p[ i + 1U ] << 8 );
        FLASH_ProgramHalfWord( AUDIO_CFG_FLASH_ADDR + i, hw );
    }
    FLASH_Lock();
    __enable_irq();
}

void Audio_Cfg_ProcessPending( void )
{
    UINT8 out_idx, in_idx;
    if( Audio_CfgApplyPending == 0U ) return;
    Audio_CfgApplyPending = 0U;

    Audio_InI2sSlave  = ( Audio_Cfg.flags & AUDIO_CFG_FLAG_IN_SLAVE ) ? 1U : 0U;
    Audio_OutMclkEnable = ( Audio_Cfg.flags & AUDIO_CFG_FLAG_OUT_MCLK ) ? 1U : 0U;
    Audio_InMclkEnable  = ( Audio_Cfg.flags & AUDIO_CFG_FLAG_IN_MCLK ) ? 1U : 0U;

    out_idx = Audio_Freq_ToIndex( Audio_OutFreq );
    if( out_idx == 0xFFU || out_idx < Audio_Cfg.out_min || out_idx > Audio_Cfg.out_max )
    {
        Audio_OutFreq = Audio_FreqTable[ Audio_Cfg.out_def ];
    }
    in_idx = Audio_Freq_ToIndex( Audio_InFreq );
    if( in_idx == 0xFFU || in_idx < Audio_Cfg.in_min || in_idx > Audio_Cfg.in_max )
    {
        Audio_InFreq = Audio_FreqTable[ Audio_Cfg.in_def ];
    }

    Audio_Cfg_BuildDescriptor();
    Audio_Cfg_BuildSerial();
    Audio_Cfg.checksum = Audio_Cfg_Checksum( (const UINT8 *)&Audio_Cfg, 16 );
    Audio_Cfg_SaveFlash();

    Audio_OutReinitFlag = 1U;
    Audio_InReinitFlag  = 1U;
    if( Audio_CfgDescDirty )
    {
        Audio_CfgDescDirty = 0U;
        Audio_UsbReenumReq = 1U;
    }
}

void Audio_Cfg_GetReport( UINT8 *buf64 )
{
    UINT32 sum;
    memset( buf64, 0, AUDIO_CFG_REPORT_SIZE );
    memcpy( buf64, &Audio_Cfg, 16 );
    buf64[ 16 ] = (UINT8)( Audio_OutFreq );
    buf64[ 17 ] = (UINT8)( Audio_OutFreq >> 8 );
    buf64[ 18 ] = (UINT8)( Audio_OutFreq >> 16 );
    buf64[ 19 ] = (UINT8)( Audio_OutFreq >> 24 );
    buf64[ 20 ] = (UINT8)( Audio_InFreq );
    buf64[ 21 ] = (UINT8)( Audio_InFreq >> 8 );
    buf64[ 22 ] = (UINT8)( Audio_InFreq >> 16 );
    buf64[ 23 ] = (UINT8)( Audio_InFreq >> 24 );
    sum = Audio_Cfg_Checksum( buf64, 60 );
    buf64[ 60 ] = (UINT8)sum;
    buf64[ 61 ] = (UINT8)( sum >> 8 );
    buf64[ 62 ] = (UINT8)( sum >> 16 );
    buf64[ 63 ] = (UINT8)( sum >> 24 );
}

UINT8 Audio_Cfg_SetReport( const UINT8 *buf64 )
{
    Audio_Cfg_t tmp;
    UINT32 sum, got;

    sum = Audio_Cfg_Checksum( buf64, 60 );
    got = (UINT32)buf64[ 60 ] | ( (UINT32)buf64[ 61 ] << 8 ) |
          ( (UINT32)buf64[ 62 ] << 16 ) | ( (UINT32)buf64[ 63 ] << 24 );
    if( sum != got ) return 0;

    memcpy( &tmp, buf64, 16 );
    tmp.checksum = Audio_Cfg_Checksum( (const UINT8 *)&tmp, 16 );
    if( !Audio_Cfg_IsValid( &tmp ) ) return 0;

    Audio_CfgDescDirty = ( tmp.out_min != Audio_Cfg.out_min || tmp.out_max != Audio_Cfg.out_max ||
                           tmp.in_min != Audio_Cfg.in_min || tmp.in_max != Audio_Cfg.in_max ) ? 1U : 0U;
    Audio_Cfg = tmp;
    Audio_CfgApplyPending = 1U;
    return 1;
}

const UINT8 *Audio_Cfg_GetCfgDesc( UINT16 *pLen )
{
    *pLen = ActiveCfgDescrLen;
    return ActiveCfgDescr;
}

/* USB配置描述符(全速) */

const UINT8  MyCfgDescr_FS[ ] =
{
#if 1
#if 1   //配置描述符概述 总字节数、接口数 9Byte
        /* Configuration 1 */
         0x09,                                 /* bLength */
         USB_DESC_TYPE_CONFIGURATION,          /* bDescriptorType */
         LOBYTE(USB_AUDIO_CONFIG_DESC_SIZ),    /* wTotalLength */
         HIBYTE(USB_AUDIO_CONFIG_DESC_SIZ),
         0x03,                                 /* bNumInterfaces  audio+speaker AS+mic AS*/
         0x01,                                 /* bConfigurationValue */
         0x00,                                 /* iConfiguration */
         0x80,                                 /* bmAttributes: Bus Powered according to user configuration */
         USBD_MAX_POWER,                       /* MaxPower (mA) */
         /* 09 byte*/
#endif

#if 1   //audio概述 19Byte
         /* USB audio Standard interface descriptor */
         AUDIO_INTERFACE_DESC_SIZE,            /* bLength */
         USB_DESC_TYPE_INTERFACE,              /* bDescriptorType */
         0x00,                                 /* bInterfaceNumber */
         0x00,                                 /* bAlternateSetting */
         0x00,                                 /* bNumEndpoints */
         USB_DEVICE_CLASS_AUDIO,               /* bInterfaceClass */
         AUDIO_SUBCLASS_AUDIOCONTROL,          /* bInterfaceSubClass */
         AUDIO_PROTOCOL_UNDEFINED,             /* bInterfaceProtocol */
         0x00,                                 /* iInterface */
         /* 09 byte*/

         /* USB audio Class-specific AC Interface Descriptor */
         (8+2),            /* bLength */
         AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
         AUDIO_CONTROL_HEADER,                 /* bDescriptorSubtype */
         0x00,          /* 1.00 */             /* bcdADC */
         0x01,
         (30+30+8+2),                          /* wTotalLength */
         0x00,
         0x02,                                 /* bInCollection speaker+mic*/
         0x01,                                 /* baInterfaceNr1 speaker */
         0x02,                                 /* baInterfaceNr2 mic */
         /* 10 byte*/
#endif

#if 1   /*30 Byte Speaker终端*/
         /* USB Speaker Input Terminal Descriptor */
         AUDIO_INPUT_TERMINAL_DESC_SIZE,       /* bLength */
         AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
         AUDIO_CONTROL_INPUT_TERMINAL,         /* bDescriptorSubtype */
         0x01,                                 /* bTerminalID :1*/
         0x01,                                 /* wTerminalType AUDIO_TERMINAL_USB_STREAMING   0x0101 */
         0x01,
         0x00,                                 /* bAssocTerminal */
         0x01,                                 /* bNrChannels */
         0x00,                                 /* wChannelConfig 0x0000  Mono */
         0x00,
         0x00,                                 /* iChannelNames */
         0x00,                                 /* iTerminal */
         /* 12 byte*/

         /* USB Speaker Audio Feature Unit Descriptor */
         0x09,                                 /* bLength */
         AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
         AUDIO_CONTROL_FEATURE_UNIT,           /* bDescriptorSubtype */
         0x02,                                 /* bUnitID :2*/
         0x01,                                 /* bSourceID :1*/
         0x01,                                 /* bControlSize */
         AUDIO_CONTROL_MUTE,                   /* bmaControls(0) */
         0,                                    /* bmaControls(1) */
         0x00,                                 /* iTerminal */
         /* 09 byte */

         /* USB Speaker Output Terminal Descriptor */
         0x09,      /* bLength */
         AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
         AUDIO_CONTROL_OUTPUT_TERMINAL,        /* bDescriptorSubtype */
         0x03,                                 /* bTerminalID :3*/
         0x01,                                 /* wTerminalType  0x0301 */
         0x03,
         0x00,                                 /* bAssocTerminal */
         0x02,                                 /* bSourceID :2*/
         0x00,                                 /* iTerminal */
         /* 09 byte */
#endif

#if 1   /*30 Byte mic终端*/
         /* USB mic Input Terminal Descriptor */
         AUDIO_INPUT_TERMINAL_DESC_SIZE,       /* bLength */
         AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
         AUDIO_CONTROL_INPUT_TERMINAL,         /* bDescriptorSubtype */
         0x04,                                 /* bTerminalID : 4*/
         0x01,                                 /* wTerminalType AUDIO_TERMINAL_USB_STREAMING   0x0201 输入是mic*/
         0x02,
         0x00,                                 /* bAssocTerminal */
         0x01,                                 /* bNrChannels */
         0x00,                                 /* wChannelConfig 0x0000  Mono */
         0x00,
         0x00,                                 /* iChannelNames */
         0x00,                                 /* iTerminal */
         /* 12 byte*/

         /* USB mic Audio Feature Unit Descriptor */
         0x09,                                 /* bLength */
         AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
         AUDIO_CONTROL_FEATURE_UNIT,           /* bDescriptorSubtype */
         0x05,                                 /* bUnitID :5*/
         0x04,                                 /* bSourceID :4*/
         0x01,                                 /* bControlSize */
         AUDIO_CONTROL_MUTE,                   /* bmaControls(0) */
         0,                                    /* bmaControls(1) */
         0x00,                                 /* iTerminal */
         /* 09 byte */

         /* USB mic Output Terminal Descriptor */
         0x09,      /* bLength */
         AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
         AUDIO_CONTROL_OUTPUT_TERMINAL,        /* bDescriptorSubtype */
         0x06,                                 /* bTerminalID:6 */
         0x01,                                 /* wTerminalType  0x0101  输出是音频流*/
         0x01,
         0x00,                                 /* bAssocTerminal */
         0x05,                                 /* bSourceID:5 */
         0x00,                                 /* iTerminal */
         /* 09 byte */
#endif

#if 1   /*52 Byte speaker 音频流*/
         /* USB Speaker Standard AS Interface Descriptor - Audio Streaming Zero Bandwidth */
         /* Interface 1, Alternate Setting 0                                              */
         AUDIO_INTERFACE_DESC_SIZE,            /* bLength */
         USB_DESC_TYPE_INTERFACE,              /* bDescriptorType */
         0x01,                                 /* bInterfaceNumber */
         0x00,                                 /* bAlternateSetting */
         0x00,                                 /* bNumEndpoints */
         USB_DEVICE_CLASS_AUDIO,               /* bInterfaceClass */
         AUDIO_SUBCLASS_AUDIOSTREAMING,        /* bInterfaceSubClass */
         AUDIO_PROTOCOL_UNDEFINED,             /* bInterfaceProtocol */
         0x00,                                 /* iInterface */
         /* 09 byte*/

         /* USB Speaker Standard AS Interface Descriptor - Audio Streaming Operational */
         /* Interface 1, Alternate Setting 1                                           */
         AUDIO_INTERFACE_DESC_SIZE,            /* bLength */
         USB_DESC_TYPE_INTERFACE,              /* bDescriptorType */
         0x01,                                 /* bInterfaceNumber */
         0x01,                                 /* bAlternateSetting */
         0x01,                                 /* bNumEndpoints */
         USB_DEVICE_CLASS_AUDIO,               /* bInterfaceClass */
         AUDIO_SUBCLASS_AUDIOSTREAMING,        /* bInterfaceSubClass */
         AUDIO_PROTOCOL_UNDEFINED,             /* bInterfaceProtocol */
         0x00,                                 /* iInterface */
         /* 09 byte*/

         /* USB Speaker Audio Streaming Interface Descriptor */
         AUDIO_STREAMING_INTERFACE_DESC_SIZE,  /* bLength */
         AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
         AUDIO_STREAMING_GENERAL,              /* bDescriptorSubtype */
         0x01,                                 /* bTerminalLink */
         0x01,                                 /* bDelay */
         0x01,                                 /* wFormatTag AUDIO_FORMAT_PCM  0x0001 */
         0x00,
         /* 07 byte*/

         /* USB Speaker Audio Type III Format Interface Descriptor */
         0x0B,                                 /* bLength */
         AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
         AUDIO_STREAMING_FORMAT_TYPE,          /* bDescriptorSubtype */
         AUDIO_FORMAT_TYPE_I,                  /* bFormatType */
         0x02,                                 /* bNrChannels */
         0x02,                                 /* bSubFrameSize :  2 Bytes per frame (16bits) */
         16,                                   /* bBitResolution (16-bits per sample) */
         0x01,                                 /* bSamFreqType only one frequency supported */
         AUDIO_SAMPLE_FREQ(USBD_AUDIO_FREQ_FS),   /* Audio sampling frequency coded on 3 bytes */
         /* 11 byte*/

         /* Endpoint 1 - Standard Descriptor */
         AUDIO_STANDARD_ENDPOINT_DESC_SIZE,    /* bLength */
         USB_DESC_TYPE_ENDPOINT,               /* bDescriptorType */
         0x03,                         /* bEndpointAddress 1 out endpoint */
         USBD_EP_TYPE_ISOC,                    /* bmAttributes */
         AUDIO_PACKET_SZE(USBD_AUDIO_FREQ_FS),    /* wMaxPacketSize in Bytes (Freq(Samples)*2(Stereo)*2(HalfWord)) */
         AUDIO_FS_BINTERVAL,                   /* bInterval */
         0x00,                                 /* bRefresh */
         0x00,                                 /* bSynchAddress */
         /* 09 byte*/

         /* Endpoint - Audio Streaming Descriptor */
         AUDIO_STREAMING_ENDPOINT_DESC_SIZE,   /* bLength */
         AUDIO_ENDPOINT_DESCRIPTOR_TYPE,       /* bDescriptorType */
         AUDIO_ENDPOINT_GENERAL,               /* bDescriptor */
         0x00,                                 /* bmAttributes */
         0x00,                                 /* bLockDelayUnits */
         0x00,                                 /* wLockDelay */
         0x00,

#endif

#if 1   /*52 Byte mic 音频流*/

         /* USB mic Standard AS Interface Descriptor - Audio Streaming Zero Bandwidth */
         /* Interface 1, Alternate Setting 0                                              */
         AUDIO_INTERFACE_DESC_SIZE,            /* bLength */
         USB_DESC_TYPE_INTERFACE,              /* bDescriptorType */
         0x02,                                 /* bInterfaceNumber :2*/
         0x00,                                 /* bAlternateSetting */
         0x00,                                 /* bNumEndpoints */
         USB_DEVICE_CLASS_AUDIO,               /* bInterfaceClass */
         AUDIO_SUBCLASS_AUDIOSTREAMING,        /* bInterfaceSubClass */
         AUDIO_PROTOCOL_UNDEFINED,             /* bInterfaceProtocol */
         0x00,                                 /* iInterface */
         /* 09 byte*/

         /* USB mic Standard AS Interface Descriptor - Audio Streaming Operational */
         /* Interface 1, Alternate Setting 1                                           */
         AUDIO_INTERFACE_DESC_SIZE,            /* bLength */
         USB_DESC_TYPE_INTERFACE,              /* bDescriptorType */
         0x02,                                 /* bInterfaceNumber :2*/
         0x01,                                 /* bAlternateSetting */
         0x01,                                 /* bNumEndpoints */
         USB_DEVICE_CLASS_AUDIO,               /* bInterfaceClass */
         AUDIO_SUBCLASS_AUDIOSTREAMING,        /* bInterfaceSubClass */
         AUDIO_PROTOCOL_UNDEFINED,             /* bInterfaceProtocol */
         0x00,                                 /* iInterface */
         /* 09 byte*/

         /* USB mic Audio Streaming Interface Descriptor */
         AUDIO_STREAMING_INTERFACE_DESC_SIZE,  /* bLength */
         AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
         AUDIO_STREAMING_GENERAL,              /* bDescriptorSubtype */
         0x06,                                 /* bTerminalLink:6 mic输出终端*/
         0x01,                                 /* bDelay */
         0x01,                                 /* wFormatTag AUDIO_FORMAT_PCM  0x0001 */
         0x00,
         /* 07 byte*/

         /* USB Speaker Audio Type III Format Interface Descriptor */
         0x0B,                                 /* bLength */
         AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
         AUDIO_STREAMING_FORMAT_TYPE,          /* bDescriptorSubtype */
         AUDIO_FORMAT_TYPE_I,                  /* bFormatType */
         0x02,                                 /* bNrChannels */
         0x02,                                 /* bSubFrameSize :  2 Bytes per frame (16bits) */
         16,                                   /* bBitResolution (16-bits per sample) */
         0x01,                                 /* bSamFreqType only one frequency supported */
         AUDIO_SAMPLE_FREQ(USBD_AUDIO_FREQ_FS),   /* Audio sampling frequency coded on 3 bytes */
         /* 11 byte*/

         /* Endpoint 1 - Standard Descriptor */
         AUDIO_STANDARD_ENDPOINT_DESC_SIZE,    /* bLength */
         USB_DESC_TYPE_ENDPOINT,               /* bDescriptorType */
         0x83,                                 /* bEndpointAddress 1 in endpoint */
         USBD_EP_TYPE_ISOC,                    /* bmAttributes */
         AUDIO_PACKET_SZE(USBD_AUDIO_FREQ_FS),    /* wMaxPacketSize in Bytes (Freq(Samples)*2(Stereo)*2(HalfWord)) */
         AUDIO_FS_BINTERVAL,                   /* bInterval */
         0x00,                                 /* bRefresh */
         0x00,                                 /* bSynchAddress */
         /* 09 byte*/

         /* Endpoint - Audio Streaming Descriptor */
         AUDIO_STREAMING_ENDPOINT_DESC_SIZE,   /* bLength */
         AUDIO_ENDPOINT_DESCRIPTOR_TYPE,       /* bDescriptorType */
         AUDIO_ENDPOINT_GENERAL,               /* bDescriptor */
         0x00,                                 /* bmAttributes */
         0x00,                                 /* bLockDelayUnits */
         0x00,                                 /* wLockDelay */
         0x00,

#endif

#endif
};


/* USB语言字符串描述符 */
const UINT8  MyLangDescr[ ] =
{
    0x04,0x03,0x09,0x04
};

/* USB产商字符串描述符 */
const UINT8  MyManuInfo[ ] =
{
    /* wch.cn */
    0x0E,0x03,
    'w',0,'c',0,'h',0,'.',0,'c',0,'n',0
};

/* USB产品字符串描述符 */
const UINT8  MyProdInfo[ ] =
{
    /* WCH USB2.0 Audio */
    0x24,0x03,
    'W',0,'C',0,'H',0,' ',0,'U',0,'S',0,'B',0,'2',0,
    '.',0,'0',0,' ',0,'A',0,'u',0,'d',0,'i',0,'o',0,
    ' ',0
};

/* USB序列号字符串描述符 */
const UINT8  MySerNumInfo[ ] =
{
    /* 0123456789 */
    0x16,0x03,
    '0',0,'1',0,'2',0,'3',0,'4',0,'5',0,'6',0,'7',0,
    '8',0,'9',0
};

/* USB设备限定描述符 */
const UINT8 MyUSBQUADesc[ ] =
{
    0x0A, 0x06, 0x00, 0x02, 0xFF, 0x00, 0xFF, 0x40, 0x01, 0x00,
};

/* BOS描述符 */
const UINT8 MyBOSDesc[ ] =
{
    0x05,0x0f,0x16,0x00,0x02,
    0x07,0x10,0x02,0x02,0x00,0x00,0x00,
    0x0a,0x10,0x03,0x00,0x0e,0x00,0x01,0x0a,0xff,0x07,
};
/* USB全速模式,其他速度配置描述符 */
UINT8 TAB_USB_FS_OSC_DESC[sizeof(MyCfgDescr_HS)+2] =
{
    0x09, 0x07,                                                                 /* 其他部分通过程序复制 */
};

/* USB高速模式,其他速度配置描述符 */
UINT8 TAB_USB_HS_OSC_DESC[sizeof(MyCfgDescr_FS)+2] =
{
    0x09, 0x07,                                                                 /* 其他部分通过程序复制 */
};

/*********************************************************************
 * @fn      USBHS_RCC_Init
 *
 * @brief   Initializes the clock for USB2.0 High speed device.
 *
 * @return  none
 */
void USBHS_RCC_Init( void )
{
#if 0
    RCC->CFGR2 = USBHS_PLL_SRC_HSE | USBHS_PLL_SRC_PRE_DIV2 | USBHS_PLL_CKREF_4M; /* PLL REF = HSE/2 = 4MHz */
    RCC->CFGR2 |= USB_48M_CLK_SRC_PHY | USBHS_PLL_ALIVE;
    RCC->AHBPCENR |= ( (uint32_t)( 1 << 11 ) );
#else
    RCC_USBHSPLLCLKConfig( RCC_HSBHSPLLCLKSource_HSE );
    RCC_USBHSConfig( RCC_USBPLL_Div3 );
    RCC_USBHSPLLCKREFCLKConfig( RCC_USBHSPLLCKREFCLK_8M );
    RCC_USBCLK48MConfig( RCC_USBCLK48MCLKSource_USBPHY );
    RCC_USBHSPHYPLLALIVEcmd( ENABLE );
    RCC_AHBPeriphClockCmd( RCC_AHBPeriph_USBHS, ENABLE );
#endif
    Delay_Us( 200 );
}

/*********************************************************************
 * @fn      USBHS_Device_Endp_Init
 *
 * @brief   USB2.0高速设备端点初始化
 *
 * @return  none
 */

void USBHS_Device_Endp_Init ( void )
{

    /* 使能端点0、端点1 IN(HID配置接口)、端点2(播放反馈IN)、端点3发送(麦克风IN)和接收(播放OUT) */
    USBHSD->ENDP_CONFIG = USBHS_EP0_T_EN | USBHS_EP0_R_EN | USBHS_EP1_T_EN |
                          USBHS_EP2_T_EN | USBHS_EP3_T_EN | USBHS_EP3_R_EN;

    /* 端点非同步端点；EP1为中断端点，EP2为反馈同步(ISO)端点，EP3为同步(ISO)收发端点 */
    USBHSD->ENDP_TYPE = USBHS_EP2_T_TYP | USBHS_EP3_T_TYP | USBHS_EP3_R_TYP;

    /* 端点缓冲区模式，非双缓冲区，ISO传输BUF模式需要指定0  */
    USBHSD->BUF_MODE = 0;

    /* 端点最大长度包配置 */
    USBHSD->UEP0_MAX_LEN = 64;
    USBHSD->UEP1_MAX_LEN = 64;                                  /* HID中断IN端点 */
    USBHSD->UEP2_MAX_LEN = 4;                                   /* 反馈端点: 4字节16.16 */

    USBHSD->UEP3_MAX_LEN = DEF_USBD_SYC_PACK_SIZE;


    /* 端点DMA地址配置 */
    USBHSD->UEP0_DMA    = (UINT32)(UINT8 *)EP0_Databuf;
    USBHSD->UEP1_TX_DMA = (UINT32)(UINT8 *)EP0_Databuf;         /* HID不使用IN数据(保持NAK) */

    /* 端点2 IN: 播放反馈值(4字节)；端点3 IN: 静音包；端点3 OUT: 写入播放环形缓冲 */
    USBHSD->UEP2_TX_DMA = (UINT32)(UINT8 *)EP2_Fb_Databuf;
    USBHSD->UEP3_TX_DMA = (UINT32)(UINT8 *)EP3_Tx_Zero;

    USBHSD->UEP3_RX_DMA = (UINT32)(UINT8 *)EP3_Out_Temp;


    /* 端点控制寄存器配置 */
    USBHSD->UEP0_TX_LEN  = 0;
    USBHSD->UEP0_TX_CTRL = USBHS_EP_T_RES_NAK;
    USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK;

    /* HID中断IN未使用 */
    USBHSD->UEP1_TX_LEN  = 0;
    USBHSD->UEP1_TX_CTRL = USBHS_EP_T_RES_NAK;

    /* 反馈端点未开流前NAK */
    USBHSD->UEP2_TX_LEN  = 0;
    USBHSD->UEP2_TX_CTRL = USBHS_EP_T_RES_NAK;

    /* 复位后回到配置的默认采样率与I2S主从模式 */
    Audio_OutFreq = Audio_FreqTable[ Audio_Cfg.out_def ];
    Audio_InFreq  = Audio_FreqTable[ Audio_Cfg.in_def ];
    Audio_InI2sSlave  = ( Audio_Cfg.flags & AUDIO_CFG_FLAG_IN_SLAVE ) ? 1U : 0U;
    Audio_OutMclkEnable = ( Audio_Cfg.flags & AUDIO_CFG_FLAG_OUT_MCLK ) ? 1U : 0U;
    Audio_InMclkEnable  = ( Audio_Cfg.flags & AUDIO_CFG_FLAG_IN_MCLK ) ? 1U : 0U;
    Audio_FreqSetFlag = 0;
    Audio_FreqSetClock = 0;
    Hid_SetReportFlag = 0;
    Audio_ItfAlt[ 0 ] = 0;
    Audio_ItfAlt[ 1 ] = 0;
    Audio_RecActive = 0;
    Audio_RecSinceInPkts = 0xFFFFU;
    Mic_ResetStreamState( );

    USBHSD->UEP3_TX_LEN  = 0;
    USBHSD->UEP3_TX_CTRL = USBHS_EP_T_RES_NAK;
    USBHSD->UEP3_RX_CTRL = USBHS_EP_R_TOG_0;

    Audio_Play_ResetBuffers();

    /* 通知主循环按默认/当前配置重新配置I2S */
    Audio_OutReinitFlag = 1;
    Audio_InReinitFlag  = 1;
}

/*********************************************************************
 * @fn      USBHS_Device_Init
 *
 * @brief   USB2.0高速设备初始化
 *
 * @return  none
 */
void USBHS_Device_Init ( FunctionalState sta )
{
    if( sta )
    {

        /* 配置DMA、速度、端点使能等 */
        USBHSD->HOST_CTRL = 0x00;
        USBHSD->HOST_CTRL = USBHS_SUSPENDM;

        USBHSD->CONTROL = 0;
#if DEF_USBD_SPEED == DEF_USBD_SPEED_HIGH
        USBHSD->CONTROL   = USBHS_DMA_EN | USBHS_INT_BUSY_EN | USBHS_HIGH_SPEED;
#elif DEF_USBD_SPEED == DEF_USBD_SPEED_FULL
        USBHSD->CONTROL   = USBHS_DMA_EN | USBHS_INT_BUSY_EN | USBHS_FULL_SPEED;
#elif DEF_USBD_SPEED == DEF_USBD_SPEED_LOW
        USBHSD->CONTROL   = USBHS_DMA_EN | USBHS_INT_BUSY_EN | USBHS_LOW_SPEED;
#endif

        USBHSD->INT_EN    = 0;
        USBHSD->INT_EN    = USBHS_SETUP_ACT_EN | USBHS_TRANSFER_EN | USBHS_DETECT_EN | USBHS_SUSPEND_EN;

        /* ALL endpoint enable */
        USBHSD->ENDP_CONFIG = 0xffffffff;

        /* USB2.0高速设备端点初始化 */
        USBHS_Device_Endp_Init( );
        Delay_Us(10);

        /* 使能USB连接 */
        USBHSD->CONTROL |= USBHS_DEV_PU_EN;
    }
    else
    {
        USBHSD->CONTROL &= ~USBHS_DEV_PU_EN;
        USBHSD->CONTROL |= USBHS_ALL_CLR | USBHS_FORCE_RST;
    }
}



/*********************************************************************
 * @fn      USBHS_Device_SetAddress
 *
 * @brief   USB2.0高速设备设置设备地址
 *
 * @return  none
 */
void USBHS_Device_SetAddress( UINT32 address )
{
    USBHSD->DEV_AD = 0;
    USBHSD->DEV_AD = address & 0xff;
}

/* 从ADC环形缓冲取下一包并装入EP3 IN(麦克风)；暂无数据时发静音 */
static void Mic_LoadNextPacket( void )
{
    UINT16 pkt_bytes = Audio_In_Packet_Size();
    UINT16 nom_frames, frames, bytes_need, got;
    UINT32 avail_bytes;

    if( pkt_bytes == 0U ) pkt_bytes = 8U;
    if( pkt_bytes > EP3_PACKET_SIZE ) pkt_bytes = EP3_PACKET_SIZE;
    nom_frames = (UINT16)( pkt_bytes >> 3 );
    if( nom_frames == 0U ) nom_frames = 1U;

    avail_bytes = I2S_Adc_GetAvailBytes( );
    if( Mic_Warmup )
    {
        Mic_Warmup--;
    }
    else
    {
        /* 仅统计稳态IN事件时刻的环占用峰值(排除启动建立与停流堆积) */
        UINT16 occ = (UINT16)( ( avail_bytes + pkt_bytes - 1U ) / pkt_bytes );
        if( occ > Dbg_AdcCountMax ) Dbg_AdcCountMax = occ;
    }

    /* 异步IN时钟漂移吸收：环形缓冲稳定在约10~14包之间；
     * 水位偏高时偶发多发1个立体声帧(包长+8字节)，偏低时偶发少发1帧，
     * 长期平均采样率跟随ADC时钟，不丢整包、不断流。 */
    frames = nom_frames;
    if( avail_bytes > (UINT32)pkt_bytes * 14U )
    {
        frames = (UINT16)( nom_frames + 1U );
        if( Mic_Warmup == 0U ) Dbg_MicPlus++;
    }
    else if( avail_bytes < (UINT32)pkt_bytes * 10U && nom_frames > 1U )
    {
        frames = (UINT16)( nom_frames - 1U );
        if( Mic_Warmup == 0U ) Dbg_MicMinus++;
    }
    if( frames > (UINT16)( sizeof( EP3_Tx_Zero ) >> 3 ) )
    {
        frames = (UINT16)( sizeof( EP3_Tx_Zero ) >> 3 );
    }

    bytes_need = (UINT16)( frames << 3 );           /* 每立体声帧8字节 */
    got = I2S_Adc_ReadBytes( EP3_Tx_Zero, bytes_need );

    if( got < bytes_need )
    {
        /* 仅启动瞬间或极端欠载才补零 */
        Dbg_MicZero++;
        memset( EP3_Tx_Zero + got, 0, (UINT16)( bytes_need - got ) );
    }

    __sync_synchronize();
    USBHSD->UEP3_TX_DMA = (UINT32)(UINT8 *)EP3_Tx_Zero;
    USBHSD->UEP3_TX_LEN = bytes_need;
    __sync_synchronize();
    USBHSD->UEP3_TX_CTRL = USBHS_EP_T_TOG_0;
}

/* 计算异步播放反馈值(16.16，单位: 样点/微帧)：
 * 标称 = 当前采样率/8000；按播放环水位偏差做比例伺服，
 * 水位偏高(主机偏快)则减小反馈值，水位偏低则增大反馈值。
 * 增益约128 LSB/样点误差(时间常数约512微帧=64ms)，限幅±0.78% */
static INT32 Feedback_Calc( void )
{
    UINT32 pkt_samples = (UINT32)Audio_Out_Packet_Size() >> 3;
    INT32  nominal_q16 = (INT32)( pkt_samples << 16 );
    INT32  err_q8;
    INT32  delta_q16;
    INT32  max_delta;

    if( pkt_samples == 0 )
    {
        return 0;
    }
    err_q8    = EP3_AvailFiltQ8 - (INT32)( TX_TARGET_SAMPLES << 8 );
    delta_q16 = -( err_q8 >> 1 );               /* -err_sample * 128 */
    max_delta = nominal_q16 >> 7;               /* ±0.78% */
    if( delta_q16 > max_delta )
    {
        delta_q16 = max_delta;
    }
    else if( delta_q16 < -max_delta )
    {
        delta_q16 = -max_delta;
    }
    return nominal_q16 + delta_q16;
}

/* 更新4字节反馈缓冲并重装EP2 IN(主机每微帧轮询反馈端点) */
static void Feedback_LoadNext( void )
{
    INT32 fb = Feedback_Calc();

    EP2_Fb_Databuf[ 0 ] = (UINT8)( (UINT32)fb );
    EP2_Fb_Databuf[ 1 ] = (UINT8)( (UINT32)fb >> 8 );
    EP2_Fb_Databuf[ 2 ] = (UINT8)( (UINT32)fb >> 16 );
    EP2_Fb_Databuf[ 3 ] = (UINT8)( (UINT32)fb >> 24 );

    Dbg_FbVal = fb;
    if( fb < Dbg_FbMin ) Dbg_FbMin = fb;
    if( fb > Dbg_FbMax ) Dbg_FbMax = fb;

    USBHSD->UEP2_TX_DMA  = (UINT32)(UINT8 *)EP2_Fb_Databuf;
    USBHSD->UEP2_TX_LEN  = 4;
    USBHSD->UEP2_TX_CTRL = USBHS_EP_T_TOG_0;
}

void USBHS_IRQHandler( void )
{
    UINT32 end_num;
    UINT32 rx_token;
    UINT32 int_st;
    UINT16 rx_len = 0;
    UINT16 len = 0x00;
    UINT8  errflag = 0x00;
    UINT8  chtype;
    USBHS_Int_Flag = USBHSD->INT_FG;
    if( USBHS_Int_Flag & USBHS_TRANSFER_FLAG )
    {
        UINT8 evt_cnt = 0;

        /* 等时传输无事件队列，INT_ST/RX_LEN会被后续等时完成覆盖。
         * 本中断已设为最高优先级；进入后立即锁存INT_ST/RX_LEN，处理完一个事件后
         * 若INT_ST已被新事件刷新则继续处理，全部处理完再清传输标志 */
        for( ;; )
        {
            int_st   = USBHSD->INT_ST;
            rx_len   = USBHSD->RX_LEN;
            end_num  = int_st & MASK_UIS_ENDP;
            rx_token = ( ( int_st & MASK_UIS_TOKEN ) >> 4 ) & 0x03;

            /* 等时事件在锁存状态后立即清传输标志：INT_BUSY会在该标志置位期间
             * 自动NAK非等时端点，等时完成每微帧到来会让EP0控制传输被长期饿死 */
            if( ( end_num == 3 ) || ( end_num == 2 ) )
            {
                USBHSD->INT_FG = USBHS_TRANSFER_FLAG;
            }

        if( end_num == 0 )
        {
            /* 端点0处理 */
            if( rx_token == PID_IN )
            {
                /* 端点0上传成功中断 */
                switch( USBHS_Dev_SetupReqCode )
                {
                    case USB_GET_DESCRIPTOR:
                        len = USBHS_Dev_SetupReqLen >= DEF_USBD_UEP0_SIZE ? DEF_USBD_UEP0_SIZE : USBHS_Dev_SetupReqLen;
                        memcpy( EP0_Databuf, pDescr, len );
                        USBHS_Dev_SetupReqLen -= len;
                        pDescr += len;
                        USBHS_Dev_Endp0_Tog ^= 1;
                        USBHSD->UEP0_TX_LEN  = len;
                        USBHSD->UEP0_TX_CTRL =  USBHS_EP_T_RES_ACK | ( USBHS_Dev_Endp0_Tog ? USBHS_EP_T_TOG_0 : USBHS_EP_T_TOG_1 );
                        break;

                    case 0x02:
                        len = USBHS_Dev_SetupReqLen >= DEF_USBD_UEP0_SIZE ? DEF_USBD_UEP0_SIZE : USBHS_Dev_SetupReqLen;
                        memcpy( EP0_Databuf, pDescr, len );
                        USBHS_Dev_SetupReqLen -= len;
                        pDescr += len;
                        USBHS_Dev_Endp0_Tog ^= 1;
                        USBHSD->UEP0_TX_LEN  = len;
                        USBHSD->UEP0_TX_CTRL =  USBHS_EP_T_RES_ACK | ( USBHS_Dev_Endp0_Tog ? USBHS_EP_T_TOG_0 : USBHS_EP_T_TOG_1 );
                        break;

                    case USB_SET_ADDRESS:
                        USBHS_Device_SetAddress( USBHS_Dev_Address );
                        USBHSD->UEP0_TX_LEN = 0;
                        USBHSD->UEP0_TX_CTRL = 0;
                        USBHSD->UEP0_RX_CTRL = 0;
                        break;

                    default:
                        /* 状态阶段完成中断或者是强制上传0长度数据包结束控制传输 */
                        USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_1;
                        pDescr = NULL;
                        break;
                }
            }
            else if( rx_token == PID_OUT )
            {
                /* 采样率 SET_CUR 的4字节OUT数据已接收，按目标时钟源解析并切换 */
                if( Audio_FreqSetFlag )
                {
                    UINT32 freq;
                    UINT8  clk;
                    UINT8  idx;
                    Audio_FreqSetFlag = 0;
                    clk = Audio_FreqSetClock;
                    Audio_FreqSetClock = 0;
                    freq = (UINT32)EP0_Databuf[ 0 ]
                         | ( (UINT32)EP0_Databuf[ 1 ] << 8 )
                         | ( (UINT32)EP0_Databuf[ 2 ] << 16 )
                         | ( (UINT32)EP0_Databuf[ 3 ] << 24 );
                    idx = Audio_Freq_ToIndex( freq );

                    if( clk == 1U && idx != 0xFFU &&
                        idx >= Audio_Cfg.out_min && idx <= Audio_Cfg.out_max &&
                        freq != Audio_OutFreq )
                    {
                        Audio_OutFreq = freq;
                        __disable_irq();
                        Audio_Play_ResetBuffers();
                        __enable_irq();
                        Audio_OutReinitFlag = 1U;
                        if( Audio_ItfAlt[ 0 ] == 1 )
                        {
                            Feedback_LoadNext( );
                        }
                    }
                    else if( clk == 2U && idx != 0xFFU &&
                             idx >= Audio_Cfg.in_min && idx <= Audio_Cfg.in_max &&
                             freq != Audio_InFreq )
                    {
                        Audio_InFreq = freq;
                        Audio_InReinitFlag = 1U;
                        Mic_ResetStreamState( );
                        if( Audio_ItfAlt[ 1 ] == 1 )
                        {
                            Mic_LoadNextPacket( );
                        }
                        else
                        {
                            USBHSD->UEP3_TX_LEN  = 0;
                            USBHSD->UEP3_TX_CTRL = USBHS_EP_T_RES_NAK;
                        }
                    }
                }
                else if( Audio_CtlSetFlag )
                {
                    UINT8 ctl_type = Audio_CtlSetFlag;
                    UINT8 ctl_out  = Audio_CtlSetOut;
                    Audio_CtlSetFlag = 0;
                    Audio_CtlSetOut  = 0;
                    if( ctl_type == 2U ) /* MUTE */
                    {
                        UINT8 m = ( EP0_Databuf[ 0 ] != 0U ) ? 1U : 0U;
                        if( ctl_out ) Audio_OutMute = m;
                        else          Audio_InMute  = m;
                    }
                    else if( ctl_type == 1U ) /* VOLUME */
                    {
                        INT16 raw = (INT16)( (UINT16)EP0_Databuf[ 0 ] | ( (UINT16)EP0_Databuf[ 1 ] << 8 ) );
                        if( raw > 0 ) raw = 0;
                        if( raw < -15360 ) raw = -15360;
                        if( ctl_out )
                        {
                            Audio_OutVolRaw  = raw;
                            Audio_OutGainQ15 = Audio_VolumeToGain( raw );
                        }
                        else
                        {
                            Audio_InVolRaw  = raw;
                            Audio_InGainQ15 = Audio_VolumeToGain( raw );
                        }
                    }
                }
                else if( Hid_SetReportFlag )
                {
                    Hid_SetReportFlag = 0;
                    Audio_Cfg_SetReport( (const UINT8 *)EP0_Databuf );
                }
                USBHSD->UEP0_TX_LEN  = 0;
                USBHSD->UEP0_TX_CTRL = USBHS_EP_T_RES_ACK | USBHS_EP_T_TOG_1;
            }
        }
        else if( end_num == 3 )
        {
            if( rx_token == PID_IN )
            {
                /* 端点3 IN(麦克风回传)发送完成：由IN完成事件驱动装载下一包数据，
                 * 不再使用SOF中断(避免SOF/OUT/IN事件竞争导致OUT丢包) */
                Dbg_InEvt++;
                Audio_RecSinceInPkts = 0;
                {
                    /* 用FRAME_NO间隔统计IN完成是否漏事件(正常每微帧1次) */
                    UINT16 fr  = USBHSD->FRAME_NO & 0x7FFU;
                    if( Dbg_InFrValid )
                    {
                        UINT16 gap = (UINT16)( ( fr - Dbg_LastInFr ) & 0x7FFU );
                        if( gap > 1U )
                        {
                            Dbg_InGapCnt++;
                            Dbg_InGapSum += (UINT32)( gap - 1U );
                            if( gap > Dbg_InGapMax )
                            {
                                Dbg_InGapMax = gap;
                            }
                        }
                    }
                    Dbg_LastInFr = fr;
                    Dbg_InFrValid = 1;
                }
                if( Audio_ItfAlt[ 1 ] == 1 )
                {
                    Mic_LoadNextPacket( );
                }
            }
            else if( rx_token == PID_OUT )
            {
                /* 异步OUT包长可变；处理完IN事件后INT_ST可能回落为OUT且RX_LEN=0，属无效状态，忽略 */
                if( rx_len != 0 )
                {
                UINT16 use_len = rx_len;
                Dbg_OutEvt++;
                Dbg_OutBytes += (UINT32)rx_len;
                if( rx_len < Dbg_OutLenMin ) Dbg_OutLenMin = rx_len;
                if( rx_len > Dbg_OutLenMax ) Dbg_OutLenMax = rx_len;
                {
                    /* 用FRAME_NO间隔统计OUT完成是否漏事件(正常每微帧1次) */
                    UINT16 fr  = USBHSD->FRAME_NO & 0x7FFU;
                    if( Dbg_OutFrValid )
                    {
                        UINT16 gap = (UINT16)( ( fr - Dbg_LastOutFr ) & 0x7FFU );
                        if( gap > 1U )
                        {
                            Dbg_OutGapCnt++;
                            Dbg_OutGapSum += (UINT32)( gap - 1U );
                            if( gap > Dbg_OutGapMax )
                            {
                                Dbg_OutGapMax = gap;
                            }
                        }
                    }
                    Dbg_LastOutFr = fr;
                    Dbg_OutFrValid = 1;
                }
                if( ( ( rx_len & 7U ) != 0U ) || ( rx_len > EP3_OUT_BUF_SIZE ) )
                {
                    Dbg_OutLenBad++;
                    if( rx_len < Dbg_BadLenMin ) Dbg_BadLenMin = rx_len;
                    if( rx_len > Dbg_BadLenMax ) Dbg_BadLenMax = rx_len;
                    Dbg_BadLenLast = rx_len;
                }
                if( use_len > EP3_OUT_BUF_SIZE )
                {
                    use_len = EP3_OUT_BUF_SIZE;
                }
                EP3_Out_Cur = 0;
                Audio_Play_Push( EP3_Out_Temp, use_len );
                }
            }
        }
        else if( end_num == 2 )
        {
            if( rx_token == PID_IN )
            {
                /* 端点2 IN(播放反馈)发送完成：装载下一包反馈值 */
                Dbg_FbEvt++;
                if( Audio_ItfAlt[ 0 ] == 1 )
                {
                    Feedback_LoadNext( );
                }
            }
        }

            evt_cnt++;
            if( evt_cnt >= 8U )
            {
                break;
            }
            if( ( USBHSD->INT_ST & ( MASK_UIS_ENDP | MASK_UIS_TOKEN ) ) ==
                ( int_st & ( MASK_UIS_ENDP | MASK_UIS_TOKEN ) ) )
            {
                break;                          /* 处理期间没有新事件到达(只比较端点+token) */
            }
        }

        USBHSD->INT_FG = USBHS_TRANSFER_FLAG;
    }
    else if( USBHS_Int_Flag & USBHS_SETUP_FLAG )
    {
     /* SETUP包处理 */
     USBHS_Dev_SetupReqLen = pMySetupReqPak->wLength;
     USBHS_Dev_SetupReqCode = pMySetupReqPak->bRequest;
     chtype = pMySetupReqPak->bRequestType;
     len = 0x00;
     errflag = 0x00;
     Audio_FreqSetFlag = 0;
     Audio_FreqSetClock = 0;
     Audio_CtlSetFlag = 0;
     Audio_CtlSetOut = 0;
     Hid_SetReportFlag = 0;
     Hid_DataInEP0 = 0;

     /* 判断当前是标准请求还是其他请求 */
     if( ( pMySetupReqPak->bRequestType & USB_REQ_TYP_MASK ) != USB_REQ_TYP_STANDARD )
     {
         /* 其它请求,如类请求,产商请求等 */
         if( pMySetupReqPak->bRequestType & 0x40 )
         {
             /* 厂商请求 */
             switch( USBHS_Dev_SetupReqCode )
             {
                 default:
                     errflag = 0xFF;/* 操作失败 */
                     break;
             }
         }
         else if( ( pMySetupReqPak->bRequestType & USB_REQ_TYP_MASK ) == USB_REQ_TYP_CLASS )
         {
             /* USB Audio 2.0 类请求: bRequest 0x01=CUR, 0x02=RANGE; 方向由 bRequestType 的0x80位区分 */
             UINT8  cs     = (UINT8)( pMySetupReqPak->wValue >> 8 );   /* Control Selector */
             UINT8  entity = (UINT8)( pMySetupReqPak->wIndex >> 8 );   /* Entity ID */
             UINT8  req    = pMySetupReqPak->bRequest;
             UINT8  is_get = ( pMySetupReqPak->bRequestType & USB_REQ_TYP_IN ) ? 1 : 0;

             if( ( pMySetupReqPak->wIndex & 0xFFU ) == 0x03U )
             {
                 /* HID 配置接口(接口3)类请求 */
                 UINT8 rtype = (UINT8)( pMySetupReqPak->wValue >> 8 );
                 if( req == 0x09U && !is_get ) /* SET_REPORT */
                 {
                     if( rtype == 0x03U && pMySetupReqPak->wLength > 0 &&
                         pMySetupReqPak->wLength <= AUDIO_CFG_REPORT_SIZE )
                     {
                         Hid_SetReportFlag = 1;
                         USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_1;
                         pDescr = EP0_Databuf;
                         len = 0;
                     }
                     else
                     {
                         errflag = 0xFF;
                     }
                 }
                 else if( req == 0x01U && is_get ) /* GET_REPORT */
                 {
                     if( rtype == 0x03U )
                     {
                         Audio_Cfg_GetReport( EP0_Databuf );
                         Hid_DataInEP0 = 1;
                         pDescr = EP0_Databuf;
                         len = AUDIO_CFG_REPORT_SIZE;
                     }
                     else
                     {
                         errflag = 0xFF;
                     }
                 }
                 else if( req == 0x0AU && !is_get ) /* SET_IDLE */
                 {
                     pDescr = EP0_Databuf;
                     len = 0;
                 }
                 else if( req == 0x02U && is_get ) /* GET_IDLE */
                 {
                     static UINT8 hid_idle = 0;
                     pDescr = &hid_idle;
                     len = 1;
                 }
                 else if( req == 0x03U && is_get ) /* GET_PROTOCOL */
                 {
                     static UINT8 hid_proto = 0;
                     pDescr = &hid_proto;
                     len = 1;
                 }
                 else if( req == 0x0BU && !is_get ) /* SET_PROTOCOL */
                 {
                     pDescr = EP0_Databuf;
                     len = 0;
                 }
                 else
                 {
                     errflag = 0xFF;
                 }
             }
             else if( entity == AUDIO_OUT_CLOCK_ID || entity == AUDIO_IN_CLOCK_ID )
             {
                 /* 两个独立时钟源：各自采样率/允许范围 48K~384K */
                 UINT8 is_out = ( entity == AUDIO_OUT_CLOCK_ID ) ? 1U : 0U;
                 UINT32 cur_freq = is_out ? Audio_OutFreq : Audio_InFreq;
                 UINT8 min_i = is_out ? Audio_Cfg.out_min : Audio_Cfg.in_min;
                 UINT8 max_i = is_out ? Audio_Cfg.out_max : Audio_Cfg.in_max;

                 if( cs == 0x01U ) /* SAM_FREQ */
                 {
                     if( is_get && req == 0x01U ) /* GET_CUR */
                     {
                         static UINT8 freq_cur[ 4 ];
                         freq_cur[ 0 ] = (UINT8)( cur_freq );
                         freq_cur[ 1 ] = (UINT8)( cur_freq >> 8 );
                         freq_cur[ 2 ] = (UINT8)( cur_freq >> 16 );
                         freq_cur[ 3 ] = (UINT8)( cur_freq >> 24 );
                         pDescr = freq_cur;
                         len = sizeof( freq_cur );
                     }
                     else if( is_get && req == 0x02U ) /* GET_RANGE: 按配置范围返回 */
                     {
                         static UINT8 freq_range[ 2U + 12U * 4U ];
                         UINT8 n, k;
                         if( min_i > max_i ) { min_i = 0; max_i = 3; }
                         n = (UINT8)( max_i - min_i + 1U );
                         freq_range[ 0 ] = n;
                         freq_range[ 1 ] = 0;
                         for( k = 0; k < n; k++ )
                         {
                             UINT32 f = Audio_FreqTable[ min_i + k ];
                             UINT8 *q = &freq_range[ 2U + 12U * k ];
                             q[ 0 ] = (UINT8)f; q[ 1 ] = (UINT8)( f >> 8 );
                             q[ 2 ] = (UINT8)( f >> 16 ); q[ 3 ] = (UINT8)( f >> 24 );
                             q[ 4 ] = q[ 0 ]; q[ 5 ] = q[ 1 ];
                             q[ 6 ] = q[ 2 ]; q[ 7 ] = q[ 3 ];
                             q[ 8 ] = 0; q[ 9 ] = 0; q[ 10 ] = 0; q[ 11 ] = 0;
                         }
                         pDescr = freq_range;
                         len = (UINT16)( 2U + 12U * n );
                     }
                     else if( !is_get && req == 0x01U ) /* SET_CUR: 数据阶段解析采样率 */
                     {
                         if( pMySetupReqPak->wLength >= 4 )
                         {
                             Audio_FreqSetFlag = 1;
                             Audio_FreqSetClock = is_out ? 1U : 2U;
                             USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_1;
                         }
                         pDescr = EP0_Databuf;
                         len = 0;
                     }
                     else
                     {
                         errflag = 0xFF;
                     }
                 }
                 else if( cs == 0x02U ) /* CLOCK_VALID */
                 {
                     if( is_get && req == 0x01U )
                     {
                         static UINT8 clk_valid[ 1 ] = { 0x01 };
                         pDescr = clk_valid;
                         len = sizeof( clk_valid );
                     }
                     else if( !is_get && req == 0x01U )
                     {
                         USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_1;
                         pDescr = EP0_Databuf;
                         len = 0;
                     }
                     else
                     {
                         errflag = 0xFF;
                     }
                 }
                 else
                 {
                     errflag = 0xFF;
                 }
             }
             else if( entity == AUDIO_HEADSET_FEATURE_UNIT_ID || entity == AUDIO_MICPHONE_FEATURE_UNIT_ID )
             {
                 /* 播放(ID2)/麦克风(ID5) Feature Unit: 静音与音量均实际作用到音频数据 */
                 UINT8 is_out_fu = ( entity == AUDIO_HEADSET_FEATURE_UNIT_ID ) ? 1U : 0U;
                 if( cs == 0x01 ) /* MUTE */
                 {
                     if( is_get && req == 0x01 ) /* GET_CUR */
                     {
                         pDescr = is_out_fu ? (const UINT8 *)&Audio_OutMute : (const UINT8 *)&Audio_InMute;
                         len = 1;
                     }
                     else if( !is_get && req == 0x01 ) /* SET_CUR: 1字节数据阶段解析 */
                     {
                         if( pMySetupReqPak->wLength >= 1 )
                         {
                             Audio_CtlSetFlag = 2;
                             Audio_CtlSetOut = is_out_fu;
                             USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_1;
                         }
                         pDescr = EP0_Databuf;
                         len = 0;
                     }
                     else
                     {
                         errflag = 0xFF;
                     }
                 }
                 else if( cs == 0x02 ) /* VOLUME */
                 {
                     if( is_get && req == 0x01 ) /* GET_CUR */
                     {
                         pDescr = is_out_fu ? (const UINT8 *)&Audio_OutVolRaw : (const UINT8 *)&Audio_InVolRaw;
                         len = 2;
                     }
                     else if( is_get && req == 0x02 ) /* GET_RANGE: -60dB~0dB, 1dB步进 */
                     {
                         static UINT8 vol_range[ 8 ] =
                         {
                             0x01, 0x00,     /* wNumSubRanges = 1 */
                             0x00, 0xC4,     /* MIN = -60dB (0xC400) */
                             0x00, 0x00,     /* MAX = 0dB */
                             0x00, 0x01      /* RES = 1dB (0x0100) */
                         };
                         pDescr = vol_range;
                         len = sizeof( vol_range );
                     }
                     else if( !is_get && req == 0x01 ) /* SET_CUR: 2字节数据阶段解析 */
                     {
                         if( pMySetupReqPak->wLength >= 2 )
                         {
                             Audio_CtlSetFlag = 1;
                             Audio_CtlSetOut = is_out_fu;
                             USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_1;
                         }
                         pDescr = EP0_Databuf;
                         len = 0;
                     }
                     else
                     {
                         errflag = 0xFF;
                     }
                 }
                 else
                 {
                     errflag = 0xFF;
                 }
             }
             else
             {
                 errflag = 0xFF;
             }
         }

         /* 判断是否可以正常处理 */
         if( errflag != 0xFF )
         {
             if( USBHS_Dev_SetupReqLen > len )
             {
                 USBHS_Dev_SetupReqLen = len;
             }
             len = ( USBHS_Dev_SetupReqLen >= DEF_USBD_UEP0_SIZE ) ? DEF_USBD_UEP0_SIZE : USBHS_Dev_SetupReqLen;
             if( Hid_DataInEP0 == 0U )
             {
                 memcpy( EP0_Databuf, pDescr, len );
             }
             Hid_DataInEP0 = 0;
             pDescr += len;
         }
     }
     else
     {
         /* 处理标准USB请求包 */
         switch( USBHS_Dev_SetupReqCode )
         {
             case USB_GET_DESCRIPTOR:
             {
                 switch( ( ( pMySetupReqPak->wValue ) >> 8 ) )
                 {
                     case USB_DESCR_TYP_DEVICE:
                         /* 获取设备描述符(动态序列号,用于配置范围变化时重建Windows端点) */
                         pDescr = ActiveDevDescr;
                         len = ActiveDevDescr[ 0 ];
                         break;

                     case USB_DESCR_TYP_CONFIG:
                         /* 获取配置描述符 */
#if DEF_USBD_SPEED == DEF_USBD_SPEED_HIGH
                         pDescr = Audio_Cfg_GetCfgDesc( &len );
#elif DEF_USBD_SPEED == DEF_USBD_SPEED_FULL
                         pDescr = MyCfgDescr_FS;
                         len = sizeof( MyCfgDescr_FS );
#elif DEF_USBD_SPEED == DEF_USBD_SPEED_LOW
                         pDescr = MyCfgDescr_LS;
                         len = sizeof( MyCfgDescr_LS );
#endif
                         break;

                     case USB_DESCR_TYP_STRING:
                         /* 获取字符串描述符 */
                         switch( ( pMySetupReqPak->wValue ) & 0xff )
                         {
                             case 0:
                                 /* 语言字符串描述符 */
                                 pDescr = MyLangDescr;
                                 len = MyLangDescr[ 0 ];
                                 break;

                             case 1:
                                 /* USB产商字符串描述符 */
                                 pDescr = MyManuInfo;
                                 len = sizeof( MyManuInfo );
                                 break;

                             case 2:
                                 /* USB产品字符串描述符 */
                                 pDescr = MyProdInfo;
                                 len = sizeof( MyProdInfo );
                                 break;

                             case 3:
                                 /* USB序列号字符串描述符(动态: C307+采样率范围索引) */
                                 pDescr = ActiveSerDescr;
                                 len = ActiveSerDescr[ 0 ];
                                 break;

                             default:
                                 errflag = 0xFF;
                                 break;
                         }
                         break;

                     case USB_DESCR_TYP_REPORT:
                         /* HID报告描述符 */
                         pDescr = MyHidReportDesc;
                         len = sizeof( MyHidReportDesc );
                         break;

                     case USB_DESCR_TYP_QUALIF:
                         /* 设备限定描述符 */
                         pDescr = ( PUINT8 )&MyUSBQUADesc[ 0 ];
                         len = sizeof( MyUSBQUADesc );
                         break;

                     case USB_DESCR_TYP_SPEED:
                         /* 其他速度配置描述符 */
                         if( USBHS_Dev_Speed == 0x01 )
                         {
                             /* 高速模式 */
                             memcpy( &TAB_USB_HS_OSC_DESC[ 2 ], &MyCfgDescr_FS[ 2 ], sizeof( MyCfgDescr_FS ) - 2 );
                             pDescr = ( PUINT8 )&TAB_USB_HS_OSC_DESC[ 0 ];
                             len = sizeof( TAB_USB_HS_OSC_DESC );
                         }
                         else if( USBHS_Dev_Speed == 0x00 )
                         {
                             /* 全速模式 */
                             memcpy( &TAB_USB_FS_OSC_DESC[ 2 ], &MyCfgDescr_HS[ 2 ], sizeof( MyCfgDescr_HS ) - 2 );
                             pDescr = ( PUINT8 )&TAB_USB_FS_OSC_DESC[ 0 ];
                             len = sizeof( TAB_USB_FS_OSC_DESC );
                         }
                         else
                         {
                             errflag = 0xFF;
                         }
                         break;

                     case USB_DESCR_TYP_BOS:
                         /* BOS描述符 */
                         /* USB2.0设备不支持BOS描述符 */
                         errflag = 0xFF;
                         break;
                     default :
                         errflag = 0xFF;
                         break;
                 }

                 /* 判断是否可以正常处理 */
                 if( errflag != 0xFF )
                 {
                     if( USBHS_Dev_SetupReqLen > len )
                     {
                         USBHS_Dev_SetupReqLen = len;
                     }
                     len = ( USBHS_Dev_SetupReqLen >= DEF_USBD_UEP0_SIZE ) ? DEF_USBD_UEP0_SIZE : USBHS_Dev_SetupReqLen;
                     memcpy( EP0_Databuf, pDescr, len );
                     pDescr += len;
                 }
             }
             break;

             case USB_SET_ADDRESS:
                 /* 设置地址 */
                 USBHS_Dev_Address = ( pMySetupReqPak->wValue )& 0xff;
                 break;

             case USB_GET_CONFIGURATION:
                 /* 获取配置值 */
                 EP0_Databuf[ 0 ] = USBHS_Dev_Config;
                 if( USBHS_Dev_SetupReqLen > 1 )
                 {
                     USBHS_Dev_SetupReqLen = 1;
                 }
                 break;

             case USB_SET_CONFIGURATION:
                 /* 设置配置值 */
                 USBHS_Dev_Config = ( pMySetupReqPak->wValue ) & 0xff;
                 USBHS_Dev_EnumStatus = 0x01;
                 break;

             case USB_CLEAR_FEATURE:
                 /* 清除特性 */
                 if( ( pMySetupReqPak->bRequestType & USB_REQ_RECIP_MASK ) == USB_REQ_RECIP_ENDP )
                 {
                     /* 清除端点 */
                     switch( ( pMySetupReqPak->wIndex ) & 0xff )/* wIndexL */
                     {
                         case 0x82:
                             /* SET Endp2 Tx to USBHS_EP_T_RES_NAK;USBHS_EP_T_TOG_0;len = 0 */
                             USBHSD->UEP2_TX_LEN = 0;
                             USBHSD->UEP2_TX_CTRL = USBHS_EP_T_RES_NAK | USBHS_EP_T_TOG_0;
                             break;

                         case 0x02:
                             /* SET Endp2 Rx to USBHS_EP_R_RES_ACK;USBHS_EP_R_TOG_0 */
                             USBHSD->UEP2_TX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_0;
                             break;

                         case 0x81:
                             /* SET Endp1 Tx to USBHS_EP_T_RES_NAK;USBHS_EP_T_TOG_0;len = 0 */
                             USBHSD->UEP1_TX_LEN = 0;
                             USBHSD->UEP1_TX_CTRL = USBHS_EP_T_RES_NAK | USBHS_EP_T_TOG_0;
                             break;

                         case 0x01:
                             /* SET Endp1 Rx to USBHS_EP_R_RES_NAK;USBHS_EP_R_TOG_0 */
                             USBHSD->UEP1_RX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_0;
                             break;

                         default:
                             errflag = 0xFF;
                             break;
                     }
                 }
                 else if( ( pMySetupReqPak->bRequestType & USB_REQ_RECIP_MASK ) == USB_REQ_RECIP_DEVICE )
                 {
                     if( ( ( pMySetupReqPak->wValue ) & 0xff ) == 1 )/* wIndexL */
                     {
                         USBHS_Dev_SleepStatus &= ~0x01;
                     }
                 }
                 else
                 {
                     errflag = 0xFF;
                 }
                 break;

             case USB_SET_FEATURE:
                 /* 设置特性 */
                 if( ( pMySetupReqPak->bRequestType & 0x1F ) == 0x00 )
                 {
                     /* 设置设备 */
                     if( pMySetupReqPak->wValue == 0x01 )
                     {
                         if( MyCfgDescr_HS[ 7 ] & 0x20 )
                         {
                             /* 设置唤醒使能标志 */
                             USBHS_Dev_SleepStatus = 0x01;
                         }
                         else
                         {
                             errflag = 0xFF;
                         }
                     }
                     else
                     {
                         errflag = 0xFF;
                     }
                 }
                 else if( ( pMySetupReqPak->bRequestType & 0x1F ) == 0x02 )
                 {
                     /* 设置端点 */
                     if( pMySetupReqPak->wValue == 0x00 )
                     {
                         /* 设置指定端点STALL */
                         switch( ( pMySetupReqPak->wIndex ) & 0xff )
                         {
                             case 0x83:
                                 /* 设置端点3 IN STALL */
                                 USBHSD->UEP3_TX_CTRL = ( USBHSD->UEP3_TX_CTRL & ~USBHS_EP_T_RES_MASK ) | USBHS_EP_T_RES_STALL;
                                 break;

                             case 0x03:
                                 /* 设置端点3 OUT Stall */
                                 USBHSD->UEP3_RX_CTRL = ( USBHSD->UEP3_RX_CTRL & ~USBHS_EP_R_RES_MASK ) | USBHS_EP_R_RES_STALL;
                                 break;

                             default:
                                 errflag = 0xFF;
                                 break;
                         }
                     }
                     else
                     {
                         errflag = 0xFF;
                     }
                 }
                 else
                 {
                     errflag = 0xFF;
                 }
                 break;

             case USB_GET_INTERFACE:
                 if( ( pMySetupReqPak->wIndex & 0xFF ) == 0x01 )
                 {
                     EP0_Databuf[ 0 ] = Audio_ItfAlt[ 0 ];
                 }
                 else if( ( pMySetupReqPak->wIndex & 0xFF ) == 0x02 )
                 {
                     EP0_Databuf[ 0 ] = Audio_ItfAlt[ 1 ];
                 }
                 else
                 {
                     EP0_Databuf[ 0 ] = 0x00;
                 }
                 if( USBHS_Dev_SetupReqLen > 1 )
                 {
                     USBHS_Dev_SetupReqLen = 1;
                 }
                 break;

             case USB_SET_INTERFACE:
             {
                 UINT8 itf = (UINT8)( pMySetupReqPak->wIndex & 0xFF );
                 UINT8 alt = (UINT8)( pMySetupReqPak->wValue & 0xFF );

                 if( itf == 0x01 ) /* 接口1:播放OUT + 反馈IN */
                 {
                     Audio_ItfAlt[ 0 ] = alt;
                     /* 切换备用设置时复位播放环形缓冲，避免残留旧数据 */
                     __disable_irq();
                     Audio_Play_ResetBuffers();
                     USBHSD->UEP3_RX_CTRL = USBHS_EP_R_TOG_0;
                     __enable_irq();

                     if( alt == 1 )
                     {
                         /* 播放流启动：装入首包反馈值(标称)，之后由EP2 IN完成事件续包 */
                         Feedback_LoadNext( );
                     }
                     else
                     {
                         USBHSD->UEP2_TX_LEN  = 0;
                         USBHSD->UEP2_TX_CTRL = USBHS_EP_T_RES_NAK;
                     }
                 }
                 else if( itf == 0x02 ) /* 接口2:麦克风IN */
                 {
                     Audio_ItfAlt[ 1 ] = alt;
                     if( alt == 1 )
                     {
                         Audio_RecActive = 1;
                         Audio_RecSinceInPkts = 0xFFFFU;
                         Mic_ResetStreamState( );
                         Dbg_MicPlus = 0;
                         Dbg_MicMinus = 0;
                         Dbg_MicZero = 0;
                         Mic_LoadNextPacket( );
                     }
                     else
                     {
                         Audio_RecActive = 0;
                         Mic_ResetStreamState( );
                         USBHSD->UEP3_TX_LEN = 0;
                         USBHSD->UEP3_TX_CTRL = USBHS_EP_T_RES_NAK;
                     }
                 }
                 break;
             }

             case USB_GET_STATUS:
                 /* 根据当前端点实际状态进行应答 */
                 EP0_Databuf[ 0 ] = 0x00;
                 EP0_Databuf[ 1 ] = 0x00;
                 if( pMySetupReqPak->wIndex == 0x81 )
                 {
                     if( ( USBHSD->UEP1_TX_CTRL & USBHS_EP_T_RES_MASK ) == USBHS_EP_T_RES_STALL )
                     {
                         EP0_Databuf[ 0 ] = 0x01;
                     }
                 }
                 else if( pMySetupReqPak->wIndex == 0x01 )
                 {
                     if( ( USBHSD->UEP1_RX_CTRL & USBHS_EP_R_RES_MASK ) == USBHS_EP_R_RES_STALL )
                     {
                         EP0_Databuf[ 0 ] = 0x01;
                     }
                 }
                 else if( pMySetupReqPak->wIndex == 0x82 )
                 {
                     if( ( USBHSD->UEP2_TX_CTRL & USBHS_EP_T_RES_MASK ) == USBHS_EP_T_RES_STALL )
                     {
                         EP0_Databuf[ 0 ] = 0x01;
                     }
                 }
                 else if( pMySetupReqPak->wIndex == 0x02 )
                 {
                     if( ( USBHSD->UEP2_RX_CTRL & USBHS_EP_R_RES_MASK ) == USBHS_EP_R_RES_STALL )
                     {
                         EP0_Databuf[ 0 ] = 0x01;
                     }
                 }
                 if( USBHS_Dev_SetupReqLen > 2 )
                 {
                     USBHS_Dev_SetupReqLen = 2;
                 }
                 break;

             default:
                 errflag = 0xff;
                 break;
         }
     }

     /* 端点0处理 */
     if( errflag == 0xFF )
     {
         /* IN - STALL / OUT - DATA - STALL */
         USBHS_Dev_SetupReqCode = 0xFF;
         USBHSD->UEP0_TX_LEN  = 0;
         USBHSD->UEP0_TX_CTRL = USBHS_EP_T_RES_STALL;
         USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_STALL;
     }
     else
     {
         /* DATA stage (IN -DATA1-ACK) */
         if( chtype & 0x80 )
         {
             len = ( USBHS_Dev_SetupReqLen> DEF_USBD_UEP0_SIZE ) ? DEF_USBD_UEP0_SIZE : USBHS_Dev_SetupReqLen;
             USBHS_Dev_SetupReqLen -= len;
         }
         else
         {
             len = 0;
         }
         USBHSD->UEP0_TX_LEN  = len;
         USBHSD->UEP0_TX_CTRL = USBHS_EP_T_RES_ACK | USBHS_EP_T_TOG_1;
         /* 控制读单包响应时提前装好状态阶段OUT接收，避免等时流活跃时EP0完成事件
          * 被覆盖导致主机控制传输超时(打开录音等场景卡顿数秒) */
         if( ( chtype & 0x80 ) && ( USBHS_Dev_SetupReqLen == 0 ) )
         {
             USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_1;
         }
     }
     USBHSD->INT_FG = USBHS_SETUP_FLAG;
    }
    else if( USBHS_Int_Flag & USBHS_DETECT_FLAG )
    {
        /* USB总线复位中断 */
#if 0
        printf("Rs\n");

#endif
        USBHS_Dev_Address = 0x00;
        USBHS_Device_Endp_Init( );                                              /* USB2.0高速设备端点初始化 */
        USBHS_Device_SetAddress( USBHS_Dev_Address );                           /* USB2.0高速设备设置设备地址 */
        USBHSD->INT_FG = USBHS_DETECT_FLAG;
    }
    else if( USBHS_Int_Flag & USBHS_SUSPEND_FLAG )
    {
        /* 唤醒 */
#if 0
        printf("USB SUSPEND!!!\n");
#endif
        USBHS_Dev_SleepStatus &= ~0x02;
        USBHS_Dev_EnumStatus = 0x01;
        USBHSD->INT_FG = USBHS_SUSPEND_FLAG;
    }
}

