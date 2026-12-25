
#include "ch32v30x_usbhs_device.h"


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


/* 无接收数据时回传的静音数据 */
__attribute__ ((aligned(4))) static UINT8 EP3_Tx_Zero[ EP3_PACKET_SIZE ];

/* 播放样点环形缓冲：每样点2通道各32bit(8字节)，共1024样点(8KB)
 * 写侧为USB OUT中断，读侧为I2S2 DMA中断；双方各持单调累计计数，无锁访问
 * 水位伺服吸收USB主机时钟与本机I2S时钟的ppm频差：水位偏高时平滑丢弃1样点，
 * 偏低时平滑插入1样点(3点线性过渡)，避免周期性溢出/欠载爆音 */
#define TX_RING_SAMPLES   1024U
#define TX_RING_MASK      (TX_RING_SAMPLES - 1U)
#define TX_TARGET_SAMPLES (TX_RING_SAMPLES / 2U)   /* 目标水位：512样点(192K约2.67ms) */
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
static __attribute__ ((aligned(4))) UINT8 EP3_Out_Temp[ 2 ][ EP3_OUT_BUF_SIZE ];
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
volatile UINT16 Dbg_LastInFr = 0;       /* 上次IN事件的FRAME_NO */
volatile UINT16 Dbg_LastOutFr = 0;      /* 上次OUT事件的FRAME_NO */
volatile UINT8  Dbg_InFrValid = 0;
volatile UINT8  Dbg_OutFrValid = 0;

/* SETUP请求诊断记录(定位打开录音慢的问题)：避免加日志改写控制传输逻辑 */
#define DBG_SETUP_LOG_NUM  16U
volatile UINT32 Dbg_SetupCnt = 0;
volatile UINT32 Dbg_SetupStallCnt = 0;
volatile UINT32 Dbg_Ep0InEvt = 0;
volatile UINT32 Dbg_Ep0OutEvt = 0;
#define DBG_EP0_LOG_NUM  32U
volatile UINT32 Dbg_Ep0EvtLog[ DBG_EP0_LOG_NUM * 2U ];   /* [0]=时间(FillCalls), [1]=INT_ST原值 */
volatile UINT8  Dbg_Ep0EvtIdx = 0;
volatile UINT32 Dbg_SetupLog[ DBG_SETUP_LOG_NUM * 3U ];
volatile UINT32 Dbg_SetupTime[ DBG_SETUP_LOG_NUM ];   /* SETUP到达时的Dbg_FillCalls(约8kHz时基) */
volatile UINT8  Dbg_SetupLogIdx = 0;

static volatile UINT8 Audio_ItfAlt[ 2 ] = { 0, 0 };                      /* AS接口1(播放)/接口2(录音)当前备用设置 */

/* 当前采样率(默认192K)，以及采样率 SET_CUR 的数据阶段待解析标志 */
volatile UINT32 Audio_SampleFreq = USBD_AUDIO_FREQ_DEF;
static volatile UINT8  Audio_FreqSetFlag = 0;
/* 采样率变化/总线复位时置1，主循环重配I2S分频与DMA */
volatile UINT8  Audio_I2S_ReinitFlag = 0;

/* 每125us微帧音频包大小(字节): 采样率 * 2通道 * 4字节 / 8000 = 采样率 / 1000 */
UINT16 Audio_Packet_Size( void )
{
    return (UINT16)( Audio_SampleFreq / 1000U );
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
    wr = EP3_TxWrTotal;
    rd = EP3_TxRdTotal;
    avail = wr - rd;
    if( avail + n > TX_RING_SAMPLES )
    {
        Dbg_Overflow++;
        return;                                     /* 极端溢出丢弃本包，正常伺服不会触发 */
    }
    for( i = 0; i < n; i++ )
    {
        UINT32 slot = ( wr + i ) & TX_RING_MASK;
        EP3_TxRing[ slot * 2 ]     = Sw16( src[ i * 2 ] );
        EP3_TxRing[ slot * 2 + 1 ] = Sw16( src[ i * 2 + 1 ] );
    }
    EP3_TxWrTotal = wr + n;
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
    USBHSD->UEP3_RX_DMA = (UINT32)(UINT8 *)EP3_Out_Temp[ 0 ];
}

/******************************************************************************/
/* USB设备描述符 */
UINT8  MyDevDescr[ ] =
{
    0x12, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40,
    0x73, 0x1A, 0xE9, 0xE3,
    DEF_IC_PRG_VER2, DEF_IC_PRG_VER, 0x01, 0x02, 0x00, 0x01
};

/* USB配置描述符(低速) */
UINT8  MyCfgDescr_LS[ ] =
{

};



UINT8  MyCfgDescr_HS[ ] =
{
#if 1
#if 1     //HS audio 配置描述符
          //配置描述符
          0x09,                                 /* bLength */
          USB_DESC_TYPE_CONFIGURATION,    /* bDescriptorType */
          LOBYTE(0x120),HIBYTE(0x120),          /* wTotalLength 有改动时，注意修改*/
          0x03,                                 /* bNumInterfaces 有改动时，注意修改*/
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
          (47+47+AUDIO_20_CLK_SOURCE_DESC_SIZE+AUDIO_INTERFACE_DESC_SIZE),  /* wTotalLength */
          0x00,
          0x00,                                 /* bmControls */
          /* 09 byte*/
#endif

#if 1
          /* USB Speaker Clock Source Descriptor */
          AUDIO_20_CLK_SOURCE_DESC_SIZE,        /* bLength */
          AUDIO_INTERFACE_DESCRIPTOR_TYPE,      /* bDescriptorType */
          AUDIO_CONTROL_CLOCK_SOURCE,           /* bDescriptorSubtype */
          AUDIO_CLOCK_ID,                       /* bClockID */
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
          AUDIO_CLOCK_ID,                       /* bCSourceID*/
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
          AUDIO_CLOCK_ID,                       /* bCSourceID */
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
          AUDIO_CLOCK_ID,                       /* bCSourceID*/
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
          AUDIO_CLOCK_ID,                       /* bCSourceID */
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
          0x00
          /* 08 byte*/
#endif

#endif
};


/* USB配置描述符(全速) */

UINT8  MyCfgDescr_FS[ ] =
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

    /* 使能端点0、端点2(播放反馈IN)、端点3发送(麦克风IN)和接收(播放OUT) */
    USBHSD->ENDP_CONFIG = USBHS_EP0_T_EN | USBHS_EP0_R_EN | USBHS_EP2_T_EN | USBHS_EP3_T_EN | USBHS_EP3_R_EN;

    /* 端点非同步端点；EP2为反馈同步(ISO)端点，EP3为同步(ISO)收发端点 */
    USBHSD->ENDP_TYPE = USBHS_EP2_T_TYP | USBHS_EP3_T_TYP | USBHS_EP3_R_TYP;

    /* 端点缓冲区模式，非双缓冲区，ISO传输BUF模式需要指定0  */
    USBHSD->BUF_MODE = 0;

    /* 端点最大长度包配置 */
    USBHSD->UEP0_MAX_LEN = 64;
    USBHSD->UEP2_MAX_LEN = 4;                                   /* 反馈端点: 4字节16.16 */

    USBHSD->UEP3_MAX_LEN = DEF_USBD_SYC_PACK_SIZE;


    /* 端点DMA地址配置 */
    USBHSD->UEP0_DMA    = (UINT32)(UINT8 *)EP0_Databuf;

    /* 端点2 IN: 播放反馈值(4字节)；端点3 IN: 静音包；端点3 OUT: 写入播放环形缓冲 */
    USBHSD->UEP2_TX_DMA = (UINT32)(UINT8 *)EP2_Fb_Databuf;
    USBHSD->UEP3_TX_DMA = (UINT32)(UINT8 *)EP3_Tx_Zero;

    USBHSD->UEP3_RX_DMA = (UINT32)(UINT8 *)EP3_Out_Temp[ 0 ];


    /* 端点控制寄存器配置 */
    USBHSD->UEP0_TX_LEN  = 0;
    USBHSD->UEP0_TX_CTRL = USBHS_EP_T_RES_NAK;
    USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK;

    /* 反馈端点未开流前NAK */
    USBHSD->UEP2_TX_LEN  = 0;
    USBHSD->UEP2_TX_CTRL = USBHS_EP_T_RES_NAK;

    /* 复位后回到默认采样率 */
    Audio_SampleFreq = USBD_AUDIO_FREQ_DEF;
    Audio_FreqSetFlag = 0;
    Audio_ItfAlt[ 0 ] = 0;
    Audio_ItfAlt[ 1 ] = 0;

    /* 诊断实验：暂时关闭麦克风IN端点(NAK)，不让SOF中断参与，仅测试OUT播放 */
    USBHSD->UEP3_TX_LEN  = 0;
    USBHSD->UEP3_TX_CTRL = USBHS_EP_T_RES_NAK;
    USBHSD->UEP3_RX_CTRL = USBHS_EP_R_TOG_0;

    Audio_Play_ResetBuffers();

    /* 通知主循环按默认采样率重新配置I2S */
    Audio_I2S_ReinitFlag = 1;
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
    UINT8 *adc_pkt = NULL;
    UINT16 adc_len = 0;

    if( I2S_Adc_GetPacket( &adc_pkt, &adc_len ) && adc_pkt != NULL && adc_len > 0 )
    {
        USBHSD->UEP3_TX_DMA = (UINT32)(UINT8 *)adc_pkt;
        USBHSD->UEP3_TX_LEN = adc_len;
    }
    else
    {
        Dbg_MicZero++;
        USBHSD->UEP3_TX_DMA = (UINT32)(UINT8 *)EP3_Tx_Zero;
        USBHSD->UEP3_TX_LEN = Audio_Packet_Size();
    }
    USBHSD->UEP3_TX_CTRL = USBHS_EP_T_TOG_0;
}

/* 计算异步播放反馈值(16.16，单位: 样点/微帧)：
 * 标称 = 当前采样率/8000；按播放环水位偏差做比例伺服，
 * 水位偏高(主机偏快)则减小反馈值，水位偏低则增大反馈值。
 * 增益约128 LSB/样点误差(时间常数约512微帧=64ms)，限幅±0.78% */
static INT32 Feedback_Calc( void )
{
    UINT32 pkt_samples = (UINT32)Audio_Packet_Size() >> 3;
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
            {
                UINT32 ei = (UINT32)Dbg_Ep0EvtIdx;
                Dbg_Ep0EvtLog[ ei * 2U ]      = Dbg_FillCalls;
                Dbg_Ep0EvtLog[ ei * 2U + 1U ] = int_st;
                ei++;
                if( ei >= DBG_EP0_LOG_NUM ) ei = 0;
                Dbg_Ep0EvtIdx = (UINT8)ei;
            }
            if( rx_token == PID_IN )
            {
                Dbg_Ep0InEvt++;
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
                Dbg_Ep0OutEvt++;
                /* 采样率 SET_CUR 的4字节OUT数据已接收，解析并切换当前采样率 */
                if( Audio_FreqSetFlag )
                {
                    UINT32 freq;
                    Audio_FreqSetFlag = 0;
                    freq = (UINT32)EP0_Databuf[ 0 ]
                         | ( (UINT32)EP0_Databuf[ 1 ] << 8 )
                         | ( (UINT32)EP0_Databuf[ 2 ] << 16 )
                         | ( (UINT32)EP0_Databuf[ 3 ] << 24 );

                    if( freq != Audio_SampleFreq &&
                        ( freq == USBD_AUDIO_FREQ_48K  || freq == USBD_AUDIO_FREQ_96K ||
                          freq == USBD_AUDIO_FREQ_192K || freq == USBD_AUDIO_FREQ_HS ) )
                    {
                        Audio_SampleFreq = freq;

                        /* 采样率变化后复位播放环形缓冲，避免残留旧速率数据 */
                        __disable_irq();
                        Audio_Play_ResetBuffers();
                        __enable_irq();

                        /* 通知主循环重新配置I2S2/I2S3分频与DMA长度 */
                        Audio_I2S_ReinitFlag = 1;

                        /* 麦克风处于活动状态则重新装入一包，否则保持NAK */
                        if( Audio_ItfAlt[ 1 ] == 1 )
                        {
                            Mic_LoadNextPacket( );
                        }
                        else
                        {
                            USBHSD->UEP3_TX_LEN  = 0;
                            USBHSD->UEP3_TX_CTRL = USBHS_EP_T_RES_NAK;
                        }

                        /* 播放处于活动状态则按新采样率重装首包反馈值 */
                        if( Audio_ItfAlt[ 0 ] == 1 )
                        {
                            Feedback_LoadNext( );
                        }
                    }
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
                Audio_Play_Push( EP3_Out_Temp[ 0 ], use_len );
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
     {
         UINT32 li = (UINT32)Dbg_SetupLogIdx;
         Dbg_SetupLog[ li * 3U + 0U ] = (UINT32)pMySetupReqPak->bRequestType
                                      | ( (UINT32)pMySetupReqPak->bRequest << 8 )
                                      | ( (UINT32)pMySetupReqPak->wValue << 16 );
         Dbg_SetupLog[ li * 3U + 1U ] = (UINT32)pMySetupReqPak->wIndex
                                      | ( (UINT32)pMySetupReqPak->wLength << 16 );
         Dbg_SetupLog[ li * 3U + 2U ] = 0xFFFFFFFFU;
         Dbg_SetupTime[ li ] = Dbg_FillCalls;
         li++;
         if( li >= DBG_SETUP_LOG_NUM ) li = 0;
         Dbg_SetupLogIdx = (UINT8)li;
         Dbg_SetupCnt++;
     }
     USBHS_Dev_SetupReqLen = pMySetupReqPak->wLength;
     USBHS_Dev_SetupReqCode = pMySetupReqPak->bRequest;
     chtype = pMySetupReqPak->bRequestType;
     len = 0x00;
     errflag = 0x00;
     Audio_FreqSetFlag = 0;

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

             if( entity == AUDIO_CLOCK_ID )
             {
                 /* 时钟源(Clock Source): 采样率 / 时钟有效性 */
                 if( cs == 0x01 ) /* SAM_FREQ */
                 {
                     if( is_get && req == 0x01 ) /* GET_CUR */
                     {
                         static UINT8 freq_cur[ 4 ];
                         freq_cur[ 0 ] = (UINT8)( Audio_SampleFreq );
                         freq_cur[ 1 ] = (UINT8)( Audio_SampleFreq >> 8 );
                         freq_cur[ 2 ] = (UINT8)( Audio_SampleFreq >> 16 );
                         freq_cur[ 3 ] = (UINT8)( Audio_SampleFreq >> 24 );
                         pDescr = freq_cur;
                         len = sizeof( freq_cur );
                     }
                     else if( is_get && req == 0x02 ) /* GET_RANGE: 48K/96K/192K/384K 四个离散采样率 */
                     {
                         static UINT8 freq_range[ ] =
                         {
                             SAMPLE_FREQ_NUM( 4 ),                        /* wNumSubRanges */
                             SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_48K ),       /* 48000 */
                             SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_48K ),
                             SAMPLE_FREQ_4B( 0x00 ),
                             SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_96K ),       /* 96000 */
                             SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_96K ),
                             SAMPLE_FREQ_4B( 0x00 ),
                             SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_192K ),      /* 192000 */
                             SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_192K ),
                             SAMPLE_FREQ_4B( 0x00 ),
                             SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_HS ),        /* 384000 */
                             SAMPLE_FREQ_4B( USBD_AUDIO_FREQ_HS ),
                             SAMPLE_FREQ_4B( 0x00 )
                         };
                         pDescr = freq_range;
                         len = sizeof( freq_range );
                     }
                     else if( !is_get && req == 0x01 ) /* SET_CUR: 数据阶段解析采样率 */
                     {
                         if( pMySetupReqPak->wLength >= 4 )
                         {
                             Audio_FreqSetFlag = 1;
                             /* 控制写的数据阶段首包为DATA1，显式使能EP0接收 */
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
                 else if( cs == 0x02 ) /* CLOCK_VALID */
                 {
                     if( is_get && req == 0x01 ) /* GET_CUR */
                     {
                         static UINT8 clk_valid[ 1 ] = { 0x01 };
                         pDescr = clk_valid;
                         len = sizeof( clk_valid );
                     }
                     else if( !is_get && req == 0x01 )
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
                 /* 播放/麦克风 Feature Unit: 静音 / 音量(仅应答，回环音频不做处理) */
                 if( cs == 0x01 ) /* MUTE */
                 {
                     if( is_get && req == 0x01 ) /* GET_CUR */
                     {
                         static UINT8 mute_cur[ 1 ] = { 0x00 };
                         pDescr = mute_cur;
                         len = sizeof( mute_cur );
                     }
                     else if( !is_get && req == 0x01 ) /* SET_CUR */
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
                 else if( cs == 0x02 ) /* VOLUME */
                 {
                     if( is_get && req == 0x01 ) /* GET_CUR: 0dB */
                     {
                         static UINT8 vol_cur[ 2 ] = { 0x00, 0x00 };
                         pDescr = vol_cur;
                         len = sizeof( vol_cur );
                     }
                     else if( is_get && req == 0x02 ) /* GET_RANGE */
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
                     else if( !is_get && req == 0x01 ) /* SET_CUR */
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
             memcpy( EP0_Databuf, pDescr, len );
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
                         /* 获取设备描述符 */
                         pDescr = MyDevDescr;
                         len = MyDevDescr[ 0 ];
                         break;

                     case USB_DESCR_TYP_CONFIG:
                         /* 获取配置描述符 */
#if DEF_USBD_SPEED == DEF_USBD_SPEED_HIGH
                         pDescr = MyCfgDescr_HS;
                         len = sizeof( MyCfgDescr_HS );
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
                                 /* USB序列号字符串描述符 */
                                 pDescr = MySerNumInfo;
                                 len = sizeof( MySerNumInfo );
                                 break;

                             default:
                                 errflag = 0xFF;
                                 break;
                         }
                         break;

                     case USB_DESCR_TYP_REPORT:
                         /* USB设备报告描述符 */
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
                         /* 麦克风流启动：装入首包，之后由IN完成事件续包 */
                         Mic_LoadNextPacket( );
                     }
                     else
                     {
                         USBHSD->UEP3_TX_LEN  = 0;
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
         Dbg_SetupStallCnt++;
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
     {
         UINT32 li = ( Dbg_SetupLogIdx == 0U ) ? ( DBG_SETUP_LOG_NUM - 1U ) : ( (UINT32)Dbg_SetupLogIdx - 1U );
         Dbg_SetupLog[ li * 3U + 2U ] = ( ( errflag == 0xFF ) ? 1U : 0U ) | ( (UINT32)len << 8 );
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

