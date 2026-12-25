/*

USBHS 音频：电脑音频接收(EP3 OUT) -> I2S2(MasterTx)输出到外部DAC
           外部ADC -> I2S3(MasterRx)输入 -> USB麦克风(EP3 IN)
采样率 48K/96K/192K/384K，2通道32bit；
外部DAC/ADC自带MCLK，本机不输出MCLK；原USB回环逻辑已注释。

SPI2-I2S2(TX): WS-PB12  CK-PB13  SD-PB15  (MCK-PC6 未使能)
SPI3-I2S3(RX): WS-PA15  CK-PB3   SD-PB5   (MCK-PC7 未使用)

 */


#include "ch32v30x_usbhs_device.h"
#include "debug.h"

void I2S_DMA_Init(UINT32 freq);
void I2S_ApplyFreq(UINT32 freq);

/* 调试计数：检测I2S DMA半传输/全传输中断是否迟到(同时挂起) */
volatile UINT32 Dbg_DmaCalls = 0;
volatile UINT32 Dbg_DmaLate = 0;
volatile UINT32 Dbg_DmaSpur = 0;
volatile UINT32 Dbg_AdcPkts = 0;        /* I2S3 ADC DMA收满包次数(录音侧时基) */
volatile UINT32 Dbg_AdcDrop = 0;        /* ADC录音环满丢弃最旧包次数 */

void DMA1_Channel5_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void DMA2_Channel1_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

/* ADC(I2S3 RX)环形缓冲：每次DMA收满一包(125us)，交换半字后供USB IN发送 */
static __attribute__ ((aligned(4))) UINT8 I2S_Adc_Databuf[ RX_Buf_size ];
static volatile UINT16 I2S_Adc_WrIdx = 0;
static volatile UINT16 I2S_Adc_RdIdx = 0;
static volatile UINT16 I2S_Adc_Count = 0;

/* 播放I2S2双缓冲(乒乓)：DMA循环模式连续搬运，HT/TC中断各填充一包，DMA不停顿 */
static __attribute__ ((aligned(4))) UINT8 I2S_Tx_Buf[ 2 * EP3_PACKET_SIZE ];

/* 32bit I2S半字序(MSB16在前)与USB小端32bit(LSB16在前)互换 */
void I2S_Swap16HalfWords( UINT8 *pBuf, UINT16 len )
{
    UINT16 *p = (UINT16 *)pBuf;
    UINT16 n = len >> 2;                                    /* 32bit样点个数 */

    while( n-- )
    {
        UINT16 t = p[ 0 ];
        p[ 0 ] = p[ 1 ];
        p[ 1 ] = t;
        p += 2;
    }
}

/* 从I2S ADC环形缓冲取一包(供USB IN完成中断装载EP3 IN)，返回0表示暂无数据
 * 调用方恒为USBHS中断(最高优先级)，不会被DMA2写侧中断抢占，无需关中断 */
UINT8 I2S_Adc_GetPacket( UINT8 **ppData, UINT16 *pLen )
{
    UINT8 ok = 0;
    if( I2S_Adc_Count > 0 )
    {
        UINT16 idx = I2S_Adc_RdIdx;
        *ppData = &I2S_Adc_Databuf[ idx * EP3_PACKET_SIZE ];
        *pLen   = Audio_Packet_Size();
        idx++;
        if( idx >= EP3_RING_NUM )
        {
            idx = 0;
        }
        I2S_Adc_RdIdx = idx;
        I2S_Adc_Count--;
        ok = 1;
    }
    return ok;
}

/* 采样率 -> I2SPR分频值(32bit立体声, SYSCLK=122.88MHz)
 * 384K: 分频5 -> 0x102(ODD=1,DIV=2); 192K: 分频10 -> 0x005; 96K: 0x00A; 48K: 0x014 */
static UINT16 I2S_DivValue( UINT32 freq )
{
    switch( freq )
    {
        case USBD_AUDIO_FREQ_48K:  return 0x014;
        case USBD_AUDIO_FREQ_96K:  return 0x00A;
        case USBD_AUDIO_FREQ_192K: return 0x005;
        default:                   return 0x102;            /* 384K */
    }
}

/* I2S2 MasterTx：输出到外部DAC (MCLK不输出) */
static void I2S2_TxConfig( UINT32 freq )
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    I2S_InitTypeDef  I2S_InitStructure = {0};

    RCC_APB1PeriphClockCmd( RCC_APB1Periph_SPI2, ENABLE );
    RCC_APB2PeriphClockCmd( RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE );

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13;    /* WS CK */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init( GPIOB, &GPIO_InitStructure );

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;                  /* SD */
    GPIO_Init( GPIOB, &GPIO_InitStructure );

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;                   /* MCK脚(保持原配置,不输出MCLK) */
    GPIO_Init( GPIOC, &GPIO_InitStructure );

    SPI_I2S_DeInit( SPI2 );

    I2S_InitStructure.I2S_Mode = I2S_Mode_MasterTx;
    I2S_InitStructure.I2S_Standard = I2S_Standard_Phillips;
    I2S_InitStructure.I2S_DataFormat = I2S_DataFormat_32b;
    I2S_InitStructure.I2S_MCLKOutput = I2S_MCLKOutput_Disable;
    I2S_InitStructure.I2S_AudioFreq = freq;
    I2S_InitStructure.I2S_CPOL = I2S_CPOL_Low;
    I2S_Init( SPI2, &I2S_InitStructure );
    SPI2->I2SPR = I2S_DivValue( freq );
}

/* I2S3 MasterRx：从外部ADC采集 (MCLK不输出) */
static void I2S3_RxConfig( UINT32 freq )
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    I2S_InitTypeDef  I2S_InitStructure = {0};

    RCC_APB1PeriphClockCmd( RCC_APB1Periph_SPI3, ENABLE );
    RCC_APB2PeriphClockCmd( RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE );

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;                  /* I2S3_WS */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init( GPIOA, &GPIO_InitStructure );

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;                   /* I2S3_CK */
    GPIO_Init( GPIOB, &GPIO_InitStructure );

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;                   /* I2S3_SD 输入 */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init( GPIOB, &GPIO_InitStructure );

    SPI_I2S_DeInit( SPI3 );

    I2S_InitStructure.I2S_Mode = I2S_Mode_MasterRx;
    I2S_InitStructure.I2S_Standard = I2S_Standard_Phillips;
    I2S_InitStructure.I2S_DataFormat = I2S_DataFormat_32b;
    I2S_InitStructure.I2S_MCLKOutput = I2S_MCLKOutput_Disable;
    I2S_InitStructure.I2S_AudioFreq = freq;
    I2S_InitStructure.I2S_CPOL = I2S_CPOL_Low;
    I2S_Init( SPI3, &I2S_InitStructure );
    SPI3->I2SPR = I2S_DivValue( freq );
}

/* 按当前采样率启动I2S与DMA(初始化与采样率切换共用) */
void I2S_ApplyFreq( UINT32 freq )
{
    UINT16 pkt_bytes = Audio_Packet_Size();                     /* 每125us一包字节数 */
    UINT16 pkt_words = pkt_bytes / 2;                           /* 每包半字个数 */
    UINT16 pkt_samples = pkt_bytes / 8;                         /* 每包样点个数 */

    DMA_Cmd( DMA1_Channel5, DISABLE );
    DMA_Cmd( DMA2_Channel1, DISABLE );
    SPI_I2S_DMACmd( SPI2, SPI_I2S_DMAReq_Tx, DISABLE );
    SPI_I2S_DMACmd( SPI3, SPI_I2S_DMAReq_Rx, DISABLE );
    I2S_Cmd( SPI2, DISABLE );
    I2S_Cmd( SPI3, DISABLE );

    __disable_irq();
    I2S_Adc_WrIdx = 0;
    I2S_Adc_RdIdx = 0;
    I2S_Adc_Count = 0;
    __enable_irq();

    I2S2_TxConfig( freq );
    I2S3_RxConfig( freq );

    /* 播放DMA: 循环模式双缓冲(乒乓)，HT/TC中断各填一半，DMA不停顿 */
    Audio_Play_FillOutput( &I2S_Tx_Buf[ 0 ], pkt_samples );
    Audio_Play_FillOutput( &I2S_Tx_Buf[ pkt_bytes ], pkt_samples );
    DMA1_Channel5->MADDR = (UINT32)I2S_Tx_Buf;
    DMA1_Channel5->CNTR  = pkt_words * 2;
    DMA_ClearITPendingBit( DMA1_IT_HT5 );
    DMA_ClearITPendingBit( DMA1_IT_TC5 );

    /* 录音DMA: 正常模式，每个TC中断收满一包后重装 */
    DMA2_Channel1->MADDR = (UINT32)I2S_Adc_Databuf;
    DMA2_Channel1->CNTR  = pkt_words;
    DMA_ClearITPendingBit( DMA2_IT_TC1 );

    I2S_Cmd( SPI2, ENABLE );
    I2S_Cmd( SPI3, ENABLE );
    SPI_I2S_DMACmd( SPI2, SPI_I2S_DMAReq_Tx, ENABLE );
    SPI_I2S_DMACmd( SPI3, SPI_I2S_DMAReq_Rx, ENABLE );
    DMA_Cmd( DMA1_Channel5, ENABLE );
    DMA_Cmd( DMA2_Channel1, ENABLE );
}

/* I2S与DMA初始化(上电调用一次) */
void I2S_DMA_Init( UINT32 freq )
{
    DMA_InitTypeDef  DMA_InitStructure = {0};
    NVIC_InitTypeDef NVIC_InitStructure = {0};

    RCC_AHBPeriphClockCmd( RCC_AHBPeriph_DMA1 | RCC_AHBPeriph_DMA2, ENABLE );
    RCC_APB1PeriphClockCmd( RCC_APB1Periph_SPI2 | RCC_APB1Periph_SPI3, ENABLE );

    I2S2_TxConfig( freq );
    I2S3_RxConfig( freq );

    /* 播放DMA1_Channel5: 循环模式双缓冲(乒乓)，HT/TC中断各填一半 */
    DMA_DeInit( DMA1_Channel5 );
    DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&SPI2->DATAR;
    DMA_InitStructure.DMA_MemoryBaseAddr = (u32)I2S_Tx_Buf;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralDST;
    DMA_InitStructure.DMA_BufferSize = Audio_Packet_Size(); /* 双半缓冲总半字数 */
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;
    DMA_InitStructure.DMA_Priority = DMA_Priority_VeryHigh;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    DMA_Init( DMA1_Channel5, &DMA_InitStructure );

    /* DMA2_Channel1: SPI3 RX <- I2S3 从ADC采集 */
    DMA_DeInit( DMA2_Channel1 );
    DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&SPI3->DATAR;
    DMA_InitStructure.DMA_MemoryBaseAddr = (u32)I2S_Adc_Databuf;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;
    DMA_InitStructure.DMA_BufferSize = Audio_Packet_Size() / 2;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
    DMA_InitStructure.DMA_Priority = DMA_Priority_VeryHigh;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    DMA_Init( DMA2_Channel1, &DMA_InitStructure );

    DMA_ITConfig( DMA1_Channel5, DMA_IT_TC | DMA_IT_HT, ENABLE );
    DMA_ClearITPendingBit( DMA1_IT_TC5 );
    DMA_ClearITPendingBit( DMA1_IT_HT5 );
    DMA_ITConfig( DMA2_Channel1, DMA_IT_TC, ENABLE );
    DMA_ClearITPendingBit( DMA2_IT_TC1 );

    /* USBHS中断必须为最高优先级(等时事件会被后续事件覆盖)，DMA中断低于USB */
    NVIC_InitStructure.NVIC_IRQChannel = DMA1_Channel5_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init( &NVIC_InitStructure );
    SetVTFIRQ( (u32)DMA1_Channel5_IRQHandler, DMA1_Channel5_IRQn, 1, ENABLE );

    NVIC_InitStructure.NVIC_IRQChannel = DMA2_Channel1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init( &NVIC_InitStructure );
    SetVTFIRQ( (u32)DMA2_Channel1_IRQHandler, DMA2_Channel1_IRQn, 2, ENABLE );

    I2S_ApplyFreq( freq );
}

/* I2S2 TX DMA循环乒乓中断：HT/TC各填刚播完的一半，DMA不停顿 */
void DMA1_Channel5_IRQHandler( void )
{
    UINT16 pkt_bytes = Audio_Packet_Size();
    UINT16 pkt_samples = pkt_bytes >> 3;

    if( ( DMA_GetITStatus( DMA1_IT_HT5 ) != RESET ) && ( DMA_GetITStatus( DMA1_IT_TC5 ) != RESET ) )
    {
        Dbg_DmaLate++;                      /* HT/TC同时挂起：填充中断迟到(CPU被抢占) */
    }
    if( DMA_GetITStatus( DMA1_IT_HT5 ) != RESET )
    {
        Dbg_DmaCalls++;
        DMA_ClearITPendingBit( DMA1_IT_HT5 );
        Audio_Play_FillOutput( &I2S_Tx_Buf[ 0 ], pkt_samples );
    }
    if( DMA_GetITStatus( DMA1_IT_TC5 ) != RESET )
    {
        Dbg_DmaCalls++;
        DMA_ClearITPendingBit( DMA1_IT_TC5 );
        Audio_Play_FillOutput( &I2S_Tx_Buf[ pkt_bytes ], pkt_samples );
    }
}

/* I2S3 RX DMA完成中断：每125us收满一包ADC数据，换半字后放入USB录音缓冲 */
void DMA2_Channel1_IRQHandler( void )
{
    if( DMA_GetITStatus( DMA2_IT_TC1 ) != RESET )
    {
        UINT16 slot = I2S_Adc_WrIdx;
        UINT16 pkt_bytes = Audio_Packet_Size();
        UINT8 *pData = &I2S_Adc_Databuf[ slot * EP3_PACKET_SIZE ];

        Dbg_AdcPkts++;
        DMA_Cmd( DMA2_Channel1, DISABLE );
        SPI_I2S_DMACmd( SPI3, SPI_I2S_DMAReq_Rx, DISABLE );

        /* I2S 32bit半字序 [MSB16,LSB16] -> USB小端32bit [LSB16,MSB16] */
        I2S_Swap16HalfWords( pData, pkt_bytes );

        __disable_irq();
        if( I2S_Adc_Count >= EP3_RING_NUM )
        {
            Dbg_AdcDrop++;
            /* 缓冲满则丢弃最旧一包 */
            UINT16 rd = I2S_Adc_RdIdx + 1;
            if( rd >= EP3_RING_NUM )
            {
                rd = 0;
            }
            I2S_Adc_RdIdx = rd;
        }
        else
        {
            I2S_Adc_Count++;
        }
        slot++;
        if( slot >= EP3_RING_NUM )
        {
            slot = 0;
        }
        I2S_Adc_WrIdx = slot;
        __enable_irq();

        DMA2_Channel1->MADDR = (UINT32)&I2S_Adc_Databuf[ slot * EP3_PACKET_SIZE ];
        DMA2_Channel1->CNTR  = pkt_bytes / 2;
        DMA_Cmd( DMA2_Channel1, ENABLE );
        SPI_I2S_DMACmd( SPI3, SPI_I2S_DMAReq_Rx, ENABLE );
        DMA_ClearITPendingBit( DMA2_IT_TC1 );
    }
}

int main(void)
{
    NVIC_InitTypeDef  NVIC_InitStructure = {0};

    NVIC_PriorityGroupConfig( NVIC_PriorityGroup_2 );
    Delay_Init();

//  SDI_Printf_Enable();
//  printf("SystemClk:%d\r\n",SystemCoreClock);

    /* I2S输出(DAC)与I2S输入(ADC)初始化，默认192K */
    I2S_DMA_Init( USBD_AUDIO_FREQ_DEF );

    /* USB20 device init */
    USBHS_RCC_Init( );                                                         /* USB2.0高速设备RCC初始化 */
    USBHS_Device_Init( ENABLE );

    /* USBHS中断设为最高优先级(VTF 0)，避免被DMA等中断延迟导致等时状态被覆盖 */
    NVIC_InitStructure.NVIC_IRQChannel = USBHS_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init( &NVIC_InitStructure );
    SetVTFIRQ( (u32)USBHS_IRQHandler, USBHS_IRQn, 0, ENABLE );

    while(1)
    {
        /* 采样率变化后按新采样率重新配置I2S分频与DMA */
        if( Audio_I2S_ReinitFlag )
        {
            Audio_I2S_ReinitFlag = 0;
            I2S_ApplyFreq( Audio_SampleFreq );
        }
    }
}
