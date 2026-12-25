# CH32V307 USBHS UAC2 音频设备（异步播放 + I2S 麦克风）

基于 WCH CH32V307 的 USB2.0 高速（USBHS）UAC2 音频固件：

- 电脑音频（USB OUT）→ 外部 DAC（I2S2 输出）
- 外部 ADC（I2S3 输入）→ USB 麦克风（USB IN）
- 支持 48kHz / 96kHz / 192kHz / 384kHz，2 通道 32bit；上电默认 192kHz
- 播放采用标准 UAC2 **Asynchronous OUT + 显式 Feedback 端点**
- 外部 DAC/ADC 使用自己的 MCLK，本机不输出 MCLK，仅负责 I2S 收发

## 功能与参数

| 项目 | 配置 |
| --- | --- |
| USB | USBHS 高速（High Speed），设备类 UAC2 |
| 播放端点 | EP 0x03 OUT，Asynchronous，`bInterval=1` |
| 播放反馈端点 | EP 0x82 IN，Isochronous Feedback（`bmAttributes=0x11`），4 字节 16.16 定点数（样点/微帧），`bInterval=4`（1ms 轮询） |
| 麦克风端点 | EP 0x83 IN，Asynchronous，`bInterval=1` |
| 音频格式 | Type I PCM，2 通道，32bit，每通道 32bit 子帧 |
| 采样率 | 48000 / 96000 / 192000 / 384000 Hz（Clock Source GET_CUR/GET_RANGE/SET_CUR） |
| 播放缓冲 | 2048 样点（16KB，每样点 2 通道 × 32bit）环形缓冲；目标水位 1024 样点（96k 约 10.7ms 抗抖动余量） |
| 播放频差补偿 | 水位比例伺服生成反馈值（约 64ms 时间常数，限幅 ±0.78%）；另有 256 样点平滑插值滑移兜底 |
| 麦克风缓冲 | 24 包 ADC 环形缓冲（约 3ms） |
| 默认采样率 | 上电/总线复位后 192kHz（Windows 可在设备属性中切换并保存） |

## I2S 引脚

两路 I2S 均为主机模式、Philips 标准、32bit 立体声、`I2S_CPOL_Low`，分频随采样率自动切换。

### 播放输出 I2S2（SPI2 MasterTx → 外部 DAC）

| 信号 | 引脚 |
| --- | --- |
| I2S2_WS | PB12 |
| I2S2_CK | PB13 |
| I2S2_SD | PB15 |
| MCLK | 未输出（PC6 保持原配置，外部 DAC 自备 MCLK） |

### 录音输入 I2S3（SPI3 MasterRx ← 外部 ADC）

| 信号 | 引脚 |
| --- | --- |
| I2S3_WS | PA15 |
| I2S3_CK | PB3 |
| I2S3_SD | PB5 |
| MCLK | 未输出（PC7 未使用，外部 ADC 自备 MCLK） |

## 软件实现要点

- 32bit I2S 半字序为 `[MSB16, LSB16]`，USB 小端 32bit 为 `[LSB16, MSB16]`，固件在收发路径完成半字交换。
- 播放 I2S 使用 DMA1 Channel5 循环双缓冲（HT/TC 中断各填一包），录音 I2S 使用 DMA2 Channel1 单包 Normal 模式。
- 播放异步反馈值按播放环低通水位计算并写入 4 字节反馈包（`EP2_Fb_Databuf`），由 EP2 IN 完成事件续装。
- 针对 CH32V30x USBHS 的已知限制（等时传输完成状态无队列，`INT_ST`/`RX_LEN` 会被后续等时完成覆盖）：
  - USBHS 中断设为最高优先级（NVIC 抢占 0、VTF 槽 0），DMA1/DMA2 降为抢占 1；
  - ISR 进入立即锁存 `INT_ST`/`RX_LEN` 并循环处理同一中断内的并发事件；
  - 反馈端点使用 `bInterval=4`（1ms 轮询），避免每微帧多一个等时完成事件挤占 EP0 控制传输；
  - 等时事件锁存后立即清传输标志，单包控制读提前装状态阶段接收。

## 目录结构

```
V307_Audio_384_32bit/
├─ SRC/                                  # CH32V30x 外设库、内核、启动文件、链接脚本
└─ USB/USBHS/DEVICE/Audio_HS/
   ├─ User/
   │  ├─ main.c                          # I2S2/I2S3 初始化、DMA 中断、ADC 录音环
   │  ├─ ch32v30x_usbhs_device.c/.h     # USBHS 设备、UAC2 描述符、请求处理、反馈伺服
   │  └─ system_ch32v30x.c ...
   ├─ .cproject / .project / AUDIO_HS.wvproj
   └─ obj/                              # 构建输出（未提交，编译后生成）
```

## 编译

1. 使用 **MounRiver Studio** 打开工程：`USB/USBHS/DEVICE/Audio_HS`（或导入该目录）。
2. 工具链选择 WCH RISC-V Embedded GCC（`riscv-none-embed-*`）。
3. 编译生成 `obj/AUDIO_HS.elf` 与 `obj/AUDIO_HS.hex`。

> 工程链接脚本为 32K RAM 配置，当前固件包含若干调试计数与排查辅助代码。

## 烧录

使用 WCH-Link（WCH-LinkE / WCH-LinkRV）通过 MounRiver Studio 下载，或用 WCH-LinkUtility 烧录 `AUDIO_HS.hex`。

烧录/复位后设备会重新枚举为 `WCH USB2.0 Audio`，在 Windows 声音设置中选择该设备即可；若修改过描述符，建议物理拔插一次 USB 让 Windows 刷新设备缓存。

## 许可证

本项目采用 [MIT License](LICENSE)。
