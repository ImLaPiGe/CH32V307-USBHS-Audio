using System;
using System.ComponentModel;
using System.Drawing;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Windows.Forms;

namespace CH32AudioCfg
{
    /* CH32V307 USBHS 音频设备配置工具
     * 通过 HID 配置接口(接口3)的 64 字节 Feature Report 读写设备配置：
     *  - DAC/I2S2(输出)：固定主机(Master)模式，不支持从模式
     *  - ADC/I2S3(输入)：支持 Master(本机输出时钟) / Slave(外部时钟输入) 双模式
     *  - ADC 单频率锁定(flag bit2)：锁定后 ADC 只能使用 in_def 对应的唯一采样率
     *  - ADC 选择 Slave(外部时钟输入) 时必须开启单频率锁定
     *  - 输出/输入各自允许最低/最高/默认采样率 (48k/96k/192k/384k)
     */
    public class AudioConfig
    {
        public const byte Magic0 = (byte)'C';
        public const byte Magic1 = (byte)'3';
        public const byte Magic2 = (byte)'0';
        public const byte Magic3 = (byte)'7';
        public const byte Version = 1;
        public const int ReportSize = 64;
        public const byte FlagInSlave = 0x02;   // ADC 外部时钟输入(从)模式
        public const byte FlagInSingle = 0x04;  // ADC 单频率锁定
        public const byte FlagOutMclk = 0x08;   // CH32 I2S2 输出MCLK(PC6,256fs,仅48k/96k)
        public const byte FlagInMclk = 0x10;    // CH32 I2S3 输出MCLK(PC7,256fs,仅Master且48k/96k)

        public byte Flags;
        public int OutMin, OutMax, InMin, InMax, OutDef, InDef;
        public uint OutRate, InRate; // 当前运行采样率(只读)

        public static readonly uint[] Rates = new uint[] { 48000, 96000, 192000, 384000 };

        public bool InSlave { get { return (Flags & FlagInSlave) != 0; } set { if (value) Flags |= FlagInSlave; else Flags = (byte)(Flags & ~FlagInSlave); } }
        public bool InSingle { get { return (Flags & FlagInSingle) != 0; } set { if (value) Flags |= FlagInSingle; else Flags = (byte)(Flags & ~FlagInSingle); } }
        public bool OutMclk { get { return (Flags & FlagOutMclk) != 0; } set { if (value) Flags |= FlagOutMclk; else Flags = (byte)(Flags & ~FlagOutMclk); } }
        public bool InMclk { get { return (Flags & FlagInMclk) != 0; } set { if (value) Flags |= FlagInMclk; else Flags = (byte)(Flags & ~FlagInMclk); } }

        public static AudioConfig Defaults()
        {
            AudioConfig c = new AudioConfig();
            c.Flags = 0; c.OutMin = 0; c.OutMax = 3; c.InMin = 0; c.InMax = 3; c.OutDef = 2; c.InDef = 2;
            return c;
        }

        public static uint Checksum(byte[] data, int len)
        {
            uint sum = 0;
            for (int i = 0; i < len; i++) sum += (uint)data[i] * (uint)(i + 1);
            return sum;
        }

        public static string RateName(uint rate)
        {
            return (rate / 1000U).ToString() + " kHz (" + rate.ToString() + " Hz)";
        }

        public void Validate()
        {
            if ((Flags & ~(FlagInSlave | FlagInSingle | FlagOutMclk | FlagInMclk)) != 0)
                throw new ArgumentException("flags 仅支持 bit1(ADC外部时钟从) bit2(ADC单频率锁定) bit3(I2S2 MCLK) bit4(I2S3 MCLK)");
            if (InSlave && InMclk)
                throw new ArgumentException("CH32 I2S3 为 Slave(外部ADC输入WS/CK)时不能输出MCLK");
            for (int i = 0; i < 6; i++)
            {
                int v = (i == 0) ? OutMin : (i == 1) ? OutMax : (i == 2) ? InMin : (i == 3) ? InMax : (i == 4) ? OutDef : InDef;
                if (v < 0 || v > 3) throw new ArgumentException("采样率索引必须在 0..3 (48k/96k/192k/384k)");
            }
            if (OutMin > OutMax) throw new ArgumentException("输出最低采样率不能高于最高采样率");
            if (OutDef < OutMin || OutDef > OutMax) throw new ArgumentException("输出默认采样率必须在输出允许范围内");
            if (InMin > InMax) throw new ArgumentException("输入最低采样率不能高于最高采样率");
            if (InDef < InMin || InDef > InMax) throw new ArgumentException("输入默认采样率必须在输入允许范围内");
            if (InSingle && (InMin != InMax || InDef != InMin))
                throw new ArgumentException("ADC 单频率锁定模式下，输入最低/最高/默认采样率必须相同");
            if (InSlave && !InSingle)
                throw new ArgumentException("ADC 外部时钟输入(Slave)模式必须启用单频率锁定");
        }

        public byte[] ToReport()
        {
            Validate();
            byte[] r = new byte[ReportSize];
            r[0] = Magic0; r[1] = Magic1; r[2] = Magic2; r[3] = Magic3;
            r[4] = Version;
            r[5] = Flags;
            r[6] = (byte)OutMin; r[7] = (byte)OutMax;
            r[8] = (byte)InMin;  r[9] = (byte)InMax;
            r[10] = (byte)OutDef; r[11] = (byte)InDef;
            uint sum = Checksum(r, 60);
            BitConverter.GetBytes(sum).CopyTo(r, 60);
            return r;
        }

        public static AudioConfig FromReport(byte[] r)
        {
            if (r.Length < ReportSize) throw new ArgumentException("报告长度不足");
            if (r[0] != Magic0 || r[1] != Magic1 || r[2] != Magic2 || r[3] != Magic3)
                throw new InvalidOperationException("设备返回的配置魔数不正确");
            if (r[4] != Version) throw new InvalidOperationException("设备配置版本不支持: " + r[4]);
            uint got = BitConverter.ToUInt32(r, 60);
            uint calc = Checksum(r, 60);
            if (got != calc) throw new InvalidOperationException("配置校验和错误");
            AudioConfig c = new AudioConfig();
            c.Flags = r[5];
            c.OutMin = r[6]; c.OutMax = r[7];
            c.InMin = r[8];  c.InMax = r[9];
            c.OutDef = r[10]; c.InDef = r[11];
            c.OutRate = BitConverter.ToUInt32(r, 16);
            c.InRate  = BitConverter.ToUInt32(r, 20);
            return c;
        }
    }

    public class HidConfigDevice : IDisposable
    {
        private const int VID = 0x1A73;
        private const int PID = 0xE3E9;
        private IntPtr _handle = new IntPtr(-1);

        [StructLayout(LayoutKind.Sequential)]
        private struct GUID { public uint Data1; public ushort Data2; public ushort Data3; [MarshalAs(UnmanagedType.ByValArray, SizeConst = 8)] public byte[] Data4; }

        [StructLayout(LayoutKind.Sequential)]
        private struct SP_DEVICE_INTERFACE_DATA { public uint cbSize; public GUID InterfaceClassGuid; public uint Flags; public IntPtr Reserved; }

        [StructLayout(LayoutKind.Sequential, Pack = 1)]
        private struct HIDD_ATTRIBUTES { public uint Size; public ushort VendorID; public ushort ProductID; public ushort VersionNumber; }

        [DllImport("hid.dll")]
        private static extern void HidD_GetHidGuid(out GUID Guid);

        [DllImport("hid.dll", SetLastError = true)]
        private static extern bool HidD_GetAttributes(IntPtr HidDeviceObject, ref HIDD_ATTRIBUTES Attributes);

        [DllImport("hid.dll", SetLastError = true)]
        private static extern bool HidD_GetFeature(IntPtr HidDeviceObject, byte[] ReportBuffer, uint ReportBufferLength);

        [DllImport("hid.dll", SetLastError = true)]
        private static extern bool HidD_SetFeature(IntPtr HidDeviceObject, byte[] ReportBuffer, uint ReportBufferLength);

        [DllImport("setupapi.dll", SetLastError = true, CharSet = CharSet.Unicode)]
        private static extern IntPtr SetupDiGetClassDevs(ref GUID ClassGuid, IntPtr Enumerator, IntPtr hwndParent, uint Flags);

        [DllImport("setupapi.dll", SetLastError = true)]
        private static extern bool SetupDiEnumDeviceInterfaces(IntPtr DeviceInfoSet, IntPtr DeviceInfoData, ref GUID InterfaceClassGuid, uint MemberIndex, ref SP_DEVICE_INTERFACE_DATA DeviceInterfaceData);

        [DllImport("setupapi.dll", SetLastError = true, CharSet = CharSet.Unicode)]
        private static extern bool SetupDiGetDeviceInterfaceDetail(IntPtr DeviceInfoSet, ref SP_DEVICE_INTERFACE_DATA DeviceInterfaceData, IntPtr DeviceInterfaceDetailData, uint DeviceInterfaceDetailDataSize, out uint RequiredSize, IntPtr DeviceInfoData);

        [DllImport("setupapi.dll")]
        private static extern bool SetupDiDestroyDeviceInfoList(IntPtr DeviceInfoSet);

        [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
        private static extern IntPtr CreateFile(string lpFileName, uint dwDesiredAccess, uint dwShareMode, IntPtr lpSecurityAttributes, uint dwCreationDisposition, uint dwFlagsAndAttributes, IntPtr hTemplateFile);

        [DllImport("kernel32.dll")]
        private static extern bool CloseHandle(IntPtr hObject);

        private HidConfigDevice(IntPtr h) { _handle = h; }

        public static HidConfigDevice Open()
        {
            GUID guid; HidD_GetHidGuid(out guid);
            IntPtr hdev = SetupDiGetClassDevs(ref guid, IntPtr.Zero, IntPtr.Zero, 0x12);
            if (hdev == new IntPtr(-1)) throw new Win32Exception(Marshal.GetLastWin32Error(), "SetupDiGetClassDevs 失败");
            try
            {
                for (uint i = 0; ; i++)
                {
                    SP_DEVICE_INTERFACE_DATA ifd = new SP_DEVICE_INTERFACE_DATA();
                    ifd.cbSize = (uint)Marshal.SizeOf(typeof(SP_DEVICE_INTERFACE_DATA));
                    if (!SetupDiEnumDeviceInterfaces(hdev, IntPtr.Zero, ref guid, i, ref ifd)) break;
                    uint req = 0;
                    SetupDiGetDeviceInterfaceDetail(hdev, ref ifd, IntPtr.Zero, 0, out req, IntPtr.Zero);
                    if (req == 0) continue;
                    IntPtr buf = Marshal.AllocHGlobal((int)req);
                    try
                    {
                        Marshal.WriteInt32(buf, 0, IntPtr.Size == 8 ? 8 : 6);
                        uint req2;
                        if (!SetupDiGetDeviceInterfaceDetail(hdev, ref ifd, buf, req, out req2, IntPtr.Zero)) continue;
                        string path = Marshal.PtrToStringUni(new IntPtr(buf.ToInt64() + 4));
                        IntPtr h = CreateFile(path, 0xC0000000, 3, IntPtr.Zero, 3, 0, IntPtr.Zero);
                        if (h == IntPtr.Zero || h == new IntPtr(-1)) continue;
                        HIDD_ATTRIBUTES attr = new HIDD_ATTRIBUTES();
                        attr.Size = (uint)Marshal.SizeOf(typeof(HIDD_ATTRIBUTES));
                        if (HidD_GetAttributes(h, ref attr) && attr.VendorID == VID && attr.ProductID == PID)
                        {
                            return new HidConfigDevice(h);
                        }
                        CloseHandle(h);
                    }
                    finally { Marshal.FreeHGlobal(buf); }
                }
            }
            finally { SetupDiDestroyDeviceInfoList(hdev); }
            throw new InvalidOperationException("未找到 CH32V307 HID 配置接口 (VID_1A73&PID_E3E9)");
        }

        public AudioConfig Read()
        {
            byte[] buf = new byte[65];
            if (!HidD_GetFeature(_handle, buf, 65))
                throw new Win32Exception(Marshal.GetLastWin32Error(), "HidD_GetFeature 失败");
            byte[] rep = new byte[64];
            Array.Copy(buf, 1, rep, 0, 64);
            return AudioConfig.FromReport(rep);
        }

        public void Write(AudioConfig cfg)
        {
            byte[] rep = cfg.ToReport();
            byte[] api = new byte[65];
            api[0] = 0;
            Array.Copy(rep, 0, api, 1, 64);
            if (!HidD_SetFeature(_handle, api, 65))
                throw new Win32Exception(Marshal.GetLastWin32Error(), "HidD_SetFeature 失败");
        }

        public void Dispose()
        {
            if (_handle != IntPtr.Zero && _handle != new IntPtr(-1))
            {
                CloseHandle(_handle);
                _handle = new IntPtr(-1);
            }
        }
    }

    public static class Program
    {
        private const string Usage =
            "CH32V307 USBHS 音频配置工具\n" +
            "用法:\n" +
            "  ch32_audio_cfg get                                读取当前设备配置\n" +
            "  ch32_audio_cfg set [选项]                         修改配置(未指定项保持不变)\n" +
            "      选项: --in-mode master|slave                  设置CH32 I2S3(ADC输入)模式:\n" +
            "                                                     master=CH32作主机输出WS/CK给外部ADC\n" +
            "                                                     slave =CH32作从机,外部ADC输出WS/CK输入CH32\n" +
            "            --in-single on|off                    ADC单频率锁定(on后CH32 I2S3只允许in-def一个采样率)\n" +
            "            --out-mclk on|off                     CH32 I2S2是否输出MCLK到外部DAC(PC6)\n" +
            "            --in-mclk  on|off                     CH32 I2S3是否输出MCLK到外部ADC(PC7,仅Master可用)\n" +
            "            --out-min 48k|96k|192k|384k   --out-max ...  --out-def ...\n" +
            "            --in-min  48k|96k|192k|384k   --in-max ...  --in-def ...\n" +
            "  ch32_audio_cfg reset                              恢复默认配置\n" +
            "  ch32_audio_cfg gui                                打开图形界面\n" +
            "说明: CH32 I2S2(输出/DAC)固定为Master主机模式(不支持从模式)；\n" +
            "      CH32 I2S3(输入/ADC)选择slave(外部ADC提供WS/CK时钟)时自动强制单频率锁定，固定采样率取 in-def；\n" +
            "      单频率锁定后Windows无法更改CH32 I2S3采样率。\n" +
            "      MCLK为256fs: 48k=12.288MHz, 96k=24.576MHz；192k/384k因122.88MHz无法整数分频生成256fs，固件会自动关闭MCLK输出但I2S采样率仍正常。\n" +
            "      修改允许采样率范围后设备会自动USB重枚举，若Windows属性页仍显示旧档位，请拔插一次USB。\n";

        public static int Main(string[] args)
        {
#if WINDOWS_GUI
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new MainForm());
            return 0;
#else
            Console.OutputEncoding = Encoding.UTF8;
            try
            {
                if (args.Length == 0 || args[0] == "-h" || args[0] == "--help" || args[0] == "help")
                {
                    Console.WriteLine(Usage);
                    return 0;
                }
                string cmd = args[0].ToLowerInvariant();
                if (cmd == "gui")
                {
                    Application.EnableVisualStyles();
                    Application.SetCompatibleTextRenderingDefault(false);
                    Application.Run(new MainForm());
                    return 0;
                }
                if (cmd == "get")
                {
                    using (HidConfigDevice dev = HidConfigDevice.Open())
                    {
                        PrintConfig(dev.Read());
                    }
                    return 0;
                }
                if (cmd == "reset")
                {
                    AudioConfig oldCfg;
                    using (HidConfigDevice dev = HidConfigDevice.Open()) oldCfg = dev.Read();
                    AudioConfig cfg = AudioConfig.Defaults();
                    bool rangeChanged = oldCfg.OutMin != cfg.OutMin || oldCfg.OutMax != cfg.OutMax ||
                                        oldCfg.InMin != cfg.InMin || oldCfg.InMax != cfg.InMax || oldCfg.InSingle != cfg.InSingle;
                    WriteConfig(cfg, rangeChanged);
                    return 0;
                }
                if (cmd == "set")
                {
                    AudioConfig cfg;
                    using (HidConfigDevice dev = HidConfigDevice.Open()) cfg = dev.Read();
                    for (int i = 1; i < args.Length; i++)
                    {
                        if (i + 1 >= args.Length) throw new ArgumentException("选项缺少参数: " + args[i]);
                        string k = args[i].ToLowerInvariant();
                        string v = args[i + 1].ToLowerInvariant();
                        i++;
                        if (k == "--out-mode") throw new ArgumentException("DAC(I2S2)固定为主机Master模式，不支持从模式");
                        else if (k == "--in-mode") cfg.InSlave = ParseMode(v);
                        else if (k == "--in-single") cfg.InSingle = ParseOnOff(v);
                        else if (k == "--out-mclk") cfg.OutMclk = ParseOnOff(v);
                        else if (k == "--in-mclk") cfg.InMclk = ParseOnOff(v);
                        else if (k == "--out-min") cfg.OutMin = ParseRate(v);
                        else if (k == "--out-max") cfg.OutMax = ParseRate(v);
                        else if (k == "--out-def") cfg.OutDef = ParseRate(v);
                        else if (k == "--in-min") cfg.InMin = ParseRate(v);
                        else if (k == "--in-max") cfg.InMax = ParseRate(v);
                        else if (k == "--in-def") cfg.InDef = ParseRate(v);
                        else throw new ArgumentException("未知选项: " + k);
                    }
                    if (cfg.InSlave) { cfg.InSingle = true; cfg.InMclk = false; } // 外部时钟输入固定单频率且CH32不输出MCLK
                    if (cfg.InSingle) { cfg.InMin = cfg.InDef; cfg.InMax = cfg.InDef; }
                    cfg.Validate();
                    bool rangeChanged = true;
                    try
                    {
                        AudioConfig oldCfg;
                        using (HidConfigDevice dev = HidConfigDevice.Open()) oldCfg = dev.Read();
                        rangeChanged = oldCfg.OutMin != cfg.OutMin || oldCfg.OutMax != cfg.OutMax ||
                                       oldCfg.InMin != cfg.InMin || oldCfg.InMax != cfg.InMax || oldCfg.InSingle != cfg.InSingle;
                    }
                    catch { }
                    WriteConfig(cfg, rangeChanged);
                    return 0;
                }
                Console.WriteLine("未知命令: " + args[0]);
                Console.WriteLine(Usage);
                return 1;
            }
            catch (Exception ex)
            {
                Console.WriteLine("错误: " + ex.Message);
                return 1;
            }
#endif
        }

        private static void WriteConfig(AudioConfig cfg, bool rangeChanged)
        {
            using (HidConfigDevice dev = HidConfigDevice.Open())
            {
                dev.Write(cfg);
            }
            Console.WriteLine("写入成功。");
            AudioConfig shown = cfg;
            try
            {
                Thread.Sleep(rangeChanged ? 500 : 150);
                using (HidConfigDevice dev2 = HidConfigDevice.Open()) shown = dev2.Read();
            }
            catch { }
            PrintConfig(shown);
            if (rangeChanged) Console.WriteLine("采样率允许范围已变更，设备已自动USB重枚举；若Windows属性页仍显示旧档位，请重新插拔USB。");
        }

        private static string RateOrUnknown(uint rate)
        {
            return rate == 0 ? "未知(重枚举中，请用 get 查询)" : AudioConfig.RateName(rate);
        }

        private static void PrintConfig(AudioConfig c)
        {
            Console.WriteLine("配置魔数/版本: C307 v" + AudioConfig.Version + "  校验和: OK");
            string outMclk = c.OutMclk
                ? ("开[PC6,256fs" + MclkRateNote(c.OutRate) + "]")
                : "关";
            Console.WriteLine("CH32 I2S2(输出/DAC) = Master(主机:CH32输出WS/CK/SD,外部DAC接收; 固定无从模式), MCLK={0}, 允许 {1} ~ {2}, 默认 {3}, 当前 {4}",
                outMclk, AudioConfig.Rates[c.OutMin], AudioConfig.Rates[c.OutMax],
                AudioConfig.Rates[c.OutDef], RateOrUnknown(c.OutRate));
            string adcMode = c.InSlave
                ? "Slave(从机:外部ADC输出WS/CK时钟输入CH32)"
                : "Master(主机:CH32输出WS/CK时钟,外部ADC跟随)";
            string single = c.InSingle ? ("单频率锁定[" + AudioConfig.Rates[c.InDef] + "]") : "范围可调";
            string inMclk = c.InSlave ? "关(Slave禁用)" : (c.InMclk ? ("开[PC7,256fs" + MclkRateNote(c.InRate) + "]") : "关");
            Console.WriteLine("CH32 I2S3(输入/ADC) = {0}, {1}, MCLK={2}, 最低 {3}, 最高 {4}, 默认 {5}, 当前 {6}",
                adcMode, single, inMclk, AudioConfig.Rates[c.InMin], AudioConfig.Rates[c.InMax],
                AudioConfig.Rates[c.InDef], RateOrUnknown(c.InRate));
        }

        private static string MclkRateNote(uint rate)
        {
            if (rate == 0) return "";
            if (rate == 48000 || rate == 96000)
                return ", 当前输出" + (rate == 48000 ? "12.288MHz" : "24.576MHz");
            return ", 当前" + (rate / 1000) + "k无法生成256fs已自动停用";
        }

        private static bool ParseMode(string s)
        {
            if (s == "master" || s == "m" || s == "0" || s == "主机") return false;
            if (s == "slave" || s == "s" || s == "1" || s == "从机") return true;
            throw new ArgumentException("模式必须是 master 或 slave");
        }

        private static bool ParseOnOff(string s)
        {
            if (s == "on" || s == "1" || s == "true" || s == "yes" || s == "开") return true;
            if (s == "off" || s == "0" || s == "false" || s == "no" || s == "关") return false;
            throw new ArgumentException("参数必须是 on 或 off");
        }

        private static int ParseRate(string s)
        {
            string t = s.Trim().ToLowerInvariant();
            if (t.EndsWith("hz")) t = t.Substring(0, t.Length - 2);
            if (t.EndsWith("k")) t = t.Substring(0, t.Length - 1);
            uint v;
            if (!uint.TryParse(t, out v)) throw new ArgumentException("无效采样率: " + s);
            if (v < 1000) v *= 1000;
            for (int i = 0; i < AudioConfig.Rates.Length; i++)
                if (AudioConfig.Rates[i] == v) return i;
            throw new ArgumentException("采样率仅支持 48000/96000/192000/384000");
        }
    }

    public class MainForm : Form
    {
        private ComboBox cbInMode;
        private ComboBox cbOutMin, cbOutMax, cbOutDef;
        private ComboBox cbInMin, cbInMax, cbInDef;
        private CheckBox chkInSingle, chkOutMclk, chkInMclk;
        private Label lblCurrent, lblStatus;
        private bool loading = false;

        public MainForm()
        {
            this.Text = "CH32V307 USBHS 音频配置";
            this.Font = new Font("Microsoft YaHei UI", 9F);
            this.ClientSize = new Size(760, 510);
            this.StartPosition = FormStartPosition.CenterScreen;
            this.FormBorderStyle = FormBorderStyle.FixedDialog;
            this.MaximizeBox = false;

            string[] modes = new string[] {
                "CH32 I2S3 = Master（主机：CH32输出WS/CK，外部ADC跟随）",
                "CH32 I2S3 = Slave（从机：外部ADC输出WS/CK输入CH32）"
            };
            string[] rateNames = new string[AudioConfig.Rates.Length];
            for (int i = 0; i < rateNames.Length; i++) rateNames[i] = AudioConfig.RateName(AudioConfig.Rates[i]);

            GroupBox gbOut = new GroupBox();
            gbOut.Text = "CH32 I2S2 输出 (DAC，CH32固定Master)";
            gbOut.Location = new Point(14, 12);
            gbOut.Size = new Size(732, 130);

            Label lbOutMode = new Label(); lbOutMode.Text = "CH32模式:"; lbOutMode.Location = new Point(20, 30); lbOutMode.Size = new Size(90, 24);
            Label lbOutModeVal = new Label(); lbOutModeVal.Text = "CH32 I2S2 = Master（主机：CH32输出WS/CK/SD给外部DAC，固定无从模式）";
            lbOutModeVal.Location = new Point(116, 30); lbOutModeVal.Size = new Size(600, 24);
            gbOut.Controls.Add(lbOutMode); gbOut.Controls.Add(lbOutModeVal);

            cbOutMin = MakeCombo(gbOut, "最低采样率:", 20, 64, 64, 216, rateNames);
            cbOutMax = MakeCombo(gbOut, "最高采样率:", 380, 64, 64, 216, rateNames);
            cbOutDef = MakeCombo(gbOut, "默认采样率:", 20, 64, 98, 216, rateNames);
            chkOutMclk = new CheckBox();
            chkOutMclk.Text = "可选MCLK输出(PC6, 256fs, 仅48k/96k)";
            chkOutMclk.Location = new Point(380, 98);
            chkOutMclk.Size = new Size(340, 24);
            gbOut.Controls.Add(chkOutMclk);

            GroupBox gbIn = new GroupBox();
            gbIn.Text = "CH32 I2S3 输入 (ADC)";
            gbIn.Location = new Point(14, 152);
            gbIn.Size = new Size(732, 204);

            Label lbInMode = new Label(); lbInMode.Text = "CH32模式:"; lbInMode.Location = new Point(20, 30); lbInMode.Size = new Size(90, 24);
            cbInMode = new ComboBox(); cbInMode.DropDownStyle = ComboBoxStyle.DropDownList;
            cbInMode.Location = new Point(116, 28); cbInMode.Size = new Size(540, 24);
            cbInMode.Items.AddRange(modes); cbInMode.SelectedIndex = 0;
            gbIn.Controls.Add(lbInMode); gbIn.Controls.Add(cbInMode);

            cbInMin = MakeCombo(gbIn, "最低采样率:", 20, 64, 64, 216, rateNames);
            cbInMax = MakeCombo(gbIn, "最高采样率:", 380, 64, 64, 216, rateNames);
            cbInDef = MakeCombo(gbIn, "默认采样率:", 20, 64, 98, 216, rateNames);

            chkInSingle = new CheckBox();
            chkInSingle.Text = "ADC单频率锁定(不允许系统更改CH32 I2S3采样率)";
            chkInSingle.Location = new Point(380, 96);
            chkInSingle.Size = new Size(350, 24);
            chkInSingle.Checked = false;
            gbIn.Controls.Add(chkInSingle);

            chkInMclk = new CheckBox();
            chkInMclk.Text = "可选MCLK输出到外部ADC(PC7, 256fs, 仅CH32 I2S3=Master且48k/96k)";
            chkInMclk.Location = new Point(116, 124);
            chkInMclk.Size = new Size(590, 24);
            gbIn.Controls.Add(chkInMclk);

            Label lbHint = new Label();
            lbHint.Text = "说明: 以上均为 CH32 侧 I2S 外设模式。CH32 I2S3=Slave(外部ADC提供WS/CK)时自动锁定单频率且不能输出MCLK；\nMCLK=256fs仅48k/96k可精确生成；192k/384k固件自动关闭MCLK输出(不影响I2S采样率)。";
            lbHint.Location = new Point(20, 154);
            lbHint.Size = new Size(690, 42);
            gbIn.Controls.Add(lbHint);

            lblCurrent = new Label();
            lblCurrent.Location = new Point(18, 364);
            lblCurrent.Size = new Size(724, 34);
            lblCurrent.Text = "当前实际采样率: -";

            Button btnRead = new Button(); btnRead.Text = "从设备读取"; btnRead.Location = new Point(18, 406); btnRead.Size = new Size(190, 44);
            Button btnWrite = new Button(); btnWrite.Text = "写入设备"; btnWrite.Location = new Point(228, 406); btnWrite.Size = new Size(190, 44);
            Button btnReset = new Button(); btnReset.Text = "恢复默认"; btnReset.Location = new Point(438, 406); btnReset.Size = new Size(190, 44);
            btnRead.Click += btnRead_Click;
            btnWrite.Click += btnWrite_Click;
            btnReset.Click += btnReset_Click;

            lblStatus = new Label(); lblStatus.Location = new Point(18, 468); lblStatus.Size = new Size(724, 24); lblStatus.Text = "就绪";

            cbInMode.SelectedIndexChanged += cbInMode_SelectedIndexChanged;
            chkInSingle.CheckedChanged += chkInSingle_CheckedChanged;
            cbInDef.SelectedIndexChanged += cbInDef_SelectedIndexChanged;

            this.Controls.AddRange(new Control[] { gbOut, gbIn, lblCurrent, lblStatus, btnRead, btnWrite, btnReset });
            this.Load += MainForm_Load;
        }

        private ComboBox MakeCombo(Control parent, string label, int labelX, int labelW, int y, int comboW, string[] items)
        {
            Label lb = new Label();
            lb.Text = label; lb.Location = new Point(labelX, y + 4); lb.Size = new Size(labelW + 26, 22);
            ComboBox cb = new ComboBox();
            cb.DropDownStyle = ComboBoxStyle.DropDownList;
            cb.Location = new Point(labelX + labelW + 26, y); cb.Size = new Size(comboW, 24);
            cb.Items.AddRange(items); cb.SelectedIndex = 0;
            parent.Controls.Add(lb); parent.Controls.Add(cb);
            return cb;
        }

        private void MainForm_Load(object sender, EventArgs e) { DoRead(); }

        private void btnRead_Click(object sender, EventArgs e) { DoRead(); }

        private void cbInMode_SelectedIndexChanged(object sender, EventArgs e)
        {
            if (loading) return;
            bool slave = cbInMode.SelectedIndex == 1;
            if (slave)
            {
                chkInSingle.Checked = true;
                chkInSingle.Enabled = false;
                chkInMclk.Checked = false;
                chkInMclk.Enabled = false;
            }
            else
            {
                chkInSingle.Enabled = true;
                chkInMclk.Enabled = true;
            }
            UpdateInSingleUi();
        }

        private void chkInSingle_CheckedChanged(object sender, EventArgs e)
        {
            if (loading) return;
            UpdateInSingleUi();
        }

        private void cbInDef_SelectedIndexChanged(object sender, EventArgs e)
        {
            if (loading) return;
            if (chkInSingle.Checked)
            {
                cbInMin.SelectedIndex = cbInDef.SelectedIndex;
                cbInMax.SelectedIndex = cbInDef.SelectedIndex;
            }
        }

        private void UpdateInSingleUi()
        {
            bool single = chkInSingle.Checked;
            cbInMin.Enabled = !single;
            cbInMax.Enabled = !single;
            if (single)
            {
                if (cbInDef.SelectedIndex >= 0)
                {
                    cbInMin.SelectedIndex = cbInDef.SelectedIndex;
                    cbInMax.SelectedIndex = cbInDef.SelectedIndex;
                }
            }
        }

        private void DoRead()
        {
            try
            {
                using (HidConfigDevice dev = HidConfigDevice.Open())
                {
                    AudioConfig c = dev.Read();
                    loading = true;
                    cbOutMin.SelectedIndex = c.OutMin; cbOutMax.SelectedIndex = c.OutMax; cbOutDef.SelectedIndex = c.OutDef;
                    cbInMode.SelectedIndex = c.InSlave ? 1 : 0;
                    chkInSingle.Enabled = !c.InSlave;
                    chkInSingle.Checked = c.InSingle;
                    cbInMin.SelectedIndex = c.InMin; cbInMax.SelectedIndex = c.InMax; cbInDef.SelectedIndex = c.InDef;
                    chkOutMclk.Checked = c.OutMclk;
                    chkInMclk.Enabled = !c.InSlave;
                    chkInMclk.Checked = c.InMclk;
                    loading = false;
                    UpdateInSingleUi();
                    lblCurrent.Text = string.Format("当前实际采样率: CH32 I2S2(输出) {0} Hz    CH32 I2S3(输入) {1} Hz", c.OutRate, c.InRate);
                    lblStatus.Text = "读取成功";
                }
            }
            catch (Exception ex)
            {
                loading = false;
                lblStatus.Text = "读取失败";
                MessageBox.Show(this, ex.Message, "读取失败", MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }

        private AudioConfig Collect()
        {
            AudioConfig c = new AudioConfig();
            c.InSlave = cbInMode.SelectedIndex == 1;
            c.InSingle = c.InSlave || chkInSingle.Checked;
            c.OutMclk = chkOutMclk.Checked;
            c.InMclk = (!c.InSlave) && chkInMclk.Checked;
            c.OutMin = cbOutMin.SelectedIndex; c.OutMax = cbOutMax.SelectedIndex; c.OutDef = cbOutDef.SelectedIndex;
            c.InDef = cbInDef.SelectedIndex;
            if (c.InSingle) { c.InMin = c.InDef; c.InMax = c.InDef; }
            else { c.InMin = cbInMin.SelectedIndex; c.InMax = cbInMax.SelectedIndex; }
            c.Validate();
            return c;
        }

        private void btnWrite_Click(object sender, EventArgs e)
        {
            try
            {
                AudioConfig oldCfg;
                using (HidConfigDevice dev = HidConfigDevice.Open()) oldCfg = dev.Read();
                AudioConfig cfg = Collect();
                bool rangeChanged = oldCfg.OutMin != cfg.OutMin || oldCfg.OutMax != cfg.OutMax ||
                                    oldCfg.InMin != cfg.InMin || oldCfg.InMax != cfg.InMax || oldCfg.InSingle != cfg.InSingle;
                using (HidConfigDevice dev = HidConfigDevice.Open()) dev.Write(cfg);
                lblStatus.Text = rangeChanged ? "写入成功，设备自动重枚举中..." : "写入成功";
                if (rangeChanged)
                {
                    MessageBox.Show(this, "采样率范围/单频率锁定已变更，设备会自动USB重枚举。\n若Windows声音属性页仍显示旧采样率档位，请重新插拔一次USB。", "配置已写入", MessageBoxButtons.OK, MessageBoxIcon.Information);
                }
            }
            catch (Exception ex)
            {
                lblStatus.Text = "写入失败";
                MessageBox.Show(this, ex.Message, "写入失败", MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }

        private void btnReset_Click(object sender, EventArgs e)
        {
            try
            {
                AudioConfig cfg = AudioConfig.Defaults();
                using (HidConfigDevice dev = HidConfigDevice.Open()) dev.Write(cfg);
                loading = true;
                cbOutMin.SelectedIndex = 0; cbOutMax.SelectedIndex = 3; cbOutDef.SelectedIndex = 2;
                cbInMode.SelectedIndex = 0;
                chkInSingle.Enabled = true;
                chkInSingle.Checked = false;
                cbInMin.SelectedIndex = 0; cbInMax.SelectedIndex = 3; cbInDef.SelectedIndex = 2;
                chkOutMclk.Checked = false;
                chkInMclk.Enabled = true;
                chkInMclk.Checked = false;
                loading = false;
                UpdateInSingleUi();
                lblStatus.Text = "已恢复默认配置";
            }
            catch (Exception ex)
            {
                loading = false;
                lblStatus.Text = "恢复默认失败";
                MessageBox.Show(this, ex.Message, "恢复默认失败", MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }
    }
}
