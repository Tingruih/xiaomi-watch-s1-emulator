// STM32U5 周邊（RM0456）：Application 階段才用到的部分。bootloader 用到的在 STM32U5.cs。
//   STM32U5_RTC    日曆（BCD TR/DR、SSR）、INIT 模式、Alarm A/B、wakeup timer、IRQ；起始時間可由 SetDateTime 指定
//   STM32U5_TAMP   備份暫存器（BKPxR），machine 重開機不清除
//   STM32U5_EXTI   RTSR/FTSR/IMR、RPR/FPR（寫 1 清除）、SWIER、EXTICR 選埠；GPIO 腳位邊緣 → 對應 EXTI 線 → NVIC
//   STM32U5_ADC    ADC4／ADC1 共用的簡化模型：ADEN/ADRDY、LDORDY、校正立即完成、ADSTART 立即轉換，
//                  值來自每個通道可設定的表（SetChannelValue）
//   STM32U5_GPDMA  GPDMA1：16 通道。記憶體到記憶體（SWREQ）在 EN 當下完成；周邊請求由周邊模型呼叫 Transfer()
//                  一次搬完整個 block（以通道的 CSAR/CDAR 是否等於周邊資料暫存器位址來配對）。不支援 linked-list
//                  （啟用時 CLLR 非 0 只計數 LinkedListStarts，11-28 起用來動態確認；SPI1 的 HAL 設定是 DMA_NORMAL）。
//   STM32U5_HSPI   HSPI1（XSPI）＋ AP Memory PSRAM：間接模式依命令與 AR 選取模式暫存器
//                  （MR0/MR4/MR8 寫後讀回一致）；SR 恆為 TCF|FTF、不 BUSY。memory-mapped 區由 repl 的 MappedMemory 提供。
//   STM32U5_IWDG   獨立看門狗：KR 鑰匙、PR/RLR/WINR/EWCR、LSI 32 kHz 計數、逾時重置並記 IWDGRSTF、依 OPTR 在 STOP/STANDBY 凍結
//   STM32U5_GPU2D  NemaGFX：執行 ring 與命令清單，支援矩形填色及 1:1 貼圖
//   STM32U5_I2C    I2C v2（與 F7 同 IP）：輪詢、中斷與 DMA 三種用法都支援；從端是通用暫存器裝置
//                  （AddRegisterDevice／SetRegisters），沒登記的位址回 NACK
// 由 watch_s1.resc 以 `include @renode/peripherals/STM32U5_APP.cs` 載入（在 STM32U5.cs 之後）。
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class STM32U5_RTC : STM32U5_RegisterFile
    {
        public STM32U5_RTC(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            now = new DateTime(2026, 1, 1, 8, 0, 0);
            // ck_apre = 32768 / (PREDIV_A + 1)；每個 ck_apre 週期 SSR 減 1，減到底（PREDIV_S）進位一秒
            tick = new LimitTimer(machine.ClockSource, 256, this, "rtc_tick", 1, Direction.Descending, true, WorkMode.Periodic, true);
            tick.LimitReached += OnTick;
            wakeup = new LimitTimer(machine.ClockSource, 1, this, "rtc_wut", 1, Direction.Descending, false, WorkMode.Periodic, true);
            wakeup.LimitReached += () => { SetFlag(WUTF); };
        }

        public GPIO IRQ { get; }

        // monitor：rtc SetDateTime "2026-11-24 18:00:00"
        public void SetDateTime(string value)
        {
            now = DateTime.Parse(value);
            ss = PredivS;
        }

        public string GetDateTime() => now.ToString("yyyy-MM-dd HH:mm:ss");

        public override void Reset()
        {
            // 備份網域：系統重開機不清除日曆
        }

        protected override uint ResetValue(long offset)
        {
            switch(offset)
            {
            case PRER: return 0x007F00FF;
            case WUTR: return 0xFFFF;
            default: return 0;
            }
        }

        protected override uint OnRead(long offset)
        {
            switch(offset)
            {
            case TR: return inInit ? Get(TR) : EncodeTime(now);
            case DR: return inInit ? Get(DR) : EncodeDate(now);
            case SSR: return ss;
            case ICSR:
                {
                    uint v = Get(ICSR) & (1u << 7);          // INIT
                    if(inInit) v |= 1u << 6;                  // INITF
                    v |= 1u << 5;                             // RSF
                    if(now.Year != 2000) v |= 1u << 4;        // INITS
                    v |= 1u << 2;                             // WUTWF
                    return v;
                }
            case SR: return sr;
            case MISR: return sr & EnabledMask();
            case SMISR: return 0;
            default: return Get(offset);
            }
        }

        protected override void OnWrite(long offset, uint value)
        {
            switch(offset)
            {
            case ICSR:
                {
                    var init = (value & (1u << 7)) != 0;
                    if(init && !inInit)
                    {
                        Set(TR, EncodeTime(now));
                        Set(DR, EncodeDate(now));
                    }
                    else if(!init && inInit)
                    {
                        now = Decode(Get(DR), Get(TR));
                        ss = PredivS;
                    }
                    inInit = init;
                    Set(ICSR, value & (1u << 7));
                    return;
                }
            case CR:
                Set(CR, value);
                UpdateWakeup();
                UpdateIrq();
                return;
            case WUTR:
                Set(WUTR, value & 0x1FFFF);
                UpdateWakeup();
                return;
            case PRER:
                Set(PRER, value & 0x7F7FFF);
                tick.Enabled = false;
                tick.Frequency = 32768UL / (((value >> 16) & 0x7F) + 1);
                tick.ResetValue();
                tick.Enabled = true;
                ss = PredivS;
                return;
            case SCR:
                sr &= ~(value & 0x7F);
                UpdateIrq();
                return;
            default:
                Set(offset, value);
                return;
            }
        }

        private uint PredivS => Get(PRER) & 0x7FFF;

        private void OnTick()
        {
            if(inInit)
            {
                return;
            }
            var second = false;
            if(ss == 0)
            {
                ss = PredivS;
                now = now.AddSeconds(1);
                second = true;
            }
            else
            {
                ss--;
            }
            var cr = Get(CR);
            if((cr & (1u << 8)) != 0 && AlarmMatch(Get(ALRMAR), Get(ALRMASSR), second))
            {
                SetFlag(ALRAF);
            }
            if((cr & (1u << 9)) != 0 && AlarmMatch(Get(ALRMBR), Get(ALRMBSSR), second))
            {
                SetFlag(ALRBF);
            }
        }

        // MASKSS = n：比對 SS[n-1:0]；0 表示不比次秒，只在秒進位時觸發
        private bool AlarmMatch(uint alarm, uint alarmSs, bool secondBoundary)
        {
            var maskss = (int)((alarmSs >> 24) & 0xF);
            if(maskss == 0)
            {
                if(!secondBoundary) return false;
            }
            else
            {
                var m = maskss >= 15 ? 0x7FFFu : (1u << maskss) - 1;
                if(((alarmSs ^ ss) & m) != 0) return false;
            }
            var t = EncodeTime(now);
            var d = EncodeDate(now);
            if((alarm & (1u << 7)) == 0 && ((alarm ^ t) & 0x7F) != 0) return false;            // 秒
            if((alarm & (1u << 15)) == 0 && ((alarm ^ t) & 0x7F00) != 0) return false;         // 分
            if((alarm & (1u << 23)) == 0 && ((alarm ^ t) & 0x7F0000) != 0) return false;       // 時
            if((alarm & (1u << 31)) == 0)
            {
                var wdsel = (alarm & (1u << 30)) != 0;
                var field = (alarm >> 24) & 0x3F;
                var actual = wdsel ? ((d >> 13) & 7) : (d & 0x3F);
                if(field != actual) return false;
            }
            return true;
        }

        private void SetFlag(uint flag)
        {
            sr |= flag;
            UpdateIrq();
        }

        private uint EnabledMask()
        {
            var cr = Get(CR);
            uint m = 0;
            if((cr & (1u << 12)) != 0) m |= ALRAF;
            if((cr & (1u << 13)) != 0) m |= ALRBF;
            if((cr & (1u << 14)) != 0) m |= WUTF;
            return m;
        }

        private void UpdateIrq()
        {
            IRQ.Set((sr & EnabledMask()) != 0);
        }

        private void UpdateWakeup()
        {
            var cr = Get(CR);
            var on = (cr & (1u << 10)) != 0;
            if(!on)
            {
                wakeup.Enabled = false;
                return;
            }
            var sel = cr & 7;
            ulong freq;
            ulong limit = (ulong)(Get(WUTR) & 0xFFFF) + 1;
            if(sel < 4)
            {
                freq = 32768UL >> (int)(4 - sel);
            }
            else
            {
                freq = 1;
                if(sel >= 6) limit += 0x10000;
            }
            wakeup.Enabled = false;
            wakeup.Frequency = freq;
            wakeup.Limit = limit;
            wakeup.ResetValue();
            wakeup.Enabled = true;
        }

        private static uint Bcd(int v) => (uint)(((v / 10) << 4) | (v % 10));

        private static int FromBcd(uint v) => (int)(((v >> 4) & 0xF) * 10 + (v & 0xF));

        private static uint EncodeTime(DateTime t) => (Bcd(t.Hour) << 16) | (Bcd(t.Minute) << 8) | Bcd(t.Second);

        private static uint EncodeDate(DateTime t)
        {
            var wd = (int)t.DayOfWeek;
            if(wd == 0) wd = 7;
            return (Bcd(t.Year % 100) << 16) | ((uint)wd << 13) | (Bcd(t.Month) << 8) | Bcd(t.Day);
        }

        private static DateTime Decode(uint dr, uint tr)
        {
            try
            {
                return new DateTime(2000 + FromBcd((dr >> 16) & 0xFF), Math.Max(1, FromBcd((dr >> 8) & 0x1F)), Math.Max(1, FromBcd(dr & 0x3F)),
                    FromBcd((tr >> 16) & 0x3F) % 24, FromBcd((tr >> 8) & 0x7F) % 60, FromBcd(tr & 0x7F) % 60);
            }
            catch(ArgumentOutOfRangeException)
            {
                return new DateTime(2000, 1, 1);
            }
        }

        private DateTime now;
        private uint ss = 0xFF;
        private bool inInit;
        private uint sr;
        private readonly LimitTimer tick;
        private readonly LimitTimer wakeup;

        private const uint ALRAF = 1, ALRBF = 2, WUTF = 4;
        private const long TR = 0x00, DR = 0x04, SSR = 0x08, ICSR = 0x0C, PRER = 0x10, WUTR = 0x14, CR = 0x18,
            ALRMAR = 0x40, ALRMASSR = 0x44, ALRMBR = 0x48, ALRMBSSR = 0x4C, SR = 0x50, MISR = 0x54, SMISR = 0x58, SCR = 0x5C;
    }

    public class STM32U5_TAMP : STM32U5_RegisterFile
    {
        public STM32U5_TAMP(IMachine machine) : base(machine) { }

        public override void Reset()
        {
            // 備份暫存器在系統重開機時保留
        }
    }

    // GPIO 埠的輸出 n 接 EXTI 輸入 (埠編號 × 16 + n)，repl：gpioPortB 的 [0-15] -> exti@[16-31]
    public class STM32U5_EXTI : STM32U5_RegisterFile, IGPIOReceiver, INumberedGPIOOutput
    {
        public STM32U5_EXTI(IMachine machine) : base(machine)
        {
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 16; i++)
            {
                c[i] = new GPIO();
            }
            Connections = c;
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void OnGPIO(int number, bool value)
        {
            var port = number / 16;
            var line = number % 16;
            var key = number;
            var old = levels.TryGetValue(key, out var o) && o;
            levels[key] = value;
            if(old == value || SelectedPort(line) != port)
            {
                return;
            }
            var bit = 1u << line;
            if(value && (Get(RTSR1) & bit) != 0)
            {
                Set(RPR1, Get(RPR1) | bit);
            }
            if(!value && (Get(FTSR1) & bit) != 0)
            {
                Set(FPR1, Get(FPR1) | bit);
            }
            Update();
        }

        public override void Reset()
        {
            base.Reset();
            Update();
        }

        protected override void OnWrite(long offset, uint value)
        {
            switch(offset)
            {
            case RPR1:
            case FPR1:
                Set(offset, Get(offset) & ~value);
                break;
            case SWIER1:
                Set(RPR1, Get(RPR1) | (value & 0xFFFF));
                break;
            default:
                Set(offset, value);
                break;
            }
            Update();
        }

        private int SelectedPort(int line)
        {
            var reg = Get(EXTICR1 + 4 * (line / 4));
            return (int)((reg >> (8 * (line % 4))) & 0xFF);
        }

        private void Update()
        {
            var pending = (Get(RPR1) | Get(FPR1)) & Get(IMR1);
            for(var i = 0; i < 16; i++)
            {
                Connections[i].Set((pending & (1u << i)) != 0);
            }
        }

        private readonly Dictionary<int, bool> levels = new Dictionary<int, bool>();
        private const long RTSR1 = 0x00, FTSR1 = 0x04, SWIER1 = 0x08, RPR1 = 0x0C, FPR1 = 0x10, EXTICR1 = 0x60, IMR1 = 0x80;
    }

    // ADC4（12 位元，CHSELR）與 ADC1（14 位元，SQR1）共用；common 暫存器（+0x300）也在同一個實例。
    public class STM32U5_ADC : STM32U5_RegisterFile
    {
        public STM32U5_ADC(IMachine machine, bool adc4 = true, ulong address = 0, STM32U5_GPDMA dma = null) : base(machine)
        {
            this.adc4 = adc4;
            this.address = address;
            this.dma = dma;
            IRQ = new GPIO();
            dmaTimer = new LimitTimer(machine.ClockSource, 1000, this, adc4 ? "adc4_dma" : "adc1_dma", 5, Direction.Descending, false, WorkMode.Periodic, true);
            dmaTimer.LimitReached += OnDmaTick;
        }

        public GPIO IRQ { get; }

        public override long Size => 0x400;

        public override void Reset()
        {
            base.Reset();
            dmaTimer.Enabled = false;
        }

        // monitor：adc4 SetChannelValue 9 2048
        public void SetChannelValue(int channel, int value)
        {
            values[channel] = (uint)value;
        }

        public int DefaultValue { get; set; } = 2048;

        protected override uint OnRead(long offset)
        {
            if(offset == DR)
            {
                Set(ISR, Get(ISR) & ~(EOC | EOS));
                UpdateIrq();
                return Get(DR);
            }
            if(offset == ISR)
            {
                var v = Get(ISR);
                var cr = Get(CR);
                if((cr & (1u << 28)) != 0) v |= 1u << 12;   // ADVREGEN → LDORDY
                if((cr & 1u) != 0) v |= ADRDY;
                return v;
            }
            return Get(offset);
        }

        protected override void OnWrite(long offset, uint value)
        {
            switch(offset)
            {
            case ISR:
                Set(ISR, Get(ISR) & ~value);
                UpdateIrq();
                return;
            case CFGR1:
                Set(CFGR1, value);
                if((value & 1u) == 0)
                {
                    dmaTimer.Enabled = false;
                }
                return;
            case CR:
                if((value & (1u << 1)) != 0)        // ADDIS
                {
                    value &= ~3u;
                    dmaTimer.Enabled = false;
                }
                if((value & (1u << 31)) != 0)       // ADCAL：立即完成
                {
                    value &= ~(1u << 31);
                    Set(CALFACT, 0x40);
                }
                if((value & (1u << 4)) != 0)        // ADSTP
                {
                    value &= ~((1u << 4) | (1u << 2));
                    dmaTimer.Enabled = false;
                }
                var start = (value & (1u << 2)) != 0;
                Set(CR, value & ~(1u << 2));
                if(start)
                {
                    if(dma != null && address != 0 && (Get(CFGR1) & 1u) != 0)
                    {
                        dmaTimer.ResetValue();
                        dmaTimer.Enabled = true;
                    }
                    else
                    {
                        Convert();
                    }
                }
                return;
            default:
                Set(offset, value);
                return;
            }
        }

        private List<int> ActiveChannels()
        {
            var chs = new List<int>();
            if(adc4 && (Get(CFGR1) & (1u << 21)) != 0)
            {
                var sel = Get(CHSELR);
                for(var i = 0; i < 8; i++)
                {
                    var ch = (int)((sel >> (4 * i)) & 0xF);
                    if(ch == 0xF) break;
                    chs.Add(ch);
                }
            }
            else if(adc4)
            {
                var sel = Get(CHSELR) & 0xFFFFFF;
                for(var ch = 0; ch < 24; ch++)
                {
                    if((sel & (1u << ch)) != 0) chs.Add(ch);
                }
            }
            else
            {
                chs.Add((int)((Get(SQR1) >> 6) & 0x1F));
            }
            if(chs.Count == 0) chs.Add(0);
            return chs;
        }

        private void OnDmaTick()
        {
            if(dma == null || address == 0 || (Get(CFGR1) & 1u) == 0)
            {
                dmaTimer.Enabled = false;
                return;
            }
            var chs = ActiveChannels();
            var idx = 0;
            var beats = dma.Transfer(address + (ulong)DR, true, () =>
            {
                var ch = chs[idx++ % chs.Count];
                var v = values.TryGetValue(ch, out var val) ? val : (uint)DefaultValue;
                Set(DR, v);
                return v;
            }, null);
            if(beats < 0 || (Get(CFGR1) & 2u) == 0) // 無通道就緒或非 circular DMA
            {
                dmaTimer.Enabled = false;
            }
        }

        private void Convert()
        {
            var ch = ActiveChannels()[0];
            Set(DR, values.TryGetValue(ch, out var v) ? v : (uint)DefaultValue);
            Set(ISR, Get(ISR) | EOC | EOS | (1u << 1));   // EOSMP
            UpdateIrq();
        }

        private void UpdateIrq()
        {
            IRQ.Set((Get(ISR) & Get(IER) & 0x7FF) != 0);
        }

        private readonly bool adc4;
        private readonly ulong address;
        private readonly STM32U5_GPDMA dma;
        private readonly LimitTimer dmaTimer;
        private readonly Dictionary<int, uint> values = new Dictionary<int, uint>();
        private const uint ADRDY = 1, EOC = 4, EOS = 8;
        private const long ISR = 0x00, IER = 0x04, CR = 0x08, CFGR1 = 0x0C, CHSELR = 0x28, SQR1 = 0x30, DR = 0x40, CALFACT = 0xC4;
    }

    public class STM32U5_GPDMA : STM32U5_RegisterFile, INumberedGPIOOutput
    {
        public STM32U5_GPDMA(IMachine machine) : base(machine)
        {
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < Channels; i++)
            {
                c[i] = new GPIO();
            }
            Connections = c;
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public override long Size => 0x1000;

        public event Action ChannelEnabled;

        // 啟用時 CLLR 非 0（linked-list）的次數與通道；0 表示目前情境沒有用到 linked-list（hooks.report_dma 印出）
        public int LinkedListStarts { get; private set; }
        public string LinkedListChannels { get; private set; } = "";

        // 周邊模型呼叫：找一個已啟用、來源（fromPeripheral）或目的位址等於 periphAddr 的通道，把整個 block 搬完。
        // read／write 一次處理一個 beat（寬度依通道的周邊端資料寬度）。回傳搬了幾個 beat，沒有可用通道回傳 -1。
        public int Transfer(ulong periphAddr, bool fromPeripheral, Func<uint> read, Action<uint> write)
        {
            periphAddr &= 0xEFFFFFFF;
            for(var ch = 0; ch < Channels; ch++)
            {
                var b = Base(ch);
                if((Get(b + CCR) & 1) == 0)
                {
                    continue;
                }
                var sar = Get(b + CSAR) & 0xEFFFFFFF;
                var dar = Get(b + CDAR) & 0xEFFFFFFF;
                if(fromPeripheral ? sar != periphAddr : dar != periphAddr)
                {
                    continue;
                }
                var tr1 = Get(b + CTR1);
                var sw = 1 << (int)(tr1 & 3);
                var dw = 1 << (int)((tr1 >> 16) & 3);
                var sinc = (tr1 & (1u << 3)) != 0;
                var dinc = (tr1 & (1u << 19)) != 0;
                var bytes = (int)(Get(b + CBR1) & 0xFFFF);
                var width = fromPeripheral ? sw : dw;
                var beats = bytes / Math.Max(1, width);
                ulong s = Get(b + CSAR), d = Get(b + CDAR);
                for(var i = 0; i < beats; i++)
                {
                    if(fromPeripheral)
                    {
                        WriteMem(d, read(), dw);
                        if(dinc) d += (ulong)dw;
                    }
                    else
                    {
                        write(ReadMem(s, sw));
                        if(sinc) s += (ulong)sw;
                    }
                }
                Complete(ch);
                return beats;
            }
            return -1;
        }

        // MISR（+0x0C）：每個通道一個位元，(CSR 旗標 & CCR 中斷致能) != 0。HAL_DMA_IRQHandler（0x082985D6）先查它，
        // 沒有對應位元就直接返回、不清旗標。SMISR（+0x10）：韌體不用 secure 通道，恆為 0。
        protected override uint OnRead(long offset)
        {
            if(offset == MISR)
            {
                uint m = 0;
                for(var ch = 0; ch < Channels; ch++)
                {
                    var b = Base(ch);
                    if((((Get(b + CSR) >> 8) & (Get(b + CCR) >> 8)) & 0x7F) != 0)
                    {
                        m |= 1u << ch;
                    }
                }
                return m;
            }
            if(offset == SMISR)
            {
                return 0;
            }
            return Get(offset);
        }

        protected override uint ResetValue(long offset)
        {
            if(offset >= 0x50 && ((offset - 0x50) % 0x80) == CSR)
            {
                return 1;   // IDLEF
            }
            return 0;
        }

        protected override void OnWrite(long offset, uint value)
        {
            if(offset < 0x50)
            {
                Set(offset, value);
                return;
            }
            var ch = (int)((offset - 0x50) / 0x80);
            var reg = (offset - 0x50) % 0x80;
            var b = Base(ch);
            switch(reg)
            {
            case CFCR:
                Set(b + CSR, Get(b + CSR) & ~(value & 0x7F00));
                UpdateIrq(ch);
                return;
            case CCR:
                if((value & 2) != 0)     // RESET
                {
                    Set(b + CCR, 0);
                    Set(b + CLLR, 0);
                    Set(b + CSR, 1);
                    UpdateIrq(ch);
                    return;
                }
                if((value & 4) != 0)     // SUSP：立即暫停
                {
                    Set(b + CSR, Get(b + CSR) | (1u << 13) | 1);
                }
                var wasOn = (Get(b + CCR) & 1) != 0;
                Set(b + CCR, value);
                if((value & 1) != 0 && !wasOn)
                {
                    if(Get(b + CLLR) != 0)
                    {
                        // linked-list 啟動（RM0456 / IDA 0x08299874、0x0829A20C）：依 CLLR 更新位元載入節點
                        LinkedListStarts++;
                        if(!LinkedListChannels.Contains($"{ch};")) LinkedListChannels += $"{ch};";
                        LoadLinkedListNode(ch);
                    }
                    Set(b + CSR, Get(b + CSR) & ~1u);
                    if((Get(b + CTR2) & (1u << 9)) != 0)    // SWREQ：記憶體到記憶體
                    {
                        MemToMem(ch);
                    }
                    else
                    {
                        ChannelEnabled?.Invoke();
                    }
                }
                else if((value & 1) == 0)
                {
                    Set(b + CSR, Get(b + CSR) | 1);
                }
                UpdateIrq(ch);
                return;
            default:
                Set(offset, value);
                return;
            }
        }

        private bool LoadLinkedListNode(int ch)
        {
            var b = Base(ch);
            var cllr = Get(b + CLLR);
            if(cllr == 0) return false;
            ulong ptr = (Get(b + CLBAR) & 0xFFFF0000u) | (cllr & 0xFFFCu);
            if((cllr & (1u << 31)) != 0) { Set(b + CTR1, ReadMem(ptr, 4)); ptr += 4; }
            if((cllr & (1u << 30)) != 0) { Set(b + CTR2, ReadMem(ptr, 4)); ptr += 4; }
            if((cllr & (1u << 29)) != 0) { Set(b + CBR1, ReadMem(ptr, 4)); ptr += 4; }
            if((cllr & (1u << 28)) != 0) { Set(b + CSAR, ReadMem(ptr, 4)); ptr += 4; }
            if((cllr & (1u << 27)) != 0) { Set(b + CDAR, ReadMem(ptr, 4)); ptr += 4; }
            if((cllr & (1u << 26)) != 0) { Set(b + CTR3, ReadMem(ptr, 4)); ptr += 4; }
            if((cllr & (1u << 25)) != 0) { Set(b + CBR2, ReadMem(ptr, 4)); ptr += 4; }
            if((cllr & (1u << 16)) != 0) { Set(b + CLLR, ReadMem(ptr, 4)); }
            else { Set(b + CLLR, 0); }
            return true;
        }

        private void MemToMem(int ch)
        {
            var b = Base(ch);
            var tr1 = Get(b + CTR1);
            var sw = 1 << (int)(tr1 & 3);
            var dw = 1 << (int)((tr1 >> 16) & 3);
            var sinc = (tr1 & (1u << 3)) != 0;
            var dinc = (tr1 & (1u << 19)) != 0;
            var bytes = (int)(Get(b + CBR1) & 0xFFFF);
            ulong s = Get(b + CSAR), d = Get(b + CDAR);
            for(var i = 0; i < bytes / sw; i++)
            {
                WriteMem(d, ReadMem(s, sw), dw);
                if(sinc) s += (ulong)sw;
                if(dinc) d += (ulong)dw;
            }
            Complete(ch);
        }

        private void Complete(int ch)
        {
            var b = Base(ch);
            if(Get(b + CLLR) != 0)
            {
                LoadLinkedListNode(ch);
                Set(b + CSR, Get(b + CSR) | (1u << 8) | (1u << 9));   // TCF、HTF（circular 保持 EN=1、IDLEF=0）
                UpdateIrq(ch);
                return;
            }
            Set(b + CBR1, Get(b + CBR1) & ~0xFFFFu);
            Set(b + CCR, Get(b + CCR) & ~1u);
            Set(b + CSR, Get(b + CSR) | (1u << 8) | (1u << 9) | 1);   // TCF、HTF、IDLEF
            UpdateIrq(ch);
        }

        private void UpdateIrq(int ch)
        {
            var b = Base(ch);
            var flags = (Get(b + CSR) >> 8) & 0x7F;
            var ie = (Get(b + CCR) >> 8) & 0x7F;
            Connections[ch].Set((flags & ie) != 0);
        }

        private uint ReadMem(ulong a, int w)
        {
            var bus = machine.SystemBus;
            switch(w)
            {
            case 1: return bus.ReadByte(a);
            case 2: return bus.ReadWord(a);
            default: return bus.ReadDoubleWord(a);
            }
        }

        private void WriteMem(ulong a, uint v, int w)
        {
            var bus = machine.SystemBus;
            switch(w)
            {
            case 1: bus.WriteByte(a, (byte)v); break;
            case 2: bus.WriteWord(a, (ushort)v); break;
            default: bus.WriteDoubleWord(a, v); break;
            }
        }

        private static long Base(int ch) => 0x50 + 0x80 * ch;

        private const int Channels = 16;
        private const long MISR = 0x0C, SMISR = 0x10;
        private const long CLBAR = 0x00, CFCR = 0x0C, CSR = 0x10, CCR = 0x14, CTR1 = 0x40, CTR2 = 0x44, CBR1 = 0x48, CSAR = 0x4C, CDAR = 0x50, CTR3 = 0x58, CBR2 = 0x5C, CLLR = 0x7C;
    }

    // 通用 I²C 從端：先寫暫存器位址（1 或 2 bytes，大端序），之後的寫入存進暫存器、讀取從該位址連續讀出。
    public class STM32U5_I2CRegisterDevice
    {
        public STM32U5_I2CRegisterDevice(int addressBytes)
        {
            this.addressBytes = addressBytes;
        }

        public virtual void Start(bool read)
        {
            if(!read)
            {
                received = 0;
            }
        }

        public virtual void Write(byte b)
        {
            if(received < addressBytes)
            {
                pointer = (received == 0) ? b : ((pointer << 8) | b);
                received++;
                return;
            }
            Registers[pointer] = b;
            Writes.Add(Tuple.Create(pointer, b));
            OnRegisterWrite(pointer, b);
            pointer++;
        }

        public virtual byte Read()
        {
            var v = OnRegisterRead(pointer) ?? (Registers.TryGetValue(pointer, out var b) ? b : (byte)0);
            pointer++;
            return v;
        }

        // 子類別（有晶片行為的從端）覆寫
        protected virtual void OnRegisterWrite(int reg, byte value) { }
        protected virtual byte? OnRegisterRead(int reg) => null;
        public virtual void Finish() { }

        public readonly Dictionary<int, byte> Registers = new Dictionary<int, byte>();
        public readonly List<Tuple<int, byte>> Writes = new List<Tuple<int, byte>>();
        private readonly int addressBytes;
        private int received;
        private int pointer;
    }

    // Parade 525b (Application 0x082BD178–0x082BEA50, 0x082C4078–0x082C4338).
    internal sealed class STM32U5_ParadeTouch : STM32U5_I2CRegisterDevice
    {
        public STM32U5_ParadeTouch(STM32U5_GPIO interruptPort, STM32U5_GPIO resetPort) : base(0)
        {
            this.interruptPort = interruptPort;
            interruptPort.Drive(4, true);
            resetPort.PinChanged += (pin, high) =>
            {
                if(pin != 10) return;
                packets.Clear();
                readPacket = Empty;
                offset = 0;
                easyWake = false;
                if(high)
                {
                    Queue(new byte[] { 0, 0 }); // Reset sentinel read by pt_flush_bus.
                }
                else
                {
                    interruptPort.Drive(4, true);
                }
            };
        }

        public override void Start(bool read)
        {
            reading = read;
            offset = 0;
            if(read)
            {
                readPacket = packets.Count == 0 ? Empty : packets.Peek();
            }
            else
            {
                command.Clear();
            }
        }

        public override void Write(byte value) => command.Add(value);

        public override byte Read() => offset < readPacket.Length ? readPacket[offset++] : (byte)0;

        public override void Finish()
        {
            if(!reading)
            {
                Reply();
                command.Clear();
                return;
            }
            // A two-byte length read leaves the packet queued for a new read from byte zero.
            if(packets.Count == 0 || !ReferenceEquals(packets.Peek(), readPacket) || offset < readPacket.Length) return;
            packets.Dequeue();
            interruptPort.Drive(4, true);
            if(packets.Count != 0) interruptPort.Drive(4, false);
        }

        public void Point(int x, int y, int eventId)
        {
            if(x < 0 || x >= 466 || y < 0 || y >= 466 || eventId < 1 || eventId > 3)
            {
                throw new ArgumentException("Touch expects coordinates 0–465 and event 1 (down), 2 (move) or 3 (up)");
            }
            if(easyWake) return;
            var report = new byte[17];
            report[0] = (byte)report.Length;
            report[2] = 1;
            report[5] = 1;
            report[8] = (byte)(eventId << 5 | 1);
            Put16(report, 9, x);
            Put16(report, 11, y);
            Queue(report);
        }

        public bool DoubleTap()
        {
            if(!easyWake) return false;
            Queue(new byte[] { 4, 0, 4, 1 });
            return true;
        }

        private void Reply()
        {
            if(command.Count == 2 && command[0] == 1 && command[1] == 0)
            {
                Queue(new byte[] { 3, 0, 0xF7 }); // HID descriptor report ID: operational mode.
                return;
            }
            if(command.Count == 4 && command[0] == 5 && command[1] == 0
                && command[2] == 1 && command[3] == 8)
            {
                Queue(new byte[] { 5, 0, 0xF0, 0, 8 });
                return;
            }
            if(command.Count < 7 || command[0] != 4 || command[1] != 0 || command[4] != 0x2F
                || (command[2] | command[3] << 8) != command.Count - 2) return;
            var opcode = command[6];
            byte[] packet;
            switch(opcode)
            {
            case 0x02:
                packet = new byte[35];
                // xin_li at resource base 0x100, header bytes +2/+8/+16 (IDA 0x082BEDBC, 0x082BEC84).
                packet[9] = 0x01;
                packet[10] = 0x0A;
                Put16(packet, 11, 0x800B);
                Put16(packet, 13, 0x0F28);
                Put16(packet, 15, 0x000B);
                Put16(packet, 31, 2); // POST: config CRC passed.
                break;
            case 0x03:
            case 0x04:
                packet = new byte[5];
                break;
            case 0x09:
                if(command.Count != 8 || command[7] != 0) return;
                easyWake = true;
                packet = new byte[5];
                break;
            case 0x20:
                if(command.Count != 8 || command[7] != 0) return;
                packet = new byte[10]; // block 0: status 0, matching calculated/stored CRC.
                break;
            case 0x22:
                if(command.Count != 12 || command[7] != 0 || command[8] != 0
                    || command[9] != 20 || command[10] != 0 || command[11] != 1) return;
                packet = new byte[32]; // 10-byte header + 20-byte block + 2-byte CRC field.
                packet[6] = 1;
                packet[7] = 20;
                Array.Copy(Manufacturer, 0, packet, 14, Manufacturer.Length);
                break;
            default:
                return;
            }
            packet[0] = (byte)packet.Length;
            packet[2] = 0x1F;
            packet[4] = opcode;
            Queue(packet);
        }

        private void Queue(byte[] packet)
        {
            packets.Enqueue(packet);
            interruptPort.Drive(4, false);
        }

        private static void Put16(byte[] data, int index, int value)
        {
            data[index] = (byte)value;
            data[index + 1] = (byte)(value >> 8);
        }

        private static readonly byte[] Empty = { 2, 0 };
        private static readonly byte[] Manufacturer = {
            0x78, 0x69, 0x6E, 0x6C, 0x69, 0xFF, 0xFF, 0xFF,
            0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
        };
        private readonly STM32U5_GPIO interruptPort;
        private readonly Queue<byte[]> packets = new Queue<byte[]>();
        private readonly List<byte> command = new List<byte>();
        private byte[] readPacket = Empty;
        private int offset;
        private bool reading, easyWake;
    }

    // NXP PN548（I2C5 0x28，PA0 EXTI0 上升緣 IRQ，PI6 VEN；IDA 0x081640F8、0x0817E854、0x081836F4、0x0827D4D4）。
    // 最低版 NCI 2.0 回應器：回報預期韌體版本 0x011060 並回應核心設定與 NFCEE 探索，讓 seapi_init_adaptation()
    // 依原廠流程成功退出並釋放 NFC 相關 stop semaphore。
    internal sealed class STM32U5_PN548 : STM32U5_I2CRegisterDevice
    {
        public STM32U5_PN548(IMachine machine, IPeripheral owner, STM32U5_GPIO irqPort, STM32U5_GPIO venPort = null) : base(0)
        {
            this.irqPort = irqPort;
            irqPort.Drive(0, false);
            irqTimer = new LimitTimer(machine.ClockSource, 1000, owner, "pn548_irq", 1, Direction.Descending, false, WorkMode.OneShot, true);
            irqTimer.LimitReached += () =>
            {
                if(packets.Count > 0) irqPort.Drive(0, true);
            };
            if(venPort != null)
            {
                venPort.PinChanged += (pin, high) =>
                {
                    if(pin != 6 || high) return;
                    packets.Clear();
                    readPacket = null;
                    offset = 0;
                    irqTimer.Enabled = false;
                    irqPort.Drive(0, false);
                };
            }
        }

        public override void Start(bool read)
        {
            reading = read;
            if(read)
            {
                if(readPacket == null && packets.Count > 0)
                {
                    readPacket = packets.Peek();
                    offset = 0;
                }
            }
            else
            {
                command.Clear();
            }
        }

        public override void Write(byte value) => command.Add(value);

        public override byte Read()
        {
            if(readPacket != null && offset < readPacket.Length)
            {
                return readPacket[offset++];
            }
            return 0;
        }

        public override void Finish()
        {
            if(!reading)
            {
                HandleCommand();
                command.Clear();
                return;
            }
            if(readPacket != null && offset >= readPacket.Length)
            {
                if(packets.Count > 0 && ReferenceEquals(packets.Peek(), readPacket))
                {
                    packets.Dequeue();
                }
                readPacket = null;
                offset = 0;
                irqPort.Drive(0, false);
                if(packets.Count > 0)
                {
                    ScheduleIrq();
                }
            }
        }

        private void HandleCommand()
        {
            if(command.Count < 3) return;
            var mt = (command[0] >> 5) & 7;
            var gid = command[0] & 0xF;
            var oid = command[1] & 0x3F;
            if(mt != 1) return;

            if(gid == 0 && oid == 0) // CORE_RESET_CMD
            {
                Queue(new byte[] { 0x40, 0x00, 0x01, 0x00 });
                Queue(new byte[] { 0x60, 0x00, 0x09, 0x02, 0x01, 0x20, 0x00, 0x04, 0x51, 0x01, 0x10, 0x60 });
                return;
            }
            if(gid == 0 && oid == 1) // CORE_INIT_CMD
            {
                // 未實作 eSE/HCI 靜態連線：CORE_RESET_NTF 已回報預期韌體版本 0x011060，
                // CORE_INIT_RSP 回 NCI_STATUS_FAILED (0x03) 讓 seapi_init_adaptation() 迅速結束
                // （無 I2C 逾時，不觸發強制燒寫），釋放全部 NFC stop semaphore。
                Queue(new byte[] { 0x40, 0x01, 0x01, 0x03 });
                return;
            }
            if(gid == 0 && oid == 2) // CORE_SET_CONFIG_CMD
            {
                StoreConfig();
                Queue(new byte[] { 0x40, 0x02, 0x02, 0x00, 0x00 });
                return;
            }
            if(gid == 0 && oid == 3) // CORE_GET_CONFIG_CMD
            {
                ReplyGetConfig();
                return;
            }
            if(gid == 2 && oid == 0) // NFCEE_DISCOVER_CMD
            {
                Queue(new byte[] { 0x42, 0x00, 0x02, 0x00, 0x00 });
                return;
            }
            Queue(new byte[] { (byte)(0x40 | gid), (byte)oid, 0x01, 0x00 });
        }

        private void StoreConfig()
        {
            if(command.Count < 4) return;
            var pos = 4;
            var count = command[3];
            for(var i = 0; i < count && pos < command.Count; i++)
            {
                var key = (int)command[pos++];
                if(key == 0xA0 && pos < command.Count) key = (key << 8) | command[pos++];
                if(pos >= command.Count) break;
                var len = command[pos++];
                if(pos + len > command.Count) break;
                var val = new byte[len];
                for(var j = 0; j < len; j++) val[j] = command[pos++];
                config[key] = val;
            }
        }

        private void ReplyGetConfig()
        {
            // 未實作 eSE/HCI 通道：對 HCI NV 查詢 (0xA014) 回 NCI_STATUS_FAILED (0x03)，
            // 讓 nfa_hci_startup (0x08174FF0) 立即結束而非永久等待靜態 HCI 連線。
            if(command.Count >= 6 && command[3] == 1 && command[4] == 0xA0 && command[5] == 0x14)
            {
                // sub_817304C 先比對 a3[6]==0x14 再讀狀態 a3[3]，須帶完整參數頭才進 0x512 失敗分支。
                Queue(new byte[] { 0x40, 0x03, 0x05, 0x03, 0x01, 0xA0, 0x14, 0x00 });
                return;
            }
            var payload = new List<byte> { 0x00, 0x00 };
            var count = command.Count > 3 ? command[3] : 0;
            var pos = 4;
            byte outCount = 0;
            for(var i = 0; i < count && pos < command.Count; i++)
            {
                var b0 = command[pos++];
                var key = (int)b0;
                var isExt = b0 == 0xA0 && pos < command.Count;
                byte b1 = 0;
                if(isExt)
                {
                    b1 = command[pos++];
                    key = (key << 8) | b1;
                }
                byte[] val;
                if(!config.TryGetValue(key, out val))
                {
                    if(key == 0xA011) val = new byte[8];
                    else if(key == 0xA085) val = new byte[4];
                    else val = new byte[] { 0x00 };
                }
                payload.Add(b0);
                if(isExt) payload.Add(b1);
                payload.Add((byte)val.Length);
                payload.AddRange(val);
                outCount++;
            }
            payload[1] = outCount;
            var pkt = new byte[3 + payload.Count];
            pkt[0] = 0x40;
            pkt[1] = 0x03;
            pkt[2] = (byte)payload.Count;
            payload.CopyTo(pkt, 3);
            Queue(pkt);
        }

        private void Queue(byte[] packet)
        {
            var wasEmpty = packets.Count == 0 && readPacket == null;
            packets.Enqueue(packet);
            if(wasEmpty)
            {
                ScheduleIrq();
            }
        }

        private void ScheduleIrq()
        {
            irqTimer.Enabled = false;
            irqTimer.Limit = 1;
            irqTimer.ResetValue();
            irqTimer.Enabled = true;
        }

        private readonly STM32U5_GPIO irqPort;
        private readonly LimitTimer irqTimer;
        private readonly Queue<byte[]> packets = new Queue<byte[]>();
        private readonly List<byte> command = new List<byte>();
        private readonly Dictionary<int, byte[]> config = new Dictionary<int, byte[]>();
        private byte[] readPacket;
        private int offset;
        private bool reading;
    }

    // Dialog DA9168 充電 IC（I2C1 0x68，1-byte 暫存器位址，PJ10 EXTI10 下降緣中斷；
    // IDA 0x08108D7C、0x08108E0C、0x08109590、0x08283FA8、0x082B04F8）。
    // 預設未充電（reg 0x00=0x01 僅電池在位、reg 0x03=0x00、PJ10 閒置拉高）；
    // reg 0x05..0x09 為 W1C 事件暫存器，清零後釋放 PJ10 回高電位。
    internal sealed class STM32U5_DA9168 : STM32U5_I2CRegisterDevice
    {
        public STM32U5_DA9168(STM32U5_GPIO irqPort) : base(1)
        {
            this.irqPort = irqPort;
            Registers[0x00] = 0x01; // STATUS_A: bit 0 = BAT present, bit 3 = VBUS absent
            Registers[0x03] = 0x00; // STATUS_D: phase 0 (not charging)
            irqPort.Drive(10, true);
        }

        public void SetCharging(bool attached)
        {
            phaseInterruptPending = false;
            Registers[0x00] = (byte)(attached ? 0x09 : 0x01); // bit 3 = VBUS, bit 0 = BAT
            Registers[0x03] = (byte)(attached ? 0x02 : 0x00); // bit 1 = phase 4 (CV, 實機 sta 2,phase 4)
            events[0] |= 0x08; // EVENT_A bit 3: VBUS 狀態變更
            Registers[0x05] = events[0];
            // 若前一次中斷尚未清除（測試或快速連發），先拉高再拉低確保 EXTI10 下降緣
            irqPort.Drive(10, true);
            UpdateIrq();
        }

        public void SetChargePhase(int phase)
        {
            if(phase < 1 || phase > 5) throw new ArgumentOutOfRangeException(nameof(phase));
            if((Registers[0x00] & 0x08) == 0) throw new InvalidOperationException("Charge phase requires VBUS");
            var status = (byte)(1 << (5 - phase)); // 0x08108E0C
            if(Registers[0x03] == status) return;
            Registers[0x03] = status;
            // The driver clears EVENT_A..E as a block and reads phase separately.
            // Signal the phase change until STATUS_D is polled, without inventing an EVENT bit.
            phaseInterruptPending = true;
            irqPort.Drive(10, true);
            UpdateIrq();
        }

        protected override byte? OnRegisterRead(int reg)
        {
            if(reg == 0x03 && phaseInterruptPending)
            {
                phaseInterruptPending = false;
                UpdateIrq();
            }
            if(reg >= 0x05 && reg <= 0x09)
            {
                return events[reg - 0x05];
            }
            return null;
        }

        protected override void OnRegisterWrite(int reg, byte value)
        {
            if(reg >= 0x05 && reg <= 0x09)
            {
                var idx = reg - 0x05;
                events[idx] &= (byte)~value;
                Registers[reg] = events[idx];
                UpdateIrq();
            }
        }

        private void UpdateIrq()
        {
            var pending = phaseInterruptPending;
            for(var i = 0; i < events.Length; i++)
            {
                if(events[i] != 0)
                {
                    pending = true;
                    break;
                }
            }
            irqPort.Drive(10, !pending);
        }

        private bool phaseInterruptPending;

        private readonly STM32U5_GPIO irqPort;
        private readonly byte[] events = new byte[5];
    }

    public class STM32U5_I2C : STM32U5_RegisterFile
    {
        public STM32U5_I2C(IMachine machine, ulong address, STM32U5_GPDMA dma = null) : base(machine)
        {
            EventIRQ = new GPIO();
            ErrorIRQ = new GPIO();
            this.address = address;
            this.dma = dma;
            reloadTimer = new LimitTimer(machine.ClockSource, 1000000, this, "i2c_reload", 10, Direction.Descending, false, WorkMode.OneShot, true);
            reloadTimer.LimitReached += () =>
            {
                reloadPending = false;
                TryDma();
            };
            if(dma != null)
            {
                dma.ChannelEnabled += TryDma;
            }
        }

        public GPIO EventIRQ { get; }
        public GPIO ErrorIRQ { get; }

        // monitor：i2c1 AddRegisterDevice 0x64 1
        // monitor：i2c1 AddCW2218 0x64（電量計，有初始化行為；見 STM32U5_CW2218）
        public void AddCW2218(int address7)
        {
            devices[address7] = new STM32U5_CW2218();
        }

        public void SetCW2218Soc(int address7, int percent)
        {
            GetCW2218(address7).SocPercent = percent;
        }

        public void SetCW2218Measurement(int address7, int percent, int millivolts, int deciCelsius)
        {
            GetCW2218(address7).SetMeasurement(percent, millivolts, deciCelsius);
        }

        private STM32U5_CW2218 GetCW2218(int address7)
        {
            if(!devices.TryGetValue(address7, out var device) || !(device is STM32U5_CW2218 gauge))
            {
                throw new ArgumentException("No CW2218 at this I2C address");
            }
            return gauge;
        }

        public void AddRegisterDevice(int address7, int addressBytes)
        {
            devices[address7] = new STM32U5_I2CRegisterDevice(addressBytes);
        }

        public void AddParadeTouch(STM32U5_GPIO interruptPort, STM32U5_GPIO resetPort)
        {
            if(touch != null) return;
            touch = new STM32U5_ParadeTouch(interruptPort, resetPort);
            devices.Add(0x24, touch);
        }

        public void AddPN548(int address7, STM32U5_GPIO irqPort, STM32U5_GPIO venPort = null)
        {
            devices[address7] = new STM32U5_PN548(machine, this, irqPort, venPort);
        }

        public void AddDA9168(int address7, STM32U5_GPIO irqPort)
        {
            da9168 = new STM32U5_DA9168(irqPort);
            devices[address7] = da9168;
        }

        public void SetCharging(bool attached)
        {
            if(da9168 == null) throw new InvalidOperationException("Attach the DA9168 model with AddDA9168 first");
            da9168.SetCharging(attached);
        }

        public void SetChargePhase(int phase)
        {
            if(da9168 == null) throw new InvalidOperationException("Attach the DA9168 model with AddDA9168 first");
            da9168.SetChargePhase(phase);
        }

        public void TouchPoint(int x, int y, int eventId) => GetTouch().Point(x, y, eventId);

        public bool TouchDoubleTap() => GetTouch().DoubleTap();

        private STM32U5_ParadeTouch GetTouch()
        {
            if(touch == null) throw new InvalidOperationException("Attach the Parade model with AddParadeTouch first");
            return touch;
        }

        // monitor：i2c1 SetRegisters 0x64 0x00 "0x01 0x02"（從 reg 起連續寫入）
        public void SetRegisters(int address7, int reg, string bytes)
        {
            var dev = devices[address7];
            foreach(var tok in bytes.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                dev.Registers[reg++] = (byte)System.Convert.ToInt32(tok, 16);
            }
        }

        // 列出某個從端被寫入過的 (reg, value)，除錯用
        public string DumpWrites(int address7)
        {
            return string.Join(" ", devices[address7].Writes.Select(t => string.Format("{0:X}={1:X2}", t.Item1, t.Item2)));
        }

        public bool LogTransfers { get; set; }

        public override void Reset()
        {
            base.Reset();
            isr = TXE;
            active = null;
            remaining = 0;
            reloadPending = false;
            reloadTimer.Enabled = false;
            UpdateIrq();
        }

        protected override uint OnRead(long offset)
        {
            switch(offset)
            {
            case ISR: return isr;
            case RXDR:
                {
                    var v = rxdr;
                    if((isr & RXNE) != 0)
                    {
                        isr &= ~RXNE;
                        AfterByte();
                    }
                    return v;
                }
            default: return Get(offset);
            }
        }

        protected override void OnWrite(long offset, uint value)
        {
            switch(offset)
            {
            case CR1:
                Set(CR1, value);
                if((value & 1) == 0)
                {
                    // PE=0：軟體重設
                    isr = TXE;
                    active = null;
                    remaining = 0;
                }
                TryDma();
                UpdateIrq();
                return;
            case CR2:
                Set(CR2, value & ~((1u << 13) | (1u << 14)));
                if((value & (1u << 13)) != 0)
                {
                    StartTransfer(value);
                }
                else if((value & (1u << 14)) != 0)
                {
                    StopTransfer();
                }
                else if(active != null && (isr & TCR) != 0)
                {
                    var n = (int)((value >> 16) & 0xFF);
                    if(n > 0)
                    {
                        remaining = n;
                        isr &= ~TCR;
                        if(reading)
                        {
                            FetchNext();
                        }
                        else
                        {
                            isr |= TXIS;
                            isr &= ~TXE;
                        }
                        // RELOAD 續傳：延後 10 µs（對應 400 kHz 匯流排時間）再觸發 DMA，
                        // 避免 STOPF 在 HAL_I2C_EV_IRQHandler（0x0829DB8C）返回前就置位並被尾段清除。
                        reloadPending = true;
                        reloadTimer.Enabled = false;
                        reloadTimer.Limit = 10;
                        reloadTimer.ResetValue();
                        reloadTimer.Enabled = true;
                    }
                }
                UpdateIrq();
                return;
            case ICR:
                isr &= ~(value & 0x3F38);
                UpdateIrq();
                return;
            case TXDR:
                if(active != null && !reading && remaining > 0)
                {
                    WriteByteToSlave((byte)value);
                    isr &= ~TXIS;
                    AfterByte();
                }
                UpdateIrq();
                return;
            case ISR:
                if((value & TXE) != 0) isr |= TXE;
                return;
            default:
                Set(offset, value);
                return;
            }
        }

        private void StartTransfer(uint cr2)
        {
            active?.Finish();
            var addr7 = (int)((cr2 >> 1) & 0x7F);
            reading = (cr2 & (1u << 10)) != 0;
            remaining = (int)((cr2 >> 16) & 0xFF);
            isr |= BUSY;
            isr &= ~(TC | TCR);
            if(!devices.TryGetValue(addr7, out var dev))
            {
                if(LogTransfers) this.Log(LogLevel.Info, "NACK addr 0x{0:X2}", addr7);
                active = null;
                isr |= NACKF;
                // AUTOEND 或軟體結束都一樣：NACK 後硬體送 STOP
                isr |= STOPF;
                isr &= ~BUSY;
                return;
            }
            active = dev;
            curAddr = addr7;
            dev.Start(reading);
            if(LogTransfers) this.Log(LogLevel.Info, "START 0x{0:X2} {1} n={2}", addr7, reading ? "R" : "W", remaining);
            if(reading)
            {
                FetchNext();
            }
            else
            {
                isr |= TXIS;
                isr &= ~TXE;
            }
            TryDma();
        }

        private void WriteByteToSlave(byte b)
        {
            active.Write(b);
            if(LogTransfers) this.Log(LogLevel.Info, "  0x{0:X2} <- {1:X2}", curAddr, b);
            remaining--;
        }

        private void FetchNext()
        {
            rxdr = active.Read();
            if(LogTransfers) this.Log(LogLevel.Info, "  0x{0:X2} -> {1:X2}", curAddr, rxdr);
            remaining--;
            isr |= RXNE;
        }

        // 一個 byte 處理完：還有剩就準備下一個，否則依 RELOAD／AUTOEND 結束這一段
        private void AfterByte()
        {
            if(active == null)
            {
                return;
            }
            if(reading)
            {
                if(remaining >= 0 && (isr & RXNE) == 0)
                {
                    if(remaining > 0)
                    {
                        FetchNext();
                        return;
                    }
                    remaining = -1;
                    EndOfChunk();
                }
                return;
            }
            if(remaining > 0)
            {
                isr |= TXIS;
                return;
            }
            EndOfChunk();
        }

        private void EndOfChunk()
        {
            var cr2 = Get(CR2);
            if((cr2 & (1u << 24)) != 0)
            {
                isr |= TCR;
            }
            else if((cr2 & (1u << 25)) != 0)
            {
                StopTransfer();
            }
            else
            {
                isr |= TC;
            }
            isr |= TXE;
        }

        private void StopTransfer()
        {
            active?.Finish();
            active = null;
            isr |= STOPF | TXE;
            isr &= ~(BUSY | TC | TXIS);
            remaining = 0;
        }

        private void TryDma()
        {
            if(dma == null || active == null || reloadPending)
            {
                UpdateIrq();
                return;
            }
            var cr1 = Get(CR1);
            if(reading && (cr1 & (1u << 15)) != 0 && (isr & RXNE) != 0)
            {
                var n = dma.Transfer(address + RXDR, true, () =>
                {
                    var v = rxdr;
                    isr &= ~RXNE;
                    if(remaining > 0)
                    {
                        FetchNext();
                    }
                    else
                    {
                        remaining = -1;
                    }
                    return v;
                }, null);
                if(n >= 0 && remaining < 0)
                {
                    EndOfChunk();
                }
            }
            else if(!reading && (cr1 & (1u << 14)) != 0 && (isr & TXIS) != 0)
            {
                var n = dma.Transfer(address + TXDR, false, null, v =>
                {
                    if(remaining > 0)
                    {
                        WriteByteToSlave((byte)v);
                    }
                });
                if(n >= 0)
                {
                    isr &= ~TXIS;
                    if(remaining <= 0)
                    {
                        EndOfChunk();
                    }
                    else
                    {
                        isr |= TXIS;
                    }
                }
            }
            UpdateIrq();
        }

        private void UpdateIrq()
        {
            var cr1 = Get(CR1);
            var ev = false;
            if((cr1 & (1u << 1)) != 0 && (isr & TXIS) != 0) ev = true;
            if((cr1 & (1u << 2)) != 0 && (isr & RXNE) != 0) ev = true;
            if((cr1 & (1u << 4)) != 0 && (isr & NACKF) != 0) ev = true;
            if((cr1 & (1u << 5)) != 0 && (isr & STOPF) != 0) ev = true;
            if((cr1 & (1u << 6)) != 0 && (isr & (TC | TCR)) != 0) ev = true;
            EventIRQ.Set(ev);
            ErrorIRQ.Set((cr1 & (1u << 7)) != 0 && (isr & 0x700) != 0);
        }

        private readonly ulong address;
        private readonly STM32U5_GPDMA dma;
        private readonly LimitTimer reloadTimer;
        private readonly Dictionary<int, STM32U5_I2CRegisterDevice> devices = new Dictionary<int, STM32U5_I2CRegisterDevice>();
        private STM32U5_I2CRegisterDevice active;
        private STM32U5_ParadeTouch touch;
        private STM32U5_DA9168 da9168;
        private int curAddr;
        private bool reading;
        private bool reloadPending;
        private int remaining;
        private uint isr = TXE;
        private uint rxdr;

        private const uint TXE = 1, TXIS = 2, RXNE = 4, NACKF = 0x10, STOPF = 0x20, TC = 0x40, TCR = 0x80, BUSY = 0x8000;
        private const long CR1 = 0x00, CR2 = 0x04, ISR = 0x18, ICR = 0x1C, RXDR = 0x24, TXDR = 0x28;
    }

    public class STM32U5_HSPI : STM32U5_RegisterFile
    {
        public STM32U5_HSPI(IMachine machine) : base(machine)
        {
            ResetModes();
        }

        public override void Reset()
        {
            base.Reset();
            transferIndex = 0;
        }

        private void ResetModes()
        {
            // St_K622_1124_181303, 19:02:14, following PSRAM command 0xFF.
            mem.Clear();
            foreach(var pair in resetModes)
            {
                mem[pair.Key] = pair.Value;
            }
        }

        // Monitor overrides apply to the current value and subsequent PSRAM resets.
        public void SetRegister(int address, int value)
        {
            resetModes[address] = (byte)value;
            mem[address] = (byte)value;
        }

        public override byte ReadByte(long offset)
        {
            if((offset & ~3L) == DR)
            {
                return Next();
            }
            return base.ReadByte(offset);
        }

        public override ushort ReadWord(long offset)
        {
            if((offset & ~3L) == DR)
            {
                var lo = Next();
                return (ushort)(lo | (Next() << 8));
            }
            return base.ReadWord(offset);
        }

        public override void WriteByte(long offset, byte value)
        {
            if((offset & ~3L) == DR)
            {
                Store(value);
                return;
            }
            base.WriteByte(offset, value);
        }

        public override void WriteWord(long offset, ushort value)
        {
            if((offset & ~3L) == DR)
            {
                Store((byte)value);
                Store((byte)(value >> 8));
                return;
            }
            base.WriteWord(offset, value);
        }

        protected override uint OnRead(long offset)
        {
            switch(offset)
            {
            case SR: return TCF | FTF | (4u << 8);     // FLEVEL=4，不 BUSY
            case DR:
                {
                    uint v = 0;
                    for(var i = 0; i < 4; i++) v |= (uint)Next() << (8 * i);
                    return v;
                }
            default: return Get(offset);
            }
        }

        protected override void OnWrite(long offset, uint value)
        {
            switch(offset)
            {
            case CR:
                Set(CR, value & ~2u);   // ABORT 立即完成
                return;
            case IR:
                Set(IR, value);
                if(value == 0xFF) ResetModes();
                return;
            case AR:
                Set(AR, value);
                transferIndex = 0;
                return;
            case DR:
                for(var i = 0; i < 4; i++) Store((byte)(value >> (8 * i)));
                return;
            case FCR:
                return;
            default:
                Set(offset, value);
                return;
            }
        }

        private byte Next()
        {
            var address = (int)Get(AR);
            var index = transferIndex++;
            if(Get(IR) != 0x40 || index > 1) return 0;
            if(index == 1)
            {
                // Pairs named by the stock driver at 0x082856E8.
                switch(address)
                {
                case 0: address = 1; break;
                case 4: address = 8; break;
                case 8: address = 0; break;
                default: return 0;
                }
            }
            return mem.TryGetValue(address, out var value) ? value : (byte)0;
        }

        private void Store(byte value)
        {
            var address = (int)Get(AR);
            // 0x080F1374 sends two bytes. Only the first programs the selected MR.
            if(transferIndex++ == 0 && Get(IR) == 0xC0 && (address == 0 || address == 4 || address == 8))
            {
                mem[address] = value;
            }
        }

        private readonly Dictionary<int, byte> resetModes = new Dictionary<int, byte>
        {
            { 0, 0x08 }, { 1, 0x8D }, { 2, 0xDF }, { 4, 0x40 }, { 8, 0x05 }
        };
        private readonly Dictionary<int, byte> mem = new Dictionary<int, byte>();
        private int transferIndex;
        private const uint TCF = 2, FTF = 4;
        private const long CR = 0x00, SR = 0x20, FCR = 0x24, AR = 0x48, DR = 0x50, IR = 0x110;
    }

    // IWDG（RM0456 §IWDG，0x40003000）。LSI 預設 32 kHz，預分頻 4 << PR（PR ≥ 8 為 /1024），12 位元下數計數器。
    //   KR：0xCCCC 啟動（從 0xFFF 開始數）、0x5555 開放 PR/RLR/WINR/EWCR 寫入、0xAAAA 重載 RLR 並關閉寫入，其他值關閉寫入。
    //   WINR：寫入時（計數中）會重載計數器；在計數器 > WINR 時重載算視窗違規，直接重置。
    //   SR：更新旗標（PVU/RVU/WVU/EWU）立即完成，恆為 0；ONF（bit 8）表示計數中；EWIF（bit 14）。
    //   計數到 0 或視窗違規：RCC_CSR 記 IWDGRSTF（bit 29），machine.RequestReset()。ResetOnTimeout=false 時只記錄並重載。
    //   STOP／STANDBY 凍結：OPTR IWDG_STOP（bit 17）／IWDG_STDBY（bit 18）為 0 時，若 SCB_SCR.SLEEPDEEP 已設，
    //   依 PWR_CR1.LPMS（0–3 STOP、4 以上 STANDBY）停止計數。原廠 0x083016B0 只在 WFI/WFE 前後幾條指令設 SLEEPDEEP，
    //   所以以 SLEEPDEEP 代替「CPU 已進入低功耗」。OPTR IWDG_SW（bit 16）為 0 時，每次重置後硬體自動啟動。
    // 原廠用法：Application setup_task（0x082B6044）只在 BootMode（0x201FB3F0）為 0 時呼叫 0x082B75AC：
    //   PR 6（/256）、RLR 4095、WINR 4095、EWCR 0x4000 → 4096 × 256 / 32000 ≈ 32.8 秒。
    //   只有 idle hook 0x0815EC54 在 BootMode 仍為 0 時經 0x082B75E0 餵狗。bootloader 不碰 IWDG。
    public class STM32U5_IWDG : STM32U5_RegisterFile
    {
        public STM32U5_IWDG(IMachine machine, ulong lsiFrequency = 32000) : base(machine)
        {
            IRQ = new GPIO();
            ResetOnTimeout = true;
            timer = new LimitTimer(machine.ClockSource, lsiFrequency, this, "iwdg", 4, Direction.Descending, false, WorkMode.Periodic, true);
            timer.LimitReached += OnTick;
            Reset();
        }

        public GPIO IRQ { get; }

        // 情境可關閉重置（只記錄逾時）。
        public bool ResetOnTimeout { get; set; }
        public bool Running => running;
        public uint Counter => counter;
        public int Timeouts => timeouts;
        public int Refreshes => refreshes;
        public long FrozenTicks => frozenTicks;

        public override void Reset()
        {
            base.Reset();
            running = false;
            unlocked = false;
            ewif = false;
            counter = 0xFFF;
            timer.Enabled = false;
            IRQ.Unset();
            if(TryGetFlash(out var flash) && (flash.OptionOPTR & IwdgSw) == 0)
            {
                Start();
            }
        }

        protected override uint ResetValue(long offset)
        {
            switch(offset)
            {
            case RLR:
            case WINR:
                return 0xFFF;
            default:
                return 0;
            }
        }

        protected override uint OnRead(long offset)
        {
            switch(offset)
            {
            case KR: return 0;
            case SR: return (running ? Onf : 0u) | (ewif ? Ewif : 0u);
            default: return Get(offset);
            }
        }

        protected override void OnWrite(long offset, uint value)
        {
            if(offset == KR)
            {
                switch(value & 0xFFFF)
                {
                case 0xCCCC: Start(); break;
                case 0x5555: unlocked = true; break;
                case 0xAAAA: Refresh(); break;
                default: unlocked = false; break;
                }
                return;
            }
            if(offset == SR) return;
            if(!unlocked)
            {
                this.Log(LogLevel.Warning, "IWDG write 0x{0:X} to +0x{1:X} while write access is locked", value, offset);
                return;
            }
            switch(offset)
            {
            case PR:
                Set(PR, value & 0xF);
                timer.Limit = Divider;
                break;
            case RLR:
                Set(RLR, value & 0xFFF);
                break;
            case WINR:
                Set(WINR, value & 0xFFF);
                if(running) counter = Get(RLR);
                break;
            case EWCR:
                if((value & Ewic) != 0)
                {
                    ewif = false;
                    IRQ.Unset();
                }
                Set(EWCR, value & 0x8FFFu);
                break;
            default:
                Set(offset, value);
                break;
            }
        }

        private uint Divider => Math.Min(4u << (int)Math.Min(Get(PR), 8u), 1024u);

        private void Start()
        {
            if(!running)
            {
                running = true;
                counter = 0xFFF;
                timer.Limit = Divider;
                timer.Value = Divider;
                timer.Enabled = true;
            }
        }

        private void Refresh()
        {
            unlocked = false;
            if(!running) return;
            if(counter > Get(WINR))
            {
                Timeout("window violation");
                return;
            }
            counter = Get(RLR);
            refreshes++;
        }

        private void OnTick()
        {
            if(!running) return;
            if(Frozen())
            {
                frozenTicks++;
                return;
            }
            if(counter > 0) counter--;
            var ewcr = Get(EWCR);
            if((ewcr & Ewie) != 0 && counter == (ewcr & 0xFFF) && !ewif)
            {
                ewif = true;
                IRQ.Set();
            }
            if(counter == 0) Timeout("counter reached 0");
        }

        private bool Frozen()
        {
            if(!TryGetFlash(out var flash)) return false;
            var scr = machine.SystemBus.ReadDoubleWord(ScbScr);
            if((scr & SleepDeep) == 0) return false;
            var lpms = machine.SystemBus.ReadDoubleWord(PwrCr1) & 7;
            var optr = flash.OptionOPTR;
            return lpms <= 3 ? (optr & IwdgStop) == 0 : (optr & IwdgStdby) == 0;
        }

        private void Timeout(string reason)
        {
            timeouts++;
            if(!ResetOnTimeout)
            {
                this.Log(LogLevel.Warning, "IWDG timeout ({0}) ignored, reset disabled", reason);
                counter = Get(RLR);
                return;
            }
            this.Log(LogLevel.Error, "IWDG RESET {0} (PR={1} RLR=0x{2:X} refreshes={3})", reason, Get(PR), Get(RLR), refreshes);
            running = false;
            timer.Enabled = false;
            if(machine.TryGetByName("sysbus.rcc", out STM32U5_RCC rcc)) rcc.RecordIwdgReset();
            machine.RequestReset();
        }

        private bool TryGetFlash(out STM32U5_FLASH flash)
        {
            return machine.TryGetByName("sysbus.flash_ctrl", out flash);
        }

        private readonly LimitTimer timer;
        private bool running, unlocked, ewif;
        private uint counter;
        private int timeouts, refreshes;
        private long frozenTicks;
        private const long KR = 0x00, PR = 0x04, RLR = 0x08, SR = 0x0C, WINR = 0x10, EWCR = 0x14;
        private const uint Onf = 1u << 8, Ewif = 1u << 14, Ewic = 1u << 14, Ewie = 1u << 15;
        private const uint IwdgSw = 1u << 16, IwdgStop = 1u << 17, IwdgStdby = 1u << 18, SleepDeep = 1u << 2;
        private const ulong ScbScr = 0xE000ED10, PwrCr1 = 0x46020800;
    }

    // GPU2D（NemaGFX Nema|P，0x4002F000，IRQ 132）。命令格式與韌體證據見 docs/application/display.md。
    // 依原廠 Application 的 Nema 驅動（0x082DD668、0x082DD718、0x082DD828、0x082DD8C0、0x082DD9B8、IRQ 0x0829C778）：
    //   ring 由 (指令, 值) 兩個 word 組成；指令低 12 位元是暫存器位址，高位元是旗標。
    //   +0xF0／+0xF4：取指位址與長度。旗標 0xFF000000 表示在 ring 內跳轉（ring 尾端跳回開頭）；
    //   0x200F4 以先前的 0xF0 位址呼叫命令清單，值是 32-bit word 數。+0x148：CLID。+0xF8 bit0：完成中斷。
    //   寫 +0xEC：值 & ~7 為新的停止位址；bit1 表示重設取指位址（初始化時 base|6），bit2 表示推進（base+4×tail|4）。
    //   讀 +0x1EC（ID）回 IdRegister，+0x1F0（設定）回 ConfigRegister；IRQ 為 +0xF8 bit0，handler 寫回清除。
    public class STM32U5_GPU2D : STM32U5_RegisterFile
    {
        public STM32U5_GPU2D(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            IdRegister = 0x86362000;
            ConfigRegister = 0;
        }

        public GPIO IRQ { get; }
        // 0x082DE1FC 要求 0x86362000（不符時 Nema 初始化回 -1）。實機值未讀出，這是驅動期望值。
        public uint IdRegister { get; set; }
        // 0x082DEFF0 只檢查 bit 18。實機值未讀出，佔位 0。
        public uint ConfigRegister { get; set; }
        public int Submissions => submissions;
        public int ClCalls => clCalls;
        public int Interrupts => interrupts;

        public void DumpStats(string path)
        {
            using(var writer = new StreamWriter(path))
            {
                writer.WriteLine($"submissions {Submissions}");
                writer.WriteLine($"cl_calls {ClCalls}");
                writer.WriteLine($"interrupts {Interrupts}");
                foreach(var entry in registerWrites.OrderBy(entry => entry.Key))
                {
                    writer.WriteLine($"register 0x{entry.Key:X3} {entry.Value}");
                }
                foreach(var entry in draws.OrderByDescending(entry => entry.Value).ThenBy(entry => entry.Key, StringComparer.Ordinal))
                {
                    writer.WriteLine($"draw {entry.Key} {entry.Value}");
                }
            }
        }

        public override void Reset()
        {
            base.Reset();
            fetch = 0;
            matrixRegisters = 0;
            polygonPending = false;
            clipEnabled = false;
            IRQ.Unset();
        }

        protected override uint OnRead(long offset)
        {
            switch(offset)
            {
            case IdReg: return IdRegister;
            case ConfReg: return ConfigRegister;
            case Status: return 0;   // 永遠閒置
            default: return Get(offset);
            }
        }

        protected override void OnWrite(long offset, uint value)
        {
            Count(registerWrites, offset);
            switch(offset)
            {
            case RingStop:
                Set(RingStop, value);
                if((value & 2) != 0)
                {
                    fetch = value & ~7u;
                }
                else if((value & 4) != 0)
                {
                    Run(value & ~7u);
                }
                return;
            case CmdAddr:
                Set(CmdAddr, value);
                fetch = value;
                return;
            case Interrupt:
                Set(Interrupt, value);
                UpdateIrq();
                return;
            default:
                ApplyRegister(offset, value);
                return;
            }
        }

        private void Run(uint stop)
        {
            submissions++;
            var remaining = CommandBudget;
            var bus = machine.GetSystemBus(this);
            while(fetch != stop)
            {
                if(--remaining < 0)
                {
                    this.Log(LogLevel.Error, "GPU2D ring runaway fetch=0x{0:X8} stop=0x{1:X8}", fetch, stop);
                    break;
                }
                var cmd = bus.ReadDoubleWord(fetch);
                var data = bus.ReadDoubleWord(fetch + 4);
                fetch += 8;
                if(cmd == RingJump)
                {
                    Count(registerWrites, CmdAddr);
                    fetch = data;
                }
                else if(cmd == CallList)
                {
                    Count(registerWrites, CmdSize);
                    clCalls++;
                    RunList(Get(CmdAddr), data, ref remaining);
                }
                else
                {
                    ApplyCommand(cmd, data);
                }
            }
            UpdateIrq();
        }

        private void RunList(uint address, uint words, ref int remaining)
        {
            var bus = machine.GetSystemBus(this);
            // Expanding lists can link to a new segment with unflagged F0/F4 (0x082DCED0).
            // The CPU's ring cursor stays at the instruction following the call.
            while(words != 0)
            {
                if((address & 3) != 0 || (words & 1) != 0 || words / 2 > remaining ||
                    address + 4UL * words > (1UL << 32))
                {
                    WarnOnce("invalid command list");
                    return;
                }
                var next = 0u;
                var nextWords = 0u;
                for(var i = 0u; i < words; i += 2)
                {
                    var cmd = bus.ReadDoubleWord(address + 4 * i);
                    var data = bus.ReadDoubleWord(address + 4 * i + 4);
                    remaining--;
                    if(cmd == EndList)
                    {
                        return;
                    }
                    ApplyCommand(cmd, data);
                    if(cmd == CmdAddr)
                    {
                        next = data;
                    }
                    else if(cmd == CmdSize)
                    {
                        nextWords = data;
                        break;
                    }
                }
                address = next;
                words = nextWords;
            }
        }

        private void ApplyCommand(uint cmd, uint value)
        {
            if((cmd & 0x10000) != 0) return;
            var offset = (long)(cmd & 0xFFF);
            Count(registerWrites, offset);
            if(offset == Interrupt)
            {
                if((value & 1) != 0)
                {
                    interrupts++;
                    Set(Interrupt, Get(Interrupt) | 1);
                }
                return;
            }
            ApplyRegister(offset, value);
        }

        private void ApplyRegister(long offset, uint value)
        {
            Set(offset, value);
            switch(offset)
            {
            case ClipEnd:
                clipEnabled = true;
                break;
            case SourceAddress:
            case TextureY:
                // The driver starts translation, scale and full matrices at +0x174.
                matrixRegisters = 0;
                break;
            case TextureXX:
            case TextureXY:
            case TextureYX:
            case TextureYY:
            case TextureWX:
            case TextureWY:
            case TextureW:
                matrixRegisters |= 1 << (int)((offset - TextureXX) / 4);
                break;
            case DrawCommand:
                if((value & 0xF) != 2)
                {
                    UnsupportedDraw($"trigger 0x100 opcode 0x{value & 0xF:X}");
                }
                else if((value & 0x30000000) == 0x30000000)
                {
                    Count(draws, "polygon.bounds");
                    polygonPending = true;
                    Array.Clear(polygonParameters, 0, polygonParameters.Length);
                }
                else
                {
                    DrawRectangle();
                }
                break;
            case IndexedValue:
                var index = Get(IndexedAddress);
                if(index == 0x2B && (value & 0xF) == 4 && polygonPending)
                {
                    polygonPending = false;
                    DrawRectangle(polygon: true);
                }
                else if(polygonPending && index < polygonParameters.Length)
                {
                    polygonParameters[index] = (int)value;
                }
                break;
            }
        }

        private void DrawRectangle(bool polygon = false)
        {
            var control = Get(PixelControl);
            var blendControl = Get(BlendControl);
            // TouchGFX emits these fill and texture 0 programs via 0x082DDAAC.
            var fixedSolid = control == 0x90000000 && (blendControl & 0x7FFFFFFF) == 0x141F001F;
            var solid = fixedSolid || (control == 0x90000000 && blendControl == 0x941DB400);
            var textureAlphaOnly = control == 0 && blendControl == 0x941E8000;
            var source = new Surface(Get(SourceAddress), Get(SourceStride), Get(SourceSize));
            // SportListItem::draw uses mode 4 with no global opacity and an RGB565 texture.
            // The source has full alpha and the destination factor is zero.
            var opaqueTexture = control == 0 && blendControl == 0x941F8000 && source.PixelFormat == 2;
            var textured = opaqueTexture || textureAlphaOnly ||
                (control == 0 && (blendControl == 0x941D8000 || blendControl == 0x141F801F));
            var primitive = polygon ? "polygon" : "rectangle";
            if(!solid && !textured)
            {
                UnsupportedDraw($"{primitive}.pipeline 0x{control:X8}/0x{blendControl:X8}");
                return;
            }

            var dest = new Surface(Get(DestinationAddress), Get(DestinationStride), Get(DestinationSize));
            if(!dest.Valid || dest.MaskBits != 0 || (textured && !source.Valid))
            {
                UnsupportedDraw($"{primitive}.format dst=0x{dest.Format:X2}, src={(solid ? "solid" : $"0x{source.Format:X2}")}");
                return;
            }

            var start = Get(RectangleStart);
            var end = Get(RectangleEnd);
            var left = Math.Max(0, X(start));
            var top = Math.Max(0, Y(start));
            var right = Math.Min(dest.Width, X(end));
            var bottom = Math.Min(dest.Height, Y(end));
            if(clipEnabled)
            {
                left = Math.Max(left, X(Get(ClipStart)));
                top = Math.Max(top, Y(Get(ClipStart)));
                right = Math.Min(right, X(Get(ClipEnd)));
                bottom = Math.Min(bottom, Y(Get(ClipEnd)));
            }

            var color = SwizzleColor(Get(FillColor));
            var opacity = textureAlphaOnly || opaqueTexture ? 255u : (Get(GlobalColor) >> 24) & 0xFF;
            var glyph = textured && source.MaskBits != 0;
            var tint = glyph ? SwizzleColor(Get(TextureColor)) & 0x00FFFFFF : 0;
            // Slot 31 uses the copy factors internally, or receives them via 0x1D0.
            var fixedCopy = fixedSolid && ((blendControl & 0x80000000) != 0 || Get(NativeFactors) == 1);
            var copy = fixedCopy || (opacity == 255 && (solid ? color >> 24 == 255 : !glyph && source.PixelFormat != 0));
            var draw = primitive + (solid ? ".fill." : glyph ? ".glyph." : ".blit.");
            var sourceX = 0;
            var sourceY = 0;
            var transform = textured && !TryTextureOrigin(out sourceX, out sourceY);
            if(polygon || transform)
            {
                var projective = textured && (TextureFloat(TextureWX) != 0 || TextureFloat(TextureWY) != 0);
                Count(draws, draw + (projective ? "projective." : transform ? "affine." : "") +
                    (copy ? "copy" : "src_over"));
                if(left < right && top < bottom && (copy || opacity != 0))
                {
                    DrawSampled(dest, source, left, top, right, bottom, polygon, textured, color, tint, opacity, copy);
                }
                return;
            }

            if(textured)
            {
                left = Math.Max(left, -sourceX);
                top = Math.Max(top, -sourceY);
                right = Math.Min(right, source.Width - sourceX);
                bottom = Math.Min(bottom, source.Height - sourceY);
            }
            Count(draws, draw + (copy ? "copy" : "src_over"));
            if(left >= right || top >= bottom || (!copy && opacity == 0)) return;

            var width = right - left;
            var height = bottom - top;
            var bus = machine.GetSystemBus(this);
            var destStart = dest.Row(left, top);
            var destRowBytes = width * dest.BytesPerPixel;
            var sourceLeft = left + sourceX;
            var sourceStart = textured ? source.Row(sourceLeft, top + sourceY) : 0;
            var sourceBitOffset = (sourceLeft * source.BitsPerPixel) & 7;
            var sourceRowBytes = (sourceBitOffset + width * source.BitsPerPixel + 7) / 8;
            var destSpan = (height - 1) * (long)dest.Stride + destRowBytes;
            var sourceSpan = (height - 1) * (long)source.Stride + sourceRowBytes;
            byte[][] savedRows = null;
            if(textured && sourceStart < destStart + (ulong)destSpan && destStart < sourceStart + (ulong)sourceSpan)
            {
                savedRows = new byte[height][];
                for(var y = 0; y < height; y++)
                {
                    savedRows[y] = bus.ReadBytes(sourceStart + (ulong)y * (uint)source.Stride, sourceRowBytes);
                }
            }

            var output = new byte[destRowBytes];
            if(solid && copy)
            {
                for(var x = 0; x < width; x++)
                {
                    STM32U5_DMA2D.Store(output, x * dest.BytesPerPixel, color, dest.PixelFormat);
                }
            }
            for(var y = 0; y < height; y++)
            {
                var destRow = destStart + (ulong)y * (uint)dest.Stride;
                var texels = textured ? savedRows?[y] ?? bus.ReadBytes(sourceStart + (ulong)y * (uint)source.Stride, sourceRowBytes) : null;
                if(textured && copy && source.PixelFormat == dest.PixelFormat)
                {
                    bus.WriteBytes(texels, destRow);
                    continue;
                }
                if(!copy) output = bus.ReadBytes(destRow, destRowBytes);
                if(!solid || !copy)
                {
                    for(var x = 0; x < width; x++)
                    {
                        var pixel = color;
                        if(textured)
                        {
                            pixel = DecodeTexel(source, texels, x, sourceBitOffset, tint);
                        }
                        var destOffset = x * dest.BytesPerPixel;
                        if(!copy)
                        {
                            pixel = SrcOver(pixel, STM32U5_DMA2D.Decode(output, destOffset, dest.PixelFormat), opacity);
                        }
                        STM32U5_DMA2D.Store(output, destOffset, pixel, dest.PixelFormat);
                    }
                }
                bus.WriteBytes(output, destRow);
            }
        }

        private void DrawSampled(Surface dest, Surface source, int left, int top, int right, int bottom,
            bool polygon, bool textured, uint color, uint tint, uint opacity, bool copy)
        {
            var xx = TextureFloat(TextureXX, 1);
            var xy = TextureFloat(TextureXY);
            var yx = TextureFloat(TextureYX);
            var yy = TextureFloat(TextureYY, 1);
            var tx = TextureFloat(TextureX);
            var ty = TextureFloat(TextureY);
            var wx = TextureFloat(TextureWX);
            var wy = TextureFloat(TextureWY);
            var w0 = TextureFloat(TextureW, 1);
            var projective = wx != 0 || wy != 0 || (w0 != 0 && w0 != 1);
            var originX = polygonParameters[8] >> 16;
            var originY = polygonParameters[9] >> 16;
            var inverted = polygonParameters[0x1E] != 0;
            var sourceRows = new Dictionary<int, byte[]>();
            var bus = machine.GetSystemBus(this);
            // When the surfaces alias, finish sampling before any destination writes.
            var overlap = textured && dest.Row(left, top) < source.Row(0, source.Height - 1) + (ulong)source.RowBytes
                && source.Address < dest.Row(right, bottom - 1);
            var pending = overlap ? new byte[bottom - top][] : null;
            var rowBytes = (right - left) * dest.BytesPerPixel;
            for(var y = top; y < bottom; y++)
            {
                var row = dest.Row(left, y);
                var output = bus.ReadBytes(row, rowBytes);
                for(var x = left; x < right; x++)
                {
                    if(polygon && !PolygonCovers(x - originX, y - originY, inverted)) continue;
                    var pixel = color;
                    if(textured)
                    {
                        var px = x + 0.5;
                        var py = y + 0.5;
                        var w = projective ? wx * px + wy * py + w0 : 1;
                        var u = (xx * px + xy * py + tx) / w;
                        var v = (yx * px + yy * py + ty) / w;
                        if(!(u >= 0 && u < source.Width && v >= 0 && v < source.Height)) continue;
                        var sourceY = (int)v;
                        if(!sourceRows.TryGetValue(sourceY, out var texels))
                        {
                            texels = bus.ReadBytes(source.Row(0, sourceY), source.RowBytes);
                            sourceRows.Add(sourceY, texels);
                        }
                        pixel = DecodeTexel(source, texels, (int)u, 0, tint);
                    }
                    var offset = (x - left) * dest.BytesPerPixel;
                    if(!copy)
                    {
                        pixel = SrcOver(pixel, STM32U5_DMA2D.Decode(output, offset, dest.PixelFormat), opacity);
                    }
                    STM32U5_DMA2D.Store(output, offset, pixel, dest.PixelFormat);
                }
                if(overlap) pending[y - top] = output;
                else bus.WriteBytes(output, row);
            }
            if(overlap)
            {
                for(var y = top; y < bottom; y++) bus.WriteBytes(pending[y - top], dest.Row(left, y));
            }
        }

        private bool PolygonCovers(int dx, int dy, bool inverted)
        {
            // +0x082DF348/0x082DF868 bake the pixel-center offset into each C term.
            for(var i = 0x12; i <= 0x1B; i += 3)
            {
                var edge = polygonParameters[i] + (long)polygonParameters[i + 1] * dy +
                    (long)polygonParameters[i + 2] * dx;
                if(inverted ? edge > 0 : edge < 0) return false;
            }
            return true;
        }

        private static uint DecodeTexel(Surface source, byte[] texels, int x, int bitOffset, uint tint)
        {
            if(source.MaskBits == 0)
            {
                return STM32U5_DMA2D.Decode(texels, x * source.BytesPerPixel, source.PixelFormat);
            }
            // A1/A2/A4 put the leftmost sample in the low bits. A8 uses the full byte.
            var bit = bitOffset + x * source.MaskBits;
            var mask = (1u << source.MaskBits) - 1;
            var coverage = ((uint)texels[bit / 8] >> (bit & 7)) & mask;
            return tint | (coverage * 255 / mask << 24);
        }

        private float TextureFloat(long offset, float defaultValue = 0)
        {
            if(offset != TextureX && offset != TextureY &&
                (matrixRegisters & (1 << (int)((offset - TextureXX) / 4))) == 0)
            {
                return defaultValue;
            }
            return BitConverter.Int32BitsToSingle((int)Get(offset));
        }

        private bool TryTextureOrigin(out int x, out int y)
        {
            var u = TextureFloat(TextureX);
            var v = TextureFloat(TextureY);
            x = (int)u;
            y = (int)v;
            return u == x && v == y && Math.Abs((long)x) <= 0xFFFF && Math.Abs((long)y) <= 0xFFFF &&
                TextureFloat(TextureXX, 1) == 1 && TextureFloat(TextureYY, 1) == 1 &&
                TextureFloat(TextureXY) == 0 && TextureFloat(TextureYX) == 0 &&
                TextureFloat(TextureWX) == 0 && TextureFloat(TextureWY) == 0 &&
                (TextureFloat(TextureW, 1) == 0 || TextureFloat(TextureW, 1) == 1);
        }

        private static uint SrcOver(uint source, uint dest, uint opacity)
        {
            var alpha = ((source >> 24) * opacity + 127) / 255;
            if(alpha == 0) return dest;
            if(alpha == 255) return source;
            var dstWeight = (dest >> 24) * (255 - alpha);
            var srcWeight = alpha * 255;
            var weight = srcWeight + dstWeight;
            uint Channel(int shift)
            {
                var s = (source >> shift) & 255;
                var d = (dest >> shift) & 255;
                return ((s * srcWeight + d * dstWeight + weight / 2) / weight) << shift;
            }
            return ((weight + 127) / 255 << 24) | Channel(16) | Channel(8) | Channel(0);
        }

        private static uint SwizzleColor(uint color) => (color & 0xFF00FF00) | ((color & 0xFF) << 16) | ((color >> 16) & 0xFF);
        private static int X(uint pair) => (short)pair;
        private static int Y(uint pair) => (short)(pair >> 16);

        private void UnsupportedDraw(string command)
        {
            Count(draws, command);
            WarnOnce(command);
        }

        private void WarnOnce(string command)
        {
            if(warned.Add(command)) this.Log(LogLevel.Warning, "GPU2D skipped {0}", command);
        }

        private static void Count<T>(Dictionary<T, int> counts, T key)
        {
            counts.TryGetValue(key, out var count);
            counts[key] = count + 1;
        }

        private readonly struct Surface
        {
            public Surface(uint address, uint layout, uint size)
            {
                Address = address;
                Format = (byte)(layout >> 24);
                Stride = (ushort)layout;
                Width = (ushort)size;
                Height = (ushort)(size >> 16);
                PixelFormat = -1;
                MaskBits = 0;
                switch(Format)
                {
                case 0x04: PixelFormat = 2; break;  // RGB565
                case 0x10: PixelFormat = 0; break;  // ARGB8888
                case 0x39: PixelFormat = 1; break;  // RGB888
                case 0x27: MaskBits = 1; break;
                case 0x28: MaskBits = 2; break;
                case 0x29: MaskBits = 4; break;
                case 0x08: MaskBits = 8; break;
                }
                BytesPerPixel = STM32U5_DMA2D.Bpp(PixelFormat);
            }

            public int BitsPerPixel => MaskBits != 0 ? MaskBits : 8 * BytesPerPixel;
            public ulong Row(int x, int y) => Address + (ulong)y * (uint)Stride + (uint)(x * BitsPerPixel / 8);
            public bool Valid => Address != 0 && Width > 0 && Height > 0 && BitsPerPixel > 0 &&
                RowBytes <= Stride && Row(0, Height - 1) + (uint)RowBytes <= (1UL << 32);
            public int RowBytes => (Width * BitsPerPixel + 7) / 8;
            public readonly uint Address;
            public readonly byte Format;
            public readonly int Stride, Width, Height, PixelFormat, BytesPerPixel, MaskBits;
        }

        private void UpdateIrq()
        {
            IRQ.Set((Get(Interrupt) & 1) != 0);
        }

        private uint fetch;
        private bool polygonPending, clipEnabled;
        private int matrixRegisters;
        private readonly int[] polygonParameters = new int[0x1F];
        private int submissions, clCalls, interrupts;
        private readonly Dictionary<long, int> registerWrites = new Dictionary<long, int>();
        private readonly Dictionary<string, int> draws = new Dictionary<string, int>();
        private readonly HashSet<string> warned = new HashSet<string>();
        private const int CommandBudget = 1 << 20;
        private const uint RingJump = 0xFF0000F0, CallList = 0x200F4, EndList = 0x50000;
        private const long RingStop = 0xEC, CmdAddr = 0xF0, CmdSize = 0xF4, Interrupt = 0xF8, Status = 0xFC,
            IdReg = 0x1EC, ConfReg = 0x1F0;
        private const long DestinationAddress = 0x000, DestinationStride = 0x004, DestinationSize = 0x008,
            SourceAddress = 0x010, SourceStride = 0x014, SourceSize = 0x018, TextureColor = 0x01C, DrawCommand = 0x100,
            RectangleStart = 0x104, RectangleEnd = 0x108, ClipStart = 0x110, ClipEnd = 0x114,
            PixelControl = 0x118, BlendControl = 0x11C, FillColor = 0x12C, IndexedAddress = 0x138,
            IndexedValue = 0x13C, TextureXX = 0x160, TextureXY = 0x164, TextureX = 0x168, TextureYX = 0x16C,
            TextureYY = 0x170, TextureY = 0x174, TextureWX = 0x178, TextureWY = 0x17C, TextureW = 0x180,
            NativeFactors = 0x1D0, GlobalColor = 0x204;
    }

    // CW2218 電量計（I2C1 0x64，1 byte 暫存器位址）。原廠驅動（Application 0x08107E70 起）：
    //   0x08108648：reg 8 == 0 且 reg 0xB bit7 已設時，逐一比對 reg 0x10–0x5F 與韌體內的 80 bytes 電池 profile，
    //   相同就不重新初始化。否則 0x0810846C 寫 profile、reg 0xB |= 0x80、reg 8 依序寫 0xF0、0x30、0x00（0x081083FC），
    //   再每 100 ms 讀 reg 4，要 VCELL ≠ 0 且 reg 4 == 0xFF 才繼續（最多 25 次，否則 `CW2218 init Fail`），
    //   接著每 160 ms 讀 reg 4／5，直到 reg 4 ≤ 100。
    // 模型：reg 8 收到 0x30 後再收到 0x00 視為重新啟動，下一次讀 reg 4 回 0xFF 一次，之後回儲存的 SOC。
    //   實機回 0xFF 的次數與時間未量測（推測）。晶片由電池供電，狀態不隨 MCU 重置清除（machine 重開機保留）。
    // 量測值的初始內容由實機日誌反推（reallogs/2026-11-24-2202，19:22:38.758
    //   `ver 160,vol 4449,bp 87,,87.262,temp 325,…,cnt 318, SOH 0x64,curr 35`）：16 位元暫存器為 big-endian，
    //   換算依 0x08108058（reg 0）、0x08108254（reg 2–3，mV = raw × 5 / 16）、0x08108298／0x0810830C（reg 4–5，/256）、
    //   0x081083B8（reg 6，5r − 400）、0x0810813C（reg 0xA4–A5 >> 4）、0x08108178（reg 0xA6）、0x081081F4（reg 0xE–F，× 763 / 2000）。
    public class STM32U5_CW2218 : STM32U5_I2CRegisterDevice
    {
        public STM32U5_CW2218() : base(1)
        {
            foreach(var kv in RealValues) Registers[kv.Key] = kv.Value;
        }

        public int Restarts => restarts;

        public int SocPercent
        {
            get => Registers[SocInt];
            set
            {
                if(value < 0 || value > 100) throw new ArgumentOutOfRangeException(nameof(value));
                Registers[SocInt] = (byte)value;
                Registers[SocInt + 1] = 0;
            }
        }

        public void SetMeasurement(int percent, int millivolts, int deciCelsius)
        {
            if(millivolts < 0 || millivolts > ushort.MaxValue * 5 / 16)
            {
                throw new ArgumentOutOfRangeException(nameof(millivolts));
            }
            if(deciCelsius < -400 || deciCelsius > 875 || deciCelsius % 5 != 0)
            {
                throw new ArgumentOutOfRangeException(nameof(deciCelsius));
            }

            SocPercent = percent;
            var rawVoltage = (millivolts * 16 + 4) / 5;
            Registers[0x02] = (byte)(rawVoltage >> 8);
            Registers[0x03] = (byte)rawVoltage;
            Registers[0x06] = (byte)((deciCelsius + 400) / 5);
        }

        protected override void OnRegisterWrite(int reg, byte value)
        {
            if(reg != ModeConfig) return;
            if(value == 0x30)
            {
                armed = true;
            }
            else if(value == 0x00 && armed)
            {
                armed = false;
                pendingNotReady = 1;
                restarts++;
            }
        }

        protected override byte? OnRegisterRead(int reg)
        {
            if(reg == SocInt && pendingNotReady > 0)
            {
                pendingNotReady--;
                return 0xFF;
            }
            return null;
        }

        private static readonly Dictionary<int, byte> RealValues = new Dictionary<int, byte>
        {
            { 0x00, 0xA0 },               // ver 160
            { 0x02, 0x37 }, { 0x03, 0x9D }, // raw 14237 → 4449 mV
            { 0x04, 0x57 }, { 0x05, 0x43 }, // 87 + 67/256 → bp 87、87.262
            { 0x06, 0x91 },               // 145 × 5 − 400 = 325
            { 0x0E, 0x00 }, { 0x0F, 0x5C }, // 92 × 763 / 2000 = 35
            { 0xA4, 0x13 }, { 0xA5, 0xE0 }, // 5088 >> 4 = 318（低 4 位元未知，填 0）
            { 0xA6, 0x64 },               // SOH 0x64
        };
        private bool armed;
        private int pendingNotReady, restarts;
        private const int ModeConfig = 0x08, SocInt = 0x04;
    }
}
