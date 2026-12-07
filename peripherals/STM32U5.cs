// STM32U5 專屬周邊（RM0456），Renode 沒有內建對應模型的部分。
// 行為與 emu/periph.py 一致（同一套語意，兩個模擬器的結果才能互相核對）：
//   STM32U5_RCC    振盪器／PLL 的 ready 位元跟隨 enable 位元，SWS 跟隨 SW
//   STM32U5_PWR    電壓調整 ready 旗標
//   STM32U5_CRC    CRC 單元（ST 加密函式庫用它確認自己跑在真的 STM32 上）
//   STM32U5_ICACHE 指令快取：invalidate 立即完成
//   STM32U5_DSI    DSI host + wrapper：regulator／PLL／PHY 立即就緒；LTDC 刷新（WCR.LTDCEN）立即完成並報 ERIF；
//                  generic 讀取回應來自可設定的 panel 回應表（SetReadResponse）
//   STM32U5_LTDC   SRCR（shadow reload）立即生效並自清，DumpFrame 可匯出合成後的 framebuffer
//   STM32U5_DMA2D  DMA2D：R2M／M2M／M2M_PFC／M2M_BLEND 在 START 當下完成，報 TCIF（Renode 內建 STM32DMA2D
//                  在 U5 韌體下 IRQ 會一直維持，造成中斷風暴）
//   STM32U5_GPIO   GPIO：IDR 在任何模式都反映腳位電位（Renode 內建 STM32_GPIOPort 只在 input 模式反映，
//                  但韌體會在 AF 模式下讀 SDMMC1_D0 判斷 eMMC 忙碌）
// 由 watch_s1.resc 以 `include @renode/peripherals/STM32U5.cs` 在載入平台前編譯。
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // 以 word 為單位的暫存器檔；8/16-bit 存取合併到所在 word。子類別覆寫 OnRead／OnWrite。
    public abstract class STM32U5_RegisterFile : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        protected STM32U5_RegisterFile(IMachine machine)
        {
            this.machine = machine;
        }

        public virtual long Size => 0x400;

        public virtual void Reset()
        {
            regs.Clear();
        }

        protected virtual uint ResetValue(long offset) => 0;

        protected uint Get(long offset)
        {
            return regs.TryGetValue(offset, out var v) ? v : ResetValue(offset);
        }

        protected void Set(long offset, uint value)
        {
            regs[offset] = value;
        }

        protected virtual uint OnRead(long offset) => Get(offset);

        protected virtual void OnWrite(long offset, uint value)
        {
            Set(offset, value);
        }

        public uint ReadDoubleWord(long offset) => OnRead(offset & ~3L);

        public void WriteDoubleWord(long offset, uint value)
        {
            OnWrite(offset & ~3L, value);
        }

        public virtual ushort ReadWord(long offset) => (ushort)(OnRead(offset & ~3L) >> (int)(8 * (offset & 3)));

        public virtual void WriteWord(long offset, ushort value)
        {
            Merge(offset, value, 0xFFFF);
        }

        public virtual byte ReadByte(long offset) => (byte)(OnRead(offset & ~3L) >> (int)(8 * (offset & 3)));

        public virtual void WriteByte(long offset, byte value)
        {
            Merge(offset, value, 0xFF);
        }

        private void Merge(long offset, uint value, uint laneMask)
        {
            var aligned = offset & ~3L;
            var shift = (int)(8 * (offset & 3));
            var mask = laneMask << shift;
            OnWrite(aligned, (Get(aligned) & ~mask) | ((value << shift) & mask));
        }

        protected readonly IMachine machine;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
    }

    public class STM32U5_RCC : STM32U5_RegisterFile
    {
        public STM32U5_RCC(IMachine machine) : base(machine) { }

        // MSIS／MSIK 在 reset 後已開啟且 ready
        protected override uint ResetValue(long offset) => offset == CR ? 0x00000035u : 0u;

        protected override uint OnRead(long offset)
        {
            var v = Get(offset);
            switch(offset)
            {
            case CR:
                return Mirror(v, CrReady);
            case CSR:
                return resetFlags;
            case BDCR:
                return Mirror(v, BdcrReady);
            case CFGR1:
                return (v & ~0xCu) | ((v & 3u) << 2);   // SWS = SW
            default:
                return v;
            }
        }

        // AIRCR write hook latches the cause before NVIC requests the machine reset.
        // Keep the flags across peripheral Reset until firmware acknowledges RMVF.
        public void RecordSoftwareReset()
        {
            resetFlags |= 1u << 28;
        }

        // IWDG 逾時（STM32U5_IWDG）：IWDGRSTF。Application 0x082B7354 依序檢查 bit 28、29、27、25、26，
        // bit 29 解成「Independent Watchdog reset」並呼叫 0x082B7320(0) 觸發 OBL_LAUNCH。
        public void RecordIwdgReset()
        {
            resetFlags |= 1u << 29;
        }

        // FLASH OBL_LAUNCH：OBLRSTF。Application 同樣解成「Independent Watchdog reset」（代碼 4），不再呼叫 0x082B7320。
        // 實機是否同時設 PINRSTF（bit 26）未知；依上面的檢查順序，多設 bit 26 不改變韌體分支。
        public void RecordOptionReload()
        {
            resetFlags |= 1u << 25;
        }

        public uint ResetFlags => resetFlags;

        // STOP0–3 喚醒後的硬體時脈狀態（RM0456）：關 PLL1–3 與 HSE，依 CFGR1.STOPWUCK 切回 HSI16（1）或 MSIS（0）。
        // lowpower_enter_stop2（0x082B5A04）喚醒後呼叫 SystemCoreClockUpdate 再依電源等級重配 48 MHz MSIS 或 160 MHz PLL1。
        public void OnStopExit()
        {
            var cr = Get(CR);
            cr &= ~((1u << 28) | (1u << 26) | (1u << 24) | (1u << 16));
            var cfgr1 = Get(CFGR1);
            if((cfgr1 & (1u << 4)) != 0) // STOPWUCK = HSI16
            {
                cr |= 1u << 8;           // HSION
                cfgr1 = (cfgr1 & ~3u) | 1u;
            }
            else
            {
                cr |= 1u;                // MSISON
                cfgr1 &= ~3u;
            }
            Set(CR, cr);
            Set(CFGR1, cfgr1);
        }

        protected override void OnWrite(long offset, uint value)
        {
            if(offset == CSR)
            {
                if((value & (1u << 23)) != 0) resetFlags = 0;
                return;
            }
            if(offset == AHB3RSTR && (value & (1u << 5)) != 0)
            {
                if(machine.TryGetByName("sysbus.adc4", out IPeripheral adc4)) adc4.Reset();
            }
            if(offset == AHB2RSTR1 && (value & (1u << 10)) != 0)
            {
                if(machine.TryGetByName("sysbus.adc1", out IPeripheral adc1)) adc1.Reset();
            }
            // TIM6RST（APB1RSTR1 bit 4）：HAL_TIM_Base_MspInit（0x080E90F4）開時脈後、HAL_TIM_Base_MspDeInit（0x080E9180，
            // STOP2 前由 lowpower_enter_stop2 0x082B5A04 呼叫）都把 bit 4 拉高再放下。重置清掉 SR.UIF／DIER，IRQ49 不再維持高電位，
            // 接著 0x08297858 寫 ICPR 清 pending 才有效。STOP2 路徑只 DeInit TIM6；TIM3 分支（bit 1）未建模，TIM7 在 Application 無引用。
            if(offset == APB1RSTR1 && (value & Tim6Bit) != 0)
            {
                if(machine.TryGetByName("sysbus.tim6", out LimitTimer tim6))
                {
                    tim6.Reset();
                    tim6GatedEnable = false;
                }
            }
            // TIM6EN（APB1ENR1 bit 4）：時脈關閉期間 TIM6 不計數、不產生新的更新中斷；重新開啟時恢復關閉前的 CEN。
            // 時脈關閉時韌體對 TIM6 暫存器的寫入仍會被 Renode 內建 STM32_Timer 接受（實機會被忽略），原廠沒有這種存取。
            if(offset == APB1ENR1)
            {
                var wasOn = (Get(APB1ENR1) & Tim6Bit) != 0;
                var isOn = (value & Tim6Bit) != 0;
                if(wasOn != isOn && machine.TryGetByName("sysbus.tim6", out LimitTimer tim6))
                {
                    if(!isOn)
                    {
                        tim6GatedEnable = tim6.Enabled;
                        tim6.Enabled = false;
                    }
                    else
                    {
                        if(tim6GatedEnable) tim6.Enabled = true;
                        tim6GatedEnable = false;
                    }
                }
            }
            base.OnWrite(offset, value);
        }

        public override void Reset()
        {
            base.Reset();
            tim6GatedEnable = false;
        }

        private bool tim6GatedEnable;
        private uint resetFlags;
        private const uint Tim6Bit = 1u << 4;
        private const long AHB2RSTR1 = 0x64;
        private const long AHB3RSTR = 0x6C;
        private const long APB1RSTR1 = 0x74;
        private const long APB1ENR1 = 0x9C;
        private const long CSR = 0xF4;

        private static uint Mirror(uint value, int[,] pairs)
        {
            for(var i = 0; i < pairs.GetLength(0); i++)
            {
                var on = pairs[i, 0];
                var ready = pairs[i, 1];
                if(((value >> on) & 1) != 0)
                {
                    value |= 1u << ready;
                }
                else
                {
                    value &= ~(1u << ready);
                }
            }
            return value;
        }

        private const long CR = 0x00;
        private const long CFGR1 = 0x1C;
        private const long BDCR = 0xF0;
        // (enable, ready)：MSIS、MSIK、HSI、HSI48、SHSI、HSE、PLL1、PLL2、PLL3
        private static readonly int[,] CrReady = { { 0, 2 }, { 4, 5 }, { 8, 10 }, { 12, 13 }, { 14, 15 }, { 16, 17 }, { 24, 25 }, { 26, 27 }, { 28, 29 } };
        // LSE、LSESYS、LSI
        private static readonly int[,] BdcrReady = { { 0, 1 }, { 7, 11 }, { 26, 27 } };
    }

    public class STM32U5_PWR : STM32U5_RegisterFile
    {
        public STM32U5_PWR(IMachine machine) : base(machine) { }

        public override void Reset()
        {
            base.Reset();
            sr = 0;
            wusr = 0;
        }

        protected override uint OnRead(long offset)
        {
            var v = Get(offset);
            if(offset == VOSR)
            {
                // VOSRDY 恆為 1，BOOSTRDY 跟隨 BOOSTEN
                return v | (1u << 15) | (((v >> 18) & 1u) << 14);
            }
            if(offset == SR)
            {
                return sr;
            }
            if(offset == SVMSR)
            {
                // ACTVOS 跟隨 VOSR.VOS，ACTVOSRDY 為 1
                return (v & ~0x30000u) | (Get(VOSR) & 0x30000u) | (1u << 15);
            }
            if(offset == WUSR)
            {
                return wusr;
            }
            return v;
        }

        protected override void OnWrite(long offset, uint value)
        {
            if(offset == CR1)
            {
                base.OnWrite(offset, value);
                // LPMS=2 為 STOP2（pwr_enter_low_power 0x083016B0 寫 LPMS=2 後設 SLEEPDEEP，再於 0x083016E8 WFI；開機初始化只寫 LPMS=0）。
                // 寫入當下只記錄，STOPF 與時脈切換等 CPU 真的停在 WFI（TranslationCPU 的 WFI 狀態掛鉤 true）且 SCR.SLEEPDEEP=1 才生效；
                // 已有 pending 中斷而 WFI 立即返回時，實機不進 STOP，這裡也不動。找不到可掛鉤的 CPU 時退回寫入當下生效（舊行為）。
                if((value & 7u) == 2u)
                {
                    Lpms2Writes++;
                    if(!DeferStopUntilWfi || !EnsureWfiHook())
                    {
                        EnterStop();
                    }
                }
                return;
            }
            if(offset == SR)
            {
                if((value & 1u) != 0) // CSSF
                {
                    sr &= ~0x6u;      // 清 STOPF 與 SBF
                }
                return;
            }
            if(offset == WUSCR)
            {
                wusr &= ~(value & 0xFFu);
                return;
            }
            base.OnWrite(offset, value);
        }

        // 監看計數（唯讀）：韌體寫 LPMS=2 的次數與真正進入 STOP 的次數；兩者差值就是 WFI 因 pending 中斷立即返回的次數。
        public int Lpms2Writes { get; private set; }
        // false：退回 12-05 之前「寫 LPMS=2 當下就設 STOPF、切時脈」的行為（A/B 比對用）。
        public bool DeferStopUntilWfi { get; set; } = true;
        public int StopEntries { get; private set; }

        private bool EnsureWfiHook()
        {
            if(wfiHooked)
            {
                return true;
            }
            foreach(var cpu in machine.SystemBus.GetCPUs())
            {
                if(cpu is TranslationCPU translation)
                {
                    translation.AddHookAtWfiStateChange(OnWfiStateChange);
                    wfiHooked = true;
                }
            }
            return wfiHooked;
        }

        private void OnWfiStateChange(bool entering)
        {
            if(!entering || (Get(CR1) & 7u) != 2u)
            {
                return;
            }
            if((machine.SystemBus.ReadDoubleWord(ScbScr) & SleepDeep) == 0)
            {
                return;
            }
            EnterStop();
        }

        private void EnterStop()
        {
            StopEntries++;
            sr |= 1u << 1; // STOPF
            if(machine.TryGetByName("sysbus.rcc", out STM32U5_RCC rcc))
            {
                rcc.OnStopExit();
            }
        }

        private bool wfiHooked;   // 掛鉤留在 CPU 上，跨機器重置保留
        private const ulong ScbScr = 0xE000ED10;
        private const uint SleepDeep = 1u << 2;
        private uint sr, wusr;
        private const long CR1 = 0x00;
        private const long VOSR = 0x0C;
        private const long SR = 0x38;
        private const long SVMSR = 0x3C;
        private const long WUSR = 0x44;
        private const long WUSCR = 0x48;
    }

    public class STM32U5_ICACHE : STM32U5_RegisterFile
    {
        public STM32U5_ICACHE(IMachine machine) : base(machine) { }

        protected override uint OnRead(long offset)
        {
            // SR：BUSYF=0、BSYENDF=1，invalidate 立即完成
            return offset == SR ? 0x2u : Get(offset);
        }

        private const long SR = 0x04;
    }

    // GPIO 腳位電位：output 模式 = ODR；其餘模式 = 外部驅動值（Drive），沒驅動時依 PUPDR（上拉 1、下拉 0、浮接 0）。
    // 輸出 n（Connections）跟隨腳位 n 的電位，接到 EXTI。
    public class STM32U5_GPIO : STM32U5_RegisterFile, INumberedGPIOOutput
    {
        public STM32U5_GPIO(IMachine machine, uint modeResetValue = 0xFFFFFFFF, uint pullResetValue = 0) : base(machine)
        {
            this.modeResetValue = modeResetValue;
            this.pullResetValue = pullResetValue;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 16; i++)
            {
                c[i] = new GPIO();
            }
            Connections = c;
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        // monitor：gpioPortC Drive 8 true（外部把 PC8 拉高）；Release 8 回到浮接
        public void Drive(int pin, bool level)
        {
            driven[pin] = level;
            Propagate();
        }

        public void Release(int pin)
        {
            driven.Remove(pin);
            Propagate();
        }

        // 外部晶片送一個脈衝（例如 TE、觸控中斷）：先驅動 level，再回到 !level
        public void Pulse(int pin, bool level)
        {
            Drive(pin, level);
            Drive(pin, !level);
        }

        // 板外模型（例如 BESProgrammer 監看 PG0）訂閱腳位電位變化；Connections 已接到 EXTI，一條 GPIO 不再多接終點。
        public event Action<int, bool> PinChanged;

        private void Propagate()
        {
            var level = Level();
            var changed = level ^ lastLevel;
            lastLevel = level;
            for(var pin = 0; pin < 16; pin++)
            {
                Connections[pin].Set(((level >> pin) & 1) != 0);
            }
            if(changed == 0 || PinChanged == null) return;
            for(var pin = 0; pin < 16; pin++)
            {
                if(((changed >> pin) & 1) != 0) PinChanged(pin, ((level >> pin) & 1) != 0);
            }
        }

        private uint lastLevel;

        public bool GetPin(int pin) => ((Level() >> pin) & 1) != 0;

        // MODER 的 2 bits：0 輸入、1 輸出、2 AF、3 analog（板外模型用來判斷韌體是否已設好握手腳，例如 BESComm）
        public int GetMode(int pin) => (int)((Get(MODER) >> (2 * pin)) & 3);

        protected override uint ResetValue(long offset)
        {
            switch(offset)
            {
            case MODER: return modeResetValue;
            case PUPDR: return pullResetValue;
            default: return 0;
            }
        }

        protected override uint OnRead(long offset)
        {
            if(offset == IDR)
            {
                return Level();
            }
            return Get(offset);
        }

        protected override void OnWrite(long offset, uint value)
        {
            switch(offset)
            {
            case BSRR:
                Set(ODR, (Get(ODR) | (value & 0xFFFF)) & ~(value >> 16));
                break;
            case BRR:
                Set(ODR, Get(ODR) & ~(value & 0xFFFF));
                break;
            case IDR:
                return;
            default:
                Set(offset, value);
                break;
            }
            Propagate();
        }

        private uint Level()
        {
            var moder = Get(MODER);
            var pupdr = Get(PUPDR);
            var odr = Get(ODR);
            uint v = 0;
            for(var pin = 0; pin < 16; pin++)
            {
                var mode = (moder >> (2 * pin)) & 3;
                bool level;
                if(mode == 1)
                {
                    level = ((odr >> pin) & 1) != 0;
                }
                else if(!driven.TryGetValue(pin, out level))
                {
                    // RM0456 GPIO analog 組態：弱上拉／下拉停用。HAL_GPIO_DeInit 先改 MODER 再清 PUPDR，
                    // 若 analog 仍套用上拉，PG0（BES 重置腳）會在 DeInit 中途多出一個假脈衝。
                    level = mode != 3 && ((pupdr >> (2 * pin)) & 3) == 1;
                }
                if(level)
                {
                    v |= 1u << pin;
                }
            }
            return v;
        }

        private const long MODER = 0x00, PUPDR = 0x0C, IDR = 0x10, ODR = 0x14, BSRR = 0x18, BRR = 0x28;
        private readonly uint modeResetValue;
        private readonly uint pullResetValue;
        private readonly Dictionary<int, bool> driven = new Dictionary<int, bool>();
    }

    public class STM32U5_DMA2D : STM32U5_RegisterFile
    {
        public STM32U5_DMA2D(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
        }

        public GPIO IRQ { get; }

        public override long Size => 0xC00;

        public int TransferCount { get; private set; }

        public override void Reset()
        {
            base.Reset();
            UpdateIrq();
        }

        protected override void OnWrite(long offset, uint value)
        {
            switch(offset)
            {
            case CR:
                Set(CR, value & ~(START | ABORT));
                if((value & ABORT) != 0)
                {
                    UpdateIrq();
                    return;
                }
                if((value & START) != 0)
                {
                    Transfer(value);
                }
                UpdateIrq();
                return;
            case IFCR:
                Set(ISR, Get(ISR) & ~(value & 0x3F));
                UpdateIrq();
                return;
            case ISR:
                return;
            case FGPFCCR:
            case BGPFCCR:
                Set(offset, value & ~ClutStart);
                if((value & ClutStart) != 0)
                {
                    var foreground = offset == FGPFCCR;
                    LoadClut(Get(foreground ? FGCMAR : BGCMAR), foreground ? FGCLUT : BGCLUT, value);
                }
                return;
            default:
                Set(offset, value);
                return;
            }
        }

        private void LoadClut(uint address, long clut, uint pfccr)
        {
            var count = (int)((pfccr >> 8) & 0xFF) + 1;
            var format = (pfccr & ClutRgb888) != 0 ? 1 : 0;
            var stride = Bpp(format);
            var source = machine.GetSystemBus(this).ReadBytes(address, count * stride);
            for(var i = 0; i < count; i++)
            {
                Set(clut + 4 * i, Decode(source, i * stride, format));
            }
            Set(ISR, Get(ISR) | ClutComplete);
            UpdateIrq();
        }

        private void Transfer(uint cr)
        {
            var mode = (cr >> 16) & 7;
            var nlr = Get(NLR);
            var lines = (int)(nlr & 0xFFFF);
            var pixels = (int)((nlr >> 16) & 0x3FFF);
            var outCm = (int)(Get(OPFCCR) & 7);
            var outBpp = Bpp(outCm);
            var outAddr = (ulong)Get(OMAR);
            var outOff = (int)(Get(OOR) & 0xFFFF);
            var bus = machine.GetSystemBus(this);
            TransferCount++;
            this.Log(LogLevel.Debug, "DMA2D mode {0} {1}x{2} out=0x{3:X8} cm={4}", mode, pixels, lines, outAddr, outCm);
            if(lines == 0 || pixels == 0 || outBpp == 0)
            {
                Set(ISR, Get(ISR) | TCIF);
                return;
            }
            var fg = new Layer(Get(FGMAR), Get(FGOR) & 0xFFFF, Get(FGPFCCR), Get(FGCOLR));
            var bg = new Layer(Get(BGMAR), Get(BGOR) & 0xFFFF, Get(BGPFCCR), Get(BGCOLR));
            if(mode == ModeM2M && fg.BitsPerPixel < 8)
            {
                // A raw copy to the byte-aligned output formats requires byte-aligned input.
                Set(ISR, Get(ISR) | ConfigurationError);
                return;
            }
            byte[] ReadRow(Layer layer, int y, out int firstNibble)
            {
                var startBit = (ulong)y * (uint)(pixels + layer.Offset) * (uint)layer.BitsPerPixel;
                var bitOffset = (int)(startBit & 7);
                firstNibble = bitOffset / 4;
                return bus.ReadBytes(layer.Address + startBit / 8, (bitOffset + pixels * layer.BitsPerPixel + 7) / 8);
            }
            var row = new byte[pixels * outBpp];
            for(var y = 0; y < lines; y++)
            {
                byte[] fgRow = null, bgRow = null;
                int fgNibble = 0, bgNibble = 0;
                if(mode != ModeR2M && mode != ModeBlendFixedFg)
                {
                    fgRow = ReadRow(fg, y, out fgNibble);
                }
                if(mode == ModeBlend || mode == ModeBlendFixedFg)
                {
                    bgRow = ReadRow(bg, y, out bgNibble);
                }
                for(var x = 0; x < pixels; x++)
                {
                    uint argb;
                    if(mode == ModeR2M)
                    {
                        argb = OutputColorToArgb(Get(OCOLR), outCm);
                    }
                    else if(mode == ModeM2M)
                    {
                        Array.Copy(fgRow, x * outBpp, row, x * outBpp, Math.Min(outBpp, fgRow.Length - x * outBpp));
                        continue;
                    }
                    else
                    {
                        var f = mode == ModeBlendFixedFg ? (fg.Color | 0xFF000000u) : InputPixel(fg, fgRow, x, fgNibble, FGCLUT);
                        f = fg.ApplyAlpha(f);
                        if(mode == ModeBlend || mode == ModeBlendFixedFg || mode == ModeBlendFixedBg)
                        {
                            var b = mode == ModeBlendFixedBg ? (bg.Color | 0xFF000000u) : bg.ApplyAlpha(InputPixel(bg, bgRow, x, bgNibble, BGCLUT));
                            argb = Blend(f, b);
                        }
                        else
                        {
                            argb = f;
                        }
                    }
                    Store(row, x * outBpp, argb, outCm);
                }
                bus.WriteBytes(row, outAddr + (ulong)(y * (pixels + outOff) * outBpp));
            }
            Set(ISR, Get(ISR) | TCIF);
        }

        private uint InputPixel(Layer layer, byte[] row, int x, int firstNibble, long clut)
        {
            if(layer.Cm == L8)
            {
                return layer.ClutAlpha | Get(clut + 4 * row[x]);
            }
            if(layer.BitsPerPixel == 4)
            {
                var index = x + firstNibble;
                var value = (row[index / 2] >> (4 * (index & 1))) & 0xF;
                return layer.Cm == L4 ? layer.ClutAlpha | Get(clut + 4 * value)
                    : layer.Color | ((uint)value * 0x11 << 24);
            }
            return Decode(row, x * Bpp(layer.Cm), layer.Cm) | (layer.Cm == A8 ? layer.Color : 0u);
        }

        private static uint Blend(uint f, uint b)
        {
            var a = (f >> 24) & 0xFF;
            Func<int, uint> ch = shift =>
            {
                var fc = (f >> shift) & 0xFF;
                var bc = (b >> shift) & 0xFF;
                return ((fc * a + bc * (255 - a)) / 255) << shift;
            };
            var outA = a + (((b >> 24) & 0xFF) * (255 - a)) / 255;
            return (outA << 24) | ch(16) | ch(8) | ch(0);
        }

        public static int Bpp(int cm)
        {
            switch(cm)
            {
            case 0: return 4;          // ARGB8888
            case 1: return 3;          // RGB888
            case 2: case 3: case 4: return 2;   // RGB565 / ARGB1555 / ARGB4444
            case L8: case 6: case A8: return 1; // L8 / AL44 / A8
            case 7: return 2;          // AL88
            default: return 0;         // L4 / A4 以半 byte 取樣
            }
        }

        private static uint OutputColorToArgb(uint v, int cm)
        {
            return cm == 0 ? v : cm == 1 ? (0xFF000000u | (v & 0xFFFFFF)) : Decode(BitConverter.GetBytes(v), 0, cm);
        }

        public static uint Decode(byte[] d, int o, int cm)
        {
            switch(cm)
            {
            case 0:
                return BitConverter.ToUInt32(d, o);
            case 1:
                return 0xFF000000u | (uint)(d[o + 2] << 16 | d[o + 1] << 8 | d[o]);
            case 2:
                {
                    var p = (uint)(d[o] | d[o + 1] << 8);
                    var r = (p >> 11) & 0x1F;
                    var g = (p >> 5) & 0x3F;
                    var b = p & 0x1F;
                    return 0xFF000000u | ((r << 3 | r >> 2) << 16) | ((g << 2 | g >> 4) << 8) | (b << 3 | b >> 2);
                }
            case 3:
                {
                    var p = (uint)(d[o] | d[o + 1] << 8);
                    var a = (p >> 15) != 0 ? 0xFFu : 0u;
                    var r = (p >> 10) & 0x1F;
                    var g = (p >> 5) & 0x1F;
                    var b = p & 0x1F;
                    return (a << 24) | ((r << 3) << 16) | ((g << 3) << 8) | (b << 3);
                }
            case 4:
                {
                    var p = (uint)(d[o] | d[o + 1] << 8);
                    return (((p >> 12) & 0xF) * 0x11 << 24) | (((p >> 8) & 0xF) * 0x11 << 16) | (((p >> 4) & 0xF) * 0x11 << 8) | ((p & 0xF) * 0x11);
                }
            case 5:
                return 0xFF000000u | (uint)(d[o] * 0x010101);
            case 6:
                return ((uint)((d[o] >> 4) * 0x11) << 24) | (uint)((d[o] & 0xF) * 0x11 * 0x010101);
            case 7:
                return ((uint)d[o + 1] << 24) | (uint)(d[o] * 0x010101);
            case 9:
                return (uint)d[o] << 24;
            default:
                return 0;
            }
        }

        public static void Store(byte[] row, int o, uint argb, int cm)
        {
            var r = (argb >> 16) & 0xFF;
            var g = (argb >> 8) & 0xFF;
            var b = argb & 0xFF;
            switch(cm)
            {
            case 0:
                Array.Copy(BitConverter.GetBytes(argb), 0, row, o, 4);
                break;
            case 1:
                row[o] = (byte)b;
                row[o + 1] = (byte)g;
                row[o + 2] = (byte)r;
                break;
            case 2:
                {
                    var p = (r >> 3) << 11 | (g >> 2) << 5 | (b >> 3);
                    row[o] = (byte)p;
                    row[o + 1] = (byte)(p >> 8);
                }
                break;
            case 3:
                {
                    var p = ((argb >> 31) << 15) | (r >> 3) << 10 | (g >> 3) << 5 | (b >> 3);
                    row[o] = (byte)p;
                    row[o + 1] = (byte)(p >> 8);
                }
                break;
            case 4:
                {
                    var p = ((argb >> 28) << 12) | (r >> 4) << 8 | (g >> 4) << 4 | (b >> 4);
                    row[o] = (byte)p;
                    row[o + 1] = (byte)(p >> 8);
                }
                break;
            }
        }

        private void UpdateIrq()
        {
            // CR 的中斷致能位元 [13:8] 對應 ISR [5:0]
            IRQ.Set((Get(ISR) & ((Get(CR) >> 8) & 0x3F)) != 0);
        }

        private class Layer
        {
            public Layer(uint address, uint offset, uint pfccr, uint color)
            {
                Address = address;
                Offset = (int)offset;
                Cm = (int)(pfccr & 0xF);
                AlphaMode = (pfccr >> 16) & 3;
                Alpha = (pfccr >> 24) & 0xFF;
                Color = color & 0xFFFFFF;
                ClutAlpha = (pfccr & ClutRgb888) != 0 ? 0xFF000000u : 0;
            }

            public uint ApplyAlpha(uint argb)
            {
                var a = (argb >> 24) & 0xFF;
                a = AlphaMode == 1 ? Alpha : AlphaMode == 2 ? (a * Alpha) / 255 : a;
                return (a << 24) | (argb & 0xFFFFFF);
            }

            public ulong Address { get; }
            public int Offset { get; }
            public int Cm { get; }
            public int BitsPerPixel => Cm == L4 || Cm == A4 ? 4 : 8 * Bpp(Cm);
            public uint ClutAlpha { get; }
            public uint AlphaMode { get; }
            public uint Alpha { get; }
            public uint Color { get; }
        }

        private const long CR = 0x00, ISR = 0x04, IFCR = 0x08, FGMAR = 0x0C, FGOR = 0x10, BGMAR = 0x14, BGOR = 0x18;
        private const long FGPFCCR = 0x1C, FGCOLR = 0x20, BGPFCCR = 0x24, BGCOLR = 0x28, FGCMAR = 0x2C, BGCMAR = 0x30;
        private const long OPFCCR = 0x34, OCOLR = 0x38, FGCLUT = 0x400, BGCLUT = 0x800;
        private const long OMAR = 0x3C, OOR = 0x40, NLR = 0x44;
        private const uint START = 1u << 0, ABORT = 1u << 2, TCIF = 1u << 1;
        private const uint ConfigurationError = 1u << 5, ClutComplete = 1u << 4, ClutRgb888 = 1u << 4, ClutStart = 1u << 5;
        private const uint ModeM2M = 0, ModeBlend = 2, ModeR2M = 3, ModeBlendFixedFg = 4, ModeBlendFixedBg = 5;
        private const int L8 = 5, L4 = 8, A8 = 9, A4 = 10;
    }

    public class STM32U5_LTDC : STM32U5_RegisterFile
    {
        public STM32U5_LTDC(IMachine machine) : base(machine) { }

        public override void Reset()
        {
            base.Reset();
            Array.Clear(clut, 0, clut.Length);
        }

        protected override void OnWrite(long offset, uint value)
        {
            // SRCR：IMR／VBR 寫 1 後由硬體在 reload 完成時清 0
            Set(offset, offset == SRCR ? 0u : value);
            if(offset == Layer1 + CLUTWR || offset == Layer2 + CLUTWR)
            {
                var layer = offset == Layer1 + CLUTWR ? 0 : 1;
                clut[layer, (int)(value >> 24)] = value & 0xFFFFFF;
            }
        }

        public void DumpFrame(string path)
        {
            var rgb = RenderFrame(out var width, out var height);
            if(rgb == null)
            {
                this.Log(LogLevel.Debug, "LTDC active area is not configured; skipping frame dump");
                return;
            }
            WriteFrame(path, width, height, rgb);
        }

        internal bool Enabled => (Get(GCR) & 1u) != 0;

        internal byte[] RenderFrame(out int width, out int height)
        {
            var backPorch = Get(BPCR);
            var active = Get(AWCR);
            var xOrigin = (int)((backPorch >> 16) & 0xFFF) + 1;
            var yOrigin = (int)(backPorch & 0x7FF) + 1;
            width = (int)((active >> 16) & 0xFFF) - xOrigin + 1;
            height = (int)(active & 0x7FF) - yOrigin + 1;
            if(width <= 0 || height <= 0)
            {
                return null;
            }

            var rgb = new byte[width * height * 3];
            var background = Get(BCCR);
            for(var i = 0; i < rgb.Length; i += 3)
            {
                rgb[i] = (byte)(background >> 16);
                rgb[i + 1] = (byte)(background >> 8);
                rgb[i + 2] = (byte)background;
            }
            DrawLayer(rgb, width, height, xOrigin, yOrigin, 0);
            DrawLayer(rgb, width, height, xOrigin, yOrigin, 1);
            return rgb;
        }

        internal static void WriteFrame(string path, int width, int height, byte[] rgb)
        {
            var header = Encoding.ASCII.GetBytes(FormattableString.Invariant($"P6\n{width} {height}\n255\n"));
            using(var output = File.Create(path))
            {
                output.Write(header, 0, header.Length);
                output.Write(rgb, 0, rgb.Length);
            }
        }

        private void DrawLayer(byte[] rgb, int width, int height, int xOrigin, int yOrigin, int layer)
        {
            var registers = layer == 0 ? Layer1 : Layer2;
            var alpha = (int)(Get(registers + CACR) & 0xFF);
            if((Get(registers + CR) & 1) == 0 || alpha == 0)
            {
                return;
            }

            var hWindow = Get(registers + WHPCR);
            var vWindow = Get(registers + WVPCR);
            var left = (int)(hWindow & 0xFFF) - xOrigin;
            var top = (int)(vWindow & 0xFFF) - yOrigin;
            var right = (int)((hWindow >> 16) & 0xFFF) - xOrigin + 1;
            var bottom = (int)((vWindow >> 16) & 0xFFF) - yOrigin + 1;
            var format = (int)(Get(registers + PFCR) & 7);
            var bytesPerPixel = STM32U5_DMA2D.Bpp(format);
            var line = Get(registers + CFBLR);
            var pitch = (int)((line >> 16) & 0x1FFF);
            var lineBytes = (int)(line & 0x1FFF) - 3;
            var lines = (int)(Get(registers + CFBLNR) & 0x7FF);
            var xStart = Math.Max(left, 0);
            var yStart = Math.Max(top, 0);
            var xEnd = Math.Min(Math.Min(right, width), left + Math.Min(lineBytes, pitch) / bytesPerPixel);
            var yEnd = Math.Min(Math.Min(bottom, height), top + lines);
            if(xStart >= xEnd || yStart >= yEnd)
            {
                return;
            }

            var address = (ulong)Get(registers + CFBAR);
            var bus = machine.GetSystemBus(this);
            for(var y = yStart; y < yEnd; y++)
            {
                var rowAddress = address + (ulong)((y - top) * pitch + (xStart - left) * bytesPerPixel);
                var row = bus.ReadBytes(rowAddress, (xEnd - xStart) * bytesPerPixel);
                for(var x = xStart; x < xEnd; x++)
                {
                    var source = (x - xStart) * bytesPerPixel;
                    var color = format == 5 ? clut[layer, row[source]] : STM32U5_DMA2D.Decode(row, source, format);
                    var dest = (y * width + x) * 3;
                    rgb[dest] = BlendChannel((byte)(color >> 16), rgb[dest], alpha);
                    rgb[dest + 1] = BlendChannel((byte)(color >> 8), rgb[dest + 1], alpha);
                    rgb[dest + 2] = BlendChannel((byte)color, rgb[dest + 2], alpha);
                }
            }
        }

        private static byte BlendChannel(byte source, byte dest, int alpha)
        {
            return (byte)((source * alpha + dest * (255 - alpha)) / 255);
        }

        private readonly uint[,] clut = new uint[2, 256];
        private const long BPCR = 0x0C, AWCR = 0x10, GCR = 0x18, SRCR = 0x24, BCCR = 0x2C;
        private const long Layer1 = 0x84, Layer2 = 0x104;
        private const long CR = 0x00, WHPCR = 0x04, WVPCR = 0x08, PFCR = 0x10, CACR = 0x14;
        private const long CFBAR = 0x28, CFBLR = 0x2C, CFBLNR = 0x30, CLUTWR = 0x40;
    }

    public class STM32U5_DSI : STM32U5_RegisterFile
    {
        public STM32U5_DSI(IMachine machine, STM32U5_LTDC ltdc) : base(machine)
        {
            this.ltdc = ltdc;
            IRQ = new GPIO();
            tearingEffectTimer = new LimitTimer(machine.ClockSource, 60, this, "panel_te", 1,
                Direction.Descending, false, WorkMode.Periodic, true);
            tearingEffectTimer.LimitReached += SignalTearingEffect;
        }

        public GPIO IRQ { get; }

        public override long Size => 0x1000;

        public int RefreshCount { get; private set; }

        public int CommandCount { get; private set; }

        public bool TrackPanelPower { get; set; }

        public bool PanelLit => panelDisplayOn && !panelSleeping;

        public void DumpPanel(STM32U5_LTDC ltdc, string path)
        {
            if(!TrackPanelPower)
            {
                ltdc.DumpFrame(path);
            }
            else if(PanelLit && panelGram != null)
            {
                STM32U5_LTDC.WriteFrame(path, gramWidth, gramHeight, panelGram);
            }
            else
            {
                // Scanned-out pixels are black while the 466×466 AMOLED is off.
                STM32U5_LTDC.WriteFrame(path, 466, 466, new byte[466 * 466 * 3]);
            }
        }

        // 選配面板輸入。Bootloader 等 TE IRQ 才送出已畫好的 framebuffer。
        public bool PanelTearingEffect
        {
            get => tearingEffectTimer.Enabled;
            set => tearingEffectTimer.Enabled = value;
        }

        // monitor：dsi SetReadResponse 0xDA "0x12"（DCS 讀取命令 0xDA 回 1 byte 0x12）；多 byte 以空白分隔
        public void SetReadResponse(int command, string bytes)
        {
            var list = new List<byte>();
            foreach(var tok in bytes.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                list.Add(Convert.ToByte(tok, tok.StartsWith("0x") ? 16 : 10));
            }
            readResponses[command & 0xFF] = list.ToArray();
        }

        public override void Reset()
        {
            base.Reset();
            readFifo.Clear();
            clockUlps = false;
            dataUlps = false;
            panelDisplayOn = false;
            panelSleeping = true;
            panelGram = null;
            UpdateIrq();
        }

        protected override uint OnRead(long offset)
        {
            switch(offset)
            {
            case GPDR:
                {
                    uint v = 0;
                    for(var i = 0; i < 4 && readFifo.Count > 0; i++)
                    {
                        v |= (uint)readFifo.Dequeue() << (8 * i);
                    }
                    return v;
                }
            case GPSR:
                // CMDFE、PWRFE 恆為 1（FIFO 立即送出）；PRDFE 依讀取 FIFO
                return 0x1u | 0x4u | (readFifo.Count == 0 ? 0x10u : 0u);
            case PSR:
                // D-PHY PSSC/UANC、PSS0/UAN0、PSS1/UAN1。
                return (clockUlps ? 0u : ClockLaneReady) | (dataUlps ? 0u : DataLanesReady);
            case WISR:
                // RRS（regulator ready）、PLLLS（PLL locked）恆為 1，其餘為事件旗標
                return Get(WISR) | (1u << 12) | (1u << 8);
            default:
                return Get(offset);
            }
        }

        protected override void OnWrite(long offset, uint value)
        {
            switch(offset)
            {
            case GHCR:
                Packet(value);
                return;
            case WIFCR:
                Set(WISR, Get(WISR) & ~value);
                UpdateIrq();
                return;
            case WIER:
                Set(WIER, value);
                UpdateIrq();
                return;
            case WCR:
                Set(WCR, value & ~LTDCEN);
                if((value & LTDCEN) != 0)
                {
                    // command mode 刷新一個畫面：立即完成，報 End of Refresh
                    if(TrackPanelPower && (value & DSIEN) != 0 && (Get(CR) & 1u) != 0
                        && ltdc.Enabled && !clockUlps && !dataUlps && !panelSleeping)
                    {
                        var frame = ltdc.RenderFrame(out var width, out var height);
                        if(frame != null)
                        {
                            panelGram = frame;
                            gramWidth = width;
                            gramHeight = height;
                        }
                    }
                    RefreshCount++;
                    Set(WISR, Get(WISR) | ERIF);
                    UpdateIrq();
                }
                return;
            case PUCR:
                Set(PUCR, value);
                // ULPS 進出立即完成。韌體用 PSR 的 active-not 旗標確認時鐘及資料 lane。
                if((value & 0x3) != 0) clockUlps = (value & 0x2) == 0;
                if((value & 0xC) != 0) dataUlps = (value & 0x8) == 0;
                return;
            case PCTLR:
                Set(PCTLR, value);
                // HAL_DSI_DeInit 關閉 D-PHY，下一次啟動從 stop state 開始。
                if((value & 0x6) == 0)
                {
                    Set(PUCR, 0);
                    clockUlps = false;
                    dataUlps = false;
                }
                return;
            default:
                Set(offset, value);
                return;
            }
        }

        private void Packet(uint ghcr)
        {
            CommandCount++;
            var dataType = ghcr & 0x3F;
            var data0 = (ghcr >> 8) & 0xFF;
            this.Log(LogLevel.Debug, "DSI packet DT=0x{0:X2} data=0x{1:X4}", dataType, (ghcr >> 8) & 0xFFFF);
            if(TrackPanelPower && (dataType == 0x05 || dataType == 0x15))
            {
                var wasLit = PanelLit;
                switch(data0)
                {
                case 0x10: panelSleeping = true; break;
                case 0x11: panelSleeping = false; break;
                case 0x28: panelDisplayOn = false; break;
                case 0x29: panelDisplayOn = true; break;
                }
                if(wasLit != PanelLit)
                {
                    this.Log(LogLevel.Info, "AMOLED {0} (DCS 0x{1:X2})", PanelLit ? "on" : "off", data0);
                }
            }
            // 讀取類：generic read 0x04/0x14/0x24、DCS read 0x06
            if(dataType == 0x04 || dataType == 0x14 || dataType == 0x24 || dataType == 0x06)
            {
                readFifo.Clear();
                if(readResponses.TryGetValue((int)data0, out var resp))
                {
                    foreach(var b in resp)
                    {
                        readFifo.Enqueue(b);
                    }
                }
                else
                {
                    this.Log(LogLevel.Info, "DSI read of 0x{0:X2} without a configured panel response; returning 0", data0);
                    readFifo.Enqueue(0);
                }
            }
        }

        private void UpdateIrq()
        {
            IRQ.Set((Get(WISR) & Get(WIER) & (TEIF | ERIF)) != 0);
        }

        private void SignalTearingEffect()
        {
            if((!TrackPanelPower || PanelLit) && (Get(WIER) & TEIF) != 0)
            {
                Set(WISR, Get(WISR) | TEIF);
                UpdateIrq();
            }
        }

        private const long CR = 0x04, GHCR = 0x6C, GPDR = 0x70, GPSR = 0x74, PCTLR = 0xA0, PUCR = 0xA8, PSR = 0xB0;
        private const long WCR = 0x404, WIER = 0x408, WISR = 0x40C, WIFCR = 0x410;
        private const uint DSIEN = 1u << 3, LTDCEN = 1u << 2, ERIF = 1u << 1, TEIF = 1u << 0;
        private const uint ClockLaneReady = (1u << 2) | (1u << 3);
        private const uint DataLanesReady = (1u << 4) | (1u << 5) | (1u << 7) | (1u << 8);
        private readonly Queue<byte> readFifo = new Queue<byte>();
        private readonly Dictionary<int, byte[]> readResponses = new Dictionary<int, byte[]>();
        private readonly LimitTimer tearingEffectTimer;
        private readonly STM32U5_LTDC ltdc;
        private byte[] panelGram;
        private int gramWidth, gramHeight;
        private bool clockUlps, dataUlps;
        private bool panelDisplayOn, panelSleeping = true;
    }

    // CRC：DR 0x00、IDR 0x04、CR 0x08、INIT 0x10、POL 0x14。DR 的 8/16/32-bit 寫入各餵入該寬度的位元。
    public class STM32U5_CRC : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public STM32U5_CRC()
        {
            Reset();
        }

        public long Size => 0x400;

        public void Reset()
        {
            init = 0xFFFFFFFF;
            pol = 0x04C11DB7;
            cr = 0;
            idr = 0;
            crc = init;
        }

        public uint ReadDoubleWord(long offset) => Read(offset);

        public ushort ReadWord(long offset) => (ushort)Read(offset);

        public byte ReadByte(long offset) => (byte)Read(offset);

        public void WriteDoubleWord(long offset, uint value)
        {
            Write(offset, value, 32);
        }

        public void WriteWord(long offset, ushort value)
        {
            Write(offset, value, 16);
        }

        public void WriteByte(long offset, byte value)
        {
            Write(offset, value, 8);
        }

        private int Width
        {
            get
            {
                switch((cr >> 3) & 3)
                {
                case 0: return 32;
                case 1: return 16;
                case 2: return 8;
                default: return 7;
                }
            }
        }

        private uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00:
                var w = Width;
                var v = crc & Mask(w);
                return (cr & 0x80) != 0 ? Reflect(v, w) : v;
            case 0x04: return idr;
            case 0x08: return cr;
            case 0x10: return init;
            case 0x14: return pol;
            default: return 0;
            }
        }

        private void Write(long offset, uint value, int bits)
        {
            switch(offset)
            {
            case 0x00:
                Feed(value & Mask(bits), bits);
                break;
            case 0x04:
                idr = value;
                break;
            case 0x08:
                cr = value & ~1u;
                if((value & 1) != 0)
                {
                    crc = init;
                }
                break;
            case 0x10:
                init = value;
                crc = value;
                break;
            case 0x14:
                pol = value;
                break;
            }
        }

        private void Feed(uint value, int nbits)
        {
            var revIn = (cr >> 5) & 3;
            if(revIn == 1)
            {
                uint r = 0;
                for(var i = 0; i < nbits / 8; i++)
                {
                    r |= Reflect((value >> (8 * i)) & 0xFF, 8) << (8 * i);
                }
                value = r;
            }
            else if(revIn == 2)
            {
                if(nbits >= 16)
                {
                    uint r = 0;
                    for(var i = 0; i < nbits / 16; i++)
                    {
                        r |= Reflect((value >> (16 * i)) & 0xFFFF, 16) << (16 * i);
                    }
                    value = r;
                }
                else
                {
                    value = Reflect(value, nbits);
                }
            }
            else if(revIn == 3)
            {
                value = Reflect(value, nbits);
            }
            var w = Width;
            var mask = Mask(w);
            var poly = pol & mask;
            var c = crc & mask;
            for(var i = nbits - 1; i >= 0; i--)
            {
                var bit = (value >> i) & 1;
                var top = (c >> (w - 1)) & 1;
                c = (c << 1) & mask;
                if((top ^ bit) != 0)
                {
                    c ^= poly;
                }
            }
            crc = c;
        }

        private static uint Mask(int w) => w >= 32 ? 0xFFFFFFFFu : (1u << w) - 1;

        private static uint Reflect(uint value, int width)
        {
            uint r = 0;
            for(var i = 0; i < width; i++)
            {
                if(((value >> i) & 1) != 0)
                {
                    r |= 1u << (width - 1 - i);
                }
            }
            return r;
        }

        private uint init, pol, cr, idr, crc;
    }
}
