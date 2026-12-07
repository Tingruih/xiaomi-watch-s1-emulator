// FLASH array and non-secure interface used by Watch S1 1.4.174.
// Evidence, failure assumptions and time parameters: docs/guess.md §2.1.
using System;
using System.IO;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.IRQControllers;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // Executable IO keeps CPU and bus-master stores on the same checked path.
    public class STM32U5_FlashArray : IExecutableIO, IKnownSize, IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IQuadWordPeripheral
    {
        public STM32U5_FlashArray(STM32U5_FLASH controller, bool otp = false)
        {
            this.controller = controller;
            origin = otp ? STM32U5_FLASH.Capacity : 0;
            Size = otp ? STM32U5_FLASH.OtpSize : STM32U5_FLASH.Capacity;
        }
        public long Size { get; }
        private readonly int origin;
        public void Reset() { }
        public byte ReadByte(long offset) => (byte)controller.Read(origin + (int)offset, 1);
        public ushort ReadWord(long offset) => (ushort)controller.Read(origin + (int)offset, 2);
        public uint ReadDoubleWord(long offset) => (uint)controller.Read(origin + (int)offset, 4);
        public ulong ReadQuadWord(long offset) => controller.Read(origin + (int)offset, 8);
        public void WriteByte(long offset, byte value) => controller.RejectSize();
        public void WriteWord(long offset, ushort value) => controller.RejectSize();
        public void WriteQuadWord(long offset, ulong value) => controller.RejectSize();
        public void WriteDoubleWord(long offset, uint value) => controller.Feed(origin + (int)offset, value);
        public byte[] ReadBytes(long offset, int count, IPeripheral context) => controller.ReadBlock(origin + (int)offset, count);
        public void WriteBytes(long offset, byte[] data, int index, int count, IPeripheral context)
        {
            if((count & 3) != 0 || offset < 0 || offset > Size - count)
            {
                controller.RejectSize();
                return;
            }
            for(var i = 0; i < count; i += 4) controller.Feed(origin + (int)offset + i, BitConverter.ToUInt32(data, index + i));
        }
        private readonly STM32U5_FLASH controller;
    }

    public class STM32U5_FLASH : STM32U5_RegisterFile
    {
        public STM32U5_FLASH(IMachine machine, NVIC nvic, uint optr = OptrWatch) : base(machine)
        {
            this.nvic = nvic;
            options[0] = optr;
            Array.Fill(bytes, (byte)0xFF);
            for(var i = 1; i <= 4; i++) options[i] = 0xFFu;
            timer = new LimitTimer(machine.ClockSource, 1000000, this, "flash_pulse", 1,
                Direction.Descending, false, WorkMode.OneShot, true);
            timer.LimitReached += Finish;
            Reset();
        }

        public override void Reset()
        {
            EndPowerSession();
            PowerCut = false;
            base.Reset();
            Set(NSCR, Lock | OptLock);
            for(var i = 0; i < options.Length; i++) Set(OptionOffsets[i], options[i]);
            firstKey = firstOptKey = false;
        }

        public void LoadImage(string path)
        {
            var image = File.ReadAllBytes(path);
            if(image.Length != Capacity) throw new ArgumentException("Expected a 4 MiB flash image");
            EndPowerSession();
            Array.Copy(image, bytes, Capacity);
            Array.Fill(bytes, (byte)0xFF, Capacity, OtpSize);
            Array.Clear(states, 0, states.Length);
            tornCount = 0;
            Reset();
            Invalidate(0, Capacity);
            Invalidate(Capacity, OtpSize);
        }

        // Debugger snapshots bypass ECC. Guest/DMA reads always go through Read().
        public void SaveImage(string path, int offset = 0, int length = Capacity)
        {
            if(offset < 0 || length < 0 || offset > Capacity - length) throw new ArgumentOutOfRangeException();
            using(var output = File.Create(path)) output.Write(bytes, offset, length);
        }

        // A run ending inside a pulse exports the same persistent state as a reset there.
        public void EndPowerSession()
        {
            timer.Enabled = false;
            if(operation != Operation.Idle) InterruptPulse();
            received = 0;
        }

        public void SaveState(string path)
        {
            using(var w = new BinaryWriter(File.Create(path)))
            {
                w.Write(StateMagic);
                foreach(var value in options) w.Write(value);
                w.Write(bytes, Capacity, OtpSize);
                w.Write(states);
            }
        }

        public void LoadState(string path)
        {
            var data = File.ReadAllBytes(path);
            var headerSize = 4 + options.Length * 4 + OtpSize;
            if(data.Length != headerSize + states.Length || BitConverter.ToUInt32(data, 0) != StateMagic)
                throw new InvalidDataException("Invalid Watch S1 flash metadata");
            for(var i = headerSize; i < data.Length; i++)
                if(data[i] > Torn) throw new InvalidDataException("Invalid flash cell state");
            EndPowerSession();
            Buffer.BlockCopy(data, 4, options, 0, options.Length * 4);
            Buffer.BlockCopy(data, headerSize - OtpSize, bytes, Capacity, OtpSize);
            Buffer.BlockCopy(data, headerSize, states, 0, states.Length);
            tornCount = Array.FindAll(states, v => v == Torn).Length;
            Reset();
            Invalidate(0, Capacity);
            Invalidate(Capacity, OtpSize);
        }

        public uint OptionOPTR => options[0];
        public int OptionProgramCount { get; private set; }
        public int EraseCount { get; private set; }
        public int ProgramCount { get; private set; }
        public int DestructiveCount { get; private set; }
        public bool PowerCut { get; private set; }
        public int PowerCutAfter { get; set; } // existing interface: completed erase/option pulses
        public int PowerCutDuringProgram { get; set; } // 1-based pulse numbers, including burst pulses
        public int PowerCutDuringErase { get; set; }
        public int PowerCutDuringOption { get; set; }
        public uint ProgramTimeUs { get; set; } = 16;
        public uint PageEraseTimeUs { get; set; } = 2000;
        public uint OptionTimeUs { get; set; } = 1000;

        public void SetWriteProtection(int area, uint value)
        {
            if(area < 0 || area >= 4) throw new ArgumentOutOfRangeException(nameof(area));
            options[1 + area] = value;
            Set(OptionOffsets[1 + area], value);
        }

        private void CheckEcc(int offset, int size)
        {
            if(tornCount != 0)
            {
                for(var q = offset / 16; q <= (offset + size - 1) / 16; q++)
                {
                    if(states[q] == Torn && (Get(ECCR) & Eccd) == 0)
                    {
                        Set(ECCR, Eccd | (uint)((q * 16) % Capacity));
                        nvic.SetPendingIRQ(2);
                        break;
                    }
                }
            }
        }

        internal byte[] ReadBlock(int offset, int size)
        {
            var result = new byte[size];
            var available = Math.Min(size, WindowEnd(offset) - offset);
            if(available > 0)
            {
                CheckEcc(offset, available);
                Buffer.BlockCopy(bytes, offset, result, 0, available);
            }
            return result;
        }

        internal ulong Read(int offset, int size)
        {
            if(offset > WindowEnd(offset) - size)
            {
                ulong tail = 0;
                for(var i = 0; offset + i < WindowEnd(offset); i++)
                    tail |= Read(offset + i, 1) << (8 * i);
                return tail;
            }
            CheckEcc(offset, size);
            switch(size)
            {
            case 1: return bytes[offset];
            case 2: return BitConverter.ToUInt16(bytes, offset);
            case 4: return BitConverter.ToUInt32(bytes, offset);
            default: return BitConverter.ToUInt64(bytes, offset);
            }
        }

        internal void RejectSize()
        {
            if(!PowerCut) Fail(SizeError);
        }

        private void Fail(uint flag)
        {
            received = 0;
            Set(NSSR, Get(NSSR) | flag);
        }

        internal void Feed(int offset, uint value)
        {
            if(PowerCut) return;
            var cr = Get(NSCR);
            if(operation != Operation.Idle || (cr & (Lock | Pg | EraseModes)) != Pg || (Get(NSSR) & Errors) != 0)
            {
                Fail(SequenceError);
                return;
            }
            var length = (cr & Burst) == 0 ? 16 : 128;
            if(received == 0)
            {
                if((offset & (length - 1)) != 0) { Fail(AlignError); return; }
                if(offset >= Capacity && length != 16) { Fail(SequenceError); return; }
                if(offset < Capacity && Protected(offset)) { Fail(WrpError); return; }
                for(var i = offset; i < offset + length; i += 4)
                {
                    if(states[i / 16] != 0 || BitConverter.ToUInt32(bytes, i) != uint.MaxValue)
                    {
                        Fail(ProgError);
                        return;
                    }
                }
                start = offset;
            }
            if(offset != start + received) { Fail(SequenceError); return; }
            buffer[received / 4] = value;
            received += 4;
            if(received == length)
            {
                received = 0;
                Begin(Operation.Program, start, length, ProgramTimeUs * (ulong)(length / 16), ++programPulses == PowerCutDuringProgram);
            }
        }

        protected override uint OnRead(long offset)
        {
            if(offset == NSSR && operation != Operation.Idle)
            {
                // Flush translated instructions into virtual time while the HAL polls BSY.
                if(machine.SystemBus.TryGetCurrentCPU(out var cpu) && cpu is TranslationCPU translation) translation.SyncTime();
            }
            if(offset == NSSR && received != 0) return Get(NSSR) | (1u << 17);
            return Get(offset);
        }

        // W1C registers consume only the bytes actually written; a read-modify-write
        // would acknowledge an error in an adjacent byte lane.
        public override void WriteByte(long offset, byte value)
        {
            if(!WriteStatusLane(offset, value)) base.WriteByte(offset, value);
        }

        public override void WriteWord(long offset, ushort value)
        {
            if(!WriteStatusLane(offset, value)) base.WriteWord(offset, value);
        }

        private bool WriteStatusLane(long offset, uint value)
        {
            var aligned = offset & ~3L;
            if(aligned != NSSR && aligned != ECCR) return false;
            OnWrite(aligned, value << (8 * (int)(offset & 3)));
            return true;
        }

        protected override void OnWrite(long offset, uint value)
        {
            if(PowerCut) return;
            var cr = Get(NSCR);
            if(offset != NSKEYR) firstKey = false;
            if(offset != OPTKEYR) firstOptKey = false;
            switch(offset)
            {
            case NSKEYR:
                if(firstKey && value == 0xCDEF89AB) Set(NSCR, cr & ~Lock);
                firstKey = value == 0x45670123;
                return;
            case OPTKEYR:
                if(firstOptKey && value == 0x4C5D6E7F && (cr & Lock) == 0) Set(NSCR, cr & ~OptLock);
                firstOptKey = value == 0x08192A3B;
                return;
            case NSSR:
                Set(NSSR, Get(NSSR) & ~(value & (Errors | Eop)));
                return;
            case ECCR:
                if((value & Eccd) != 0) Set(ECCR, Get(ECCR) & ~Eccd);
                return;
            case NSCR:
                Control(cr, value);
                return;
            }
            if(Array.IndexOf(OptionOffsets, offset) >= 0 && ((cr & OptLock) != 0 || operation != Operation.Idle)) return;
            Set(offset, value);
        }

        private void Control(uint cr, uint value)
        {
            if((cr & Lock) != 0) return;
            if(operation != Operation.Idle) { Fail(SequenceError); return; }
            var commands = value & (Start | OptStart | Launch);
            if(received != 0 && (commands != 0 || ((value ^ cr) & (Pg | Burst | Lock | EraseModes)) != 0))
                Fail(SequenceError);
            var stored = (value | (cr & OptLock)) & ~(Start | OptStart | Launch);
            if((value & Lock) != 0) stored |= OptLock;
            Set(NSCR, stored);
            if((commands & (commands - 1)) != 0 || (commands != 0 && ((Get(NSSR) & Errors) != 0 || (value & Pg) != 0)))
            {
                Fail(SequenceError);
                return;
            }
            if((value & Start) != 0)
            {
                var mode = value & EraseModes;
                if(mode == 0 || ((mode & Per) != 0 && mode != Per))
                {
                    Fail(SequenceError);
                    return;
                }
                int offset, length;
                if(mode == Per)
                {
                    var bank = (value & BankSelect) != 0 ? Bank : 0;
                    offset = bank + (int)((value >> 3) & 255) * Page;
                    length = Page;
                }
                else
                {
                    offset = (mode & Mer1) != 0 ? 0 : Bank;
                    length = mode == (Mer1 | Mer2) ? Capacity : Bank;
                }
                for(var i = offset; i < offset + length; i += Page)
                    if(Protected(i)) { Fail(WrpError); return; }
                Begin(Operation.Erase, offset, length, (ulong)PageEraseTimeUs * (ulong)(length / Page), ++erasePulses == PowerCutDuringErase);
            }
            else if((value & OptStart) != 0 && (cr & OptLock) == 0)
                Begin(Operation.Options, 0, 0, OptionTimeUs, ++optionPulses == PowerCutDuringOption);
            else if((value & Launch) != 0 && (cr & OptLock) == 0)
            {
                if(machine.TryGetByName("sysbus.rcc", out STM32U5_RCC rcc)) rcc.RecordOptionReload();
                machine.RequestReset();
            }
        }

        private bool Protected(int offset)
        {
            var page = (uint)((offset % Bank) / Page);
            var first = 1 + 2 * (offset / Bank);
            for(var i = first; i < first + 2; i++)
                if((options[i] & 255) <= page && page <= ((options[i] >> 16) & 255)) return true;
            return false;
        }

        private void Begin(Operation kind, int offset, int length, ulong delay, bool cut)
        {
            operation = kind;
            start = offset;
            count = length;
            interrupt = cut;
            Set(NSSR, (Get(NSSR) & ~Eop) | Busy);
            timer.Limit = Math.Max(1UL, cut ? delay / 2 : delay);
            timer.ResetValue();
            timer.Enabled = true;
        }

        private void Finish()
        {
            var kind = operation;
            if(kind == Operation.Idle) return;
            if(interrupt)
            {
                InterruptPulse();
                Halt("during " + kind);
                return;
            }
            switch(kind)
            {
            case Operation.Program:
                Buffer.BlockCopy(buffer, 0, bytes, start, count);
                for(var i = start; i < start + count; i += 16) states[i / 16] = Programmed;
                ProgramCount++;
                Invalidate(start, count);
                break;
            case Operation.Erase:
                EraseBytes(count);
                EraseCount++;
                break;
            case Operation.Options:
                for(var i = 0; i < options.Length; i++) options[i] = Get(OptionOffsets[i]);
                OptionProgramCount++;
                break;
            }
            operation = Operation.Idle;
            Set(NSSR, (Get(NSSR) & ~Busy) | Eop);
            if(kind != Operation.Program && ++DestructiveCount == PowerCutAfter) Halt("after " + kind);
        }

        private void EraseBytes(int length)
        {
            Array.Fill(bytes, (byte)0xFF, start, length);
            for(var i = start / 16; i < (start + length) / 16; i++)
            {
                if(states[i] == Torn) tornCount--;
                states[i] = 0;
            }
            Invalidate(start, length);
        }

        private void InterruptPulse()
        {
            if(operation == Operation.Program)
            {
                // One reproducible failure pattern: complete preceding QWs and tear the last.
                Buffer.BlockCopy(buffer, 0, bytes, start, count - 8);
                for(var i = start; i < start + count - 16; i += 16) states[i / 16] = Programmed;
                states[(start + count - 16) / 16] = Torn;
                tornCount++;
                Invalidate(start, count);
            }
            else if(operation == Operation.Erase) EraseBytes(count / 2);
            operation = Operation.Idle;
            Set(NSSR, Get(NSSR) & ~Busy);
        }

        private void Invalidate(int offset, int length)
        {
            var address = Address(offset);
            var begin = new IntPtr(address);
            var end = new IntPtr(address + length);
            foreach(var cpu in machine.SystemBus.GetCPUs())
                if(cpu is TranslationCPU translation) translation.OrderTranslationBlocksInvalidation(begin, end, true);
        }

        // 在任意時間點整機斷電（沒有進行中的脈衝時不毀損任何 byte；有的話與脈衝中途斷電相同處理）。
        // 情境在 Application 的 ota_bootloader_main（0x08279E60）入口呼叫，模擬「參數已寫、bootloader 尚未開始抹寫」時掉電。
        public void CutPowerNow()
        {
            if(PowerCut) return;
            if(operation != Operation.Idle) InterruptPulse();
            Halt("now");
        }

        private void Halt(string point)
        {
            PowerCut = true;
            this.Log(LogLevel.Error, "FLASH POWER CUT {0} at 0x{1:X8}", point, Address(start));
            foreach(var cpu in machine.SystemBus.GetCPUs()) cpu.IsHalted = true;
        }

        public const uint OptrFactory = 0x1FEFF8AA;
        public const uint OptrWatch = (OptrFactory | (1u << 29)) & ~((1u << 17) | (1u << 18));
        private static int WindowEnd(int offset) => offset < Capacity ? Capacity : Capacity + OtpSize;
        private static int Address(int offset) => offset < Capacity ? FlashBase + offset : 0x0BFA0000 + offset - Capacity;
        public const int Capacity = 0x400000, OtpSize = 512;
        private const int Bank = Capacity / 2, Page = 0x2000, FlashBase = 0x08000000;
        private const uint StateMagic = 0x31534657; // WFS1 metadata, little endian
        private const byte Programmed = 1, Torn = 2;
        private const long NSKEYR = 8, OPTKEYR = 0x10, NSSR = 0x20, NSCR = 0x28, ECCR = 0x30, OPTR = 0x40;
        private static readonly long[] OptionOffsets = { OPTR, 0x58, 0x5C, 0x68, 0x6C, 0x44, 0x48, 0x70, 0x74, 0x78, 0x7C };
        private const uint Eop = 1, ProgError = 8, WrpError = 16, AlignError = 32, SizeError = 64, SequenceError = 128,
            Errors = 0x20FA, Busy = 1u << 16, Eccd = 1u << 31;
        private const uint Pg = 1, Per = 2, Mer1 = 4, Mer2 = 1u << 15, EraseModes = Per | Mer1 | Mer2,
            Burst = 1u << 14, BankSelect = 1u << 11, Start = 1u << 16, OptStart = 1u << 17, Launch = 1u << 27,
            OptLock = 1u << 30, Lock = 1u << 31;
        private enum Operation { Idle, Program, Erase, Options }
        private readonly byte[] bytes = new byte[Capacity + OtpSize], states = new byte[(Capacity + OtpSize) / 16];
        private readonly uint[] buffer = new uint[32], options = new uint[OptionOffsets.Length];
        private readonly NVIC nvic;
        private readonly LimitTimer timer;
        private Operation operation;
        private int start, count, received, tornCount;
        private int programPulses, erasePulses, optionPulses;
        private bool interrupt, firstKey, firstOptKey;
    }
}
