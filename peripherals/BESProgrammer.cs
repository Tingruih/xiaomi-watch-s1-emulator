// BES2500 端的 UART 燒寫對端（ROM 下載模式 + RAM programmer），接 USART3（STM32U5_BESUSART）與 PG0。
//
// 協定依據（idb/bootloader.bin.i64，函式名稱已在 IDB 改好；實機紀錄 reallogs/2026-11-24/ota_log_bk_0.bin 的 REC HEX）：
//   封包 = [0xBE][opcode][seq][len][payload × len][checksum = ~(前面所有 byte 和)]
//   1. bes_reset_into_rom（0x08026610）：PF13 脈衝後 PG0 低→高→低。本模型以 PG0 的下降緣當作 BES 重新進 ROM。
//      ROM 先送 `FF 00`，再送 sync a `BE 50 00 03 [00 00 01]`；STM32 送 `BE 50 seq 01 [01]`；ROM 回 sync b `BE 50 seq 03 [02 00 01]`。
//   2. 0x53 programmer 資訊（addr、len、crc32）→ 回 `[00]`；0x54 header（len 3）＋ programmer 原始資料 → 回 `[20]`；
//      0x55 執行（STM32 不等 ack）→ programmer 送 sync c `BE 60 00 06 [03 01 00 90 00 00]`。
//   3. 0x61 燒寫範圍（addr、len、sector 0x1000）→ 回 `[00]`；每個 sector：0x62 header [len u32][crc32 u32][index u16][0]
//      ＋ 原始資料 → 回 `BE 62 seq 03 [60 idx_lo idx_hi]`；最後 0x65 [22][addr][0xBE57EC1C] 寫開機 magic（STM32 不等 ack、不讀回）。
//   回包的 seq 都是 STM32 該封包的 seq（sync a 與 sync c 是 BES 主動送出，seq 0）。
// STM32 只比對 0xBE 與 opcode，不看 seq、checksum、狀態值（bes_packet_receive 0x08025DF8）；每個等待點 5000 ms。
//
// 未知、由本模型假設的部分（renode/docs/guess.md §2.12）：
//   * programmer 端（OTA id 10）已由 idb/bes_boot.bin.i64 靜態確認：sector 收完且 CRC 正確才交給 flash 任務，
//     依序抹除 → 燒寫 → 驗證，完成後才送 0x62 ack（programmer_ack_done_buffer 0x20014E10）；錯誤也用 opcode 0x62，
//     狀態 0x64 長度錯、0x65 CRC 錯、0x66 sector 編號錯、0x67 抹除失敗、0x68 燒寫失敗、0x69 驗證失敗
//     （programmer_send_sector_ack 0x20014B9C）。opcode 0x68 只在 programmer 不在燒寫模式時出現。
//   * ROM 階段（sync、0x53、0x54）的錯誤值未知：RomErrorStatus = 0x01 為佔位。
//   * sector 以「整段收完才寫入」為斷電邊界；斷電時 NOR 寫到一半的位元狀態未知。
//   * **ROM 在任何 flash 狀態下都會回應握手**（預設）。BES ROM 是否一定啟動沒有證據；RomSilentWithoutMagic=true 改用
//     相反前提：開機 magic 不在（燒到一半）時 ROM 不再回應，用來看 STM32 端在「BES 救不回」時的行為。
//   * STM32 軟體重置只清傳輸狀態；BES flash 跨重置保留，可由 SaveImage／LoadImage 跨情境（斷電續跑）傳遞。
using System;
using System.IO;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Miscellaneous;

namespace Antmicro.Renode.Peripherals.UART
{
    // 掛在保留位址 0x4FFF0000（RM0456 無周邊，韌體不存取）只為了讓 monitor 以名稱存取；
    // 該視窗唯讀：+0 Rounds、+4 Handshakes、+8 SectorsCommitted、+0xC Finalized、+0x10 BootMagicValid。
    public class BESProgrammer : IDoubleWordPeripheral, IKnownSize
    {
        public BESProgrammer(IMachine machine, STM32U5_BESUSART uart, STM32U5_GPIO resetPort, int resetPin = 0)
        {
            this.machine = machine;
            this.uart = uart;
            this.resetPort = resetPort;
            this.resetPin = resetPin;
            Array.Fill(flash, (byte)0xFF);
            uart.ByteTransmitted += ReceiveByte;
            resetPort.PinChanged += OnResetPin;
        }

        // ---- 故障注入（sector 編號從 1 起算；0 表示停用）----
        // ROM 完全不回應（BES 晶片損壞、ROM 不啟動）。
        public bool Silent { get; set; }
        // 悲觀前提：flash 開機 magic 不在時 ROM 不回應（見檔頭）。
        public bool RomSilentWithoutMagic { get; set; }
        // 收完第 N 個 sector 後燒寫失敗（該 sector 已抹除成全 0xFF），回 0x62 狀態 0x68。
        public int ErrorAtSector { get; set; }
        // 收完第 N 個 sector 後不寫入，回 opcode 0x68（programmer 不在燒寫模式時的 ack opcode）。
        public int WrongTypeAtSector { get; set; }
        // 收完第 N 個 sector 後寫入，之後完全不回應，直到下一次 PG0 脈衝（BES 當機）。
        public int StallAtSector { get; set; }
        // 寫完第 N 個 sector 後 BES 自己重置回 ROM：主動送 `FF 00` 與 sync a（BES 單獨掉電或看門狗）。
        public int ResetAtSector { get; set; }
        // 寫完第 N 個 sector 後整機斷電（STM32 與 BES 都停）。
        public int PowerCutAfterSector { get; set; }
        // 收到第 N 個 sector 的一半時整機斷電，該 sector 已抹除（全 0xFF）。
        public int PowerCutDuringSector { get; set; }
        // 上述 sector 故障只在前 N 輪握手生效；0 表示每一輪都生效。
        public int FaultRounds { get; set; }

        // ---- 統計（hooks.report_bes 讀取）----
        public int Rounds { get; private set; }           // 看到的 PG0 脈衝次數
        public int Handshakes { get; private set; }       // 實際送出 sync a 的次數
        public int ProgrammersLoaded { get; private set; }
        public int SectorsCommitted { get; private set; }
        public int LastSector { get; private set; }       // 最後收完的 sector 編號（從 1 起算）
        public int Finalized { get; private set; }        // 收到 0x65 並寫入 magic 的次數
        public string PhaseName => phase.ToString();
        public string RoundPcs { get; private set; } = "";   // 每次 PG0 下降緣時的 CPU PC（追查脈衝來源）
        public long Size => 0x100;

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return (uint)Rounds;
            case 0x04: return (uint)Handshakes;
            case 0x08: return (uint)SectorsCommitted;
            case 0x0C: return (uint)Finalized;
            case 0x10: return BootMagicValid ? 1u : 0u;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
        }
        public bool BootMagicValid => Word(flash, 0) == BootMagic;

        public void SaveImage(string path)
        {
            File.WriteAllBytes(path, flash);
        }

        public void LoadImage(string path)
        {
            var bytes = File.ReadAllBytes(path);
            if(bytes.Length != flash.Length)
                throw new ArgumentException("BES flash image must contain exactly 4 MiB");
            Array.Copy(bytes, flash, bytes.Length);
        }

        // STM32 重置（SYSRESETREQ、OBL_LAUNCH、IWDG）時呼叫：只清傳輸狀態，flash 與統計保留。
        public void Reset()
        {
            phase = Phase.Idle;
            frameUsed = rawUsed = rawLength = 0;
            uart.ClearReceiveFrames();
        }

        private void OnResetPin(int pin, bool level)
        {
            if(pin != resetPin) return;
            bool falling = resetHigh && !level;
            resetHigh = level;
            // 只有 ST 以輸出模式主動拉低才算進 ROM（bes_reset_into_rom 0x08026610：低→高→低皆在輸出模式）；
            // Application 的 bes_reset_pulse_pg0（0x082B743C）高電位後改為 DeInit（analog=3），實機應由上拉維持高電位。
            if(!falling || resetPort.GetMode(resetPin) != 1) return;
            Rounds++;
            foreach(var cpu in machine.SystemBus.GetCPUs()) RoundPcs += $"{cpu.PC.RawValue:X8};";
            Reset();
            nextSector = 0;
            if(Silent || (RomSilentWithoutMagic && !BootMagicValid))
            {
                this.Log(LogLevel.Info, "BES ROM silent (round {0}, magic {1})", Rounds, BootMagicValid);
                return;
            }
            EnterRom();
        }

        private void EnterRom()
        {
            Handshakes++;
            phase = Phase.Sync;
            frameUsed = rawUsed = rawLength = 0;
            uart.EnqueueReceiveFrame(new byte[] { 0xFF, 0x00 });
            Reply(0x50, 0, 0x00, 0x00, 0x01);
        }

        private bool FaultActive => FaultRounds == 0 || Rounds <= FaultRounds;

        private void ReceiveByte(byte value)
        {
            if(phase == Phase.Idle || phase == Phase.Stalled) return;
            if(rawLength != 0)
            {
                crc = CrcTable[(byte)(crc ^ value)] ^ (crc >> 8);
                if(phase == Phase.Sector)
                {
                    sector[rawUsed] = value;
                    if(rawUsed + 1 == rawLength / 2 && FaultActive && nextSector + 1 == PowerCutDuringSector)
                    {
                        Array.Fill(flash, (byte)0xFF, baseOffset + burnOffset, rawLength);
                        PowerCut($"during sector={nextSector + 1}");
                        return;
                    }
                }
                if(++rawUsed == rawLength)
                {
                    rawLength = 0;
                    FinishData();
                }
                return;
            }
            if(frameUsed == 0 && value != 0xBE) return;
            frame[frameUsed++] = value;
            if(frameUsed < 5 || frameUsed != frame[3] + 5) return;
            byte sum = 0;
            for(int i = 0; i < frameUsed - 1; ++i) sum = unchecked((byte)(sum + frame[i]));
            frameUsed = 0;
            if(unchecked((byte)~sum) == frame[frame[3] + 4])
                HandleFrame();
            else
                this.Log(LogLevel.Warning, "BES: checksum mismatch op=0x{0:X2}", frame[1]);
        }

        private void HandleFrame()
        {
            var op = frame[1];
            var seq = frame[2];
            int len = frame[3];
            switch(op)
            {
                case 0x50 when phase == Phase.Sync && len == 1 && frame[4] == 1:
                    Reply(op, seq, 0x02, 0x00, 0x01);
                    phase = Phase.ProgramInfo;
                    return;
                case 0x53 when phase == Phase.ProgramInfo && len == 12:
                    var size = Word(frame, 8);
                    if(size == 0 || size > 0x100000) break;
                    programmerLength = (int)size;
                    expectedCrc = Word(frame, 12);
                    Reply(op, seq, 0x00);
                    phase = Phase.ProgramData;
                    return;
                case 0x54 when phase == Phase.ProgramData && len == 3:
                    BeginData(programmerLength, seq);
                    return;
                case 0x55 when phase == Phase.RunProgram && len == 0:
                    // programmer 開始執行，主動送 sync c（seq 0）
                    Reply(0x60, 0, 0x03, 0x01, 0x00, 0x90, 0x00, 0x00);
                    phase = Phase.BurnInfo;
                    return;
                case 0x61 when phase == Phase.BurnInfo && len == 12:
                    var address = Word(frame, 4);
                    var sizeToBurn = Word(frame, 8);
                    if(address < FlashBase || sizeToBurn == 0 ||
                        (ulong)(address - FlashBase) + sizeToBurn > (ulong)flash.Length ||
                        Word(frame, 12) != SectorSize) break;
                    baseOffset = (int)(address - FlashBase);
                    burnLength = (int)sizeToBurn;
                    burnOffset = 0;
                    nextSector = 0;
                    Reply(op, seq, 0x00);
                    phase = Phase.Sector;
                    return;
                case 0x62 when phase == Phase.Sector && len == 11:
                    int length = Math.Min(SectorSize, burnLength - burnOffset);
                    if(length == 0 || Word(frame, 4) != length ||
                        (frame[12] | (frame[13] << 8)) != nextSector) break;
                    expectedCrc = Word(frame, 8);
                    BeginData(length, seq);
                    return;
                case 0x65 when phase == Phase.Finalize && len == 9 && frame[4] == 0x22:
                    var magicAddress = Word(frame, 5);
                    if(magicAddress >= FlashBase && magicAddress - FlashBase + 4 <= (uint)flash.Length && Word(frame, 9) == BootMagic)
                    {
                        Array.Copy(frame, 9, flash, (int)(magicAddress - FlashBase), 4);
                        Finalized++;
                        this.Log(LogLevel.Info, "BES boot magic written at 0x{0:X8}", magicAddress);
                    }
                    phase = Phase.Idle;
                    return;
            }
            this.Log(LogLevel.Warning, "BES: unexpected op=0x{0:X2} len={1} in {2}", op, len, phase);
        }

        private void BeginData(int length, byte seq)
        {
            rawUsed = 0;
            rawLength = length;
            crc = uint.MaxValue;
            dataSeq = seq;
        }

        private void FinishData()
        {
            bool valid = ~crc == expectedCrc;
            if(phase == Phase.ProgramData)
            {
                // CRC 錯時 ROM 不執行 programmer：回錯誤狀態，之後不送 sync c（STM32 會 Wait for sync C fail）
                Reply(0x54, dataSeq, valid ? (byte)0x20 : RomErrorStatus);
                phase = valid ? Phase.RunProgram : Phase.Idle;
                if(valid) ProgrammersLoaded++;
                return;
            }
            int number = nextSector + 1;
            LastSector = number;
            bool fault = FaultActive;
            if(fault && number == WrongTypeAtSector)
            {
                this.Log(LogLevel.Info, "BES fault: wrong opcode at sector {0}", number);
                Reply(WrongOpcode, dataSeq, StatusBurnFail, (byte)nextSector, (byte)(nextSector >> 8));
                phase = Phase.Stalled;
                return;
            }
            byte status = valid ? StatusOk : StatusBadCrc;   // CRC 錯：不抹除、不寫入
            if(valid && fault && number == ErrorAtSector)
            {
                this.Log(LogLevel.Info, "BES fault: burn failure at sector {0}", number);
                Array.Fill(flash, (byte)0xFF, baseOffset + burnOffset, rawUsed);
                status = StatusBurnFail;
                valid = false;
            }
            if(valid)
            {
                Array.Copy(sector, 0, flash, baseOffset + burnOffset, rawUsed);
                SectorsCommitted++;
                if(fault && number == PowerCutAfterSector)
                {
                    PowerCut($"after sector={number}");
                    return;
                }
                if(fault && number == StallAtSector)
                {
                    this.Log(LogLevel.Info, "BES fault: stall after sector {0}", number);
                    phase = Phase.Stalled;
                    return;
                }
                if(fault && number == ResetAtSector)
                {
                    this.Log(LogLevel.Info, "BES fault: self reset after sector {0}", number);
                    EnterRom();
                    return;
                }
            }
            Reply(0x62, dataSeq, status, (byte)nextSector, (byte)(nextSector >> 8));
            nextSector++;
            burnOffset += rawUsed;
            if(burnOffset == burnLength) phase = Phase.Finalize;
        }

        private void PowerCut(string where)
        {
            phase = Phase.Idle;
            rawLength = 0;
            this.Log(LogLevel.Error, "BES POWER CUT {0}", where);
            foreach(var cpu in machine.SystemBus.GetCPUs()) cpu.IsHalted = true;
        }

        private static uint Word(byte[] data, int index)
        {
            return (uint)(data[index] | (data[index + 1] << 8) | (data[index + 2] << 16) | (data[index + 3] << 24));
        }

        private void Reply(byte op, byte seq, params byte[] payload)
        {
            var response = new byte[5 + payload.Length];
            response[0] = 0xBE;
            response[1] = op;
            response[2] = seq;
            response[3] = (byte)payload.Length;
            Array.Copy(payload, 0, response, 4, payload.Length);
            byte sum = 0;
            for(int i = 0; i < response.Length - 1; i++) sum = unchecked((byte)(sum + response[i]));
            response[response.Length - 1] = unchecked((byte)~sum);
            uart.EnqueueReceiveFrame(response);
        }

        private static uint[] BuildCrcTable()
        {
            var table = new uint[256];
            for(uint i = 0; i < table.Length; i++)
            {
                uint v = i;
                for(int bit = 0; bit < 8; bit++) v = (v >> 1) ^ ((v & 1) == 0 ? 0u : 0xEDB88320u);
                table[i] = v;
            }
            return table;
        }

        private enum Phase { Idle, Sync, ProgramInfo, ProgramData, RunProgram, BurnInfo, Sector, Finalize, Stalled }

        private const uint FlashBase = 0x2C000000;
        private const uint BootMagic = 0xBE57EC1C;
        private const int SectorSize = 4096;
        // sector 狀態（programmer 靜態確認）；ROM 階段錯誤值為佔位（實機只有成功：0x54 回 0x20、其餘回 0x00）。
        private const byte StatusOk = 0x60, StatusBadCrc = 0x65, StatusBurnFail = 0x68;
        private const byte RomErrorStatus = 0x01;
        private const byte WrongOpcode = 0x68;
        private static readonly uint[] CrcTable = BuildCrcTable();
        private readonly IMachine machine;
        private readonly STM32U5_BESUSART uart;
        private readonly STM32U5_GPIO resetPort;
        private readonly int resetPin;
        private readonly byte[] frame = new byte[260];
        private readonly byte[] sector = new byte[SectorSize];
        private readonly byte[] flash = new byte[4 * 1024 * 1024];
        private Phase phase;
        private bool resetHigh;
        private int frameUsed, rawUsed, rawLength, programmerLength;
        private int baseOffset, burnLength, burnOffset, nextSector;
        private byte dataSeq;
        private uint crc, expectedCrc;
    }
}
