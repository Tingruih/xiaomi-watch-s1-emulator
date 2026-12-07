// STM32U5 SDMMC（v2，RM0456 §SDMMC）＋內建 eMMC 卡，磁碟內容來自主機上的映像檔（寫入即時落地）。
// 選配 SDMMC2 改用 BCM43013_SDIO，見 platform/wifi-sdio.repl。
// 涵蓋原廠 bootloader 的 HAL_MMC 會走到的路徑：
//   - 命令：CMD0/1/2/3/6/7/8/9/12/13/16/17/18/23/24/25（其餘回 R1 並記 warning）
//   - 資料：輪詢 FIFO（RXFIFOHF／TXFIFOHE）與 IDMA 單一緩衝區，兩種都在命令送出當下完成
//   - 中斷：IRQ = (STA & MASK) != 0（level），由 HAL_MMC_IRQHandler 清 ICR
// 時序是理想化的：沒有忙碌時間、CRC 錯誤或逾時。需要的話可以在測試裡用 InjectError 製造錯誤。
using System;
using System.Collections.Generic;
using System.IO;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Miscellaneous;

namespace Antmicro.Renode.Peripherals.SD
{
    public class STM32U5_SDMMC : IDoubleWordPeripheral, IKnownSize
    {
        public STM32U5_SDMMC(IMachine machine, bool sdio = false)
        {
            this.machine = machine;
            this.sdio = sdio;
            sdioCard = sdio ? new BCM43013_SDIO() : null;
            IRQ = new GPIO();
            BuildRegisters();
            Reset();
        }

        // 由 resc 呼叫：`sdmmc1 AttachImage $emmc_image`。沒有映像時卡片回報 0 個 sector。
        public void AttachImage(string path)
        {
            disk?.Dispose();
            imagePath = path;
            disk = new FileStream(path, FileMode.Open, FileAccess.ReadWrite, FileShare.Read);
            sectors = (uint)(disk.Length / BlockSize);
            BuildExtCsd();
            this.Log(LogLevel.Info, "eMMC image {0}: {1} sectors", path, sectors);
        }

        public GPIO IRQ { get; }

        public long Size => 0x400;

        public long ReadCount { get; private set; }

        public long WriteCount { get; private set; }

        // 0: no card, 1: card with ALP ready, 2: card whose ALP never becomes ready.
        public int SdioProfile { get; set; }

        public void ConnectSdioHostWake(STM32U5_GPIO port)
        {
            sdioCard.HostWake = level => port.Drive(2, level);
        }

        // 下一個資料傳輸回報錯誤：kind = "dcrc" | "dtimeout"；count 次後恢復
        public void InjectError(string kind, int count = 1)
        {
            injectKind = kind;
            injectCount = count;
        }

        public void Reset()
        {
            regs.Clear();
            sta = 0;
            mask = 0;
            cardState = StateIdle;
            rca = 0;
            fifo.Clear();
            writeBuffer = null;
            dataArmed = false;
            busyPending = false;
            sdioCard?.Reset();
            BuildExtCsd();
            UpdateIrq();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= FifoStart && offset < FifoEnd)
            {
                return PopFifo();
            }
            switch(offset)
            {
            case STAR:
                return Status();
            case MASKR:
                return mask;
            case DCNTR:
                return (uint)(fifo.Count * 4);
            default:
                return regs.TryGetValue(offset, out var v) ? v : 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= FifoStart && offset < FifoEnd)
            {
                PushFifo(value);
                return;
            }
            switch(offset)
            {
            case ICR:
                sta &= ~value;
                // R1b 的忙碌結束（BUSYD0END）在實機上晚於回應。HAL 的 SDMMC_GetCmdResp1 會先以
                // SDMMC_STATIC_CMD_FLAGS 清掉它，之後再輪詢 BUSYD0END 等卡片就緒，所以第一次被清後再立起一次。
                if(busyPending && (value & STA_BUSYD0END) != 0)
                {
                    busyPending = false;
                    sta |= STA_BUSYD0END;
                }
                UpdateIrq();
                return;
            case MASKR:
                mask = value;
                UpdateIrq();
                return;
            case CMDR:
                regs[CMDR] = value & ~CMD_CPSMEN;   // CPSMEN 用完即清，避免之後的 RMW（例如 CMDTRANS_ENABLE）重送命令
                if((value & CMD_CPSMEN) != 0)
                {
                    Command(value);
                }
                return;
            case DCTRL:
                regs[DCTRL] = value & ~1u;
                // DTEN：資料路徑啟動，等卡片在下一個讀寫命令後送出／接收資料（HAL 讀 EXT_CSD 時先設 DTEN 再送 CMD8）
                dataArmed = (value & 1) != 0;
                return;
            default:
                regs[offset] = value;
                return;
            }
        }

        // ---- 命令 ----------------------------------------------------------------------
        private void Command(uint cmdr)
        {
            var index = (int)(cmdr & 0x3F);
            var waitResp = (cmdr >> 8) & 3;
            var arg = Reg(ARGR);
            var dataCommand = (cmdr & CMD_CMDTRANS) != 0;
            sta &= ~(STA_CMDREND | STA_CMDSENT | STA_CTIMEOUT | STA_CCRCFAIL);
            if(sdio)
            {
                SdioCommand(index, arg);
                return;
            }
            this.Log(LogLevel.Debug, "CMD{0} arg=0x{1:X8} resp={2}{3}", index, arg, waitResp, dataCommand ? " +data" : "");

            uint r1 = 0;
            var busy = false;
            switch(index)
            {
            case 0:   // GO_IDLE_STATE
                cardState = StateIdle;
                rca = 0;
                break;
            case 1:   // SEND_OP_COND，R3：已就緒、sector 定址（high capacity）
                cardState = StateReady;
                Respond(0x3F, OcrReady);
                return;
            case 2:   // ALL_SEND_CID，R2
                cardState = StateIdent;
                RespondLong(Cid);
                return;
            case 3:   // SET_RELATIVE_ADDR（eMMC 由 host 指定 RCA）
                rca = arg >> 16;
                r1 = CardStatus();
                cardState = StateStandby;
                break;
            case 5:   // SLEEP_AWAKE，R1b（HAL_MMC_SleepDevice 0x082A1400 / HAL_MMC_AwakeDevice 0x082A16B0）
                r1 = CardStatus();
                cardState = (arg & 0x8000) != 0 ? 10 : StateStandby;
                busy = true;
                break;
            case 6:   // SWITCH，R1b：寫 EXT_CSD 一個 byte
                {
                    var access = (arg >> 24) & 3;
                    var idx = (int)((arg >> 16) & 0xFF);
                    var val = (byte)((arg >> 8) & 0xFF);
                    if(access == 3)
                    {
                        extCsd[idx] = val;
                    }
                    else if(access == 1)
                    {
                        extCsd[idx] |= val;
                    }
                    else if(access == 2)
                    {
                        extCsd[idx] &= (byte)~val;
                    }
                    this.Log(LogLevel.Info, "eMMC SWITCH EXT_CSD[{0}] = 0x{1:X2}", idx, extCsd[idx]);
                    r1 = CardStatus();
                    busy = true;
                }
                break;
            case 7:   // SELECT/DESELECT_CARD，R1b
                r1 = CardStatus();
                cardState = (arg >> 16) == rca && rca != 0 ? StateTransfer : StateStandby;
                busy = true;
                break;
            case 8:   // SEND_EXT_CSD，R1 + 512 bytes
                r1 = CardStatus();
                pendingRead = extCsd;
                pendingWrite = -1;
                break;
            case 56:  // GEN_CMD，R1 + 512 bytes。Application 的 eMMC 驅動（0x08155A88）對 PNM "M65704" 以 arg 141、13
                      // 讀廠商健康資訊（Init Count、寫入量、Power Loss Counter）。內容為佔位（全 0），可由 SetGenCmdData 設定。
                r1 = CardStatus();
                if((arg & 1) != 0)
                {
                    pendingRead = genCmdData.TryGetValue(arg, out var data) ? data : new byte[BlockSize];
                    pendingWrite = -1;
                }
                break;
            case 9:   // SEND_CSD，R2
                RespondLong(Csd());
                return;
            case 12:  // STOP_TRANSMISSION，R1b
                r1 = CardStatus();
                cardState = StateTransfer;
                busy = true;
                break;
            case 13:  // SEND_STATUS
                r1 = CardStatus();
                break;
            case 16:  // SET_BLOCKLEN
            case 23:  // SET_BLOCK_COUNT
                r1 = CardStatus();
                break;
            case 17:  // READ_SINGLE_BLOCK
            case 18:  // READ_MULTIPLE_BLOCK
                r1 = CardStatus();
                pendingRead = null;
                readStartSector = arg;
                pendingWrite = -1;
                break;
            case 24:  // WRITE_BLOCK
            case 25:  // WRITE_MULTIPLE_BLOCK
                r1 = CardStatus();
                pendingRead = null;
                readStartSector = uint.MaxValue;
                pendingWrite = arg;
                break;
            default:
                this.Log(LogLevel.Warning, "eMMC: unhandled CMD{0} arg=0x{1:X8}", index, arg);
                r1 = CardStatus();
                break;
            }

            if(waitResp == 0)
            {
                sta |= STA_CMDSENT;
            }
            else
            {
                Respond((uint)index, r1);
                if(busy)
                {
                    sta |= STA_BUSYD0END;
                    busyPending = true;
                }
            }
            if((dataCommand || dataArmed) && IsDataCommand(index))
            {
                dataArmed = false;
                StartData();
            }
            UpdateIrq();
        }

        private void SdioCommand(int index, uint arg)
        {
            uint response = 0;
            if(index == 0)
            {
                sdioCard.Reset();
                sta |= STA_CMDSENT;
            }
            else if(SdioProfile == 0)
            {
                sta |= STA_CTIMEOUT;
            }
            else
            {
                switch(index)
                {
                case 5:
                    response = 0xA0000000; // Ready and two I/O functions. The driver logs OCR without masking it.
                    break;
                case 3:
                    response = 0x00010000;
                    break;
                case 7:
                    break;
                case 52:
                    response = sdioCard.Direct(arg, SdioProfile != 2);
                    break;
                case 53:
                    var address = (ulong)Reg(IDMABASER);
                    var length = (int)(Reg(DLENR) & 0x1FFFFFF);
                    var bus = machine.GetSystemBus(this);
                    if((Reg(IDMACTRLR) & 1) == 0 || length == 0)
                    {
                        sta |= STA_DTIMEOUT;
                        break;
                    }
                    if((arg & 0x80000000) != 0)
                    {
                        sdioCard.Write(arg, bus.ReadBytes(address, length));
                    }
                    else
                    {
                        bus.WriteBytes(sdioCard.Read(arg, length), address);
                    }
                    sta |= STA_DATAEND | STA_DBCKEND;
                    break;
                default:
                    sta |= STA_CTIMEOUT;
                    break;
                }
                if((sta & STA_CTIMEOUT) == 0)
                {
                    Respond((uint)index, response);
                }
            }
            if(index == 53)
            {
                this.Log(LogLevel.Info, "SDIO CMD53 arg={0:X8} resp={1:X8} sta={2:X8} len={3} window={4:X8}",
                    arg, response, sta, Reg(DLENR), sdioCard.BackplaneWindow);
            }
            else
            {
                this.Log(LogLevel.Info, "SDIO CMD{0} arg={1:X8} resp={2:X8} sta={3:X8}", index, arg, response, sta);
            }
            UpdateIrq();
        }

        private static bool IsDataCommand(int index) => index == 8 || index == 17 || index == 18 || index == 24 || index == 25 || index == 56;

        private void Respond(uint respCmd, uint resp1)
        {
            regs[RESPCMDR] = respCmd;
            regs[RESP1] = resp1;
            regs[RESP2] = 0;
            regs[RESP3] = 0;
            regs[RESP4] = 0;
            sta |= STA_CMDREND;
            UpdateIrq();
        }

        // R2：RESP1 = bits [127:96]，RESP4 = bits [31:0]（最低位元組含 CRC7 與 end bit）
        private void RespondLong(byte[] reg128)
        {
            regs[RESPCMDR] = 0x3F;
            for(var w = 0; w < 4; w++)
            {
                regs[RESP1 + 4 * w] = (uint)(reg128[4 * w] << 24 | reg128[4 * w + 1] << 16 | reg128[4 * w + 2] << 8 | reg128[4 * w + 3]);
            }
            sta |= STA_CMDREND;
            UpdateIrq();
        }

        private uint CardStatus() => ((uint)cardState << 9) | (1u << 8);

        // ---- 資料路徑 ------------------------------------------------------------------
        private void StartData()
        {
            var length = (int)(Reg(DLENR) & 0x1FFFFFF);
            var toHost = (Reg(DCTRL) & DCTRL_DTDIR) != 0;
            var idma = (Reg(IDMACTRLR) & 1) != 0;
            if((Reg(IDMACTRLR) & 2) != 0)
            {
                this.Log(LogLevel.Warning, "SDMMC IDMA linked-list mode not modelled");
            }
            sta &= ~(STA_DATAEND | STA_DBCKEND | STA_DCRCFAIL | STA_DTIMEOUT);
            if(length == 0)
            {
                return;
            }
            if(injectCount > 0)
            {
                injectCount--;
                sta |= injectKind == "dtimeout" ? STA_DTIMEOUT : STA_DCRCFAIL;
                this.Log(LogLevel.Info, "SDMMC injected data error {0}", injectKind);
                UpdateIrq();
                return;
            }
            var bus = machine.GetSystemBus(this);
            if(toHost)
            {
                byte[] data;
                if(pendingRead != null)
                {
                    data = new byte[length];
                    Array.Copy(pendingRead, data, Math.Min(length, pendingRead.Length));
                    pendingRead = null;
                }
                else
                {
                    data = ReadSectors(readStartSector, length);
                }
                if(idma)
                {
                    bus.WriteBytes(data, (ulong)Reg(IDMABASER));
                    sta |= STA_DATAEND | STA_DBCKEND;
                }
                else
                {
                    fifo.Clear();
                    for(var i = 0; i + 3 < data.Length; i += 4)
                    {
                        fifo.Enqueue(BitConverter.ToUInt32(data, i));
                    }
                    readDrainPending = true;
                }
            }
            else
            {
                if(pendingWrite < 0)
                {
                    this.Log(LogLevel.Warning, "SDMMC write data without a write command");
                    return;
                }
                if(idma)
                {
                    var data = bus.ReadBytes((ulong)Reg(IDMABASER), length);
                    WriteSectors((uint)pendingWrite, data);
                    sta |= STA_DATAEND | STA_DBCKEND;
                    pendingWrite = -1;
                }
                else
                {
                    writeBuffer = new List<byte>(length);
                    writeLength = length;
                }
            }
            UpdateIrq();
        }

        private uint PopFifo()
        {
            if(fifo.Count == 0)
            {
                return 0;
            }
            var v = fifo.Dequeue();
            if(fifo.Count == 0 && readDrainPending)
            {
                readDrainPending = false;
                sta |= STA_DATAEND | STA_DBCKEND;
            }
            UpdateIrq();
            return v;
        }

        private void PushFifo(uint value)
        {
            if(writeBuffer == null)
            {
                return;
            }
            writeBuffer.AddRange(BitConverter.GetBytes(value));
            if(writeBuffer.Count >= writeLength)
            {
                WriteSectors((uint)pendingWrite, writeBuffer.ToArray());
                writeBuffer = null;
                pendingWrite = -1;
                sta |= STA_DATAEND | STA_DBCKEND;
            }
            UpdateIrq();
        }

        private byte[] ReadSectors(uint sector, int length)
        {
            var data = new byte[length];
            if(disk == null || sector == uint.MaxValue || (ulong)sector * BlockSize + (ulong)length > (ulong)disk.Length)
            {
                this.Log(LogLevel.Warning, "eMMC read beyond end: sector {0} len {1}", sector, length);
                return data;
            }
            disk.Seek((long)sector * BlockSize, SeekOrigin.Begin);
            var n = 0;
            while(n < length)
            {
                var r = disk.Read(data, n, length - n);
                if(r <= 0)
                {
                    break;
                }
                n += r;
            }
            ReadCount += length / BlockSize;
            this.Log(LogLevel.Noisy, "eMMC read sector {0} x{1}", sector, length / BlockSize);
            return data;
        }

        private void WriteSectors(uint sector, byte[] data)
        {
            if(disk == null || (ulong)sector * BlockSize + (ulong)data.Length > (ulong)disk.Length)
            {
                this.Log(LogLevel.Warning, "eMMC write beyond end: sector {0} len {1}", sector, data.Length);
                return;
            }
            disk.Seek((long)sector * BlockSize, SeekOrigin.Begin);
            disk.Write(data, 0, data.Length);
            disk.Flush();
            WriteCount += data.Length / BlockSize;
            this.Log(LogLevel.Noisy, "eMMC write sector {0} x{1}", sector, data.Length / BlockSize);
        }

        // ---- 狀態與中斷 ----------------------------------------------------------------
        private uint Status()
        {
            var s = sta;
            if(fifo.Count > 0)
            {
                s |= STA_DPSMACT;
                if(fifo.Count >= 8)
                {
                    s |= STA_RXFIFOHF;
                }
                if(fifo.Count >= 16)
                {
                    s |= STA_RXFIFOF;
                }
            }
            else
            {
                s |= STA_RXFIFOE;
            }
            if(writeBuffer != null)
            {
                s |= STA_DPSMACT | STA_TXFIFOHE | STA_TXFIFOE;
            }
            return s;
        }

        private void UpdateIrq()
        {
            IRQ.Set((Status() & mask) != 0);
        }

        private uint Reg(long offset) => regs.TryGetValue(offset, out var v) ? v : 0;

        // ---- 卡片暫存器 ----------------------------------------------------------------
        private void BuildRegisters()
        {
            // CID：PNM "M65704" 為實機值（bootloader 日誌 `name:M65704`）；MID、OID、PRV、PSN、MDT 仍是佔位
            Cid = new byte[] { 0x15, 0x01, 0x00, (byte)'M', (byte)'6', (byte)'5', (byte)'7', (byte)'0', (byte)'4', 0x10, 0x12, 0x34, 0x56, 0x78, 0x3A, 0x01 };
        }

        private byte[] Csd()
        {
            // CSD_STRUCTURE=3、SPEC_VERS=4、TAAC 0x27、NSAC 1、TRAN_SPEED 0x32（26 MHz）、CCC 0x8F5、
            // READ_BL_LEN 9、C_SIZE 0xFFF（> 2 GB，容量以 EXT_CSD SEC_COUNT 為準）、C_SIZE_MULT 7、WRITE_BL_LEN 9
            var bits = new bool[128];
            Action<int, int, ulong> put = (hi, lo, v) =>
            {
                for(var b = lo; b <= hi; b++)
                {
                    bits[b] = ((v >> (b - lo)) & 1) != 0;
                }
            };
            put(127, 126, 3);
            put(125, 122, 4);
            put(119, 112, 0x27);
            put(111, 104, 0x01);
            put(103, 96, 0x32);
            put(95, 84, 0x8F5);
            put(83, 80, 9);
            put(73, 62, 0xFFF);
            put(61, 59, 7);
            put(58, 56, 7);
            put(55, 53, 7);
            put(52, 50, 7);
            put(49, 47, 7);
            put(25, 22, 9);
            put(0, 0, 1);
            var bytes = new byte[16];
            for(var i = 0; i < 128; i++)
            {
                if(bits[i])
                {
                    bytes[15 - i / 8] |= (byte)(1 << (i % 8));
                }
            }
            return bytes;
        }

        private void BuildExtCsd()
        {
            extCsd = new byte[BlockSize];
            extCsd[192] = 8;      // EXT_CSD_REV：eMMC 5.1
            extCsd[194] = 2;      // CSD_STRUCTURE
            extCsd[196] = 0x57;   // DEVICE_TYPE：HS26/HS52/DDR52/HS200
            extCsd[183] = 0;      // BUS_WIDTH：1-bit（reset 值）
            extCsd[185] = 0;      // HS_TIMING
            extCsd[212] = (byte)sectors;
            extCsd[213] = (byte)(sectors >> 8);
            extCsd[214] = (byte)(sectors >> 16);
            extCsd[215] = (byte)(sectors >> 24);
            extCsd[221] = 0x10;   // HC_WP_GRP_SIZE
            extCsd[224] = 0x01;   // HC_ERASE_GRP_SIZE
            extCsd[226] = 0x20;   // BOOT_SIZE_MULT
            extCsd[168] = 0x20;   // RPMB_SIZE_MULT
            extCsd[267] = 0x01;   // PRE_EOL_INFO：正常
            extCsd[268] = 0x01;   // DEVICE_LIFE_TIME_EST_A
            extCsd[269] = 0x03;   // DEVICE_LIFE_TIME_EST_B（實機 lifetime 0x0301：bootloader 以 halfword 讀 [268..269]，推測小端序）
            extCsd[504] = 0x01;   // S_CMD_SET
        }

        private const uint BlockSize = 512;
        private const uint OcrReady = 0xC0FF8080;   // busy=1（就緒）、sector mode、2.7–3.6 V + 1.7–1.95 V

        private const long ARGR = 0x08, CMDR = 0x0C, RESPCMDR = 0x10, RESP1 = 0x14, RESP2 = 0x18, RESP3 = 0x1C, RESP4 = 0x20;
        private const long DLENR = 0x28, DCTRL = 0x2C, DCNTR = 0x30, STAR = 0x34, ICR = 0x38, MASKR = 0x3C;
        private const long IDMACTRLR = 0x50, IDMABASER = 0x58;
        private const long FifoStart = 0x80, FifoEnd = 0xC0;

        private const uint CMD_CMDTRANS = 1u << 6, CMD_CPSMEN = 1u << 12;
        private const uint DCTRL_DTDIR = 1u << 1;
        private const uint STA_CCRCFAIL = 1u << 0, STA_DCRCFAIL = 1u << 1, STA_CTIMEOUT = 1u << 2, STA_DTIMEOUT = 1u << 3;
        private const uint STA_CMDREND = 1u << 6, STA_CMDSENT = 1u << 7, STA_DATAEND = 1u << 8, STA_DBCKEND = 1u << 10;
        private const uint STA_DPSMACT = 1u << 12, STA_TXFIFOHE = 1u << 14, STA_RXFIFOHF = 1u << 15;
        private const uint STA_RXFIFOF = 1u << 17, STA_TXFIFOE = 1u << 18, STA_RXFIFOE = 1u << 19, STA_BUSYD0END = 1u << 21;

        private const int StateIdle = 0, StateReady = 1, StateIdent = 2, StateStandby = 3, StateTransfer = 4;

        private readonly IMachine machine;
        private readonly bool sdio;
        private readonly BCM43013_SDIO sdioCard;
        private string imagePath;
        private FileStream disk;
        private uint sectors;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
        private readonly Queue<uint> fifo = new Queue<uint>();
        private byte[] Cid;

        // monitor：sdmmc1 SetGenCmdData 141 "00 01 ..."（CMD56 讀回的 512 bytes，不足補 0）
        public void SetGenCmdData(uint argument, string hex)
        {
            var data = new byte[BlockSize];
            var i = 0;
            foreach(var tok in hex.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                if(i >= BlockSize) break;
                data[i++] = Convert.ToByte(tok.StartsWith("0x") ? tok.Substring(2) : tok, 16);
            }
            genCmdData[argument] = data;
        }

        private readonly Dictionary<uint, byte[]> genCmdData = new Dictionary<uint, byte[]>();
        private byte[] extCsd;
        private byte[] pendingRead;
        private uint readStartSector = uint.MaxValue;
        private long pendingWrite = -1;
        private List<byte> writeBuffer;
        private int writeLength;
        private bool readDrainPending;
        private bool dataArmed;
        private bool busyPending;
        private uint sta;
        private uint mask;
        private int cardState;
        private uint rca;
        private string injectKind;
        private int injectCount;
    }
}
