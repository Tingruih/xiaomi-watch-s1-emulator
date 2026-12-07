// STM32U5 USART（RM0456 USART v3，FIFO 模式），只做原廠 bootloader 燒寫 BES 用到的輪詢路徑（USART3 0x40004800）。
//
// 依據 idb/bootloader.bin.i64：
//   bes_usart3_init 0x08025A94：921600 8N1、TX|RX、無流量控制、AdvFeature SWAP、啟用 FIFO（0x080160B4 設 CR1.FIFOEN）。
//   HAL_UART_Transmit 0x08015070：每個 byte 等 ISR.TXE/TXFNF（bit 7），最後等 TC（bit 6）。
//   HAL_UARTEx_ReceiveToIdle_polled 0x080164AC：每圈先看 ISR.IDLE（bit 4，寫 ICR.IDLECF 清除，已收 ≥1 byte 才返回），
//     再看 ISR.RXNE/RXFNE（bit 5）讀 RDR。
//
// 模型簡化（renode/docs/guess.md §2.12）：
//   * 傳送立即完成（TXE、TC 恆為 1），不模擬 921600 baud 的位元時間。
//   * 對端以「封包」為單位放進接收佇列；一個封包讀完才設 IDLE，IDLE 清掉前不露出下一個封包。
//     這重現實機「每次 ReceiveToIdle 收到一個完整封包」的分段（ota_log_bk_0.bin 的 709 個 REC HEX 區塊都是完整封包），
//     但不會發生 RX FIFO（8 層）溢位，也不會因封包在 STM32 傳送期間抵達而錯過 IDLE。
//   * UE 或 RE 關閉時抵達的封包直接丟棄（實機接收器關閉時收不到）。
using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.UART
{
    public class STM32U5_BESUSART : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public STM32U5_BESUSART(IMachine machine)
        {
            this.machine = machine;
            IRQ = new GPIO();
        }

        public GPIO IRQ { get; }
        public long Size => 0x400;

        // STM32 寫 TDR 的每個 byte（對端模型訂閱）
        public event Action<byte> ByteTransmitted;

        public int TransmittedBytes { get; private set; }
        public int DroppedFrames { get; private set; }

        public void EnqueueReceiveFrame(byte[] frame)
        {
            if(frame == null || frame.Length == 0) return;
            if(!ReceiverOn)
            {
                DroppedFrames++;
                this.Log(LogLevel.Debug, "receiver off, dropped {0}-byte frame", frame.Length);
                return;
            }
            pending.Enqueue((byte[])frame.Clone());
            UpdateInterrupt();
        }

        public void ClearReceiveFrames()
        {
            pending.Clear();
            current = null;
            position = 0;
            idle = false;
            UpdateInterrupt();
        }

        public void Reset()
        {
            // 收發統計跨 STM32 重置保留（情境結束時才讀）
            cr1 = cr2 = cr3 = brr = gtpr = rtor = presc = 0;
            ClearReceiveFrames();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset & ~3L)
            {
            case CR1: return cr1;
            case CR2: return cr2;
            case CR3: return cr3;
            case BRR: return brr;
            case GTPR: return gtpr;
            case RTOR: return rtor;
            case ISR: return Status();
            case RDR: return ReadData();
            case PRESC: return presc;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset & ~3L)
            {
            case CR1:
                cr1 = value;
                if(!ReceiverOn) ClearReceiveFrames();
                break;
            case CR2: cr2 = value; break;
            case CR3: cr3 = value; break;
            case BRR: brr = value & 0xFFFF; break;
            case GTPR: gtpr = value; break;
            case RTOR: rtor = value; break;
            case RQR:
                if((value & RQR_RXFRQ) != 0) DropCurrent();
                break;
            case ICR:
                if((value & ISR_IDLE) != 0) ClearIdle();
                break;
            case TDR:
                if((cr1 & (CR1_UE | CR1_TE)) == (CR1_UE | CR1_TE))
                {
                    TransmittedBytes++;
                    ByteTransmitted?.Invoke((byte)value);
                }
                break;
            case PRESC: presc = value & 0xF; break;
            }
            UpdateInterrupt();
        }

        public ushort ReadWord(long offset) => (ushort)(ReadDoubleWord(offset) >> (int)(8 * (offset & 3)));
        public void WriteWord(long offset, ushort value) => WriteDoubleWord(offset & ~3L, value);
        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset) >> (int)(8 * (offset & 3)));
        public void WriteByte(long offset, byte value) => WriteDoubleWord(offset & ~3L, value);

        private bool ReceiverOn => (cr1 & (CR1_UE | CR1_RE)) == (CR1_UE | CR1_RE);

        private bool HasData()
        {
            if(current == null && !idle && pending.Count > 0)
            {
                current = pending.Dequeue();
                position = 0;
            }
            return current != null && position < current.Length;
        }

        private uint ReadData()
        {
            if(!HasData()) return 0;
            var b = current[position++];
            if(position == current.Length)
            {
                // 封包最後一個 byte 讀走後線路閒置
                idle = true;
            }
            UpdateInterrupt();
            return b;
        }

        private void ClearIdle()
        {
            idle = false;
            if(current != null && position >= current.Length)
            {
                current = null;
                position = 0;
            }
        }

        private void DropCurrent()
        {
            current = null;
            position = 0;
        }

        private uint Status()
        {
            uint s = ISR_TXE | ISR_TC | ISR_TXFE;
            if((cr1 & CR1_UE) != 0)
            {
                if((cr1 & CR1_TE) != 0) s |= ISR_TEACK;
                if((cr1 & CR1_RE) != 0) s |= ISR_REACK;
            }
            if(ReceiverOn && HasData()) s |= ISR_RXNE;
            if(idle) s |= ISR_IDLE;
            return s;
        }

        private void UpdateInterrupt()
        {
            var s = Status();
            bool irq = ((cr1 & CR1_RXNEIE) != 0 && (s & ISR_RXNE) != 0)
                || ((cr1 & CR1_IDLEIE) != 0 && (s & ISR_IDLE) != 0)
                || ((cr1 & CR1_TCIE) != 0 && (s & ISR_TC) != 0)
                || ((cr1 & CR1_TXEIE) != 0 && (s & ISR_TXE) != 0);
            IRQ.Set(irq);
        }

        private const long CR1 = 0x00, CR2 = 0x04, CR3 = 0x08, BRR = 0x0C, GTPR = 0x10, RTOR = 0x14, RQR = 0x18,
            ISR = 0x1C, ICR = 0x20, RDR = 0x24, TDR = 0x28, PRESC = 0x2C;
        private const uint CR1_UE = 1u << 0, CR1_RE = 1u << 2, CR1_TE = 1u << 3, CR1_IDLEIE = 1u << 4,
            CR1_RXNEIE = 1u << 5, CR1_TCIE = 1u << 6, CR1_TXEIE = 1u << 7;
        private const uint RQR_RXFRQ = 1u << 3;
        private const uint ISR_IDLE = 1u << 4, ISR_RXNE = 1u << 5, ISR_TC = 1u << 6, ISR_TXE = 1u << 7,
            ISR_TEACK = 1u << 21, ISR_REACK = 1u << 22, ISR_TXFE = 1u << 23;

        private readonly IMachine machine;
        private readonly Queue<byte[]> pending = new Queue<byte[]>();
        private byte[] current;
        private int position;
        private bool idle;
        private uint cr1, cr2, cr3, brr, gtpr, rtor, presc;
    }
}
