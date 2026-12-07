// STM32U5 SPI（RM0456 第 68 章，與 H7 同代的新版 SPI IP）：Application 端 SPI1（BES COMM）的最低版。
//
// 依據（idb/application.bin.i64，函式已改名）：
//   comm_spi1_init（0x08104628）：handle 0x2000D204、Instance 0x40013000，SLAVE、全雙工、8 bit、NSS hard input、IOSwap；
//   comm_spi1_msp_init（0x0810438C）：GPDMA1 CH0 = SPI1_RX（request 6，周邊→記憶體）、CH1 = SPI1_TX（request 7，記憶體→周邊），
//   都是 DMA_NORMAL（不是 linked-list）、byte 寬。收發一律 HAL_SPI_Transmit_DMA／HAL_SPI_Receive_DMA：
//     CR2.TSIZE = count、CFG1.TXDMAEN/RXDMAEN、IER |= UDRIE|TIFREIE|MODFIE、CR1.SPE；DMA TC callback 再設 IER.EOTIE；
//     HAL_SPI_IRQHandler（0x082A9C40）看到 SR.EOT & IER.EOTIE → SPI_CloseTransfer → TxCplt／RxCplt。
//   HAL 不輪詢任何 SPI 狀態位元（Init、DeInit、Abort 在 slave 模式下都不等旗標）。
//
// 模型：ST 是 slave，時脈由對端（BESComm，扮演 SPI master）決定。對端呼叫 MasterRead()／MasterWrite() 一次換完整個 DMA block，
// 經 STM32U5_GPDMA.Transfer() 以 TXDR／RXDR 位址配對通道；換完立即設 SR.EOT|TXTF|TXC。沒有位元時序、沒有 FIFO 深度、
// 不產生 UDR／OVR／MODF（renode/docs/guess.md §2.13）。CPU 直接讀寫 TXDR／RXDR（輪詢模式）沒有實作，Application 不用。
// SPI2 掛載 GNSS 對端時，ST 發出 CSTART，按 TXDR／RXDR 位址完成主模式的 DMA。
using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class STM32U5_SPI : STM32U5_RegisterFile
    {
        public STM32U5_SPI(IMachine machine, ulong address, STM32U5_GPDMA dma) : base(machine)
        {
            this.address = address & 0xEFFFFFFF;
            this.dma = dma;
            IRQ = new GPIO();
        }

        public GPIO IRQ { get; }

        // 統計（hooks.report_bes_comm 讀取）
        public int MasterReads { get; private set; }     // 對端從 ST 收走的 block 數（ST 傳送）
        public int MasterWrites { get; private set; }    // 對端送進 ST 的 block 數（ST 接收）
        public int NotArmed { get; private set; }        // 對端要換資料時 ST 沒有架好 DMA（SPE 或 DMAEN 沒開、或沒有對應通道）

        public bool Enabled => (Get(CR1) & SPE) != 0;
        public bool TxArmed => Enabled && (Get(CFG1) & TXDMAEN) != 0;
        public bool RxArmed => Enabled && (Get(CFG1) & RXDMAEN) != 0;
        public Func<byte[], int, byte[]> SlaveExchange { private get; set; }

        public override void Reset()
        {
            base.Reset();
            UpdateIrq();
        }

        // 對端（master）時脈 ST 的 TX block：回傳 ST 經 TX DMA 送出的 bytes；ST 沒架好回傳 null。
        public byte[] MasterRead()
        {
            if(!TxArmed)
            {
                NotArmed++;
                return null;
            }
            var got = new List<byte>();
            var beats = dma.Transfer(address + TXDR, false, null, v => got.Add((byte)v));
            if(beats < 0)
            {
                NotArmed++;
                return null;
            }
            MasterReads++;
            EndOfTransfer();
            return got.ToArray();
        }

        // 對端（master）把 data 送進 ST 的 RX block。回傳 ST 的 DMA 實際收下的 byte 數；ST 沒架好回傳 -1。
        // data 比 DMA block 短時其餘補 0；比較長時多出的部分丟掉（實機為 OVR，這裡不產生）。
        public int MasterWrite(byte[] data)
        {
            if(!RxArmed)
            {
                NotArmed++;
                return -1;
            }
            var i = 0;
            var beats = dma.Transfer(address + RXDR, true, () =>
            {
                uint v = i < data.Length ? data[i] : 0u;
                i++;
                return v;
            }, null);
            if(beats < 0)
            {
                NotArmed++;
                return -1;
            }
            MasterWrites++;
            EndOfTransfer();
            return beats;
        }

        protected override uint OnRead(long offset)
        {
            switch(offset)
            {
            case SR:
                return StatusValue();
            case RXDR:
                return 0;
            default:
                return Get(offset);
            }
        }

        protected override void OnWrite(long offset, uint value)
        {
            switch(offset)
            {
            case SR:
                return;   // 唯讀
            case IFCR:
                Set(SR, Get(SR) & ~(value & 0xFF8u));
                break;
            case TXDR:
                return;   // CPU 輪詢傳送未實作（Application 只用 DMA）
            default:
                Set(offset, value);
                break;
            }
            UpdateIrq();
            if(offset == CR1 && (value & (SPE | CSTART)) == (SPE | CSTART) && SlaveExchange != null)
            {
                ClockMasterTransfer();
            }
        }

        private void ClockMasterTransfer()
        {
            if(!TxArmed)
            {
                return;
            }
            var transmit = new List<byte>();
            if(dma.Transfer(address + TXDR, false, null, value => transmit.Add((byte)value)) < 0)
            {
                return;
            }
            var received = SlaveExchange(transmit.ToArray(), RxArmed ? (int)(Get(CR2) & 0xFFFF) : 0);
            if(RxArmed)
            {
                var i = 0;
                dma.Transfer(address + RXDR, true, () => i < received.Length ? received[i++] : 0u, null);
            }
            Set(CR1, Get(CR1) & ~CSTART);
            EndOfTransfer();
        }

        private void EndOfTransfer()
        {
            // EOT（bit 3）、TXTF（bit 4）、TXC（bit 12）；CTSIZE（SR[31:16]）歸零
            Set(SR, (Get(SR) & 0xFFFFu) | EOT | TXTF | TXC);
            UpdateIrq();
        }

        // TXP（bit 1）：SPE 開啟時 TX FIFO 恆有空間
        private uint StatusValue() => Get(SR) | (Enabled ? TXP : 0u);

        private void UpdateIrq()
        {
            IRQ.Set((StatusValue() & Get(IER) & 0x3FFu) != 0);
        }

        private readonly ulong address;
        private readonly STM32U5_GPDMA dma;
        private const long CR1 = 0x00, CR2 = 0x04, CFG1 = 0x08, CFG2 = 0x0C, IER = 0x10, SR = 0x14, IFCR = 0x18, TXDR = 0x20, RXDR = 0x30;
        private const uint SPE = 1, TXP = 1u << 1, EOT = 1u << 3, TXTF = 1u << 4, TXC = 1u << 12;
        private const uint CSTART = 1u << 9;
        private const uint RXDMAEN = 1u << 14, TXDMAEN = 1u << 15;
    }
}
