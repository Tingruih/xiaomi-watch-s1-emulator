using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // The patch file is a transcript of exact host writes and expected device replies.
    // The driver adds the SPI transport header separately (0x081665E0, 0x08166614).
    public class BCM57752_GNSS : STM32U5_RegisterFile
    {
        public BCM57752_GNSS(IMachine machine, STM32U5_SPI spi, STM32U5_GPIO portB, STM32U5_GPIO portG)
            : base(machine)
        {
            this.portB = portB;
            spi.SlaveExchange = Exchange;
            portG.PinChanged += (pin, level) =>
            {
                if(pin == 5 && !level)
                {
                    Reset();
                }
            };
            runtimeTimer = new LimitTimer(machine.ClockSource, 1000, this, "gnss_runtime",
                RuntimeIntervalMs, Direction.Descending, false, WorkMode.Periodic, true);
            runtimeTimer.LimitReached += QueueRuntimeData;
        }

        public void LoadPatch(string path)
        {
            var transcript = new List<PatchBlock>();
            using(var file = File.OpenRead(path))
            using(var source = new BinaryReader(file))
            {
                if(Encoding.ASCII.GetString(source.ReadBytes(12)) != "BREAM PATCH ")
                {
                    throw new InvalidDataException("Invalid GNSS patch signature");
                }
                var version = source.ReadUInt32();
                var count = source.ReadUInt32();
                for(var i = 0; i < count; i++)
                {
                    var record = source.ReadUInt32();
                    var kind = (byte)record;
                    var length = (int)(record >> 8);
                    if(length > 4096 || kind < 1 || kind > 4)
                    {
                        throw new InvalidDataException("Invalid GNSS patch block");
                    }
                    var data = source.ReadBytes(length);
                    if(data.Length != length)
                    {
                        throw new EndOfStreamException("Truncated GNSS patch block");
                    }
                    if(kind <= 2)
                    {
                        transcript.Add(new PatchBlock(kind == 1, data));
                    }
                }
                if(file.Position != file.Length)
                {
                    throw new InvalidDataException("Unexpected bytes after GNSS patch transcript");
                }
                this.Log(LogLevel.Info, "GNSS patch v{0}.{1}: {2} records, {3} SPI blocks",
                    version >> 16, version & 0xFFFF, count, transcript.Count);
            }
            blocks = transcript;
            Reset();
        }

        public bool NmeaEnabled { get; set; }

        public override void Reset()
        {
            base.Reset();
            nextBlock = 0;
            complete = false;
            pending = null;
            txBlocks = rxBlocks = txBytes = rxBytes = 0;
            runtimeReplies.Clear();
            nmeaTicks = 0;
            runtimeTimer.Enabled = false;
            portB.Drive(1, false);
        }

        private byte[] Exchange(byte[] tx, int rxLength)
        {
            if(tx.Length == 0)
            {
                return Array.Empty<byte>();
            }
            if(tx[0] == 0x10 && rxLength == 0)
            {
                AcceptWrite(tx);
                return Array.Empty<byte>();
            }
            if(tx[0] != 0x30 || rxLength < 3)
            {
                this.Log(LogLevel.Warning, "GNSS unexpected SPI transaction opcode={0:X2} rx={1}", tx[0], rxLength);
                return Array.Empty<byte>();
            }
            if(pending == null)
            {
                return new byte[] { 0xFF, 0xFF, 0xFF };
            }
            var reply = new byte[rxLength];
            reply[1] = (byte)pending.Length;
            reply[2] = (byte)(pending.Length >> 8);
            if(rxLength > 3)
            {
                var count = Math.Min(rxLength - 3, pending.Length);
                Array.Copy(pending, 0, reply, 3, count);
                var remainder = count < pending.Length ? pending.Skip(count).ToArray() : null;
                if(nextBlock < blocks.Count && !blocks[nextBlock].HostWrites)
                {
                    rxBytes += count;
                    if(remainder == null)
                    {
                        nextBlock++;
                        rxBlocks++;
                    }
                }
                SetPending(remainder);
                Advance();
            }
            return reply;
        }

        private void AcceptWrite(byte[] tx)
        {
            if(nextBlock == blocks.Count)
            {
                // 0x08101432 waits for ACK of CFG/0x02. Defer the reply until
                // the sender has entered WaitAck and the RX task can take PB1.
                if(complete && tx.Length == 19 && tx[1] == 0xB5 && tx[2] == 0x62
                    && tx[3] == 0x06 && tx[4] == 0x02)
                {
                    runtimeReplies.Enqueue(Ack(tx[3], tx[4]));
                }
                return;
            }
            var block = blocks[nextBlock];
            if(!block.HostWrites || !tx.Skip(1).SequenceEqual(block.Data))
            {
                this.Log(LogLevel.Warning, "GNSS patch mismatch at SPI block {0}: got {1} bytes", nextBlock, tx.Length - 1);
                return;
            }
            nextBlock++;
            txBlocks++;
            txBytes += block.Data.Length;
            Advance();
        }

        private void Advance()
        {
            if(nextBlock < blocks.Count && !blocks[nextBlock].HostWrites && pending == null)
            {
                SetPending(blocks[nextBlock].Data);
            }
            if(blocks.Count != 0 && nextBlock == blocks.Count && !complete)
            {
                complete = true;
                this.Log(LogLevel.Info, "GNSS patch complete: {0} writes/{1} bytes, {2} replies/{3} bytes",
                    txBlocks, txBytes, rxBlocks, rxBytes);
                runtimeTimer.Enabled = true;
            }
        }

        private void QueueRuntimeData()
        {
            nmeaTicks++;
            if(pending != null)
            {
                return;
            }
            if(runtimeReplies.Count != 0)
            {
                SetPending(runtimeReplies.Dequeue());
            }
            else if(NmeaEnabled && nmeaTicks >= 1000 / RuntimeIntervalMs)
            {
                nmeaTicks = 0;
                SetPending(nmea);
            }
        }

        // bream 0x0501 (ACK), two payload bytes, Fletcher-style checksum (0x08100A8C).
        private static byte[] Ack(byte messageClass, byte messageId)
        {
            var message = new byte[] { 0xB5, 0x62, 5, 1, 2, 0, messageClass, messageId, 0, 0 };
            for(var i = 2; i < message.Length - 2; i++)
            {
                message[8] += message[i];
                message[9] += message[8];
            }
            return message;
        }

        private void SetPending(byte[] data)
        {
            pending = data;
            portB.Drive(1, data != null);
        }

        private static string NmeaSentence(string payload)
        {
            byte checksum = 0;
            foreach(var value in Encoding.ASCII.GetBytes(payload))
            {
                checksum ^= value;
            }
            return "$" + payload + "*" + checksum.ToString("X2") + "\r\n";
        }

        private readonly struct PatchBlock
        {
            public PatchBlock(bool hostWrites, byte[] data)
            {
                HostWrites = hostWrites;
                Data = data;
            }

            public readonly bool HostWrites;
            public readonly byte[] Data;
        }

        private static readonly byte[] nmea = Encoding.ASCII.GetBytes(
            // 0x08161090 writes the fix flag only when a GSV satellite list is present.
            NmeaSentence("GPGSV,1,1,04,03,60,120,42,07,42,220,39,11,32,090,38,16,20,310,32") +
            NmeaSentence("GPGGA,100830.00,2500.0000,N,12130.0000,E,1,04,0.9,15.0,M,0.0,M,,") +
            NmeaSentence("GPRMC,100830.00,A,2500.0000,N,12130.0000,E,0.1,0.0,031226,,,A"));
        private readonly STM32U5_GPIO portB;
        private const int RuntimeIntervalMs = 20;
        private readonly LimitTimer runtimeTimer;
        private readonly Queue<byte[]> runtimeReplies = new Queue<byte[]>();
        private List<PatchBlock> blocks = new List<PatchBlock>();
        private byte[] pending;
        private int nextBlock, txBlocks, rxBlocks, txBytes, rxBytes, nmeaTicks;
        private bool complete;
    }
}
