using System;
using System.Collections.Generic;
using System.Text;

namespace Antmicro.Renode.Peripherals.SD
{
    // Register accesses observed in 0x080F5438, 0x0806489C and 0x08063C28.
    public sealed class BCM43013_SDIO
    {
        public void Reset()
        {
            registers.Clear();
            backplane.Clear();
            transmit.Clear();
            replies.Clear();
            receiveOffset = 0;
            receiveSequence = 0;
            window = 0;
            UpdateHostWake();
        }

        public Action<bool> HostWake { get; set; }
        public uint BackplaneWindow => window & 0xFFFF8000;

        public uint Direct(uint arg, bool alpReady)
        {
            var function = (arg >> 28) & 7;
            var address = (arg >> 9) & 0x1FFFF;
            if(function > 2)
            {
                return 0x200; // R5 function error (0x080F4F3C)
            }
            if((arg & 0x80000000) != 0)
            {
                var value = (byte)arg;
                if(function == 1 && address >= 0x1000A && address <= 0x1000C)
                {
                    var shift = (int)(address - 0x10009) * 8;
                    window = (window & ~(0xFFu << shift)) | ((uint)value << shift);
                }
                WriteByte(function, address, value);
                if(function == 0 && address == 2)
                {
                    WriteByte(0, 3, value); // Enabled functions become ready.
                }
                return value;
            }
            if(function == 1 && address == 0x1000E)
            {
                var request = ReadByte(function, address);
                if(request == 0x29)
                {
                    return (uint)(request | (alpReady ? 0x40 : 0));
                }
                return alpReady ? 0x80u : 0u;
            }
            if(function == 1 && address == 0x1001F)
            {
                var request = ReadByte(function, address);
                return (uint)(request | ((request & 1) << 1));
            }
            if(function == 0 && address == 5)
            {
                return replies.Count != 0 ? 4u : 0u;
            }
            return ReadByte(function, address);
        }

        public byte[] Read(uint arg, int length)
        {
            var function = (arg >> 28) & 7;
            var address = (arg >> 9) & 0x1FFFF;
            var data = new byte[length];
            if(function == 2)
            {
                if(replies.Count != 0)
                {
                    var frame = replies.Peek();
                    var count = Math.Min(length, frame.Length - receiveOffset);
                    Array.Copy(frame, receiveOffset, data, 0, count);
                    receiveOffset += count;
                    if(receiveOffset == frame.Length)
                    {
                        receiveOffset = 0;
                        replies.Dequeue();
                        UpdateHostWake();
                    }
                }
                return data;
            }
            for(var i = 0; i < length; i++)
            {
                data[i] = ReadByte(function, address + (uint)i);
            }
            return data;
        }

        public void Write(uint arg, byte[] data)
        {
            var function = (arg >> 28) & 7;
            var address = (arg >> 9) & 0x1FFFF;
            if(function == 2)
            {
                WriteFrame(data);
                return;
            }
            for(var i = 0; i < data.Length; i++)
            {
                WriteByte(function, address + (uint)i, data[i]);
            }
        }

        private byte ReadByte(uint function, uint address)
        {
            if(function == 1 && address < 0x10000)
            {
                var absolute = (window & 0xFFFF8000) | (address & 0x7FFF);
                if(absolute == 0x18002020)
                {
                    return replies.Count != 0 ? (byte)0x40 : (byte)0;
                }
                if(backplane.TryGetValue(absolute, out var value))
                {
                    return value;
                }
                // 0x0806C710 splits ID, revision, package and type. The driver accepts the chip ID
                // without comparison; only the packaged model number is supplied here.
                if(absolute == 0x18000000) return 0x05;
                if(absolute == 0x18000001) return 0xA8;
                return 0;
            }
            return registers.TryGetValue((function << 17) | address, out var reg) ? reg : (byte)0;
        }

        private void WriteByte(uint function, uint address, byte value)
        {
            if(function == 1 && address < 0x10000)
            {
                backplane[(window & 0xFFFF8000) | (address & 0x7FFF)] = value;
            }
            else
            {
                registers[(function << 17) | address] = value;
            }
        }

        private void WriteFrame(byte[] data)
        {
            transmit.AddRange(data);
            if(transmit.Count < 12)
            {
                return;
            }
            var length = transmit[0] | (transmit[1] << 8);
            var inverse = transmit[2] | (transmit[3] << 8);
            if(length < 12 || (length ^ inverse) != 0xFFFF)
            {
                transmit.Clear();
                return;
            }
            if(transmit.Count < length)
            {
                return;
            }
            var frame = transmit.GetRange(0, length).ToArray();
            transmit.Clear();
            var offset = frame[7];
            if((frame[5] & 0xF) != 0 || offset < 12 || offset + 16 > length)
            {
                return;
            }

            // The driver matches the request ID in the BCDC flags and consumes the body on GET.
            var command = BitConverter.ToUInt32(frame, offset);
            var body = offset + 16;
            var name = command == 262 || command == 263 ? ReadName(frame, body) : "";
            var payload = ControlRead(command, name);
            var reply = NewFrame(12 + 16 + payload.Length, 0, frame[4]);
            Array.Copy(frame, offset, reply, 12, 12);
            Put16(reply, 16, payload.Length);
            reply[18] = reply[19] = 0;
            reply[20] &= 0xFE;
            Array.Copy(payload, 0, reply, 28, payload.Length);
            replies.Enqueue(reply);
            if(command == 263 && name == "escan")
            {
                replies.Enqueue(ScanEvent(frame[4], true));
                replies.Enqueue(ScanEvent(frame[4], false));
            }
            UpdateHostWake();
        }

        private static byte[] ControlRead(uint command, string name)
        {
            if(command == 262 && name == "cur_etheraddr")
            {
                return new byte[] { 0x02, 0, 0, 0, 0, 1 };
            }
            if(command == 262 && name == "ver")
            {
                return Encoding.ASCII.GetBytes("Renode BCM43013\0");
            }
            if(command == 51) // WLC_SCAN_RESULTS, 0x080FA80C
            {
                const int bss = 12;
                var result = new byte[bss + BssLength];
                Put16(result, 0, result.Length);
                result[4] = 109;
                result[8] = 1;
                WriteBss(result, bss);
                return result;
            }
            // Status and numeric reads in this fixture return zero.
            return new byte[4];
        }

        private byte[] ScanEvent(byte sequence, bool partial)
        {
            const int ethernet = 16;
            const int result = ethernet + 72;
            const int bss = result + 12;
            var data = NewFrame(partial ? bss + BssLength : result, 1, sequence);
            data[ethernet + 12] = 0x88;
            data[ethernet + 13] = 0x6C;
            data[ethernet + 20] = 0x10;
            data[ethernet + 21] = 0x18;
            data[ethernet + 27] = 2;
            data[ethernet + 31] = 69; // Event list passed at 0x080662AA, handler 0x080659A0.
            if(partial)
            {
                data[ethernet + 35] = 8;
                data[ethernet + 47] = 12 + BssLength;
                Put16(data, result, 12 + BssLength);
                data[result + 4] = 1;
                data[result + 10] = 1;
                WriteBss(data, bss);
            }
            return data;
        }

        private static void WriteBss(byte[] data, int bss)
        {
            data[bss] = 109;
            data[bss + 4] = BssLength;
            data[bss + 8] = 0x02;
            data[bss + 13] = 0x02;
            data[bss + 16] = 1; // ESS capability
            data[bss + 18] = (byte)ssid.Length;
            Array.Copy(ssid, 0, data, bss + 19, ssid.Length);
            data[bss + 52] = 1; // one rate, in 500 kb/s units
            data[bss + 56] = 12;
            Put16(data, bss + 72, 0x1006);
            Put16(data, bss + 78, -45);
            data[bss + 116] = BssLength; // empty information element list
        }

        private byte[] NewFrame(int length, byte channel, byte hostSequence)
        {
            var frame = new byte[length];
            Put16(frame, 0, length);
            Put16(frame, 2, ~length);
            frame[4] = receiveSequence++;
            frame[5] = channel;
            frame[7] = 12;
            frame[9] = (byte)(hostSequence + 2);
            return frame;
        }

        private static void Put16(byte[] data, int offset, int value)
        {
            data[offset] = (byte)value;
            data[offset + 1] = (byte)(value >> 8);
        }

        private static string ReadName(byte[] data, int offset)
        {
            var end = Array.IndexOf(data, (byte)0, offset);
            return end >= 0 ? Encoding.ASCII.GetString(data, offset, end - offset) : "";
        }

        private void UpdateHostWake() => HostWake?.Invoke(replies.Count != 0);

        private readonly Dictionary<uint, byte> registers = new Dictionary<uint, byte>();
        private readonly Dictionary<uint, byte> backplane = new Dictionary<uint, byte>();
        private readonly List<byte> transmit = new List<byte>();
        private readonly Queue<byte[]> replies = new Queue<byte[]>();
        private const int BssLength = 124;
        private static readonly byte[] ssid = Encoding.ASCII.GetBytes("Renode Test AP");
        private int receiveOffset;
        private byte receiveSequence;
        private uint window;
    }
}
