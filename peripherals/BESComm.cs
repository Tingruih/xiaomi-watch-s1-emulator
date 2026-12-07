// BES2500 的 Application 端 COMM 對端（SPI master ＋ 握手線 ＋ DC 訊息），接 SPI1（STM32U5_SPI）、GPIOE、GPIOG。
// 協定細節與證據見 docs/bes/overview.md「Application ↔ BES 的 SPI1 鏈結層」；假設與佔位見 renode/docs/guess.md §2.13。
//
// 握手線（idb/application.bin.i64 comm_gpio_init 0x08104220；idb/bes_firm.bin.i64 bes_comm_task 0x2C1BE416）：
//   PE7  BES → ST，上升緣 = BES 要送（BES GPIO 29 脈衝）              → ST EXTI7 → 通知 ProcessComm bit0
//   PE8  BES → ST，上升 = 允許 ST 送（GPIO 30 高）；下降 = ack（GPIO 30 低） → EXTI8 上升通知 bit1、下降 give ack 信號量
//   PE11 ST → BES，脈衝 = ST 要送（CommTxSub）
//   PG1  ST → BES，脈衝 = ST 的 DMA 已架好／已收完。每筆封包 3 次：head 架好、data 架好、完成
//   PG0  ST → BES，低電位 = BES 重置（bes_reset_pulse_pg0 0x082B743C）
// 鏈結層：head 12 bytes {0xAA, 剩餘筆數, u16 len, u32 seq, u32 CRC32(head[0..8])}，data = len bytes + u32 CRC32(data)；
//   CRC32 = zlib。ST 端收 data CRC 錯時不送第 3 個 PG1，BES 逾時；BES 端收 data CRC 錯時不放 PE8，ST 20 ms 後重送 data。
// DC 層：data 前 20 bytes 是 DC 標頭 {u16 code（bit15 要 DC ack）, u16 flags（bit0 有 payload、bit15 BES／ST 都會設）,
//   u32 指標, u16 param, u16 len, u32 指標, u16 CRC-16/ARC(payload), u16 0}，之後是 payload。DC ack = code 9999、+8 = 被 ack 的 id。
//
// 本模型的 DC 行為：
//   * ST 每筆要 ack 的訊息都回 DC ack（9999，模型假設）；應用層回覆可由情境用 SetDcReply 設定。
//   * 0x807D → 0x807E（464 bytes 佔位 sys info，要 ack）；0x807C → 163（+8 = BootMode，BES 自己的 "mode"，預設 1）。
//   * 0x809F → 0x80A0（+8 = 1，要求 DC ack）；OTA 回應預設延遲 2 秒。
//   * 其他訊息只記錄（StCodes），不回應。
//   * 鏈結建立（ST 已把 PE7/PE8 設成輸入、PG1 設成輸出）後、以及每次 ST 重置／BES 重置後，主動送一次 0x807E（SysInfoOnBoot）：
//     ST 的 DC_Tx_thread 要先收到 BES 任何一筆訊息才開始送（0x2000D5A0），實機 BES 開機後第一筆送什麼不知道（佔位，guess.md §2.13）。
//   * BES 主動送出時若 ST 800 ms 內沒有 PG1，再試一次；仍失敗就保留訊息，RetryDelayMs 後重來（實機 BES 會丟掉，見 guess.md）。
// 沒有位元時序：SPI 資料在 PG1 上升緣當下整塊換完。預設關閉（Enabled false），情境以 `besComm Enabled true` 開啟，
// 舊情境（BES 不回應）的行為不變。
using System;
using System.Collections.Generic;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Security.Cryptography;
using System.Text;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // 掛在保留位址 0x4FFF0100（RM0456 無周邊，韌體不存取）只為了讓 monitor 以名稱存取；
    // 唯讀視窗：+0 FramesToSt、+4 FramesFromSt、+8 State、+0xC DataCrcErrors。
    public class BESComm : IDoubleWordPeripheral, IKnownSize
    {
        public BESComm(IMachine machine, STM32U5_SPI spi, STM32U5_GPIO portE, STM32U5_GPIO portG)
        {
            this.machine = machine;
            this.spi = spi;
            this.portE = portE;
            this.portG = portG;
            timer = new LimitTimer(machine.ClockSource, 1000, this, "bes_comm", 1, Direction.Descending, false, WorkMode.OneShot, true);
            timer.LimitReached += OnTimer;
            ackTimer = new LimitTimer(machine.ClockSource, 1000, this, "bes_dc_ack", 1000, Direction.Descending, false, WorkMode.OneShot, true);
            ackTimer.LimitReached += OnAckTimeout;
            hostTimer = new LimitTimer(machine.ClockSource, 1000, this, "bes_dc_host", 10,
                Direction.Descending, false, WorkMode.Periodic, true);
            hostTimer.LimitReached += PollHostSocket;
            SetDcReply(SysInfoRequest, SysInfoCode, 0, 0, true);
            SetDcReply(BootModeRequest, 0x00A3, 1, 0, true);
            SetDcReply(OtaRequest, 0x80A0, 1, 2000, true);
            portE.PinChanged += OnPortE;
            portG.PinChanged += OnPortG;
        }

        public long Size => 0x100;

        // ---- 設定（monitor：besComm Enabled true）----
        public bool Enabled
        {
            get => enabled;
            set
            {
                enabled = value;
                if(value)
                {
                    ScheduleBoot(BootDelayMs);
                }
                else
                {
                    Abort("disabled");
                    ClearDelayedReplies();
                    ClearDcTransfers();
                }
            }
        }
        // BES 鍵值存儲的 "mode"（0x2C179660），以 DC 163 回給 ST。實機 1；讀不到時 BES 回 2。
        public int BootMode
        {
            get => replies[BootModeRequest].Param;
            set => replies[BootModeRequest].Param = value;
        }
        // 鏈結建立與每次重置後主動送一次 0x807E（打開 ST 的 0x2000D5A0 閘門）。
        public bool SysInfoOnBoot { get; set; } = true;
        // false：收到 0x807C 不回 163（測 BES 不同步模式時的行為）。
        public bool ReplyBootMode
        {
            get => replies[BootModeRequest].Enabled;
            set => replies[BootModeRequest].Enabled = value;
        }
        // 0x807C → 163 的延遲（ms，從收完 0x807C 算起；0 = 立即）。實機 BES 日誌 rx:124 與 tx:163 幾乎同時，延遲只用來測
        // 「BES 晚於 setup_task 讀 BootMode 才回」的情況（app-bes-mode-sync-late）。
        public int BootModeReplyDelayMs
        {
            get => replies[BootModeRequest].DelayMs;
            set => replies[BootModeRequest].DelayMs = value;
        }
        // BES 原廠路徑有兩段等待；較長延遲與參數 0 用於故障注入。
        public int OtaReplyDelayMs
        {
            get => replies[OtaRequest].DelayMs;
            set => replies[OtaRequest].DelayMs = value;
        }
        public ushort OtaReplyParam
        {
            get => (ushort)replies[OtaRequest].Param;
            set => replies[OtaRequest].Param = value;
        }
        // false：收到 0x809F 仍回 DC ack，不送應用層 0x80A0。
        public bool ReplyOta
        {
            get => replies[OtaRequest].Enabled;
            set => replies[OtaRequest].Enabled = value;
        }
        // false：收到 0x807D 不回 0x807E。
        public bool ReplySysInfo
        {
            get => replies[SysInfoRequest].Enabled;
            set => replies[SysInfoRequest].Enabled = value;
        }
        // BES 開機（PG0 放開或 ST 重置）到開始送第一筆的時間（ms，佔位）。
        public int BootDelayMs { get; set; } = 100;
        public int RetryDelayMs { get; set; } = 1000;

        public bool TraceVibration { get; set; } = true;
        public bool ReplyUserData { get; set; }

        public void SetDcReply(ushort requestCode, ushort responseCode, ushort param, int delayMs, bool reply)
        {
            if(!replies.TryGetValue(requestCode, out var rule))
            {
                var replyTimer = new LimitTimer(machine.ClockSource, 1000, this, $"bes_dc_{requestCode:X4}",
                    1, Direction.Descending, false, WorkMode.OneShot, true);
                rule = new DcReply(replyTimer, coalesce: requestCode == OtaRequest);
                replyTimer.LimitReached += () => OnDelayed(rule);
                replies.Add(requestCode, rule);
            }
            rule.Code = responseCode;
            rule.Param = param;
            rule.DelayMs = delayMs;
            rule.Enabled = reply;
        }

        public void SendDc(ushort code, ushort flags, ushort param, string payloadHex)
        {
            if(payloadHex.Length % 2 != 0)
            {
                throw new ArgumentException("DC payload must have two hex digits per byte");
            }
            var payload = new byte[payloadHex.Length / 2];
            for(var i = 0; i < payload.Length; i++)
            {
                payload[i] = Convert.ToByte(payloadHex.Substring(2 * i, 2), 16);
            }
            SendDcPayload(code, flags, param, payload);
        }

        public void SendDcFile(ushort code, ushort flags, ushort param, string path)
        {
            SendDcPayload(code, flags, param, File.ReadAllBytes(path));
        }

        public event Action<int, int, int, byte[]> DcReceived;
        public event Action<int, int> DcTransmitted;

        public void StartHostSocket(int port)
        {
            if(port < 1 || port > ushort.MaxValue)
            {
                throw new ArgumentOutOfRangeException(nameof(port));
            }
            StopHostSocket();
            var listener = new TcpListener(IPAddress.Loopback, port);
            listener.Start(1);
            hostListener = listener;
            hostTimer.Enabled = true;
        }

        public void StopHostSocket()
        {
            hostTimer.Enabled = false;
            CloseHostClient();
            hostListener?.Stop();
            hostListener = null;
        }

        // Poll on the virtual clock so the host never changes SPI state from a socket thread.
        private void PollHostSocket()
        {
            try
            {
                if(hostClient == null)
                {
                    if(!hostListener.Pending()) return;
                    hostClient = hostListener.AcceptSocket();
                    hostClient.Blocking = false;
                    hostClient.NoDelay = true;
                }
                if(hostOutput.Count != 0 && hostClient.Poll(0, SelectMode.SelectWrite))
                {
                    var packet = hostOutput.Peek();
                    hostOutputOffset += hostClient.Send(packet, hostOutputOffset, packet.Length - hostOutputOffset, SocketFlags.None);
                    if(hostOutputOffset == packet.Length)
                    {
                        hostOutput.Dequeue();
                        hostOutputOffset = 0;
                    }
                }
                if(hostInputLength < hostInput.Length && hostClient.Poll(0, SelectMode.SelectRead))
                {
                    var count = hostClient.Receive(hostInput, hostInputLength, hostInput.Length - hostInputLength, SocketFlags.None);
                    if(count == 0)
                    {
                        CloseHostClient();
                        return;
                    }
                    hostInputLength += count;
                }
                if(hostInputLength >= HostHeaderSize && outgoing.Count < 16)
                {
                    HandleHostCommand();
                }
            }
            catch(SocketException e) when(e.SocketErrorCode == SocketError.WouldBlock)
            {
            }
            catch(SocketException)
            {
                CloseHostClient();
            }
        }

        private void HandleHostCommand()
        {
            var length = ReadNetworkWord(hostInput, 8);
            if(length > hostInput.Length - HostHeaderSize || hostInput[0] != 1 || hostInput[1] != 0)
            {
                CloseHostClient();
                return;
            }
            var packetLength = HostHeaderSize + length;
            if(hostInputLength < packetLength) return;

            var code = (ushort)ReadNetworkWord(hostInput, 2);
            var flags = (ushort)ReadNetworkWord(hostInput, 4);
            var param = (ushort)ReadNetworkWord(hostInput, 6);
            var payload = new byte[length];
            Array.Copy(hostInput, HostHeaderSize, payload, 0, length);
            hostInputLength -= packetLength;
            Array.Copy(hostInput, packetLength, hostInput, 0, hostInputLength);
            try
            {
                SendDcPayload(code, flags, param, payload);
                QueueHostPacket(3, 0, code, flags, param, Array.Empty<byte>());
            }
            catch(ArgumentException e)
            {
                QueueHostPacket(3, 1, code, flags, param, Encoding.UTF8.GetBytes(e.Message));
            }
            catch(InvalidOperationException e)
            {
                QueueHostPacket(3, 1, code, flags, param, Encoding.UTF8.GetBytes(e.Message));
            }
        }

        private void QueueHostPacket(byte type, byte status, int code, int flags, int param, byte[] payload)
        {
            if(hostClient == null) return;
            if(hostOutput.Count >= 128)
            {
                CloseHostClient();
                return;
            }
            var packet = new byte[HostHeaderSize + payload.Length];
            packet[0] = type;
            packet[1] = status;
            WriteNetworkWord(packet, 2, code);
            WriteNetworkWord(packet, 4, flags);
            WriteNetworkWord(packet, 6, param);
            WriteNetworkWord(packet, 8, payload.Length);
            Array.Copy(payload, 0, packet, HostHeaderSize, payload.Length);
            hostOutput.Enqueue(packet);
        }

        private void CloseHostClient()
        {
            hostClient?.Dispose();
            hostClient = null;
            hostInputLength = 0;
            hostOutputOffset = 0;
            hostOutput.Clear();
        }

        private static int ReadNetworkWord(byte[] data, int offset) => (data[offset] << 8) | data[offset + 1];
        private static void WriteNetworkWord(byte[] data, int offset, int value)
        {
            data[offset] = (byte)(value >> 8);
            data[offset + 1] = (byte)value;
        }

        private void SendDcPayload(ushort code, ushort flags, ushort param, byte[] payload)
        {
            if(!enabled || besInReset)
            {
                throw new InvalidOperationException("Enable BES COMM and release BES reset before sending DC");
            }
            if((flags & DcSegmentMask) != 0 || (payload.Length != 0 && (flags & DcPayload) == 0))
            {
                throw new ArgumentException("Set the payload flag for data and leave segment bits clear");
            }
            var large = (flags & DcLarge) != 0;
            var total = Math.Max(1, (payload.Length + DcSegmentSize - 1) / DcSegmentSize);
            if((large && payload.Length > MaxLinkPayload - DcHeaderSize) || (!large && total > 15))
            {
                throw new ArgumentException("DC payload exceeds the link or segment limit");
            }
            var message = Dc(code, flags, param, payload);
            var needsAck = (code & DcAckRequest) != 0;
            if(large || total == 1)
            {
                Enqueue(message, false, needsAck);
            }
            else
            {
                for(var index = 0; index < total; index++)
                {
                    var offset = index * DcSegmentSize;
                    var segment = new byte[DcHeaderSize + Math.Min(DcSegmentSize, payload.Length - offset)];
                    Array.Copy(message, segment, DcHeaderSize);
                    Put16(segment, 2, flags | DcSegmented | ((index == 0 ? total : index + 1) << 10));
                    Array.Copy(payload, offset, segment, DcHeaderSize, segment.Length - DcHeaderSize);
                    Enqueue(segment, false, needsAck && index == total - 1);
                }
            }
            if(!inHandleDc) StartNext();
        }

        // ---- 統計（hooks.report_bes_comm 讀取）----
        public int FramesToSt { get; private set; }
        public int FramesFromSt { get; private set; }
        public int StRequests { get; private set; }
        public int HeadErrors { get; private set; }
        public int DataCrcErrors { get; private set; }
        public int Timeouts { get; private set; }
        public int StrayPulses { get; private set; }
        public int BesResets { get; private set; }
        public int AcksFromSt { get; private set; }
        public int StBootMode { get; private set; } = -100;   // ST 最後一次 0x807C 帶的值（-100：還沒收到）
        public string StateName => state.ToString();
        // ST 送來的 DC 碼（code 含 bit15，十六進位）與次數，依第一次出現排序；SentCodes 為本模型送出的
        public string StCodes => Summary(stCodes, stOrder);
        public string SentCodes => Summary(sentCodes, sentOrder);
        public string LastError { get; private set; } = "";

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return (uint)FramesToSt;
            case 0x04: return (uint)FramesFromSt;
            case 0x08: return (uint)state;
            case 0x0C: return (uint)DataCrcErrors;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
        }

        // STM32 重置（SYSRESETREQ、OBL_LAUNCH、IWDG）：BES 不受影響，但進行中的傳輸作廢；之後重新送開機訊息。
        public void Reset()
        {
            Abort("stm32 reset");
            outgoing.Clear();
            ClearDelayedReplies();
            ClearDcTransfers();
            stRequestPending = false;
            otaState = false;
            if(enabled)
            {
                ScheduleBoot(BootDelayMs);
            }
        }

        private void OnDelayed(DcReply reply)
        {
            if(!enabled || besInReset) return;
            foreach(var message in reply.Pending) Enqueue(message, false);
            reply.Pending.Clear();
            if(state == State.Idle) StartNext();
        }

        private void ClearDelayedReplies()
        {
            foreach(var reply in replies.Values)
            {
                reply.Timer.Enabled = false;
                reply.Pending.Clear();
            }
        }

        // ---- 腳位事件 ----
        private void OnPortE(int pin, bool level)
        {
            if(!enabled || pin != PinStRequest || !level) return;
            StRequests++;
            stRequestPending = true;
            if(state == State.Idle) StartNext();
        }

        private void OnPortG(int pin, bool level)
        {
            if(!enabled) return;
            if(pin == PinBesReset)
            {
                // 只有 ST 以輸出模式主動拉低才算重置 BES（bes_reset_pulse_pg0：低 5 tick → 高 → DeInit）。DeInit 後腳位變 analog、
                // 模型讀成 0，實機應由板上上拉維持高電位（推得），所以非輸出模式的低電位視為放開。
                var drivenLow = !level && portG.GetMode(PinBesReset) == 1;
                if(drivenLow)
                {
                    besInReset = true;
                    otaState = false;
                    Abort("bes reset");
                    outgoing.Clear();
                    stRequestPending = false;
                    ClearDelayedReplies();
                    ClearDcTransfers();
                }
                else if(besInReset && !drivenLow)
                {
                    besInReset = false;
                    BesResets++;
                    ScheduleBoot(BootDelayMs);
                }
                return;
            }
            if(pin != PinStReady || !level || besInReset) return;
            OnStReady();
        }

        private void OnStReady()
        {
            switch(state)
            {
            case State.TxWaitHead:
                if(spi.MasterWrite(txHead) < 0)
                {
                    Fail("ST pulsed PG1 but RX DMA not armed (head)");
                    return;
                }
                state = State.TxWaitData;
                Arm(200, Timer.Timeout);
                break;
            case State.TxWaitData:
                if(spi.MasterWrite(txData) < 0)
                {
                    Fail("ST pulsed PG1 but RX DMA not armed (data)");
                    return;
                }
                state = State.TxWaitDone;
                Arm(200, Timer.Timeout);
                break;
            case State.TxWaitDone:
                // ST 收完且 data CRC 正確（comm_process_task 的第 3 個 PG1）
                FramesToSt++;
                var sent = outgoing[0];
                var sentCode = U16(sent.Data, 0);
                Count(sentCodes, sentOrder, sentCode);
                outgoing.RemoveAt(0);
                if(sent.WaitForAck)
                {
                    waitingForAck = sentCode & DcIdMask;
                    ackTimer.ResetValue();
                    ackTimer.Enabled = true;
                }
                txTries = 0;
                Arm(1, Timer.Next);
                // The next virtual tick starts any queued work after the PG1 callback unwinds.
                DcTransmitted?.Invoke(sentCode, U16(sent.Data, 8));
                state = State.Idle;
                break;
            case State.RxWaitHead:
                var head = spi.MasterRead();
                if(head == null || head.Length != 12 || head[0] != 0xAA || Crc32(head, 0, 8) != U32(head, 8))
                {
                    HeadErrors++;
                    Fail("bad head from ST");
                    return;
                }
                rxLength = U16(head, 2);
                if(rxLength == 0 || rxLength > MaxLinkPayload)
                {
                    HeadErrors++;
                    Fail("bad length from ST");
                    return;
                }
                rxCrcRetries = 0;
                state = State.RxWaitData;
                Arm(200, Timer.Timeout);
                break;
            case State.RxWaitData:
                rxData = spi.MasterRead();
                if(rxData == null)
                {
                    Fail("ST pulsed PG1 but TX DMA not armed (data)");
                    return;
                }
                state = State.RxWaitDone;
                Arm(200, Timer.Timeout);
                break;
            case State.RxWaitDone:
                if(rxData.Length < rxLength + 4 || Crc32(rxData, 0, rxLength) != U32(rxData, rxLength))
                {
                    // 不放 PE8：ST 20 ms 後重送 data（comm_process_task "ST retry send"），BES 最多等 5 次（bes_comm_task）
                    DataCrcErrors++;
                    if(++rxCrcRetries > 4)
                    {
                        Fail("data CRC error 5 times");
                        return;
                    }
                    state = State.RxWaitData;
                    Arm(200, Timer.Timeout);
                    return;
                }
                portE.Drive(PinGrant, false);   // ack：PE8 下降緣
                FramesFromSt++;
                state = State.Idle;
                var frame = new byte[rxLength];
                Array.Copy(rxData, frame, rxLength);
                HandleDc(frame);
                Arm(1, Timer.Next);
                break;
            default:
                StrayPulses++;
                break;
            }
        }

        // ---- 排程 ----
        private void OnTimer()
        {
            if(!enabled) return;
            var what = pending;
            pending = Timer.None;
            switch(what)
            {
            case Timer.Boot:
                if(!LinkReady())
                {
                    Arm(50, Timer.Boot);
                    return;
                }
                if(SysInfoOnBoot)
                {
                    Enqueue(Dc(SysInfoCode, 0x8001, 0, SysInfoPayload()), false);
                }
                StartNext();
                break;
            case Timer.Next:
                StartNext();
                break;
            case Timer.Timeout:
                Timeouts++;
                if(state == State.TxWaitHead && txTries < 2)
                {
                    StartTx();   // bes_comm_task：等 ST 第一個 PG1 逾時重試 1 次
                    return;
                }
                Fail($"timeout in {state}");
                break;
            }
        }

        private void StartNext()
        {
            if(!enabled || besInReset || state != State.Idle) return;
            if(!LinkReady())
            {
                Arm(50, Timer.Next);
                return;
            }
            if(stRequestPending)
            {
                stRequestPending = false;
                state = State.RxWaitHead;
                portE.Drive(PinGrant, true);   // 允許 ST 送：PE8 上升緣
                Arm(800, Timer.Timeout);
                return;
            }
            while(outgoing.Count > 0 && otaState && !AllowedDuringOta(outgoing[0].Data))
            {
                this.Log(LogLevel.Debug, "BES DC: dropped 0x{0:X4} in OTA state 6", U16(outgoing[0].Data, 0));
                outgoing.RemoveAt(0);
            }
            if(outgoing.Count > 0 && (!waitingForAck.HasValue || U16(outgoing[0].Data, 0) == DcAck))
            {
                txTries = 0;
                StartTx();
            }
        }

        private void StartTx()
        {
            txTries++;
            var payload = outgoing[0].Data;
            txData = new byte[payload.Length + 4];
            Array.Copy(payload, txData, payload.Length);
            Put32(txData, payload.Length, Crc32(payload, 0, payload.Length));
            txHead = new byte[12];
            txHead[0] = 0xAA;
            txHead[1] = 0;   // 非 0 時 ST 會停留等下一筆（"suspend enter stop2"）
            Put16(txHead, 2, payload.Length);
            Put32(txHead, 4, ++txSeq);
            Put32(txHead, 8, Crc32(txHead, 0, 8));
            state = State.TxWaitHead;
            portE.Drive(PinRequest, true);    // BES 要送：PE7 脈衝
            portE.Drive(PinRequest, false);
            Arm(800, Timer.Timeout);
        }

        private void Fail(string why)
        {
            LastError = why;
            this.Log(LogLevel.Warning, "BES COMM: {0}", why);
            var wasTx = state == State.TxWaitHead || state == State.TxWaitData || state == State.TxWaitDone;
            Abort(why);
            Arm(wasTx ? RetryDelayMs : 1, Timer.Next);
        }

        private void Abort(string why)
        {
            if(state == State.RxWaitHead || state == State.RxWaitData || state == State.RxWaitDone)
            {
                portE.Drive(PinGrant, false);   // bes_comm_task 中止時同樣放 PE8
            }
            state = State.Idle;
            pending = Timer.None;
            timer.Enabled = false;
        }

        private void ScheduleBoot(int ms)
        {
            portE.Drive(PinRequest, false);
            portE.Drive(PinGrant, false);
            Arm(Math.Max(1, ms), Timer.Boot);
        }

        private void Arm(int ms, Timer what)
        {
            timer.Enabled = false;
            pending = what;
            timer.Limit = (ulong)Math.Max(1, ms);
            timer.ResetValue();
            timer.Enabled = true;
        }

        // ST 已執行 comm_gpio_init：PE7、PE8 為輸入，PG1、PE11 為輸出
        private bool LinkReady() => portE.GetMode(PinRequest) == 0 && portE.GetMode(PinGrant) == 0
                                    && portG.GetMode(PinStReady) == 1 && portE.GetMode(PinStRequest) == 1;

        // ---- DC 層 ----
        private void HandleDc(byte[] frame)
        {
            if(frame.Length < DcHeaderSize) return;
            inHandleDc = true;
            try
            {
                var code = U16(frame, 0);
                var flags = U16(frame, 2);
                var param = U16(frame, 8);
                Count(stCodes, stOrder, code);
                var id = code & DcIdMask;
                if(!RecordDc(frame, code, flags, param, out var payload, out var valid)) return;
                if(code == OtaRequest && valid)
                {
                    otaState = true;
                }
                if(code == DcAck)
                {
                    AcksFromSt++;
                    if(waitingForAck == param)
                    {
                        waitingForAck = null;
                        ackTimer.Enabled = false;
                    }
                    return;
                }
                if((code & DcAckRequest) != 0)
                {
                    Enqueue(Dc(DcAck, 0x8000, (ushort)id, null), true);
                }
                if(code == BootModeRequest)
                {
                    StBootMode = (short)U16(frame, 8);
                }
                if(valid)
                {
                    if(ReplyUserData && code == 0x8380 && payload.Length >= 202)
                    {
                        Enqueue(Dc(0x8380, 0x8001, 0, UserDataReply(payload)), false, true);
                    }
                    if(TraceVibration && code == 0x0081 && payload.Length == 24)
                    {
                        // BES 0x2C19D750 decodes the fields before calling the motor driver.
                        this.Log(LogLevel.Info, "@@EV VIBRATION mode={0} duration={1} scene={2} option={3}",
                            payload[0], U32(payload, 4), U32(payload, 16), payload[20]);
                    }
                    DcReceived?.Invoke(code, flags, param, payload);
                }
                if(!replies.TryGetValue(code, out var reply) || !reply.Enabled) return;
                // 等待中的 OTA 回覆只排一筆。其他延遲回覆在最後一筆請求的延遲結束後一起排入。
                if(reply.Coalesce && reply.Pending.Count != 0) return;
                var replyPayload = reply.Code == SysInfoCode ? SysInfoPayload() : null;
                var message = Dc(reply.Code, replyPayload == null ? (ushort)0x8000 : (ushort)0x8001, (ushort)reply.Param, replyPayload);
                if(reply.DelayMs <= 0)
                {
                    Enqueue(message, false);
                    return;
                }
                reply.Pending.Add(message);
                reply.Timer.Enabled = false;
                reply.Timer.Limit = (ulong)reply.DelayMs;
                reply.Timer.ResetValue();
                reply.Timer.Enabled = true;
            }
            finally
            {
                inHandleDc = false;
            }
        }

        private bool RecordDc(byte[] frame, int code, int flags, int param, out byte[] fullPayload, out bool valid)
        {
            var len = U16(frame, 10);
            var crc = U16(frame, 16);
            var payload = new byte[frame.Length - DcHeaderSize];
            Array.Copy(frame, DcHeaderSize, payload, 0, payload.Length);
            if((flags & DcSegmented) != 0 && (flags & DcLarge) == 0)
            {
                var index = (flags & DcSegmentIndexMask) >> 10;
                if(rxSegments == null || rxSegments.Code != code || rxSegments.Param != param || rxSegments.Length != len)
                {
                    rxSegments = new DcSegments(code, param, len, index);
                }
                else if(index != rxSegments.Next)
                {
                    rxSegments = null;
                    LogDc(code, flags, param, len, false, payload);
                    fullPayload = payload;
                    valid = false;
                    return false;
                }
                rxSegments.Payload.Write(payload, 0, payload.Length);
                if(rxSegments.Next++ < rxSegments.Total)
                {
                    fullPayload = null;
                    valid = false;
                    return false;
                }
                payload = rxSegments.Payload.ToArray();
                rxSegments = null;
            }
            valid = len == payload.Length && ((flags & DcPayload) == 0 || crc == Crc16(payload));
            fullPayload = payload;
            LogDc(code, flags, param, len, valid, payload);
            return true;
        }

        private void LogDc(int code, int flags, int param, int len, bool valid, byte[] payload)
        {
            QueueHostPacket(2, valid ? (byte)1 : (byte)0, code, flags, param, payload);
            var prefix = BitConverter.ToString(payload, 0, Math.Min(256, payload.Length)).Replace("-", "").ToLowerInvariant();
            var digest = "";
            if(payload.Length > 256)
            {
                using(var sha = SHA256.Create())
                {
                    digest = " sha256=" + BitConverter.ToString(sha.ComputeHash(payload)).Replace("-", "").ToLowerInvariant();
                }
            }
            this.Log(LogLevel.Info, "@@EV BESDC_RX code=0x{0:X4} flags=0x{1:X4} param=0x{2:X4} len={3} crc_ok={4} payload={5}{6}",
                code, flags, param, len, valid ? 1 : 0, prefix, digest);
        }

        private void ClearDcTransfers()
        {
            waitingForAck = null;
            ackTimer.Enabled = false;
            rxSegments = null;
        }

        private void OnAckTimeout()
        {
            this.Log(LogLevel.Warning, "BES DC: timed out waiting for ack for 0x{0:X4}", waitingForAck);
            waitingForAck = null;
            if(state == State.Idle) StartNext();
        }

        private void Enqueue(byte[] message, bool front, bool waitForAck = false)
        {
            var frame = new DcFrame(message, waitForAck);
            if(front) outgoing.Insert(0, frame);
            else outgoing.Add(frame);
        }

        private static bool AllowedDuringOta(byte[] message)
        {
            var code = U16(message, 0);
            var direct = (U16(message, 2) & DcLarge) != 0 && (code == 0x0082 || code == 0x0086);
            return code == 0x80A0 || code == DcAck || direct;
        }

        // BES 的 0x807D 處理（bes_dc_send_sysinfo_807E 0x2C1AC370）送 0x8001807E、len 0x1D0。欄位位置依 ST 端 ft_set_sys_info
        // （複製到 0x20234E90）：+0x14 mac、+0x28 did（int64）、+0x30 key、+0x50 pcba、+0x64 sn、+0x9F pm。全部是佔位值，
        // 與 hooks.py 的 with_bes_sysinfo stand-in 相同；實機識別資料只在 reallogs/，不可放進模擬器。
        private static byte[] SysInfoPayload()
        {
            var info = new byte[464];
            PutText(info, 0x14, "000000000000");
            PutText(info, 0x30, "SIMKEY");
            PutText(info, 0x50, "SIMPCBA0000");
            PutText(info, 0x64, "SIMSN0000000");
            return info;
        }

        // 0x2C19FBE8 copies the first 202 bytes before selecting the default profile
        // (0x2C19FD12). 0x2C19BC50 sends the result before any later settings updates.
        private static byte[] UserDataReply(byte[] payload)
        {
            var profile = new byte[202];
            Array.Copy(payload, profile, profile.Length);
            if(U16(profile, 0) != 5 || profile[2] == 0)
            {
                Array.Clear(profile, 0, 200);
                Put16(profile, 0x00, 5);
                profile[0x02] = 1;
                Put32(profile, 0x04, 0x3F800000);
                Put32(profile, 0x08, 0xFF1F);
                profile[0x0D] = 120;
                profile[0x0E] = 180;
                profile[0x10] = 60;
                profile[0xA0] = 8;
                profile[0xA8] = 22;
                Put16(profile, 0xB0, 1);
                profile[0xB2] = 2;
                Put32(profile, 0xB4, 0x70101);
                profile[0xBE] = 1;
                Put16(profile, 0xC0, 22);
                Put16(profile, 0xC8, 0x101);
            }
            profile[0x17] = 0; // Unpaired BES fixture (0x2C19FD8C–0x2C19FD9A).
            return profile;
        }

        private static byte[] Dc(ushort code, ushort flags, ushort param, byte[] payload)
        {
            var len = payload?.Length ?? 0;
            var m = new byte[DcHeaderSize + len];
            Put16(m, 0, code);
            Put16(m, 2, flags);
            Put16(m, 8, param);
            Put16(m, 10, len);
            if(payload != null)
            {
                Put16(m, 16, Crc16(payload));
                Array.Copy(payload, 0, m, DcHeaderSize, len);
            }
            return m;
        }

        private static void Count(Dictionary<int, int> counts, List<int> order, int code)
        {
            if(!counts.ContainsKey(code))
            {
                counts[code] = 0;
                order.Add(code);
            }
            counts[code]++;
        }

        private static string Summary(Dictionary<int, int> counts, List<int> order)
        {
            var sb = new StringBuilder();
            foreach(var c in order) sb.Append($"{c:X4}:{counts[c]},");
            return sb.Length == 0 ? "-" : sb.ToString(0, sb.Length - 1);
        }

        // CRC-16/ARC（ST dc_crc16 0x08106BA8：反射 0xA001、init 0）
        private static ushort Crc16(byte[] data)
        {
            ushort c = 0;
            foreach(var b in data)
            {
                c ^= b;
                for(var i = 0; i < 8; i++) c = (ushort)((c & 1) != 0 ? (c >> 1) ^ 0xA001 : c >> 1);
            }
            return c;
        }

        // zlib CRC32（ST crc32_table_sw 0x08106BE4 與硬體 CRC 設定相同）
        private static uint Crc32(byte[] data, int offset, int length)
        {
            uint c = 0xFFFFFFFF;
            for(var i = 0; i < length; i++)
            {
                c ^= data[offset + i];
                for(var k = 0; k < 8; k++) c = (c & 1) != 0 ? (c >> 1) ^ 0xEDB88320u : c >> 1;
            }
            return ~c;
        }

        private static void PutText(byte[] b, int o, string s)
        {
            var bytes = Encoding.ASCII.GetBytes(s);
            Array.Copy(bytes, 0, b, o, bytes.Length);
        }

        private static int U16(byte[] b, int o) => b[o] | (b[o + 1] << 8);
        private static uint U32(byte[] b, int o) => (uint)(b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24));
        private static void Put16(byte[] b, int o, int v) { b[o] = (byte)v; b[o + 1] = (byte)(v >> 8); }
        private static void Put32(byte[] b, int o, uint v) { for(var i = 0; i < 4; i++) b[o + i] = (byte)(v >> (8 * i)); }

        private enum State { Idle, TxWaitHead, TxWaitData, TxWaitDone, RxWaitHead, RxWaitData, RxWaitDone }
        private enum Timer { None, Boot, Next, Timeout }

        private sealed class DcFrame
        {
            public DcFrame(byte[] data, bool waitForAck)
            {
                Data = data;
                WaitForAck = waitForAck;
            }

            public readonly byte[] Data;
            public readonly bool WaitForAck;
        }

        private sealed class DcSegments
        {
            public DcSegments(int code, int param, int length, int total)
            {
                Code = code;
                Param = param;
                Length = length;
                Total = total;
            }

            public readonly int Code, Param, Length, Total;
            public readonly MemoryStream Payload = new MemoryStream();
            public int Next = 1;
        }

        private sealed class DcReply
        {
            public DcReply(LimitTimer timer, bool coalesce)
            {
                Timer = timer;
                Coalesce = coalesce;
            }

            public readonly LimitTimer Timer;
            public readonly bool Coalesce;
            public readonly List<byte[]> Pending = new List<byte[]>();
            public ushort Code;
            public int Param, DelayMs;
            public bool Enabled;
        }

        private const int PinRequest = 7, PinGrant = 8, PinStRequest = 11;   // GPIOE
        private const int PinBesReset = 0, PinStReady = 1;                   // GPIOG
        private const ushort DcAck = 9999;
        private const int DcHeaderSize = 20, DcSegmentSize = 1004, MaxLinkPayload = 0xFFA;
        private const int DcPayload = 1, DcLarge = 0x100, DcSegmentIndexMask = 0x3C00, DcSegmented = 0x4000;
        private const int DcSegmentMask = DcSegmentIndexMask | DcSegmented, DcAckRequest = 0x8000, DcIdMask = 0x3FFF;
        private const ushort SysInfoRequest = 0x807D, SysInfoCode = 0x807E, BootModeRequest = 0x807C, OtaRequest = 0x809F;
        private readonly IMachine machine;
        private readonly STM32U5_SPI spi;
        private readonly STM32U5_GPIO portE;
        private readonly STM32U5_GPIO portG;
        private readonly LimitTimer timer, ackTimer, hostTimer;
        private const int HostHeaderSize = 10;
        private readonly byte[] hostInput = new byte[HostHeaderSize + 15 * DcSegmentSize];
        private readonly Queue<byte[]> hostOutput = new Queue<byte[]>();
        private TcpListener hostListener;
        private Socket hostClient;
        private int hostInputLength, hostOutputOffset;
        private readonly Dictionary<int, DcReply> replies = new Dictionary<int, DcReply>();
        private readonly List<DcFrame> outgoing = new List<DcFrame>();
        private readonly Dictionary<int, int> stCodes = new Dictionary<int, int>();
        private readonly List<int> stOrder = new List<int>();
        private readonly Dictionary<int, int> sentCodes = new Dictionary<int, int>();
        private readonly List<int> sentOrder = new List<int>();
        private bool enabled, besInReset, stRequestPending, inHandleDc, otaState;
        private State state;
        private Timer pending;
        private int? waitingForAck;
        private DcSegments rxSegments;
        private byte[] txHead, txData, rxData;
        private int rxLength, rxCrcRetries, txTries;
        private uint txSeq;
    }
}
