// NanoVNA-H4 Renode model. GPLv3 or later (nanovna-h4/LICENSE); uses the Renode API (MIT).
//
// STM32F303 USB full-speed device peripheral (RM0316 section 32), with a USB host side.
//
// Device side, as the firmware sees it:
//  * Registers (0x40005C00): EP0R..EP7R, CNTR, ISTR, FNR, DADDR, BTABLE. EPnR: EA, EP_TYPE,
//    EP_KIND and the address are read/write; STAT_RX, STAT_TX, DTOG_RX, DTOG_TX toggle on a
//    written 1; CTR_RX and CTR_TX clear on a written 0; SETUP is read only. ISTR: CTR (with EP_ID
//    and DIR of the pending endpoint, lowest number first, the receive side first) and the event
//    flags (clear on a written 0). Output 0 is the low-priority interrupt (all events), output
//    1 the high-priority one (not used: no double-buffered or isochronous endpoints here).
//  * Packet memory (0x40006000, STM32F3_USBPma): 512 bytes, each 16-bit word at a 32-bit
//    address ("1 x 16 bits/word"). Buffer descriptors at BTABLE + 8 * EP: ADDR_TX, COUNT_TX,
//    ADDR_RX, COUNT_RX (BL_SIZE, NUM_BLOCK give the receive buffer size).
//  * Transactions, as the hardware runs them:
//    - SETUP: taken by EP0 whatever its state; 8 bytes to the receive buffer, SETUP and CTR_RX
//      set, both directions to NAK, both toggles to 1 (the data stage starts with DATA1);
//    - OUT: taken only while STAT_RX is VALID; data to the receive buffer (cut to its size), COUNT
//      set, CTR_RX set, STAT_RX to NAK, DTOG_RX toggled. NAK: the host tries again later;
//    - IN: taken only while STAT_TX is VALID; COUNT_TX bytes from the transmit buffer, CTR_TX set,
//      STAT_TX to NAK, DTOG_TX toggled;
//    - STALL ends the host's transfer.
//  * Bus: the device is attached when the firmware connects D+ (PA12 switched to its USB
//    function; on the H4 a resistor to 3.3 V pulls D+ up) with the controller powered and out of
//    reset, and HostConnected is set. Attaching gives a bus reset (ISTR.RESET); after that the host
//    sends an SOF every millisecond (ISTR.SOF, FNR counts frames). ChibiOS's serial-over-USB flushes
//    partly filled buffers on SOF.
//
// Host side: one of
//  * USB/IP (UsbIpServer in the run script): Renode's server gives this device to a PC, where it
//    shows up as the H4's serial port and drive. Control transfers go to the firmware stage by
//    stage. The configuration descriptor the firmware sends is parsed into Renode endpoints, which
//    are selected when the firmware accepts SET_CONFIGURATION; bulk OUT data is cut into packets of
//    the endpoint's size, bulk IN packets reach the host one by one, as for a host that polls.
//  * The built-in host, for checks without root: HostEnumerate (descriptors, address,
//    configuration, CDC line coding and DTR), HostSerialWrite / HostSerialRead on the CDC data
//    endpoints, HostStatus. For a mass storage device (Bulk-Only Transport): HostStorageInquiry,
//    HostStorageCapacity, HostStorageRead / HostStorageWrite (sectors to and from files),
//    HostStorageWriteChanges (what differs between two card images: a file copied by the PC),
//    HostStorageEject, HostStorageReadCut (a reset inside a read, then the reset recovery of the
//    specification: Bulk-Only Reset, Clear Halt IN and OUT), HostStorageStatus.
//  Data toggles are checked on every endpoint but 0, as by real hardware: a packet with the wrong
//  one is acknowledged and dropped (HostStatus and HostStorageStatus count them).
//
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.USB;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;
using Direction = Antmicro.Renode.Core.USB.Direction;

namespace Antmicro.Renode.Peripherals.USB
{
    public class STM32F3_USBPma : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public STM32F3_USBPma(IMachine machine) { }

        public long Size => 0x400;

        public void Reset() { Array.Clear(mem, 0, mem.Length); }

        // CPU address offset -> PMA byte address: one 16-bit word per 32-bit address
        public uint ReadDoubleWord(long offset) => ReadWord(offset);
        public ushort ReadWord(long offset) { var a = Pma(offset); return (ushort)(mem[a] | (mem[a + 1] << 8)); }
        public byte ReadByte(long offset) { var a = Pma(offset); return mem[a + (int)(offset & 1)]; }
        public void WriteDoubleWord(long offset, uint value) => WriteWord(offset, (ushort)value);
        public void WriteWord(long offset, ushort value) { var a = Pma(offset); mem[a] = (byte)value; mem[a + 1] = (byte)(value >> 8); }
        public void WriteByte(long offset, byte value) { var a = Pma(offset); mem[a + (int)(offset & 1)] = value; }

        internal ushort Word(int pmaAddress) => (ushort)(mem[pmaAddress & 0x1FE] | (mem[(pmaAddress & 0x1FE) + 1] << 8));
        internal void SetWord(int pmaAddress, ushort v) { mem[pmaAddress & 0x1FE] = (byte)v; mem[(pmaAddress & 0x1FE) + 1] = (byte)(v >> 8); }
        internal byte Byte(int pmaAddress) => mem[pmaAddress & 0x1FF];
        internal void SetByte(int pmaAddress, byte v) => mem[pmaAddress & 0x1FF] = v;

        private static int Pma(long offset) => (int)((offset >> 2) << 1) & 0x1FE;

        private readonly byte[] mem = new byte[512];
    }

    public class STM32F3_USB : IDoubleWordPeripheral, IWordPeripheral, IKnownSize, IUSBDevice, INumberedGPIOOutput
    {
        public STM32F3_USB(IMachine machine, STM32F3_USBPma pma)
        {
            this.machine = machine;
            this.pma = pma;
            sysbus = machine.SystemBus;
            lp = new GPIO(); hp = new GPIO();
            Connections = new Dictionary<int, IGPIO> { { 0, lp }, { 1, hp } };
            USBCore = new USBDeviceCore(this);
            controlPipe = new ControlPipe(this);
            sof = machine.ObtainManagedThread(Frame, 1000);
            sof.Start();
            Reset();
        }

        public long Size => 0x400;
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        // Holds the configuration the host selected, for its endpoints; control requests go to the firmware
        public USBDeviceCore USBCore { get; }
        public byte Address => (byte)(daddr & 0x7F);
        public IUSBConnection ConnectUSB() => new Connection(this);

        // Is a host (cable and PC) on the other end?
        public bool HostConnected { get; set; } = true;

        public void Reset()
        {
            Array.Clear(epr, 0, epr.Length);
            cntr = 0x0003; istr = 0; fnr = 0; daddr = 0; btable = 0;
            attached = false;
            control = null;
            foreach(var q in outQueues.Values) { q.Clear(); }
            HostForget();
            UpdateIrq();
        }

        // ---- registers ------------------------------------------------------------------------
        public uint ReadDoubleWord(long offset)
        {
            if(offset < 0x20) { return epr[offset / 4]; }
            switch(offset)
            {
            case 0x40: return cntr;
            case 0x44: return Istr();
            case 0x48: return fnr;
            case 0x4C: return daddr;
            case 0x50: return btable;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0x20) { WriteEpr((int)(offset / 4), value); Pump(); return; }
            switch(offset)
            {
            case 0x40: cntr = value & 0xFF1F; CheckAttach(); break;
            case 0x44: istr &= (value | 0x80FF) & 0x7F00 | ~0x7F00u; break;   // event flags clear on 0
            case 0x48: break;
            case 0x4C: daddr = value & 0xFF; break;
            case 0x50: btable = value & 0xFFF8; break;
            }
            UpdateIrq();
            Pump();
        }

        public ushort ReadWord(long offset) => (ushort)ReadDoubleWord(offset);
        public void WriteWord(long offset, ushort value) => WriteDoubleWord(offset, value);

        private void WriteEpr(int n, uint v)
        {
            var old = epr[n];
            var res = old;
            // read/write: EA (3:0), EP_KIND (8), EP_TYPE (10:9)
            res = (res & ~0x070Fu) | (v & 0x070F);
            // toggles: STAT_TX (5:4), DTOG_TX (6), STAT_RX (13:12), DTOG_RX (14)
            res ^= v & 0x7070;
            // rc_w0: CTR_TX (7), CTR_RX (15)
            if((v & 0x0080) == 0) { res &= ~0x0080u; }
            if((v & 0x8000) == 0) { res &= ~0x8000u; }
            epr[n] = res;
            UpdateIrq();
        }

        private uint Istr()
        {
            var r = istr & 0x7F00;
            for(var n = 0; n < 8; n++)
            {
                if((epr[n] & 0x8080) != 0)
                {
                    r |= 0x8000 | (uint)n | ((epr[n] & 0x8000) != 0 ? 0x10u : 0u);
                    break;
                }
            }
            return r;
        }

        private void UpdateIrq()
        {
            var events = Istr() & 0xFF00;
            lp.Set((events & cntr & 0xFF00) != 0);
            hp.Set(false);
        }

        // ---- buffer descriptors ---------------------------------------------------------------
        private int TxAddr(int ep) => pma.Word((int)btable + 8 * ep + 0) & 0x1FE;
        private int TxCount(int ep) => pma.Word((int)btable + 8 * ep + 2) & 0x3FF;
        private int RxAddr(int ep) => pma.Word((int)btable + 8 * ep + 4) & 0x1FE;
        private int RxSize(int ep)
        {
            var c = pma.Word((int)btable + 8 * ep + 6);
            var blocks = (c >> 10) & 0x1F;
            return (c & 0x8000) != 0 ? 32 * (blocks + 1) : 2 * blocks;
        }
        private void SetRxCount(int ep, int count)
        {
            var a = (int)btable + 8 * ep + 6;
            pma.SetWord(a, (ushort)((pma.Word(a) & 0xFC00) | (count & 0x3FF)));
        }

        private int StatRx(int ep) => (int)((epr[ep] >> 12) & 3);
        private int StatTx(int ep) => (int)((epr[ep] >> 4) & 3);
        private void SetStatRx(int ep, int s) { epr[ep] = (epr[ep] & ~0x3000u) | ((uint)s << 12); }
        private void SetStatTx(int ep, int s) { epr[ep] = (epr[ep] & ~0x0030u) | ((uint)s << 4); }
        private int EndpointFor(int address) { for(var n = 0; n < 8; n++) { if((epr[n] & 0xF) == address) { return n; } } return -1; }

        private const int Disabled = 0, Stall = 1, Nak = 2, Valid = 3;

        // ---- bus ------------------------------------------------------------------------------
        // D+ pulled up: PA12 in its alternate (USB) function. Read from the GPIOA registers.
        private bool PullUp => ((sysbus.ReadDoubleWord(0x48000000) >> 24) & 3) == 2;
        private bool Powered => (cntr & 0x0003) == 0;   // PDWN and FRES clear

        private void CheckAttach()
        {
            var now = HostConnected && Powered && PullUp;
            if(now && !attached)
            {
                attached = true;
                BusReset();
            }
            else if(!now && attached)
            {
                attached = false;
                control = null;
                pendingControl.Clear();
                HostForget();
                quiet = 0;
            }
        }

        private void BusReset()
        {
            // the bus reset clears the address and every endpoint; the firmware sets EP0 up again
            Array.Clear(epr, 0, epr.Length);
            daddr = 0;
            control = null;
            foreach(var q in outQueues.Values) { q.Clear(); }
            HostForget();
            istr |= 0x0400;
            UpdateIrq();
            this.Log(LogLevel.Info, "USB bus reset");
        }

        // every millisecond of virtual time
        private void Frame()
        {
            CheckAttach();
            if(!attached)
            {
                // no SOF: after 3 ms of a quiet bus, the suspend event (unplugged, as the device sees it)
                if(Powered && quiet < 3 && ++quiet == 3) { istr |= 0x0800; UpdateIrq(); }
                return;
            }
            if((cntr & 0x0008) != 0) { return; }     // suspended by the firmware
            fnr = (fnr & ~0x7FFu) | ((fnr + 1) & 0x7FF) | 0xC000;
            istr |= 0x0200;
            UpdateIrq();
            Pump();
        }

        // ---- transactions ---------------------------------------------------------------------
        // Runs whatever the host has waiting that the endpoints now accept.
        private void Pump()
        {
            if(!attached || pumping) { return; }
            pumping = true;
            try
            {
                var progress = true;
                while(progress)
                {
                    progress = false;
                    if(control != null) { progress |= StepControl(); }
                    foreach(var kv in outQueues)
                    {
                        progress |= TryOut(kv.Key, kv.Value);
                    }
                    foreach(var ep in inEndpoints)
                    {
                        progress |= TryIn(ep);
                    }
                }
            }
            finally
            {
                pumping = false;
            }
        }

        private bool DeliverSetup(byte[] setup)
        {
            var ep = EndpointFor(0);
            if(ep < 0) { return false; }
            var a = RxAddr(ep);
            for(var i = 0; i < 8; i++) { pma.SetByte(a + i, setup[i]); }
            SetRxCount(ep, 8);
            epr[ep] |= 0x0800 | 0x8000;                       // SETUP, CTR_RX
            SetStatRx(ep, Nak); SetStatTx(ep, Nak);
            epr[ep] |= 0x4040;                                 // DTOG_RX = DTOG_TX = 1
            UpdateIrq();
            return true;
        }

        // OUT to endpoint address `address`; true when taken, false when NAKed. stalled: STALL.
        private bool DeliverOut(int address, byte[] data, out bool stalled)
        {
            stalled = false;
            var ep = EndpointFor(address);
            if(ep < 0) { return false; }
            var s = StatRx(ep);
            if(s == Stall) { stalled = true; return false; }
            if(s != Valid) { return false; }
            if(address != 0)
            {
                var bit = 1 << address;
                var mine = (hostOutToggles & bit) != 0;
                hostOutToggles ^= bit;                         // acknowledged either way
                if(mine != ((epr[ep] & 0x4000) != 0))
                {
                    toggleErrors++;
                    this.Log(LogLevel.Warning, "OUT to EP{0}: wrong data toggle, dropped by the device", address);
                    return true;
                }
            }
            var size = Math.Min(data.Length, RxSize(ep));
            var a = RxAddr(ep);
            for(var i = 0; i < size; i++) { pma.SetByte(a + i, data[i]); }
            SetRxCount(ep, size);
            epr[ep] &= ~0x0800u;                               // not a SETUP
            epr[ep] |= 0x8000;                                 // CTR_RX
            SetStatRx(ep, Nak);
            epr[ep] ^= 0x4000;                                 // DTOG_RX
            UpdateIrq();
            return true;
        }

        // IN from endpoint address `address`; null when NAKed. stalled: STALL.
        private byte[] TakeIn(int address, out bool stalled)
        {
            stalled = false;
            var ep = EndpointFor(address);
            if(ep < 0) { return null; }
            var s = StatTx(ep);
            if(s == Stall) { stalled = true; return null; }
            if(s != Valid) { return null; }
            var n = TxCount(ep);
            var a = TxAddr(ep);
            var data = new byte[n];
            for(var i = 0; i < n; i++) { data[i] = pma.Byte(a + i); }
            epr[ep] |= 0x0080;                                 // CTR_TX
            SetStatTx(ep, Nak);
            epr[ep] ^= 0x0040;                                 // DTOG_TX
            UpdateIrq();
            return data;
        }

        // ---- control transfers (EP0) -----------------------------------------------------------
        private class ControlTransfer
        {
            public byte[] Setup;
            public byte[] OutData;
            public Action<byte[]> Done;             // null data = stalled
            public int Stage;                       // 0 setup, 1 data, 2 status, 3 done
            public List<byte> InData = new List<byte>();
            public int OutPos;
            public bool In => (Setup[0] & 0x80) != 0;
            public int Length => Setup[6] | (Setup[7] << 8);
            public int Request => Setup[1];
            public int RequestType => Setup[0];
            public int Value => Setup[2] | (Setup[3] << 8);
        }

        private readonly Queue<ControlTransfer> pendingControl = new Queue<ControlTransfer>();

        private void StartControl(byte[] setup, byte[] outData, Action<byte[]> done)
        {
            pendingControl.Enqueue(new ControlTransfer { Setup = setup, OutData = outData ?? new byte[0], Done = done });
            if(control == null) { control = pendingControl.Dequeue(); }
            Pump();
        }

        private bool StepControl()
        {
            var c = control;
            switch(c.Stage)
            {
            case 0:
                if(!DeliverSetup(c.Setup)) { return false; }
                c.Stage = (c.Length > 0) ? 1 : 2;
                return true;
            case 1:
                if(c.In)
                {
                    var p = TakeIn(0, out var st);
                    if(st) { FinishControl(null); return true; }
                    if(p == null) { return false; }
                    c.InData.AddRange(p);
                    if(p.Length < Ep0Size || c.InData.Count >= c.Length) { c.Stage = 2; }
                    return true;
                }
                else
                {
                    var n = Math.Min(Ep0Size, c.OutData.Length - c.OutPos);
                    var chunk = c.OutData.Skip(c.OutPos).Take(n).ToArray();
                    if(!DeliverOut(0, chunk, out var st)) { if(st) { FinishControl(null); return true; } return false; }
                    c.OutPos += n;
                    if(c.OutPos >= c.OutData.Length) { c.Stage = 2; }
                    return true;
                }
            case 2:
                if(c.In && c.Length > 0)
                {
                    // status: an empty OUT from the host
                    if(!DeliverOut(0, new byte[0], out var st)) { if(st) { FinishControl(null); return true; } return false; }
                    FinishControl(c.InData.Take(c.Length).ToArray());
                    return true;
                }
                else
                {
                    // status: an empty IN from the device
                    var p = TakeIn(0, out var st);
                    if(st) { FinishControl(null); return true; }
                    if(p == null) { return false; }
                    FinishControl(new byte[0]);
                    return true;
                }
            }
            return false;
        }

        private void FinishControl(byte[] result)
        {
            var c = control;
            control = pendingControl.Count > 0 ? pendingControl.Dequeue() : null;
            if(result != null) { Observe(c, result); }
            else { this.Log(LogLevel.Debug, "Control request 0x{0:X2}/0x{1:X2} stalled", c.RequestType, c.Request); }
            c.Done?.Invoke(result);
        }

        // what the host learns from a finished standard request
        private void Observe(ControlTransfer c, byte[] result)
        {
            if(c.RequestType == 0x80 && c.Request == 6 && (c.Value >> 8) == 2 && result.Length >= 9)
            {
                var total = result[2] | (result[3] << 8);
                if(result.Length >= total) { BuildConfiguration(result); }
            }
            if(c.RequestType == 0x00 && c.Request == 9)
            {
                USBCore.SelectedConfiguration = c.Value == 0 ? null : configuration;
                configured = c.Value != 0;
                hostInToggles = hostOutToggles = 0;
                this.Log(LogLevel.Info, "USB configuration {0} selected", c.Value);
            }
            if(c.RequestType == 0x02 && c.Request == 1 && c.Value == 0)   // Clear Halt: DATA0 next
            {
                var address = c.Setup[4];
                if((address & 0x80) != 0) { hostInToggles &= ~(1 << (address & 0xF)); } else { hostOutToggles &= ~(1 << (address & 0xF)); }
            }
        }

        private int Ep0Size => 64;

        // ---- configuration from the firmware's descriptor ----------------------------------------
        private void BuildConfiguration(byte[] d)
        {
            if(configurationBytes != null && configurationBytes.SequenceEqual(d)) { return; }
            configurationBytes = d.ToArray();
            configuration = new USBConfiguration(this, d[5], null, false, false, 0);
            inEndpoints.Clear();
            outQueues.Clear();
            USBInterface iface = null;
            var i = 0;
            while(i + 1 < d.Length && d[i] > 0)
            {
                var len = d[i]; var type = d[i + 1];
                if(type == 4)
                {
                    iface = new USBInterface(this, d[i + 2], (USBClassCode)d[i + 5], d[i + 6], d[i + 7]);
                    configuration.WithInterface(iface);
                }
                else if(type == 5 && iface != null)
                {
                    var address = d[i + 2]; var attr = d[i + 3] & 3; var mps = (short)(d[i + 4] | (d[i + 5] << 8)); var interval = d[i + 6];
                    var dir = (address & 0x80) != 0 ? Direction.DeviceToHost : Direction.HostToDevice;
                    var num = (byte)(address & 0xF);
                    iface.WithEndpoint(dir, (EndpointTransferType)attr, mps, interval, out var ep, num);
                    if(dir == Direction.DeviceToHost)
                    {
                        inEndpoints.Add(num);
                        renodeIn[num] = ep;
                    }
                    else
                    {
                        var q = new Queue<byte[]>();
                        outQueues[num] = q;
                        var max = mps;
                        ep.DeviceGotWriteFromHost += data => machine.LocalTimeSource.ExecuteInNearestSyncedState(_ => { QueueOut(num, data, max); Pump(); });
                    }
                }
                i += len;
            }
            this.Log(LogLevel.Info, "USB configuration from the firmware: IN {0}, OUT {1}", string.Join(",", inEndpoints), string.Join(",", outQueues.Keys));
        }

        private void QueueOut(int num, byte[] data, int max)
        {
            if(!outQueues.TryGetValue(num, out var q)) { return; }
            for(var off = 0; off < data.Length; off += max)
            {
                q.Enqueue(data.Skip(off).Take(max).ToArray());
            }
        }

        private bool TryOut(int num, Queue<byte[]> q)
        {
            if(!configured || q.Count == 0) { return false; }
            if(DeliverOut(num, q.Peek(), out var stalled)) { q.Dequeue(); return true; }
            if(stalled) { this.Log(LogLevel.Debug, "OUT to EP{0} stalled", num); }
            return false;
        }

        private bool TryIn(int num)
        {
            if(!configured || (num == storageIn && storagePaused)) { return false; }
            var n = EndpointFor(num);
            var toggle = n >= 0 && (epr[n] & 0x0040) != 0;
            var p = TakeIn(num, out var stalled);
            if(p == null) { return false; }
            if(toggle != ((hostInToggles & (1 << num)) != 0))
            {
                toggleErrors++;
                this.Log(LogLevel.Warning, "IN from EP{0}: wrong data toggle, dropped by the host as a packet it already has", num);
                return true;
            }
            hostInToggles ^= 1 << num;
            if(num == storageIn) { StorageIn(p); }
            if(renodeIn.TryGetValue(num, out var ep)) { ep.EnqueuePacket(p); }
            if(num == hostSerialIn) { foreach(var b in p) { hostSerialText.Append((char)b); } }
            return true;
        }

        // ---- USB/IP: control requests from the PC ----------------------------------------------
        private void HandleHostSetup(SetupPacket packet, byte[] additionalData, Action<byte[]> done)
        {
            var setup = new byte[8];
            setup[0] = (byte)(((byte)packet.Direction << 7) | ((byte)packet.Type << 5) | (byte)packet.Recipient);
            setup[1] = packet.Request;
            setup[2] = (byte)packet.Value; setup[3] = (byte)(packet.Value >> 8);
            setup[4] = (byte)packet.Index; setup[5] = (byte)(packet.Index >> 8);
            setup[6] = (byte)packet.Count; setup[7] = (byte)(packet.Count >> 8);
            machine.LocalTimeSource.ExecuteInNearestSyncedState(_ => StartControl(setup, additionalData, done));
        }

        private class Connection : IUSBConnection
        {
            public Connection(STM32F3_USB parent) { this.parent = parent; }
            public IUSBPipeSetup ConnectEndpointSetup(byte endpoint) => endpoint == 0 ? parent.controlPipe : null;
            public IUSBPipeRead ConnectEndpointRead(byte endpoint) =>
                endpoint == 0 ? parent.controlPipe : parent.USBCore.GetEndpoint(endpoint, Direction.DeviceToHost);
            public IUSBPipeWrite ConnectEndpointWrite(byte endpoint) =>
                endpoint == 0 ? parent.controlPipe : parent.USBCore.GetEndpoint(endpoint, Direction.HostToDevice);
            public void Dispose() { }
            private readonly STM32F3_USB parent;
        }

        // EP0 as Renode's USB hosts see it. They go packet by packet; the request runs as a whole in
        // StepControl, its status stage too, so here the host's packets wait (NAK) for the end of it.
        private class ControlPipe : IUSBPipeSetup
        {
            public ControlPipe(STM32F3_USB parent) { this.parent = parent; }

            public event Action NewPacket;
            public event Action SpaceAvailable;

            public void SetupPacketWriteRaw(SetupPacket packet)
            {
                lock(sync)
                {
                    request++;
                    setup = packet;
                    outData.Clear();
                    toHost.Clear();
                    state = State.Running;
                    if(packet.Direction == Direction.HostToDevice && packet.Count > 0) { state = State.OutData; return; }
                }
                Start(null);
            }

            public RequestResult TryWritePacketRaw(byte[] data)
            {
                byte[] all;
                lock(sync)
                {
                    if(state != State.OutData) { return Result(); }      // the status stage of an IN request
                    outData.AddRange(data);
                    if(outData.Count < setup.Count && data.Length >= parent.Ep0Size) { return RequestResult.Ack; }
                    state = State.Running;
                    all = outData.ToArray();
                }
                Start(all);
                return RequestResult.Ack;
            }

            public RequestResult TryReadPacketRaw(out byte[] data)
            {
                lock(sync)
                {
                    data = null;
                    var result = Result();
                    if(result == RequestResult.Ack) { data = toHost.Count > 0 ? toHost.Dequeue() : new byte[0]; }
                    return result;
                }
            }

            private RequestResult Result() =>
                state == State.Done ? RequestResult.Ack : state == State.Stalled ? RequestResult.Stall : RequestResult.Nak;

            private void Start(byte[] data)
            {
                var mine = request;
                parent.HandleHostSetup(setup, data, r =>
                {
                    lock(sync)
                    {
                        if(mine != request) { return; }                   // the host has begun another one
                        for(var at = 0; r != null && at < r.Length; at += parent.Ep0Size)
                        {
                            toHost.Enqueue(r.Skip(at).Take(parent.Ep0Size).ToArray());
                        }
                        state = r == null ? State.Stalled : State.Done;
                    }
                    NewPacket?.Invoke();
                    SpaceAvailable?.Invoke();
                });
            }

            private enum State { Idle, OutData, Running, Done, Stalled }

            private readonly STM32F3_USB parent;
            private readonly object sync = new object();
            private readonly List<byte> outData = new List<byte>();
            private readonly Queue<byte[]> toHost = new Queue<byte[]>();
            private SetupPacket setup;
            private State state;
            private int request;
        }

        // ---- built-in host -----------------------------------------------------------------------
        // Enumerates like a PC: device descriptor, address 7, configuration descriptor, configuration 1,
        // then for a CDC interface its line coding (115200 8N1) and DTR + RTS. HostStatus tells how far.
        public void HostEnumerate()
        {
            hostLog.Clear();
            hostSerialIn = hostSerialOut = storageIn = storageOut = -1;
            StartControl(Setup(0x80, 6, 0x0100, 0, 18), null, r => HostNote("device descriptor", r));
            StartControl(Setup(0x00, 5, 7, 0, 0), null, r => HostNote("set address", r));
            StartControl(Setup(0x80, 6, 0x0200, 0, 9), null, r => HostNote("configuration (head)", r));
            StartControl(Setup(0x80, 6, 0x0200, 0, 255), null, r =>
            {
                HostNote("configuration", r);
                if(r == null) { return; }
                FindSerialEndpoints(r);
                StartControl(Setup(0x00, 9, 1, 0, 0), null, r2 =>
                {
                    HostNote("set configuration", r2);
                    if(storageIn >= 0)
                    {
                        StartControl(Setup(0xA1, 0xFE, 0, 0, 1), null, r3 => HostNote("get max LUN", r3));
                        StorageNext();
                        return;
                    }
                    var line = new byte[] { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };
                    StartControl(Setup(0x21, 0x20, 0, (ushort)hostSerialInterface, 7), line, r3 => HostNote("set line coding", r3));
                    StartControl(Setup(0x21, 0x22, 3, (ushort)hostSerialInterface, 0), null, r4 => HostNote("set control line state", r4));
                });
            });
        }

        public string HostStatus => string.Join("; ", hostLog) + (attached ? "" : " (not attached)");

        public void HostSerialWrite(string text)
        {
            var bytes = Encoding.ASCII.GetBytes(text.Replace("\\r", "\r").Replace("\\n", "\n"));
            if(hostSerialOut < 0) { this.Log(LogLevel.Warning, "No serial OUT endpoint: run HostEnumerate first"); return; }
            QueueOut(hostSerialOut, bytes, 64);
            Pump();
        }

        public string HostSerialRead()
        {
            var t = hostSerialText.ToString();
            hostSerialText.Clear();
            return t.Replace("\r", "");
        }

        // drops what the shell has sent so far, printing nothing (for scripted checks)
        public void HostSerialDiscard() { hostSerialText.Clear(); }

        // the same on one line ("|" for each line break), for checks that read one value per line
        public string HostSerialReadLine() => HostSerialRead().TrimEnd('\n').Replace("\n", " | ");

        private void FindSerialEndpoints(byte[] d)
        {
            var i = 0; var cls = -1; var ifn = -1;
            while(i + 1 < d.Length && d[i] > 0)
            {
                if(d[i + 1] == 4) { ifn = d[i + 2]; cls = d[i + 5]; if(cls == 2) { hostSerialInterface = ifn; } }
                if(d[i + 1] == 5 && cls == 0x0A)
                {
                    var a = d[i + 2];
                    if((a & 0x80) != 0) { hostSerialIn = a & 0xF; } else { hostSerialOut = a & 0xF; }
                }
                if(d[i + 1] == 5 && cls == 0x08)
                {
                    var a = d[i + 2];
                    if((a & 0x80) != 0) { storageIn = a & 0xF; } else { storageOut = a & 0xF; }
                }
                i += d[i];
            }
        }

        // the cable or the bus state is new: nothing is configured, no transfer is under way
        private void HostForget()
        {
            configured = false;
            hostInToggles = hostOutToggles = 0;
            storageQueue.Clear();
            storage = null;
            storagePaused = false;
        }

        // ---- built-in host: mass storage ---------------------------------------------------------
        private class StorageCommand
        {
            public string Name;
            public byte[] Cb;
            public byte[] Out;                       // data to the device, or null
            public int Want;                         // bytes asked from the device
            public Action<List<byte>> Done;          // the data, when the command passed
            public int CutAfter = -1;                // reset after this many IN packets
            public int CutDelay;                     // ... and this many microseconds
            public uint Tag;
            public List<byte> In = new List<byte>();
            public bool DataOver;
            public int Packets;
        }

        public void HostStorageInquiry() => Storage(new StorageCommand { Name = "inquiry", Cb = new byte[] { 0x12, 0, 0, 0, 36, 0 }, Want = 36,
            Done = d => StorageNote("\"" + Encoding.ASCII.GetString(d.ToArray(), 8, 24).TrimEnd() + "\"") });

        public void HostStorageReady() => Storage(new StorageCommand { Name = "ready", Cb = new byte[6] });

        public void HostStorageCapacity() => Storage(new StorageCommand { Name = "capacity", Cb = new byte[] { 0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0 }, Want = 8,
            Done = d => StorageNote($"{((uint)d[0] << 24 | (uint)d[1] << 16 | (uint)d[2] << 8 | d[3]) + 1} sectors") });

        public void HostStorageEject() => Storage(new StorageCommand { Name = "eject", Cb = new byte[] { 0x1B, 0, 0, 0, 2, 0 } });

        // count sectors from lba on, compared with the same place of an image file
        public void HostStorageCompare(uint lba, int count, string image)
        {
            StorageReadParts(lba, count, (at, d) =>
            {
                using(var f = File.OpenRead(image))
                {
                    var want = new byte[d.Count];
                    f.Seek(at * 512L, SeekOrigin.Begin);
                    var got = 0; int n;
                    while(got < want.Length && (n = f.Read(want, got, want.Length - got)) > 0) { got += n; }
                    if(!want.SequenceEqual(d)) { storageDiffer++; StorageNote($"sectors from {at} differ"); }
                }
            });
        }

        public void HostStorageWrite(uint lba, string path) => StorageWriteParts(lba, File.ReadAllBytes(path));

        // A PC changes files on the card: the sectors that differ between two images of it. Then they
        // are read back and compared.
        public string HostStorageWriteChanges(string before, string after)
        {
            const int Part = 16;
            var changed = new List<uint>();
            using(var a = File.OpenRead(before)) using(var b = File.OpenRead(after))
            {
                var x = new byte[Part * 512]; var y = new byte[Part * 512];
                for(uint lba = 0; ; lba += Part)
                {
                    var n = b.Read(y, 0, y.Length);
                    if(n <= 0) { break; }
                    a.Read(x, 0, x.Length);
                    if(!x.SequenceEqual(y)) { StorageWriteParts(lba, y.Take(n).ToArray()); changed.Add(lba); }
                }
            }
            foreach(var lba in changed) { HostStorageCompare(lba, Part, after); }
            return $"{changed.Count} parts of {Part} sectors";
        }

        // READ (10) of count sectors, cut by the host after `packets` IN packets; then, `microseconds`
        // later (0: at once), the reset recovery. After 8 packets the device reads the next sector from
        // its card: a short delay puts the reset inside that.
        public void HostStorageReadCut(uint lba, int count, int packets, int microseconds = 0) =>
            Storage(new StorageCommand { Name = "read (cut)", Cb = Rw(0x28, lba, count), Want = count * 512, CutAfter = packets, CutDelay = microseconds });

        // A reset at a chosen place in the firmware: call HostStorageResetHere from a CPU hook there; the
        // calls count down from what HostStorageResetAfter set, and the last one resets
        public void HostStorageResetAfter(int calls) { resetCalls = calls; }
        public void HostStorageResetHere() { if(resetCalls > 0 && storage != null && --resetCalls == 0) { StorageReset(0); } }

        public string HostStorageStatus => $"{storagePassed} passed, {storageFailed} failed, {storageResets} resets, {storageDiffer} differ, " +
            $"{toggleErrors} toggle errors{(storage != null ? ", waiting in " + storage.Name : "")}{(storageLog.Count > 0 ? ": " + string.Join("; ", storageLog) : "")}";

        public void HostStorageClear() { storageLog.Clear(); storagePassed = storageFailed = storageResets = storageDiffer = toggleErrors = 0; }

        private static byte[] Rw(byte op, uint lba, int count) =>
            new byte[] { op, 0, (byte)(lba >> 24), (byte)(lba >> 16), (byte)(lba >> 8), (byte)lba, 0, (byte)(count >> 8), (byte)count, 0 };

        private void StorageReadParts(uint lba, int count, Action<uint, List<byte>> done)
        {
            for(var i = 0; i < count; i += 64)
            {
                var n = Math.Min(64, count - i); var at = lba + (uint)i;
                Storage(new StorageCommand { Name = "read", Cb = Rw(0x28, at, n), Want = n * 512, Done = d => done(at, d) });
            }
        }

        private void StorageWriteParts(uint lba, byte[] data)
        {
            Array.Resize(ref data, (data.Length + 511) / 512 * 512);
            for(var i = 0; i < data.Length; i += 64 * 512)
            {
                var part = data.Skip(i).Take(64 * 512).ToArray();
                Storage(new StorageCommand { Name = "write", Cb = Rw(0x2A, lba + (uint)(i / 512), part.Length / 512), Out = part });
            }
        }

        private void Storage(StorageCommand c)
        {
            storageQueue.Enqueue(c);
            StorageNext();
        }

        private void StorageNext()
        {
            if(storage != null || storagePaused || !configured || storageOut < 0 || storageQueue.Count == 0) { return; }
            var c = storage = storageQueue.Dequeue();
            c.Tag = ++storageTag;
            var length = c.Out != null ? c.Out.Length : c.Want;
            var cbw = new byte[31];
            BitConverter.GetBytes(0x43425355u).CopyTo(cbw, 0);
            BitConverter.GetBytes(c.Tag).CopyTo(cbw, 4);
            BitConverter.GetBytes(length).CopyTo(cbw, 8);
            cbw[12] = (byte)(c.Want > 0 ? 0x80 : 0);
            cbw[14] = (byte)c.Cb.Length;
            c.Cb.CopyTo(cbw, 15);
            c.DataOver = c.Want == 0;
            QueueOut(storageOut, cbw, 64);
            if(c.Out != null) { QueueOut(storageOut, c.Out, 64); }
            Pump();
        }

        private void StorageIn(byte[] p)
        {
            var c = storage;
            if(c == null) { storageFailed++; StorageNote($"{p.Length} bytes nobody asked for"); return; }
            c.Packets++;
            if(!c.DataOver)
            {
                c.In.AddRange(p);
                c.DataOver = p.Length < 64 || c.In.Count >= c.Want;
                if(c.Packets == c.CutAfter) { StorageReset(c.CutDelay); }
                return;
            }
            storage = null;
            if(p.Length != 13 || BitConverter.ToUInt32(p, 0) != 0x53425355u || BitConverter.ToUInt32(p, 4) != c.Tag)
            {
                storageFailed++;
                StorageNote($"{c.Name}: not its CSW ({p.Length} bytes)");
            }
            else if(p[12] != 0) { storageFailed++; StorageNote($"{c.Name}: failed ({p[12]})"); }
            else { storagePassed++; c.Done?.Invoke(c.In); }
            StorageNext();
        }

        // Bulk-Only Transport 5.3.4: Bulk-Only Mass Storage Reset, Clear Halt IN, Clear Halt OUT
        private void StorageReset(int microseconds)
        {
            storage = null;
            storagePaused = true;                    // the host takes nothing more of that command
            outQueues[storageOut].Clear();
            if(microseconds > 0) { machine.ScheduleAction(TimeInterval.FromMicroseconds((ulong)microseconds), _ => StorageResetNow()); }
            else { StorageResetNow(); }
        }

        private void StorageResetNow()
        {
            StartControl(Setup(0x21, 0xFF, 0, 0, 0), null, r =>
            {
                if(r == null) { StorageNote("reset: STALL"); }
                StartControl(Setup(0x02, 1, 0, (ushort)(0x80 | storageIn), 0), null, r2 =>
                    StartControl(Setup(0x02, 1, 0, (ushort)storageOut, 0), null, r3 =>
                    {
                        if(r2 == null || r3 == null) { StorageNote("clear halt: STALL"); }
                        storageResets++;
                        storagePaused = false;
                        StorageNext();
                    }));
            });
        }

        private void StorageNote(string s) { if(storageLog.Count < 12) { storageLog.Add(s); } }

        private void HostNote(string what, byte[] r)
        {
            hostLog.Add(r == null ? what + ": STALL" : $"{what}: ok ({r.Length} bytes)");
        }

        private static byte[] Setup(byte type, byte request, ushort value, ushort index, ushort length)
        {
            return new[] { type, request, (byte)value, (byte)(value >> 8), (byte)index, (byte)(index >> 8), (byte)length, (byte)(length >> 8) };
        }

        private readonly IMachine machine;
        private readonly STM32F3_USBPma pma;
        private readonly IBusController sysbus;
        private readonly GPIO lp, hp;
        private readonly IManagedThread sof;
        private readonly ControlPipe controlPipe;
        private readonly uint[] epr = new uint[8];
        private uint cntr, istr, fnr, daddr, btable;
        private bool attached, pumping, configured;
        private int quiet = 3;
        private ControlTransfer control;
        private USBConfiguration configuration;
        private byte[] configurationBytes;
        private readonly List<int> inEndpoints = new List<int>();
        private readonly Dictionary<int, Queue<byte[]>> outQueues = new Dictionary<int, Queue<byte[]>>();
        private readonly Dictionary<int, USBEndpoint> renodeIn = new Dictionary<int, USBEndpoint>();
        private readonly List<string> hostLog = new List<string>();
        private readonly StringBuilder hostSerialText = new StringBuilder();
        private readonly Queue<StorageCommand> storageQueue = new Queue<StorageCommand>();
        private readonly List<string> storageLog = new List<string>();
        private StorageCommand storage;
        private uint storageTag = 0x4000;
        private bool storagePaused;
        private int resetCalls;
        private int storageIn = -1, storageOut = -1, storagePassed, storageFailed, storageResets, storageDiffer;
        private int hostInToggles, hostOutToggles, toggleErrors;
        private int hostSerialIn = -1, hostSerialOut = -1, hostSerialInterface = 0;
    }
}
