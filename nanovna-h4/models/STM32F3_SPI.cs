// NanoVNA-H4 Renode model. GPLv3 or later (nanovna-h4/LICENSE); uses the Renode API (MIT).
//
// STM32F303 SPI / I2S (RM0316 section 30). Master SPI as the firmware uses it, plus I2S slave
// receive for SPI2.
//
//  * CR1, CR2 (DS, FRXTH, RXDMAEN, TXDMAEN, RXNEIE, TXEIE, ERRIE), SR (RXNE, TXE, CHSIDE, OVR,
//    BSY, FRLVL, FTLVL), DR, CRCPR, I2SCFGR, I2SPR.
//  * SPI master: a frame written to DR goes out at once to the attached device (one, or a bus
//    of devices that select themselves by their chip-select pins) and the byte it returns goes
//    into the 32-bit receive FIFO. The transmit side is therefore always empty: TXE = 1, BSY = 0.
//    Frames of up to 8 bits use data packing: a 16-bit write to DR sends two frames, a 16-bit
//    read takes two bytes. RXNE follows FRXTH (1 byte or 2 bytes in the FIFO). A full FIFO drops
//    the byte and sets OVR, as the chip does; reading DR then SR clears OVR.
//  * DMA: output 0 is the receive request (RXDMAEN and RXNE), output 1 the transmit request
//    (TXDMAEN and TXE, so constantly high while enabled). Output 2 is the interrupt.
//  * I2S slave receive (I2SCFGR.I2SMOD = 1, I2SCFG = 01, I2SE = 1): ReceiveI2S(word) puts one
//    16-bit word into the receive buffer, as the external clock master (the codec) would.
//
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.SPI
{
    public class STM32F3_SPI : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize, INumberedGPIOOutput
    {
        public STM32F3_SPI(IMachine machine) : base(machine)
        {
            rxDma = new GPIO(); txDma = new GPIO(); irq = new GPIO();
            Connections = new Dictionary<int, IGPIO> { { 0, rxDma }, { 1, txDma }, { 2, irq } };
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public long Size => 0x400;

        public override void Reset()
        {
            cr1 = 0; cr2 = 0x0700; i2scfgr = 0; i2spr = 2; crcpr = 7; ovr = false; chside = false;
            rx.Clear();
            Update();
        }

        // ---- bus access ---------------------------------------------------------------------
        public uint ReadDoubleWord(long offset) => Read(offset, 4);
        public ushort ReadWord(long offset) => (ushort)Read(offset, 2);
        public byte ReadByte(long offset) => (byte)Read(offset, 1);
        public void WriteDoubleWord(long offset, uint value) => Write(offset, value, 4);
        public void WriteWord(long offset, ushort value) => Write(offset, value, 2);
        public void WriteByte(long offset, byte value) => Write(offset, value, 1);

        // ---- I2S input (from the codec model) -------------------------------------------------
        public void ReceiveI2S(ushort word, bool rightChannel)
        {
            if(!I2SReceiving) { return; }
            if(rx.Count + 2 > FifoBytes) { ovr = true; Update(); return; }
            rx.Enqueue((byte)word); rx.Enqueue((byte)(word >> 8));
            chside = rightChannel;
            Update();
        }

        public bool I2SReceiving => (i2scfgr & (1u << 11)) != 0 && (i2scfgr & (1u << 10)) != 0 && ((i2scfgr >> 8) & 3) == 1;

        // ---- registers ----------------------------------------------------------------------
        private uint Read(long offset, int width)
        {
            switch(offset)
            {
            case 0x00: return cr1;
            case 0x04: return cr2;
            case 0x08:
            {
                var sr = Status;
                // reading SR after a DR read clears OVR (RM0316 30.5.10)
                if(ovrClearArmed) { ovr = false; ovrClearArmed = false; Update(); }
                return sr;
            }
            case 0x0C:
            {
                var bytes = (I2SMode || DataBits > 8 || width >= 2) ? 2 : 1;
                var v = Pop(bytes);
                if(ovr) { ovrClearArmed = true; }
                Update();
                return v;
            }
            case 0x10: return crcpr;
            case 0x14: return 0;
            case 0x18: return 0;
            case 0x1C: return i2scfgr;
            case 0x20: return i2spr;
            }
            this.Log(LogLevel.Warning, "Read from 0x{0:X}", offset);
            return 0;
        }

        private void Write(long offset, uint value, int width)
        {
            switch(offset)
            {
            case 0x00: cr1 = value & 0xFFFF; Update(); return;
            case 0x04: cr2 = value & 0x7FFF; if(((cr2 >> 8) & 0xF) < 3) { cr2 |= 0x0700; } Update(); return;
            case 0x08: if((value & (1u << 4)) == 0) { /* CRCERR write-zero-to-clear */ } return;
            case 0x0C:
                if(I2SMode) { return; }   // slave receive only
                if(!Enabled) { this.Log(LogLevel.Debug, "DR write while SPE = 0"); return; }
                if(DataBits <= 8)
                {
                    SendFrame((byte)value);
                    if(width >= 2) { SendFrame((byte)(value >> 8)); }   // data packing
                }
                else
                {
                    // 9..16 bit frames: the attached devices are byte oriented, MSB first
                    SendFrame((byte)(value >> 8)); SendFrame((byte)value);
                }
                Update();
                return;
            case 0x10: crcpr = value & 0xFFFF; return;
            case 0x1C: i2scfgr = value & 0x0FBF; if(!I2SReceiving) { rx.Clear(); } Update(); return;
            case 0x20: i2spr = value & 0x03FF; return;
            }
            this.Log(LogLevel.Warning, "Write 0x{0:X} to 0x{1:X}", value, offset);
        }

        private void SendFrame(byte b)
        {
            var reply = RegisteredPeripheral != null ? RegisteredPeripheral.Transmit(b) : (byte)0xFF;
            if(rx.Count >= FifoBytes) { ovr = true; return; }
            rx.Enqueue(reply);
        }

        private uint Pop(int bytes)
        {
            uint v = 0;
            for(var i = 0; i < bytes && rx.Count > 0; i++) { v |= (uint)rx.Dequeue() << (8 * i); }
            return v;
        }

        private uint Status
        {
            get
            {
                uint sr = 0;
                if(Rxne) { sr |= 1; }
                sr |= 2;                                  // TXE: transmit FIFO always drained
                if(chside) { sr |= 4; }
                if(ovr) { sr |= 1u << 6; }
                var lvl = rx.Count >= 4 ? 3u : (uint)(rx.Count >= 3 ? 2 : (rx.Count >= 1 ? 1 : 0));
                if(rx.Count == 2) { lvl = 2; }
                sr |= lvl << 9;                           // FRLVL; FTLVL = 0; BSY = 0
                return sr;
            }
        }

        private bool Rxne
        {
            get
            {
                if(I2SMode) { return rx.Count >= 2; }
                var frxth = (cr2 & (1u << 12)) != 0;
                return DataBits <= 8 && frxth ? rx.Count >= 1 : rx.Count >= 2;
            }
        }

        private void Update()
        {
            var on = I2SMode ? I2SReceiving : Enabled;
            rxDma.Set(on && (cr2 & 1) != 0 && Rxne);
            txDma.Set(on && !I2SMode && (cr2 & 2) != 0);
            var it = ((cr2 & (1u << 6)) != 0 && Rxne) || ((cr2 & (1u << 7)) != 0 && !I2SMode && Enabled) || ((cr2 & (1u << 5)) != 0 && ovr);
            irq.Set(it);
        }

        public override void Register(ISPIPeripheral peripheral, NullRegistrationPoint registrationPoint)
        {
            base.Register(peripheral, registrationPoint);
        }

        private bool Enabled => (cr1 & (1u << 6)) != 0;
        private bool I2SMode => (i2scfgr & (1u << 11)) != 0;
        private int DataBits => (int)((cr2 >> 8) & 0xF) + 1;

        private readonly GPIO rxDma, txDma, irq;
        private readonly Queue<byte> rx = new Queue<byte>();
        private uint cr1, cr2, i2scfgr, i2spr, crcpr;
        private bool ovr, ovrClearArmed, chside;
        private const int FifoBytes = 4;
    }
}
