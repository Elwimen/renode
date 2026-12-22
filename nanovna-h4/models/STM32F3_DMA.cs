// NanoVNA-H4 Renode model. GPLv3 or later (nanovna-h4/LICENSE); uses the Renode API (MIT).
//
// STM32F303 DMA controller, channel type (RM0316 section 13). Seven channels on DMA1.
//
//  * ISR / IFCR: GIFx, TCIFx, HTIFx, TEIFx per channel (bit 4*(x-1) + 0..3).
//  * CCRx: EN, TCIE, HTIE, TEIE, DIR, CIRC, PINC, MINC, PSIZE, MSIZE, PL, MEM2MEM. CNDTRx counts
//    down as items move; CPARx / CMARx. In circular mode CNDTR and the addresses reload.
//  * Requests: GPIO input n (0..6) is the request line of channel n+1, a level, as the
//    peripherals drive it. While the line is high, the channel is enabled and CNDTR > 0, one item
//    moves at a time and the line is looked at again, so a peripheral that drops its request
//    after one item (an SPI receive FIFO, an I2S sample) gets one item per request. MEM2MEM
//    channels run to completion when enabled.
//  * Item size: read PSIZE / MSIZE bits from the source, written as the destination's size
//    (zero-extended or truncated, as RM0316 table 79 for the aligned cases).
//  * Interrupt output n follows (TCIF & TCIE) | (HTIF & HTIE) | (TEIF & TEIE) of channel n+1.
//
using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.DMA
{
    public class STM32F3_DMA : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INumberedGPIOOutput
    {
        public STM32F3_DMA(IMachine machine, int numberOfChannels = 7)
        {
            sysbus = machine.GetSystemBus(this);
            channels = new Channel[numberOfChannels];
            var conns = new Dictionary<int, IGPIO>();
            for(var i = 0; i < numberOfChannels; i++)
            {
                channels[i] = new Channel(this, i);
                conns[i] = channels[i].IRQ;
            }
            Connections = conns;
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public long Size => 0x400;

        public void Reset()
        {
            foreach(var c in channels) { c.Reset(); }
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset == 0x00)
            {
                uint isr = 0;
                for(var i = 0; i < channels.Length; i++) { isr |= channels[i].Flags << (4 * i); }
                return isr;
            }
            if(offset == 0x04) { return 0; }
            var ch = ChannelFor(offset, out var reg);
            return ch == null ? 0u : ch.Read(reg);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0x00) { return; }   // ISR is read only
            if(offset == 0x04)
            {
                for(var i = 0; i < channels.Length; i++) { channels[i].ClearFlags((value >> (4 * i)) & 0xF); }
                return;
            }
            var ch = ChannelFor(offset, out var reg);
            ch?.Write(reg, value);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= channels.Length) { return; }
            channels[number].Request(value);
        }

        private Channel ChannelFor(long offset, out int reg)
        {
            reg = 0;
            if(offset < 0x08) { return null; }
            var idx = (int)((offset - 0x08) / 0x14);
            reg = (int)((offset - 0x08) % 0x14);
            if(idx >= channels.Length || reg > 0x0C) { this.Log(LogLevel.Warning, "Access to 0x{0:X}", offset); return null; }
            return channels[idx];
        }

        private readonly IBusController sysbus;
        private readonly Channel[] channels;

        private sealed class Channel
        {
            public Channel(STM32F3_DMA parent, int index)
            {
                this.parent = parent;
                this.index = index;
                IRQ = new GPIO();
            }

            public GPIO IRQ { get; }

            public uint Flags => (tc || ht || te ? 1u : 0u) | (tc ? 2u : 0u) | (ht ? 4u : 0u) | (te ? 8u : 0u);

            public void Reset()
            {
                ccr = 0; cndtr = 0; cpar = 0; cmar = 0; tc = ht = te = false; request = false;
                UpdateIrq();
            }

            public uint Read(int reg)
            {
                switch(reg)
                {
                case 0x00: return ccr;
                case 0x04: return cndtr;
                case 0x08: return cpar;
                case 0x0C: return cmar;
                }
                return 0;
            }

            public void Write(int reg, uint value)
            {
                switch(reg)
                {
                case 0x00:
                    var wasEnabled = Enabled;
                    ccr = value & 0x7FFF;
                    if(Enabled && !wasEnabled)
                    {
                        // the channel latches its start values when it is enabled
                        reloadCount = cndtr; curPar = cpar; curMar = cmar;
                        Service();
                    }
                    UpdateIrq();
                    break;
                case 0x04:
                    if(Enabled) { return; }   // read only while the channel is enabled
                    cndtr = value & 0xFFFF;
                    break;
                case 0x08:
                    if(Enabled) { return; }
                    cpar = value;
                    break;
                case 0x0C:
                    if(Enabled) { return; }
                    cmar = value;
                    break;
                }
            }

            public void ClearFlags(uint bits)
            {
                if((bits & 1) != 0) { tc = ht = te = false; }
                if((bits & 2) != 0) { tc = false; }
                if((bits & 4) != 0) { ht = false; }
                if((bits & 8) != 0) { te = false; }
                UpdateIrq();
            }

            public void Request(bool level)
            {
                request = level;
                if(level) { Service(); }
            }

            private bool Enabled => (ccr & 1) != 0;
            private bool Mem2Mem => (ccr & (1u << 14)) != 0;
            private bool Circular => (ccr & (1u << 5)) != 0;
            private bool FromMemory => (ccr & (1u << 4)) != 0;
            private bool Pinc => (ccr & (1u << 6)) != 0;
            private bool Minc => (ccr & (1u << 7)) != 0;
            private int Psize => 1 << (int)((ccr >> 8) & 3);
            private int Msize => 1 << (int)((ccr >> 10) & 3);

            private void Service()
            {
                if(busy) { return; }   // the running loop looks at the request line again
                busy = true;
                try
                {
                    while(Enabled && cndtr > 0 && (request || Mem2Mem))
                    {
                        MoveOne();
                    }
                }
                finally
                {
                    busy = false;
                }
            }

            private void MoveOne()
            {
                var srcAddr = FromMemory ? curMar : curPar;
                var dstAddr = FromMemory ? curPar : curMar;
                var srcSize = FromMemory ? Msize : Psize;
                var dstSize = FromMemory ? Psize : Msize;
                ulong data = ReadItem(srcAddr, srcSize);
                WriteItem(dstAddr, dstSize, data);
                if(Pinc) { curPar += (uint)Psize; }
                if(Minc) { curMar += (uint)Msize; }
                cndtr--;
                if(reloadCount >= 2 && cndtr == reloadCount / 2) { ht = true; }
                if(cndtr == 0)
                {
                    tc = true;
                    if(Circular && !Mem2Mem)
                    {
                        cndtr = reloadCount; curPar = cpar; curMar = cmar;
                    }
                }
                UpdateIrq();
            }

            private ulong ReadItem(uint addr, int size)
            {
                switch(size)
                {
                case 1: return parent.sysbus.ReadByte(addr);
                case 2: return parent.sysbus.ReadWord(addr);
                default: return parent.sysbus.ReadDoubleWord(addr);
                }
            }

            private void WriteItem(uint addr, int size, ulong data)
            {
                switch(size)
                {
                case 1: parent.sysbus.WriteByte(addr, (byte)data); break;
                case 2: parent.sysbus.WriteWord(addr, (ushort)data); break;
                default: parent.sysbus.WriteDoubleWord(addr, (uint)data); break;
                }
            }

            private void UpdateIrq()
            {
                var on = (tc && (ccr & 2) != 0) || (ht && (ccr & 4) != 0) || (te && (ccr & 8) != 0);
                IRQ.Set(on);
            }

            private readonly STM32F3_DMA parent;
            private readonly int index;
            private uint ccr, cndtr, cpar, cmar, reloadCount, curPar, curMar;
            private bool tc, ht, te, request, busy;
        }
    }
}
