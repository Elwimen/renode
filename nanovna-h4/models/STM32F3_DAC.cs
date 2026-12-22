// NanoVNA-H4 Renode model. GPLv3 or later (nanovna-h4/LICENSE); uses the Renode API (MIT).
//
// STM32F303 DAC1, two 12-bit channels (RM0316 section 14). CR (EN, BOFF, TEN, TSEL, WAVE, MAMP,
// DMAEN for each channel), SWTRIGR, the data holding registers (12-bit right and left aligned,
// 8-bit, dual), DOR1, DOR2, SR. With its trigger off (TEN = 0) a channel's DOR takes the data
// holding register at once; with it on, a software trigger (SWTRIGR) moves it. Hardware triggers
// and the noise / triangle generators are not used by the firmware and are not modelled.
// Output n is VDDA * DORn / 4095 while the channel is enabled. On the H4, channel 2 (PA5) sets
// the LCD backlight: BacklightPercent.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Analog
{
    public class STM32F3_DAC : IDoubleWordPeripheral, IKnownSize
    {
        public STM32F3_DAC(IMachine machine) { Reset(); }

        public long Size => 0x400;
        public double Vdda { get; set; } = 3.3;

        public void Reset() { cr = 0; dhr1 = dhr2 = dor1 = dor2 = 0; }

        public double ChannelVolts(int channel)
        {
            var en = channel == 1 ? (cr & 1) != 0 : (cr & 0x10000) != 0;
            return en ? Vdda * (channel == 1 ? dor1 : dor2) / 4095.0 : 0;
        }

        public double BacklightPercent => ChannelVolts(2) / Vdda * 100;

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return cr;
            case 0x08: return dhr1;
            case 0x0C: return dhr1 << 4;
            case 0x10: return dhr1 >> 4;
            case 0x14: return dhr2;
            case 0x18: return dhr2 << 4;
            case 0x1C: return dhr2 >> 4;
            case 0x20: return dhr1 | (dhr2 << 16);
            case 0x2C: return dor1;
            case 0x30: return dor2;
            case 0x34: return 0;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: cr = value & 0x3FFF3FFF; Transfer(); return;
            case 0x04:
                if((value & 1) != 0) { dor1 = dhr1; }
                if((value & 2) != 0) { dor2 = dhr2; }
                return;
            case 0x08: dhr1 = value & 0xFFF; break;
            case 0x0C: dhr1 = (value >> 4) & 0xFFF; break;
            case 0x10: dhr1 = (value & 0xFF) << 4; break;
            case 0x14: dhr2 = value & 0xFFF; break;
            case 0x18: dhr2 = (value >> 4) & 0xFFF; break;
            case 0x1C: dhr2 = (value & 0xFF) << 4; break;
            case 0x20: dhr1 = value & 0xFFF; dhr2 = (value >> 16) & 0xFFF; break;
            case 0x24: dhr1 = (value >> 4) & 0xFFF; dhr2 = (value >> 20) & 0xFFF; break;
            case 0x28: dhr1 = (value & 0xFF) << 4; dhr2 = ((value >> 8) & 0xFF) << 4; break;
            case 0x34: return;
            default:
                this.Log(LogLevel.Warning, "Write 0x{0:X} to 0x{1:X}", value, offset);
                return;
            }
            Transfer();
        }

        // TEN = 0: the output follows the data holding register
        private void Transfer()
        {
            if((cr & (1u << 2)) == 0) { dor1 = dhr1; }
            if((cr & (1u << 18)) == 0) { dor2 = dhr2; }
        }

        private uint cr, dhr1, dhr2, dor1, dor2;
    }
}
