// NanoVNA-H4 Renode model. GPLv3 or later (nanovna-h4/LICENSE); uses the Renode API (MIT).
//
// STM32F303 ADC1 / ADC2 and their common block (RM0316 section 15), with the NanoVNA-H4's
// 4-wire resistive touch panel as the source of the external channel voltages.
//
// ADC (one instance per converter):
//  * CR: ADVREGEN, ADCAL (calibration completes at once), ADEN -> ISR.ADRDY, ADDIS, ADSTART,
//    ADSTP. ISR (write 1 to clear), IER, CFGR (RES, EXTEN, CONT, AWD1SGL, AWD1EN, AWD1CH),
//    SMPR1/2, TR1, SQR1..4, DR.
//  * Software-started conversions (EXTEN = 0) convert the regular sequence at once; DR returns
//    the results in order with EOC set while one is waiting, EOS at the end, and ADSTART clears
//    unless CONT is set.
//  * Conversions on an external trigger (EXTEN != 0): with EXTSEL = EXT4 (TIM3_TRGO, the
//    firmware's touch sensing) the sequence is converted at TIM3's update rate, worked out from
//    its registers as the chip counts (16-bit PSC and ARR, CEN), while ADSTART is set. Analog
//    watchdog 1 (TR1) sets AWD1 when a converted value leaves [LT1, HT1]; that is what wakes the
//    firmware on a touch.
//  * Interrupt output: (ISR & IER) != 0.
//
// Common block (ADC1_2 at +300h): CSR (read only view of both ISRs), CCR (VREFEN, VBATEN,
// TSEN, CKMODE...), CDR.
//
// Channel voltages: ADC1 IN16 = temperature sensor, IN17 = VBAT / 2 (if VBATEN), IN18 = VREFINT
// (if VREFEN). External inputs come from the H4TouchPanel (ADC2 IN3 = PA6 = X+, IN4 = PA7 = Y+).
//
using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Analog
{
    public class STM32F3_ADCCommon : IDoubleWordPeripheral, IKnownSize
    {
        public STM32F3_ADCCommon(IMachine machine) { }

        public long Size => 0x10;

        public STM32F3_ADC12 Master { get; set; }
        public STM32F3_ADC12 Slave { get; set; }

        public uint Ccr => ccr;

        public void Reset() { ccr = 0; }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return (Master?.Isr ?? 0) | ((Slave?.Isr ?? 0) << 16);
            case 0x08: return ccr;
            case 0x0C: return (Master?.LastResult ?? 0) | ((uint)(Slave?.LastResult ?? 0) << 16);
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0x08) { ccr = value; }
        }

        private uint ccr;
    }

    public class STM32F3_ADC12 : IDoubleWordPeripheral, IKnownSize
    {
        public STM32F3_ADC12(IMachine machine, STM32F3_ADCCommon common, bool master)
        {
            this.machine = machine;
            this.common = common;
            this.isMaster = master;
            if(master) { common.Master = this; } else { common.Slave = this; }
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }

        public long Size => 0x100;

        // Supply and inputs (volts). VDDA is the reference; the H4 runs it from 3.3 V.
        public double Vdda { get; set; } = 3.3;
        public double Vbat { get; set; } = 4.1;
        public double VrefInt { get; set; } = 1.23;
        public double TemperatureSensorVolts { get; set; } = 1.43;

        public H4TouchPanel TouchPanel { get; set; }

        // The touch panel, for the monitor (it sits on no bus): press at fractions of each axis.
        public void TouchPress(double fx, double fy) { TouchPanel?.Press(fx, fy); }
        public void TouchRelease() { TouchPanel?.Release(); }
        public void TouchPixel(int x, int y) { TouchPanel?.PressPixel(x, y); }
        public int TouchViewRotation { get => TouchPanel?.ViewRotation ?? 0; set { if(TouchPanel != null) { TouchPanel.ViewRotation = value; } } }

        public uint Isr => isr;
        public ushort LastResult { get; private set; }

        public void Reset()
        {
            isr = 0; ier = 0; cr = 0x20000000; cfgr = 0; smpr1 = smpr2 = 0; tr1 = 0x0FFF0000;
            sqr1 = sqr2 = sqr3 = sqr4 = 0;
            results.Clear();
            UpdateIrq();
        }

        // called by the touch panel when its state changes; triggered conversions see it at the
        // next trigger
        public void InputsChanged() { }

        // TIM3 counts at the timer clock (72 MHz on the H4) divided by PSC + 1, and updates every
        // ARR + 1 counts. Both registers are 16 bits on TIM3.
        public double TimerClockHz { get; set; } = 72000000;

        public double TriggerRateHz
        {
            get
            {
                var sysbus = machine.SystemBus;
                if((sysbus.ReadDoubleWord(Tim3 + 0x00) & 1) == 0) { return 0; }      // CEN
                var psc = sysbus.ReadDoubleWord(Tim3 + 0x28) & 0xFFFF;
                var arr = sysbus.ReadDoubleWord(Tim3 + 0x2C) & 0xFFFF;
                return TimerClockHz / (psc + 1) / (arr + 1);
            }
        }

        private void UpdateTrigger()
        {
            var want = ConversionArmed && ExternalTrigger && ((cfgr >> 6) & 0xF) == 4 ? TriggerRateHz : 0;
            var rate = (uint)Math.Round(want);
            if(rate == triggerRate) { return; }
            trigger?.Dispose();
            trigger = null;
            triggerRate = rate;
            if(rate == 0) { return; }
            trigger = machine.ObtainManagedThread(() => { if(ConversionArmed) { ConvertSequence(); } }, rate);
            trigger.Start();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return isr;
            case 0x04: return ier;
            case 0x08: return cr;
            case 0x0C: return cfgr;
            case 0x14: return smpr1;
            case 0x18: return smpr2;
            case 0x20: return tr1;
            case 0x30: return sqr1;
            case 0x34: return sqr2;
            case 0x38: return sqr3;
            case 0x3C: return sqr4;
            case 0x40:
            {
                if(results.Count == 0) { return LastResult; }
                LastResult = results.Dequeue();
                if(results.Count == 0)
                {
                    isr &= ~EOC;
                    if(!Continuous && !ExternalTrigger) { cr &= ~ADSTART; }
                }
                UpdateIrq();
                return LastResult;
            }
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: isr &= ~value; UpdateIrq(); return;
            case 0x04: ier = value & 0x7FF; UpdateIrq(); return;
            case 0x08: WriteCr(value); return;
            case 0x0C: cfgr = value; return;
            case 0x14: smpr1 = value; return;
            case 0x18: smpr2 = value; return;
            case 0x20: tr1 = value; return;
            case 0x30: sqr1 = value; return;
            case 0x34: sqr2 = value; return;
            case 0x38: sqr3 = value; return;
            case 0x3C: sqr4 = value; return;
            }
        }

        private void WriteCr(uint value)
        {
            // ADCAL, ADEN, ADDIS, ADSTART, ADSTP are set by software and cleared by hardware
            cr = (cr & (ADCAL | ADEN | ADSTART)) | (value & ~(ADCAL | ADSTART | ADSTP | ADDIS));
            if((value & ADEN) != 0) { cr |= ADEN; isr |= ADRDY; }
            if((value & ADDIS) != 0) { cr &= ~(ADEN | ADSTART); }
            if((value & ADCAL) != 0) { /* calibration completes at once */ }
            if((value & ADSTP) != 0) { cr &= ~ADSTART; results.Clear(); isr &= ~EOC; }
            else if((value & ADSTART) != 0 && (cr & ADEN) != 0)
            {
                cr |= ADSTART;
                if(!ExternalTrigger) { ConvertSequence(); }
            }
            UpdateTrigger();
            UpdateIrq();
        }

        private bool ConversionArmed => (cr & ADSTART) != 0;
        private bool ExternalTrigger => ((cfgr >> 10) & 3) != 0;
        private bool Continuous => (cfgr & (1u << 13)) != 0;

        private void ConvertSequence()
        {
            var length = (int)(sqr1 & 0xF) + 1;
            results.Clear();
            for(var i = 0; i < length; i++)
            {
                var ch = SequenceChannel(i);
                var code = Convert(ch);
                results.Enqueue(code);
                CheckWatchdog(ch, code);
            }
            isr |= EOC | EOS | EOSMP;
            if(ExternalTrigger)
            {
                // nobody reads DR in watchdog mode: the newest result stays, as with OVRMOD = 1
                LastResult = results.Count > 0 ? results.ToArray()[results.Count - 1] : LastResult;
                results.Clear();
                isr &= ~EOC;
            }
            UpdateIrq();
        }

        private int SequenceChannel(int index)
        {
            if(index < 4) { return (int)((sqr1 >> (6 + 6 * index)) & 0x1F); }
            if(index < 9) { return (int)((sqr2 >> (6 * (index - 4))) & 0x1F); }
            if(index < 14) { return (int)((sqr3 >> (6 * (index - 9))) & 0x1F); }
            return (int)((sqr4 >> (6 * (index - 14))) & 0x1F);
        }

        private ushort Convert(int channel)
        {
            var volts = ChannelVolts(channel);
            var bits = 12 - 2 * (int)((cfgr >> 3) & 3);
            var full = (1 << bits) - 1;
            var code = (int)Math.Round(Math.Max(0.0, Math.Min(1.0, volts / Vdda)) * full);
            return (ushort)code;
        }

        private double ChannelVolts(int channel)
        {
            if(isMaster)
            {
                if(channel == 16) { return (common.Ccr & (1u << 23)) != 0 ? TemperatureSensorVolts : 0; }
                if(channel == 17) { return (common.Ccr & (1u << 24)) != 0 ? Vbat / 2 : 0; }
                if(channel == 18) { return (common.Ccr & (1u << 22)) != 0 ? VrefInt : 0; }
            }
            else if(TouchPanel != null)
            {
                if(channel == 3) { return TouchPanel.PinVolts(H4TouchPanel.Pin.XP, Vdda); }
                if(channel == 4) { return TouchPanel.PinVolts(H4TouchPanel.Pin.YP, Vdda); }
            }
            return 0;
        }

        private void CheckWatchdog(int channel, ushort code)
        {
            if((cfgr & (1u << 23)) == 0) { return; }                                 // AWD1EN
            if((cfgr & (1u << 22)) != 0 && channel != (int)((cfgr >> 26) & 0x1F)) { return; } // AWD1SGL
            var low = tr1 & 0xFFF; var high = (tr1 >> 16) & 0xFFF;
            if(code < low || code > high) { isr |= AWD1; }
        }

        private void UpdateIrq()
        {
            IRQ.Set((isr & ier) != 0);
        }

        private readonly IMachine machine;
        private IManagedThread trigger;
        private uint triggerRate;
        private const ulong Tim3 = 0x40000400;
        private readonly STM32F3_ADCCommon common;
        private readonly bool isMaster;
        private readonly Queue<ushort> results = new Queue<ushort>();
        private uint isr, ier, cr, cfgr, smpr1, smpr2, tr1, sqr1, sqr2, sqr3, sqr4;

        private const uint ADRDY = 1, EOSMP = 2, EOC = 4, EOS = 8, AWD1 = 0x80;
        private const uint ADEN = 1, ADDIS = 2, ADSTART = 4, ADSTP = 0x10, ADCAL = 0x80000000;
    }

    //
    // 4-wire resistive touch panel. Layer X runs from X- (PB0) to X+ (PA6), layer Y from Y- (PB1)
    // to Y+ (PA7). Pressed at (fx, fy), the layers touch at one point: fx is the position along
    // layer Y from Y- to Y+, fy along layer X from X- to X+ (fractions 0..1).
    // A pin's voltage: if its own layer is driven (both ends outputs), the pin is one of the
    // driven ends. Otherwise, pressed: the other layer's voltage at the contact point, if that
    // layer is driven; released (or other layer not driven): the pin's pull (up = VDD,
    // down or none = 0 V), or its own output level.
    //
    public class H4TouchPanel : IPeripheral
    {
        public H4TouchPanel(IMachine machine)
        {
            sysbus = machine.SystemBus;
        }

        public void Reset() { Pressed = false; }

        public enum Pin { XP, XN, YP, YN }

        public STM32F3_ADC12 Adc { get; set; }

        public bool Pressed { get; private set; }
        public double Fx { get; private set; }
        public double Fy { get; private set; }

        public void Press(double fx, double fy)
        {
            Fx = Math.Max(0, Math.Min(1, fx)); Fy = Math.Max(0, Math.Min(1, fy)); Pressed = true;
            Adc?.InputsChanged();
        }

        public void Release()
        {
            Pressed = false;
            Adc?.InputsChanged();
        }

        // ---- pressing at a pixel -----------------------------------------------------------------
        // The panel's raw readings at the screen's calibration corners: a typical 4" H4 panel reads
        // what the firmware's default touch calibration says (DEFAULT_TOUCH_CONFIG {380, 665, 3600,
        // 3450}, at CALIBRATION_OFFSET 16 pixels in from the corners of the 480 x 320 LCD). Press
        // turns a pixel into layer positions through that; the firmware's own calibration, flip and
        // portrait rotation then turn it back.
        public int CalX0 { get; set; } = 380;
        public int CalY0 { get; set; } = 665;
        public int CalX1 { get; set; } = 3600;
        public int CalY1 { get; set; } = 3450;
        public int CalOffset { get; set; } = 16;
        public int LcdWidth { get; set; } = 480;
        public int LcdHeight { get; set; } = 320;

        // As the LCD picture is turned for viewing (see ST7796S.ViewRotation): 90 for the portrait UI.
        public int ViewRotation { get; set; }

        // x, y in the LCD's own landscape coordinates (the stock firmware's screen coordinates)
        public void PressLcd(int x, int y)
        {
            var rawX = CalX0 + (double)(x - CalOffset) * (CalX1 - CalX0) / (LcdWidth - 1 - 2 * CalOffset);
            var rawY = CalY0 + (double)(y - CalOffset) * (CalY1 - CalY0) / (LcdHeight - 1 - 2 * CalOffset);
            // measure_x drives Y- high and Y+ low: raw X = 4095 (1 - fx); measure_y drives X+ high,
            // X- low: raw Y = 4095 fy
            Press(1 - (rawX + 0.5) / 4095, (rawY + 0.5) / 4095);
        }

        // x, y in the picture as viewed (what SaveScreenshot shows, turned by ViewRotation)
        public void PressPixel(int x, int y)
        {
            int lx, ly;
            switch(((ViewRotation % 360) + 360) % 360)
            {
            case 90: lx = y; ly = LcdHeight - 1 - x; break;
            case 180: lx = LcdWidth - 1 - x; ly = LcdHeight - 1 - y; break;
            case 270: lx = LcdWidth - 1 - y; ly = x; break;
            default: lx = x; ly = y; break;
            }
            PressLcd(lx, ly);
        }

        public double PinVolts(Pin pin, double vdd)
        {
            var own = LayerOf(pin);
            var other = own == 'X' ? 'Y' : 'X';
            if(Pressed && LayerDriven(other, vdd, out var vLow, out var vHigh))
            {
                // position along the other layer from its "-" end to its "+" end
                var t = other == 'X' ? Fy : Fx;
                return vLow + (vHigh - vLow) * t;
            }
            return PinOwnLevel(pin, vdd);
        }

        private static char LayerOf(Pin p) => (p == Pin.XP || p == Pin.XN) ? 'X' : 'Y';

        private bool LayerDriven(char layer, double vdd, out double vMinus, out double vPlus)
        {
            var minus = layer == 'X' ? Pin.XN : Pin.YN;
            var plus = layer == 'X' ? Pin.XP : Pin.YP;
            vMinus = vPlus = 0;
            if(!IsOutput(minus) || !IsOutput(plus)) { return false; }
            vMinus = OutputHigh(minus) ? vdd : 0;
            vPlus = OutputHigh(plus) ? vdd : 0;
            return true;
        }

        private double PinOwnLevel(Pin p, double vdd)
        {
            if(IsOutput(p)) { return OutputHigh(p) ? vdd : 0; }
            return Pull(p) == 1 ? vdd : 0;
        }

        // PA6 = X+, PB0 = X-, PA7 = Y+, PB1 = Y-
        private void Where(Pin p, out ulong port, out int bit)
        {
            switch(p)
            {
            case Pin.XP: port = GpioA; bit = 6; break;
            case Pin.YP: port = GpioA; bit = 7; break;
            case Pin.XN: port = GpioB; bit = 0; break;
            default: port = GpioB; bit = 1; break;
            }
        }

        private bool IsOutput(Pin p)
        {
            Where(p, out var port, out var bit);
            return ((sysbus.ReadDoubleWord(port + 0x00) >> (2 * bit)) & 3) == 1;
        }

        private bool OutputHigh(Pin p)
        {
            Where(p, out var port, out var bit);
            return ((sysbus.ReadDoubleWord(port + 0x14) >> bit) & 1) != 0;
        }

        private int Pull(Pin p)
        {
            Where(p, out var port, out var bit);
            return (int)((sysbus.ReadDoubleWord(port + 0x0C) >> (2 * bit)) & 3);
        }

        private readonly IBusController sysbus;
        private const ulong GpioA = 0x48000000, GpioB = 0x48000400;
    }
}
