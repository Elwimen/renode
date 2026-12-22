// NanoVNA-H4 Renode model. GPLv3 or later (nanovna-h4/LICENSE); uses the Renode API (MIT).
//
// The NanoVNA-H4's analog side, as seen by the MCU over I2C and I2S.
//
// Si5351 (also MS5351 / SWC5351), I2C address 60h
//   256 register file: a write is the register address then data with auto-increment, a read
//   returns registers from the current address. Register 0 (status) reads 00h: initialised,
//   both PLLs locked. ClockFrequency(n) decodes output n from the registers as the datasheet
//   (AN619) defines them: PLL = XTAL * (P1 + 512 + P2/P3) / 128 (register 15 selects the
//   crystal), MultiSynth n divides by (P1 + 512 + P2/P3) / 128 or by 4 (DIVBY4), then by
//   2^R_DIV; register 16+n selects the PLL and powers the output down, register 3 disables it.
//   The H4: XTAL = 26 MHz, CLK0 = LO (f + IF), CLK1 = RF (f), CLK2 = 8 MHz MCLK for the codec.
//
// TLV320AIC3204, I2C address 18h
//   Paged register file (register 0 selects the page). It is the I2S clock master, and from its
//   registers it streams frames into SPI2 (I2S slave receive):
//   * frame rate fs = CODEC_CLKIN / (NDAC * MDAC * DOSR); CODEC_CLKIN is MCLK (= Si5351 CLK2)
//     or its PLL, MCLK * R * (J + D/10000) / P (page 0 registers 4..8, 11..14). No MCLK, no
//     frames.
//   * each frame is two 16-bit words: left = the reference input, right = the input that page 1
//     register 37h routes to the right PGA: IN3R = port 0 (reflection bridge), IN1R = port 1
//     (transmission).
//   * the signals: CLK0 (LO) and CLK1 (RF) are square waves with odd harmonics. Every mixing
//     product |n_lo * CLK0 - n_rf * CLK1| below fs / 2 reaches the codec, weighted
//     1 / (n_rf * n_lo); the firmware's band table picks n_rf (mul) and n_lo (omul) so that its
//     own product is the 6 kHz IF, and its correlator ignores the rest.
//     left  = A sum w_i cos(W_i t),  right = A sum w_i |S_i| cos(W_i t -/+ arg S_i), S_i from
//     the H4_Dut model at n_rf * CLK1: S11 on port 0, S21 on port 1. A scales with the PGA gain (page 1 registers 3Bh / 3Ch, 0.5 dB
//     steps), which cancels in the ratio the firmware computes.
//   * a channel whose ADC is powered down (page 0 register 51h) gives zeros.
//
using System;
using System.Collections.Generic;
using System.Numerics;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.I2C
{
    public class Si5351 : II2CPeripheral
    {
        public Si5351()
        {
            Reset();
        }

        public double CrystalHz { get; set; } = 26000000;

        public void Reset()
        {
            regs = new byte[256];
            regs[3] = 0xFF;   // all outputs disabled after power-up
            pointer = 0;
            fresh = true;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0) { return; }
            var i = 0;
            if(fresh) { pointer = data[0]; i = 1; fresh = false; }
            for(; i < data.Length; i++)
            {
                regs[pointer] = data[i];
                WriteCount++;
                pointer++;
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = pointer == 0 ? (byte)0x00 : regs[pointer];
                pointer++;
            }
            return r;
        }

        public void FinishTransmission()
        {
            fresh = true;
        }

        public byte GetRegister(int address) => regs[address & 0xFF];

        public ulong WriteCount { get; private set; }

        public double PllFrequency(int pll)
        {
            var b = pll == 0 ? 26 : 34;
            return CrystalHz * Ratio(b);
        }

        public double ClockFrequency(int output)
        {
            if((regs[3] & (1 << output)) != 0) { return 0; }          // output disabled
            var ctrl = regs[16 + output];
            if((ctrl & 0x80) != 0) { return 0; }                       // powered down
            var pll = PllFrequency((ctrl & 0x20) != 0 ? 1 : 0);
            var b = 42 + 8 * output;
            var divBy4 = ((regs[b + 2] >> 2) & 3) == 3;
            var div = divBy4 ? 4.0 : Ratio(b);
            if(div <= 0) { return 0; }
            var rdiv = 1 << ((regs[b + 2] >> 4) & 7);
            return pll / div / rdiv;
        }

        // rounded to 1 Hz, for checks that must not depend on floating-point formatting
        public long ClockHz(int output) => (long)Math.Round(ClockFrequency(output));

        public string Frequencies => $"PLLA={PllFrequency(0):F0} PLLB={PllFrequency(1):F0} CLK0={ClockFrequency(0):F1} CLK1={ClockFrequency(1):F1} CLK2={ClockFrequency(2):F1}";

        // a + b/c = (P1 + 512 + P2/P3) / 128, register layout as AN619 section 3
        private double Ratio(int b)
        {
            uint p3 = ((uint)(regs[b + 5] >> 4) << 16) | ((uint)regs[b] << 8) | regs[b + 1];
            uint p1 = ((uint)(regs[b + 2] & 3) << 16) | ((uint)regs[b + 3] << 8) | regs[b + 4];
            uint p2 = ((uint)(regs[b + 5] & 0xF) << 16) | ((uint)regs[b + 6] << 8) | regs[b + 7];
            if(p1 == 0 && p2 == 0 && p3 == 0) { return 0; }
            return (p1 + 512.0 + (p3 != 0 ? (double)p2 / p3 : 0)) / 128.0;
        }

        private byte[] regs;
        private byte pointer;
        private bool fresh;
    }

    public class TLV320AIC3204 : II2CPeripheral
    {
        public TLV320AIC3204(IMachine machine)
        {
            this.machine = machine;
            Reset();
        }

        public Si5351 Clock { get; set; }
        public STM32F3_SPI I2S { get; set; }
        public H4_Dut Dut { get; set; }

        // What is on the ports, for the monitor (the H4_Dut sits on no bus): see H4_Dut.
        public string Port0 { get => Dut?.Port0 ?? ""; set { if(Dut != null) { Dut.Port0 = value; } } }
        public string Port1 { get => Dut?.Port1 ?? ""; set { if(Dut != null) { Dut.Port1 = value; } } }
        public bool BridgeErrors { get => Dut?.BridgeErrors ?? false; set { if(Dut != null) { Dut.BridgeErrors = value; } } }
        public string Coax { get => Dut?.Coax ?? ""; set { if(Dut != null) { Dut.Coax = value; } } }
        public double CoaxLength { get => Dut?.CoaxLength ?? 0; set { if(Dut != null) { Dut.CoaxLength = value; } } }
        public double CoaxVf { get => Dut?.CoaxVf ?? 0; set { if(Dut != null) { Dut.CoaxVf = value; } } }
        public string Between { get => Dut?.Between ?? ""; set { if(Dut != null) { Dut.Between = value; } } }
        public double BetweenLoss { get => Dut?.BetweenLoss ?? 0; set { if(Dut != null) { Dut.BetweenLoss = value; } } }
        // S21 of what is between the ports at a frequency, in dB, for checks: i2c1.codec BetweenDb 30e6
        public string BetweenDb(double hz)
        {
            if(Dut == null) { return ""; }
            Dut.TwoPort(hz, out var s11, out var s21, out _);
            return $"S21 {20 * Math.Log10(s21.Magnitude):F2} dB {s21.Phase * 180 / Math.PI:F1} deg, S11 {20 * Math.Log10(Math.Max(s11.Magnitude, 1e-9)):F2} dB";
        }

        // reference amplitude at 0 dB PGA gain, in codes of the 16-bit word
        public double ReferenceAmplitude { get; set; } = 4000;

        public void Reset()
        {
            pages = new Dictionary<int, byte[]>();
            page = 0; pointer = 0; fresh = true; sampleIndex = 0; phases?.Clear();
            streamer?.Dispose();
            streamer = null;
            streamerRate = 0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0) { return; }
            var i = 0;
            if(fresh) { pointer = data[0]; i = 1; fresh = false; }
            for(; i < data.Length; i++)
            {
                if(pointer == 0) { page = data[i]; }
                else { Page(page)[pointer & 0x7F] = data[i]; }
                if(page == 0 && pointer == 1 && (data[i] & 1) != 0) { SoftReset(); }
                WriteCount++;
                pointer++;
            }
            UpdateStreamer();
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = pointer == 0 ? (byte)page : Page(page)[pointer & 0x7F];
                pointer++;
            }
            return r;
        }

        public void FinishTransmission()
        {
            fresh = true;
        }

        public byte GetRegister(int pageNumber, int register) => Page(pageNumber)[register & 0x7F];

        public ulong WriteCount { get; private set; }
        public ulong FramesSent { get; private set; }

        public double CodecClockIn
        {
            get
            {
                var mclk = Clock?.ClockFrequency(2) ?? 0;
                var p0 = Page(0);
                if((p0[4] & 3) == 0) { return mclk; }                  // CODEC_CLKIN = MCLK
                if((p0[4] & 3) != 3) { return 0; }                     // BCLK / GPIO: not used
                if((p0[5] & 0x80) == 0) { return 0; }                  // PLL powered down
                var p = (p0[5] >> 4) & 7; if(p == 0) { p = 8; }
                var r = p0[5] & 0xF; if(r == 0) { r = 16; }
                var j = p0[6] & 0x3F;
                var d = ((p0[7] << 8) | p0[8]) & 0x3FFF;
                return mclk * r * (j + d / 10000.0) / p;
            }
        }

        public double FrameRate
        {
            get
            {
                var p0 = Page(0);
                if((p0[0x0B] & 0x80) == 0 || (p0[0x0C] & 0x80) == 0) { return 0; }   // NDAC / MDAC off
                var ndac = p0[0x0B] & 0x7F; if(ndac == 0) { ndac = 128; }
                var mdac = p0[0x0C] & 0x7F; if(mdac == 0) { mdac = 128; }
                var dosr = ((p0[0x0D] & 3) << 8) | p0[0x0E]; if(dosr == 0) { dosr = 1024; }
                return CodecClockIn / (ndac * mdac * dosr);
            }
        }

        public long FrameRateHz => (long)Math.Round(FrameRate);

        public string Status => $"fs={FrameRate:F1} clkin={CodecClockIn:F0} [{Products}] port={(RightIsTransmission ? 1 : 0)} frames={FramesSent}";

        // The outputs are square waves: they carry odd harmonics, harmonic n at 1/n of the
        // fundamental's amplitude. Every product |n_lo * CLK0 - n_rf * CLK1| below fs / 2 reaches the
        // codec, weighted 1 / (n_rf * n_lo). The firmware's correlator picks out its own IF; the
        // others are what the real mixer also delivers.
        public string Products
        {
            get
            {
                var list = new List<string>();
                foreach(var p in FindProducts()) { list.Add($"rf x{p.Nrf} lo x{p.Nlo}: {p.IfHz:F1} Hz at {p.RfHz:F0} Hz (w {p.Weight:F3})"); }
                return list.Count == 0 ? "none" : string.Join("; ", list);
            }
        }

        private struct Product
        {
            public int Nrf, Nlo; public double IfHz, RfHz, Weight; public bool LoAbove;
        }

        private List<Product> FindProducts()
        {
            var r = new List<Product>();
            if(Clock == null) { return r; }
            var lo = Clock.ClockFrequency(0); var rf = Clock.ClockFrequency(1);
            var band = CodecBandHz;
            if(lo <= 0 || rf <= 0 || band <= 0) { return r; }
            for(var nr = 1; nr <= MaxHarmonic; nr += 2)
            {
                for(var nl = 1; nl <= MaxHarmonic; nl += 2)
                {
                    var d = nl * lo - nr * rf;
                    if(Math.Abs(d) >= band) { continue; }
                    r.Add(new Product { Nrf = nr, Nlo = nl, IfHz = Math.Abs(d), RfHz = nr * rf, Weight = 1.0 / (nr * nl), LoAbove = d >= 0 });
                }
            }
            return r;
        }

        // the IF must be below half the frame rate to be seen at all
        private double CodecBandHz => FrameRate > 0 ? FrameRate / 2 : 0;

        private bool RightIsTransmission => ((Page(1)[0x37] >> 6) & 3) != 0 && ((Page(1)[0x37] >> 2) & 3) == 0;

        private void SoftReset()
        {
            pages.Clear();
            page = 0;
        }

        // Frames are delivered in blocks of BlockFrames (as many as one half of the firmware's
        // DMA buffer). The I2S stream itself is continuous; only its delivery is grouped.
        private void UpdateStreamer()
        {
            var fs = FrameRate;
            var rate = fs > 0 ? (uint)Math.Round(fs / BlockFrames) : 0u;
            if(rate == streamerRate) { return; }
            streamer?.Dispose();
            streamer = null;
            streamerRate = rate;
            if(rate == 0) { return; }
            streamer = machine.ObtainManagedThread(SendBlock, rate);
            streamer.Start();
            this.Log(LogLevel.Info, "I2S frame rate {0:F1} Hz", fs);
        }

        private void SendBlock()
        {
            if(I2S == null || !I2S.I2SReceiving) { return; }
            var fs = FrameRate;
            if(fs <= 0) { return; }
            var p0 = Page(0); var p1 = Page(1);
            var leftOn = (p0[0x51] & 0x80) != 0;
            var rightOn = (p0[0x51] & 0x40) != 0;
            var gl = PgaGain(p1[0x3B]); var gr = PgaGain(p1[0x3C]);
            var products = FindProducts();
            var transmission = RightIsTransmission;
            var n = products.Count;
            var w = new double[n]; var ph = new double[n]; var amp = new double[n]; var sMag = new double[n]; var sArg = new double[n];
            for(var i = 0; i < n; i++)
            {
                var p = products[i];
                var key = p.Nrf * 64 + p.Nlo;
                phases.TryGetValue(key, out ph[i]);
                w[i] = 2 * Math.PI * p.IfHz / fs;
                amp[i] = p.Weight;
                var sp = Dut == null ? Complex.Zero : (transmission ? Dut.MeasuredS21(p.RfHz) : Dut.MeasuredS11(p.RfHz));
                sMag[i] = sp.Magnitude;
                // mixing cos(w_rf t + a) with cos(w_lo t): the low product is cos((w_lo - w_rf) t - a)
                sArg[i] = p.LoAbove ? -sp.Phase : sp.Phase;
            }
            for(var k = 0; k < BlockFrames; k++)
            {
                double l = 0, r = 0;
                for(var i = 0; i < n; i++)
                {
                    l += amp[i] * Math.Cos(ph[i]);
                    r += amp[i] * sMag[i] * Math.Cos(ph[i] + sArg[i]);
                    ph[i] += w[i];
                    if(ph[i] > 2 * Math.PI) { ph[i] -= 2 * Math.PI; }
                }
                I2S.ReceiveI2S(leftOn ? Clip(ReferenceAmplitude * gl * l) : (ushort)0, false);
                I2S.ReceiveI2S(rightOn ? Clip(ReferenceAmplitude * gr * r) : (ushort)0, true);
                FramesSent++;
            }
            for(var i = 0; i < n; i++) { phases[products[i].Nrf * 64 + products[i].Nlo] = ph[i]; }
        }

        private static double PgaGain(byte reg)
        {
            if((reg & 0x80) != 0) { return 0; }                 // muted
            var steps = reg & 0x7F; if(steps > 95) { steps = 95; }
            return Math.Pow(10, steps * 0.5 / 20);
        }

        private static ushort Clip(double v)
        {
            var i = (int)Math.Round(v);
            if(i > short.MaxValue) { i = short.MaxValue; }
            if(i < short.MinValue) { i = short.MinValue; }
            return (ushort)(short)i;
        }

        private byte[] Page(int p)
        {
            if(!pages.TryGetValue(p, out var arr)) { arr = new byte[128]; pages[p] = arr; }
            return arr;
        }

        private readonly IMachine machine;
        private Dictionary<int, byte[]> pages;
        private int page;
        private byte pointer;
        private bool fresh;
        private IManagedThread streamer;
        private uint streamerRate;
        private ulong sampleIndex;
        private readonly Dictionary<int, double> phases = new Dictionary<int, double>();
        private const int MaxHarmonic = 15;
        private const int BlockFrames = 48;
    }

    //
    // What is connected to the H4's ports. Port 0 (CH0) reflection S11, port 1 (CH1)
    // transmission S21 from port 0. Set from the monitor through the codec, e.g.:
    //   i2c1.codec Port0 "open" | "short" | "load" | "z 25 10" (R, X in ohms) | "rlc 50 1e-6 1e-12"
    //   (series R, L, C) | "gamma 0.5 30" (magnitude, degrees)
    //   i2c1.codec Port1 "thru" | "none" | "atten 20" (dB)
    //   i2c1.codec Coax "off" | "port0" | "port1" | "both"
    //     A piece of 50-ohm coax (CoaxLength m, CoaxVf, RG-58-like loss), as a calibration kit's
    //     thru cable is used: on port 0, Port0's part sits at its far end (S11 = part * T^2); on
    //     port 1, it lengthens Port1's path (S21 = Port1 * T); "both" joins the ports through it,
    //     replacing Port0 and Port1: S21 = T, and port 0 sees the cable ending in port 1's input,
    //     S11 = T^2 * e22 (the load match). The loss is a fit to typical RG-58 data (about
    //     5 dB / 100 m at 10 MHz, 60 dB / 100 m at 1 GHz), not a measured cable.
    //   i2c1.codec Between "none" | "coax" | "atten 10" (dB) | "lpf 30e6 5" (cut-off Hz, order)
    //     | "hpf 3e6 5" | "bpf 14.1e6 1e6 3" (centre Hz, bandwidth Hz, order)
    //     A two-port from port 0 to port 1, replacing Port0 and Port1 (both ports are taken). The
    //     filters are Butterworth LC ladders on Z0 (shunt element first; -3 dB at the cut-off, or
    //     at the band edges), from the low-pass prototype's g values with the usual frequency
    //     changes (low pass w' = f / fc, high pass -fc / f, band pass (f / f0 - f0 / f) f0 / bw),
    //     so S11 and S21 have the right phase. BetweenLoss (dB) adds a matched pad in front, as a
    //     real filter's insertion loss. A Coax on port0 / port1 sits between that port and it.
    //     Port 0 then sees S11 + S21^2 e22 / (1 - S22 e22) (port 1's load match), and the
    //     transmission the one-path error model with both ends' mismatch.
    //
    public class H4_Dut : IPeripheral
    {
        public H4_Dut()
        {
            Reset();
        }

        public void Reset()
        {
            Port0 = "load";
            Port1 = "none";
            Coax = "off";
            Between = "none";
            BetweenLoss = 0;
        }

        public double Z0 { get; set; } = 50;

        public string Port0 { get => port0; set { port0 = value; } }
        public string Port1 { get => port1; set { port1 = value; } }

        public string Coax { get => coax; set { coax = (value ?? "off").Trim().ToLowerInvariant(); } }
        public double CoaxLength { get; set; } = 0.15;
        public double CoaxVf { get; set; } = 0.66;

        // The coax's transmission: loss and delay, matched (its impedance is Z0)
        public Complex CoaxT(double hz)
        {
            const double c = 299792458.0;
            var fm = Math.Max(hz, 1e3) / 1e6;
            var lossDb = (0.0145 * Math.Sqrt(fm) + 0.00012 * fm) * CoaxLength;
            return Complex.FromPolarCoordinates(Math.Pow(10, -lossDb / 20), -2 * Math.PI * hz * CoaxLength / (CoaxVf * c));
        }

        public string Between { get => between; set { between = (value ?? "none").Trim().ToLowerInvariant(); } }
        public double BetweenLoss { get; set; }

        private bool TwoPortOn => coax == "both" || (between != "none" && between != "");

        // The two-port between the ports, with the coax pieces on either side: S11, S21 = S12, S22
        public void TwoPort(double hz, out Complex s11, out Complex s21, out Complex s22)
        {
            s11 = s22 = Complex.Zero; s21 = Complex.One;
            var a = coax == "both" ? new[] { "coax" } : between.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            switch(a.Length > 0 ? a[0] : "none")
            {
            case "coax": s21 = CoaxT(hz); break;
            case "atten": s21 = Math.Pow(10, -D(a, 1) / 20); break;
            case "lpf": Ladder(hz / D(a, 1), (int)D(a, 2), out s11, out s21, out s22); break;
            case "hpf": Ladder(-D(a, 1) / Math.Max(hz, 1), (int)D(a, 2), out s11, out s21, out s22); break;
            case "bpf":
            {
                var f0 = D(a, 1); var bw = D(a, 2); var f = Math.Max(hz, 1);
                Ladder((f / f0 - f0 / f) * f0 / bw, (int)D(a, 3), out s11, out s21, out s22);
                break;
            }
            default: s21 = new Complex(1e-5, 0); break;     // nothing: isolation, as Port1 "none"
            }
            if(coax != "both" && BetweenLoss > 0)
            {
                var pad = Math.Pow(10, -BetweenLoss / 20);
                s11 *= pad * pad; s21 *= pad;
            }
            if(coax == "port0") { var t = CoaxT(hz); s11 *= t * t; s21 *= t; }
            if(coax == "port1") { var t = CoaxT(hz); s22 *= t * t; s21 *= t; }
        }

        // A Butterworth ladder of the given order at normalised frequency w (the low-pass
        // prototype's), between Z0 terminations: element k (from 1) has g = 2 sin((2k - 1) pi / 2n);
        // odd k shunt (Y = j w g / Z0), even k series (Z = j w g Z0). ABCD product, then S.
        private void Ladder(double w, int order, out Complex s11, out Complex s21, out Complex s22)
        {
            var n = Math.Max(1, Math.Min(15, order));
            Complex A = 1, B = 0, C = 0, Dd = 1;
            for(var k = 1; k <= n; k++)
            {
                var g = 2 * Math.Sin((2 * k - 1) * Math.PI / (2 * n));
                Complex a2 = 1, b2 = 0, c2 = 0, d2 = 1;
                if(k % 2 == 1) { c2 = new Complex(0, w * g / Z0); } else { b2 = new Complex(0, w * g * Z0); }
                var na = A * a2 + B * c2; var nb = A * b2 + B * d2;
                var nc = C * a2 + Dd * c2; var nd = C * b2 + Dd * d2;
                A = na; B = nb; C = nc; Dd = nd;
            }
            var den = A + B / Z0 + C * Z0 + Dd;
            s11 = (A + B / Z0 - C * Z0 - Dd) / den;
            s21 = 2 / den;
            s22 = (-A + B / Z0 - C * Z0 + Dd) / den;
        }

        public Complex S11(double hz)
        {
            if(TwoPortOn) { TwoPort(hz, out var s11, out _, out _); return s11; }
            var g = PartS11(hz);
            if(coax == "port0") { var t = CoaxT(hz); g *= t * t; }
            return g;
        }

        public Complex S21(double hz)
        {
            if(TwoPortOn) { TwoPort(hz, out _, out var s21, out _); return s21; }
            var t = PartS21(hz);
            if(coax == "port1") { t *= CoaxT(hz); }
            return t;
        }

        private Complex PartS11(double hz)
        {
            var a = port0.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            if(a.Length == 0) { return Complex.Zero; }
            switch(a[0])
            {
            case "open": return Complex.One;
            case "short": return -Complex.One;
            case "load": return Complex.Zero;
            case "gamma": return Complex.FromPolarCoordinates(D(a, 1), D(a, 2) * Math.PI / 180);
            case "z": return Gamma(new Complex(D(a, 1), D(a, 2)));
            case "rlc":
            {
                var w = 2 * Math.PI * hz;
                var r = D(a, 1); var l = D(a, 2); var c = D(a, 3);
                var x = w * l - (c > 0 ? 1 / (w * c) : 0);
                return Gamma(new Complex(r, x));
            }
            }
            return Complex.Zero;
        }

        private Complex PartS21(double hz)
        {
            var a = port1.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            if(a.Length == 0) { return Complex.Zero; }
            switch(a[0])
            {
            case "thru": return Complex.One;
            case "atten": return new Complex(Math.Pow(10, -D(a, 1) / 20), 0);
            case "none": return new Complex(1e-5, 0);   // isolation of the H4, roughly -100 dB
            }
            return Complex.Zero;
        }

        private Complex Gamma(Complex z) => (z - Z0) / (z + Z0);

        // ---- the bridge's errors -----------------------------------------------------------------
        // What the H4's reflection bridge and receivers add before the firmware sees a reading: the
        // classic one-port error terms, and for CH1 the transmission terms. The values are plausible
        // for a NanoVNA-class bridge (directivity about -40 dB at low frequency falling to about
        // -20 dB at 1 GHz, source match -25 dB to -14 dB, tracking 0.9 to 0.6 with the phase of a
        // 60 mm internal path), not measured on a unit. A calibration (OPEN, SHORT, LOAD, THRU)
        // removes them; uncalibrated readings are wrong in the way a real unit's are.
        public bool BridgeErrors { get; set; } = true;

        public Complex MeasuredS11(double hz)
        {
            var g = S11(hz);
            if(!BridgeErrors) { return g; }
            Terms(hz, out var e00, out var e11, out var e10e01, out _, out _, out var e22);
            if(TwoPortOn)
            {
                TwoPort(hz, out var s11, out var s21, out var s22);
                g = s11 + s21 * s21 * e22 / (Complex.One - s22 * e22);
            }
            return e00 + e10e01 * g / (Complex.One - e11 * g);
        }

        public Complex MeasuredS21(double hz)
        {
            var t = S21(hz);
            if(!BridgeErrors) { return t; }
            Terms(hz, out _, out var e11, out _, out var e30, out var e10e32, out var e22);
            if(TwoPortOn)
            {
                TwoPort(hz, out var s11, out var s21, out var s22);
                return e30 + e10e32 * s21 / ((Complex.One - e11 * s11) * (Complex.One - e22 * s22) - e11 * e22 * s21 * s21);
            }
            // a DUT on CH1 is matched at both ends here (thru, attenuator): S11 = S22 = 0
            return e30 + e10e32 * t / (Complex.One - e11 * e22 * t * t);
        }

        private static void Terms(double hz, out Complex e00, out Complex e11, out Complex e10e01, out Complex e30, out Complex e10e32, out Complex e22)
        {
            var f = Math.Max(hz, 1e3) / 1e9;                    // in GHz
            var w = 2 * Math.PI * hz;
            const double c = 299792458.0;
            double Db(double db) => Math.Pow(10, db / 20);
            e00 = Complex.FromPolarCoordinates(Db(-40 + 20 * Math.Min(f, 1.5)), 2.1 + 3.0 * f);
            e11 = Complex.FromPolarCoordinates(Db(-25 + 11 * Math.Min(f, 1.5)), -0.7 - 4.0 * f);
            e10e01 = Complex.FromPolarCoordinates(0.9 - 0.3 * Math.Min(f, 1.0), -2 * w * 0.060 / c);
            e30 = Complex.FromPolarCoordinates(Db(-90 + 30 * Math.Min(f, 1.5)), 0.4);
            e10e32 = Complex.FromPolarCoordinates(0.85 - 0.3 * Math.Min(f, 1.0), -w * 0.120 / c);
            e22 = Complex.FromPolarCoordinates(Db(-22 + 8 * Math.Min(f, 1.5)), 1.3 + 2.0 * f);
        }

        private static double D(string[] a, int i) => i < a.Length ? double.Parse(a[i], System.Globalization.CultureInfo.InvariantCulture) : 0;

        private string port0, port1, coax = "off", between = "none";
    }
}
