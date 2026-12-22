// NanoVNA-H4 Renode model. GPLv3 or later (nanovna-h4/LICENSE); uses the Renode API (MIT).
//
// STM32F303 RCC (RM0316 section 9.4). Register storage plus the hardware handshakes the
// firmware waits on: each oscillator's ready flag follows its enable bit, CFGR.SWS follows
// CFGR.SW, and BDCR.BDRST clears the backup domain fields. Clock values are not modelled:
// the platform declares the 72 MHz the firmware configures.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class STM32F3_RCC : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32F3_RCC(IMachine machine) : base(machine)
        {
            // CR: HSION (0) / HSIRDY (1), HSEON (16) / HSERDY (17), HSEBYP (18), CSSON (19),
            // PLLON (24) / PLLRDY (25). Reset: HSI on and ready, trim 16.
            Registers.CR.Define(this, 0x00000083)
                .WithFlag(0, out hsiOn, name: "HSION")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => hsiOn.Value, name: "HSIRDY")
                .WithValueField(3, 5, name: "HSITRIM")
                .WithValueField(8, 8, FieldMode.Read, valueProviderCallback: _ => 0x40, name: "HSICAL")
                .WithFlag(16, out hseOn, name: "HSEON")
                .WithFlag(17, FieldMode.Read, valueProviderCallback: _ => hseOn.Value, name: "HSERDY")
                .WithFlag(18, name: "HSEBYP")
                .WithFlag(19, name: "CSSON")
                .WithFlag(24, out pllOn, name: "PLLON")
                .WithFlag(25, FieldMode.Read, valueProviderCallback: _ => pllOn.Value, name: "PLLRDY")
                .WithReservedBits(26, 6);

            // CFGR: SW (1:0), SWS (3:2) mirrors SW; the rest is plain storage.
            Registers.CFGR.Define(this)
                .WithValueField(0, 2, out sw, name: "SW")
                .WithValueField(2, 2, FieldMode.Read, valueProviderCallback: _ => sw.Value, name: "SWS")
                .WithValueField(4, 28, name: "CFGR_rest");

            Registers.CIR.Define(this).WithValueField(0, 32, name: "CIR");
            Registers.APB2RSTR.Define(this).WithValueField(0, 32, name: "APB2RSTR");
            Registers.APB1RSTR.Define(this).WithValueField(0, 32, name: "APB1RSTR");
            Registers.AHBENR.Define(this, 0x00000014).WithValueField(0, 32, name: "AHBENR");
            Registers.APB2ENR.Define(this).WithValueField(0, 32, name: "APB2ENR");
            Registers.APB1ENR.Define(this).WithValueField(0, 32, name: "APB1ENR");

            // BDCR: LSEON (0) / LSERDY (1), LSEBYP (2), LSEDRV (4:3), RTCSEL (9:8), RTCEN (15),
            // BDRST (16) resets the backup domain fields while set. The backup domain survives a
            // system reset on real hardware, so Reset() keeps it (see below).
            Registers.BDCR.Define(this)
                .WithFlag(0, out lseOn, name: "LSEON")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => lseOn.Value, name: "LSERDY")
                .WithFlag(2, out lseByp, name: "LSEBYP")
                .WithValueField(3, 2, out lseDrv, name: "LSEDRV")
                .WithReservedBits(5, 3)
                .WithValueField(8, 2, out rtcSel, name: "RTCSEL")
                .WithReservedBits(10, 5)
                .WithFlag(15, out rtcEn, name: "RTCEN")
                .WithFlag(16, name: "BDRST", writeCallback: (_, v) =>
                {
                    if(v) { lseOn.Value = false; lseByp.Value = false; lseDrv.Value = 0; rtcSel.Value = 0; rtcEn.Value = false; }
                })
                .WithReservedBits(17, 15);

            // CSR: LSION (0) / LSIRDY (1); reset flags (31:24) report a power-on reset.
            Registers.CSR.Define(this, 0x0C000000)
                .WithFlag(0, out lsiOn, name: "LSION")
                .WithFlag(1, FieldMode.Read, valueProviderCallback: _ => lsiOn.Value, name: "LSIRDY")
                .WithReservedBits(2, 22)
                .WithFlag(24, FieldMode.Write, name: "RMVF")
                .WithValueField(25, 7, name: "reset flags");

            Registers.AHBRSTR.Define(this).WithValueField(0, 32, name: "AHBRSTR");
            Registers.CFGR2.Define(this).WithValueField(0, 32, name: "CFGR2");
            Registers.CFGR3.Define(this).WithValueField(0, 32, name: "CFGR3");
        }

        public override void Reset()
        {
            // The backup domain (BDCR) keeps its state across a system reset, as on the chip.
            var lse = lseOn?.Value ?? false; var byp = lseByp?.Value ?? false;
            var drv = lseDrv?.Value ?? 0; var sel = rtcSel?.Value ?? 0; var en = rtcEn?.Value ?? false;
            base.Reset();
            if(lseOn != null) { lseOn.Value = lse; lseByp.Value = byp; lseDrv.Value = drv; rtcSel.Value = sel; rtcEn.Value = en; }
        }

        public long Size => 0x400;

        private IFlagRegisterField hsiOn, hseOn, pllOn, lseOn, lseByp, rtcEn, lsiOn;
        private IValueRegisterField sw, lseDrv, rtcSel;

        private enum Registers
        {
            CR = 0x00, CFGR = 0x04, CIR = 0x08, APB2RSTR = 0x0C, APB1RSTR = 0x10, AHBENR = 0x14,
            APB2ENR = 0x18, APB1ENR = 0x1C, BDCR = 0x20, CSR = 0x24, AHBRSTR = 0x28, CFGR2 = 0x2C,
            CFGR3 = 0x30,
        }
    }
}
