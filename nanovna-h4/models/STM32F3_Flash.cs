// NanoVNA-H4 Renode model. GPLv3 or later (nanovna-h4/LICENSE); uses the Renode API (MIT).
//
// STM32F303 embedded flash (RM0316 section 4): the flash interface and, for the part of the
// array the firmware writes, the array itself.
//
// STM32F3_Flash, the interface: ACR (latency, prefetch), KEYR (unlock with 45670123h then
// CDEF89ABh; a wrong key locks it until reset), OPTKEYR, SR (BSY, PGERR, WRPRTERR, EOP), CR (PG,
// PER, MER, STRT, LOCK, EOPIE), AR, OBR, WRPR. Page erase (2 KB) and mass erase fill with FFh.
//
// STM32F3_FlashArray, the data part of the array (the H4's storage, which holds no code). It
// takes writes only as the interface allows (RM0316 4.2.3):
//   * half-word writes while CR.PG is set and the interface is unlocked; each sets EOP;
//   * a half-word that is not erased (FFFFh) is not programmed, and PGERR is set, unless the
//     value written is 0000h;
//   * byte and word writes, and writes without PG, are refused (the chip answers with a bus
//     error) and logged as errors: firmware that does them is wrong.
// Its contents are kept in a file (ImagePath), written through on every change, so calibrations
// and settings survive a restart as they survive a power cycle.
// The code part of the flash stays a MappedMemory: the firmware only reads and executes it.
//
using System;
using System.IO;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.MTD
{
    public class STM32F3_Flash : BasicDoubleWordPeripheral, IKnownSize
    {
        public STM32F3_Flash(IMachine machine, MappedMemory flash, STM32F3_FlashArray storage) : base(machine)
        {
            this.flash = flash;
            this.storage = storage;
            storage.Interface = this;

            Registers.ACR.Define(this, 0x00000030)
                .WithValueField(0, 3, name: "LATENCY")
                .WithFlag(3, name: "HLFCYA")
                .WithFlag(4, name: "PRFTBE")
                .WithFlag(5, FieldMode.Read, valueProviderCallback: _ => true, name: "PRFTBS")
                .WithReservedBits(6, 26);

            Registers.KEYR.Define(this)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, v) => Key((uint)v), name: "FKEYR");

            Registers.OPTKEYR.Define(this)
                .WithValueField(0, 32, FieldMode.Write, name: "OPTKEYR");

            Registers.SR.Define(this)
                .WithFlag(0, FieldMode.Read, valueProviderCallback: _ => false, name: "BSY")
                .WithReservedBits(1, 1)
                .WithFlag(2, out pgErr, FieldMode.Read | FieldMode.WriteOneToClear, name: "PGERR")
                .WithReservedBits(3, 1)
                .WithFlag(4, out wrprtErr, FieldMode.Read | FieldMode.WriteOneToClear, name: "WRPRTERR")
                .WithFlag(5, out eop, FieldMode.Read | FieldMode.WriteOneToClear, name: "EOP")
                .WithReservedBits(6, 26);

            Registers.CR.Define(this, 0x00000080)
                .WithFlag(0, out pg, name: "PG")
                .WithFlag(1, out per, name: "PER")
                .WithFlag(2, out mer, name: "MER")
                .WithReservedBits(3, 1)
                .WithFlag(4, name: "OPTPG")
                .WithFlag(5, name: "OPTER")
                .WithFlag(6, FieldMode.Read | FieldMode.Set, name: "STRT", valueProviderCallback: _ => false, writeCallback: (_, v) => { if(v) { Start(); } })
                .WithFlag(7, out locked, FieldMode.Read | FieldMode.Set, name: "LOCK")
                .WithReservedBits(8, 1)
                .WithFlag(9, name: "OPTWRE")
                .WithFlag(10, name: "ERRIE")
                .WithReservedBits(11, 1)
                .WithFlag(12, name: "EOPIE")
                .WithFlag(13, name: "OBL_LAUNCH")
                .WithReservedBits(14, 18);

            Registers.AR.Define(this)
                .WithValueField(0, 32, out address, FieldMode.Write, name: "FAR");

            Registers.OBR.Define(this, 0x00FF0000).WithValueField(0, 32, FieldMode.Read, name: "OBR");
            Registers.WRPR.Define(this, 0xFFFFFFFF).WithValueField(0, 32, FieldMode.Read, name: "WRPR");
        }

        public override void Reset()
        {
            base.Reset();
            keyStep = 0;
            keyLocked = false;
        }

        public long Size => 0x400;

        // for the array: may it program now?
        internal bool Programming => pg.Value && !locked.Value;
        internal void ProgramDone(bool ok)
        {
            if(ok) { eop.Value = true; } else { pgErr.Value = true; }
        }

        private void Key(uint value)
        {
            if(keyLocked) { this.Log(LogLevel.Error, "KEYR written after a wrong key: bus error until reset"); return; }
            if(keyStep == 0 && value == Key1) { keyStep = 1; return; }
            if(keyStep == 1 && value == Key2) { keyStep = 0; locked.Value = false; return; }
            this.Log(LogLevel.Error, "Wrong flash key 0x{0:X8}: the interface stays locked until reset", value);
            keyStep = 0;
            keyLocked = true;
        }

        private void Start()
        {
            if(locked.Value) { this.Log(LogLevel.Error, "STRT while the flash interface is locked"); wrprtErr.Value = true; return; }
            if(mer.Value)
            {
                Fill(0, flash.Size);
                storage.EraseAll();
            }
            else if(per.Value)
            {
                var a = (long)address.Value & ~(PageSize - 1);
                if(storage.Contains(a)) { storage.ErasePage(a); }
                else if(a >= FlashBase && a < FlashBase + flash.Size) { Fill(a - FlashBase, PageSize); }
                else { this.Log(LogLevel.Error, "Page erase outside the flash: 0x{0:X8}", address.Value); return; }
            }
            eop.Value = true;
        }

        private void Fill(long offset, long length)
        {
            var ff = new byte[length];
            for(var i = 0; i < ff.Length; i++) { ff[i] = 0xFF; }
            flash.WriteBytes(offset, ff, 0, ff.Length);
        }

        private readonly MappedMemory flash;
        private readonly STM32F3_FlashArray storage;
        private int keyStep;
        private bool keyLocked;
        private IFlagRegisterField pgErr, wrprtErr, eop, pg, per, mer, locked;
        private IValueRegisterField address;

        private const uint Key1 = 0x45670123;
        private const uint Key2 = 0xCDEF89AB;
        private const long FlashBase = 0x08000000;
        internal const long PageSize = 0x800;

        private enum Registers
        {
            ACR = 0x00, KEYR = 0x04, OPTKEYR = 0x08, SR = 0x0C, CR = 0x10, AR = 0x14, OBR = 0x1C, WRPR = 0x20,
        }
    }

    public class STM32F3_FlashArray : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public STM32F3_FlashArray(IMachine machine, long baseAddress, long size)
        {
            this.baseAddress = baseAddress;
            data = new byte[size];
            Fill();
        }

        public long Size => data.Length;

        public STM32F3_Flash Interface { get; set; }

        // The file that keeps the contents between runs. Loaded when set (created erased if missing).
        public string ImagePath
        {
            get => imagePath;
            set
            {
                imagePath = value;
                if(File.Exists(value) && new FileInfo(value).Length == data.Length) { data = File.ReadAllBytes(value); }
                else { Fill(); Save(); }
            }
        }

        public void Reset() { /* flash keeps its contents */ }

        public byte ReadByte(long offset) => data[offset];
        public ushort ReadWord(long offset) => (ushort)(data[offset] | (data[offset + 1] << 8));
        public uint ReadDoubleWord(long offset) => (uint)(ReadWord(offset) | (ReadWord(offset + 2) << 16));

        public void WriteByte(long offset, byte value) => Refuse(offset, 1, value);
        public void WriteDoubleWord(long offset, uint value) => Refuse(offset, 4, value);

        public void WriteWord(long offset, ushort value)
        {
            if(Interface == null || !Interface.Programming)
            {
                Refuse(offset, 2, value);
                return;
            }
            var old = ReadWord(offset);
            if(old != 0xFFFF && value != 0x0000)
            {
                this.Log(LogLevel.Warning, "Programming 0x{0:X8} = 0x{1:X4} over 0x{2:X4}, not erased: PGERR", baseAddress + offset, value, old);
                Interface.ProgramDone(false);
                return;
            }
            data[offset] = (byte)value;
            data[offset + 1] = (byte)(value >> 8);
            Interface.ProgramDone(true);
            Save();
        }

        internal bool Contains(long address) => address >= baseAddress && address < baseAddress + data.Length;

        internal void ErasePage(long address)
        {
            var off = (address - baseAddress) & ~(STM32F3_Flash.PageSize - 1);
            for(var i = 0; i < STM32F3_Flash.PageSize; i++) { data[off + i] = 0xFF; }
            Save();
        }

        internal void EraseAll()
        {
            Fill();
            Save();
        }

        private void Refuse(long offset, int width, uint value)
        {
            this.Log(LogLevel.Error, "{0}-byte write 0x{1:X} to flash 0x{2:X8}{3}: bus error on the chip, ignored",
                width, value, baseAddress + offset, Interface != null && Interface.Programming ? "" : " without PG (or locked)");
        }

        private void Fill()
        {
            for(var i = 0; i < data.Length; i++) { data[i] = 0xFF; }
        }

        private void Save()
        {
            if(imagePath != null) { File.WriteAllBytes(imagePath, data); }
        }

        private readonly long baseAddress;
        private byte[] data;
        private string imagePath;
    }
}
