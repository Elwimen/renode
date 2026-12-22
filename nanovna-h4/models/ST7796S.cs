// NanoVNA-H4 Renode model. GPLv3 or later (nanovna-h4/LICENSE); uses the Renode API (MIT).
//
// Sitronix ST7796S LCD controller on a 4-wire SPI bus (NanoVNA-H4: 320x480 panel, mounted
// landscape). Modelled from the controller's side, not the firmware's:
//
//  * GPIO inputs: 1 = D/CX (low = command, high = data), 2 = RESX (active low). Chip select
//    comes from the bus: on a shared bus an SPIMultiplexer passes bytes only while CSX is low
//    and calls FinishTransmission when CSX goes high, which ends the current command, as on the
//    controller. GPIO input 0 can still be wired to CSX directly when the LCD is alone on a bus.
//  * Frame memory (GRAM) of 320 columns x 480 rows, RGB565. CASET / RASET set the window,
//    RAMWR (2Ch) and RAMWRC (3Ch) stream pixels in, RAMRD (2Eh) and RAMRDC (3Eh) stream them
//    out after one dummy byte. MADCTL (36h) MY / MX / MV decide how window addresses map onto
//    GRAM, as in the datasheet's "memory data access control" section; BGR swaps red and blue.
//  * COLMOD (3Ah): 16 bpp (55h) is modelled; other formats are logged.
//  * SLPIN / SLPOUT, DISPON / DISPOFF, INVON / INVOFF, SWRESET and hardware reset.
//  * The visible image is what a viewer sees on the H4: 480 x 320, GRAM row r shown as image
//    column r and GRAM column c as image row c, so MADCTL = MV draws the firmware's (0,0) at the
//    top left. It is shown in Renode's display window and can be saved with SaveScreenshot(path).
//
using System;
using System.IO;
using Antmicro.Renode.Backends.Display;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Video
{
    public class ST7796S : AutoRepaintingVideo, ISPIPeripheral, IGPIOReceiver
    {
        public ST7796S(IMachine machine) : base(machine)
        {
            gram = new ushort[PanelColumns * PanelRows];
            csLow = true; dataMode = true;
            Reconfigure(ImageWidth, ImageHeight, PixelFormat.RGB565);
            HardReset();
        }

        public override void Reset()
        {
            csLow = true; dataMode = true;
            HardReset();
        }

        // ---- pins ---------------------------------------------------------------------------
        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0: // CSX
                csLow = !value;
                if(!csLow) { EndCommand(); }
                break;
            case 1: // D/CX
                dataMode = value;
                break;
            case 2: // RESX, active low: hold in reset while low
                if(!value) { HardReset(); }
                break;
            }
        }

        // ---- SPI ----------------------------------------------------------------------------
        public byte Transmit(byte data)
        {
            if(!csLow)
            {
                return 0xFF;    // not selected: MISO left to the pull-up
            }
            if(!dataMode)
            {
                StartCommand(data);
                return 0xFF;
            }
            return Data(data);
        }

        // CSX high (from the bus multiplexer): the current command ends
        public void FinishTransmission()
        {
            EndCommand();
        }

        // ---- monitor helpers ----------------------------------------------------------------
        public void SaveScreenshot(string path)
        {
            Repaint();
            using(var png = TakeScreenshot().ToPng())
            using(var file = File.Create(path))
            {
                png.CopyTo(file);
            }
        }

        public string Status => $"sleep={sleeping} on={displayOn} inv={inverted} madctl=0x{madctl:X2} colmod=0x{colmod:X2} " +
                                 $"cols={colStart}..{colEnd} rows={rowStart}..{rowEnd} pixelsWritten={pixelsWritten}";

        public ulong PixelsWritten => pixelsWritten;

        // FNV-1a (32 bit) over the visible picture, RGB565 little endian, as tools/sim hashes its
        // screens: a golden value for regression checks.
        public string ScreenHash
        {
            get
            {
                Repaint();
                uint h = 2166136261;
                foreach(var b in buffer) { h ^= b; h *= 16777619; }
                return h.ToString("x8");
            }
        }

        // How a person holds the unit, in degrees clockwise from the H4's normal landscape
        // position: 0 = landscape (the stock NanoVNA-D UI), 90 = turned clockwise for a portrait UI.
        // Only the picture shown and saved turns; the controller and the firmware see no change.
        public int ViewRotation
        {
            get => viewRotation;
            set
            {
                viewRotation = ((value % 360) + 360) % 360 / 90 * 90;
                var portrait = viewRotation == 90 || viewRotation == 270;
                Reconfigure(portrait ? ImageHeight : ImageWidth, portrait ? ImageWidth : ImageHeight, PixelFormat.RGB565);
            }
        }

        protected override void Repaint()
        {
            var outW = Width;
            for(var iy = 0; iy < ImageHeight; iy++)
            {
                for(var ix = 0; ix < ImageWidth; ix++)
                {
                    ushort p = 0;
                    if(displayOn && !sleeping)
                    {
                        // landscape view: image column ix = GRAM row, image row iy = GRAM column
                        p = gram[ix * PanelColumns + iy];
                        if(inverted) { p = (ushort)~p; }
                        if(!bgr) { p = SwapRedBlue(p); }
                    }
                    int ox, oy;
                    switch(viewRotation)
                    {
                    case 90: ox = ImageHeight - 1 - iy; oy = ix; break;
                    case 180: ox = ImageWidth - 1 - ix; oy = ImageHeight - 1 - iy; break;
                    case 270: ox = iy; oy = ImageWidth - 1 - ix; break;
                    default: ox = ix; oy = iy; break;
                    }
                    var o = (oy * outW + ox) * 2;
                    buffer[o] = (byte)p;
                    buffer[o + 1] = (byte)(p >> 8);
                }
            }
        }

        // ---- controller ---------------------------------------------------------------------
        private void HardReset()
        {
            Array.Clear(gram, 0, gram.Length);
            SoftReset();
        }

        private void SoftReset()
        {
            sleeping = true; displayOn = false; inverted = false;
            madctl = 0; colmod = 0x66; bgr = false;
            colStart = 0; colEnd = PanelColumns - 1; rowStart = 0; rowEnd = PanelRows - 1;
            command = -1; paramIndex = 0;
        }

        private void StartCommand(byte cmd)
        {
            EndCommand();
            command = cmd;
            paramIndex = 0;
            switch(cmd)
            {
            case 0x01: SoftReset(); break;                             // SWRESET
            case 0x10: sleeping = true; break;                         // SLPIN
            case 0x11: sleeping = false; break;                        // SLPOUT
            case 0x20: inverted = false; break;                        // INVOFF
            case 0x21: inverted = true; break;                         // INVON
            case 0x28: displayOn = false; break;                       // DISPOFF
            case 0x29: displayOn = true; break;                        // DISPON
            case 0x2C: BeginMemory(true); break;                       // RAMWR
            case 0x3C: BeginMemory(false); break;                      // RAMWRC
            case 0x2E: BeginMemory(true); readDummy = true; break;     // RAMRD
            case 0x3E: BeginMemory(false); readDummy = true; break;    // RAMRDC
            }
        }

        private void EndCommand()
        {
            if(Tracing && (command == 0x2C || command == 0x3C))
            {
                trace.Add($"RAMWR c{colStart}..{colEnd} r{rowStart}..{rowEnd} px{pixelsInCommand} bytes{paramIndex}");
                if(TraceDirectory != null)
                {
                    System.IO.File.WriteAllBytes(System.IO.Path.Combine(TraceDirectory, $"w_{rowStart:D3}.bin"), streamBytes.ToArray());
                }
            }
            streamBytes.Clear();
            command = -1;
            pixelsInCommand = 0;
        }

        // Debugging aid: records every memory write (window and pixel count) while on.
        // Debugging aid: the window's pixels as the controller would read them back (RAMRD order),
        // MSB first, as they were sent.
        public void DumpWindow(string path, int c0, int c1, int r0, int r1)
        {
            var saveC = curCol; var saveR = curRow;
            var cs = colStart; var ce = colEnd; var rs = rowStart; var re = rowEnd;
            colStart = c0; colEnd = c1; rowStart = r0; rowEnd = r1; curCol = c0; curRow = r0;
            var bytes = new System.Collections.Generic.List<byte>();
            for(var n = 0; n < (c1 - c0 + 1) * (r1 - r0 + 1); n++) { var p = ReadPixel(); bytes.Add((byte)(p >> 8)); bytes.Add((byte)p); }
            colStart = cs; colEnd = ce; rowStart = rs; rowEnd = re; curCol = saveC; curRow = saveR;
            System.IO.File.WriteAllBytes(path, bytes.ToArray());
        }

        public void DumpPicture(string path)
        {
            Repaint();
            System.IO.File.WriteAllBytes(path, buffer);
        }

        public bool Tracing { get; set; }
        public string TraceDirectory { get; set; }
        public string TakeTrace()
        {
            var r = string.Join("\n", trace);
            trace.Clear();
            return r;
        }

        private byte Data(byte b)
        {
            var i = paramIndex++;
            switch(command)
            {
            case 0x2A: // CASET: SC[15:8] SC[7:0] EC[15:8] EC[7:0]
                if(i == 0) { colStart = b << 8; } else if(i == 1) { colStart |= b; }
                else if(i == 2) { colEnd = b << 8; } else if(i == 3) { colEnd |= b; }
                return 0xFF;
            case 0x2B: // RASET
                if(i == 0) { rowStart = b << 8; } else if(i == 1) { rowStart |= b; }
                else if(i == 2) { rowEnd = b << 8; } else if(i == 3) { rowEnd |= b; }
                return 0xFF;
            case 0x36: // MADCTL
                if(i == 0) { madctl = b; bgr = (b & 0x08) != 0; }
                return 0xFF;
            case 0x3A: // COLMOD
                if(i == 0)
                {
                    colmod = b;
                    if((b & 0x07) != 0x05) { this.Log(LogLevel.Warning, "COLMOD 0x{0:X2}: only 16 bpp is modelled", b); }
                }
                return 0xFF;
            case 0x2C:
            case 0x3C:
                if(Tracing) { streamBytes.Add(b); }
                if((i & 1) == 0) { pixelHigh = b; } else { WritePixel((ushort)((pixelHigh << 8) | b)); }
                return 0xFF;
            case 0x2E:
            case 0x3E:
                if(readDummy) { readDummy = false; paramIndex = 0; return 0x00; }
                if((i & 1) == 0) { readPixel = ReadPixel(); return (byte)(readPixel >> 8); }
                return (byte)readPixel;
            default:
                return 0xFF;   // parameters of commands that do not change what is shown
            }
        }

        // The memory pointer walks the window in "logical" order: column fastest, then row.
        // MADCTL maps that onto GRAM: MV exchanges the two, MX and MY reverse them.
        private void BeginMemory(bool restart)
        {
            if(restart) { curCol = colStart; curRow = rowStart; }
            paramIndex = 0;
        }

        private int GramIndex()
        {
            var mv = (madctl & 0x20) != 0;
            var mx = (madctl & 0x40) != 0;
            var my = (madctl & 0x80) != 0;
            // logical address space: MV swaps the panel's column and row ranges
            var logicalCols = mv ? PanelRows : PanelColumns;
            var logicalRows = mv ? PanelColumns : PanelRows;
            var c = curCol; var r = curRow;
            if(c < 0 || c >= logicalCols || r < 0 || r >= logicalRows) { return -1; }
            if(mx) { c = logicalCols - 1 - c; }
            if(my) { r = logicalRows - 1 - r; }
            int gc, gr;
            if(mv) { gc = r; gr = c; } else { gc = c; gr = r; }
            return gr * PanelColumns + gc;
        }

        private void Advance()
        {
            if(++curCol > colEnd)
            {
                curCol = colStart;
                if(++curRow > rowEnd) { curRow = rowStart; }
            }
        }

        private void WritePixel(ushort p)
        {
            var idx = GramIndex();
            if(idx >= 0) { gram[idx] = p; }
            pixelsWritten++;
            pixelsInCommand++;
            Advance();
        }

        private ushort ReadPixel()
        {
            var idx = GramIndex();
            var p = idx >= 0 ? gram[idx] : (ushort)0;
            Advance();
            return p;
        }

        private static ushort SwapRedBlue(ushort p)
        {
            return (ushort)(((p & 0x1F) << 11) | (p & 0x07E0) | ((p >> 11) & 0x1F));
        }

        private readonly ushort[] gram;
        private bool csLow, dataMode, sleeping, displayOn, inverted, bgr, readDummy;
        private byte madctl, colmod, pixelHigh;
        private ushort readPixel;
        private int command, paramIndex, colStart, colEnd, rowStart, rowEnd, curCol, curRow;
        private ulong pixelsWritten;
        private int pixelsInCommand;
        private readonly System.Collections.Generic.List<byte> streamBytes = new System.Collections.Generic.List<byte>();
        private readonly System.Collections.Generic.List<string> trace = new System.Collections.Generic.List<string>();
        private int viewRotation;

        private const int PanelColumns = 320;
        private const int PanelRows = 480;
        private const int ImageWidth = 480;
        private const int ImageHeight = 320;
    }
}
