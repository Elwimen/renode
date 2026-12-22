# NanoVNA-H4 in Renode

Runs NanoVNA-H4 firmware **exactly as it is built for the unit** in [Renode](https://renode.io).
The firmware never knows it is in a simulator: there are no simulator builds and no `#ifdef`s.
Everything the hardware does is modelled on the Renode side: the real binary runs on an emulated
STM32F303, so start-up, ChibiOS, interrupts, DMA, the drivers and the measurement path all run as
they do on the unit. Written for [GrimoireVNA](https://github.com/Elwimen/GrimoireVNA); the models
follow the chips' datasheets, not one firmware.

This folder lives in the `nanovna-h4` branch of [Elwimen/renode](https://github.com/Elwimen/renode),
a fork of Renode; GrimoireVNA takes that branch as its submodule `third_party/renode`. A window
with the screen, the jog, the touch panel and parts on the ports is
[renode-nanovna-bench](https://github.com/Elwimen/renode-nanovna-bench).

## Renode

The branch's `src/Infrastructure` points at
[Elwimen/renode-infrastructure](https://github.com/Elwimen/renode-infrastructure) `nanovna-h4`,
which carries fixes to Renode itself, found with this firmware:

| Fix | What was wrong |
|---|---|
| NVIC: ICSR.RETTOBASE | Always read 0. ChibiOS reads it on interrupt exit to switch threads, so a thread woken by an interrupt never ran again. |
| STM32F7_I2C: TXE | Read 0 while TXIS asked for the next byte. Drivers that poll TXE (as NanoVNA-D's does) hung on the first transfer. |
| STM32_GPIOPort: input levels | A write to ODR set every pin, inputs too. The firmware writes ODR = FFFFh at start-up, so every button read as pressed. |
| USBEndpoint.EnqueuePacket | Added, for transaction-level USB device models. |

Build it once, at the top of this repository (needs the .NET 8 SDK, CMake and a C compiler):

```
git submodule update --init --recursive
./build.sh
```

## Run

From this folder (`nanovna-h4/`):

```
run1.sh 4                                  # 4 s of virtual time, headless, then a log summary
EXTRA='spi1.bus.lcd SaveScreenshot @/tmp/h4.png;' run1.sh 4
../renode scripts/h4.resc                  # interactive, with Renode's display window
../renode -e '$elf=@/path/to/firmware.elf; $viewRotation=0; i @scripts/h4.resc'
```

`$elf` defaults to GrimoireVNA's build (`firmware/build/grimoire.elf` of the checkout this Renode is
a submodule of). `$viewRotation` is how the unit is held: 90 (the default) for GrimoireVNA's
portrait screens, 0 for landscape firmware such as NanoVNA-D. The flash storage and the SD card are
kept between runs in `out/flash_storage.bin` and `out/sd.img` (`$flashImage`, `$sdImage`).

GrimoireVNA's regression check (`tools/renode/check.sh` there) drives this simulation through a
fixed script of jog, touch, USB shell and calibration steps and compares screen hashes and readings
with golden values.

In the Renode monitor:

| Command | Does |
|---|---|
| `spi1.bus.lcd SaveScreenshot @file.png` | the screen as a PNG |
| `spi1.bus.lcd ViewRotation 90` | how the unit is held (90 = portrait, as GrimoireVNA draws) |
| `gpioPortA OnGPIO 2 true` / `false` | jog push pressed / released (1 = lever down, 3 = lever up) |
| `adc2 TouchPixel x y` / `adc2 TouchRelease` | press at a pixel of the picture as viewed (screenshot coordinates) |
| `adc2 TouchPress fx fy` | press at fractions of the panel's layers |
| `i2c1.codec Port0 "open"` | what is on CH0: `open`, `short`, `load`, `z R X`, `rlc R L C`, `gamma mag deg` |
| `i2c1.codec Port1 "thru"` | what is on CH1: `thru`, `none`, `atten dB` |
| `i2c1.codec Coax "both"` | a 15 cm 50-ohm coax (`CoaxLength` m, `CoaxVf`): `off`, `port0` (Port0's part at its far end), `port1`, `both` (from port to port, the thru) |
| `i2c1.codec Between "lpf 30e6 5"` | a two-port from port to port: `none`, `coax`, `atten dB`, `lpf fc order`, `hpf fc order`, `bpf f0 bw order` (Butterworth LC ladders); `BetweenLoss dB` adds a matched pad; `BetweenDb hz` prints its S21 and S11 |
| `i2c1.codec Status` | codec frame rate and the mixing products it delivers |
| `usb HostEnumerate`, `usb HostSerialWrite "info\r"`, `usb HostSerialRead` | the built-in USB host: enumerate, then use the serial shell |
| `usb HostStorageInquiry` / `Capacity` / `Ready` / `Eject`, `usb HostStorageStatus` | the same host with the unit as a USB drive (after `HostEnumerate`): commands are queued and run in virtual time; the status counts what passed, failed, differed, and wrong data toggles |
| `usb HostStorageCompare lba n @card.img`, `usb HostStorageWrite lba @file`, `usb HostStorageWriteChanges @before.img @after.img` | read sectors and compare them with an image; write; write what differs between two images of the card (a file copied by a PC), then read it back |
| `usb HostStorageReadCut lba n packets [us]`, `usb HostStorageResetAfter n` with `HostStorageResetHere` from a CPU hook | a reset inside a read, then the reset recovery |
| `usb HostConnected false` | unplugged: after 3 ms the device sees a suspend |
| `dac BacklightPercent`, `adc2 TriggerRateHz` | the backlight level; how often TIM3 triggers the touch ADC |
| `i2c1.si5351 Frequencies` | the PLLs and outputs as set in the clock chip's registers |
| `spi1.bus.lcd Tracing true`, `spi1.bus.lcd TakeTrace` | record every LCD memory write (window, pixels); `TraceDirectory @dir` also saves each write's bytes |
| `spi1.bus.lcd DumpWindow @f.bin c0 c1 r0 r1`, `spi1.bus.lcd DumpPicture @f.raw` | the LCD memory as the controller would read it back; the picture as raw RGB565 |

## Models

| Part | Model | Notes |
|---|---|---|
| Core, NVIC, flash, RAM, CCM | Renode | Flash also mapped at 0, as when booting from flash. System memory holds the unique ID and VREFINT_CAL. |
| RCC | `STM32F3_RCC.cs` | Ready flags follow enables; the backup domain survives reset. |
| Flash interface | `STM32F3_Flash.cs` | Unlock keys, page and mass erase. |
| DMA1 | `STM32F3_DMA.cs` | Channel type, request lines from the peripherals, CNDTR counts down, circular mode, HT / TC. |
| SPI1, SPI2 / I2S2 | `STM32F3_SPI.cs` | FIFO, packing, DMA requests, OVR; I2S slave receive. |
| ST7796S LCD | `ST7796S.cs` | From the controller's datasheet: GRAM, MADCTL, CASET / RASET / RAMWR / RAMRD, CS and D/C pins. |
| ADC1 / ADC2, touch panel | `STM32F3_ADC12.cs` | Calibration, sequences, analog watchdog; the panel's voltages follow the GPIO pins the firmware drives. |
| Si5351, TLV320AIC3204, what is on the ports | `H4_I2CDevices.cs` | Frequencies from the clock chip's registers, the codec's frame rate from its registers (192 kHz), every in-band mixing product of the odd harmonics. |
| Flash storage | `STM32F3_Flash.cs` (`STM32F3_FlashArray`) | Programming only with PG set and unlocked, half-words only, no overwriting of unerased data (PGERR). Kept in `out/flash_storage.bin` between runs. |
| SD card | Renode `SDCard` (SPI mode) behind Renode's `SPIMultiplexer` | Shares SPI1 with the LCD by chip select (PB6, PB11). A 256 MB FAT32 image in `out/sd.img`, kept between runs (`make_sd.sh`). |
| USB | `STM32F3_USB.cs` | The USB FS device at transaction level: EPnR, packet memory, SETUP / OUT / IN with VALID / NAK / STALL, bus reset when D+ is connected, SOF every ms. Host side: USB/IP or a built-in host. |
| DAC1 | `STM32F3_DAC.cs` | Channel 2 sets the backlight. |
| GPIO, EXTI, SYSCFG, TIM2 / 3, USART1, I2C1, RTC, PWR | Renode | TIM3 also paces the touch ADC (EXT4 trigger). |

The reflection bridge and receivers add the classic error terms (directivity, source match,
tracking; isolation, transmission tracking, load match on CH1), plausible for a NanoVNA-class bridge
but not measured on a unit (`i2c1.codec BridgeErrors false` turns them off). The check calibrates
through the shell (OPEN, SHORT, LOAD, THRU, isolation) and reads a 25-ohm load: -0.3333 at every
point, against -1/3; uncalibrated it reads about -0.30 + 0.01j.

The touch panel reads, at the screen's calibration corners, what the firmware's default touch
calibration expects, so a pixel in a screenshot is where `adc2 TouchPixel` presses.
USART1 on a host pseudo-terminal: `scripts/uart.resc`.

USB drive mode is checked with the built-in host (CDC and mass storage). Giving it to a PC over USB/IP
is not checked yet.

## USB on the PC

```
../renode scripts/usbip.resc        # then `start` in the monitor
./usbip_client.py list              # no root needed
./usbip_client.py shell version info   # the shell over USB/IP
sudo modprobe vhci-hcd && sudo usbip attach -r 127.0.0.1 -b 1-0   # with the usbip tools: /dev/ttyACM*
```

## Findings

- TIM3, the touch-sampling timer, runs about 11 times faster than its code says. `initTimers()`
  sets `TIM3->PSC = STM32_TIMCLK1 / 1000 - 1` = 71,999 for a "1 kHz tick", but TIM3's prescaler
  has 16 bits, so the chip keeps 6,463: the 10 ms period is about 0.9 ms (touch sampled at
  1,114 Hz, not 100 Hz). Inherited from NanoVNA-D's `hardware.c`. Measured here as
  `adc2 TriggerRateHz`.
