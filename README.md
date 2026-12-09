# Bare-Metal Pulse Oximeter: STM32F407

A pulse oximeter built on an **STM32F407 (ARM Cortex-M4)** with **no HAL, no CubeMX code and no vendor libraries**. Every layer, from the memory-mapped register definitions to the sensor and display drivers, is written from scratch in C against the reference manual and the component datasheets.

The device reads raw red and infrared photoplethysmography (PPG) samples from a **MAX30102** optical sensor over **I2C**, estimates blood-oxygen saturation (SpO2) with integer-only signal processing, and displays the result on an **SSD1306 128×64 OLED** over **SPI**.

<!-- TODO: photo of the hardware setup and video of the display reading -->
<!-- Hardware setup image -->

---

## Highlights

- **Two device drivers** built on GPIO, I2C and SPI peripheral drivers:
  - **MAX30102**: register-level init, FIFO circular-buffer handling, 18-bit sample unpacking and SpO2 estimation.
  - **SSD1306**: SPI command/data protocol, a framebuffer, and a hand-made 16×24 pixel digit font.
- **Integer-only DSP**: moving-average filtering and fixed-point ratio-of-ratios SpO2 calculation, with no floating-point maths.
- **Interrupt handling**: an EXTI0 interrupt on the user button powers the display down (screen off, charge pump off).

---

## Hardware

| Component | Part | Interface |
|---|---|---|
| Microcontroller | STM32F407VGT6 (STM32F4 Discovery board) | |
| Pulse-oximetry sensor | Maxim MAX30102 (red + IR LEDs, 18-bit ADC) | I2C2, Standard Mode (100 kHz) |
| Display | SSD1306 128×64 monochrome OLED | SPI2, 4 MHz, Mode 0 |
| User input | On-board user button | EXTI0, rising edge |

### Pin map

| Signal | MCU pin | Configuration |
|---|---|---|
| I2C2 SCL → MAX30102 | PB10 | AF4, open-drain |
| I2C2 SDA → MAX30102 | PB11 | AF4, open-drain |
| SPI2 SCK → SSD1306 | PB13 | AF5, push-pull |
| SPI2 MOSI → SSD1306 | PB15 | AF5, push-pull |
| SSD1306 CS | PB12 | GPIO output (software NSS) |
| SSD1306 D/C | PC0 | GPIO output |
| SSD1306 RESET | PC5 | GPIO output |
| User button | PA0 | EXTI0 interrupt |

<!-- TODO: add a wiring diagram / schematic -->

---

## Software architecture

The firmware is layered so that each level depends only on the one below it:

```
┌───────────────────────────────────────────────────────────┐
│  Application                     Src/main.c               │
│  pin/peripheral setup, sampling loop, button ISR          │
├─────────────────────────────┬─────────────────────────────┤
│  MAX30102 driver            │  SSD1306 driver             │
│  FIFO read, filtering, SpO₂ │  framebuffer, font, render  │
├─────────────────────────────┼─────────────────────────────┤
│  I2C driver                 │  SPI driver     GPIO driver │
├─────────────────────────────┴─────────────────────────────┤
│  Device header: stm32f407xx.h                             │
│  register maps, base addresses, RCC/NVIC/EXTI macros      │
├───────────────────────────────────────────────────────────┤
│  Hardware: STM32F407 (Cortex-M4)                          │
└───────────────────────────────────────────────────────────┘
```

### Design patterns used

- **Handle + config structs.** Each peripheral and device is described by a `*_Handle_t` holding a pointer to its register block and a `*_Config_t` with user settings, the same idea as vendor HALs, implemented independently. The device drivers compose lower-level handles; for example `MAX30102_Handle_t` owns an `I2C_Handle_t`, and `SSD1306_Handle_t` owns an `SPI_Handle_t` plus its control-pin `GPIO_Handle_t`s.
- **Register-map structs over raw pointers.** Peripherals are accessed through `volatile` struct overlays (`GPIO_RegDef_t`, `SPI_RegDef_t`, `I2C_RegDef_t`, …) placed at their base addresses.
- **Encapsulation with `static`.** Internal helpers such as `ReadRegister`, `ReadSample`, `MovingAverageFilter`, `BufferDrawChar` and the I2C start/address-phase routines are file-scoped. Only the public API is exported in the headers.
- **Event callbacks.** The interrupt-driven SPI and I²C paths report completion and errors through `*_ApplicationEventCallback` hooks, which keeps the drivers independent of the application.

---

## Driver details

### GPIO (`stm32f407xx_gpio_driver.c`)
- Mode, speed, pull-up/pull-down, output type and alternate-function configuration.
- Peripheral clock gating through RCC.
- External interrupts: EXTI edge selection, SYSCFG port mapping, NVIC enable and priority configuration.

### SPI (`stm32f407xx_spi_driver.c`)
- Master and slave modes; full-duplex, half-duplex and simplex RX-only bus configurations.
- Configurable clock prescaler, CPOL/CPHA, 8/16-bit frames, software slave management (SSM/SSI/SSOE).
- Blocking send/receive plus interrupt-driven TX/RX with TXE, RXNE and overrun (OVR) handling.

### I²C (`stm32f407xx_i2c_driver.c`)
- Standard (100 kHz) and Fast Mode (200/400 kHz) with duty-cycle selection; CCR and TRISE computed from the APB1 clock.
- Master transmit/receive with **repeated-start** support, which register reads need (write the register address, then repeated-start into a read).
- Handling of the STM32F4 single-byte and multi-byte receive sequences (ACK/NACK and STOP timing).
- Interrupt-driven master TX/RX, event (`EV`) and error (`ER`) IRQ handlers covering BERR, ARLO, AF, OVR and TIMEOUT.
- Bus utilities: an address scan and a bus wake-up transaction to bring the sensor to a known state after power-up.

### MAX30102 (`max30102_driver.c`)
- Verifies the part ID, issues a soft reset and polls until the reset bit clears.
- Configures the FIFO (4-sample on-chip averaging, rollover enabled), SpO₂ mode, 100 Hz sample rate, 411 µs pulse width (18-bit resolution) and LED currents.
- **FIFO reads:** computes the number of pending samples from the hardware read/write pointers, including **wrap-around in the 32-entry circular FIFO**. It then burst-reads 6 bytes per sample and unpacks two **18-bit** values (red and IR) from 3 bytes each.
- Keeps a **sliding window of 100 samples** (about 1 second) per channel. Older samples shift out as new ones arrive.

### SSD1306 (`ssd1306_driver.c`)
- Hardware reset sequence followed by an initialisation command table (clock divide, multiplex, charge pump, horizontal addressing, segment/COM remap, contrast, pre-charge, VCOMH).
- Command and data modes selected with the D/C line; chip select driven in software.
- A 1 KB **framebuffer** (128 × 64 / 8) pushed to GDDRAM in one SPI burst.
- A custom **16×24 pixel font** (digits 0–9 and `%`) stored in page-major format so it matches the display's memory layout.
- Power-down routine that turns off the display and charge pump.

---

## SpO2 algorithm

SpO2 is estimated with the standard **ratio-of-ratios** method. Oxygenated and deoxygenated haemoglobin absorb red (~660 nm) and infrared (~880 nm) light differently, so the ratio of the pulsatile (AC) to static (DC) parts of each signal tracks oxygen saturation.

1. **Filter:** apply a 4-point moving average to each channel to suppress high-frequency noise.
2. **Extract AC and DC:** AC = peak-to-peak amplitude over the window; DC = mean over the window.
3. **Ratio:**

   $$R = \frac{AC_{red} / DC_{red}}{AC_{IR} / DC_{IR}}$$

4. **Linear calibration:** $SpO_2 \approx 110 - 25R$, clamped to 0–100 %.

All of this runs in **fixed-point integer arithmetic**. Intermediate ratios are scaled by 10^4 and 10^2 to keep precision without using the FPU, and divide-by-zero cases are guarded.

> **Disclaimer:** this is an educational project and **not a medical device**. The linear calibration is a common empirical approximation and has not been checked against a reference oximeter.

---

## Engineering challenges and lessons learned

<!-- TODO: expand each point with what you actually observed and how you debugged it (logic analyser captures, register dumps, etc.). Interviewers ask about these. -->

- **I2C repeated starts and STM32F4 receive quirks.** Reading a MAX30102 register needs a write followed by a repeated-start read. The STM32F4 I2C peripheral also needs ACK disabling and STOP generation at exact points in the 1-byte and N-byte receive sequences, otherwise the bus hangs or the last byte is lost.
- **Sensor bring-up on the bus.** A dummy addressing transaction (`I2C_WakeupBus`) was added before initialisation so the sensor and bus reach a known state after power-up.
- **Circular FIFO arithmetic.** The MAX30102's FIFO pointers wrap at 32, so the number of available samples has to be computed modulo the FIFO depth.
- **Bit-level data packing.** Each sample arrives as 3 bytes with an 18-bit payload, so the driver shifts the bytes together and masks the result.
- **Display memory layout.** SSD1306 GDDRAM is organised in 8-pixel vertical "pages", so the font bitmaps and the framebuffer indexing are designed around that layout.
- **No floating point.** Integer scaling keeps the SpO2 calculation deterministic and cheap.

---

## Project status

| Component | Status |
|---|---|
| Device header (`stm32f407xx.h`) | ✅ Complete |
| GPIO driver | ✅ Complete, tested |
| SPI driver | ✅ Complete, tested with SSD1306 |
| I2C driver | ✅ Complete, tested with MAX30102 |
| SSD1306 driver | ✅ Complete, rendering verified on hardware |
| MAX30102 driver | ✅ Complete, tested on hardware |
| Sensor ↔ display integration | 🚧 In progress |

### Roadmap
- [ ] Integrate the live SpO2 reading with the OLED display.
- [ ] Heart-rate (BPM) calculation from IR peak detection.
- [ ] Finger-presence detection using the IR DC level.
- [ ] Replace busy-wait delays with a SysTick-based timebase.
- [ ] Move sampling to the MAX30102 `INT` pin (FIFO-almost-full interrupt) instead of polling.
- [ ] DMA for SPI framebuffer transfers.
- [ ] Error handling and timeouts on all blocking I2C waits.
- [ ] Low-power mode (sensor shutdown plus MCU sleep) on button press.
- [ ] Calibrate against a commercial pulse oximeter.

---

## Repository structure

```
.
├── drivers/
│   ├── Inc/
│   │   ├── stm32f407xx.h               # MCU device header (registers, base addresses, macros)
│   │   ├── stm32f407xx_gpio_driver.h
│   │   ├── stm32f407xx_spi_driver.h
│   │   ├── stm32f407xx_i2c_driver.h
│   │   ├── max30102_driver.h
│   │   └── ssd1306_driver.h
│   └── Src/
│       ├── stm32f407xx_gpio_driver.c
│       ├── stm32f407xx_spi_driver.c
│       ├── stm32f407xx_i2c_driver.c
│       ├── max30102_driver.c
│       └── ssd1306_driver.c
├── Src/
│   ├── main.c                          # application entry point
│   ├── syscalls.c, sysmem.c            # newlib stubs (generated)
├── Startup/startup_stm32f407vgtx.s     # vector table and reset handler (generated)
├── Inc/                                # CMSIS core headers
├── STM32F407VGTX_FLASH.ld              # linker scripts
└── STM32F407VGTX_RAM.ld
```

---

## Building and flashing

**Toolchain:** STM32CubeIDE (GCC `arm-none-eabi`), ST-LINK/V2 (on-board on the Discovery board).

1. Clone the repository.
2. In STM32CubeIDE: **File -> Import -> Existing Projects into Workspace** and select the repository folder.
3. Build the project (**Project -> Build Project**).
4. Connect the Discovery board over USB and run the `PulseOximeter` debug configuration to flash and debug.

The system runs from the default **16 MHz HSI** clock. SPI2 runs at 4 MHz and I2C2 at 100 kHz.

---

## References

- STMicroelectronics **RM0090**: STM32F405/407 Reference Manual
- STMicroelectronics **STM32F407xx Datasheet**
- Maxim Integrated **MAX30102 Datasheet**: High-Sensitivity Pulse Oximeter and Heart-Rate Sensor
- Solomon Systech **SSD1306 Datasheet**: 128x64 OLED Driver Controller
- ARM **Cortex-M4 Devices Generic User Guide** (NVIC)

---

## Author

**Himeth Aluthwala**
Email: himethaluthwala@gmail.com 
LinkedIn: [Himeth Aluthwala](https://www.linkedin.com/in/himeth-aluthwala-b7b8ab27a/)
