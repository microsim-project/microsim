# Supported hardware

Firmware that uses something that is not modelled stops the run with a fault
that names it. The documentation of each crate has the detail. Some chips and
parts have a page of their own, with their pins, their parameters and what is
not modelled: the [ATmega328P](../avr/docs/atmega328p.md), the chips of the
tinyAVR 2-series, such as the [ATtiny1624](../avr/docs/attiny1624.md), the
[STM32C031](../stm32/docs/stm32c031.md) and the
[74HC595](../parts/docs/74hc595.md).

## Chips

Where a table says "some peripherals", the documentation of the chip's module in
its crate lists those that have a model. An empty cell means that no gap is
known.

### Microchip AVR, in `microsim-avr`

| Chip | Not modelled |
|---|---|
| [ATmega328P][atmega328p], [ATmega168P][atmega168p] | the input capture's noise canceler, the TWI's arbitration and bus errors |
| [ATmega32U4][atmega32u4] | the ADC's temperature sensor, the TWI's arbitration and bus errors |
| [ATmega2560][atmega2560] | the input capture's noise canceler, the TWI's arbitration and bus errors |
| [ATmega16U2][atmega16u2] | the comparator's digital input disable, the watchdog's clock dividers above 7, the unique serial number, direct drive and reading of D+ and D- |
| ATtiny4, ATtiny5, ATtiny9, [ATtiny10][attiny10] | |
| [ATtiny20][attiny20] | the TWI's collisions, the comparator's hysteresis, the hardware for touch sensing |
| [ATtiny40][attiny40] | the TWI's collisions, the comparator's hysteresis, the hardware for touch sensing |
| [ATtiny102][attiny102], [ATtiny104][attiny104] | self-programming |
| [ATtiny13A][attiny13a] | |
| ATtiny2313A, [ATtiny4313][attiny4313] | |
| ATtiny24A, ATtiny44A, [ATtiny84A][attiny84a] | |
| ATtiny25, ATtiny45, [ATtiny85][attiny85] | the ATtiny15's clock |
| ATtiny48, [ATtiny88][attiny88] | the TWI's arbitration and bus errors |
| ATtiny261A, ATtiny461A, [ATtiny861A][attiny861a] | the comparator's hysteresis |
| ATtiny441, [ATtiny841][attiny841] | the TWI's collisions, the comparators' hysteresis and output pins, the sampled brown-out detector, the pins' high drive |
| [ATtiny828][attiny828] | the TWI's collisions, the comparator's hysteresis, the sampled brown-out detector, the high drive of port C |
| [ATtiny1634][attiny1634] | the TWI's collisions, the comparator's hysteresis, the sampled brown-out detector, the hardware for touch sensing |
| [ATtiny87, ATtiny167][attiny167] | the watchdog's clock monitoring, the current source, the output of the voltage reference |
| [ATtiny43U][attiny43u] | the boost converter |
| [ATtiny202][attiny202], [ATtiny204][attiny204], [ATtiny402][attiny402], [ATtiny404][attiny404], [ATtiny406][attiny406], [ATtiny804][attiny804], [ATtiny806][attiny806], [ATtiny807][attiny807], [ATtiny1604][attiny1604], [ATtiny1606][attiny1606], [ATtiny1607][attiny1607], [ATtiny212][attiny212], [ATtiny214][attiny214], [ATtiny412][attiny412], [ATtiny414][attiny414], [ATtiny416][attiny416], [ATtiny417][attiny417], [ATtiny814][attiny814], [ATtiny816][attiny816], [ATtiny817][attiny817], [ATtiny1614][attiny1614], [ATtiny1616][attiny1616], [ATtiny1617][attiny1617], [ATtiny3216][attiny3216], [ATtiny3217][attiny3217] | the touch controller, UPDI, external clocks, the sampled brown-out detector, the check of the flash before the program starts |
| [ATtiny424][attiny424], [ATtiny426][attiny426], [ATtiny427][attiny427], [ATtiny824][attiny824], [ATtiny826][attiny826], [ATtiny827][attiny827], [ATtiny1624][attiny1624], [ATtiny1626][attiny1626], [ATtiny1627][attiny1627], [ATtiny3224][attiny3224], [ATtiny3226][attiny3226], [ATtiny3227][attiny3227] | the temperature sensor, UPDI, external clocks, the sampled brown-out detector, the check of the flash before the program starts, the correction of the crystal's error, and some functions of other peripherals: see [the ATtiny1624's page](../avr/docs/attiny1624.md) |

### STMicroelectronics STM32, in `microsim-stm32`

| Chip | Core | Not modelled |
|---|---|---|
| [STM32C031][stm32c031] | Cortex-M0+ | the ADC, and some functions of other peripherals: see [its page](../stm32/docs/stm32c031.md) |
| STM32G071 | Cortex-M0+ | the ADC, the DAC, the comparators, VREFBUF, the DMA and its DMAMUX, the CEC, the UCPDs |
| STM32F303xD/E | Cortex-M4 | some peripherals, such as the ADCs |
| STM32F411xE | Cortex-M4 | some peripherals, such as the USB |
| STM32U535, STM32U545 | Cortex-M33 | some peripherals |
| STM32U575, STM32U585 | Cortex-M33 | some peripherals, such as UCPD1 |
| STM32U595, STM32U5A5 | Cortex-M33 | some peripherals, such as UCPD1, and the high speed of the OTG_HS |

### STMicroelectronics STM8, in `microsim-stm8`

The [STM8S003, STM8S103, STM8S105 and STM8S207][stm8].

### Puya PY32, in `microsim-py32`

All of [these][py32f0] have a Cortex-M0+.

| Chip | Not modelled |
|---|---|
| PY32F030, PY32F003, PY32F002A | TIM1's channel 4 as the ADC's hardware trigger |
| PY32F002B, PY32F002B-C | TIM1's channel 4 as the ADC's hardware trigger |
| PY32L020 | TIM1's channel 4 as the ADC's hardware trigger, Deep_stop mode while the LSI clocks something or a comparator is on |
| PY32F021, PY32F031, PY32F032, PY32L090 | see the crate's documentation |
| PY32F040, PY32F040-E | some peripherals, such as the CTC |
| PY32F071, PY32F071-E, PY32F072, PY32F072-E | some peripherals, such as the CTC |

The PY32F002B-C is the wafer version C of the PY32F002B. The PY32F040-E,
PY32F071-E and PY32F072-E are later versions of the chips they are named after.

### Texas Instruments MSP430, in `microsim-msp430`

The [MSP430G2553 and MSP430FR2433][msp430].

### Raspberry Pi, in `microsim-rp`

The [RP2040][rp2040], with both of its Cortex-M0+ cores. It starts in its boot
ROM, whose image is not part of Microsim: whoever builds the chip supplies it.

The [RP2350][rp2350], with both of its cores, each a [Cortex-M33][cortex-m33]
with its coprocessors or a [Hazard3][hazard3], the SRAM, the boot RAM with its
registers, the resets, the power-on state machine, the clocks with their
oscillators and PLLs, the tick generators, and the GPIOs with their pad
isolation and interrupts, which the SIO drives and reads. The SIO also has the
FIFOs, doorbells and spinlocks between the cores, and the RISC-V timer. The QMI
and the XIP cache read the external flash. It has the UARTs, the SPIs, the I2Cs,
the ADC, the two timers, the PWM, the DMA, the three PIO blocks, the OTP, the
TRNG, the SHA-256 accelerator, the watchdog and what its boot ROM uses of the
power manager too.

It needs an image of its boot ROM, which Raspberry Pi has in the [releases of
pico-bootrom-rp2350][rp2350-rom] as `bootrom-combined.bin`, or a program in its
place. The boot ROM starts a program for either architecture from the flash. No
other peripheral has a model yet, such as the HSTX.

### Nordic, in `microsim-nrf`

The [nRF52840][nrf52840], a Cortex-M4, with these peripherals: the CLOCK, the
POWER, the NVMC, the write protection of the ACL, the UICR, the FICR, the GPIO,
the GPIOTE, the SAADC, the COMP, the LPCOMP, the QDEC, the TIMERs, the RTCs, the
WDT, the PWMs, the UART, the UARTEs, the SPIs, the SPIMs, the SPISs, the TWIs,
the TWIMs, the TWISs, the QSPI, the USBD, the TEMP, the RNG, the RADIO at 1 and
2 Mbit/s, the ECB, the CCM, the AAR, the PPI, the EGUs and the FPU's interrupt.

### NXP LPC, in `microsim-lpc`

The [LPC55S69][lpc55s69], with its two Cortex-M33 cores and the mailbox between
them, the flash, the RAM, the clocks and peripheral resets of SYSCON, the
oscillators and PLLs, which the PMC powers up, the pins with IOCON and the GPIO,
the secure GPIO, their interrupts in PINT, the secure PINT and the GINTs, the
Flexcomm interfaces as USARTs, SPIs and I2Cs, USB0 and USB1 as devices at full
speed, the DMAs, the ADC, the comparator, the PLU, the CRC engine, the hash and
AES engine, the random number generator, the PUF, PRINCE, the CTIMERs, the MRT,
the micro-tick timer, the RTC, the OS event timer, the watchdog, the secure AHB
controller and the flash controller, with the protected flash region and the
boot ROM's functions that program them. It starts plain images and those with a
CRC, which can have a TrustZone preset. No other peripheral has a model yet.

### WCH CH32V, in `microsim-ch32`

The [CH32V003][ch32v003], with its QingKe V2A core, a RISC-V core of WCH's own.
RCC, the GPIO ports, AFIO, EXTI, the DMA, TIM1, TIM2, USART1, SPI1, I2C1, ADC1,
the IWDG, the WWDG, PWR, EXTEN, the debug module, the flash interface, SysTick
and the PFIC, the interrupt controller, have models. A debugger reaches the
debug module over SWIO, and through it the core, the memories and the
peripherals. The core's cycle counts are provisional.

### Espressif, in `microsim-esp`

The [ESP32-C3][esp32c3], with its ESP-RISC-V CPU, the SRAM, the RTC memory, the
interrupt matrix, and the GPIOs with the GPIO matrix, the IO MUX, their
interrupts and the strapping pins. The clocks, with the PLL, the resets, CHIP_EN,
the RTC controller without sleep, the system timer, the timer groups, the
watchdogs, the eFuses, the UARTs and the USB Serial/JTAG have models too, the
UARTs without RS485, IrDA, flow control by software and the detection of the baud
rate, and the USB Serial/JTAG without JTAG. So do the cache, the MMU and the two
controllers of the flash, which is a part on the pins, the SHA accelerator
without DMA, and the random number generator. The SAR ADC only serves that as a
source of noise. The permissions of the CPU to the memories and the monitor of
its stack pointer have models, where a violation of a permission is a fault. No
other peripheral has one yet.

Programs built with esp-hal and with ESP-IDF, which has FreeRTOS, run unmodified
in the tests: they blink an LED, echo over UART0 and greet over USB.

It needs an image of its boot ROM, which Espressif has in the [releases of
esp-rom-elfs][esp-rom] as `esp32c3_rev3_rom.elf` for revision v0.3, or a program in
its SRAM to start with. The boot ROM starts a program from the flash, behind
ESP-IDF's second stage boot loader or by direct boot. Its download modes have not
been run.

### Western Design Center, in `microsim-wdc`

A single-board computer with a [W65C02S][w65c02s], [W65C22s][w65c22] and
[W65C51Ns][w65c51n].

## Cores without a chip

`microsim-riscv` has the Hazard3 core of the RP2350 on a bare machine with only
flash and RAM.

It also has the QingKe V2A core of the CH32V003 on a bare machine of its own. It
runs RV32EC and XW, WCH's own 16-bit loads and stores. That machine has no debug
module. The core's cycle counts are provisional.

The third is the ESP-RISC-V CPU of the ESP32-C3, which runs RV32IMC in M-mode
and U-mode, with the PMP and the trigger units. Its debug mode and its own GPIO
are not modelled, and its cycle counts are provisional.

## Boards

These come with `microsim-board`, and other board files can use them by name:

| Name | Board |
|---|---|
| `arduino-uno-r3-sans-usb` | the Arduino Uno R3 without its USB bridge |
| `esp32-c3-super-mini` | the ESP32-C3 Super Mini |
| `galactic-unicorn` | Pimoroni's Galactic Unicorn without its LEDs and its amplifier |
| `nucleo-g071rb` | the NUCLEO-G071RB without its ST-LINK |
| `raspberry-pi-pico` | the Raspberry Pi Pico |
| `raspberry-pi-pico-w` | the Raspberry Pi Pico W without its wireless chip |
| `xiao-nrf52840` | the Seeed Studio XIAO nRF52840 |

[atmega328p]: https://www.microchip.com/en-us/product/atmega328p
[atmega168p]: https://www.microchip.com/en-us/product/atmega168p
[atmega32u4]: https://www.microchip.com/en-us/product/atmega32u4
[atmega2560]: https://www.microchip.com/en-us/product/atmega2560
[atmega16u2]: https://www.microchip.com/en-us/product/atmega16u2
[attiny10]: https://www.microchip.com/en-us/product/attiny10
[attiny20]: https://www.microchip.com/en-us/product/attiny20
[attiny40]: https://www.microchip.com/en-us/product/attiny40
[attiny102]: https://www.microchip.com/en-us/product/attiny102
[attiny104]: https://www.microchip.com/en-us/product/attiny104
[attiny13a]: https://www.microchip.com/en-us/product/attiny13a
[attiny4313]: https://www.microchip.com/en-us/product/attiny4313
[attiny84a]: https://www.microchip.com/en-us/product/attiny84a
[attiny85]: https://www.microchip.com/en-us/product/attiny85
[attiny88]: https://www.microchip.com/en-us/product/attiny88
[attiny861a]: https://www.microchip.com/en-us/product/attiny861a
[attiny841]: https://www.microchip.com/en-us/product/attiny841
[attiny828]: https://www.microchip.com/en-us/product/attiny828
[attiny1634]: https://www.microchip.com/en-us/product/attiny1634
[attiny167]: https://www.microchip.com/en-us/product/attiny167
[attiny202]: https://www.microchip.com/en-us/product/attiny202
[attiny204]: https://www.microchip.com/en-us/product/attiny204
[attiny402]: https://www.microchip.com/en-us/product/attiny402
[attiny404]: https://www.microchip.com/en-us/product/attiny404
[attiny406]: https://www.microchip.com/en-us/product/attiny406
[attiny804]: https://www.microchip.com/en-us/product/attiny804
[attiny806]: https://www.microchip.com/en-us/product/attiny806
[attiny807]: https://www.microchip.com/en-us/product/attiny807
[attiny1604]: https://www.microchip.com/en-us/product/attiny1604
[attiny1606]: https://www.microchip.com/en-us/product/attiny1606
[attiny1607]: https://www.microchip.com/en-us/product/attiny1607
[attiny212]: https://www.microchip.com/en-us/product/attiny212
[attiny214]: https://www.microchip.com/en-us/product/attiny214
[attiny412]: https://www.microchip.com/en-us/product/attiny412
[attiny414]: https://www.microchip.com/en-us/product/attiny414
[attiny416]: https://www.microchip.com/en-us/product/attiny416
[attiny417]: https://www.microchip.com/en-us/product/attiny417
[attiny814]: https://www.microchip.com/en-us/product/attiny814
[attiny816]: https://www.microchip.com/en-us/product/attiny816
[attiny817]: https://www.microchip.com/en-us/product/attiny817
[attiny1614]: https://www.microchip.com/en-us/product/attiny1614
[attiny1616]: https://www.microchip.com/en-us/product/attiny1616
[attiny1617]: https://www.microchip.com/en-us/product/attiny1617
[attiny3216]: https://www.microchip.com/en-us/product/attiny3216
[attiny3217]: https://www.microchip.com/en-us/product/attiny3217
[attiny424]: https://www.microchip.com/en-us/product/attiny424
[attiny426]: https://www.microchip.com/en-us/product/attiny426
[attiny427]: https://www.microchip.com/en-us/product/attiny427
[attiny824]: https://www.microchip.com/en-us/product/attiny824
[attiny826]: https://www.microchip.com/en-us/product/attiny826
[attiny827]: https://www.microchip.com/en-us/product/attiny827
[attiny1624]: https://www.microchip.com/en-us/product/attiny1624
[attiny1626]: https://www.microchip.com/en-us/product/attiny1626
[attiny1627]: https://www.microchip.com/en-us/product/attiny1627
[attiny3224]: https://www.microchip.com/en-us/product/attiny3224
[attiny3226]: https://www.microchip.com/en-us/product/attiny3226
[attiny3227]: https://www.microchip.com/en-us/product/attiny3227
[attiny43u]: https://www.microchip.com/en-us/product/attiny43u
[stm32c031]: https://www.st.com/en/microcontrollers-microprocessors/stm32c031c6.html
[py32f0]: https://www.puyasemi.com/en/py32_series.html
[stm8]: https://www.st.com/en/microcontrollers-microprocessors/stm8-8-bit-mcus.html
[msp430]: https://www.ti.com/microcontrollers-mcus-processors/msp430-microcontrollers/overview.html
[nrf52840]: https://www.nordicsemi.com/Products/nRF52840
[lpc55s69]: https://www.nxp.com/products/LPC55S6x
[rp2040]: https://www.raspberrypi.com/products/rp2040/
[rp2350]: https://www.raspberrypi.com/products/rp2350/
[rp2350-rom]: https://github.com/raspberrypi/pico-bootrom-rp2350/releases
[cortex-m33]: https://developer.arm.com/Processors/Cortex-M33
[hazard3]: https://github.com/Wren6991/Hazard3
[ch32v003]: https://www.wch-ic.com/products/CH32V003.html
[esp32c3]: https://www.espressif.com/en/products/socs/esp32-c3
[esp-rom]: https://github.com/espressif/esp-rom-elfs/releases
[w65c02s]: https://www.westerndesigncenter.com/wdc/w65c02s-chip.php
[w65c22]: https://www.westerndesigncenter.com/wdc/w65c22-chip.php
[w65c51n]: https://www.westerndesigncenter.com/wdc/w65c51n-chip.php
