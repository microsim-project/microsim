# Supported hardware

Firmware that uses something that is not modelled stops the run with a fault
that names it. The documentation of each crate has the detail. Some chips and
parts have a page of their own, with their pins, their parameters and what is
not modelled: all of the [AVR chips](#microchip-avr-in-microsim-avr), the
[STM32s](#stmicroelectronics-stm32-in-microsim-stm32), the
[PY32s](#puya-py32-in-microsim-py32), the
[LPC55S69](../lpc/docs/lpc55s69.md), the
[74HC595](../parts/docs/74hc595.md), the
[APS512XXN](../parts/docs/aps512xxn.md) and the
[NHD-4.3-480272EF-ASXP](../parts/docs/nhd-4.3-480272ef-asxp.md).

## Chips

An empty cell in a table means that no gap is known.

### Microchip AVR, in `microsim-avr`

The page of each chip has all that is not modelled. These are the main gaps.

| Chip | Not modelled |
|---|---|
| [ATmega328P][atmega328p], [ATmega168P][atmega168p] | the input capture's noise canceler, the TWI's arbitration and bus errors |
| [ATmega32U4][atmega32u4] | the ADC's temperature sensor, the TWI's arbitration and bus errors |
| [ATmega2560][atmega2560] | the input capture's noise canceler, the TWI's arbitration and bus errors |
| [ATmega16U2][atmega16u2] | the watchdog's clock dividers above 7, direct drive and reading of D+ and D- |
| [ATtiny4][attiny4], [ATtiny5][attiny5], [ATtiny9][attiny9], [ATtiny10][attiny10] | |
| [ATtiny20][attiny20] | the TWI's collisions, the comparator's hysteresis, the hardware for touch sensing |
| [ATtiny40][attiny40] | the TWI's collisions, the comparator's hysteresis, the hardware for touch sensing |
| [ATtiny102][attiny102], [ATtiny104][attiny104] | self-programming |
| [ATtiny13A][attiny13a] | |
| [ATtiny2313A][attiny2313a], [ATtiny4313][attiny4313] | |
| [ATtiny24A][attiny24a], [ATtiny44A][attiny44a], [ATtiny84A][attiny84a] | |
| [ATtiny25][attiny25], [ATtiny45][attiny45], [ATtiny85][attiny85] | the ATtiny15's clock |
| [ATtiny48][attiny48], [ATtiny88][attiny88] | the TWI's arbitration and bus errors |
| [ATtiny261A][attiny261a], [ATtiny461A][attiny461a], [ATtiny861A][attiny861a] | the comparator's hysteresis |
| [ATtiny441][attiny441], [ATtiny841][attiny841] | the TWI's collisions, the comparators' hysteresis and output pins, the sampled brown-out detector, the pins' high drive |
| [ATtiny828][attiny828] | the TWI's collisions, the comparator's hysteresis, the sampled brown-out detector, the high drive of port C |
| [ATtiny1634][attiny1634] | the TWI's collisions, the comparator's hysteresis, the sampled brown-out detector, the hardware for touch sensing |
| [ATtiny87][attiny87], [ATtiny167][attiny167] | the watchdog's clock monitoring, the current source, the output of the voltage reference |
| [ATtiny43U][attiny43u] | the boost converter |
| [ATtiny202][attiny202], [ATtiny204][attiny204], [ATtiny402][attiny402], [ATtiny404][attiny404], [ATtiny406][attiny406], [ATtiny804][attiny804], [ATtiny806][attiny806], [ATtiny807][attiny807], [ATtiny1604][attiny1604], [ATtiny1606][attiny1606], [ATtiny1607][attiny1607], [ATtiny212][attiny212], [ATtiny214][attiny214], [ATtiny412][attiny412], [ATtiny414][attiny414], [ATtiny416][attiny416], [ATtiny417][attiny417], [ATtiny814][attiny814], [ATtiny816][attiny816], [ATtiny817][attiny817], [ATtiny1614][attiny1614], [ATtiny1616][attiny1616], [ATtiny1617][attiny1617], [ATtiny3216][attiny3216], [ATtiny3217][attiny3217] | the touch controller of those that have one, UPDI, external clocks, the sampled brown-out detector, the check of the flash before the program starts |
| [ATtiny424][attiny424], [ATtiny426][attiny426], [ATtiny427][attiny427], [ATtiny824][attiny824], [ATtiny826][attiny826], [ATtiny827][attiny827], [ATtiny1624][attiny1624], [ATtiny1626][attiny1626], [ATtiny1627][attiny1627], [ATtiny3224][attiny3224], [ATtiny3226][attiny3226], [ATtiny3227][attiny3227] | the temperature sensor, UPDI, external clocks, the sampled brown-out detector, the check of the flash before the program starts, the correction of the crystal's error |

### STMicroelectronics STM32, in `microsim-stm32`

The page of each chip has all that is not modelled. These are the main gaps.

| Chip | Core | Not modelled |
|---|---|---|
| [STM32C031][stm32c031] | Cortex-M0+ | the ADC |
| [STM32G071][stm32g071] | Cortex-M0+ | the ADC, the DAC, the comparators, VREFBUF, the DMA and its DMAMUX, the CEC, the UCPDs |
| [STM32F303xE][stm32f303] | Cortex-M4 | the ADCs, the DAC, the comparators, the operational amplifiers, the TSC, TIM20, the FMC, the USB, the CAN, I2S, Stop and Standby mode, programming the flash |
| [STM32F411xE][stm32f411] | Cortex-M4 | the OTG_FS, the SDIO, I2S, Stop and Standby mode |
| [STM32U535][stm32u535], [STM32U545][stm32u545] | Cortex-M33 | the TSC |
| [STM32U575][stm32u575], [STM32U585][stm32u585] | Cortex-M33 | the TSC, UCPD1 |
| [STM32U595][stm32u595], [STM32U5A5][stm32u5a5] | Cortex-M33 | the TSC, UCPD1 |
| [STM32U599][stm32u599], [STM32U5A9][stm32u5a9] | Cortex-M33 | the TSC, UCPD1, the DSI, the GPU2D |

### STMicroelectronics STM8, in `microsim-stm8`

The [STM8S003, STM8S103, STM8S105 and STM8S207][stm8].

### Puya PY32, in `microsim-py32`

All of [these][py32f0] have a Cortex-M0+. The page of each chip has all that is
not modelled. These are the main gaps.

| Chip | Not modelled |
|---|---|
| [PY32F030][py32f030], [PY32F003][py32f003], [PY32F002A][py32f002a] | TIM1's channel 4 as the ADC's trigger, encoder modes 1 and 2 |
| [PY32F002B][py32f002b] | TIM1's channel 4 as the ADC's trigger, I2C Fast-mode Plus, encoder modes 1 and 2 |
| [PY32F002B-C][py32f002b-c] | TIM1's channel 4 as the ADC's trigger, encoder modes 1 and 2 |
| [PY32L020][py32l020] | TIM1's channel 4 as the ADC's trigger, encoder modes 1 and 2, Deep_stop mode with a comparator or the LPTIM on the LSI |
| [PY32F021][py32f021], [PY32F031][py32f031] | 10-bit addresses and SMBus of the I2Cs, the comparators' hysteresis, encoder modes 1 and 2 |
| [PY32F032][py32f032] | the timers' channels as the ADC's trigger, the operational amplifiers' differential mode, TI mode, the I2C's wake-up from Stop mode, encoder modes 1 and 2 |
| [PY32F040][py32f040], [PY32F040-E][py32f040-e] | the CTC, the ADC's injected conversions and its results of less than 12 bits, encoder modes 1 and 2 |
| [PY32F071][py32f071], [PY32F071-E][py32f071-e] | the ADC's injected conversions and its results of less than 12 bits, encoder modes 1 and 2 |
| [PY32F072][py32f072], [PY32F072-E][py32f072-e] | the ADC's injected conversions and its results of less than 12 bits, encoder modes 1 and 2, CAN FD |
| [PY32L090][py32l090] | the timers' channels as the ADC's trigger, TI mode, the I2Cs' arbitration and wake-up from Stop mode, encoder modes 1 and 2, booting from bank 1 |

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
the ADC, the two timers, the PWM, the DMA, the three PIO blocks, the USB
controller as a device and a host, the OTP, the TRNG, the SHA-256 accelerator,
the watchdog, the always-on timer and the power manager's power states, from
which that timer or a pin wakes the chip. The brown-out detector watches DVDD.
The clocks have their gates, and the chip its SLEEP and DORMANT states.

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
AES engine, the random number generator, the PUF, PRINCE, the CTIMERs, the
SCTimer, the MRT, the micro-tick timer, the RTC, the OS event timer, the
watchdog, the secure AHB controller and the flash controller, with the protected
flash region and the boot ROM's functions that program them, and deep-sleep and
deep power-down mode. It starts plain images and those with a CRC, which can have
a TrustZone preset. [Its page](../lpc/docs/lpc55s69.md) has what is not
modelled.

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
are not modelled. Its cycle counts are those measured on a chip.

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

[atmega328p]: ../avr/docs/atmega328p.md
[atmega168p]: ../avr/docs/atmega168p.md
[atmega32u4]: ../avr/docs/atmega32u4.md
[atmega2560]: ../avr/docs/atmega2560.md
[atmega16u2]: ../avr/docs/atmega16u2.md
[attiny10]: ../avr/docs/attiny10.md
[attiny20]: ../avr/docs/attiny20.md
[attiny40]: ../avr/docs/attiny40.md
[attiny102]: ../avr/docs/attiny102.md
[attiny104]: ../avr/docs/attiny104.md
[attiny13a]: ../avr/docs/attiny13a.md
[attiny4313]: ../avr/docs/attiny4313.md
[attiny84a]: ../avr/docs/attiny84a.md
[attiny85]: ../avr/docs/attiny85.md
[attiny88]: ../avr/docs/attiny88.md
[attiny861a]: ../avr/docs/attiny861a.md
[attiny841]: ../avr/docs/attiny841.md
[attiny828]: ../avr/docs/attiny828.md
[attiny1634]: ../avr/docs/attiny1634.md
[attiny167]: ../avr/docs/attiny167.md
[attiny202]: ../avr/docs/attiny202.md
[attiny204]: ../avr/docs/attiny204.md
[attiny402]: ../avr/docs/attiny402.md
[attiny404]: ../avr/docs/attiny404.md
[attiny406]: ../avr/docs/attiny406.md
[attiny804]: ../avr/docs/attiny804.md
[attiny806]: ../avr/docs/attiny806.md
[attiny807]: ../avr/docs/attiny807.md
[attiny1604]: ../avr/docs/attiny1604.md
[attiny1606]: ../avr/docs/attiny1606.md
[attiny1607]: ../avr/docs/attiny1607.md
[attiny212]: ../avr/docs/attiny212.md
[attiny214]: ../avr/docs/attiny214.md
[attiny412]: ../avr/docs/attiny412.md
[attiny414]: ../avr/docs/attiny414.md
[attiny416]: ../avr/docs/attiny416.md
[attiny417]: ../avr/docs/attiny417.md
[attiny814]: ../avr/docs/attiny814.md
[attiny816]: ../avr/docs/attiny816.md
[attiny817]: ../avr/docs/attiny817.md
[attiny1614]: ../avr/docs/attiny1614.md
[attiny1616]: ../avr/docs/attiny1616.md
[attiny1617]: ../avr/docs/attiny1617.md
[attiny3216]: ../avr/docs/attiny3216.md
[attiny3217]: ../avr/docs/attiny3217.md
[attiny424]: ../avr/docs/attiny424.md
[attiny426]: ../avr/docs/attiny426.md
[attiny427]: ../avr/docs/attiny427.md
[attiny824]: ../avr/docs/attiny824.md
[attiny826]: ../avr/docs/attiny826.md
[attiny827]: ../avr/docs/attiny827.md
[attiny1624]: ../avr/docs/attiny1624.md
[attiny1626]: ../avr/docs/attiny1626.md
[attiny1627]: ../avr/docs/attiny1627.md
[attiny3224]: ../avr/docs/attiny3224.md
[attiny3226]: ../avr/docs/attiny3226.md
[attiny3227]: ../avr/docs/attiny3227.md
[attiny43u]: ../avr/docs/attiny43u.md
[attiny4]: ../avr/docs/attiny4.md
[attiny5]: ../avr/docs/attiny5.md
[attiny9]: ../avr/docs/attiny9.md
[attiny2313a]: ../avr/docs/attiny2313a.md
[attiny24a]: ../avr/docs/attiny24a.md
[attiny44a]: ../avr/docs/attiny44a.md
[attiny25]: ../avr/docs/attiny25.md
[attiny45]: ../avr/docs/attiny45.md
[attiny48]: ../avr/docs/attiny48.md
[attiny261a]: ../avr/docs/attiny261a.md
[attiny461a]: ../avr/docs/attiny461a.md
[attiny441]: ../avr/docs/attiny441.md
[attiny87]: ../avr/docs/attiny87.md
[stm32c031]: ../stm32/docs/stm32c031.md
[stm32f303]: ../stm32/docs/stm32f303.md
[stm32f411]: ../stm32/docs/stm32f411.md
[stm32g071]: ../stm32/docs/stm32g071.md
[stm32u535]: ../stm32/docs/stm32u535.md
[stm32u545]: ../stm32/docs/stm32u545.md
[stm32u575]: ../stm32/docs/stm32u575.md
[stm32u585]: ../stm32/docs/stm32u585.md
[stm32u595]: ../stm32/docs/stm32u595.md
[stm32u599]: ../stm32/docs/stm32u599.md
[stm32u5a5]: ../stm32/docs/stm32u5a5.md
[stm32u5a9]: ../stm32/docs/stm32u5a9.md
[py32f002a]: ../py32/docs/py32f002a.md
[py32f002b]: ../py32/docs/py32f002b.md
[py32f002b-c]: ../py32/docs/py32f002b-c.md
[py32f003]: ../py32/docs/py32f003.md
[py32f021]: ../py32/docs/py32f021.md
[py32f030]: ../py32/docs/py32f030.md
[py32f031]: ../py32/docs/py32f031.md
[py32f032]: ../py32/docs/py32f032.md
[py32f040]: ../py32/docs/py32f040.md
[py32f040-e]: ../py32/docs/py32f040-e.md
[py32f071]: ../py32/docs/py32f071.md
[py32f071-e]: ../py32/docs/py32f071-e.md
[py32f072]: ../py32/docs/py32f072.md
[py32f072-e]: ../py32/docs/py32f072-e.md
[py32l020]: ../py32/docs/py32l020.md
[py32l090]: ../py32/docs/py32l090.md
[py32f0]: https://www.puyasemi.com/en/py32_series.html
[stm8]: https://www.st.com/en/microcontrollers-microprocessors/stm8-8-bit-mcus.html
[msp430]: https://www.ti.com/microcontrollers-mcus-processors/msp430-microcontrollers/overview.html
[nrf52840]: https://www.nordicsemi.com/Products/nRF52840
[lpc55s69]: ../lpc/docs/lpc55s69.md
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
