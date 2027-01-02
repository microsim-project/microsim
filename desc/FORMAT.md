Reading Microsim's chip descriptions: TOML files that describe a chip from its
datasheet and reference manual.

A chip is described by three kinds of file:

- A **family file**, `family.toml`, gives the rules that hold for every chip
  of a family.
- A **kind file** describes one kind of peripheral, such as the USART of the
  STM32C0 series: its interrupts, its signals and its registers. Every chip of
  the family that has the kind shares the file. The file's name, without
  `.toml`, is the kind's name.
- A **chip file** describes one chip: its core, its memories, its parts, which
  peripheral of which kind sits where, its pads, supplies and packages, its
  fuses and lock bits, and the parameters of its datasheet.

[`load`] reads the three and resolves them into a [`Chip`], a plain
description with nothing of a simulation in it. It checks that they fit
together, and refuses any key it does not know, so that nothing in a file is
silently ignored.

The examples below show the syntax. Their values are excerpts, not a whole
chip: the real files are with the crates that model each family.

# Checked entries

A file cites its sources in comments, by document, revision and section, such
as `# RM0490 rev 6 section 8.5.1`. An entry that someone has compared with the
source it cites says `checked = true`. An entry without it is unchecked, such
as one extracted from a vendor's file and not yet compared with the manual.
[`Chip::unchecked`] lists what is unchecked, and the models use only checked
entries.

A register is checked if both its entry in the kind file and its
peripheral's entry in the chip file are, as its address comes from the chip.

# Numbers

Numbers are TOML integers, such as `0x4000_4400`. A reset value is an integer,
or a string in the manual's own notation with `X` for what the reset leaves
undefined: in hexadecimal, with a digit for each four bits of the register,
such as `"0x0000_XXXX"`, or in binary, with a digit for each bit, such as
`"0b0000_0000_0000_010X_0000_0110_0000_0000"`. A model has to supply undefined
bits, such as an input register's from the pins.

# Names

A kind's register names may hold `{n}`, which becomes the peripheral's
number or letter, as the AVR datasheets write `UCSRnA` for `UCSR0A` and `PINx`
for `PINB`. A kind's signal
names may hold `{i}`, which stands for any number, such as `PCINT{i}` for
`PCINT0` to `PCINT23`.

# The family file

```toml
# The STM32C0 series. RM0490 rev 6.

# The address spaces. Peripheral registers are in the one named here.
spaces = ["main"]
registers_in = "main"

# The default size of a register in bits, and the widths of the accesses a
# register takes, also in bits.
register_size = 32
widths = [8, 16, 32]

# Subtracted from an interrupt's number as the files write it, which is as the
# manual counts them: 0 for the position in an STM32's vector table, 1 for an
# AVR's VectorNo, where RESET is 1.
interrupt_base = 0

# Optional: the peripheral a pad belongs to, where {port} is the pad's letter:
# PA3 is bit 3 of GPIOA. Where ports are numbered, as an MSP430's are, a pad
# is P, the digit, a full stop and the bit: with port = "P{port}", P1.3 is bit
# 3 of P1. Its name is quoted as a key, "P1.3", as TOML would take P1.3 as a
# dotted key. A family without it has no pads that are a port's bits.
port = "GPIO{port}"

# Optional: how the family names those pads, if not so: with pad =
# "PIO{port}_{bit}", PIO1_5 is bit 5 of port 1. port_bits, optional too, is how
# many bits a port has, up to 32. With it, port may name one peripheral without
# {port}, which then has the bits of every port: with port = "GPIO" and
# port_bits = 32, PIO1_5 is bit 37 of GPIO.
# A family with a single port may leave {port} out of both: with port = "GPIO",
# pad = "GPIO{bit}" and port_bits = 32, GPIO13 is bit 13 of GPIO.
# pad = "PIO{port}_{bit}"
# port_bits = 32

# Optional: the names of a wide register's bytes, as in UBRR0L and UBRR0H for
# the AVR's UBRR0. Without it, a register keeps one name.
byte_names = ["L", "H"]

# Optional: the names of the family's sleep modes, which an interrupt may wake
# the chip from.
sleep_modes = ["stop"]

# What the symbols of the chips' parameters stand for. Every parameter of a chip
# needs its symbol here, and a part's values share it.
[symbols]
tRSTTEMPO = "Reset temporization after the power-on reset"
fHSI48 = "Frequency of the HSI48 oscillator"
RPU = "Pull-up of a pad"

# The documents of the chips: datasheets, manuals, errata and application notes,
# each under its number, with the revision that the description was written from
# and where its vendor has it.
[document.RM0490]
revision = "6"
title = "STM32C0 series advanced Arm-based 32-bit MCUs, reference manual"
url = "https://www.st.com/resource/en/reference_manual/rm0490-stm32c0x1-advanced-armbased-32bit-mcus-stmicroelectronics.pdf"

[document.DS13867]
revision = "4"
title = "STM32C031x4/x6 datasheet"
url = "https://www.st.com/resource/en/datasheet/stm32c031c6.pdf"
```

# A kind file

```toml
# The USART of the STM32C0 series. RM0490 rev 6 chapter 26.

# Optional: the variants of the kind. A peripheral of a kind with variants
# names one.
variants = ["full", "basic"]

# Optional: the access widths of every register of the kind, in place of the
# family's.
widths = [32]

# The names of its interrupts, which a chip numbers.
interrupts = ["global"]

# Its signals and their directions: "in" to the peripheral, "out" from it, or
# "inout".
signals = { TX = "out", RX = "in" }

# Its registers. Each one has an offset from the peripheral's base, or, where
# the kind's registers are not in one block, none, and the chip places it.
# size, widths and variants are optional: size and widths default to the
# family's and the kind's, and a register without variants is in all of them.
# Where the variants place a register differently, its offset is a table with
# one for each variant the register is in.
#
# bits, also optional, says which bits of the register the chip has, for a
# register whose model asks, such as the lines of an STM32's EXTI. It says
# nothing of what they do. The other bits are reserved, and the reset value may
# still set them.
#
# fields, optional too, names bits, for a register whose model has them at other
# places on other chips. Each is a bit's number, or several as "high:low", and a
# {n} in its name is the peripheral's number.
[register]
CR1 = { offset = 0x00, reset = 0x0000_0000, checked = true }
ISR = { offset = 0x1C, reset = "0x0X80_00C0" }
ICR = { offset = { full = 0x20, basic = 0x18 }, reset = 0x0000_0000 }
PRESC = { offset = 0x2C, reset = 0x0000_0000, variants = ["full"] }
IMR1 = { offset = 0x80, reset = 0xFFF8_0000, bits = 0x8288_FFFF }
LCKR = { offset = 0x1C, reset = 0x0000_0000, widths = [32], checked = true }
"UBRR{n}" = { offset = 4, size = 16, reset = 0x0000, checked = true }
"TIMSK{n}" = { offset = 5, reset = 0x00, fields = { "OCIE{n}A" = 2, "TOIE{n}" = 1 } }
```

# A chip file

```toml
# The STM32C031x4/x6. DS13867 rev 4, RM0490 rev 6.

name = "STM32C031"

# The chip's documents, of those in the family file, its datasheet first.
documents = ["DS13867", "RM0490"]

# Optional: signals that belong to no peripheral, which pads may carry.
signals = ["EVENTOUT"]

# Optional: the silicon revisions that the chip's model can be built as, each
# by its marking with the number that firmware reads it as, or any that puts
# them in order if no document gives it. The rest of the file describes one of
# them. Which errata a revision has is up to the models, so a
# revision is listed only once they have its errata.
[revisions]
A = 0x1000
Z = 0x1001

# The core: [core.arm] for an ARMv6-M one, [core.armv7m], [core.armv8m],
# [core.avr], [core.w65c02s], [core.stm8], [core.msp430], [core.msp430x],
# [core.hazard3], [core.qingkev2a] or [core.esprv].
[core.arm]
cpuid = 0x410C_C601
priority_bits = 2
interrupts = 32
vtor = true
multiply_cycles = 1
# The first and the last address of the single-cycle I/O port, if the core has
# it.
io_port = [0x5000_0000, 0x5FFF_FFFF]
systick = { divider = 8, calibration = 1000 }
reset_hz = 12_000_000

# For an ARMv7-M core:
# [core.armv7m]
# cpuid = 0x410F_C241
# priority_bits = 4
# interrupts = 85
# dsp = true
# fpu = true
# mpu = true
# bit_band = true
# systick = { divider = 8, calibration = 9000 }
# reset_hz = 8_000_000
#
# For an ARMv8-M core with the Main Extension:
# [core.armv8m]
# cpuid = 0x410F_D214
# priority_bits = 4
# interrupts = 141
# dsp = true
# fpu = true
# mpu_regions = 8
# security = { sau_regions = 8, mpu_regions = 8 }
# systick = { divider = 8, calibration = 1000 }
# reset_hz = 4_000_000
#
# security, for a core with the Security Extension, gives the regions of its
# Security Attribution Unit and of its Secure MPU. The core's own mpu_regions
# are then those of the Non-secure one.
#
# For an AVR:
# [core.avr]
# instruction_set = "AVRe+"
# signature = [0x1E, 0x95, 0x0F]
# vector_words = 2
# boot_words = [2048, 1024, 512, 256]
# page_words = 64
# nrww_words = 2048
# spm_lock_bits = 0x3F
# spm_buffer_survives_eeprom_write = true
# spm_ignores_other_commands = true
# spm_erase_pages = 4
# serial_number = [0x0E, 0x18]
#
# [core.avr.clocks]
# cksel = ["external", "reserved", "rc", "reserved", "reserved", "reserved",
#   "full_swing_crystal", "full_swing_crystal", "low_power_crystal",
#   "low_power_crystal", "low_power_crystal", "low_power_crystal",
#   "low_power_crystal", "low_power_crystal", "low_power_crystal",
#   "low_power_crystal"]
# external_max_hz = 16_000_000
# full_swing_crystal_hz = [400_000, 16_000_000]
#
# signature is the chip's signature bytes. vector_words is how many words an
# interrupt vector takes: 1 for an RJMP, or 2 for a JMP, which is the default.
# boot_words is the boot loader section's size in words for each value of the
# BOOTSZ fuse, from 0. page_words is the size of a flash page in words, which
# self-programming erases and writes at once, and nrww_words the size in words
# of the No Read-While-Write section at the end of the flash. spm_lock_bits is
# the mask of the lock bits that self-programming can program, and serial_number
# the first and the last address of the unique serial number in the signature
# row. All seven are optional.
# spm_buffer_survives_eeprom_write is whether what SPM has loaded into the
# temporary page buffer survives a write of the EEPROM, and
# spm_ignores_other_commands whether a write of SPMCSR that is no command has no
# effect. Both are false unless given. spm_erase_pages is how many pages
# self-programming erases at once, 1 unless given.
# clocks, also optional, gives the clock source each value of the CKSEL fuses
# selects, from 0, and the fastest clock that may be driven into XTAL1. On a chip
# with CLKMSR, which has no such fuses, cksel is by its bits CLKMS.
# full_swing_crystal_hz gives the range of a crystal for the full swing crystal
# oscillator, and low_frequency_crystal_ck how many cycles of the low-frequency
# crystal oscillator the delay from reset takes, for chips that have them.
# reset_ck is how many cycles of any other source it takes, 14 unless given.
# rc_by_osccal gives points of the datasheet's typical curve of the calibrated RC
# oscillator, each the value of OSCCAL and the frequency in hertz, by rising
# values: rc_by_osccal = [[0, 4_330_000], [127, 9_490_000], [128, 7_260_000],
# [255, 15_230_000]]. Without it a change of OSCCAL faults.
#
# For a WDC W65C02S, which has no options:
# [core.w65c02s]
#
# For an STM8, sp_reset is the stack pointer after reset:
# [core.stm8]
# sp_reset = 0x03FF
#
# For a TI MSP430 with the 16-bit CPU, which has no options:
# [core.msp430]
#
# For a TI MSP430 with CPUX, of 20 bits, which has no options either:
# [core.msp430x]
#
# For a Hazard3, a RISC-V core, reset_vector is the address of its first
# instruction, and mtvec what the CSR of that name resets to:
# [core.hazard3]
# reset_vector = 0x7DFC
# mtvec = 0x7FFC
# interrupts = 52
# reset_hz = 11_000_000
#
# For a RISC-V core QingKe V2A by WCH:
# [core.qingkev2a]
# reset_hz = 8_000_000
#
# For Espressif's ESP-RISC-V CPU, as the ESP32-C3 has it:
# [core.esprv]
# reset_vector = 0x4000_0000
# reset_hz = 20_000_000

# Optional: the core that the chip can run in place of the first, given in the
# same way, for a chip with two architectures. The RP2350 has a Hazard3 for each
# Cortex-M33: [alternative_core.hazard3].

# The memories. The space may be left out where the family has only one. A
# memory without a size has it from each part.
[memory]
flash = { start = 0x0800_0000 }
sram = { start = 0x2000_0000, size = 0x3000 }

# The parts that are sold: their package and the memory sizes that differ.
# fuses and locks give the bytes a part is shipped with, by name, where they
# differ from the chip's, as the ATmega32U4RC's run from the internal RC
# oscillator and the ATmega32U4's from a crystal. supply gives the voltages of
# a supply that differ from the chip's, and its speed.
[part]
STM32C031F6 = { package = "TSSOP20", memory = { flash = 0x8000 }, checked = true }
ATmega32U4RC-AU = { package = "44ML", fuses = { LOW = 0x52 }, checked = true }
ATmega2560-16AU = { package = "100A", supply = { VCC = { minimum = "4.5 V" } }, checked = true }

# The peripherals. variant names one of the kind's variants. n is the number,
# or the capital letter, that takes the place of {n} in the kind's register
# names. base is where registers with an offset start, and size, if given, is
# the block they must fit in. at places the registers the kind leaves
# unplaced, by their names. interrupts numbers each of the kind's interrupts.
# gate is the clock enable bit: on when set, or when clear if off_when = 1,
# and off after reset unless reset = true. reset gives the reset values that
# differ from the kind's, and bits, in the same way, the bits its registers
# have where they differ. repeat, which needs base and size, says that the
# registers repeat through the block every so many bytes, as where a board
# decodes only some address lines: a W65C22 that sees A0 to A3 and is selected
# for 0x6000 to 0x7FFF has repeat = 0x10. shares names the first of several
# peripherals that have the same base and share their addresses, of which a
# program uses one at a time, as the nRF52840's UARTE0 has shares = "UART0".
# Registers of theirs may be at the same address, which is an error otherwise.
# clock is the frequency in hertz of a
# clock of the peripheral's own, apart from the chip's, such as the crystal on
# a W65C51N's XTLI: clock = 1_843_200. An interrupt that wakes the chip from
# some of the family's sleep modes is a table with its number and those
# modes, such as interrupts = { global = { number = 28, wakeup = ["stop"] } }.
# An interrupt that several peripherals share gives the bit of the
# peripheral's first source in the register that shows which request it, such
# as an STM32's SYSCFG_ITLINEx: interrupts = { global = { number = 2, source =
# 1 } }. It is 0 otherwise.
[peripheral.USART2]
kind = "usart"
variant = "basic"
base = 0x4000_4400
size = 0x400
interrupts = { global = 28 }
gate = { register = "RCC.APBENR1", bit = 17 }
checked = true

[peripheral.GPIOA]
kind = "gpio"
base = 0x5000_0000
size = 0x400
gate = { register = "RCC.IOPENR", bit = 0 }
reset = { MODER = 0xEBFF_FFFF }
checked = true

# Registers that several peripherals use, such as the AVR's GTCCR. size, widths,
# bits and fields are optional, as for a kind's registers.
[shared]
GTCCR = { at = 0x43, reset = 0x00, bits = 0x83, by = ["TC0", "TC1", "TC2"], checked = true }

# What each pad carries besides its port: for an STM32, by alternate function
# number, for a CH32V003, by the value of the field in AFIO_PCFR1 that maps the
# signal there, for an MSP430, by PxSEL2 and PxSEL as a number, 1 for PxSEL
# alone, or on the FR2xx by PxSEL1 and PxSEL0, and for an AVR, as a list. A
# function is PERIPHERAL.SIGNAL, or a signal of the chip's own list. Where the
# manual gives one function two names, the number has a list, as it has for an
# MSP430's input and output that PxDIR chooses between. A pad that is no port's
# bit, such as the ATmega328P's ADC6, says port = false. A pad that can only
# pull its pin low, with no P-buffer and no pull-up, such as the STM8S103's PB4,
# says open_drain = true. output names the pad's kind of output, given below,
# where it is not "standard".
[pad]
PA2 = { af = { 0 = ["SPI1.MOSI", "SPI1.I2S_SD"], 1 = "USART2.TX" }, checked = true }
PD0 = { functions = ["USART0.RXD", "EXINT.PCINT16"], checked = true }
ADC6 = { functions = ["ADC.ADC6"], port = false, checked = true }
PB4 = { functions = ["I2C.SCL"], open_drain = true, output = "open_drain", checked = true }

# What the chip is supplied through, by the datasheet's names, each with its
# role: positive is a supply, analog the supply of the analog part, backup one
# that keeps a part of the chip running, as VBAT, and ground the ground of any
# of them. A chip needs all of these connected. A reference, as AREF, may be
# left open, and so may a capacitor, a pin for a regulator's capacitor, as
# VCAP, which nothing models. The supplies must all be on one net, but for one
# that is apart, which may be on a net of its own. Only a supply that no
# modelled pad is on may be, as RP2040's DVDD, which is for its core. The chip
# stops while its one net is off, and a backup that is apart may not stay on.
#
# from names the pin that the chip drives with a supply it makes itself, as the
# RP2040's regulator drives VREG_VOUT. The supply is wired to that pin unless
# the board says otherwise. The pin's role is capacitor, and the supply is
# apart.
#
# minimum, typical and maximum are the voltages above the ground that the
# datasheet's operating conditions give a supply, as a parameter's are. A
# supply without them may have any voltage above its ground.
#
# speed gives the highest clock frequency by the supply's voltage, as an AVR
# datasheet's speed grades do. It is linear between two voltages and constant
# from the last on. The first is the supply's minimum or below.
[supply]
VDD = { role = "positive", minimum = "2 V", maximum = "3.6 V", checked = true }
VDDA = { role = "analog", checked = true }
VCC = { role = "positive", minimum = "2.7 V", maximum = "5.5 V", speed = { "2.7 V" = "8 MHz", "4.5 V" = "16 MHz" }, checked = true }
DVDD = { role = "positive", apart = true, from = "VREG_VOUT", minimum = "1.05 V", typical = "1.1 V", maximum = "1.16 V", checked = true }
VSS = { role = "ground", checked = true }

# The packages: what each pin carries, pads or supplies. A pin is named as the
# datasheet names it: by its number, or by letters and a number, as a grid
# array's A1, or by letters alone, as EP for an exposed pad. A pin with several
# pads has them bonded together, as pin 1 of the STM32C091's TSSOP20 has PB7
# and PB8, and so has one with several supplies. A pad that is a port's bit
# needs no entry of its own under [pad]. count is how many pins the package
# has. Every one of them is in pins or, if the datasheet says it is not
# connected, in unconnected, so that no pin is left out. A pad without a number,
# such as the exposed pad of many QFN packages, is not a pin.
[package.TSSOP20]
count = 20
pins = { 1 = ["PB7", "PB8"], 2 = "PC14", 3 = "PC15", 4 = ["VDD", "VDDA"], 5 = "VSS" }
checked = true

# The fuses: settings the chip reads as it starts, which a programmer writes.
# Each byte has its address among the fuses, its value as the chip is shipped
# and its fields, one bit by number or several as "high:low". size defaults to
# the family's register size. A programmed fuse bit reads as 0, as the
# datasheets have it. Optional: forbidden lists sets of its fields that the
# datasheet forbids setting together. The option bytes of an STM8 are its fuses:
# each is at its offset in the memory `option`, and the program can write them
# too.
[fuse.LOW]
at = 0
shipped = 0x62
fields = { CKDIV8 = 7, CKOUT = 6, SUT = "5:4", CKSEL = "3:0" }
checked = true

# The lock bits, in bytes described as the fuses are.
[lock.LOCKBIT]
at = 0
shipped = 0xFF
fields = { BLB1 = "5:4", BLB0 = "3:2", LB = "1:0" }
checked = true

# The input thresholds of the pads that are ports' bits, VIL and VIH, by
# supply: each applies from its vcc up to the next one's. On a chip without
# such pads they are those of all digital pads. A threshold is a voltage above
# GND, of_vcc times VCC and volts more. Either may be left out. At its vcc,
# each pair must lie between the rails with low below high.
[[thresholds]]
vcc = 1.8
low = { of_vcc = 0.2 }
high = { of_vcc = 0.7 }
checked = true

[[thresholds]]
vcc = 2.7
low = { of_vcc = 0.2, volts = -0.1 }
high = { of_vcc = 0.2, volts = 0.9 }
checked = true

# The input thresholds of one of the chip's signals, or of an input of one of
# its peripherals such as "CPU.XTAL1", given as the ports' are, where they
# differ from those.
[[signal_thresholds.RESET]]
vcc = 2.7
low = { of_vcc = 0.1 }
high = { of_vcc = 0.9 }
checked = true

# The input thresholds that firmware can select in place of the ports', by the
# register that selects them, given as the ports' are. Only the RP2040's model
# takes them, for its VOLTAGE_SELECT.
[[alternative_thresholds.VOLTAGE_SELECT]]
vcc = 1.62
low = { of_vcc = 0.35 }
high = { of_vcc = 0.65 }
checked = true

# The input thresholds of one pad, given as the others' are, where they differ
# from those. Only the STM32's models take them.
[[pad.PA2.thresholds]]
vcc = 1.8
low = { of_vcc = 0.1 }
high = { of_vcc = 0.8 }
checked = true

# What the pads drive through, from VOL and VOH. Each kind of output has them by
# supply: a level applies from its vcc up to the next one's, and the lowest below
# its own too. A voltage is given as a threshold is, with the current it is
# measured at. The resistance is the drop from the pad's rail over that current:
# 45 ohm for the 4.1 V at 5 V here. As a chip has at most that, it is not a
# parameter with a minimum, but a test can set what it measured as ROL and ROH,
# or for one pad as ROL(PB5). high is left out for a kind that never drives high.
#
# Where a datasheet gives several voltages at one supply, the level has the one
# that is tested in production, or else that of the smallest current, and where it
# gives them for several temperatures, that of the widest range.
#
# max_sink and max_source are the absolute maximum ratings of the current of one
# pin, driving low and driving high. A datasheet without one has none here.
[output.standard]
max_sink = "40 mA"
max_source = "40 mA"
checked = true

[[output.standard.levels]]
vcc = 3
low = { volts = 0.7, current = "10 mA" }
high = { of_vcc = 1, volts = -0.9, current = "10 mA" }
checked = true

[[output.standard.levels]]
vcc = 5
low = { volts = 1.0, current = "20 mA" }
high = { volts = 4.1, current = "20 mA" }
checked = true

# Another kind of output, which the pads that have it name.
[output.open_drain]
max_sink = "20 mA"
checked = true

[[output.open_drain.levels]]
vcc = 5
low = { volts = 1.0, current = "10 mA" }
checked = true

# The parameters of the datasheet's electrical characteristics: times,
# frequencies, voltages and resistances that differ from one chip to the next. Each is
# under the datasheet's symbol, in ASCII and without subscripts: tRSTTEMPO. A
# symbol with other characters than letters, digits, - and _ is quoted, as
# "tSU(HSE)" is. type is its quantity: "time", "frequency", "voltage" or
# "resistance". minimum, typical and maximum are the datasheet's columns. Each
# is a number and a unit of the type: ps, ns, us, ms or s for a time, Hz, kHz,
# MHz or GHz for a frequency, uV, mV or V for a voltage, ohm, kohm or Mohm for a
# resistance. A parameter has at least one of the three, and none above the
# next. Optional: conditions gives the
# conditions they hold under, as the datasheet does.
[parameter.tRSTTEMPO]
type = "time"
typical = "270 us"
maximum = "500 us"
checked = true

[parameter.fHSI48]
type = "frequency"
minimum = "47.92 MHz"
typical = "48 MHz"
maximum = "48.08 MHz"
conditions = "VDD = 3.0 V, TA = 30 °C"
checked = true

# The pull-up of every pad. That of NRST, for which the datasheet has a table of
# its own, is RPU(NRST). A test can set one pad's alone, as RPU(PA2), which
# needs no entry here.
[parameter.RPU]
type = "resistance"
minimum = "25 kohm"
typical = "40 kohm"
maximum = "55 kohm"
checked = true
```
