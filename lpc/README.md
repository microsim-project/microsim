# microsim-lpc

NXP's LPC microcontrollers for Microsim: the LPC55S69. It has the chip's two
Cortex-M33 cores, the flash and the RAM, and starts an image in Secure state or,
if it is a TrustZone disabled one, in Non-secure state. The image is a plain
one, or one with a CRC, which can have a TrustZone preset. A signed one is a
fault.

Of the peripherals, it has the clocks and the resets in SYSCON, the oscillators
and PLLs with their controls in ANACTRL and the PMC, the pins with IOCON, the
GPIO and the secure GPIO, their interrupts in PINT, the secure PINT and the
GINTs, the Flexcomm interfaces as USARTs, SPIs and I2Cs, both USB ports as
devices at full speed, the DMAs, the ADC, the comparator, the PLU, the CRC
engine, the hash and AES engine, the random number generator, the PUF, PRINCE,
the CTIMERs, the SCTimer, the MRT, the micro-tick timer, the RTC, the OS event
timer, the watchdog, the mailbox between the cores, the secure AHB controller,
which checks the accesses to all of them, and the flash controller, which erases
and programs the flash. Another stops the run with a fault that names it and its
register when the firmware touches it.

The boot ROM is not NXP's. A stand-in at its addresses has the functions with
which firmware erases, programs, reads and verifies the flash and reads and
writes the protected flash region, as the manual describes them, and the one that
puts the chip into deep-sleep mode. Power-down and deep power-down mode are
faults.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
