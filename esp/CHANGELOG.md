# Changelog

What changes for users of `microsim-esp`.

## 0.1.0

The first release. It simulates Espressif's ESP32-C3, without its radio.
Touching anything without a model is a fault that names the register.

- Runs a program from the SRAM, or the image of a boot ROM that `Config::rom`
  takes, on the ESP-RISC-V CPU, with the interrupt matrix, the GPIO and its
  matrix, and the IO MUX.
- The cycles of the CPU's instructions, and of its accesses to the peripherals
  and the RTC memory, are those measured on a chip.
- Starts from a flash on its pins, behind ESP-IDF's second stage boot loader or
  by direct boot. SPI0, SPI1, the cache with its locks and preloads, and the MMU
  have models. On a miss the CPU goes on once its word has arrived, as measured
  on the chip. The encryption, the permissions of the flash and the suspending
  of an erase are faults.
- The clocks, with the PLL and its set-up over the internal I2C bus, the RTC
  controller with its timer and without sleep, the resets by software, and the
  pin CHIP_EN.
- The system timer, and the timer groups with the measurement of the RTC's
  clocks.
- The watchdogs of the timer groups and of the RTC, with the flash boot
  protection, and the super watchdog. As on the chip, a program in the SRAM has
  to feed them or turn them off.
- The UARTs, with hardware flow control, breaks and the loopback. RS485, IrDA,
  flow control by software and the detection of the baud rate are faults.
- The USB Serial/JTAG, a USB device on GPIO18 and GPIO19 with its serial port,
  whose RTS resets the chip. JTAG over USB and a reset into the download mode
  are faults.
- The SHA accelerator without DMA, and the random number generator, whose
  numbers follow from the simulation's seed. The SAR ADC runs as a source of
  noise only, and measures nothing.
- The permissions of the CPU to the SRAM and the RTC fast memory (PMS), of which
  a violation is a fault, and the lines that split the SRAM. Permissions other
  than those are faults as well.
- Of the debug assistant, the monitor of the stack pointer and the log of the
  program counter.
- The registers for the power and the clocks of the memories and the radio that
  ESP-IDF and esp-hal write as they start. They keep their values and do
  nothing, but for the clock of the random number generator. The radio itself
  has no model.
- The eFuses, which cannot be programmed. `Config::efuse` sets them, and
  `Config::revision` chooses the silicon revision, which is otherwise the last
  one that the boot ROM is for.
