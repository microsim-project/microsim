# The host of a USB serial port

`terminal.c` sends letters to a serial port on the OTG_HS of the STM32U5A5, and
compares what comes back with their upper case, as the program in
`../../u545/serial` has it. It is built with
[TinyUSB](https://github.com/hathach/tinyusb) at the commit that `../build.sh`
names, which builds it twice: as `terminal.elf`, and as `terminal-dma.elf` with
the DMA of the OTG_HS.

TinyUSB is by Ha Thach and others, under the MIT License in its `LICENSE`, and
the program has parts of it.
