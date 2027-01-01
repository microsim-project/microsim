# Programs for the ESP32-C3

Three programs for an ESP32-C3 Super Mini, each with esp-hal in `hal` and with
ESP-IDF in `idf`. `blink` has the LED on GPIO8 on for 100 ms of each 500 ms,
`echo` sends back in upper case what comes in on UART0, and `hello` greets ten
times a second over the USB Serial/JTAG. They are for the tests of
`microsim-esp`, and the published crate does not have them.

The images are as they are flashed: an app at 0x10000, `partitions.bin` at
0x8000, and a boot loader at 0. Those of ESP-IDF have `idf-bootloader.bin`, and
those of esp-hal the one in `bootloader`. `build.sh` builds them.

The images have parts of these projects:

- [ESP-IDF](https://github.com/espressif/esp-idf) v5.5.2 by Espressif, under the
  Apache License 2.0 in `bootloader/LICENSE.txt`. In it are the kernel of
  FreeRTOS by Amazon.com, Inc., under the MIT License in `licences/FreeRTOS.md`,
  the C library newlib, under the licences in `licences/newlib.txt`, and the
  allocator TLSF by Matthew Conte, under the licence in `licences/tlsf.txt`.
- [esp-hal](https://github.com/esp-rs/esp-hal) 1.3.0 and the crates that
  `hal/Cargo.lock` names, used under the Apache License 2.0 too where they offer
  it. `riscv` and `riscv-rt` by the RISC-V team are under the licence in
  `licences/riscv.txt`.
