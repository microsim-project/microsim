# Changelog

What changes for users of `microsim-riscv`.

## 0.3.0

Adds the QingKe V2A core of the CH32V003 and the ESP-RISC-V CPU of the ESP32-C3,
and builds microcontrollers with one or two Hazard3 cores. Each core has a
feature.

### Breaking changes

- Each core needs its feature, `esp-rv`, `hazard3` or `qingke`, and none is on
  by default.
- The Hazard3 core and its bare machine are in the module `hazard3`, such as
  `hazard3::Cpu` for `Cpu`.
- The noun comes first in the names of functions.
- Uses `microsim-core` 0.3.0 and `microsim-loader` 0.3.0.
- The Hazard3 takes a bus error as an access fault exception, as on the chip.
  That is an access which a `hazard3::Bus` fails with `BadDataAddress` or
  `BadProgramAddress`, or a peripheral with `BadDataAddress`, and on the bare
  machine one outside the memories. Before, it stopped the run.
- Hazard3's Zcmp instructions wait for each access that a `hazard3::Bus` leaves
  to others, and an AMO for its read where the bus grants no reservation, after
  which it raises its access fault. Before, both stopped the run.
  `hazard3::Cpu::resume` returns a `Progress`, as an instruction can wait again.
- The Hazard3 waits for a fetch that a `hazard3::Bus` leaves to others, such as
  one from an external flash. `Bus::fetch` returns an `Answer`.
- `hazard3::Config` has the new field `power_up`, with which a core can release
  its power while it sleeps, as MSLEEP.POWERDOWN has it. It stopped the run.
- Needs Rust 1.95 or later. It was 1.91.

### New cores

- The QingKe V2A core of the CH32V003 and a bare machine, in the module
  `qingke`. It runs RV32EC and WCH's own XW. Its cycle counts are provisional.
  SysTick and the PFIC, the interrupt controller, are part of it, with nesting,
  the hardware's saving of registers and the handlers without a vector table.
- `qingke::Mcu`, a microcontroller with a QingKe V2A core, and
  `qingke::Describe` and `qingke::Builder`, which describe one. With
  `qingke::Config::deep_sleep` it leaves deep sleep to the chip's peripherals.
- The QingKe's debug mode, in the module `qingke::debug`: halting, resuming,
  single steps, breakpoints by EBREAK, abstract commands and the program buffer.
  The peripheral that `Layout::hears_core` names is the chip's debug module.
- The ESP-RISC-V CPU of the ESP32-C3, in the module `esp_rv`, with a bare
  machine and the microcontroller that a chip is built on. It runs RV32IMC in
  M-mode and U-mode, with the PMP, the trigger units, which raise breakpoint
  exceptions, and the performance counter with the CSRs that the manual leaves
  out. Its cycle counts are those measured on an ESP32-C3. A store right after a
  misaligned load from read-only memory stops the run, by the erratum CPU-863.
  Loads and stores take as long as `mcu::Config::waits` has it. The
  microcontroller has the interrupt matrix, the interrupt controller, the log of
  the PC at a reset and the monitor of the SP.

### Hazard3

- `hazard3::mcu`, a microcontroller with a Hazard3 core, of which chips are
  built. What `Config::user_refused` names is a bus error in U-mode. `Hart::new`
  makes the core alone, for a chip that builds around it itself.
- Two Hazard3 cores can share a chip. An unblock signal of either goes to both.
  A write of one ends what the other has reserved in the global monitor, and
  unblocks it, and an AMO tries again then. `Bus::turn_wait` has an exclusive
  access wait for what comes before it.
- The bus of a Hazard3 is told of the cycle in which an access goes out, which
  for one that waits for a load is later than its first.
- Hazard3: a sleep with MSLEEP.DEEPSLEEP has a model. It wakes a cycle later,
  and mcycle stands still in it. It stopped the run.
- The peripherals of a `hazard3::mcu` hear of each sleep and wake of a core,
  with the mode `hazard3::mcu::DEEP_SLEEP` if it has released its power and
  `hazard3::mcu::STALL` if not.
- Hazard3: mepc of an exception at an instruction where the core predicted a
  branch is what the chip has, and a division that a jump squashes counts as
  retired.

## 0.2.0

- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.

## 0.1.0

The first release, with the Hazard3 core of the RP2350.
