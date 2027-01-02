# Changelog

What changes for users of `microsim-arm`.

## 0.3.0

Completes the ARMv8-M core with the MPU, TrustZone, FPv5-SP and coprocessors,
lets two cores share a chip, models wait states, and brings the cycles of the
ARMv6-M and ARMv7-M cores closer to the hardware.

### Breaking changes

- Each architecture needs its feature, and none is on by default: `armv6m`,
  `armv7m` or `armv8m`.
- The noun comes first in the names of functions.
- Uses `microsim-core` 0.3.0 and `microsim-loader` 0.3.0.
- The methods of `Bus` have a parameter that tells whether the access is Secure
  and privileged. An ARMv8-M core tells its chip's peripherals and memories, and
  the accesses of the others have every right.
- `Config` has the new field `wake_cycles`: how long an ARMv6-M core takes to
  wake from WFI or WFE, unless it takes an exception.
- `Config` has a new field, `io_port`: the addresses of a Cortex-M0+'s
  single-cycle I/O port. A single load or store there takes one cycle, and code
  does not run from there.
- `Config` has a new field, `sleeps_alike`, with which the peripherals hear of
  each sleep of the core and not only of deep sleep, and SysTick counts on in
  both.
- `Config` has a new field, `wait_states`: a function that gives the wait states
  of a Cortex-M0+'s data access to an address. Its instruction takes as many
  cycles more.
- `v7m::Config` has the new field `hears_sleep`, with which the peripherals hear
  of each sleep of the core, not only of deep sleep, and SysTick stops for it.
  The mode they hear is the new `deep_sleep::SLEEP`.
- `v8m::Config` has the new field `hears_sleep`, with which the peripherals hear
  of sleep that is not deep too, in which SysTick counts on.
- `v7m::Config` and `v8m::Config` have the new field `dwt_ctrl`, what DWT_CTRL
  says that the chip's DWT has. With it a core has the cycle counter, CYCCNT,
  and DEMCR.TRCENA, which stopped the run. The rest of the DWT still does. On an
  ARMv7-M core an access to its registers without TRCENA is a fault. The counter
  stands still while the core sleeps.
- `v8m::Config` has the new field `security`, with which an ARMv8-M core has the
  Security Extension. It starts in Secure state, with the registers, the
  SysTick, the MPU and the system exceptions of the Non-secure state besides, or
  stays in Non-secure state. The SAU and the chip's `v8m::Idau` tell what each
  address belongs to, and an access or a fetch that they forbid raises a
  SecureFault. Secure code calls Non-secure code with BXNS and BLXNS, and
  Non-secure code calls Secure code through SG. An exception of either state
  interrupts code of either, with r4 to r11 and the floating-point state of
  Secure code stacked and cleared for a Non-secure handler. The cycles that this
  adds are provisional.
- `v8m::Config` has the new field `global_monitor`: where the chip has a global
  exclusive monitor for the exclusive accesses to shareable memory, and for all
  of them with ACTLR.EXTEXCLALL set.
- `v8m::Config` has the new field `coprocessors`, with which a chip adds CP0 to
  CP7 to an ARMv8-M core, each a `v8m::Coprocessor`. CDP, MCR, MCRR, MRC and
  MRRC reach it where CPACR and NSACR permit, and it can stall them, access the
  bus, request the NMI and report a finding. A chip whose coprocessors share
  something gives them to `v8m::Cpu::with_coprocessors`.
- `v7m::scs::Fault` has new variants, which only an ARMv8-M core raises:
  `DataAccess`, `Stacking`, `Unstacking` and `LazySave`, with an MPU, and
  `Secure` and `VectorTable`, with the Security Extension.
- `Layout::hears_core` replaces `hears_fp_flags`. It also has a peripheral hear
  the flags of an ARMv8-M core with the FPU. A chip that used it with one did
  not build.
- `mcu::Layout`, `Memory` and `Builder` are those of
  `microsim_core::chip::layout`.
- Needs Rust 1.95 or later. It was 1.91.

### ARMv8-M

- An ARMv8-M core has the MPU: its regions decide on fetches, loads, stores,
  stacking, unstacking and lazy saves, and TT and TTT report them. Enabling it
  stopped the run before. A reserved encoding, and an exclusive access to
  shareable memory without a global monitor, stop the run.
- An ARMv8-M core with the FPU runs FPv5-SP's data processing, with VSEL,
  VMAXNM, VMINNM, VRINT and the VCVT with a rounding mode that it adds to
  FPv4-SP. It stopped the run before. The cycles are the Cortex-M4's, and
  provisional.
- CP10 of CPACR alone decides on the FPU of an ARMv8-M core, as on the chip. A
  write with another value in CP11 stopped the run.
- NSACR of an ARMv8-M core without the Security Extension has its fixed value.
  Touching it stopped the run.
- VLSTM and VLLDM move the floating-point state on an ARMv8-M core with the
  Security Extension, and FPCCR.TS adds S16 to S31 to what an exception stacks.
- An exception entry, a return or a lazy save on an ARMv8-M core that would move
  the floating-point state while CPACR or NSACR denies access raises a NOCP
  UsageFault.
- BLX to an EXC_RETURN value branches to that address on an ARMv8-M core, and no
  longer returns from the exception.
- A load or a store on an ARMv8-M core that a peripheral answers with
  `PeripheralFault::Refused` raises a precise BusFault.
- `v8m::cpu::cpuid` has the values of `v8m::Config::cpuid` for the Cortex-M33
  r0p3, r0p4 and r1p0, which also selects the erratum that r0p4 fixes. An
  ARMv8-M core has ID_PFR0 and ID_PFR1.
- An ARMv8-M core whose SYST_CALIB says that SysTick has a reference clock,
  while `v8m::Config` has no divider for it, stops the run when SysTick is to
  count that clock. It counted the core clock.
- SysTick of an ARMv8-M core counts a clock domain that the chip gives it with
  `Chip::core_count` as its reference clock. Enabling it while that is stopped
  is a finding.

### ARMv7-M

- `Layout::wait_states` has memories answer an ARMv7-M core after wait states,
  as a `wait_states::WaitStates` says, and `bare::Memory::wait_states` does so
  on the bare machine. The core then models its fetches, which run ahead of the
  instructions.
- `Bus::store_delays_load` says whether a load waits a cycle right after a
  store, on an ARMv7-M core. It does not by default.
- An ARMv7-M core takes no cycle for a NOP or YIELD right after a single load,
  or a single store of 2 cycles or more, and a store with a register offset
  holds up no access to another bus, as on an STM32F411RET6.
- ISB takes 3 cycles on an ARMv7-M core, as on an STM32F411RET6. It took 2.
- A single load or store that the chip refuses with a bus error raises a
  BusFault on an ARMv7-M core: a precise one for a load, and an imprecise one,
  with IMPRECISERR, for a store. Both stopped the run before.
- The bit-band aliases take bytes, half-words, unaligned words and LDM, STM,
  LDRD and STRD, as on an STM32F411RET6. They were faults, as an unaligned
  half-word, an unaligned store whose parts write different bits, VLDR and VSTR
  and their kin, and a load of the PC there still are.

### ARMv6-M

- The ARMv6-M core waits for other bus masters on a chip with a crossbar. It
  notes its accesses with `Bus::run_note`, which does nothing by default.
- An ARMv6-M core enters the handler of an exception that a store to NVIC_ISPR
  or ICSR requested a cycle earlier, as on an RP2040 B1.

### Several architectures

- `Layout::second_core` gives an ARMv6-M or ARMv8-M chip a second core, as the
  RP2040 and the LPC55S69 have. SEV wakes the other core from WFE, and each core
  sees what the other has done up to its own cycle, also in the middle of an LDM
  or STM.
- In a chip with two cores, a write of the other core ends what an exclusive
  load has reserved in the global monitor, and sends an event. `Bus` has
  `reservation_set` and `has_reservation` for that.
- An event that wakes an ARMv6-M or ARMv7-M core from WFE stays in the event
  register, so that the next WFE returns at once. It was lost. On an ARMv6-M
  core an interrupt that wakes it by SEVONPEND leaves none, as on an RP2040 B1.
- The vector of a tail-chained exception is read before its handler begins. On a
  chip with two cores or wait states, the handler's first accesses came a few
  cycles early or late.
- A peripheral of an ARMv7-M or ARMv8-M chip can request the NMI, with the line
  `nvic::NMI_LINE`.
- A segment of an image may go on from one memory into the next.
- `Layout::programs_in_banks` has a peripheral program a memory whose banks
  close one by one, so that the core runs on from the others.
- A peripheral can have a part of a memory lose its supply, with the new
  `MemoryRequest::PowerOffPart`.

## 0.2.0

Adds the ARMv8-M core of the Cortex-M33, and runs the floating-point arithmetic
of the Cortex-M4.

### Breaking changes

- An ARMv7-M core has the bit-band aliases of the Cortex-M4, unless
  `v7m::Config::bit_band` is clear, a new field. An access to one was a fault,
  as nothing was there. LDM, LDRD, VLDR and their kin fault there, and so does
  an access that is not at a word.
- `mcu::Layout::pad` replaces `pin`.
- The states and priorities of an ARMv7-M core's exceptions, such as
  `is_pending`, are in the `nvic` of its `v7m::scs::Scs`, and
  `v7m::scs::FPDSCR_FIELDS` is no longer public.
- `v7m::scs::Fault` has a new variant, `StackOverflow`, which only an ARMv8-M
  core raises, so a `match` on it needs another arm.
- Uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.

### Additions

- Adds the ARMv8-M core of the Cortex-M33 in `v8m`, and a bare machine with it,
  `Machine::cortex_m33()`. Its MPU cannot be enabled, and it has no
  floating-point arithmetic or Security Extension yet. Each stops the run with a
  fault that names it. Its cycle counts are provisional, as they have not been
  measured. A chip with it can have a peripheral of its own on the private
  peripheral bus, from 0xE004_4000 to 0xE00F_FFFF. The core passes privileged
  accesses there to the chip, and an unprivileged one is a BusFault.
- An ARMv7-M core with the FPU runs FPv4-SP's data processing, with FPSCR's
  rounding modes, flush-to-zero, default NaN, alternative half precision and
  cumulative flags. It stopped the run before. The cycles are those of the
  Cortex-M4 TRM's table 7-1, without the cycle an instruction waits for the
  result of the one before.
- `Layout::hears_fp_flags` has a peripheral hear FPSCR's cumulative exception
  flags, the Cortex-M4's FPIXC to FPIOC outputs, whenever they change, with a
  signal that `fp_flags` describes. A chip whose core has no FPU then does not
  build.
- An ARMv7-M chip can have a peripheral of its own on the private peripheral
  bus, from 0xE004_2000 to 0xE00F_EFFF. The core passes privileged accesses
  there to the chip, and an unprivileged one is a BusFault.
- An ARMv7-M chip passes its interrupt lines past IRQ63 to the NVIC, up to the
  240 it can have, and `mcu::Layout::place_lines` places a peripheral's lines
  there. Before, it passed IRQ0 to IRQ63 only.
- `Layout::place_sources` has a peripheral's sources of an interrupt line start
  at another bit than 0.
- `mcu::Layout::core_ram` adds RAM that only the core reaches, where a bus
  master finds nothing. A memory's guard can have areas that take no writes, and
  any memory can have a guard, not only one that a peripheral programs.
- A peripheral of an ARMv6-M chip can request the NMI, with the interrupt line
  `mcu::NMI_LINE`. `Cpu::set_nmi_line` does so on a core without a chip.

### Fixes

- An ARMv7-M core's new floating-point context starts with FPSCR's flags and
  NZCV clear, as on a revision Y STM32F303RET6. It kept them, as the
  architecture's pseudocode does.
- A chip with an ARMv7-M core runs on after a lazy save of the floating-point
  state. It took the save for a branch to itself, and the core stopped there.
- An ARMv7-M core no longer counts as asleep after an instruction that takes no
  cycles, such as a store right after a load. A chip with one stopped, or
  skipped the time until its next event.
- An ARMv7-M core takes a cycle more for a load or store whose address uses the
  result of a 16-bit shift by a register, as after other data processing.

## 0.1.0

The first release, with the ARMv6-M core of the Cortex-M0+ and the ARMv7-M core
of the Cortex-M4.
