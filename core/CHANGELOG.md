# Changelog

What changes for users of `microsim-core`.

## 0.3.0 (unreleased)

- Breaking: the noun comes first in the names of functions.
- Breaking: uses `microsim-loader` 0.3.0.
- `BusCx::peripheral_signal` may be called from a poll and from
  `Peripheral::signal`, not only from a register access.
- `BusCx::core_signal` has a peripheral tell a core something, for a core that
  takes `Core::signal`.
- `chip::layout::Layout::crossbar` has the cores and the DMA of a chip wait for
  each other where they ask for the same port, as `chip::crossbar` says.
  `BusCx::crossbar` is how a peripheral has its part in it, and
  `BusCx::chip_cycle` gives the cycle that it counts in.
- Needs Rust 1.95 or later. It was 1.91.
- Breaking: `MemoryRequest` has the new variants `ForbidCode`, with which a
  peripheral has the core's fetches from a memory fault, `PowerOffPart`, with
  which a part of a memory loses its supply, `Hide`, with which pages of a
  flash cannot be read for a while, and `WaitStates`, with which it sets the wait
  states of one.
- `chip::layout::Layout::wait_states` has memories answer the core after wait
  states, as a `chip::wait_states::WaitStates` says. Only the ARMv7-M cores of
  `microsim-arm` wait for them.
- `layout::Builder::claim_part` and `AddressMap::claim_part` give a peripheral
  addresses as a part with a name of its own, which the fault of an access there
  has.
- `AddressMap::claim_shared` gives an address to several peripherals, for a
  register of which each has some bits.
- `Machine::with_second_core` gives a chip a second core, which
  `Machine::core` returns. The cores take turns in the order of their cycles.
  `BusCx::core` tells a peripheral which of them makes an access, and
  `BusCx::core_reset` holds one in reset alone. `BusCx::core_release_with` lets
  it out with a vector table, for a core that takes `Core::reset_with`, and
  `Builder::second_config` has it differ from the first.
- The time of a chip with two cores passes while a peripheral holds it in reset.
- `BusCx::core_restart` has a peripheral reset a core alone, also that of a chip
  with a single core.
- `chip::layout::Memory` keeps the reservations of a chip's global exclusive
  monitor, which a write of the other core or of a bus master ends:
  `reservation_set`, `has_reservation` and `reservations_end`. A core whose
  reservation a bus master ends gets an event, by
  `chip::Memory::reservations_lost_take`. `Chip::core_number` tells which core
  executes.
- Breaking: `Step` has the new variant `Paused`, with which an instruction of
  several accesses lets the other core go in between, and `sim::Cpu::step` takes
  the time until which nothing else happens.
- `chip::layout` has `Layout`, `Memory` and `Builder`, with which a chip of any
  core is put together. They were in `microsim-arm`.
- `chip::layout::Memory::is_closed` says whether a peripheral has closed the
  memory at an address.
- `chip::layout::Memory::load` takes firmware at the addresses of an alias too.
- `Reset` has the new variant `LowPower`, for a chip that an option has reset
  instead of going into a low-power mode.
- `FindingKind` has the new variant `ClockStep`, for a clock that changes its
  frequency by more at once than the core allows.
- `FindingKind` has the new variant `Assertion`, for an assertion that the
  hardware checks for the firmware, such as a coprocessor, and that does not
  hold.
- `BusCx::wakes_at` tells a peripheral where a core goes on that wakes, if the
  core has the new `Core::wakes_at`.
- `Nets::change_take` returns a net that changed several times only once.
- `FindingKind` has the new variant `IllegalInstruction`, for a CPU that runs an
  illegal instruction and takes the exception for it.
- `Nets::input_add_switched` registers an input with several sets of thresholds,
  which `Nets::input_switch` and `BusCx::input_switch` switch between. Breaking:
  `Effect` has the new variant `SwitchInput` for it.
- `FindingKind` has the new variant `InputDisabled`, for a read of a pin whose
  digital input is off.
- `MemoryMapped::write` gets a value whose bits above the size of the access are
  0. They were those of the core's register, so that a store of a half-word that
  was sign-extended could be a fault for reserved bits.
- A task's wait for a net that began at the instant of a scheduled drive of that
  net could miss the net's next change.
- Breaking: an access has `peripheral::Rights`, whether it is Secure and whether
  it is privileged, which `BusCx::rights` tells a peripheral. A core gives them
  with the new `Request::AccessAs`, and a bus master with `Cx::bus_read_as` and
  `Cx::bus_write_as`. All others have every right. `WaitRequest::Access` and
  `task::Deferred` have a field for them.
- Breaking: `MemoryRequest` has the new variant `Partition`, with which a
  peripheral has each block of a memory take only the accesses with some rights.
  A refused read or write goes to the peripheral that has the address, and a
  refused fetch faults. `chip::Memory::master_refused` tells this of a bus
  master's access.
- `MemoryMapped::is_reached_in_reset` lets a peripheral take accesses while it is
  held in reset alone.
- Breaking: `MemoryRequest` has the new variant `Restrict`, with which a
  peripheral has the core only read, write or run code at some addresses, by the
  new `Area`.
- What a peripheral asks with `BusCx::wait` from a register access, a signal, a
  reset or the like, rather than from its poll, counts as its own. It counted as
  that of the peripheral polled next, so that a `WaitRequest::Cancel` could end
  another peripheral's wait.
- `Layout::pages` has a flash memory keep count of its blank pages, for a chip
  on which reading one is a fault. `BusCx::is_debugger` tells an access from
  outside the chip. `Layout::contents` gives a memory what the factory
  programs into it.
- Breaking: `PeripheralFault` has the new variant `Refused`, with which a
  peripheral answers an access with a bus error. A bus master gets a `BusError`.
- `BusCx::core_rights_set` has the accesses of a core carry other rights than
  its own, and `BusCx::core_lines_hide` hides interrupt lines from a core of a
  chip with two. `Lines::without` takes lines out of a set.
- A memory in blocks lets the accesses through that the peripheral that has its
  address makes as a bus master.
- A core waits for an edge of the clock that `BusCx::clock_switch` puts off, and
  `Standalone::now` with it. It ran ahead to that edge, and the simulation with
  it, past the end of a run. A peripheral polled between two edges can bring the
  next one forward.
- Adds `sim::air`, the air that the radios of a simulation share: who sent
  which bits when, on which carrier, and how much of a signal is lost between
  two radios, which `Sim::air_loss_set` says. A task sends with
  `TaskCx::air_start`, `air_send` and `air_end`, and a chip's peripheral with
  `BusCx::air_change`. They wait with `air_changed`. Breaking: `Effect` has the
  new variant `Air` for it.
- `BusCx::component` says which component of the board the chip is.
- `FindingKind` has the new variant `Reception`, for a signal that a radio
  receives only by luck.
- `FindingKind` has the new variant `Undocumented`, for firmware that does what
  a datasheet does not define and a chip was seen to take.
- Adds `part::Document`, a document of a part, such as its datasheet, with its
  revision and where its vendor has it.
- `BusCx::shared_mut_unpolled` changes what the peripherals share without the
  chip polling any of them, for what no poll depends on.
- `Chip::core_count` has a core count a clock domain besides its own clock, for a
  core that takes `Core::count_set`. It gets the edges as a `DomainCount`.
- `chip::layout::Layout::store_delays` has a load from some memories wait a
  cycle right after a store to them, on an ARMv7-M core.

## 0.2.0

Tells a chip's pads from its package's pins, so that `pad` replaces `pin`,
renames `run_to` to `advance_to`, makes the errors of what a test sets typed,
makes the enums of faults, findings and errors `#[non_exhaustive]`, removes
`Package`, and gives chips up to 256 interrupt lines.

### Breaking changes

- What has a name such as `"PB5"` is a pad, and a pin is one of the package.
  `Part::pad` and `Machine::pad` replace `pin`, `pads` replaces `pins`, and
  `MachineBuilder::pad` replaces `connect`. `Wiring` has `pads`, and the error
  is `NoSuchPad`.
- `Sim::run_to` and `Standalone::run_to` are called `advance_to`, as they always
  get to the given time, while `run_until` stops once nothing more can happen.
- What a test sets of a part is refused with the new `part::SetupError`, which
  was a `String`: in `Parameters::param` and `param_force` and in the methods of
  `Blueprint`. It says what was set, in `part::Item`, and which names there are.
  The messages stay as they were, but where a name is unknown they list those
  the part has.
- Text that is no `Identifier` is refused with `ParseIdentifierError`, which was
  a `String`.
- `SetError` has the new variants `NotA` and `ZeroResistance`, and
  `SetError::Bytes` has the identifier as text and how many bytes it has.
- `Fault`, `ComponentFault`, `PeripheralFault`, `FindingKind`, `BuildError`,
  `SetError` and `peripheral::Reset` are `#[non_exhaustive]`, so a `match` on
  them needs an arm for the rest.
- A change of a net from before its last one stops the run with a new
  `Fault::OutOfOrder`, and `Nets::take_disorder` gives it. It was a panic.
- `package::Package` is gone. The descriptions of `microsim-parts` and
  `microsim-desc` have the pins of a part by name.
- `sim::AsyncCx` is gone. A task has `TaskCx` and a peripheral `Cx`, whose own
  methods do the same, the latter in cycles.
- `Core::advance` and `Core::has_work` take the chip's lines as a `&Lines`, a
  set of lines 0 to 255, where they took a `u64`, and `chip::Io::interrupts`
  gives one.
- `Guard` has `read_only`, areas of a memory that nothing writes to, and any
  peripheral may ask for a guard of any memory.
- `ClockChange` has a new field, `at`, which puts the edge of the change no
  sooner than a time, and `BusCx::synchronise_clock` asks for such a change, as
  a synchronised switch of clock makes. `OscillatorSource::Phased` has a new
  field, `lead`, an edge before the clock's own, the old clock's last.
- `sim::Loan`, `sim::Scheduler`, `sim::EventId`, `sim::Woken` and
  `chip::wire_own_supplies` are no longer public. Nothing outside the crate used
  them.
- Uses `microsim-loader` 0.2.0.

### Additions

- `peripheral::Reset` has the new variant `Usb`, for a reset of the chip by the
  reset of its USB bus.
- The functions of `Sim`, `Nets` and `Standalone` that take a voltage, such as
  `Sim::add_supply` and `Nets::crossing`, take a `Voltage` as well as an `f64`,
  which is rounded to the nearest microvolt. `move_crossing` and `aim_crossing`
  of a task or peripheral take an `f64` as well as a `Voltage`.
- `Quantity::changed` and `Measured::changed` have a task wait for the next step
  of what a test sets, and `Measured::now` reads it in a task.
- `SetError` and `BuildError` give the error that they wrap as their `source`.
- A peripheral can defer an access of a bus master, such as a DMA, with
  `BusCx::defer`, where that was a fault. While a peripheral has an access to
  answer, others to it by the core or bus masters wait for their turn.
- `Peripherals::place_lines` has a peripheral's interrupt lines start at another
  of the chip's lines than 0, so that a chip can have lines up to 255. A
  peripheral still requests 64 at most, from its first.
- `Peripherals::place_sources` has a peripheral's sources of an interrupt line
  start at another bit than 0 in what `BusCx::interrupt_sources` gives, for a
  line that several peripherals share.

### Fixes

- `BusCx::clock_started` gives an oscillator with edges of its own the edge with
  which it last started, where it panicked.
- `Nets::wave_changes`, and so a wait for a net's wave, counts a driver that
  starts or stops on a net whose level is not solved, such as one with a crystal
  or a capacitor on it. Its level is unknown before and after.
- `Clock::change` replaces a change from the same edge altogether. Before, the
  edge kept the time that a first change with a phase had moved it to. It also
  replaces a change from the edge after, which was a panic.
- A chip's reset just before a change of its clock no longer panics. The change
  does not come.
- A peripheral's wait for its clock to change, `Cx::clock_changed`, is no longer
  lost when the clock of another domain changes first.
- A comparator that is aimed at another net with the same clock no longer counts
  the edges from before as changes of that net.
- A driven net that becomes a rail, or gets a source on it, is at its new
  voltage at once, and inputs read what is added from then on. Before, both
  could keep the old value until something else changed.
- A run that ends as `Stop::Halted` leaves every CPU at the time it ended.
  Before, each stayed where it had stopped, and could run in the past in the
  next run.
- `Machine::load` and `Machine::reset_core` end an instruction that waits for a
  peripheral. Before, the core started again as if the answer were to its first
  access.
- `check_frequency` no longer reports a clock at exactly the maximum frequency,
  if its period is no whole number of picoseconds.
- A chip that is held in reset, or asleep with its clock stopped, no longer
  reports a speed grade finding for a clock of 0 Hz.

## 0.1.0

The first release, with simulation time, nets and pins, tasks and devices, the
framework for peripherals, faults and findings, and waveform output as VCD.
