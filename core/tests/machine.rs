//! What a `Machine` does with any core: when the core runs, sleeps and
//! waits, timed in its clock's cycles.

use std::collections::BTreeMap;
use std::pin::pin;
use std::task::Waker;

use futures_util::future::{Either, select};
use microsim_core::FindingKind;
use microsim_core::chip::{
    BuildError, Machine, SharedState, SpeedGrade, Standalone, Supply, SupplyPin,
};
use microsim_core::fault::PeripheralFault;
use microsim_core::param::Limits;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{
    AddressMap, BusCx, MemoryMapped, Peripheral, Peripherals, Reset, Signal, Size, WaitFor,
    WaitRequest,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails, SourceId, Square};
use microsim_core::sim::{Builder, Cpu, Id, Rate, Sim, Stop, Time, join};
use microsim_core::units::{Frequency, Voltage};
use microsim_loader::{LoadError, Segment};

use crate::toy;
use crate::toy::{Config, Done, Op, Toy};

/// Where the peripherals are on the bus.
const DEV: u32 = 0x4000_0000;
const DEV2: u32 = 0x4000_1000;
const DMA: u32 = 0x4000_2000;

/// A register of a [`Dev`] that reads as [`VALUE_READ`].
const VALUE: u32 = 0x0;
/// A register of a [`Dev`] whose read is answered [`SLOW_DELAY`] cycles
/// later, as [`SLOW_READ`].
const SLOW: u32 = 0x4;
/// A register of a [`Dev`] whose read halts the core for [`HALT_CYCLES`]
/// after the instruction.
const HALT: u32 = 0x8;
/// A register of a [`Dev`] that reads as [`OTHER_READ`].
const OTHER: u32 = 0xC;
/// A register of a [`Dev`] whose read has it send the core an event.
const EVENT: u32 = 0x10;
/// As [`EVENT`], but the read changes the frequency of the chip's clock too.
const EVENT_AND_CLOCK: u32 = 0x14;
/// A register of a [`Dev`] whose read has it tell the core signals 1 and 2, and
/// change the frequency of the chip's clock.
const SIGNALS: u32 = 0x18;
/// As [`SIGNALS`], but the read has the chip reset too.
const SIGNALS_AND_RESET: u32 = 0x1C;

const VALUE_READ: u32 = 0x1234;
const OTHER_READ: u32 = 0x9ABC;
const SLOW_READ: u32 = 0x5678;
const SLOW_DELAY: u64 = 5;
const HALT_CYCLES: u64 = 4;

/// A peripheral that answers reads in the ways a core has to wait for, and
/// requests interrupts from a cycle on.
#[derive(Clone)]
struct Dev {
    base: u32,
    /// The cycle from which it requests interrupts, and their lines.
    irq: Option<(u64, u64)>,
    /// It tells the core signal 3 in the next reset.
    tells: bool,
}

impl MemoryMapped for Dev {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match addr - self.base {
            VALUE => Ok(VALUE_READ),
            OTHER => Ok(OTHER_READ),
            SLOW => {
                cx.defer()?;
                Ok(0)
            }
            HALT => {
                cx.core_halt(HALT_CYCLES);
                Ok(0)
            }
            EVENT => {
                cx.event_send();
                Ok(0)
            }
            EVENT_AND_CLOCK => {
                cx.event_send();
                cx.frequency_set(cx.cycle + 1, 2_000_000);
                Ok(0)
            }
            offset @ (SIGNALS | SIGNALS_AND_RESET) => {
                for number in [1, 2] {
                    cx.core_signal(0, Signal { number, data: [0; 2] });
                }
                match offset {
                    SIGNALS => cx.frequency_set(cx.cycle + 1, 2_000_000),
                    _ => {
                        self.tells = true;
                        cx.hold_in_reset(Reset::Software);
                    }
                }
                Ok(0)
            }
            offset => Err(PeripheralFault::NoModel { register: None, offset }),
        }
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::NoModel { register: None, offset: addr - self.base })
    }
}

impl Registers for Dev {
    /// Lets the chip go if it has the reset itself.
    fn reset(&mut self, _: &Dev, _: Reset, cx: &mut BusCx) {
        if std::mem::take(&mut self.tells) {
            cx.core_signal(0, Signal { number: 3, data: [0; 2] });
            cx.reset_release();
        }
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        self.irq.filter(|&(at, _)| cycle >= at).map_or(0, |(_, lines)| lines)
    }
}

/// Answer slow reads, and be polled when the interrupts start, so that the
/// chip looks at its requests then.
async fn run(cx: Cx<Dev>) {
    let answer = async {
        loop {
            let deferred = cx.deferred().await;
            cx.clocks(SLOW_DELAY).await;
            cx.answer(deferred, Ok(SLOW_READ));
        }
    };
    let irq = async {
        if let Some((at, _)) = cx.regs(|dev| dev.irq) {
            cx.until(at).await;
        }
    };
    join(answer, irq).await;
}

/// A peripheral that reads two registers of DEV at once over the bus, as a
/// DMA does, at cycle 2, and keeps what it read in two registers.
#[derive(Clone, Default)]
struct Dma {
    read: [u32; 2],
    /// Whether it gives up the first read as soon as it asks for it.
    gives_up: bool,
}

impl MemoryMapped for Dma {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(self.read[((addr - DMA) / 4) as usize])
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::NoModel { register: None, offset: addr - DMA })
    }
}

impl Registers for Dma {}

async fn copy(cx: Cx<Dma>) {
    cx.until(2).await;
    let first = async {
        let read = pin!(cx.bus_read(DEV + VALUE, Size::Word));
        if !cx.regs(|dma| dma.gives_up) {
            return read.await;
        }
        // The read asks first, then the wait for a cycle that has come
        // wins.
        match select(read, pin!(cx.until(2))).await {
            Either::Left((read, _)) => read,
            Either::Right(_) => Ok(0),
        }
    };
    // The other read asks first, so that the first is given up after it.
    let (other, value) = join(cx.bus_read(DEV + OTHER, Size::Word), first).await;
    let read = [value, other].map(|read| read.expect("DEV has the register"));
    cx.regs(|dma| dma.read = read);
}

/// A chip at 1 MHz, so that cycle n starts at n µs, running `ops`, with a
/// DEV at each of `devs`: its address, and when it requests which
/// interrupts.
fn chip_with(ops: &[Op], devs: &[(u32, Option<(u64, u64)>)], dma: Option<Dma>) -> Standalone<Toy> {
    Standalone::new(config(ops, devs, dma)).expect("the chip builds")
}

/// What [`chip_with`] builds a chip from.
fn config(ops: &[Op], devs: &[(u32, Option<(u64, u64)>)], dma: Option<Dma>) -> Config {
    let devs = devs.to_vec();
    let peripherals = Box::new(move |_: &mut Builder| {
        let mut peripherals = Peripherals::new();
        let mut map = AddressMap::new();
        for (index, (base, irq)) in devs.into_iter().enumerate() {
            let dev = peripherals
                .push(format!("DEV{index}"), Async::new(Dev { base, irq, tells: false }, run));
            map.claim(base, base + 0xff, dev);
        }
        if let Some(dma) = dma {
            let dma = peripherals.push("DMA", Async::new(dma, copy));
            map.claim(DMA, DMA + 0xff, dma);
        }
        (peripherals, map)
    });
    let shared = SharedState::default();
    Config {
        rate: 1_000_000.into(),
        ops: ops.to_vec(),
        second: None,
        peripherals,
        shared,
        pins: BTreeMap::new(),
        supplies: Vec::new(),
        setup: toy::as_built(),
    }
}

/// A chip with one DEV, requesting interrupt 0 from `irq_at`.
fn chip(ops: &[Op], irq_at: Option<u64>) -> Standalone<Toy> {
    chip_with(ops, &[(DEV, irq_at.map(|at| (at, 1)))], None)
}

/// Run until the core has done everything and sleeps for good.
fn run_out(chip: &mut Standalone<Toy>) {
    assert_eq!(chip.run_until(Time::from_ms(1)), Ok(Stop::Halted));
}

#[test]
fn a_read_reads_what_the_peripheral_answers() {
    let mut chip = chip(&[Op::Run(2), Op::Read(DEV + VALUE)], None);
    run_out(&mut chip);
    assert_eq!(chip.cpu.done, [(2, Done::Read(VALUE_READ))]);
    assert_eq!(chip.cycles(), 3);
}

#[test]
fn an_access_that_faults_stops_the_run() {
    let mut chip = chip(&[Op::Read(DEV + 0x40)], None);
    let fault = chip.run_until(Time::from_ms(1)).expect_err("the read faults");
    assert_eq!(
        fault.to_string(),
        "U1 (toy): DEV0: offset 0x40, where it has no register, is not modelled yet"
    );
}

/// A core asleep until a timer of its own wakes at that timer's cycle.
#[test]
fn a_core_wakes_at_its_own_next_event() {
    let mut chip = chip(&[Op::Run(2), Op::Sleep(5), Op::Read(DEV + VALUE)], None);
    run_out(&mut chip);
    assert_eq!(chip.cpu.done, [(7, Done::Woke), (7, Done::Read(VALUE_READ))]);
}

/// A core in a loop of 3 cycles from cycle 1, which an interrupt from cycle
/// 11 ends, sees it only at the end of a turn: at cycle 13.
#[test]
fn an_idle_loop_skips_ahead_in_whole_turns() {
    let mut chip = chip(&[Op::Run(1), Op::Spin(3)], Some(11));
    run_out(&mut chip);
    assert_eq!(chip.cpu.done, [(13, Done::Spun(1))]);
}

/// An interrupt that starts during a turn of the loop, before the core is
/// blocked, ends the loop with that turn.
#[test]
fn an_interrupt_during_a_turn_of_an_idle_loop_ends_it() {
    let mut chip = chip(&[Op::Spin(3)], Some(2));
    run_out(&mut chip);
    assert_eq!(chip.cpu.done, [(3, Done::Spun(1))]);
}

/// An access that the peripheral answers later takes until the answer, and
/// the core carries on from there.
#[test]
fn an_answer_given_later_makes_the_instruction_longer() {
    let mut chip = chip(&[Op::Run(2), Op::Read(DEV + SLOW), Op::Read(DEV + VALUE)], None);
    run_out(&mut chip);
    let answered = 2 + SLOW_DELAY;
    assert_eq!(
        chip.cpu.done,
        [(answered, Done::Read(SLOW_READ)), (answered + 1, Done::Read(VALUE_READ))]
    );
}

/// Loading firmware ends the instruction that waits for a peripheral. The
/// answer to it comes at cycle 7, when the core waits for another one.
#[test]
fn a_load_starts_a_core_that_waits_for_an_answer_again() {
    let mut chip = chip(&[Op::Run(2), Op::Read(DEV + SLOW), Op::Read(DEV + VALUE)], None);
    assert_eq!(chip.run_until(Time::from_us(4)), Ok(Stop::Deadline));
    chip.load(&[]).unwrap();
    assert_eq!(chip.cycles(), 4, "the time it waited has passed");
    run_out(&mut chip);
    let answered = 2 + SLOW_DELAY + SLOW_DELAY;
    assert_eq!(
        chip.cpu.done,
        [(answered, Done::Read(SLOW_READ)), (answered + 1, Done::Read(VALUE_READ))]
    );
}

/// The peripherals start again too, so the first access has no answer.
#[test]
fn a_reset_after_a_load_leaves_no_answer_to_come() {
    let mut chip = chip(&[Op::Run(2), Op::Read(DEV + SLOW)], None);
    assert_eq!(chip.run_until(Time::from_us(4)), Ok(Stop::Deadline));
    chip.load(&[]).unwrap();
    let id = chip.id;
    Machine::reset_in(&mut chip.sim, id, Reset::External).unwrap();
    run_out(&mut chip);
    assert_eq!(chip.cpu.done, [(4 + 2 + SLOW_DELAY, Done::Read(SLOW_READ))]);
}

/// A halt that an access asks for starts once its instruction is over.
#[test]
fn a_halt_starts_once_the_instruction_is_over() {
    let mut chip = chip(&[Op::Run(2), Op::Read(DEV + HALT), Op::Read(DEV + VALUE)], None);
    run_out(&mut chip);
    assert_eq!(chip.cpu.done, [(2, Done::Read(0)), (3 + HALT_CYCLES, Done::Read(VALUE_READ))]);
}

/// An event that an access has a peripheral send reaches the core once the
/// instruction is over.
#[test]
fn an_event_reaches_the_core_once() {
    let mut chip = chip(&[Op::Read(DEV + EVENT), Op::Run(3), Op::Read(DEV + VALUE)], None);
    run_out(&mut chip);
    let done = [(0, Done::Read(0)), (1, Done::Event), (4, Done::Read(VALUE_READ))];
    assert_eq!(chip.cpu.done, done);
}

/// An event reaches the core also if the clock changes with it, which has the
/// chip go through its peripherals again.
#[test]
fn an_event_reaches_the_core_through_a_change_of_the_clock() {
    let mut chip = chip(&[Op::Read(DEV + EVENT_AND_CLOCK), Op::Run(3)], None);
    run_out(&mut chip);
    assert_eq!(chip.cpu.done, [(0, Done::Read(0)), (1, Done::Event)]);
}

/// The core hears what a peripheral tells it in order, before its next
/// instruction, also if the clock changes with that.
#[test]
fn a_core_hears_the_signals_of_a_peripheral_in_order() {
    let mut chip = chip(&[Op::Read(DEV + SIGNALS), Op::Run(3), Op::Read(DEV + VALUE)], None);
    run_out(&mut chip);
    let done = [
        (0, Done::Read(0)),
        (1, Done::Signal(1)),
        (1, Done::Signal(2)),
        (4, Done::Read(VALUE_READ)),
    ];
    assert_eq!(chip.cpu.done, done);
}

/// What a peripheral tells the core in the reset itself reaches the core as it
/// starts.
#[test]
fn a_reset_drops_the_signals_that_the_core_has_yet_to_hear() {
    let mut chip = chip(&[Op::Run(2), Op::Read(DEV + SIGNALS_AND_RESET)], None);
    assert_eq!(chip.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    assert_eq!(chip.cpu.done.first(), Some(&(2, Done::Signal(3))));
}

/// A line is requested if any peripheral requests it.
#[test]
fn the_interrupt_requests_of_peripherals_combine() {
    let devs = [(DEV, Some((4, 0b01))), (DEV2, Some((4, 0b11)))];
    let mut chip = chip_with(&[Op::Spin(3)], &devs, None);
    run_out(&mut chip);
    assert_eq!(chip.cpu.done, [(6, Done::Spun(0b11))]);
}

/// A peripheral reads over the bus, as a DMA does, two registers at once,
/// and each read gets its own answer.
#[test]
fn a_peripheral_reads_the_bus_as_a_bus_master() {
    let ops = [Op::Run(5), Op::Read(DMA), Op::Read(DMA + 4)];
    let mut chip = chip_with(&ops, &[(DEV, None)], Some(Dma::default()));
    run_out(&mut chip);
    assert_eq!(chip.cpu.done, [(5, Done::Read(VALUE_READ)), (6, Done::Read(OTHER_READ))]);
}

/// A bus access that is given up takes back its own answer, and no other.
#[test]
fn a_bus_access_given_up_leaves_the_others() {
    let ops = [Op::Run(5), Op::Read(DMA), Op::Read(DMA + 4)];
    let dma = Dma { gives_up: true, ..Dma::default() };
    let mut chip = chip_with(&ops, &[(DEV, None)], Some(dma));
    run_out(&mut chip);
    assert_eq!(chip.cpu.done, [(5, Done::Read(0)), (6, Done::Read(OTHER_READ))]);
}

/// A chip added to a simulation that has run already starts then: its
/// cycle 0 is the simulation's time.
#[test]
fn a_chip_added_later_starts_at_the_time_it_is_added() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    let config = config(&[Op::Run(2), Op::Read(DEV + VALUE)], &[(DEV, None)], None);
    let id = Machine::<Toy>::builder("U1", config)
        .rails(rails)
        .build(&mut sim)
        .expect("the chip builds");
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    let machine = sim.get(id);
    assert_eq!(machine.cpu.done, [(2, Done::Read(VALUE_READ))]);
    assert_eq!(machine.chip.clock().time_of_edge(0), Time::from_us(5));
}

/// A chip names itself and its pins, and those it has when asked for one
/// it does not have.
#[test]
fn a_chip_tells_its_name_and_its_pins() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pb0, pb1) = (sim.net_add("PB0"), sim.net_add("PB1"));
    let mut config = config(&[], &[], None);
    config.pins = BTreeMap::from([("PB0".into(), pb0), ("PB1".into(), pb1)]);
    let id = Machine::<Toy>::builder("U1", config)
        .rails(rails)
        .build(&mut sim)
        .expect("the chip builds");
    let chip = sim.get(id);
    assert_eq!(chip.name(), "toy");
    assert_eq!(chip.pads().collect::<Vec<_>>(), [("PB0", pb0), ("PB1", pb1)]);
    assert_eq!(chip.pad("PB1"), Ok(pb1));
    assert_eq!(chip.pad("PB9").expect_err("the chip has no PB9").pads, ["PB0", "PB1"]);
}

/// A chip built as a part tells what the machine does, whatever its core:
/// its component, its name, its pins, and through its CPU how far it has
/// run.
#[test]
fn a_chip_built_as_a_part_tells_its_component_name_pins_and_cycles() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let pb0 = sim.net_add("PB0");
    let mut config = config(&[Op::Run(3)], &[], None);
    config.pins = BTreeMap::from([("PB0".into(), pb0)]);
    let part = Machine::<Toy>::builder("U1", config)
        .rails(rails)
        .part_build(&mut sim)
        .expect("the chip builds");
    let component = sim.component(part.component());
    assert_eq!((&component.reference[..], component.value.as_deref()), ("U1", Some("toy")));
    assert_eq!(part.name(), "toy");
    assert_eq!(part.pads().collect::<Vec<_>>(), [("PB0", pb0)]);
    assert_eq!(part.pad("PB0"), Ok(pb0));
    assert_eq!(part.pad("PB9").expect_err("the part has no PB9").pads, ["PB0"]);

    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    let cpu = sim.cpu(part.cpu().expect("a chip runs code"));
    assert_eq!(cpu.cycles(), 3);
    assert_eq!(cpu.local_time(), Time::from_us(3));
}

/// A pad that the builder connects is on the board's net once the chip is
/// built. The toy core takes its pins from its config, and leaves the
/// wiring out: a core that does so must not have a connection go missing
/// without anyone noticing.
#[test]
fn a_chip_is_built_only_with_every_connection_made() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pb0, other) = (sim.net_add("PB0"), sim.net_add("OTHER"));
    let toy = || {
        let mut config = config(&[], &[], None);
        config.pins = BTreeMap::from([("PB0".into(), pb0)]);
        Machine::<Toy>::builder("U1", config).rails(rails)
    };
    let id = toy().pad("PB0", pb0).build(&mut sim).expect("the chip builds");
    assert_eq!(sim.get(id).pad("PB0"), Ok(pb0));

    let Err(BuildError::Config { chip, why }) = toy().pad("PB0", other).build(&mut sim) else {
        panic!("the chip was built");
    };
    assert_eq!((&chip[..], &why[..]), ("toy", "its pad PB0 cannot be put on a net of the board"));
}

/// Building a chip fails if the builder connects a pin it does not have.
#[test]
fn a_connection_to_a_pad_the_chip_lacks_is_refused() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let net = sim.net_add("NET");
    let toy = Machine::<Toy>::builder("U1", config(&[], &[], None)).pad("PB9", net);
    let Err(BuildError::NoSuchPad(error)) = toy.rails(rails).build(&mut sim) else {
        panic!("the chip was built");
    };
    assert_eq!((&error.chip[..], &error.pad[..]), ("toy", "PB9"));
}

/// The toy has no memory to put firmware in.
#[test]
fn a_chip_whose_memory_does_not_take_its_firmware_is_not_built() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let toy = || Machine::<Toy>::builder("U1", config(&[], &[], None)).rails(rails);
    let firmware = [Segment { addr: 0x100, data: vec![1, 2] }];
    let Err(error) = toy().load(&firmware).build(&mut sim) else {
        panic!("the chip was built");
    };
    assert_eq!(error, BuildError::Load(LoadError::OutOfRange { addr: 0x100, len: 2 }));
    toy().load(&[]).build(&mut sim).expect("the chip builds without firmware");
}

/// Nothing powers a chip unless the board does: a chip is built on the
/// rails its builder was given, and not without any.
#[test]
fn a_chip_is_built_only_with_rails() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let toy = || Machine::<Toy>::builder("U1", config(&[], &[], None));
    let Err(error) = toy().build(&mut sim) else {
        panic!("the chip was built");
    };
    assert_eq!(error, BuildError::NoRails { reference: "U1".into() });
    assert_eq!(error.to_string(), "cannot build U1: it has no rails");

    let id = toy().rails(rails).build(&mut sim).expect("the chip builds");
    assert_eq!(sim.rails(sim.component_of(id.device())), Some(rails));
}

/// The supply pin called `pin`, which carries `name`.
fn pin(pin: &str, name: &str, kind: Supply) -> SupplyPin {
    SupplyPin { pin: pin.into(), name: name.into(), kind, range: None, speed: None, from: None }
}

/// A toy in a package with VCC on pin 1, GND on pins 2 and 3, and AREF,
/// which it runs without, on pin 4.
fn packaged() -> microsim_core::chip::MachineBuilder<Toy> {
    let mut config = config(&[], &[], None);
    config.supplies = vec![
        pin("1", "VCC", Supply::Positive),
        pin("2", "GND", Supply::Ground),
        pin("3", "GND", Supply::Ground),
        pin("4", "AREF", Supply::Optional),
    ];
    Machine::<Toy>::builder("U1", config)
}

/// The message of the error that building `toy` gives.
fn unpowered(toy: microsim_core::chip::MachineBuilder<Toy>, sim: &mut Sim) -> String {
    let Err(error) = toy.build(sim) else { panic!("the chip was built") };
    assert!(matches!(error, BuildError::Power { .. }), "{error}");
    error.to_string()
}

#[test]
fn rails_power_the_supply_pins_that_are_on_no_net() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let id = packaged().rails(rails).build(&mut sim).expect("the chip builds");
    assert_eq!(sim.rails(sim.component_of(id.device())), Some(rails));
    let chip = sim.get(id);
    let supply = |pin| chip.supply(pin);
    assert_eq!(
        (supply("1"), supply("2"), supply("3")),
        (Some(rails.vcc), Some(rails.gnd), Some(rails.gnd))
    );
    assert_eq!(supply("4"), None, "nothing is on AREF");
}

/// A chip without power does nothing, so it is not built.
#[test]
fn a_chip_with_a_supply_pin_on_no_net_is_not_built() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let toy = packaged().supply("1", rails.vcc).supply("2", rails.gnd);
    assert_eq!(unpowered(toy, &mut sim), "cannot build U1: its pin 3, GND, is not connected");
    assert_eq!(
        unpowered(packaged(), &mut sim),
        "cannot build U1: its pin 1, VCC, is not connected"
    );
}

#[test]
fn a_chip_with_every_supply_pin_on_a_net_needs_no_rails() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("3V3", "GND");
    let aref = sim.net_add("AREF");
    let toy = packaged().supply("1", rails.vcc).supply("2", rails.gnd).supply("3", rails.gnd);
    let id = toy.supply("4", aref).build(&mut sim).expect("the chip builds");
    assert_eq!(sim.rails(sim.component_of(id.device())), Some(rails));
    assert_eq!(sim.get(id).supply("4"), Some(aref));
}

/// A chip's drivers are between one pair of rails. Nothing models a
/// chip with its grounds apart.
#[test]
fn supply_pins_of_a_kind_on_different_nets_are_refused() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let other = sim.net_add("AGND");
    let message = unpowered(packaged().rails(rails).supply("3", other), &mut sim);
    let pins = "its pins 2, GND, and 3, GND, are on different nets, which is not modelled";
    assert_eq!(message, format!("cannot build U1: {pins}"));
}

/// A toy with VCC on pin 1, GND on pin 2 and VCORE, which may be on a net of
/// its own, on pins 3 and 4.
fn with_a_core_supply() -> microsim_core::chip::MachineBuilder<Toy> {
    let mut config = config(&[Op::Run(5)], &[], None);
    config.supplies = vec![
        pin("1", "VCC", Supply::Positive),
        pin("2", "GND", Supply::Ground),
        pin("3", "VCORE", Supply::Separate),
        pin("4", "VCORE", Supply::Separate),
    ];
    Machine::<Toy>::builder("U1", config)
}

/// [`with_a_core_supply`] with a pin VOUT, pin 5, that the chip drives with
/// VCORE.
fn with_a_regulator() -> microsim_core::chip::MachineBuilder<Toy> {
    let mut config = config(&[Op::Run(5)], &[], None);
    let core =
        |name| SupplyPin { from: Some("VOUT".into()), ..pin(name, "VCORE", Supply::Separate) };
    config.supplies = vec![
        pin("1", "VCC", Supply::Positive),
        pin("2", "GND", Supply::Ground),
        core("3"),
        core("4"),
        pin("5", "VOUT", Supply::Optional),
    ];
    Machine::<Toy>::builder("U1", config)
}

/// The rails are not at a voltage for a supply that the chip makes itself.
#[test]
fn rails_leave_a_supply_that_the_chip_makes_to_the_pin_it_drives() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let vout = sim.net_add("1V1");
    let id = with_a_regulator().rails(rails).build(&mut sim).unwrap();
    let wired = with_a_regulator().rails(rails).supply("5", vout).build(&mut sim).unwrap();
    let nets = |id| ["3", "4", "5"].map(|pin| sim.get::<Machine<Toy>>(id).supply(pin).unwrap());
    let [own, ..] = nets(id);
    assert_eq!(nets(id), [own; 3]);
    assert_eq!(sim.nets().name(own), "VOUT");
    assert_eq!(nets(wired), [vout; 3]);
}

#[test]
fn a_supply_that_the_chip_makes_may_be_on_another_net() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let core = sim.net_add("1V1");
    let toy = with_a_regulator().rails(rails).supply("3", core).supply("4", core);
    let id = toy.build(&mut sim).unwrap();
    let chip = sim.get(id);
    assert_eq!((chip.supply("3"), chip.supply("5")), (Some(core), None));
}

/// Without rails, the board says what every pin is on.
#[test]
fn a_chip_without_rails_does_not_wire_its_own_supply() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let toy = with_a_regulator().supply("1", rails.vcc).supply("2", rails.gnd);
    let message = unpowered(toy, &mut sim);
    assert_eq!(message, "cannot build U1: its pin 3, VCORE, is not connected");
}

/// The chip's drivers stay on the rails that its pads are on.
#[test]
fn a_separate_supply_may_be_on_a_net_of_its_own() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("3V3", "GND", 3.3);
    let core = sim.net_add("1V1");
    let toy = with_a_core_supply().rails(rails).supply("3", core).supply("4", core);
    let id = toy.build(&mut sim).expect("the chip builds");
    // Held only once the chip is built: what counts is the power as it starts.
    sim.source_add(core, rails.gnd, 1.1);
    assert_eq!(sim.rails(sim.component_of(id.device())), Some(rails));
    let chip = sim.get(id);
    assert_eq!((chip.supply("1"), chip.supply("3")), (Some(rails.vcc), Some(core)));
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
}

#[test]
fn rails_power_a_separate_supply_that_is_on_no_net() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let id = with_a_core_supply().rails(rails).build(&mut sim).expect("the chip builds");
    assert_eq!(sim.get(id).supply("3"), Some(rails.vcc));
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
}

#[test]
fn the_pins_of_a_separate_supply_on_different_nets_are_refused() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let core = sim.net_add("1V1");
    let toy = with_a_core_supply().rails(rails).supply("3", core);
    let pins = "its pins 3, VCORE, and 4, VCORE, are on different nets, which is not modelled";
    assert_eq!(unpowered(toy, &mut sim), format!("cannot build U1: {pins}"));
}

#[test]
fn a_separate_supply_on_no_net_is_refused() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let toy = with_a_core_supply().supply("1", rails.vcc).supply("2", rails.gnd);
    assert_eq!(unpowered(toy, &mut sim), "cannot build U1: its pin 3, VCORE, is not connected");
}

/// The findings of a toy that runs for 5 us, with VCC of 1.8 V to 5.5 V and
/// VCORE, whose range the datasheet does not give, on nets that `hold` puts at
/// a voltage above GND.
fn findings(hold: impl FnOnce(&mut Sim, Rails, NetId)) -> Vec<String> {
    let mut sim = Sim::new();
    let rails = sim.rails_add("3V3", "GND");
    let core = sim.net_add("1V1");
    let mut config = config(&[Op::Run(5)], &[], None);
    let [minimum, maximum] = [1800, 5500].map(|mv| Some(Voltage::from_mv(mv)));
    let range = Some(Limits { minimum, typical: None, maximum });
    config.supplies = vec![
        SupplyPin { range, ..pin("1", "VCC", Supply::Positive) },
        SupplyPin { range, ..pin("2", "VCC", Supply::Positive) },
        pin("3", "GND", Supply::Ground),
        pin("4", "VCORE", Supply::Separate),
    ];
    let toy = Machine::<Toy>::builder("U1", config).rails(rails).supply("4", core);
    toy.build(&mut sim).expect("the chip builds");
    sim.allow(FindingKind::Unpowered);
    sim.allow(FindingKind::UnknownVoltage);
    sim.allow(FindingKind::SupplyRange);
    hold(&mut sim, rails, core);
    sim.advance_to(Time::from_us(5)).unwrap();
    let findings = sim.findings().iter();
    findings
        .map(|f| {
            format!("{} {} on {} at {}", f.by, f.kind, sim.nets().name(f.net.unwrap()), f.time)
        })
        .collect()
}

/// A chip on rails that no source holds apart is no board that works: nobody
/// knows its voltage. A driver that holds the net high does not say either.
#[test]
fn a_supply_without_a_known_voltage_is_a_finding() {
    let unknown = "VCORE had no known voltage on 1V1 at 0 s";
    let powered = |sim: &mut Sim, rails: Rails| _ = sim.source_add(rails.vcc, rails.gnd, 3.3);
    assert_eq!(findings(|sim, rails, _| powered(sim, rails)), [unknown]);
    let on_vcc = findings(|sim, rails, core| _ = sim.source_add(core, rails.gnd, 1.1));
    assert_eq!(on_vcc, ["VCC had no known voltage on 3V3 at 0 s"], "once for both its pins");
    let high = |sim: &mut Sim, rails, core| {
        let mut bench = sim.component_build("bench", None).on(rails);
        let driver = bench.driver_add(core, Electrical::PLACEHOLDER);
        let now = bench.now();
        bench.nets_mut().drive(driver, Drive::High, now);
    };
    assert_eq!(findings(high).len(), 2);
    let supplied = findings(|sim, rails, core| {
        powered(sim, rails);
        high(sim, rails, core);
    });
    assert_eq!(supplied, [""; 0], "the driver connects it to VCC, whose voltage is known");
}

/// A supply at 0 V is off, whether or not the datasheet gives it a range.
#[test]
fn a_supply_that_is_off_is_a_finding() {
    let off = findings(|sim, rails, core| {
        sim.source_add(rails.vcc, rails.gnd, 0.0);
        sim.source_add(core, rails.gnd, 0.0);
    });
    assert_eq!(off, ["VCC was at 0 V on 3V3 at 0 s", "VCORE was at 0 V on 1V1 at 0 s"]);
}

/// Without a range there is nothing below 0 V that a chip runs at either.
#[test]
fn a_supply_the_wrong_way_around_is_outside_its_range() {
    let reversed = findings(|sim, rails, core| {
        sim.source_add(rails.vcc, rails.gnd, 3.3);
        sim.source_add(core, rails.gnd, -1.1);
    });
    assert_eq!(reversed, ["VCORE was outside its operating range on 1V1 at 0 s"]);
}

/// The limits themselves are in the range.
#[test]
fn a_supply_outside_its_operating_range_is_a_finding() {
    let at = |volts| {
        findings(|sim, rails, core| {
            sim.source_add(rails.vcc, rails.gnd, volts);
            sim.source_add(core, rails.gnd, 9.0);
        })
    };
    let outside = ["VCC (1.8 V to 5.5 V) was outside its operating range on 3V3 at 0 s"];
    for volts in [1.8, 3.3, 5.5] {
        assert_eq!(at(volts), [""; 0], "{volts} V");
    }
    for volts in [-1.0, 0.1, 1.79, 5.51] {
        assert_eq!(at(volts), outside, "{volts} V");
    }
}

/// Such as a battery that runs down, and is changed.
#[test]
fn a_supply_that_leaves_its_range_as_the_chip_runs_is_a_finding_each_time() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let mut config = config(&[Op::Run(1); 100], &[], None);
    let minimum = Some(Voltage::from_mv(1800));
    let range = Some(Limits { minimum, typical: None, maximum: None });
    config.supplies = vec![
        SupplyPin { range, ..pin("1", "VCC", Supply::Positive) },
        pin("2", "GND", Supply::Ground),
    ];
    let toy = Machine::<Toy>::builder("U1", config).rails(rails);
    toy.build(&mut sim).expect("the chip builds");
    let source = sim.nets().source_between(rails.vcc, rails.gnd).unwrap();
    sim.advance_to(Time::from_us(1)).unwrap();
    sim.source_set(source, 1.7);
    let error = sim.advance_to(Time::from_us(2)).unwrap_err().to_string();
    let finding = "U1 (toy): VCC (from 1.8 V) was outside its operating range on VCC at 1 µs";
    assert!(error.starts_with(finding), "{error}");
    sim.allow(FindingKind::SupplyRange);
    for (us, volts) in [(3, 1.6), (4, 2.0), (5, 1.5)] {
        sim.advance_to(Time::from_us(us)).unwrap();
        sim.source_set(source, volts);
    }
    sim.advance_to(Time::from_us(6)).unwrap();
    let times: Vec<_> = sim.findings().iter().map(|finding| finding.time).collect();
    assert_eq!(times, [Time::from_us(1), Time::from_us(5)], "not again while it stays outside");
}

/// A toy at `hz` on a supply of `volts`, which allows 1 MHz from 2 V to
/// 4 MHz from 5 V.
fn graded(rate: impl Into<Rate>, volts: f64) -> (Sim, SourceId) {
    let (sim, source, _) = graded_with(&[Op::Run(1); 100], rate, volts);
    (sim, source)
}

/// As [`graded`], running `ops`, with the toy.
fn graded_with(ops: &[Op], rate: impl Into<Rate>, volts: f64) -> (Sim, SourceId, Id<Machine<Toy>>) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", volts);
    let range =
        Some(Limits { minimum: Some(Voltage::from_volts(2)), typical: None, maximum: None });
    let points = [(2, 1), (5, 4)].map(|(v, f)| (Voltage::from_volts(v), Frequency::from_mhz(f)));
    let speed = Some(SpeedGrade::new(points.to_vec()).unwrap());
    let mut config = config(ops, &[], None);
    config.rate = rate.into();
    config.supplies = vec![
        SupplyPin { range, speed: speed.clone(), ..pin("1", "VCC", Supply::Positive) },
        SupplyPin { range, speed, ..pin("2", "VCC", Supply::Positive) },
        pin("3", "GND", Supply::Ground),
    ];
    let toy = Machine::<Toy>::builder("U1", config).rails(rails);
    let id = toy.build(&mut sim).expect("the chip builds");
    let source = sim.nets().source_between(rails.vcc, rails.gnd).unwrap();
    (sim, source, id)
}

/// A clock may be as fast as a datasheet's figure "Maximum Frequency vs. VCC"
/// has it, and no faster.
#[test]
fn a_clock_faster_than_the_supply_allows_is_a_finding() {
    let run = |hz, volts| graded(hz, volts).0.advance_to(Time::from_us(5));
    for (hz, volts) in [(1_000, 2.0), (1_000_000, 2.0), (3_000_000, 4.0), (4_000_000, 9.0)] {
        assert_eq!(run(hz, volts), Ok(Stop::Deadline), "{hz} Hz at {volts} V");
    }
    let refused = |hz, volts| {
        let error = run(hz, volts).unwrap_err().to_string();
        error.split(" at 0 s").next().unwrap().to_owned()
    };
    assert_eq!(
        refused(3_000_000, 3.9),
        "U1 (toy): the clock (3 MHz, which needs VCC at 4 V) was faster than the supply allows \
         on VCC"
    );
    assert_eq!(
        refused(4_100_000, 9.0),
        "U1 (toy): the clock (4.1 MHz, where VCC allows 4 MHz at most) was faster than the \
         supply allows on VCC"
    );
}

/// An RC oscillator that is a little fast is no reason to report a clock whose
/// nominal frequency the supply allows.
#[test]
fn the_supply_allows_a_clock_by_its_nominal_frequency() {
    let run = |hz, nominal_hz| graded(Rate { hz, nominal_hz }, 4.0).0.advance_to(Time::from_us(5));
    assert_eq!(run(3_100_000, 3_000_000), Ok(Stop::Deadline));
    let error = run(3_000_000, 3_100_000).unwrap_err().to_string();
    assert!(error.contains("the clock (3.1 MHz, which needs VCC at"), "{error}");
}

/// The supply is what is wrong then, whatever the clock.
#[test]
fn a_supply_outside_its_operating_range_is_no_finding_of_the_clock_too() {
    let (mut sim, source) = graded(3_000_000, 1.9);
    sim.allow(FindingKind::SupplyRange);
    sim.allow(FindingKind::SpeedGrade);
    let kinds = |sim: &Sim| sim.findings().iter().map(|finding| finding.kind).collect::<Vec<_>>();
    sim.advance_to(Time::from_us(5)).unwrap();
    assert_eq!(kinds(&sim), [FindingKind::SupplyRange]);
    sim.source_set(source, 2.1);
    sim.advance_to(Time::from_us(6)).unwrap();
    assert_eq!(kinds(&sim), [FindingKind::SupplyRange, FindingKind::SpeedGrade]);
}

#[test]
fn a_supply_that_becomes_too_low_for_the_clock_is_a_finding_each_time() {
    let (mut sim, source) = graded(3_000_000, 5.0);
    sim.allow(FindingKind::SpeedGrade);
    for (us, volts) in [(1, 3.9), (2, 3.0), (3, 4.0), (4, 3.9)] {
        sim.advance_to(Time::from_us(us)).unwrap();
        sim.source_set(source, volts);
    }
    sim.advance_to(Time::from_us(5)).unwrap();
    let times: Vec<_> = sim.findings().iter().map(|finding| finding.time).collect();
    assert_eq!(times, [Time::from_us(1), Time::from_us(4)], "not again while it stays too low");
}

/// When the clock of a toy at 2 MHz, which needs 3 V, was found too fast for a
/// supply that falls to 2.5 V at 5 us, in microseconds. The toy sleeps in
/// `mode` from 1 us to 10 us.
fn too_fast_around_sleep(mode: u32) -> Vec<u64> {
    let asleep = [Op::Run(2), Op::Mode(Some(mode)), Op::Sleep(17), Op::Mode(None), Op::Run(1)];
    let (mut sim, source, _) = graded_with(&asleep, 2_000_000, 3.0);
    sim.allow(FindingKind::SpeedGrade);
    sim.advance_to(Time::from_us(5)).unwrap();
    sim.source_set(source, 2.5);
    sim.advance_to(Time::from_us(20)).unwrap();
    sim.findings().iter().map(|finding| finding.time.as_ps() / 1_000_000).collect()
}

/// Such as a battery that sags while the chip sleeps, and has not recovered
/// as it wakes.
#[test]
fn a_supply_too_low_for_a_stopped_clock_is_a_finding_once_the_chip_wakes() {
    assert_eq!(too_fast_around_sleep(toy::CLOCK_STOPPED), [10]);
}

#[test]
fn a_supply_too_low_for_a_clock_that_runs_on_in_sleep_is_a_finding_at_once() {
    assert_eq!(too_fast_around_sleep(0), [5]);
}

/// Nothing runs that the supply could be too low for. The supply is in its
/// range, which starts below the first voltage that has a speed.
#[test]
fn a_supply_is_never_too_low_for_a_clock_that_is_stopped() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.0);
    let minimum = Some(Voltage::from_mv(1_800));
    let range = Some(Limits { minimum, typical: None, maximum: None });
    let speed = SpeedGrade::new(vec![(Voltage::from_volts(2), Frequency::from_mhz(1))]).unwrap();
    let asleep = [Op::Mode(Some(toy::CLOCK_STOPPED)), Op::Sleep(9), Op::Mode(None), Op::Run(1)];
    let mut config = config(&asleep, &[], None);
    config.supplies = vec![
        SupplyPin { range, speed: Some(speed), ..pin("1", "VCC", Supply::Positive) },
        pin("2", "GND", Supply::Ground),
    ];
    Machine::<Toy>::builder("U1", config).rails(rails).build(&mut sim).unwrap();
    let source = sim.nets().source_between(rails.vcc, rails.gnd).unwrap();
    sim.advance_to(Time::from_us(3)).unwrap();
    sim.source_set(source, 1.9);
    assert_eq!(sim.advance_to(Time::from_us(8)), Ok(Stop::Deadline));
    let error = sim.advance_to(Time::from_us(20)).unwrap_err().to_string();
    let finding = "U1 (toy): the clock (1 MHz, which needs VCC at 2 V) was faster than the supply \
                   allows on VCC at 10 µs";
    assert!(error.starts_with(finding), "{error}");
}

/// The core starts again without waking first.
#[test]
fn a_reset_starts_a_stopped_clock_again() {
    let ops = [Op::Run(2), Op::Mode(Some(toy::CLOCK_STOPPED))];
    let (mut sim, source, id) = graded_with(&ops, 2_000_000, 3.0);
    sim.allow(FindingKind::SpeedGrade);
    sim.advance_to(Time::from_us(5)).unwrap();
    sim.source_set(source, 2.5);
    sim.advance_to(Time::from_us(8)).unwrap();
    assert!(sim.findings().is_empty());
    Machine::reset_in(&mut sim, id, Reset::External).unwrap();
    sim.advance_to(Time::from_us(20)).unwrap();
    let times: Vec<_> = sim.findings().iter().map(|finding| finding.time).collect();
    assert_eq!(times, [Time::from_us(8)]);
}

/// As after a reset of the whole chip. The supply dips below its range, as the
/// chip looks at it only when it crosses a limit.
#[test]
fn a_reset_of_the_core_starts_a_stopped_clock_again() {
    let mut ops = vec![Op::Run(1); 20];
    ops.push(Op::Mode(Some(toy::CLOCK_STOPPED)));
    let (mut sim, source, id) = graded_with(&ops, 2_000_000, 3.0);
    sim.allow(FindingKind::SpeedGrade);
    sim.allow(FindingKind::SupplyRange);
    sim.advance_to(Time::from_us(15)).unwrap();
    sim.get_mut(id).core_reset();
    for (us, volts) in [(16, 1.9), (17, 2.5)] {
        sim.advance_to(Time::from_us(us)).unwrap();
        sim.source_set(source, volts);
    }
    sim.advance_to(Time::from_us(20)).unwrap();
    let found: Vec<_> = sim.findings().iter().map(|found| (found.kind, found.time)).collect();
    let expected = [(FindingKind::SupplyRange, 16), (FindingKind::SpeedGrade, 17)];
    assert_eq!(found, expected.map(|(kind, us)| (kind, Time::from_us(us))));
}

/// A chip whose description has no supplies has nothing to check.
#[test]
fn a_chip_without_described_supplies_runs_on_rails_without_a_voltage() {
    let mut chip = Standalone::<Toy>::new(config(&[Op::Run(5)], &[], None)).unwrap();
    assert_eq!(chip.sim.voltage(chip.rails.vcc, chip.rails.gnd), None);
    run_out(&mut chip);
    assert!(chip.sim.findings().is_empty());
}

/// The typical voltage, or else the lowest of the maximums. A supply that the
/// chip makes itself is not on the rails.
#[test]
fn a_chip_of_its_own_is_on_a_voltage_that_suits_its_supplies() {
    let volts = |supplies: &[(Option<i64>, i64, Option<&str>)]| {
        let mut config = config(&[Op::Run(5)], &[], None);
        config.supplies = vec![pin("1", "GND", Supply::Ground), pin("2", "VOUT", Supply::Optional)];
        for (index, &(typical, maximum, from)) in supplies.iter().enumerate() {
            let [typical, maximum] = [typical, Some(maximum)].map(|mv| mv.map(Voltage::from_mv));
            let range = Some(Limits { minimum: None, typical, maximum });
            let (name, from) = (format!("V{index}"), from.map(str::to_owned));
            let kind = if from.is_some() { Supply::Separate } else { Supply::Positive };
            config.supplies.push(SupplyPin { range, from, ..pin(&name, &name, kind) });
        }
        let mut chip = Standalone::<Toy>::new(config).unwrap();
        let volts = chip.sim.voltage(chip.rails.vcc, chip.rails.gnd);
        chip.volts_set(1.5);
        assert_eq!(chip.sim.voltage(chip.rails.vcc, chip.rails.gnd), Some(1.5));
        volts
    };
    assert_eq!(volts(&[(None, 5500, None), (None, 3600, None)]), Some(3.6));
    assert_eq!(volts(&[(None, 3600, None), (Some(3300), 3600, None)]), Some(3.3));
    assert_eq!(volts(&[(Some(1100), 1160, Some("VOUT")), (None, 3600, None)]), Some(3.6));
}

#[test]
fn a_supply_pin_the_package_lacks_is_refused() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let message = unpowered(packaged().rails(rails).supply("5", rails.vcc), &mut sim);
    assert_eq!(message, "cannot build U1: it has no supply pin 5");
    // A chip whose supply pins are not described has none to wire.
    let toy = Machine::<Toy>::builder("U1", config(&[], &[], None));
    let message = unpowered(toy.rails(rails).supply("1", rails.vcc), &mut sim);
    assert_eq!(message, "cannot build U1: it has no supply pin 1");
}

/// A run with nothing left to do ends where the core stopped.
#[test]
fn a_run_with_nothing_left_to_do_ends_where_the_core_stopped() {
    let mut chip = chip(&[Op::Run(5)], None);
    run_out(&mut chip);
    assert_eq!(chip.sim.now(), Time::from_us(5));
}

/// A core that keeps to itself runs no further than the deadline, though
/// nothing outside it would notice.
#[test]
fn a_core_that_keeps_to_itself_stops_at_the_deadline() {
    let mut chip = chip(&[Op::Run(1); 20], None);
    assert_eq!(chip.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(chip.local_time(), Time::from_us(10));
}

/// A peripheral that drives `output` high 5 cycles after `input` first
/// changes. Its register reads as 0.
#[derive(Clone)]
struct Echo {
    input: NetId,
    output: DriverId,
}

impl MemoryMapped for Echo {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::NoModel { register: None, offset: addr - DEV })
    }
}

impl Registers for Echo {}

async fn echo(cx: Cx<Echo>) {
    let (input, output) = cx.regs(|echo| (echo.input, echo.output));
    cx.changed(input).await;
    cx.clocks(5).await;
    cx.drive(output, Drive::High);
}

/// A core runs ahead of the simulation only up to its next event. A
/// peripheral that a change of a net sets going while the core runs ahead
/// adds one, so it acts on time, not when the core next reaches the chip.
#[test]
fn a_peripheral_set_going_while_the_core_runs_ahead_acts_on_time() {
    let peripherals = Box::new(|b: &mut Builder| {
        let (input, output) = (b.net_add("IN"), b.net_add("OUT"));
        let output = b.driver_add(output, Electrical::PLACEHOLDER);
        let mut peripherals = Peripherals::new();
        let echo = peripherals.push("ECHO", Async::new(Echo { input, output }, echo));
        let mut map = AddressMap::new();
        map.claim(DEV, DEV + 0xff, echo);
        (peripherals, map)
    });
    let (shared, pins) = (SharedState::default(), BTreeMap::new());
    let mut ops = vec![Op::Run(1); 20];
    ops.push(Op::Read(DEV));
    let config = Config {
        rate: 1_000_000.into(),
        ops,
        second: None,
        peripherals,
        shared,
        pins,
        supplies: Vec::new(),
        setup: toy::as_built(),
    };
    let mut chip = Standalone::<Toy>::new(config).expect("the chip builds");
    let [input, output] = ["IN", "OUT"].map(|name| chip.nets().find(name).expect("a net"));
    let bench = chip.sim.component_add("bench", None);
    chip.sim.rails_set(bench, chip.rails);
    let probe = chip.nets_mut().driver_add(input, bench, Electrical::PLACEHOLDER);
    chip.driver_schedule(probe, Drive::High, Time::from_us(10));
    run_out(&mut chip);
    let high = (Time::from_us(15), Level::High);
    assert_eq!(chip.nets().history(output), [(Time::ZERO, Level::Floating), high]);
}

/// A peripheral that changes the clock whenever the clock changes, each
/// time from an edge later.
#[derive(Default)]
struct Restless {
    changes: u64,
    waker: Option<Waker>,
}

impl MemoryMapped for Restless {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Peripheral for Restless {
    fn poll(&mut self, cx: &mut BusCx) {
        self.changes += 1;
        let hz = if self.changes % 2 == 1 { 2_000_000 } else { 1_000_000 };
        cx.frequency_set(cx.cycle + self.changes, hz);
        let waker = self.waker.clone().expect("the chip gave a waker");
        cx.wait(WaitRequest::Wait(0, WaitFor::Clock, waker));
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }
}

/// Models that change the clock at one cycle without end are caught: on
/// hardware, a cycle passes.
#[test]
#[should_panic(expected = "peripherals keep changing the clocks at cycle 0")]
fn peripherals_that_keep_changing_the_clock_are_caught() {
    let peripherals = Box::new(|_: &mut Builder| {
        let mut peripherals = Peripherals::new();
        let restless = peripherals.push("RESTLESS", Restless::default());
        let mut map = AddressMap::new();
        map.claim(DEV, DEV + 0xff, restless);
        (peripherals, map)
    });
    let (shared, pins) = (SharedState::default(), BTreeMap::new());
    let config = Config {
        rate: 1_000_000.into(),
        ops: vec![Op::Read(DEV)],
        second: None,
        peripherals,
        shared,
        pins,
        supplies: Vec::new(),
        setup: toy::as_built(),
    };
    let mut chip = Standalone::<Toy>::new(config).expect("the chip builds");
    let _ = chip.run_until(Time::from_us(1));
}

/// A peripheral that waits for two changes of a net, with their times.
#[derive(Clone, Default)]
struct Twice(Vec<Time>);

impl MemoryMapped for Twice {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("it has no address")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("it has no address")
    }
}

impl Registers for Twice {}

/// A chip that sleeps for good, on a net with a clock that nothing in it waits
/// for any more, has nothing left to do.
#[test]
fn a_clock_that_a_peripheral_waited_for_once_does_not_keep_the_chip_going() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let mut bench = sim.component_build("bench", None).on(rails);
    let net = bench.net_add("CLK");
    let driver = bench.driver_add(net, Electrical::PLACEHOLDER);
    let clock = Square::new(Frequency::from_khz(100), Time::from_us(3));
    sim.driver_schedule(driver, Drive::Clock(clock), Time::from_us(3));

    let mut config = config(&[], &[], None);
    config.peripherals = Box::new(move |_: &mut Builder| {
        let wait = move |cx: Cx<Twice>| async move {
            for _ in 0..2 {
                cx.changed(net).await;
                let now = cx.access(|_, bus| bus.time());
                cx.regs(|twice| twice.0.push(now));
            }
        };
        let mut peripherals = Peripherals::new();
        peripherals.push("TWICE", Async::new(Twice::default(), wait));
        (peripherals, AddressMap::new())
    });
    let id = Machine::<Toy>::builder("U1", config).rails(rails).build(&mut sim).unwrap();
    assert_eq!(sim.run_until(Time::from_secs(1)), Ok(Stop::Halted));
    let peripherals = &sim.get(id).chip.io.peripherals;
    let twice = peripherals.typed::<Async<Twice>>(peripherals.find("TWICE").unwrap());
    assert_eq!(twice.regs(|twice| twice.0.clone()), [Time::from_us(3), Time::from_us(8)]);
    assert!(sim.now() < Time::from_us(20), "the next edge is at 13 us");
}
