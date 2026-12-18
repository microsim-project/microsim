//! What a `Machine` does with any core: when the core runs, sleeps and
//! waits, timed in its clock's cycles.

#[path = "support/toy.rs"]
mod toy;

use microsim_core::chip::Standalone;
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{AddressMap, BusCx, MemoryMapped, Peripherals, Size};
use microsim_core::sim::{Builder, Stop, Time, join};
use toy::{Config, Done, Op, Toy};

/// Where the peripheral is on the bus.
const DEV: u32 = 0x4000_0000;
/// Reads as [`VALUE_READ`].
const VALUE: u32 = DEV;
/// A read of it is answered [`SLOW_DELAY`] cycles later, as [`SLOW_READ`].
const SLOW: u32 = DEV + 0x4;
/// A read of it halts the core for [`HALT_CYCLES`] after the instruction.
const HALT: u32 = DEV + 0x8;

const VALUE_READ: u32 = 0x1234;
const SLOW_READ: u32 = 0x5678;
const SLOW_DELAY: u64 = 5;
const HALT_CYCLES: u64 = 4;

/// A peripheral that answers reads in the ways a core has to wait for, and
/// requests interrupt 0 from a cycle on.
#[derive(Clone)]
struct Dev {
    /// The cycle from which it requests the interrupt.
    irq_at: Option<u64>,
}

impl MemoryMapped for Dev {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match addr {
            VALUE => Ok(VALUE_READ),
            SLOW => {
                cx.defer()?;
                Ok(0)
            }
            HALT => {
                cx.halt_core(HALT_CYCLES);
                Ok(0)
            }
            _ => Err(PeripheralFault::NoModel { register: None, offset: addr - DEV }),
        }
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::NoModel { register: None, offset: addr - DEV })
    }
}

impl Registers for Dev {
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.irq_at.is_some_and(|at| cycle >= at))
    }
}

/// Answer slow reads, and be polled when the interrupt starts, so that the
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
        if let Some(at) = cx.regs(|dev| dev.irq_at) {
            cx.until(at).await;
        }
    };
    join(answer, irq).await;
}

/// A chip at 1 MHz, so that cycle n starts at n µs, running `ops`.
fn chip(ops: &[Op], irq_at: Option<u64>) -> Standalone<Toy> {
    let peripherals = Box::new(move |_: &mut Builder| {
        let mut peripherals = Peripherals::new();
        let dev = peripherals.push("DEV", Async::new(Dev { irq_at }, run));
        let mut map = AddressMap::new();
        map.claim(DEV, DEV + 0xff, dev);
        (peripherals, map)
    });
    let config = Config { hz: 1_000_000, ops: ops.to_vec(), peripherals };
    Standalone::new(config).expect("the chip builds")
}

/// Run until the core has done everything and sleeps for good.
fn run_out(chip: &mut Standalone<Toy>) {
    assert_eq!(chip.run_until(Time::from_ms(1)), Ok(Stop::Halted));
}

#[test]
fn a_read_reads_what_the_peripheral_answers() {
    let mut chip = chip(&[Op::Run(2), Op::Read(VALUE)], None);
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
        "U1 (toy): DEV: offset 0x40, where it has no register, is not modelled yet"
    );
}

/// A core asleep until a timer of its own wakes at that timer's cycle.
#[test]
fn a_core_wakes_at_its_own_next_event() {
    let mut chip = chip(&[Op::Run(2), Op::Sleep(5), Op::Read(VALUE)], None);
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
    let mut chip = chip(&[Op::Run(2), Op::Read(SLOW), Op::Read(VALUE)], None);
    run_out(&mut chip);
    let answered = 2 + SLOW_DELAY;
    assert_eq!(
        chip.cpu.done,
        [(answered, Done::Read(SLOW_READ)), (answered + 1, Done::Read(VALUE_READ))]
    );
}

/// A halt that an access asks for starts once its instruction is over.
#[test]
fn a_halt_starts_once_the_instruction_is_over() {
    let mut chip = chip(&[Op::Run(2), Op::Read(HALT), Op::Read(VALUE)], None);
    run_out(&mut chip);
    assert_eq!(chip.cpu.done, [(2, Done::Read(0)), (3 + HALT_CYCLES, Done::Read(VALUE_READ))]);
}
