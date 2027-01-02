//! What a `Machine` does with two cores: who goes first, and what each has of
//! its own.

use std::collections::BTreeMap;

use microsim_core::Lines;
use microsim_core::chip::{SecondCore, SharedState, Standalone};
use microsim_core::fault::{ComponentFault, Fault, PeripheralFault};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{
    AddressMap, BusCx, MemoryMapped, Peripherals, Reset, Signal, Size,
};
use microsim_core::sim::{Builder, Stop, Time, join};

use crate::toy;
use crate::toy::{Config, Done, Op, Second, Toy};

const DEV: u32 = 0x4000_0000;
/// A register that reads as the number of the core that reads it.
const CORE: u32 = DEV;
/// A register whose read is answered [`SLOW_DELAY`] cycles later.
const SLOW: u32 = DEV + 0x4;
/// A register whose read halts the core for [`HALT_CYCLES`].
const HALT: u32 = DEV + 0x8;
/// A register whose write holds core 1 in reset.
const HOLD: u32 = DEV + 0xC;
/// A register whose write lets core 1 out.
const RELEASE: u32 = DEV + 0x10;
/// Registers whose write lets core 1 out with a vector table: at [`TABLE`], and
/// where there is none.
const RELEASE_WITH: u32 = DEV + 0x28;
const RELEASE_WITHOUT: u32 = DEV + 0x2C;
const TABLE: u32 = 0x0001_0000;
/// A register that counts its writes, and reads as the count.
const COUNT: u32 = DEV + 0x14;
/// A register whose write requests the interrupt of [`Dev::irq`] at once.
const REQUEST: u32 = DEV + 0x18;
/// A register whose write sends the cores an event.
const SEND: u32 = DEV + 0x1C;
/// A register whose write tells core 1 signal 5.
const TELL: u32 = DEV + 0x38;
/// A register that reads as 1 from the cycle of [`Dev::irq`].
const CAME: u32 = DEV + 0x20;
/// A register whose read makes the interrupt of [`Dev::irq`] last one cycle.
const BRIEF: u32 = DEV + 0x24;

/// The other peripheral, which only has [`SLOW`]'s register.
const OTHER: u32 = 0x4000_1000;
const OTHER_SLOW: u32 = OTHER + 0x4;

/// Registers whose writes hide line 1 from core 1, and nothing.
const HIDE: u32 = DEV + 0x30;
const SHOW: u32 = DEV + 0x34;
/// Writing resets the second core, which starts again at once.
const RESTART: u32 = DEV + 0x3C;

/// Writing resets the chip, and holds it in reset for [`HELD_CYCLES`].
const RESET: u32 = DEV + 0x40;

const SLOW_DELAY: u64 = 10;
const HELD_CYCLES: u64 = 100;
const HALT_CYCLES: u64 = 4;

#[derive(Clone, Default)]
struct Dev {
    count: u32,
    /// The cycle from which it requests interrupts, and their lines.
    irq: Option<(u64, u64)>,
    /// It requests them for that cycle alone.
    brief: bool,
    /// That cycle has come.
    came: bool,
}

impl MemoryMapped for Dev {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match addr {
            OTHER_SLOW => cx.defer().map(|()| 0),
            CORE => Ok(cx.core() as u32),
            SLOW => cx.defer().map(|()| 0),
            HALT => {
                cx.core_halt(HALT_CYCLES);
                Ok(0)
            }
            COUNT => Ok(self.count),
            BRIEF => {
                self.brief = true;
                Ok(0)
            }
            CAME => Ok(self.came.into()),
            _ => Err(PeripheralFault::NoModel { register: None, offset: addr - DEV }),
        }
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match addr {
            HOLD => cx.core_reset(1, true),
            RELEASE => cx.core_reset(1, false),
            RESTART => cx.core_restart(1),
            RELEASE_WITH => cx.core_release_with(1, TABLE),
            RELEASE_WITHOUT => cx.core_release_with(1, toy::NO_TABLE),
            HIDE => cx.core_lines_hide(1, Lines::line(1)),
            SHOW => cx.core_lines_hide(1, Lines::NONE),
            COUNT => self.count += 1,
            SEND => cx.event_send(),
            RESET => cx.hold_in_reset(Reset::External),
            TELL => cx.core_signal(1, Signal { number: 5, data: [0; 2] }),
            REQUEST => self.irq = Some((cx.cycle, 1)),
            _ => return Err(PeripheralFault::NoModel { register: None, offset: addr - DEV }),
        }
        Ok(())
    }
}

impl Registers for Dev {
    fn interrupts(&self, cycle: u64) -> u64 {
        self.irq
            .filter(|&(at, _)| cycle == at || cycle > at && !self.brief)
            .map_or(0, |(_, lines)| lines)
    }
}

async fn run(cx: Cx<Dev>) {
    if cx.running_since().is_none() {
        cx.clocks(HELD_CYCLES).await;
        cx.access(|_, bus| bus.reset_release());
    }
    let answer = async {
        loop {
            let deferred = cx.deferred().await;
            cx.clocks(SLOW_DELAY).await;
            cx.answer(deferred, Ok(7));
        }
    };
    let irq = async {
        if let Some((at, _)) = cx.regs(|dev| dev.irq) {
            cx.until(at).await;
            cx.regs(|dev| dev.came = true);
        }
    };
    join(answer, irq).await;
}

/// A chip at 1 MHz whose cores run `first` and `second`, with a [`Dev`] that
/// requests `irq`.
fn chip(first: &[Op], second: Second, irq: Option<(u64, u64)>) -> Standalone<Toy> {
    let peripherals = Box::new(move |_: &mut Builder| {
        let mut peripherals = Peripherals::new();
        let mut map = AddressMap::new();
        let dev = peripherals.push("DEV", Async::new(Dev { irq, ..Dev::default() }, run));
        map.claim(DEV, DEV + 0xff, dev);
        let other = peripherals.push("OTHER", Async::new(Dev::default(), run));
        map.claim(OTHER, OTHER + 0xff, other);
        (peripherals, map)
    });
    let config = Config {
        rate: 1_000_000.into(),
        ops: first.to_vec(),
        second: Some(second),
        peripherals,
        shared: SharedState::default(),
        pins: BTreeMap::new(),
        supplies: Vec::new(),
        setup: toy::as_built(),
    };
    Standalone::new(config).expect("the chip builds")
}

/// A second core that runs `ops` from the start, and shares every line.
fn running(ops: &[Op]) -> Second {
    Second { ops: ops.to_vec(), is: SecondCore::default() }
}

/// A second core that starts out held in reset.
fn held(ops: &[Op]) -> Second {
    let is = SecondCore { held: true, ..SecondCore::default() };
    Second { ops: ops.to_vec(), is }
}

/// Run until both cores sleep for good.
fn run_out(chip: &mut Standalone<Toy>) {
    assert_eq!(chip.run_until(Time::from_ms(1)), Ok(Stop::Halted));
}

/// What each core did.
fn done(chip: &Standalone<Toy>) -> [&[(u64, Done)]; 2] {
    [&chip.core(0).done, &chip.core(1).done]
}

#[test]
fn a_peripheral_sees_which_core_reads_it() {
    let mut chip = chip(&[Op::Read(CORE)], running(&[Op::Read(CORE)]), None);
    run_out(&mut chip);
    assert_eq!(done(&chip), [[(0, Done::Read(0))], [(0, Done::Read(1))]]);
}

/// The first core writes at the end of its cycles 0 and 1. The second reads
/// after the first write, then after both.
#[test]
fn accesses_of_both_cores_happen_in_the_order_of_their_cycles() {
    let first = [Op::Write(COUNT), Op::Write(COUNT)];
    let mut chip = chip(&first, running(&[Op::Run(1), Op::Read(COUNT), Op::Read(COUNT)]), None);
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, [(1, Done::Read(1)), (2, Done::Read(2))]);
}

/// A write takes effect at the edge that ends its cycle, so a read in the next
/// cycle reads it, whichever core writes.
#[test]
fn a_write_of_the_second_core_is_before_a_read_of_the_first_in_the_next_cycle() {
    let first = [Op::Read(COUNT), Op::Read(COUNT)];
    let mut chip = chip(&first, running(&[Op::Write(COUNT)]), None);
    run_out(&mut chip);
    assert_eq!(chip.core(0).done, [(0, Done::Read(0)), (1, Done::Read(1))]);
}

#[test]
fn a_core_that_waits_for_an_answer_does_not_stop_the_other() {
    let second = [Op::Run(3), Op::Read(CORE), Op::Run(20), Op::Read(CORE)];
    let mut chip = chip(&[Op::Read(OTHER_SLOW), Op::Read(CORE)], running(&second), None);
    run_out(&mut chip);
    let answered = SLOW_DELAY;
    assert_eq!(chip.core(0).done, [(answered, Done::Read(7)), (answered + 1, Done::Read(0))]);
    assert_eq!(chip.core(1).done, [(3, Done::Read(1)), (24, Done::Read(1))]);
}

/// The peripheral answers one access at a time: the second core's is made when
/// the first has its answer.
#[test]
fn an_access_of_one_core_waits_behind_that_of_the_other() {
    let mut chip = chip(&[Op::Read(SLOW)], running(&[Op::Run(2), Op::Read(SLOW)]), None);
    run_out(&mut chip);
    assert_eq!(chip.core(0).done, [(SLOW_DELAY, Done::Read(7))]);
    assert_eq!(chip.core(1).done, [(2 * SLOW_DELAY, Done::Read(7))]);
}

#[test]
fn a_halt_stops_only_the_core_whose_access_asked_for_it() {
    let ops = [Op::Run(1), Op::Read(CORE)];
    let first = [Op::Read(HALT), Op::Read(CORE)];
    let mut chip = chip(&first, running(&ops), None);
    run_out(&mut chip);
    assert_eq!(chip.core(0).done, [(0, Done::Read(0)), (1 + HALT_CYCLES, Done::Read(0))]);
    assert_eq!(chip.core(1).done, [(1, Done::Read(1))]);
}

#[test]
fn an_event_that_one_core_sends_reaches_the_other() {
    let mut chip = chip(&[Op::Run(4), Op::SendEvent], running(&[]), None);
    run_out(&mut chip);
    assert_eq!(done(&chip), [&[][..], &[(5, Done::Event)]]);
}

/// The second core is idle, and the first goes on after it.
#[test]
fn an_event_that_a_peripheral_sends_reaches_an_idle_core_while_the_other_runs() {
    let first = [Op::Run(4), Op::Write(SEND), Op::Run(3), Op::Run(3)];
    let mut chip = chip(&first, running(&[]), None);
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, [(5, Done::Event)]);
}

/// Only that core hears it.
#[test]
fn a_signal_reaches_the_idle_core_that_it_is_for() {
    let first = [Op::Run(4), Op::Write(TELL), Op::Run(3)];
    let mut chip = chip(&first, running(&[]), None);
    run_out(&mut chip);
    assert_eq!(done(&chip), [&[][..], &[(5, Done::Signal(5))]]);
}

/// The first core is about to write in cycle 5, in which something happens. The
/// second reads in cycle 4, before that.
#[test]
fn nothing_of_a_cycle_happens_before_the_other_core_has_done_the_one_before() {
    let first = [Op::Run(4), Op::Write(COUNT)];
    let mut chip = chip(&first, running(&[Op::Run(4), Op::Read(CAME)]), Some((5, 0)));
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, [(4, Done::Read(0))]);
}

/// Each core comes to the end of a turn of its loop at its own time.
#[test]
fn an_interrupt_ends_the_idling_of_both_cores() {
    let mut chip = chip(&[Op::Spin(1)], running(&[Op::Spin(3)]), Some((10, 1)));
    run_out(&mut chip);
    assert_eq!(done(&chip), [[(10, Done::Spun(1))], [(12, Done::Spun(1))]]);
}

/// The second core idles while the first runs on, and still sees the interrupt
/// at its cycle.
#[test]
fn an_interrupt_wakes_an_idle_core_while_the_other_runs() {
    let run = [Op::Run(7); 10];
    let mut chip = chip(&run, running(&[Op::Spin(1), Op::Read(CORE)]), Some((10, 1)));
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, [(10, Done::Spun(1)), (10, Done::Read(1))]);
}

/// The request is over by the next cycle.
#[test]
fn an_interrupt_of_one_cycle_wakes_an_idle_core_while_the_other_runs() {
    let first: Vec<_> = [Op::Read(BRIEF)].into_iter().chain([Op::Run(1); 30]).collect();
    let mut chip = chip(&first, running(&[Op::Spin(1)]), Some((10, 1)));
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, [(10, Done::Spun(1))]);
}

/// The first core waits for the time of its read as the interrupt wakes the
/// second, whose write comes before.
#[test]
fn a_core_woken_before_the_access_of_the_other_goes_first() {
    let first = [Op::Run(9), Op::Write(REQUEST), Op::Run(5), Op::Read(COUNT)];
    let mut chip = chip(&first, running(&[Op::Spin(1), Op::Write(COUNT)]), None);
    run_out(&mut chip);
    assert_eq!(chip.core(0).done, [(15, Done::Read(1))]);
    assert_eq!(chip.core(1).done, [(10, Done::Spun(1))]);
}

/// Lines 0, 1 and 43 are requested. The second core does not share lines 0 and
/// 3, and has lines 40 and 43 for them.
#[test]
fn a_core_has_lines_that_the_other_does_not_share() {
    let is = SecondCore { own: 0b1001, own_from: 40, held: false };
    let second = Second { is, ..running(&[Op::Spin(1)]) };
    let mut chip = chip(&[Op::Spin(1)], second, Some((10, 1 << 43 | 0b11)));
    run_out(&mut chip);
    assert_eq!(done(&chip), [[(10, Done::Spun(0b11))], [(10, Done::Spun(0b1010))]]);
}

/// The first core sees both lines, and the second the one that is not hidden.
/// Hiding holds through a reset.
#[test]
fn a_line_hidden_from_a_core_is_not_requested_from_it() {
    let first = [Op::Write(HIDE), Op::Spin(1)];
    let mut chip = chip(&first, running(&[Op::Spin(1)]), Some((10, 0b11)));
    run_out(&mut chip);
    assert_eq!(done(&chip), [[(10, Done::Spun(0b11))], [(10, Done::Spun(0b01))]]);
    chip.reset(Reset::External).expect("the chip resets");
    run_out(&mut chip);
    assert_eq!(chip.core(1).done.last().map(|&(_, done)| done), Some(Done::Spun(0b01)));
}

/// The second core idles as line 1 is requested from cycle 5 on.
#[test]
fn a_line_that_is_hidden_no_more_wakes_an_idle_core() {
    let first = [Op::Write(HIDE), Op::Run(20), Op::Write(SHOW), Op::Run(20)];
    let mut chip = chip(&first, running(&[Op::Spin(1)]), Some((5, 0b10)));
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, [(22, Done::Spun(0b10))]);
}

#[test]
fn a_core_wakes_at_its_own_next_event_while_the_other_runs() {
    let mut chip = chip(&[Op::Run(3); 10], running(&[Op::Sleep(10), Op::Read(CORE)]), None);
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, [(10, Done::Woke), (10, Done::Read(1))]);
}

/// A run that ends before the event of a core's own ends there, whatever the
/// other does: it sleeps, or is held in reset.
#[test]
fn a_run_ends_before_the_next_event_of_a_core_that_sleeps() {
    for second in [running(&[Op::Sleep(80)]), running(&[]), held(&[])] {
        let mut chip = chip(&[Op::Sleep(50), Op::Read(CORE)], second, None);
        for us in [20, 21, 30] {
            chip.advance_to(Time::from_us(us)).unwrap();
            assert_eq!((chip.now(), chip.cycles()), (Time::from_us(us), us));
        }
        run_out(&mut chip);
        assert_eq!(chip.core(0).done, [(50, Done::Woke), (50, Done::Read(0))]);
    }
}

/// The second core reads after the first has reached memory twice, and then
/// both reach it in each cycle.
#[test]
fn an_instruction_of_several_accesses_lets_the_other_core_go_in_between() {
    let ops = [Op::Move(4)];
    let mut chip = chip(&ops, running(&[Op::Run(1), Op::Read(CORE), Op::Move(3)]), None);
    run_out(&mut chip);
    let moved = |cycles: std::ops::Range<u64>| cycles.map(|cycle| (cycle, Done::Moved));
    assert_eq!(chip.core(0).done, moved(0..4).collect::<Vec<_>>());
    let second: Vec<_> = [(1, Done::Read(1))].into_iter().chain(moved(2..5)).collect();
    assert_eq!(chip.core(1).done, second);
}

#[test]
fn a_core_held_in_reset_does_not_run_until_it_is_let_out() {
    let second = held(&[Op::Read(CORE)]);
    let mut chip = chip(&[Op::Run(20), Op::Write(RELEASE)], second, None);
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, [(21, Done::Read(1))]);
}

#[test]
fn a_core_let_out_with_a_vector_table_starts_from_it() {
    let second = held(&[Op::Read(CORE)]);
    let mut chip = chip(&[Op::Run(20), Op::Write(RELEASE_WITH)], second, None);
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, [(21, Done::ResetWith(TABLE)), (21, Done::Read(1))]);
}

/// As [`BusCx::core_reset`] does not start a core again that runs.
#[test]
fn a_core_that_runs_is_not_started_again_with_a_vector_table() {
    let second = running(&[Op::Run(40), Op::Read(CORE)]);
    let mut chip = chip(&[Op::Run(20), Op::Write(RELEASE_WITH)], second, None);
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, [(40, Done::Read(1))]);
}

#[test]
fn a_core_let_out_without_memory_for_its_vector_table_stops_the_run() {
    let mut chip = chip(&[Op::Write(RELEASE_WITHOUT), Op::Run(9)], held(&[]), None);
    let fault = chip.run_until(Time::from_ms(1)).expect_err("there is no vector table");
    let expected = ComponentFault::BadDataAddress { addr: toy::NO_TABLE };
    assert!(matches!(&fault, Fault::Component { fault, .. } if *fault == expected), "{fault}");
}

/// The second core waits for an answer when it is held. The answer goes to
/// nobody, and once it is let out it starts again.
#[test]
fn a_core_held_in_reset_abandons_its_instruction() {
    let first = [Op::Run(3), Op::Write(HOLD), Op::Run(16), Op::Write(RELEASE)];
    let mut chip = chip(&first, running(&[Op::Read(OTHER_SLOW)]), None);
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, [(21 + SLOW_DELAY, Done::Read(7))]);
    assert_eq!(chip.core(0).done, []);
}

/// The second core waits for an answer when it is reset. It starts again at
/// once, and the first goes on.
#[test]
fn a_core_that_is_reset_alone_starts_again_at_once() {
    let first = [Op::Run(3), Op::Write(RESTART), Op::Read(CORE)];
    let mut chip = chip(&first, running(&[Op::Read(OTHER_SLOW)]), None);
    run_out(&mut chip);
    // The answer to the abandoned access goes to nobody, and the next after it.
    assert_eq!(chip.core(1).done, [(2 * SLOW_DELAY, Done::Read(7))]);
    assert_eq!(chip.core(0).done, [(4, Done::Read(0))]);
}

#[test]
fn a_core_that_is_held_in_reset_is_not_started_by_a_reset_of_it_alone() {
    let first = [Op::Write(RESTART), Op::Run(9)];
    let mut chip = chip(&first, held(&[Op::Read(CORE)]), None);
    run_out(&mut chip);
    assert_eq!(chip.core(1).done, []);
}

#[test]
fn a_reset_of_the_chip_starts_both_cores_again() {
    let mut chip = chip(&[Op::Read(CORE)], running(&[Op::Read(CORE)]), None);
    chip.advance_to(Time::from_us(30)).expect("both cores sleep");
    chip.reset(Reset::External).expect("the chip resets");
    run_out(&mut chip);
    assert_eq!(chip.core(0).done, [(0, Done::Read(0)), (30, Done::Read(0))]);
    assert_eq!(chip.core(1).done, [(0, Done::Read(1)), (30, Done::Read(1))]);
}

/// Where a run is cut into parts makes no difference to what the cores do.
/// The time passes for both, although neither idles.
#[test]
fn a_chip_held_in_reset_has_got_as_far_as_the_run() {
    let mut chip = chip(&[Op::Write(RESET)], running(&[Op::Read(CORE)]), None);
    chip.run_until(Time::from_us(50)).expect("the chip runs");
    assert!(chip.chip.held_in_reset());
    assert_eq!(chip.cycles(), 50);
    // The first core writes at the end of its cycle 0.
    chip.run_until(Time::from_us(150)).expect("the chip runs");
    assert_eq!(chip.core(1).done, [(0, Done::Read(1)), (101, Done::Read(1))]);
}

#[test]
fn runs_in_steps_do_as_one_run_does() {
    let build = || {
        let first = [Op::Read(SLOW), Op::Run(5), Op::Write(REQUEST), Op::Move(5), Op::Read(COUNT)];
        let second = [Op::Move(3), Op::Spin(1), Op::Write(COUNT), Op::Read(SLOW), Op::Move(2)];
        chip(&first, running(&second), None)
    };
    let mut whole = build();
    run_out(&mut whole);
    let mut parts = build();
    for us in 1..60 {
        parts.advance_to(Time::from_us(us)).expect("the cores run");
    }
    let mut steps = build();
    for _ in 0..100 {
        steps.step().expect("the cores run");
    }
    assert_eq!(done(&parts), done(&whole));
    assert_eq!(done(&steps), done(&whole));
}

#[test]
#[should_panic(expected = "the toy has no core 2")]
fn there_is_no_third_core() {
    chip(&[], running(&[]), None).core(2);
}
