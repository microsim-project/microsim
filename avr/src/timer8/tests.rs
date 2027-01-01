//! Timer/Counter0 at its registers and its pins, from DS40002061B chapter
//! 15.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Threshold, Thresholds};
use microsim_core::sim::{Clock, Effect, Sim, Time};
use microsim_core::{Finding, FindingKind};

use super::*;

mod asynchronous;

/// Timer/Counter0 as on the ATmega328P at 16 MHz, with a driver on T0 and a
/// net for each compare output.
struct Bench {
    sim: Sim,
    clock: Clock,
    timer: Timer8,
    shared: Shared,
    t0: DriverId,
    outputs: Vec<NetId>,
    /// What the timer reported.
    findings: Vec<Finding<()>>,
}

/// Timer/Counter0.
fn tc0() -> Bench {
    bench(false)
}

/// Timer/Counter2, at the addresses the model knows its registers by, with
/// no T0, which it does not have.
fn tc2() -> Bench {
    bench(true)
}

fn bench(asynchronous: bool) -> Bench {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let u1 = sim.component_add("U1", Some("ATmega328P-AU"));
    sim.rails_set(u1, rails);
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let nets = sim.nets_mut();
    let cmos = Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.6) };
    let t0_net = nets.add("PD4");
    let t0 = nets.driver_add(t0_net, bench, Electrical::PLACEHOLDER);
    nets.drive(t0, Drive::Low, Time::ZERO);
    let t0_input = nets.input_add(t0_net, rails, cmos.always().to_vec(), Time::ZERO);
    let outputs: Vec<NetId> = ["OC0A", "OC0B"].map(|name| nets.add(name)).into();
    let drivers = [0, 1].map(|x| Some(nets.driver_add(outputs[x], u1, Electrical::PLACEHOLDER)));
    let layout = Layout::as_on_the_atmega328p();
    let vectors = Vectors::as_on_the_atmega328p();
    let tn = (!asynchronous).then_some(t0_input);
    let kind = if asynchronous { Kind::Asynchronous } else { Kind::Pwm };
    let timer = Timer8::placed(layout, vectors, kind, tn, drivers);
    let clock = Clock::new(16_000_000);
    Bench { sim, clock, timer, shared: Shared::default(), t0, outputs, findings: Vec::new() }
}

impl Bench {
    /// Act on the timer at `cycle`, and drive the nets as it asks.
    fn at<T>(&mut self, cycle: u64, act: impl FnOnce(&mut Timer8, &mut BusCx) -> T) -> T {
        let mut effects = Vec::new();
        let mut cx = BusCx::new(cycle, self.sim.nets(), &self.clock, &mut effects)
            .with_shared(&mut self.shared);
        let result = act(&mut self.timer, &mut cx);
        for effect in effects {
            match effect {
                Effect::Drive { driver, drive, time } => {
                    self.sim.nets_mut().drive(driver, drive, time);
                }
                Effect::Finding(finding) => self.findings.push(finding),
                Effect::MoveCrossing { .. }
                | Effect::AimCrossing { .. }
                | Effect::EnableInput { .. }
                | Effect::SwitchInput { .. }
                | Effect::Air { .. } => {
                    unreachable!(
                        "a timer has no comparator, no gated or switched input and no radio"
                    )
                }
            }
        }
        result
    }

    fn read(&mut self, addr: u16, cycle: u64) -> u8 {
        self.at(cycle, |timer, cx| timer.read(addr, cx)).unwrap()
    }

    fn write(&mut self, addr: u16, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        self.at(cycle, |timer, cx| timer.write(addr, value, cx))
    }

    /// Catch up to `cycle` and say when the timer next wakes.
    fn wake(&mut self, cycle: u64) -> Option<u64> {
        self.at(cycle, |timer, cx| {
            timer.catch_up(cycle, cx).unwrap();
            timer.next_wake(cycle, cx)
        })
    }

    /// Run the timer to `cycle` as its `async` function does: catching up
    /// at each cycle it wakes for.
    fn run_to(&mut self, cycle: u64) {
        loop {
            let synced = self.timer.base.synced;
            match self.wake(synced) {
                Some(wake) if wake <= cycle => {
                    self.at(wake, |timer, cx| timer.catch_up(wake, cx)).unwrap();
                }
                _ => break,
            }
        }
        self.at(cycle, |timer, cx| timer.catch_up(cycle, cx)).unwrap();
    }

    /// The changes of compare output `x`'s net, each with the clock edge
    /// it came at.
    fn output(&self, x: usize) -> Vec<(u64, Level)> {
        let history = self.sim.nets().history(self.outputs[x]);
        history.iter().map(|&(time, level)| (self.clock.edge_at_or_after(time), level)).collect()
    }

    /// Select waveform generation mode `wgm` at `cycle`, with the COM0x bits
    /// `com` and clock select `cs`.
    fn mode(&mut self, wgm: u8, com: u8, cs: u8, cycle: u64) {
        self.write(TCCR0A, com | wgm & 0b11, cycle).unwrap();
        self.write(TCCR0B, (wgm >> 2) << 3 | cs, cycle).unwrap();
    }

    /// Change T0 at `time`.
    fn t0(&mut self, drive: Drive, time: Time) {
        self.sim.nets_mut().drive(self.t0, drive, time);
    }
}

const WGM01: u8 = 1 << 1;
const COM_TOGGLE: u8 = 0b01;
const COM_CLEAR: u8 = 0b10;
const COM_SET: u8 = 0b11;

/// TCCR0A with COM0x of unit `x` set to `com`.
fn com(x: usize, com: u8) -> u8 {
    com << (6 - 2 * x)
}

/// Timer/Counter0 with its flags where the ATtiny85's TIMSK and TIFR have them,
/// doc2586q sections 11.9.7 and 11.9.8, which it shares with Timer/Counter1.
fn tc0_of_the_attiny85() -> Bench {
    let mut bench = tc0();
    bench.timer.layout =
        Layout::default().with_flags([(1 << 1, TOV), (1 << 4, OCFA), (1 << 3, OCFB)]);
    bench
}

/// Doc2586q sections 11.9.7 and 11.9.8: TOIE0 is bit 1, OCIE0B 3 and OCIE0A 4,
/// and the flags are at the same bits. The others are Timer/Counter1's.
#[test]
fn flags_are_where_a_shared_register_has_them() {
    let mut bench = tc0_of_the_attiny85();
    bench.write(TIMSK0, 0xFF, 0).unwrap();
    assert_eq!(bench.read(TIMSK0, 1), 0b0001_1010);
    bench.write(TIMSK0, 0b0110_1100, 2).unwrap();
    assert_eq!(bench.read(TIMSK0, 3), 1 << 3);
    bench.write(OCR0A, 5, 4).unwrap();
    bench.write(OCR0B, 9, 4).unwrap();
    bench.write(TCCR0B, 1, 10).unwrap();
    assert_eq!(bench.read(TIFR0, 18), 1 << 4);
    assert_eq!(bench.read(TIFR0, 30), 1 << 4 | 1 << 3);
    let compb = Vectors::as_on_the_atmega328p().compb.expect("two units");
    assert_eq!(bench.timer.interrupts(30), 1 << compb);
    bench.write(TIFR0, 0b0110_1100, 31).unwrap();
    assert_eq!(bench.read(TIFR0, 32), 1 << 4);
    bench.write(TIFR0, 1 << 4, 33).unwrap();
    assert_eq!(bench.read(TIFR0, 34), 0);
}

/// Doc2586q section 7.5.2: PRTIM0 "shuts down the Timer/Counter0 module". The
/// CPU still gets to TIMSK and TIFR for Timer/Counter1. Whether it reads or
/// changes the bits of a stopped timer the datasheet does not say.
#[test]
fn a_stopped_timer_faults_only_where_its_shared_bits_matter() {
    let fault = Err(PeripheralFault::Undefined { what: power::STOPPED_ACCESS });
    let mut bench = tc0_of_the_attiny85();
    bench.at(1, |timer, cx| Registers::signal(timer, power::STOP, cx)).unwrap();
    assert_eq!([TIMSK0, TIFR0].map(|addr| bench.read(addr, 2)), [0, 0]);
    assert_eq!(bench.write(TIMSK0, 1 << 6, 3), Ok(()));
    assert_eq!(bench.write(TIFR0, 0xFF, 3), Ok(()));
    assert_eq!(bench.write(TIMSK0, 1 << 1, 4), fault);
    bench.at(5, |timer, cx| Registers::signal(timer, power::START, cx)).unwrap();
    bench.write(TIMSK0, 1 << 1, 6).unwrap();
    bench.at(7, |timer, cx| Registers::signal(timer, power::STOP, cx)).unwrap();
    assert_eq!(bench.at(8, |timer, cx| timer.read(TIMSK0, cx)), fault.map(|()| 0));
    assert_eq!(bench.write(TIMSK0, 1 << 6 | 1 << 1, 9), Ok(()), "it leaves the bit as it is");
}

/// Table 15-9: CS0 = 1 is clkI/O with no prescaling. Section 15.7.1: TOV0
/// is set "in the same timer clock cycle as the TCNT0 becomes zero" (figure
/// 15-8). That reset blocks the first compare match is Microchip's
/// simulator core's, see `timer.rs`.
#[test]
fn counts_every_cycle_without_prescaling() {
    let mut bench = tc0();
    bench.write(TCCR0B, 1, 0).unwrap();
    assert_eq!(bench.read(TCNT0, 0), 0);
    assert_eq!(bench.read(TCNT0, 1), 1);
    assert_eq!(bench.read(TCNT0, 255), 255);
    // Reset blocked the match with OCR = 0 at the first count.
    assert_eq!(bench.read(TIFR0, 255), 0);
    assert_eq!(bench.read(TCNT0, 256), 0);
    assert_eq!(bench.read(TIFR0, 256), TOV);
    // The next time round, it matches.
    assert_eq!(bench.read(TIFR0, 257), TOV | OCFA | OCFB);
}

/// Section 17.2: the prescaler "is free running", and the first count comes
/// "from 1 to N+1 system clock cycles" after the timer is enabled. Table
/// 15-9 gives the divisions.
#[test]
fn the_prescaler_counts_at_multiples_of_the_division_since_reset() {
    // Enabled at cycle 1000 with clk/64: the first count is at 1024, not
    // 1064, because the prescaler has been running since reset.
    let mut bench = tc0();
    bench.write(TCCR0B, 3, 1000).unwrap();
    assert_eq!(bench.read(TCNT0, 1023), 0);
    assert_eq!(bench.read(TCNT0, 1024), 1);
    assert_eq!(bench.read(TCNT0, 1087), 1);
    assert_eq!(bench.read(TCNT0, 1088), 2);
    for (cs, division) in [(2, 8), (4, 256), (5, 1024)] {
        let mut bench = tc0();
        bench.write(TCCR0B, cs, 0).unwrap();
        assert_eq!(bench.read(TCNT0, 10 * division - 1), 9, "CS0 = {cs}");
        assert_eq!(bench.read(TCNT0, 10 * division), 10, "CS0 = {cs}");
    }
}

/// Table 15-9: CS02:0 = 0 is "No clock source (Timer/Counter stopped)".
#[test]
fn a_stopped_timer_keeps_its_count() {
    let mut bench = tc0();
    bench.write(TCCR0B, 1, 0).unwrap();
    bench.write(TCCR0B, 0, 100).unwrap();
    assert_eq!(bench.read(TCNT0, 5000), 100);
    bench.write(TCCR0B, 1, 6000).unwrap();
    assert_eq!(bench.read(TCNT0, 6005), 105);
}

/// Section 15.7.2: in CTC mode "the counter is cleared to zero when the
/// counter value (TCNT0) matches the OCR0A". Figure 15-9 has the flag set at
/// the count that clears it. The counter never reaches MAX, so TOV0 stays
/// clear.
#[test]
fn ctc_mode_clears_on_compare_and_never_overflows() {
    let mut bench = tc0();
    bench.write(OCR0A, 9, 0).unwrap();
    bench.write(OCR0B, 200, 0).unwrap();
    bench.mode(2, 0, 1, 0);
    assert_eq!((bench.read(TCNT0, 9), bench.read(TIFR0, 9)), (9, 0));
    assert_eq!((bench.read(TCNT0, 10), bench.read(TIFR0, 10)), (0, OCFA));
    assert_eq!(bench.read(TCNT0, 25), 5);
    assert_eq!(bench.read(TIFR0, 100_000), OCFA);
}

/// Section 15.9.3: "Writing to the TCNT0 Register blocks (removes) the
/// Compare Match on the following timer clock." Section 15.7.2: a counter
/// that misses the match has "to count to its maximum value (0xFF) and wrap
/// around starting at 0x00".
#[test]
fn writing_tcnt0_blocks_the_next_compare_match() {
    let mut bench = tc0();
    bench.write(OCR0A, 9, 0).unwrap();
    bench.write(OCR0B, 200, 0).unwrap();
    bench.mode(2, 0, 1, 0);
    bench.write(TCNT0, 9, 5).unwrap();
    assert_eq!((bench.read(TCNT0, 6), bench.read(TIFR0, 6)), (10, 0));
    assert_eq!(bench.read(TCNT0, 5 + 246), 255);
    assert_eq!(bench.read(TCNT0, 5 + 247), 0);
    // On the way it passed OCR0B, which is out of reach otherwise.
    assert_eq!(bench.read(TIFR0, 5 + 247), TOV | OCFB);
    assert_eq!(bench.read(TCNT0, 5 + 247 + 10), 0);
    assert_eq!(bench.read(TIFR0, 5 + 247 + 10), TOV | OCFB | OCFA);
}

/// Section 15.9.7: each flag "is cleared by hardware when executing the
/// corresponding interrupt handling vector. Alternatively, ... by writing a
/// logic one to the flag." Section 8.5 of the instruction set: SBI and CBI
/// operate on the one bit, so SBI clears one flag and CBI none.
#[test]
fn flags_clear_by_writing_one_and_by_their_vector() {
    let mut bench = tc0();
    bench.write(TCCR0B, 1, 0).unwrap();
    assert_eq!(bench.read(TIFR0, 300), TOV | OCFA | OCFB);
    bench.write(TIFR0, OCFA, 300).unwrap();
    assert_eq!(bench.read(TIFR0, 300), TOV | OCFB);
    bench.at(300, |timer, cx| timer.bit_write(TIFR0, 2, true, cx)).unwrap();
    bench.at(300, |timer, cx| timer.bit_write(TIFR0, 0, false, cx)).unwrap();
    assert_eq!(bench.read(TIFR0, 300), TOV);
    bench.timer.acknowledge(Vectors::as_on_the_atmega328p().ovf);
    assert_eq!(bench.read(TIFR0, 300), 0);
}

/// A flag requests its interrupt from the cycle after the one that raises
/// it. That cycle is the first of the response's "four clock cycles
/// minimum" (section 7.7.1). Microchip's simulator core agrees, see
/// `UNSEEN` in `chip.rs`.
#[test]
fn an_interrupt_is_requested_from_the_cycle_after_its_flag() {
    let ovf = 1 << Vectors::as_on_the_atmega328p().ovf;
    let mut bench = tc0();
    bench.write(TCCR0B, 1, 0).unwrap();
    bench.write(TIMSK0, TOV, 0).unwrap();
    assert_eq!(bench.wake(0), Some(257));
    assert_eq!(bench.wake(256), Some(257));
    assert_eq!(bench.read(TIFR0, 256) & TOV, TOV);
    assert_eq!(bench.timer.interrupts(256), 0);
    assert_eq!(bench.wake(257), None, "while the flag stays set");
    assert_eq!(bench.timer.interrupts(257), ovf);
    bench.timer.acknowledge(Vectors::as_on_the_atmega328p().ovf);
    assert_eq!(bench.timer.interrupts(257), 0);
    assert_eq!(bench.wake(257), Some(513));
}

/// The timer says when it next requests an interrupt: never while stopped,
/// nor when no request can come, as for OCR0B above OCR0A in CTC mode.
#[test]
fn the_timer_wakes_for_compare_interrupts_and_not_while_stopped() {
    let compb = 1 << Vectors::as_on_the_atmega328p().compb.expect("two units");
    let mut bench = tc0();
    bench.write(OCR0A, 100, 0).unwrap();
    bench.write(OCR0B, 40, 0).unwrap();
    bench.write(TIMSK0, OCFA | OCFB, 0).unwrap();
    assert_eq!(bench.wake(0), None, "stopped");
    bench.write(TCCR0B, 2, 0).unwrap();
    assert_eq!(bench.wake(0), Some(41 * 8 + 1));
    assert_eq!(bench.wake(41 * 8 + 1), Some(101 * 8 + 1));
    assert_eq!(bench.timer.interrupts(41 * 8 + 1), compb);
    let mut bench = tc0();
    bench.write(OCR0A, 10, 0).unwrap();
    bench.write(OCR0B, 20, 0).unwrap();
    bench.write(TIMSK0, OCFB | TOV, 0).unwrap();
    bench.mode(2, 0, 1, 0);
    assert_eq!(bench.wake(0), None);
}

/// The `async` function waits for the cycle after the one that raises a
/// flag whose interrupt is enabled, which is when the request starts. A
/// timer that will request nothing waits for a write alone.
#[test]
fn the_function_waits_for_the_cycle_a_request_starts() {
    use microsim_core::peripheral::{MemoryMapped, Waits};
    use microsim_core::sim::net::Nets;

    let vectors = Vectors::as_on_the_atmega328p();
    let mut timer = placed(
        Layout::as_on_the_atmega328p(),
        vectors,
        Kind::Pwm,
        Wires { tn: None, outputs: [None; 2], triggers: Vec::new(), matches: None, sharing: None },
        OscillatorPins::Absent,
    );
    let (nets, clock, mut effects) = (Nets::new(), Clock::new(16_000_000), Vec::new());
    let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
    let mut waits = Waits::default();
    let mut wake_after = |addr: u16, value: u8| {
        timer.write(u32::from(addr), Size::Byte, u32::from(value), &mut cx).unwrap();
        waits.poll(&mut timer, &mut cx);
        waits.next_cycle()
    };
    assert_eq!(wake_after(TCCR0B, 1), None, "counting, with no interrupt enabled");
    // The count at cycle 256 takes the counter from 0xFF to 0.
    assert_eq!(wake_after(TIMSK0, TOV), Some(257));
    assert_eq!(wake_after(TCCR0B, 0), None, "stopped");
}

/// Sections 15.9.1 and 15.9.2: bits 3 and 2 of TCCR0A and 5 and 4 of TCCR0B
/// are reserved and "will always read as zero", and "the FOC0A bit is
/// always read as zero", as FOC0B is.
#[test]
fn reserved_bits_and_the_force_strobes_read_zero() {
    let mut bench = tc0();
    bench.write(TCCR0A, 0x0C, 0).unwrap();
    bench.write(TCCR0B, 0xF0, 0).unwrap();
    assert_eq!((bench.read(TCCR0A, 0), bench.read(TCCR0B, 0)), (0, 0));
    assert_eq!(bench.read(TIMSK0, 0), 0);
    bench.write(TIMSK0, 0xFF, 0).unwrap();
    assert_eq!(bench.read(TIMSK0, 0), TOV | OCFA | OCFB);
}

/// Table 15-8: modes 4 and 6 are reserved. Selecting one is a fault, and
/// changes nothing.
#[test]
fn the_reserved_modes_fault() {
    let what = "a reserved waveform generation mode of an 8-bit timer (WGMn2:0)";
    let mut bench = tc0();
    assert_eq!(bench.write(TCCR0B, 1 << 3, 0), Err(PeripheralFault::Undefined { what }));
    bench.write(TCCR0A, WGM01, 0).unwrap();
    assert_eq!(bench.write(TCCR0B, 1 << 3, 0), Err(PeripheralFault::Undefined { what }));
    assert_eq!((bench.read(TCCR0A, 0), bench.read(TCCR0B, 0)), (WGM01, 0));
}

/// Section 15.7.3: in fast PWM mode "the counter is incremented until the
/// counter value matches the TOP value. The counter is then cleared at the
/// following timer clock cycle." Table 15-8: TOP is 0xFF in mode 3, with
/// TOV0 set at MAX, and OCR0A in mode 7, with TOV0 set at TOP.
#[test]
fn fast_pwm_counts_to_top_and_sets_tov0_there() {
    let mut bench = tc0();
    bench.mode(3, 0, 1, 0);
    assert_eq!((bench.read(TCNT0, 255), bench.read(TIFR0, 255)), (255, 0));
    assert_eq!((bench.read(TCNT0, 256), bench.read(TIFR0, 256)), (0, TOV));
    let mut bench = tc0();
    bench.write(OCR0A, 9, 0).unwrap();
    bench.mode(7, 0, 1, 0);
    assert_eq!((bench.read(TCNT0, 9), bench.read(TIFR0, 9)), (9, 0));
    assert_eq!((bench.read(TCNT0, 10), bench.read(TIFR0, 10)), (0, TOV | OCFA));
}

/// Section 15.7.4: in phase correct PWM mode "the counter is incremented
/// until the counter value matches TOP. When the counter reaches TOP, it
/// changes the count direction. The TCNT0 value will be equal to TOP for one
/// timer clock cycle." "The Timer/Counter Overflow Flag (TOV0) is set each
/// time the counter reaches BOTTOM": with the count that leaves it, as for
/// the 16-bit timers.
#[test]
fn phase_correct_counts_up_and_down_and_sets_tov0_at_bottom() {
    let mut bench = tc0();
    bench.mode(1, 0, 1, 0);
    let counts: Vec<u8> = [254, 255, 256, 509, 510, 511].map(|c| bench.read(TCNT0, c)).into();
    assert_eq!(counts, [254, 255, 254, 1, 0, 1]);
    bench.write(TIFR0, TOV | OCFA | OCFB, 511).unwrap();
    assert_eq!(bench.read(TIFR0, 1020) & TOV, 0);
    assert_eq!(bench.read(TIFR0, 1021) & TOV, TOV);
    let mut bench = tc0();
    bench.write(OCR0A, 10, 0).unwrap();
    bench.mode(5, 0, 1, 0);
    let counts: Vec<u8> = [10, 11, 20, 21].map(|c| bench.read(TCNT0, c)).into();
    assert_eq!(counts, [10, 9, 0, 1]);
}

/// Table 15-8: in fast PWM mode OCR0x takes a new value at BOTTOM, and in
/// phase correct PWM mode at TOP. Section 15.5.2: the CPU reads the buffer.
#[test]
fn the_pwm_modes_take_a_new_ocr0x_at_bottom_or_top() {
    let mut bench = tc0();
    bench.mode(3, 0, 1, 0);
    bench.write(OCR0A, 100, 5).unwrap();
    assert_eq!(bench.read(OCR0A, 5), 100);
    // The counter leaves 100 at 101 but compares with 0 until BOTTOM, at
    // 256, and leaves 100 again at 357.
    assert_eq!(bench.read(TIFR0, 356) & OCFA, 0);
    assert_eq!(bench.read(TIFR0, 357) & OCFA, OCFA);
    let mut bench = tc0();
    bench.mode(1, 0, 1, 0);
    bench.write(OCR0A, 10, 0).unwrap();
    // TOP comes at 256. Counting down, the counter leaves 10 at 501.
    assert_eq!(bench.read(TIFR0, 500) & OCFA, 0);
    assert_eq!(bench.read(TIFR0, 501) & OCFA, OCFA);
}

/// Section 15.6: while both COM0x bits are 0 the output is disconnected:
/// the timer leaves the pin to its port.
#[test]
fn a_disconnected_output_leaves_its_pin_alone() {
    let mut bench = tc0();
    bench.write(OCR0A, 9, 0).unwrap();
    bench.mode(2, 0, 1, 0);
    bench.run_to(100);
    assert_eq!(bench.output(0), [(0, Level::Floating)]);
}

/// Table 15-2: outside PWM, COM0x1:0 = 1 toggles OC0x on a compare match, 2
/// clears it and 3 sets it. The output changes with the count that sets the
/// flag, the count after the match (figure 15-9), from 0, as reset leaves
/// it.
#[test]
fn outside_pwm_a_compare_match_toggles_clears_or_sets_oc0x() {
    let mut bench = tc0();
    bench.write(OCR0A, 9, 0).unwrap();
    bench.write(OCR0B, 4, 0).unwrap();
    bench.mode(2, com(0, COM_TOGGLE) | com(1, COM_SET), 1, 0);
    bench.run_to(35);
    let changes = [(0, Level::Low), (10, Level::High), (20, Level::Low), (30, Level::High)];
    assert_eq!(bench.output(0), changes);
    assert_eq!(bench.output(1), [(0, Level::Low), (5, Level::High)]);
    bench.mode(2, com(0, COM_TOGGLE) | com(1, COM_CLEAR), 1, 35);
    bench.run_to(50);
    assert_eq!(bench.output(1), [(0, Level::Low), (5, Level::High), (45, Level::Low)]);
}

/// Section 15.9.2: writing FOC0x forces a compare match on OC0x, as COM0x
/// says. "A FOC0A strobe will not generate any interrupt, nor will it clear
/// the timer in CTC mode". "The FOC0A bit is only active when the WGM bits
/// specify a non-PWM mode."
#[test]
fn a_forced_compare_changes_oc0x_and_nothing_else() {
    let mut bench = tc0();
    bench.write(OCR0A, 9, 0).unwrap();
    bench.mode(2, com(0, COM_TOGGLE) | com(1, COM_SET), 1, 0);
    bench.write(TCCR0B, 0xC0 | 1, 5).unwrap();
    assert_eq!((bench.read(TCNT0, 6), bench.read(TIFR0, 6)), (6, 0));
    assert_eq!(bench.output(0), [(0, Level::Low), (5, Level::High)]);
    assert_eq!(bench.output(1), [(0, Level::Low), (5, Level::High)]);
    let mut bench = tc0();
    bench.write(OCR0A, 200, 0).unwrap();
    bench.mode(3, com(1, COM_SET), 1, 0);
    bench.write(TCCR0B, 0x40 | 1, 5).unwrap();
    bench.run_to(6);
    assert_eq!(bench.output(1), [(0, Level::Low)], "no forced compare in a PWM mode");
}

/// Section 15.7.3: "In non-inverting Compare Output mode, the Output Compare
/// (OC0x) is cleared on the compare match between TCNT0 and OCR0x, and set
/// at BOTTOM. In inverting Compare Output mode, the output is set on compare
/// match and cleared at BOTTOM." Table 15-3: COM0A1:0 = 1 toggles OC0A on a
/// compare match where WGM02 = 1, here with OCR0A as TOP.
#[test]
fn fast_pwm_sets_and_clears_oc0x_on_a_match_and_at_bottom() {
    let mut bench = tc0();
    bench.write(OCR0A, 9, 0).unwrap();
    bench.write(OCR0B, 3, 0).unwrap();
    bench.mode(7, com(0, COM_TOGGLE) | com(1, COM_CLEAR), 1, 0);
    bench.run_to(25);
    let low = |cycle| (cycle, Level::Low);
    let high = |cycle| (cycle, Level::High);
    assert_eq!(bench.output(0), [low(0), high(10), low(20)]);
    assert_eq!(bench.output(1), [low(0), high(10), low(14), high(20), low(24)]);
}

/// Section 15.7.4: "In non-inverting Compare Output mode, the Output Compare
/// (OC0x) is cleared on the compare match between TCNT0 and OCR0x while
/// upcounting, and set on the compare match while downcounting."
#[test]
fn phase_correct_clears_oc0x_on_a_match_counting_up_and_sets_it_counting_down() {
    let mut bench = tc0();
    bench.write(OCR0A, 10, 0).unwrap();
    bench.write(OCR0B, 4, 0).unwrap();
    bench.mode(5, com(1, COM_CLEAR), 1, 0);
    bench.run_to(40);
    let low = |cycle| (cycle, Level::Low);
    let high = |cycle| (cycle, Level::High);
    // Up through 4 at 5, down through it at 17, up at 25 and down at 37.
    assert_eq!(bench.output(1), [low(0), high(17), low(25), high(37)]);
}

/// Tables 15-3 and 15-4: in the PWM modes COM0A1:0 = 1 disconnects OC0A
/// where WGM02 = 0, and toggles it on a compare match where WGM02 = 1.
#[test]
fn in_pwm_modes_com0a_1_toggles_oc0a_only_with_wgm02() {
    let mut bench = tc0();
    bench.write(OCR0A, 10, 0).unwrap();
    bench.mode(1, com(0, COM_TOGGLE), 1, 0);
    bench.run_to(600);
    assert_eq!(bench.output(0), [(0, Level::Floating)]);
    let mut bench = tc0();
    bench.write(OCR0A, 10, 0).unwrap();
    bench.mode(5, com(0, COM_TOGGLE), 1, 0);
    bench.run_to(40);
    assert_eq!(bench.output(0), [(0, Level::Low), (11, Level::High), (31, Level::Low)]);
}

/// Tables 15-6 and 15-7: in the PWM modes COM0B1:0 = 1 is reserved.
#[test]
fn com0b_1_in_a_pwm_mode_faults() {
    let what = "the reserved COMnB = 1 of an 8-bit timer in a PWM mode";
    let mut bench = tc0();
    bench.write(TCCR0A, com(1, COM_TOGGLE), 0).unwrap();
    let pwm = com(1, COM_TOGGLE) | 3;
    assert_eq!(bench.write(TCCR0A, pwm, 0), Err(PeripheralFault::Undefined { what }));
    assert_eq!(bench.read(TCCR0A, 0), com(1, COM_TOGGLE));
}

/// Table 15-9: CS02:0 = 6 and 7 count the falling and rising edges of T0.
/// Section 17.3: the count comes 2.5 to 3.5 cycles after the edge, as for
/// T1.
#[test]
fn cs0_6_and_7_count_the_edges_of_t0() {
    let mut bench = tc0();
    bench.write(TCCR0B, 7, 10).unwrap();
    bench.t0(Drive::High, bench.clock.time_of_edge(100));
    assert_eq!(bench.read(TCNT0, 102), 0);
    assert_eq!(bench.read(TCNT0, 103), 1);
    bench.write(TCCR0B, 6, 150).unwrap();
    bench.t0(Drive::Low, bench.clock.time_of_edge(200));
    assert_eq!(bench.read(TCNT0, 203), 2);
    assert!(bench.findings.is_empty(), "{:?}", bench.findings);
}

/// Section 17.3: "Each half period of the external clock applied must be
/// longer than one system clock cycle to ensure correct sampling."
#[test]
fn a_pulse_on_t0_shorter_than_a_cycle_is_a_finding() {
    let mut bench = tc0();
    bench.write(TCCR0B, 7, 0).unwrap();
    let at = bench.clock.time_of_edge(100);
    bench.t0(Drive::High, at);
    bench.t0(Drive::Low, Time::from_ps(at.as_ps() + 31_250));
    bench.run_to(110);
    let kinds: Vec<_> = bench.findings.iter().map(|finding| finding.kind).collect();
    assert_eq!(kinds, [FindingKind::PulseDuration]);
}

/// Table 18-9: Timer/Counter2's clock select divides by 1, 8, 32, 64, 128,
/// 256 and 1024, from its own prescaler, with no external clock.
#[test]
fn timer2_divides_by_its_own_prescaler() {
    for (cs, division) in [(1, 1), (2, 8), (3, 32), (4, 64), (5, 128), (6, 256), (7, 1024)] {
        let mut bench = tc2();
        bench.write(TCCR0B, cs, 0).unwrap();
        assert_eq!(bench.read(TCNT0, 10 * division - 1), 9, "CS2 = {cs}");
        assert_eq!(bench.read(TCNT0, 10 * division), 10, "CS2 = {cs}");
    }
}

/// Section 18.10 does not say that Timer/Counter2's prescaler runs freely, as
/// section 17.2 says of Timer/Counter0's. On an ATmega2560 on an Elegoo Mega
/// 2560 board (`tests/firmware/timing.c`) it starts as the clock is
/// selected, however long the timer was stopped: the first count at clk/1024
/// comes 1024 cycles after.
#[test]
fn timer2s_prescaler_starts_as_its_clock_is_selected() {
    let mut bench = tc2();
    bench.write(TCCR0B, 7, 300).unwrap();
    assert_eq!(bench.read(TCNT0, 300 + 1023), 0);
    assert_eq!(bench.read(TCNT0, 300 + 1024), 1);
    bench.write(TCCR0B, 0, 2000).unwrap();
    bench.write(TCCR0B, 7, 2500).unwrap();
    assert_eq!(bench.read(TCNT0, 2500 + 1023), 1);
    assert_eq!(bench.read(TCNT0, 2500 + 1024), 2);
}

/// Whether Timer/Counter2's prescaler starts again as one divided clock is
/// selected for another, no measurement says. Writing the same one again
/// changes nothing, and a change through the stopped timer is as above.
#[test]
fn changing_timer2s_division_while_it_runs_is_undefined() {
    let mut bench = tc2();
    bench.write(TCCR0B, 7, 0).unwrap();
    assert_eq!(bench.write(TCCR0B, 7, 100), Ok(()));
    let what = "a change of the Timer/Counter's clock from one division to another (TCCRnB CSn)";
    assert_eq!(bench.write(TCCR0B, 4, 200), Err(PeripheralFault::Undefined { what }));
    let mut bench = tc2();
    bench.write(TCCR0B, 7, 0).unwrap();
    bench.write(TCCR0B, 0, 100).unwrap();
    assert_eq!(bench.write(TCCR0B, 4, 200), Ok(()));
}

/// Section 18.11.8: ASSR's update busy flags are set by writes "when
/// Timer/Counter2 operates asynchronously", so they read 0 here, and they
/// are read only. EXCLK and AS2 clock the timer from TOSC1, which a timer
/// without its pins does not have.
#[test]
fn timer2_without_its_tosc_pins_faults_on_exclk_and_as2() {
    let what =
        "the Timer/Counter's asynchronous operation from TOSC1 without its pins (EXCLK, ASn)";
    let mut bench = tc2();
    bench.write(ASSR, 0x9F, 0).unwrap();
    assert_eq!(bench.read(ASSR, 0), 0);
    for bit in [5, 6] {
        let fault = Err(PeripheralFault::Unmodelled { what });
        assert_eq!(bench.write(ASSR, 1 << bit, 0), fault);
    }
}

mod at_the_pins {
    use microsim_asm::avr_asm;

    use super::*;
    use crate::chip::Stop;
    use crate::testing::{crystal, elf_load_for};

    /// The cycles at which a pin changed, with its level, from `from` on.
    fn changes(mcu: &crate::atmega328p::Standalone, pin: &str, from: u64) -> Vec<(u64, Level)> {
        let net = mcu.pad(pin).unwrap();
        let history = mcu.nets().history(net);
        let cycle = |time| (0..).find(|&cycle| mcu.time_of_cycle(cycle) >= time).unwrap();
        history
            .iter()
            .map(|&(time, level)| (cycle(time), level))
            .filter(|&(c, _)| c >= from)
            .collect()
    }

    /// Timer/Counter0 as Arduino's `init()` and `analogWrite(6, 128)` set
    /// it up: fast PWM at clk/64 with the overflow interrupt, and OC0A on
    /// PD6 non-inverting. Section 15.7.3: fast PWM runs at fclk_I/O / (N
    /// 256), here a period of 16384 cycles, with OC0A high from BOTTOM to
    /// the count after the match, 64 (1 + 128) = 8256 cycles. The overflow
    /// handler counts in r20.
    #[test]
    fn fast_pwm_on_pd6_runs_as_arduino_sets_it_up() {
        let program = avr_asm!(
            mcu = "atmega328p",
            "
                jmp main
                .org TIMER0_OVF_vect_num * 4
                rjmp ovf
                .org _VECTORS_SIZE, 0xff
            ovf:
                inc r20
                reti
            main:
                ldi r16, (1 << WGM01) | (1 << WGM00)
                out TCCR0A, r16
                ldi r16, (1 << CS01) | (1 << CS00)
                out TCCR0B, r16
                ldi r16, 1 << TOIE0
                sts TIMSK0, r16
                sei
                sbi DDRD, 6
                ldi r16, 128
                out OCR0A, r16
                ldi r16, (1 << COM0A1) | (1 << WGM01) | (1 << WGM00)
                out TCCR0A, r16
            done:
                rjmp done
            "
        );
        let mut mcu = elf_load_for(crystal(16_000_000), program);
        assert_eq!(mcu.run(100_000), Ok(Stop::Deadline));
        let changes = changes(&mcu, "PD6", 20_000);
        assert!(changes.len() > 6, "{changes:?}");
        for pair in changes.windows(2) {
            let expected = if pair[0].1 == Level::High { 8256 } else { 16384 - 8256 };
            assert_eq!(pair[1].0 - pair[0].0, expected, "{changes:?}");
        }
        // An overflow every 16384 cycles.
        assert_eq!(mcu.cpu.r[20], (100_000 / 16384) as u8);
    }
}

/// Timer/Counter0 of the ATtiny40, which has TSM and PSR in TCCR0B, in a bench
/// that has none of its prescaler's other timers.
fn tc0_with_psr() -> Bench {
    let mut bench = tc0();
    bench.timer.sharing = Some(Vec::new());
    bench
}

/// Doc8263B section 13.3.1: PSR "is normally cleared immediately by hardware,
/// except if the TSM bit is set", and "When the TSM bit is written to zero, the
/// PSR bit is cleared by hardware".
#[test]
fn psr_reads_as_set_only_while_tsm_is() {
    let mut bench = tc0_with_psr();
    for (value, expected) in [(PSR, 0), (TSM, TSM), (TSM | PSR, TSM | PSR), (PSR, 0)] {
        bench.write(TCCR0B, value, 0).unwrap();
        assert_eq!(bench.read(TCCR0B, 0), expected, "{value:#b}");
    }
}

/// Doc8263B section 13.3.1: "When this bit is one, the Timer/Counter prescaler
/// will be Reset." The next count is then a division later.
#[test]
fn psr_in_tccr0b_resets_the_prescaler() {
    let mut bench = tc0_with_psr();
    bench.write(TCCR0B, 2, 0).unwrap();
    assert_eq!(bench.read(TCNT0, 12), 1);
    bench.write(TCCR0B, PSR | 2, 12).unwrap();
    assert_eq!(bench.read(TCNT0, 19), 1);
    assert_eq!(bench.read(TCNT0, 21), 2);
    assert_eq!(bench.read(TCNT0, 29), 3);
}

/// Doc8263B section 13.3.1: with TSM and PSR set "the Timer/Counter is halted",
/// and with TSM written to zero it will "start counting".
#[test]
fn tsm_in_tccr0b_halts_the_timer() {
    let mut bench = tc0_with_psr();
    bench.write(TCCR0B, TSM | PSR | 2, 0).unwrap();
    assert_eq!(bench.read(TCNT0, 1000), 0);
    bench.write(TCCR0B, 2, 1000).unwrap();
    assert_eq!(bench.read(TCNT0, 1007), 0);
    assert_eq!(bench.read(TCNT0, 1009), 1);
}

/// The bits are reserved in the TCCR0B of other chips (DS40002061B section
/// 15.9.2), and halt nothing.
#[test]
fn without_tsm_in_tccr0b_the_bits_read_zero() {
    let mut bench = tc0();
    bench.write(TCCR0B, TSM | PSR | 2, 0).unwrap();
    assert_eq!((bench.read(TCCR0B, 0), bench.read(TCNT0, 80)), (2, 10));
}
