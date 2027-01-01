//! Timer/Counter4 at its registers, from Atmel-7766J chapter 15.

use microsim_core::sim::net::{Drive, Electrical, Level, NetId, Threshold, Thresholds};
use microsim_core::sim::{Effect, Sim, Time};

use super::*;
use crate::pll::Pck;

mod attiny861a;

/// Timer/Counter4 as on the ATmega32U4 at 16 MHz, with what the chip's
/// peripherals share and a net for each output, in the order of [`PINS`].
struct Bench {
    sim: Sim,
    clock: Clock,
    shared: Shared,
    timer: Timer10,
    outputs: [NetId; 6],
    /// Of INT0 and ACO, which trigger the ATtinys' fault protection.
    sources: [DriverId; 2],
}

fn bench() -> Bench {
    bench_of(Layout::as_on_the_atmega328p(), Vectors::as_on_the_atmega32u4(), |_| Kind::Atmega16u4)
}

/// A bench with the timer of the `kind` made for the sources of the fault
/// protection.
fn bench_of(layout: Layout, vectors: Vectors, kind: impl FnOnce(Source) -> Kind) -> Bench {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let u1 = sim.component_add("U1", Some("ATmega32U4-AU"));
    sim.rails_set(u1, rails);
    let nets = sim.nets_mut();
    let outputs = ["/OC4A", "OC4A", "/OC4B", "OC4B", "/OC4D", "OC4D"].map(|name| nets.add(name));
    let drivers = outputs.map(|net| Some(nets.driver_add(net, u1, Electrical::PLACEHOLDER)));
    let [pin, aco] = ["INT0", "ACO"].map(|name| nets.add(name));
    let sources = [pin, aco].map(|net| nets.driver_add(net, u1, Electrical::PLACEHOLDER));
    for source in sources {
        nets.drive(source, Drive::Low, Time::ZERO);
    }
    let cmos = Thresholds { low: Threshold::of_supply(0.2), high: Threshold::of_supply(0.7) };
    let pin = nets.input_add(pin, rails, cmos.always().to_vec(), Time::ZERO);
    let timer = Timer10::placed(kind(Source { pin, aco, acic: None }), layout, vectors, drivers);
    let (clock, shared) = (Clock::new(16_000_000), Shared::default());
    Bench { sim, clock, shared, timer, outputs, sources }
}

/// PCK at `mhz` MHz, running from `from`.
fn pck(mhz: u64, from: Time) -> TimerClock {
    TimerClock::Pll(Some(Pck { output: (mhz * 1_000_000).into(), halves: 2, from }))
}

impl Bench {
    /// Act on the timer at `cycle`.
    fn at<T>(&mut self, cycle: u64, act: impl FnOnce(&mut Timer10, &mut BusCx) -> T) -> T {
        let mut effects = Vec::new();
        let mut cx = BusCx::new(cycle, self.sim.nets(), &self.clock, &mut effects)
            .with_shared(&mut self.shared);
        let result = act(&mut self.timer, &mut cx);
        for effect in effects {
            if let Effect::Drive { driver, drive, time } = effect {
                self.sim.nets_mut().drive(driver, drive, time);
            }
        }
        result
    }

    /// The changes of output `i`'s net, in the order of [`PINS`], each with
    /// the clock edge it came at.
    fn output(&self, i: usize) -> Vec<(u64, Level)> {
        let history = self.sim.nets().history(self.outputs[i]);
        history.iter().map(|&(time, level)| (self.clock.edge_at_or_after(time), level)).collect()
    }

    /// Have the PLL select `timer_clock` at `cycle`, and poll the timer as
    /// the chip does when what the peripherals share changes.
    fn select(&mut self, timer_clock: TimerClock, cycle: u64) -> Result<(), PeripheralFault> {
        self.shared.timer_clock = timer_clock;
        self.at(cycle, |timer, cx| timer.catch_up(cycle, cx))
    }

    fn read(&mut self, addr: u16, cycle: u64) -> u8 {
        self.at(cycle, |timer, cx| timer.read(addr, cx)).unwrap()
    }

    fn write(&mut self, addr: u16, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        self.at(cycle, |timer, cx| timer.write(addr, value, cx))
    }

    /// Write a 10-bit register, its high bits to TC4H first (section 15.11).
    fn write10(&mut self, addr: u16, value: u16, cycle: u64) -> Result<(), PeripheralFault> {
        self.write(TC4H, (value >> 8) as u8, cycle)?;
        self.write(addr, value as u8, cycle)
    }

    /// Read a 10-bit register, its low byte first (section 15.11).
    fn read10(&mut self, addr: u16, cycle: u64) -> u16 {
        let low = self.read(addr, cycle);
        u16::from(self.read(TC4H, cycle)) << 8 | u16::from(low)
    }

    /// Start the timer at `cycle` with clock select `cs`.
    fn start(&mut self, cs: u8, cycle: u64) {
        self.write(TCCR4B, cs, cycle).unwrap();
    }

    /// The timer's next wake after `cycle`, with no flag awaited.
    fn next_wake(&mut self, cycle: u64) -> Option<u64> {
        self.at(cycle, |timer, cx| timer.next_wake(cycle, 0, cx))
    }

    /// Run the timer to `cycle` as its `async` function does: catching up
    /// at each cycle it wakes for.
    fn run_to(&mut self, cycle: u64) -> Result<(), PeripheralFault> {
        loop {
            let synced = self.timer.synced;
            match self.next_wake(synced) {
                Some(wake) if wake <= cycle => {
                    self.at(wake, |timer, cx| timer.catch_up(wake, cx))?;
                }
                _ => break,
            }
        }
        self.at(cycle, |timer, cx| timer.catch_up(cycle, cx))
    }
}

/// Sections 15.12.1 to 15.12.14 give the registers' values after reset: 0,
/// but for OCR4C at 0xFF, TOP as section 15.2.5 says.
#[test]
fn the_registers_reset_to_zero_but_ocr4c_to_0xff() {
    let mut bench = bench();
    for addr in [TIFR4, TIMSK4, TCNT4, TC4H, TCCR4A, TCCR4B, TCCR4C, TCCR4D, TCCR4E, DT4] {
        assert_eq!(bench.read(addr, 0), 0, "{addr:#x}");
    }
    for addr in [OCR4A, OCR4B, OCR4D] {
        assert_eq!(bench.read10(addr, 0), 0, "{addr:#x}");
    }
    assert_eq!(bench.read10(OCR4C, 0), 0xFF);
}

/// Table 15-14: CS43:0 = 1 counts every cycle, and 2 to 15 every 2 to
/// 16384, the powers of two.
///
/// The datasheet does not say when the prescaler starts. The model has it
/// run from reset, as the ATmega328P's does (DS40002061B section 17.2), so
/// that the counts fall on multiples of the division.
#[test]
fn the_clock_select_divides_the_clock_by_powers_of_two() {
    for cs in 1..=15u8 {
        let division = 1u64 << (cs - 1);
        let mut bench = bench();
        bench.start(cs, 0);
        assert_eq!(bench.read10(TCNT4, 10 * division), 10, "CS4 = {cs}");
        assert_eq!(bench.read10(TCNT4, 11 * division - 1), 10, "CS4 = {cs}");
    }
}

/// Table 15-14: CS43:0 = 0 stops the timer. Section 15.3: "the TCNT4 value
/// can be accessed by the CPU, regardless of whether clkT1 is present or
/// not".
#[test]
fn a_timer_without_a_clock_source_stands_still() {
    let mut bench = bench();
    bench.write10(TCNT4, 0x1AB, 3).unwrap();
    assert_eq!(bench.read10(TCNT4, 1000), 0x1AB);
}

/// Section 15.12.2: when PSR4 is set "the Timer/Counter4 prescaler (TCNT4
/// is unaffected) will be reset", and it "will always read as zero".
#[test]
fn psr4_resets_the_prescaler_and_reads_zero() {
    let mut bench = bench();
    bench.start(4, 0);
    assert_eq!(bench.read10(TCNT4, 21), 2);
    bench.write(TCCR4B, TCCR4B_PSR | 4, 21).unwrap();
    assert_eq!(bench.read(TCCR4B, 21), 4);
    assert_eq!(bench.read10(TCNT4, 28), 2, "the count at 24 is gone");
    assert_eq!(bench.read10(TCNT4, 29), 3);
}

/// Section 15.11: "When the low byte of a 10-bit register is written by the
/// CPU, the high byte stored in the TC4H register, and the low byte written
/// are both copied into the 10-bit register in the same clock cycle."
/// Section 15.11.1: TC4H serves every 10-bit register.
#[test]
fn a_low_byte_write_takes_its_high_bits_from_tc4h() {
    let mut bench = bench();
    bench.write(TC4H, 0x02, 0).unwrap();
    bench.write(OCR4A, 0x34, 0).unwrap();
    bench.write(OCR4B, 0x56, 0).unwrap();
    assert_eq!(bench.read10(OCR4A, 1), 0x234);
    assert_eq!(bench.read10(OCR4B, 1), 0x256);
}

/// Section 15.11: "When the low byte of a 10-bit register is read by the
/// CPU, the high byte of the 10-bit register is copied into the TC4H
/// register in the same clock cycle as the low byte is read." So TC4H keeps
/// the high bits as they were then.
#[test]
fn reading_a_low_byte_copies_its_high_bits_to_tc4h() {
    let mut bench = bench();
    bench.write10(TCNT4, 0x1FE, 0).unwrap();
    bench.write10(OCR4C, 0x3FF, 0).unwrap();
    bench.start(1, 0);
    assert_eq!(bench.read(TCNT4, 1), 0xFF);
    assert_eq!(bench.read(TC4H, 2), 0x01, "TCNT4 is 0x200 by now");
    assert_eq!(bench.read(TCNT4, 3), 0x01);
    assert_eq!(bench.read(TC4H, 3), 0x02);
    bench.read(OCR4C, 3);
    assert_eq!(bench.read(TC4H, 3), 0x03, "OCR4C's high bits");
}

/// Section 15.12.7: TC4H's bits 7 to 3 are reserved and "always reads as
/// zero". TC410, bit 2, is for enhanced mode, which the model does not
/// have.
#[test]
fn tc4h_has_two_bits_and_tc410_faults() {
    let mut bench = bench();
    bench.write(TC4H, 0xF8 | 0b11, 0).unwrap();
    assert_eq!(bench.read(TC4H, 0), 0b11);
    let enhanced =
        PeripheralFault::Unmodelled { what: "Timer/Counter4's enhanced mode (TC4H TC410)" };
    assert_eq!(bench.write(TC4H, 0b100, 0), Err(enhanced));
}

/// Section 15.12.10: "if a smaller value than three is written to the
/// Output Compare Register C, the value is automatically replaced by
/// three".
#[test]
fn ocr4c_below_three_is_replaced_by_three() {
    let mut bench = bench();
    for value in 0..3 {
        bench.write10(OCR4C, value, 0).unwrap();
        assert_eq!(bench.read10(OCR4C, 0), 3, "{value}");
    }
    bench.write10(OCR4C, 0x104, 0).unwrap();
    assert_eq!(bench.read10(OCR4C, 0), 0x104);
}

/// Section 15.8.1: in normal mode "the counter counts from BOTTOM to TOP
/// (defined as OCR4C) then restarts from BOTTOM". Figure 15-16 has TOV4 set
/// by the count from TOP to BOTTOM, and section 15.12.13 "each time the
/// counter reaches TOP at the same clock cycle when the counter is reset to
/// BOTTOM".
#[test]
fn normal_mode_counts_to_ocr4c_and_sets_tov4_as_it_restarts() {
    let mut bench = bench();
    bench.write10(OCR4C, 9, 0).unwrap();
    bench.write10(OCR4A, 0x100, 0).unwrap();
    bench.write10(OCR4B, 0x100, 0).unwrap();
    bench.write10(OCR4D, 0x100, 0).unwrap();
    bench.start(1, 0);
    assert_eq!((bench.read10(TCNT4, 9), bench.read(TIFR4, 9)), (9, 0));
    assert_eq!((bench.read10(TCNT4, 10), bench.read(TIFR4, 10)), (0, TOV));
    assert_eq!(bench.read10(TCNT4, 25), 5);
}

/// Section 15.2.5: TOP "has a value 0x0FF as default after reset", so the
/// counter starts as an 8-bit one.
#[test]
fn after_reset_the_counter_restarts_after_0xff() {
    let mut bench = bench();
    bench.start(1, 0);
    assert_eq!(bench.read10(TCNT4, 255), 0xFF);
    assert_eq!((bench.read10(TCNT4, 256), bench.read(TIFR4, 256) & TOV), (0, TOV));
}

/// Section 15.4: "A match will set the Output Compare Flag (OCF4A, OCF4B,
/// or OCF4D) at the next timer clock cycle." Figure 15-18: with the
/// prescaler, a whole timer clock later.
#[test]
fn ocf4x_is_set_by_the_count_after_the_match() {
    let mut bench = bench();
    bench.write10(OCR4A, 4, 0).unwrap();
    bench.write10(OCR4B, 6, 0).unwrap();
    bench.write10(OCR4D, 0x105, 0).unwrap();
    bench.write10(OCR4C, 0x3FF, 0).unwrap();
    bench.start(4, 0);
    assert_eq!((bench.read10(TCNT4, 32), bench.read(TIFR4, 39)), (4, 0));
    assert_eq!(bench.read(TIFR4, 40), OCFA);
    assert_eq!(bench.read(TIFR4, 56), OCFA | OCFB);
    assert_eq!(bench.read(TIFR4, 0x106 * 8), OCFA | OCFB | OCFD);
}

/// Section 15.4.2: "All CPU write operations to the TCNT4 Register will
/// block any Compare Match that occur in the next timer clock cycle, even
/// when the timer is stopped."
#[test]
fn writing_tcnt4_blocks_the_next_compare_match() {
    let mut bench = bench();
    bench.write10(OCR4A, 0x10, 0).unwrap();
    bench.write10(TCNT4, 0x10, 0).unwrap();
    bench.start(1, 5);
    assert_eq!(bench.read(TIFR4, 6), 0);
    bench.write10(TCNT4, 0x0F, 7).unwrap();
    assert_eq!(bench.read(TIFR4, 9), OCFA, "a match a count later is not blocked");
}

/// Section 15.4.2 blocks "any Compare Match", and OCR4C's clears the
/// counter (section 15.12.10). With that blocked the counter passes TOP,
/// which the datasheet does not cover: the model faults as it wraps.
#[test]
fn a_counter_past_top_faults_as_it_wraps() {
    let mut bench = bench();
    bench.write10(OCR4C, 0x10, 0).unwrap();
    bench.write10(TCNT4, 0x10, 0).unwrap();
    bench.start(1, 0);
    assert_eq!(bench.read10(TCNT4, 1), 0x11, "the clear at TOP is blocked");
    let wrapped = PeripheralFault::Undefined {
        what: "a 10-bit timer's counter wrapping from MAX past TOP (OCRnC)",
    };
    assert_eq!(bench.run_to(0x3FF - 0x11), Ok(()));
    assert_eq!(bench.run_to(0x400), Err(wrapped));
    assert_eq!(bench.timer.synced, 0x3F0, "it wakes as the counter wraps");
}

/// Section 15.12.13: the flags are cleared "by writing a logical one to the
/// flag". Bits 4, 3, 1 and 0 of TIFR4 and TIMSK4 have no function (section
/// 15.12.12): the model keeps them at 0.
#[test]
fn flags_clear_by_writing_one_and_reserved_bits_read_zero() {
    let mut bench = bench();
    bench.write10(OCR4C, 3, 0).unwrap();
    bench.start(1, 0);
    assert_eq!(bench.read(TIFR4, 5), TOV | OCFA | OCFB | OCFD);
    bench.write(TIFR4, OCFA | 0b1_1011, 5).unwrap();
    assert_eq!(bench.read(TIFR4, 5), TOV | OCFB | OCFD);
    bench.write(TIMSK4, 0xFF, 5).unwrap();
    assert_eq!(bench.read(TIMSK4, 5), 0b1110_0100);
}

/// Sections 15.12.12 and 15.12.13: an enabled flag requests its interrupt,
/// at vectors 38 to 41 counted from 0 (table 9-1), and entering the handler
/// clears it. A flag raised at one edge is seen from the next, as the other
/// timers'.
#[test]
fn an_enabled_flag_requests_its_vector_until_the_handler_clears_it() {
    let mut bench = bench();
    bench.write10(OCR4A, 2, 0).unwrap();
    bench.write10(OCR4B, 0x80, 0).unwrap();
    bench.write10(OCR4D, 0x80, 0).unwrap();
    bench.write(TIMSK4, OCFA | TOV, 0).unwrap();
    bench.start(1, 0);
    assert_eq!(bench.next_wake(0), Some(4), "OCF4A, raised at 3, is seen at 4");
    assert_eq!(bench.read(TIFR4, 3), OCFA);
    assert_eq!((bench.timer.interrupts(3), bench.timer.interrupts(4)), (0, 1 << 38));
    bench.timer.acknowledge(38);
    assert_eq!((bench.read(TIFR4, 4), bench.timer.interrupts(5)), (0, 0));
    assert_eq!(bench.next_wake(4), Some(257), "TOV4, raised at 256");
    assert_eq!(bench.read(TIFR4, 256), OCFB | OCFD | TOV);
    assert_eq!(bench.timer.interrupts(257), 1 << 41);
    bench.write(TIMSK4, OCFB | OCFD, 257).unwrap();
    assert_eq!(bench.timer.interrupts(258), 1 << 39 | 1 << 40);
}

/// Sections 15.12.1 and 15.12.3: the force output compare bits read as 0.
/// With COM4x at 0 a forced compare does nothing (section 15.6.1).
#[test]
fn the_force_output_compare_strobes_read_zero() {
    let mut bench = bench();
    bench.write(TCCR4A, TCCR4A_FOC, 0).unwrap();
    bench.write(TCCR4C, TCCR4C_FOC, 0).unwrap();
    assert_eq!((bench.read(TCCR4A, 1), bench.read(TCCR4C, 1)), (0, 0));
    assert_eq!(bench.read(TIFR4, 1), 0);
}

/// What the model does not have faults, naming its register: the fault
/// protection unit (section 15.10), and the update lock and enhanced mode
/// (section 15.12.5).
#[test]
fn what_the_model_does_not_have_faults() {
    let mut bench = bench();
    let fault = |what| Err(PeripheralFault::Unmodelled { what });
    let protection = fault("Timer/Counter4's fault protection unit (TCCR4D)");
    for bit in 3..8 {
        assert_eq!(bench.write(TCCR4D, 1 << bit, 0), protection);
    }
    let lock = fault(
        "Timer/Counter4's register update lock and enhanced mode \
         (TCCR4E TLOCK4, ENHC4)",
    );
    for bit in 6..8 {
        assert_eq!(bench.write(TCCR4E, 1 << bit, 0), lock);
    }
    assert_eq!(bench.read(TCCR4A, 0) | bench.read(TCCR4C, 0) | bench.read(TCCR4D, 0), 0);
}

/// What the datasheet does not cover faults. Table 15-18 gives each unit's
/// mode by its PWM4x bit, but not what a unit outside PWM does with its
/// output while another makes the counter count for PWM. Section 15.12.2
/// has PWM4X invert the dead time generator's outputs, which outside PWM
/// is "working like a synchronizer" (section 15.6).
#[test]
fn what_the_datasheet_does_not_cover_is_undefined() {
    let mut bench = bench();
    let fault = |what| Err(PeripheralFault::Undefined { what });
    let mixed = fault(
        "a 10-bit timer's compare output outside PWM while the counter counts for PWM \
         (PWMnx, COMnx)",
    );
    bench.write(TCCR4A, TCCR4A_PWM_A, 0).unwrap();
    assert_eq!(bench.write(TCCR4C, com_d(0b10), 0), mixed);
    assert_eq!(bench.write(TCCR4A, TCCR4A_PWM_A | com(B, 0b11), 0), mixed);
    bench.write(TCCR4A, 0, 0).unwrap();
    bench.write(TCCR4A, com(A, 0b01), 0).unwrap();
    let inverted = fault("PWMnX with a 10-bit timer's compare output outside PWM (TCCRnB)");
    assert_eq!(bench.write(TCCR4B, TCCR4B_PWM4X, 0), inverted);
}

/// Section 15.8.4 has PWM6 mode with PWM4A set, and tables 15-8 and 15-9
/// have COM4A select the waveform of OCW4A, which every output of the mode
/// follows. The datasheet does not cover PWM6 mode without PWM4A, an
/// output of OCW4A with COM4A at 0, which is "Normal port operation", or
/// /OC4A on unit B's or D's pins (table 15-4) without COM4A = 1, with which
/// generator A inserts its dead times (section 15.5). Those fault.
#[test]
fn what_the_datasheet_does_not_cover_in_pwm6_mode_is_undefined() {
    let mut bench = bench();
    let fault = |what| Err(PeripheralFault::Undefined { what });
    bench.write(TCCR4D, TCCR4D_WGM41, 0).unwrap();
    let without_pwm4a = fault("a 10-bit timer's PWM6 mode without PWMnA (TCCRnD WGMn1)");
    assert_eq!(bench.write(TCCR4C, TCCR4C_PWM, 0), without_pwm4a);
    assert_eq!(bench.write(TCCR4A, TCCR4A_PWM_B, 0), without_pwm4a);
    let without_com4a =
        fault("a 10-bit timer's output of OCWnA in PWM6 mode with COMnA at 0 (COMnB, COMnD)");
    assert_eq!(bench.write(TCCR4A, TCCR4A_PWM_A | com(B, COM_CLEAR), 0), without_com4a);
    bench.write(TCCR4A, TCCR4A_PWM_A, 0).unwrap();
    assert_eq!(bench.write(TCCR4C, com_d(COM_SET), 0), without_com4a);
    let complement = fault("a 10-bit timer's /OCnA in PWM6 mode without COMnA = 1 (COMnB, COMnD)");
    let com4a = com(A, COM_CLEAR) | TCCR4A_PWM_A;
    assert_eq!(bench.write(TCCR4A, com4a | com(B, COM_TOGGLE), 0), complement);
    bench.write(TCCR4A, com4a, 0).unwrap();
    assert_eq!(bench.write(TCCR4C, com(A, COM_CLEAR) | com_d(COM_TOGGLE), 0), complement);
    assert_eq!(bench.read(TCCR4A, 0), com4a);
    assert_eq!(bench.read(TCCR4C, 0), com(A, COM_CLEAR));
}

/// Section 15.12.3: TCCR4C's bits 7 to 4 are "the shadow bits" of COM4A and
/// COM4B. They read as those, and writing them as they are does nothing.
/// The datasheet does not say whether writing other values changes TCCR4A:
/// that faults.
#[test]
fn tccr4cs_shadow_bits_read_com4a_and_com4b() {
    let mut bench = bench();
    bench.write(TCCR4A, com(A, 0b10) | com(B, 0b01), 0).unwrap();
    assert_eq!(bench.read(TCCR4C, 0), 0b1001_0000);
    bench.write(TCCR4C, 0b1001_0000 | com_d(0b11), 0).unwrap();
    assert_eq!(bench.read(TCCR4C, 0), 0b1001_1100);
    let shadows = PeripheralFault::Unmodelled {
        what: "writing COM4A and COM4B through their shadow bits in TCCR4C",
    };
    assert_eq!(bench.write(TCCR4C, com_d(0b11), 0), Err(shadows));
}

// Values of COM4x, section 15.12.1.
const COM_TOGGLE: u8 = 0b01;
const COM_CLEAR: u8 = 0b10;
const COM_SET: u8 = 0b11;

/// TCCR4A with COM4x of unit `x`, A or B, set to `com`.
fn com(x: usize, com: u8) -> u8 {
    com << (6 - 2 * x)
}

/// TCCR4C with COM4D set to `com`.
fn com_d(com: u8) -> u8 {
    com << 2
}

/// The last `n` changes of output `i`.
fn last(bench: &Bench, i: usize, n: usize) -> Vec<(u64, Level)> {
    let changes = bench.output(i);
    changes[changes.len() - n..].to_vec()
}

use Level::{High, Low};

// The outputs by their index in [`PINS`].
const NOT_OC_A: usize = 0;
const OC_A: usize = 1;
const NOT_OC_B: usize = 2;
const OC_B: usize = 3;
const NOT_OC_D: usize = 4;
const OC_D: usize = 5;

/// Table 15-5: with COM4x at 0 the pin is the port's. Otherwise OC4x drives
/// it, starting low: "If a system reset occur, the OC4x is reset to 0"
/// (section 15.6).
#[test]
fn com4x_connects_oc4x_to_its_pin_starting_low() {
    let mut bench = bench();
    let floating = (0, Level::Floating);
    assert_eq!(bench.output(OC_A), [floating]);
    bench.write(TCCR4C, com_d(COM_CLEAR), 3).unwrap();
    bench.write(TCCR4A, com(A, COM_SET), 4).unwrap();
    assert_eq!(bench.output(OC_A), [floating, (4, Low)]);
    assert_eq!(bench.output(OC_D), [floating, (3, Low)]);
    assert_eq!(bench.output(OC_B), [floating]);
    bench.write(TCCR4A, 0, 5).unwrap();
    assert_eq!(bench.output(OC_A), [floating, (4, Low), (5, Level::Floating)]);
}

/// Tables 15-5 and 15-15: in normal mode COM4x = 1 toggles OCW4x on a
/// compare match, 2 clears it and 3 sets it. Section 15.6: "the Output
/// Compare (OC4x) is delayed from the Waveform Output (OCW4x) by one timer
/// clock cycle", so the pin changes a count after the one that sets OCF4x.
#[test]
fn in_normal_mode_a_match_toggles_clears_or_sets_oc4x_a_count_later() {
    let mut bench = bench();
    bench.write10(OCR4C, 9, 0).unwrap();
    bench.write10(OCR4A, 3, 0).unwrap();
    bench.write10(OCR4B, 3, 0).unwrap();
    bench.write10(OCR4D, 6, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_TOGGLE) | com(B, COM_SET), 0).unwrap();
    bench.start(1, 0);
    assert_eq!(bench.read(TIFR4, 4), OCFA | OCFB);
    bench.run_to(26).unwrap();
    assert_eq!(last(&bench, OC_A, 3), [(5, High), (15, Low), (25, High)]);
    assert_eq!(last(&bench, OC_B, 1), [(5, High)]);
    // TCCR4C's shadow bits keep COM4A and COM4B as they are.
    let shadows = com(A, COM_TOGGLE) | com(B, COM_SET);
    bench.write(TCCR4C, shadows | com_d(COM_SET), 26).unwrap();
    bench.write(TCCR4C, shadows | com_d(COM_CLEAR), 26).unwrap();
    bench.run_to(40).unwrap();
    assert_eq!(last(&bench, OC_D, 1), [(26, Low)], "OCW4D was never set");
}

/// Section 15.4.1: a forced compare changes OCW4x "as if a real Compare
/// Match had occurred", without a flag. "If COM4A1 and COM4A0 written in
/// the same cycle as FOC4A, the new settings will be used."
///
/// OC4x follows OCW4x a timer clock later (section 15.6), and figure 15-9
/// clocks the dead time generator by clkT4. So the datasheet has a forced
/// compare reach the pin of a stopped timer as it starts counting, which
/// the model follows.
#[test]
fn a_forced_compare_reaches_the_pin_at_the_next_count() {
    let mut bench = bench();
    bench.write(TCCR4C, com_d(COM_TOGGLE) | TCCR4C_FOC, 0).unwrap();
    bench.write(TCCR4A, com(B, COM_SET) | TCCR4A_FOC_B, 0).unwrap();
    assert_eq!(bench.read(TIFR4, 10), 0);
    assert_eq!((last(&bench, OC_B, 1), last(&bench, OC_D, 1)), (vec![(0, Low)], vec![(0, Low)]));
    bench.start(1, 10);
    bench.run_to(12).unwrap();
    assert_eq!(last(&bench, OC_B, 2), [(0, Low), (11, High)]);
    assert_eq!(last(&bench, OC_D, 2), [(0, Low), (11, High)]);
}

/// Section 15.8.2: in fast PWM mode OCW4x "is cleared on the Compare Match
/// between TCNT4 and OCR4x and set at BOTTOM", for COM4x = 2, and the other
/// way round for 3. Figure 15-13 sets TOV4 and takes the buffered OCR4x
/// with the count from TOP to BOTTOM. OC4x follows a count later (section
/// 15.6).
#[test]
fn fast_pwm_clears_on_a_match_and_sets_at_bottom() {
    let mut bench = bench();
    bench.write10(OCR4C, 9, 0).unwrap();
    bench.write10(OCR4A, 3, 0).unwrap();
    bench.write10(OCR4D, 3, 0).unwrap();
    bench.write(TCCR4C, com_d(COM_SET) | TCCR4C_PWM, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_CLEAR) | TCCR4A_PWM_A, 0).unwrap();
    bench.start(1, 0);
    assert_eq!(bench.read(TIFR4, 9) & TOV, 0);
    assert_eq!(bench.read(TIFR4, 10) & TOV, TOV);
    // Section 15.4: a write goes to the buffer, which reads back at once,
    // and is taken at TOP.
    bench.run_to(12).unwrap();
    bench.write10(OCR4A, 5, 12).unwrap();
    assert_eq!(bench.read10(OCR4A, 12), 5);
    bench.run_to(32).unwrap();
    let expected = [(11, High), (15, Low), (21, High), (27, Low), (31, High)];
    assert_eq!(last(&bench, OC_A, 5), expected);
    assert_eq!(last(&bench, OC_D, 4), [(15, High), (21, Low), (25, High), (31, Low)]);
}

/// Section 15.8.2: "If the OCR4C is set equal to BOTTOM, the output will be
/// a narrow spike for each MAX+1 timer clock cycle. Setting the OCR4C equal
/// to MAX will result in a constantly high or low output".
///
/// OCR4C is TOP, which cannot be below three (section 15.12.10), so the
/// section can only mean OCR4x at BOTTOM and at TOP, as DS40002061B section
/// 16.9.3 says of the 16-bit timers. The model gives a spike of one count
/// for OCR4x at 0 and a constant output for OCR4x at TOP, as there.
#[test]
fn fast_pwm_with_ocr4x_at_bottom_spikes_and_at_top_stays() {
    let mut bench = bench();
    bench.write10(OCR4C, 9, 0).unwrap();
    bench.write10(OCR4A, 0, 0).unwrap();
    bench.write10(OCR4D, 9, 0).unwrap();
    bench.write(TCCR4C, com_d(COM_CLEAR) | TCCR4C_PWM, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_CLEAR) | TCCR4A_PWM_A, 0).unwrap();
    bench.start(1, 0);
    bench.run_to(40).unwrap();
    assert_eq!(last(&bench, OC_A, 4), [(21, High), (22, Low), (31, High), (32, Low)]);
    assert_eq!(last(&bench, OC_D, 2), [(0, Low), (11, High)]);
}

/// Section 15.8.3: in phase and frequency correct mode the counter counts
/// from BOTTOM to TOP and back, with TCNT4 "equal to TOP for one timer clock
/// cycle". OCW4x "is cleared on the Compare Match between TCNT4 and OCR4x
/// while upcounting, and set on the Compare Match while down-counting", for
/// COM4x = 2. Section 15.12.13 sets TOV4 "when zero is clocked to the
/// counter", and figure 15-14 takes the buffers then.
#[test]
fn phase_and_frequency_correct_counts_up_and_down() {
    let mut bench = bench();
    bench.write10(OCR4C, 5, 0).unwrap();
    bench.write10(OCR4A, 2, 0).unwrap();
    bench.write(TCCR4D, 0b01, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_CLEAR) | TCCR4A_PWM_A, 0).unwrap();
    bench.start(1, 0);
    let counts: Vec<u16> = (0..=12).map(|cycle| bench.read10(TCNT4, cycle)).collect();
    assert_eq!(counts, [0, 1, 2, 3, 4, 5, 4, 3, 2, 1, 0, 1, 2]);
    assert_eq!(bench.timer.raised_at[2], 10, "TOV4 as the counter reaches 0");
    // TOP is buffered too, and taken at BOTTOM.
    bench.write10(OCR4C, 4, 12).unwrap();
    bench.run_to(15).unwrap();
    assert_eq!(bench.read10(TCNT4, 15), 5, "TOP is 5 until BOTTOM");
    bench.run_to(24).unwrap();
    assert_eq!(bench.read10(TCNT4, 24), 4);
    assert_eq!(bench.read10(TCNT4, 25), 3, "TOP is 4 from BOTTOM");
    bench.run_to(30).unwrap();
    let expected = [(10, High), (14, Low), (20, High), (24, Low), (28, High)];
    assert_eq!(last(&bench, OC_A, 5), expected);
}

/// Section 15.8.3: "If the OCR4C is set equal to BOTTOM, the output will be
/// continuously low and if set equal to MAX the output will be continuously
/// high for non-inverted PWM mode." As in fast PWM, the model takes this to
/// mean OCR4x at BOTTOM and at TOP, as DS40002061B section 16.9.4 says.
#[test]
fn phase_and_frequency_correct_with_ocr4x_at_bottom_and_top_stays() {
    let mut bench = bench();
    bench.write10(OCR4C, 5, 0).unwrap();
    bench.write10(OCR4A, 0, 0).unwrap();
    bench.write10(OCR4D, 5, 0).unwrap();
    bench.write(TCCR4D, 0b01, 0).unwrap();
    bench.write(TCCR4C, com_d(COM_CLEAR) | TCCR4C_PWM, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_CLEAR) | TCCR4A_PWM_A, 0).unwrap();
    bench.start(1, 0);
    bench.run_to(40).unwrap();
    assert_eq!(last(&bench, OC_A, 1), [(0, Low)]);
    assert_eq!(last(&bench, OC_D, 2), [(0, Low), (7, High)]);
}

/// Section 15.12.2: with PWM4X set "the Dead Time Generator outputs, OC4x
/// and OC4x are inverted".
#[test]
fn pwm4x_inverts_a_pwm_output() {
    let mut bench = bench();
    bench.write10(OCR4C, 9, 0).unwrap();
    bench.write10(OCR4A, 3, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_CLEAR) | TCCR4A_PWM_A, 0).unwrap();
    bench.write(TCCR4B, TCCR4B_PWM4X | 1, 0).unwrap();
    bench.run_to(16).unwrap();
    assert_eq!(last(&bench, OC_A, 3), [(0, High), (11, Low), (15, High)]);
}

/// Table 15-18: with PWM4x clear the timer is in normal mode, whatever
/// WGM41:40. Section 15.12.5: OC4OE5:0 act in the PWM6 modes only. Section
/// 15.12.14 and table 15-13: DT4 and DTPS4 set the dead time of the PWM
/// modes. So in normal mode they are kept and do nothing.
#[test]
fn the_bits_of_the_pwm_modes_are_kept_in_normal_mode() {
    let mut bench = bench();
    bench.write(TCCR4D, 0b11, 0).unwrap();
    bench.write(TCCR4E, 0b11_1111, 0).unwrap();
    bench.write(DT4, 0xA5, 0).unwrap();
    bench.write(TCCR4B, 0b1011_0001, 0).unwrap();
    assert_eq!(bench.read(TCCR4D, 0), 0b11);
    assert_eq!(bench.read(TCCR4E, 0), 0b11_1111);
    assert_eq!(bench.read(DT4, 0), 0xA5);
    assert_eq!(bench.read(TCCR4B, 0), 0b1011_0001);
    assert_eq!(bench.read10(TCNT4, 0x100), 0, "it still restarts after OCR4C");
}

/// Section 15.3: with PLLTM1:0 other than 0 the timer counts on "an
/// asynchronous PLL clock", PCK, which table 15-14 divides as it does CK.
/// Section 6.11.6: the optimal 96 MHz divided by 1.5 gives 64 MHz, four
/// counts a cycle at 16 MHz.
#[test]
fn on_pck_the_clock_select_divides_pck() {
    let mut bench = bench();
    bench.write10(OCR4C, 0x3FF, 0).unwrap();
    let optimal = Pck { output: 96_000_000.into(), halves: 3, from: Time::ZERO };
    bench.select(TimerClock::Pll(Some(optimal)), 0).unwrap();
    bench.start(1, 0);
    assert_eq!(bench.read10(TCNT4, 10), 40);
    bench.start(0, 10);
    bench.write10(TCNT4, 0, 10).unwrap();
    bench.start(4, 10);
    assert_eq!(bench.read10(TCNT4, 30), 10, "PCK/8, a count every two cycles");
}

/// Section 15.4 sets a compare flag at the count after the match, here on
/// an edge of PCK. The CPU sees it as it sees a flag of its own clock: from
/// its edge at or after the count, at the next. At 40 MHz the sixth edge
/// of PCK is at 150 ns, between the CPU's edges 2 and 3.
#[test]
fn a_flag_raised_on_pck_is_seen_from_the_cpus_edge_after() {
    let mut bench = bench();
    bench.write10(OCR4A, 5, 0).unwrap();
    bench.write(TIMSK4, OCFA, 0).unwrap();
    bench.select(pck(40, Time::ZERO), 0).unwrap();
    bench.start(1, 0);
    assert_eq!(bench.next_wake(0), Some(4));
    assert_eq!((bench.read10(TCNT4, 2), bench.read(TIFR4, 2)), (5, 0));
    assert_eq!(bench.read(TIFR4, 3), OCFA);
    assert_eq!((bench.timer.interrupts(3), bench.timer.interrupts(4)), (0, 1 << 38));
}

/// The datasheet does not say what a change of clock does to the
/// prescaler. The model restarts it on the new clock of a stopped timer.
#[test]
fn a_stopped_timer_takes_a_new_clock_with_its_prescaler_restarted() {
    let mut bench = bench();
    bench.select(pck(64, Time::ZERO), 13).unwrap();
    bench.start(4, 13);
    assert_eq!(bench.read10(TCNT4, 14), 0);
    assert_eq!(bench.read10(TCNT4, 15), 1, "eight edges of PCK after the change");
    bench.start(0, 15);
    bench.select(TimerClock::System, 20).unwrap();
    bench.start(1, 20);
    assert_eq!(bench.read10(TCNT4, 25), 6);
}

/// Section 15.3.1 sets PLLTM up before the timer runs, and the datasheet
/// does not say what changing the clock of a running timer does.
#[test]
fn changing_the_clock_of_a_running_timer_is_unmodelled() {
    let mut bench = bench();
    bench.start(1, 0);
    let fault = PeripheralFault::Unmodelled {
        what: "changing Timer/Counter4's clock while it counts (PLLFRQ PLLTM)",
    };
    assert_eq!(bench.select(pck(64, Time::ZERO), 10), Err(fault));
    assert_eq!(bench.read10(TCNT4, 10), 10, "it counted on CK up to the change");
}

/// What the datasheet does not cover of PCK faults: a timer counting on a
/// PLL that is disabled, or before it locks (section 15.3.1 polls PLOCK
/// first), or on a PCK not faster than twice the system clock (section
/// 15.2.4).
#[test]
fn counting_on_a_pck_the_datasheet_does_not_cover_is_undefined() {
    let undefined = |what| Err(PeripheralFault::Undefined { what });
    let running_on = |timer_clock| {
        let mut bench = bench();
        bench.select(timer_clock, 0).unwrap();
        bench.start(1, 0);
        bench
    };
    let disabled =
        undefined("Timer/Counter4 counting on the PLL while it is disabled (PLLCSR PLLE)");
    assert_eq!(running_on(TimerClock::Pll(None)).run_to(1), disabled);

    let mut unlocked_bench = running_on(pck(64, Time::from_us(1)));
    let unlocked = undefined("Timer/Counter4 counting on the PLL before it locks (PLLCSR PLOCK)");
    assert_eq!(unlocked_bench.run_to(1), unlocked);
    assert_eq!(unlocked_bench.run_to(16), Ok(()), "1 µs is cycle 16 at 16 MHz");

    let slow =
        undefined("Timer/Counter4 on a PCK not faster than twice the system clock (PLLFRQ PLLTM)");
    assert_eq!(running_on(pck(32, Time::ZERO)).run_to(1), slow);
    assert_eq!(running_on(pck(40, Time::ZERO)).run_to(1), Ok(()));
}

/// Tables 15-2 and 15-6: in fast PWM COM4x = 1 clears OCW4x on a match and
/// sets it at BOTTOM, as 2 does, and connects the complementary output
/// /OC4x as well as OC4x. Section 15.5: the dead time generator makes the
/// pair from OCW4x, so with DT4 at 0 /OC4x is OC4x inverted. Tables 15-5
/// and 15-6: /OC4x is disconnected with COM4x = 2, and in normal mode.
/// Section 15.12.5: OC4OE5:0 act in PWM6 mode only, so with them clear the
/// outputs stay connected.
#[test]
fn com4x_1_in_a_pwm_mode_connects_the_complementary_output() {
    let mut bench = bench();
    bench.write10(OCR4C, 9, 0).unwrap();
    bench.write10(OCR4A, 3, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_TOGGLE) | TCCR4A_PWM_A, 0).unwrap();
    bench.start(1, 0);
    bench.run_to(16).unwrap();
    assert_eq!(last(&bench, OC_A, 3), [(0, Low), (11, High), (15, Low)]);
    assert_eq!(last(&bench, NOT_OC_A, 3), [(0, High), (11, Low), (15, High)]);
    bench.write(TCCR4A, com(A, COM_CLEAR) | TCCR4A_PWM_A, 16).unwrap();
    assert_eq!(last(&bench, NOT_OC_A, 1), [(16, Level::Floating)]);
    bench.write(TCCR4A, com(A, COM_TOGGLE), 17).unwrap();
    assert_eq!(last(&bench, NOT_OC_A, 1), [(16, Level::Floating)]);
    assert_eq!(bench.output(NOT_OC_B), [(0, Level::Floating)]);
}

/// Section 15.5 and figure 15-8: the dead time generator delays the rising
/// edge of OC4x by DT4H and that of /OC4x by DT4L, in counts of its
/// prescaler, while the falling edges follow OCW4x. Section 15.5: "The
/// Output Compare Output are delayed by one timer clock cycle at minimum
/// from the Waveform Output", the count after it, as with DT4 at 0.
#[test]
fn the_dead_time_delays_the_rising_edges_by_dt4h_and_dt4l() {
    let mut bench = bench();
    bench.write10(OCR4C, 19, 0).unwrap();
    bench.write10(OCR4A, 8, 0).unwrap();
    bench.write(DT4, 0x32, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_TOGGLE) | TCCR4A_PWM_A, 0).unwrap();
    bench.start(1, 0);
    bench.run_to(49).unwrap();
    // OCW4x is set at 20 and cleared at 29, and OC4x follows a count later.
    assert_eq!(bench.output(OC_A), [(0, Low), (24, High), (30, Low), (44, High)]);
    assert_eq!(bench.output(NOT_OC_A), [(0, High), (21, Low), (32, High), (41, Low)]);
}

/// Table 15-13: DTPS41:40 divide the dead time generator's clock by 1, 2,
/// 4 or 8.
#[test]
fn dtps4_divides_the_clock_of_the_dead_time() {
    let mut bench = bench();
    bench.write10(OCR4C, 19, 0).unwrap();
    bench.write10(OCR4A, 8, 0).unwrap();
    bench.write(DT4, 0x11, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_TOGGLE) | TCCR4A_PWM_A, 0).unwrap();
    bench.write(TCCR4B, 0b10 << 4 | 1, 0).unwrap();
    bench.run_to(49).unwrap();
    assert_eq!(bench.output(OC_A), [(0, Low), (25, High), (30, Low), (45, High)]);
    assert_eq!(bench.output(NOT_OC_A), [(0, High), (21, Low), (34, High), (41, Low)]);
}

/// Section 15.5: the dead time prescaler divides "the Timer/Counter4 clock
/// (PCK or CK)", before the timer's own prescaler, so with CS4 at 2 a dead
/// time of one is one cycle. Figure 15-9 clocks the generators with
/// clkT4, after it. The model follows the text.
#[test]
fn the_dead_time_counts_the_clock_before_the_timers_prescaler() {
    let mut bench = bench();
    bench.write10(OCR4C, 9, 0).unwrap();
    bench.write10(OCR4A, 4, 0).unwrap();
    bench.write(DT4, 0x11, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_TOGGLE) | TCCR4A_PWM_A, 0).unwrap();
    bench.start(2, 0);
    bench.run_to(36).unwrap();
    // The counts are on even cycles: OCW4x is set at 20 and cleared at 30.
    assert_eq!(bench.output(OC_A), [(0, Low), (23, High), (32, Low)]);
    assert_eq!(bench.output(NOT_OC_A), [(0, High), (22, Low), (33, High)]);
}

/// Section 15.5: the dead time counter is loaded "depending on the edge of
/// the Waveform Output (OCW4x) when the dead time insertion is started", so
/// an edge within the dead time starts it again, and a pulse shorter than
/// the dead time does not reach the output.
#[test]
fn a_pulse_shorter_than_the_dead_time_is_lost() {
    let mut bench = bench();
    bench.write10(OCR4C, 19, 0).unwrap();
    bench.write10(OCR4A, 8, 0).unwrap();
    bench.write(DT4, 0xF2, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_TOGGLE) | TCCR4A_PWM_A, 0).unwrap();
    bench.start(1, 0);
    bench.run_to(60).unwrap();
    assert_eq!(bench.output(OC_A), [(0, Low)]);
    assert_eq!(bench.output(NOT_OC_A), [(0, High), (21, Low), (32, High), (41, Low), (52, High)]);
}

/// Section 15.5: "The outputs OC4x and OC4x are inverted, if the PWM
/// Inversion Mode bit PWM4X is set. This will also cause both outputs to be
/// high during the dead time."
#[test]
fn pwm4x_inverts_both_outputs_high_in_the_dead_time() {
    let mut bench = bench();
    bench.write10(OCR4C, 19, 0).unwrap();
    bench.write10(OCR4A, 8, 0).unwrap();
    bench.write(DT4, 0x32, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_TOGGLE) | TCCR4A_PWM_A, 0).unwrap();
    bench.write(TCCR4B, TCCR4B_PWM4X | 1, 0).unwrap();
    bench.run_to(49).unwrap();
    assert_eq!(bench.output(OC_A), [(0, High), (24, Low), (30, High), (44, Low)]);
    assert_eq!(bench.output(NOT_OC_A), [(0, Low), (21, High), (32, Low), (41, High)]);
}

/// Section 15.8.4: in single-slope PWM6 mode the counter counts as in fast
/// PWM, and OCW4A makes every output. Tables 15-4 and 15-8: COM4x = 1
/// gives a unit's pins /OC4A and OC4A, with generator A's dead time, and 2
/// or 3 OC4A on both. Section 15.12.5: each output is connected while its
/// OC4OEn is set, "with an instant response", and left to the port while
/// it is clear.
#[test]
fn pwm6_drives_every_enabled_output_from_ocw4a() {
    let mut bench = bench();
    bench.write10(OCR4C, 19, 0).unwrap();
    bench.write10(OCR4A, 8, 0).unwrap();
    bench.write10(OCR4B, 3, 0).unwrap();
    bench.write(DT4, 0x32, 0).unwrap();
    bench.write(TCCR4D, TCCR4D_WGM41, 0).unwrap();
    bench.write(TCCR4E, 0b00_1111, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_TOGGLE) | com(B, COM_CLEAR) | TCCR4A_PWM_A, 0).unwrap();
    bench.start(1, 0);
    bench.run_to(49).unwrap();
    let oc4a = [(0, Low), (24, High), (30, Low), (44, High)];
    assert_eq!(bench.output(OC_A), oc4a);
    assert_eq!(bench.output(NOT_OC_A), [(0, High), (21, Low), (32, High), (41, Low)]);
    assert_eq!(bench.output(OC_B), oc4a);
    assert_eq!(bench.output(NOT_OC_B), oc4a);
    assert_eq!(bench.output(OC_D), [(0, Level::Floating)]);
    assert_eq!(bench.output(NOT_OC_D), [(0, Level::Floating)]);
    bench.write(TCCR4E, 0b00_1110, 49).unwrap();
    assert_eq!(last(&bench, NOT_OC_A, 1), [(49, Level::Floating)]);
    assert_eq!(last(&bench, OC_A, 1), [(44, High)]);
}

/// Section 15.8.4: in dual-slope PWM6 mode the counter counts as in phase
/// and frequency correct mode, and table 15-9 has OCW4A cleared on the
/// match counting up and set on the one counting down for COM4A = 2, as
/// table 15-7.
#[test]
fn dual_slope_pwm6_counts_up_and_down() {
    let mut bench = bench();
    bench.write10(OCR4C, 5, 0).unwrap();
    bench.write10(OCR4A, 2, 0).unwrap();
    bench.write(TCCR4D, TCCR4D_WGM41 | TCCR4D_WGM40, 0).unwrap();
    bench.write(TCCR4E, 0b11_0000, 0).unwrap();
    bench.write(TCCR4C, com_d(COM_SET), 0).unwrap();
    bench.write(TCCR4A, com(A, COM_CLEAR) | TCCR4A_PWM_A, 0).unwrap();
    bench.start(1, 0);
    bench.run_to(30).unwrap();
    let expected = [(10, High), (14, Low), (20, High), (24, Low), (30, High)];
    assert_eq!(last(&bench, OC_D, 5), expected);
    assert_eq!(last(&bench, NOT_OC_D, 5), expected);
    assert_eq!(bench.output(OC_A), [(0, Level::Floating)]);
}

/// Section 15.5: on PCK the dead time counts PCK's edges, of which there
/// are four a cycle at 64 MHz. An output changes at the CPU's edge at or
/// after the PCK edge it changes at, as a flag is seen.
#[test]
fn on_pck_the_dead_time_counts_pcks_edges() {
    let mut bench = bench();
    bench.select(pck(64, Time::ZERO), 0).unwrap();
    bench.write10(OCR4C, 19, 0).unwrap();
    bench.write10(OCR4A, 8, 0).unwrap();
    bench.write(DT4, 0x40, 0).unwrap();
    bench.write(TCCR4A, com(A, COM_TOGGLE) | TCCR4A_PWM_A, 0).unwrap();
    bench.start(1, 0);
    bench.run_to(12).unwrap();
    // OC4A, a count after OCW4A, rises at PCK's edges 21 and 41 and falls
    // at 30. Its pin rises four edges after it, and /OC4A's as it falls.
    assert_eq!(bench.output(OC_A), [(0, Low), (7, High), (8, Low), (12, High)]);
    assert_eq!(bench.output(NOT_OC_A), [(0, High), (6, Low), (8, High), (11, Low)]);
}
