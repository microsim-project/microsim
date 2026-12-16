//! Timer/Counter4 at its registers, from Atmel-7766J chapter 15.

use microsim_core::sim::Time;
use microsim_core::sim::net::Nets;

use super::*;
use crate::pll::Pck;

/// Timer/Counter4 as on the ATmega32U4 at 16 MHz, with what the chip's
/// peripherals share.
struct Bench {
    nets: Nets,
    clock: Clock,
    shared: Shared,
    timer: Timer10,
}

fn bench() -> Bench {
    let timer = Timer10::placed(Layout::as_on_the_atmega328p(), Vectors::as_on_the_atmega32u4());
    let (nets, clock, shared) = (Nets::new(), Clock::new(16_000_000), Shared::default());
    Bench { nets, clock, shared, timer }
}

/// PCK at `mhz` MHz, running from `from`.
fn pck(mhz: u64, from: Time) -> TimerClock {
    TimerClock::Pll(Some(Pck { numerator: mhz * 1_000_000, denominator: 1, from }))
}

impl Bench {
    /// Act on the timer at `cycle`.
    fn at<T>(&mut self, cycle: u64, act: impl FnOnce(&mut Timer10, &mut BusCx) -> T) -> T {
        let mut effects = Vec::new();
        let mut cx =
            BusCx::new(cycle, &self.nets, &self.clock, &mut effects).with_shared(&mut self.shared);
        act(&mut self.timer, &mut cx)
    }

    /// Have the PLL select `timer_clock` at `cycle`, and poll the timer as
    /// the chip does when what the peripherals share changes.
    fn select(&mut self, timer_clock: TimerClock, cycle: u64) -> Result<(), Fault> {
        self.shared.timer_clock = timer_clock;
        self.at(cycle, |timer, cx| timer.catch_up(cycle, cx))
    }

    fn read(&mut self, addr: u16, cycle: u64) -> u8 {
        self.at(cycle, |timer, cx| timer.read(addr, cx)).unwrap()
    }

    fn write(&mut self, addr: u16, value: u8, cycle: u64) -> Result<(), Fault> {
        self.at(cycle, |timer, cx| timer.write(addr, value, cx))
    }

    /// Write a 10-bit register, its high bits to TC4H first (section 15.11).
    fn write10(&mut self, addr: u16, value: u16, cycle: u64) -> Result<(), Fault> {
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

    /// Run the timer to `cycle` as its `async` function does: catching up
    /// at each cycle it wakes for.
    fn run_to(&mut self, cycle: u64) -> Result<(), Fault> {
        loop {
            let synced = self.timer.synced;
            match self.timer.next_wake(synced, &self.clock) {
                Some(wake) if wake <= cycle => {
                    self.at(wake, |timer, cx| timer.catch_up(wake, cx))?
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
    let enhanced = Fault::Unmodelled { what: "Timer/Counter4's enhanced mode (TC4H TC410)" };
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
    let wrapped =
        Fault::Undefined { what: "Timer/Counter4's counter wrapping from MAX past TOP (OCR4C)" };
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
    assert_eq!(bench.timer.next_wake(0, &bench.clock), Some(4), "OCF4A, raised at 3, is seen at 4");
    assert_eq!(bench.read(TIFR4, 3), OCFA);
    assert_eq!((bench.timer.interrupts(3), bench.timer.interrupts(4)), (0, 1 << 38));
    bench.timer.acknowledge(38);
    assert_eq!((bench.read(TIFR4, 4), bench.timer.interrupts(5)), (0, 0));
    assert_eq!(bench.timer.next_wake(4, &bench.clock), Some(257), "TOV4, raised at 256");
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

/// What the model does not have faults, naming its register: the PWM
/// modes (table 15-18), the compare outputs (section 15.6), the fault
/// protection unit (section 15.10), and the update lock and enhanced mode
/// (section 15.12.5).
#[test]
fn what_the_model_does_not_have_faults() {
    let mut bench = bench();
    let fault = |what| Err(Fault::Unmodelled { what });
    let pwm_ab = fault("Timer/Counter4's PWM modes (TCCR4A PWM4A, PWM4B)");
    let com_ab = fault("Timer/Counter4's compare outputs (TCCR4A COM4A, COM4B)");
    for value in [0b01, 0b10] {
        assert_eq!(bench.write(TCCR4A, value, 0), pwm_ab);
    }
    for value in [0x10, 0x20, 0x40, 0x80] {
        assert_eq!(bench.write(TCCR4A, value, 0), com_ab);
    }
    let pwm_d = fault("Timer/Counter4's PWM modes (TCCR4C PWM4D)");
    assert_eq!(bench.write(TCCR4C, 1, 0), pwm_d);
    let com_c = fault("Timer/Counter4's compare outputs (TCCR4C COM4A, COM4B, COM4D)");
    for bit in 2..8 {
        assert_eq!(bench.write(TCCR4C, 1 << bit, 0), com_c);
    }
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
    let optimal = Pck { numerator: 2 * 96_000_000, denominator: 3, from: Time::ZERO };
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
    assert_eq!(bench.timer.next_wake(0, &bench.clock), Some(4));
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
    let fault = Fault::Unmodelled {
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
    let undefined = |what| Err(Fault::Undefined { what });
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
