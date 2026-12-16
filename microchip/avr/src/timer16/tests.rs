//! Timer/Counter1 at its registers and its ICP1 pin, from DS40002061B
//! chapter 16.

use microsim_core::sim::net::{Drive, DriverId, Nets};
use microsim_core::sim::{Clock, Effect, Time};

use super::*;

/// Timer/Counter1 as on the ATmega328P at 16 MHz, with a driver on ICP1
/// and a net for each compare output.
struct Bench {
    nets: Nets,
    clock: Clock,
    timer: Timer16,
    icp: DriverId,
    outputs: Vec<NetId>,
}

fn bench() -> Bench {
    bench_with(2)
}

/// A bench whose timer has `channels` compare units.
fn bench_with(channels: usize) -> Bench {
    let mut nets = Nets::new();
    let net = nets.add("PB0");
    let icp = nets.add_driver(net);
    nets.drive(icp, Drive::Low, Time::ZERO);
    let layout = Layout::as_on_the_atmega328p();
    let mut vectors = Vectors::as_on_the_atmega328p();
    if channels == 3 {
        vectors.compc = Some(20);
    }
    let outputs: Vec<NetId> = (0..channels).map(|x| nets.add(format!("OC1{x}"))).collect();
    let mut drivers = [None; 3];
    for (x, &output) in outputs.iter().enumerate() {
        drivers[x] = Some(nets.add_driver(output));
    }
    let timer = Timer16::placed(layout, vectors, channels, net, drivers);
    Bench { nets, clock: Clock::new(16_000_000), timer, icp, outputs }
}

impl Bench {
    /// Act on the timer at `cycle`, and drive the nets as it asks.
    fn at<T>(&mut self, cycle: u64, act: impl FnOnce(&mut Timer16, &mut BusCx) -> T) -> T {
        let mut effects = Vec::new();
        let mut cx = BusCx::new(cycle, &self.nets, &self.clock, &mut effects);
        let result = act(&mut self.timer, &mut cx);
        for effect in effects {
            if let Effect::Drive { driver, drive, time } = effect {
                self.nets.drive(driver, drive, time);
            }
        }
        result
    }

    fn read(&mut self, addr: u16, cycle: u64) -> u8 {
        self.at(cycle, |timer, cx| timer.read(addr, cx))
    }

    fn write(&mut self, addr: u16, value: u8, cycle: u64) -> Result<(), Fault> {
        self.at(cycle, |timer, cx| timer.write(addr, value, cx))
    }

    /// Run the timer to `cycle` as its `async` function does: catching up
    /// at each cycle it wakes for.
    fn run_to(&mut self, cycle: u64) {
        loop {
            let synced = self.timer.synced;
            let wake = self.at(synced, |timer, cx| timer.next_wake(synced, cx));
            match wake {
                Some(wake) if wake <= cycle => self.at(wake, |timer, cx| timer.catch_up(wake, cx)),
                _ => break,
            }
        }
        self.at(cycle, |timer, cx| timer.catch_up(cycle, cx));
    }

    /// The changes of compare output `x`'s net, each with the clock edge
    /// it came at.
    fn output(&self, x: usize) -> Vec<(u64, Level)> {
        let history = self.nets.history(self.outputs[x]);
        history.iter().map(|&(time, level)| (self.clock.edge_at_or_after(time), level)).collect()
    }

    /// Write a 16-bit register at `low`, the high byte first (section
    /// 16.3).
    fn write16(&mut self, low: u16, value: u16, cycle: u64) -> Result<(), Fault> {
        self.write(low + 1, (value >> 8) as u8, cycle)?;
        self.write(low, value as u8, cycle)
    }

    /// Read a 16-bit register at `low`, the low byte first (section 16.3).
    fn read16(&mut self, low: u16, cycle: u64) -> u16 {
        let low_byte = self.read(low, cycle);
        u16::from(self.read(low + 1, cycle)) << 8 | u16::from(low_byte)
    }

    /// Start the timer at `cycle` with clock select `cs` and the WGMn bits
    /// of TCCRnB in `wgm`.
    fn start(&mut self, cs: u8, wgm: u8, cycle: u64) {
        self.write(TCCR1B, wgm | cs, cycle).unwrap();
    }

    /// Change ICP1 at the clock edge `cycle`.
    fn icp(&mut self, drive: Drive, cycle: u64) {
        let time = self.clock.time_of_edge(cycle);
        self.nets.drive(self.icp, drive, time);
    }
}

const WGM12: u8 = 1 << 3;
const WGM13: u8 = 1 << 4;

/// Table 16-5: CS12:0 = 1 counts every cycle, and 2 to 5 every 8, 64, 256
/// and 1024. Section 17.2: the prescaler runs freely from reset, so that
/// the counts fall on multiples of the division.
#[test]
fn the_clock_select_divides_the_clock() {
    for (cs, division) in [(1, 1), (2, 8), (3, 64), (4, 256), (5, 1024)] {
        let mut bench = bench();
        bench.start(cs, 0, 0);
        assert_eq!(bench.read16(TCNT1L, 10 * division), 10, "CS1 = {cs}");
        assert_eq!(bench.read16(TCNT1L, 11 * division - 1), 10, "CS1 = {cs}");
    }
}

/// Section 17.2: "The number of system clock cycles from when the timer is
/// enabled to the first count occurs can be from 1 to N+1 system clock
/// cycles".
///
/// Microchip's simulator core for the ATmega168P counts N cycles after the
/// timer is enabled, each timer on its own. The model follows the
/// datasheet.
#[test]
fn the_first_prescaled_count_comes_when_the_free_running_prescaler_says() {
    let mut bench = bench();
    bench.start(2, 0, 5);
    assert_eq!(bench.read16(TCNT1L, 7), 0);
    assert_eq!(bench.read16(TCNT1L, 8), 1, "3 cycles after the start");
}

/// Table 16-5: CS12:0 = 0 is "No clock source (Timer/Counter stopped)".
/// Section 16.5: TCNT1 can be accessed all the same.
#[test]
fn a_timer_without_a_clock_source_stands_still() {
    let mut bench = bench();
    bench.write16(TCNT1L, 0x1234, 3).unwrap();
    assert_eq!(bench.read16(TCNT1L, 1000), 0x1234);
}

/// Section 16.3: "When the low byte of a 16-bit register is written by the
/// CPU, the high byte stored in the temporary register, and the low byte
/// written are both copied into the 16-bit register in the same clock
/// cycle."
#[test]
fn writing_a_high_byte_waits_for_the_low_byte() {
    let mut bench = bench();
    bench.write(TCNT1H, 0x12, 0).unwrap();
    assert_eq!(bench.read16(TCNT1L, 1), 0);
    bench.write(TCNT1H, 0x12, 2).unwrap();
    bench.write(TCNT1L, 0x34, 3).unwrap();
    assert_eq!(bench.read16(TCNT1L, 4), 0x1234);
}

/// Section 16.3: "When the low byte of a 16-bit register is read by the
/// CPU, the high byte of the 16-bit register is copied into the temporary
/// register in the same clock cycle as the low byte is read." Section 16.5:
/// an access to TCNT1H accesses TEMP. So the high byte is as it was when
/// the low byte was read.
#[test]
fn reading_the_low_byte_of_tcnt1_keeps_its_high_byte_for_later() {
    let mut bench = bench();
    bench.write16(TCNT1L, 0x01FE, 0).unwrap();
    bench.start(1, 0, 0);
    assert_eq!(bench.read(TCNT1L, 1), 0xFF);
    assert_eq!(bench.read(TCNT1H, 2), 0x01, "TCNT1 is 0x0200 by now");
    assert_eq!(bench.read(TCNT1L, 3), 0x01);
    assert_eq!(bench.read(TCNT1H, 3), 0x02);
}

/// Section 16.3: "Reading the OCR1A/B 16-bit registers does not involve
/// using the temporary register." Section 16.3.1: TEMP is shared, so the
/// high byte of one register's write serves the next.
#[test]
fn ocr1x_reads_without_temp_and_temp_is_shared() {
    let mut bench = bench();
    bench.write(OCR1AH, 0x12, 0).unwrap();
    bench.write(OCR1AL, 0x34, 0).unwrap();
    bench.write(OCR1BL, 0x56, 0).unwrap();
    assert_eq!(bench.read(OCR1BH, 0), 0x12);
    assert_eq!(bench.read(OCR1BL, 0), 0x56);
    assert_eq!(bench.read(TCNT1H, 0), 0x12, "TCNT1H reads TEMP");
    assert_eq!(bench.read(OCR1AH, 0), 0x12, "OCR1AH reads OCR1A");
    bench.write(TCNT1H, 0x77, 0).unwrap();
    assert_eq!(bench.read(OCR1AH, 0), 0x12);
}

/// Section 16.9.1: "the Timer/Counter Overflow Flag (TOV1) will be set in
/// the same timer clock cycle as the TCNT1 becomes zero."
#[test]
fn tov1_is_set_as_the_counter_wraps_to_zero() {
    let mut bench = bench();
    bench.write16(TCNT1L, 0xFFFE, 0).unwrap();
    bench.start(1, 0, 0);
    assert_eq!(bench.read(TIFR1, 1), 0);
    assert_eq!((bench.read16(TCNT1L, 2), bench.read(TIFR1, 2)), (0, TOV));
}

/// Section 16.11.9: OCF1A "is set in the timer clock cycle after the
/// counter (TCNT1) value matches the Output Compare Register A (OCR1A)".
/// Figure 16-11: so with the prescaler, a whole timer clock later.
#[test]
fn ocf1x_is_set_by_the_count_after_the_match() {
    let mut bench = bench();
    bench.write16(OCR1AL, 4, 0).unwrap();
    bench.write16(OCR1BL, 6, 0).unwrap();
    bench.start(2, 0, 0);
    assert_eq!((bench.read16(TCNT1L, 32), bench.read(TIFR1, 39)), (4, 0));
    assert_eq!(bench.read(TIFR1, 40), OCFA);
    assert_eq!(bench.read(TIFR1, 56), OCFA | OCFB);
}

/// Section 16.7.2: "All CPU writes to the TCNT1 Register will block any
/// compare match that occurs in the next timer clock cycle, even when the
/// timer is stopped."
#[test]
fn writing_tcnt1_blocks_the_next_compare_match() {
    let mut bench = bench();
    bench.write16(OCR1AL, 0x10, 0).unwrap();
    bench.write16(TCNT1L, 0x10, 0).unwrap();
    bench.start(1, 0, 5);
    assert_eq!(bench.read(TIFR1, 6), 0);
    bench.write16(TCNT1L, 0x0F, 7).unwrap();
    assert_eq!(bench.read(TIFR1, 9), OCFA, "a match a count later is not blocked");
}

/// Section 16.9.2: in CTC mode with WGM13:0 = 4, "the counter is cleared to
/// zero when the counter value (TCNT1) matches" OCR1A, and OCF1A marks it.
/// TOV1 is set only "from MAX to 0x0000".
#[test]
fn ctc_mode_4_clears_the_counter_at_ocr1a() {
    let mut bench = bench();
    bench.write16(OCR1AL, 9, 0).unwrap();
    bench.start(1, WGM12, 0);
    assert_eq!(bench.read16(TCNT1L, 9), 9);
    assert_eq!((bench.read16(TCNT1L, 10), bench.read(TIFR1, 10)), (0, OCFA));
    assert_eq!(bench.read16(TCNT1L, 25), 5);
    assert_eq!(bench.read(TIFR1, 1000) & TOV, 0);
}

/// Section 16.9.2: in CTC mode with WGM13:0 = 12 the counter is cleared at
/// ICR1. Section 16.11.9: "When the Input Capture Register (ICR1) is set by
/// the WGM13:0 to be used as the TOP value, the ICF1 Flag is set when the
/// counter reaches the TOP value." Figure 16-12 has it set with the count
/// from TOP to BOTTOM.
#[test]
fn ctc_mode_12_clears_the_counter_at_icr1_and_sets_icf1() {
    let mut bench = bench();
    bench.start(0, WGM13 | WGM12, 0);
    bench.write16(ICR1L, 9, 0).unwrap();
    bench.start(1, WGM13 | WGM12, 0);
    assert_eq!(bench.read(TIFR1, 9), 0);
    assert_eq!((bench.read16(TCNT1L, 10), bench.read(TIFR1, 10)), (0, ICF));
}

/// Section 16.9.2: "If the new value written to OCR1A or ICR1 is lower than
/// the current value of TCNT1, the counter will miss the compare match. The
/// counter will then have to count to its maximum value (0xFFFF) and wrap
/// around starting at 0x0000 before the compare match can occur." TOV1 is
/// set as it wraps.
#[test]
fn a_ctc_top_below_the_counter_is_missed_until_it_wraps() {
    let mut bench = bench();
    bench.write16(TCNT1L, 0xFFF0, 0).unwrap();
    bench.write16(OCR1AL, 0x10, 0).unwrap();
    bench.write16(OCR1BL, 0x8000, 0).unwrap();
    bench.start(1, WGM12, 0);
    assert_eq!((bench.read16(TCNT1L, 16), bench.read(TIFR1, 16)), (0, TOV));
    assert_eq!(bench.read(TIFR1, 33), TOV | OCFA);
    assert_eq!(bench.read16(TCNT1L, 33), 0);
}

/// Section 16.11.9: the flags are "cleared by writing a logic one to its
/// bit location". Bits 7, 6, 4 and 3 "will always read as zero", and so do
/// those of TIMSK1 (section 16.11.8).
#[test]
fn flags_clear_by_writing_one_and_reserved_bits_read_zero() {
    let mut bench = bench();
    bench.write16(TCNT1L, 0xFFFF, 0).unwrap();
    bench.start(1, 0, 0);
    assert_eq!(bench.read(TIFR1, 3), TOV | OCFA | OCFB);
    bench.write(TIFR1, OCFA, 4).unwrap();
    assert_eq!(bench.read(TIFR1, 4), TOV | OCFB);
    bench.write(TIMSK1, 0xFF, 4).unwrap();
    assert_eq!(bench.read(TIMSK1, 4), 0b0010_0111);
}

/// Atmel-7766J section 14.10.19: a timer with a third compare unit has
/// OCFnC, set as the others are, and OCIEnC.
#[test]
fn a_third_compare_unit_sets_ocfnc() {
    let mut bench = bench_with(3);
    bench.write16(OCR1CL, 5, 0).unwrap();
    bench.write16(OCR1AL, 0x100, 0).unwrap();
    bench.write16(OCR1BL, 0x100, 0).unwrap();
    bench.start(1, 0, 0);
    assert_eq!(bench.read(TIFR1, 6), OCFC);
    bench.write(TIMSK1, 0xFF, 6).unwrap();
    assert_eq!(bench.read(TIMSK1, 6), 0b0010_1111);
    assert_eq!(bench.timer.interrupts(7), 1 << 20);
}

/// Section 16.11.2, ICES1: "when the ICES1 bit is written to one, a rising
/// (positive) edge will trigger the capture", and with it zero a falling
/// one. "the counter value is copied into the Input Capture Register
/// (ICR1). The event will also set the Input Capture Flag (ICF1)".
///
/// Section 16.6.1 has ICP1 sampled as T1 is, which section 17.3 has
/// updating the counter 2.5 to 3.5 cycles after the pin's edge: here, at
/// the edge three after the pin's. Microchip's simulator core for the
/// ATmega168P captures a value poked into PINB a cycle later. Its pins are
/// not connected, so the poke may not go through the synchroniser as a
/// pin would. The model follows the datasheet.
#[test]
fn an_edge_on_icp1_of_the_kind_ices1_selects_captures_tcnt1() {
    let mut bench = bench();
    bench.start(1, ICES, 0);
    bench.icp(Drive::High, 100);
    assert_eq!(bench.read(TIFR1, 102), 0);
    assert_eq!(bench.read(TIFR1, 103), ICF);
    assert_eq!(bench.read16(ICR1L, 103), 103);
    bench.icp(Drive::Low, 200);
    assert_eq!(bench.read16(ICR1L, 300), 103, "a falling edge is not captured");
    bench.write(TCCR1B, 1, 300).unwrap();
    bench.icp(Drive::High, 400);
    bench.icp(Drive::Low, 500);
    assert_eq!(bench.read16(ICR1L, 600), 503);
}

/// Section 16.6.1: "the input of the noise canceler and edge detector is
/// always enabled unless the Timer/Counter is set in a Waveform Generation
/// mode that uses ICR1 to define TOP." So a stopped timer captures too.
#[test]
fn a_stopped_timer_captures_its_count() {
    let mut bench = bench();
    bench.write16(TCNT1L, 0x4242, 0).unwrap();
    bench.write(TCCR1B, ICES, 0).unwrap();
    bench.icp(Drive::High, 10);
    assert_eq!((bench.read16(ICR1L, 20), bench.read(TIFR1, 20)), (0x4242, ICF));
}

/// Section 16.11.2: "When the ICR1 is used as TOP value ... the ICP1 is
/// disconnected and consequently the Input Capture function is disabled."
#[test]
fn icp1_captures_nothing_where_icr1_is_top() {
    let mut bench = bench();
    bench.start(0, WGM13 | WGM12 | ICES, 0);
    bench.write16(ICR1L, 0x1234, 0).unwrap();
    bench.icp(Drive::High, 10);
    assert_eq!((bench.read16(ICR1L, 20), bench.read(TIFR1, 20)), (0x1234, 0));
}

/// Section 16.6: "The ICR1 Register can only be written when using a
/// Waveform Generation mode that utilizes the ICR1 Register for defining
/// the counter’s TOP value." What a write in another mode does is not
/// said, so it is a fault.
///
/// Microchip's simulator core for the ATmega168P takes the write in normal
/// mode, which the datasheet says cannot be done.
#[test]
fn writing_icr1_where_it_is_not_top_is_undefined() {
    let mut bench = bench();
    bench.write(ICR1H, 0x12, 0).unwrap();
    let what = "writing ICRn where it does not set TOP";
    assert_eq!(bench.write(ICR1L, 0x34, 0), Err(Fault::Undefined { what }));
}

/// The modes the model does not have fault: the PWM modes of table 16-4,
/// the reserved mode 13, the noise canceler of section 16.6.2 and the
/// external clock of table 16-5.
#[test]
fn what_the_model_does_not_have_faults() {
    let mut bench = bench();
    let pwm = Fault::Unmodelled { what: "the 16-bit timer's PWM modes (WGMn)" };
    for tccr1a in 1..=3 {
        assert_eq!(bench.write(TCCR1A, tccr1a, 0), Err(pwm.clone()), "WGM1 = {tccr1a}");
    }
    for tccr1b in [WGM13, WGM13 | 1] {
        assert_eq!(bench.write(TCCR1B, tccr1b, 0), Err(pwm.clone()));
    }
    assert_eq!(bench.write(TCCR1B, WGM13 | WGM12, 0), Ok(()));
    let reserved = Fault::Undefined { what: "the reserved waveform generation mode 13 (WGMn)" };
    assert_eq!(bench.write(TCCR1A, 1, 0), Err(reserved));
    assert_eq!(bench.write(TCCR1A, 2, 0), Err(pwm));
    let icnc = Fault::Unmodelled { what: "the input capture noise canceler (ICNCn)" };
    assert_eq!(bench.write(TCCR1B, 1 << 7, 0), Err(icnc));
    let external = Fault::Unmodelled { what: "the 16-bit timer's external clock on pin Tn" };
    assert_eq!(bench.write(TCCR1B, 6, 0), Err(external.clone()));
    assert_eq!(bench.write(TCCR1B, 7, 0), Err(external));
}

/// Section 16.11.3: "The FOC1A/FOC1B bits are always read as zero."
#[test]
fn the_force_output_compare_strobes_read_zero() {
    let mut bench = bench();
    bench.write(TCCR1C, 0xC0, 0).unwrap();
    assert_eq!(bench.read(TCCR1C, 1), 0);
}

// Bits of TCCR1A, section 16.11.1: COM1A and COM1B, and on the ATmega32U4
// COM1C (Atmel-7766J section 14.10.1).
const COM_TOGGLE: u8 = 0b01;
const COM_CLEAR: u8 = 0b10;
const COM_SET: u8 = 0b11;

/// TCCR1A with COMnx of unit `x` set to `com`.
fn com(x: usize, com: u8) -> u8 {
    com << (6 - 2 * x)
}

/// Section 16.8: while both COM1x bits are 0 the output is disconnected:
/// the timer leaves the pin to its port.
#[test]
fn a_disconnected_output_leaves_its_pin_alone() {
    let mut bench = bench();
    bench.write16(OCR1AL, 9, 0).unwrap();
    bench.start(1, WGM12, 0);
    bench.run_to(100);
    assert_eq!(bench.output(0), [(0, Level::Floating)]);
}

/// Table 16-1: with COM1A1:0 = 1, OC1A toggles on each compare match. The
/// timer drives it as it is connected, with OC1A at 0 as reset leaves it
/// (section 16.8). Figure 16-6 has the toggle with the count that sets
/// OCF1A, the count after the match, so that "the waveform generated will
/// have a maximum frequency of fOC1A = fclk_I/O/2 when OCR1A is set to
/// zero" (section 16.9.2).
#[test]
fn com1a_1_toggles_oc1a_with_each_compare_match() {
    let mut bench = bench();
    bench.write16(OCR1AL, 9, 0).unwrap();
    bench.write(TCCR1A, com(0, COM_TOGGLE), 0).unwrap();
    bench.start(1, WGM12, 0);
    bench.run_to(35);
    let changes = [(0, Level::Low), (10, Level::High), (20, Level::Low), (30, Level::High)];
    assert_eq!(bench.output(0), changes);
}

/// Section 16.9.2: with OCR1A at 0, OC1A toggles at half the clock. Reset
/// blocks the compare match of the first count, so the counter starts from
/// a TOP of 1 here.
#[test]
fn oc1a_toggles_at_half_the_clock_with_ocr1a_at_zero() {
    let mut bench = bench();
    bench.write16(OCR1AL, 1, 0).unwrap();
    bench.write(TCCR1A, com(0, COM_TOGGLE), 0).unwrap();
    bench.start(1, WGM12, 0);
    bench.run_to(2);
    bench.write16(OCR1AL, 0, 2).unwrap();
    bench.run_to(6);
    let cycles: Vec<_> = bench.output(0).iter().map(|&(cycle, _)| cycle).collect();
    assert_eq!(cycles, [0, 2, 3, 4, 5, 6]);
}

/// Table 16-1: COM1x1:0 = 2 clears OC1x on a compare match and 3 sets it.
/// Section 14.7.1 of Atmel-7766J: "A change of the COMnx1:0 bits state will
/// have effect at the first compare match after the bits are written."
#[test]
fn com1x_2_clears_and_3_sets_oc1x_on_a_compare_match() {
    let mut bench = bench();
    bench.write16(OCR1AL, 0x8000, 0).unwrap();
    bench.write16(OCR1BL, 9, 0).unwrap();
    bench.write(TCCR1A, com(1, COM_SET), 0).unwrap();
    bench.start(1, 0, 0);
    bench.run_to(15);
    assert_eq!(bench.output(1), [(0, Level::Low), (10, Level::High)]);
    bench.write(TCCR1A, com(1, COM_CLEAR), 15).unwrap();
    bench.write16(TCNT1L, 0, 15).unwrap();
    bench.run_to(100);
    assert_eq!(bench.output(1), [(0, Level::Low), (10, Level::High), (25, Level::Low)]);
}

/// Section 16.7.2: a TCNT1 write blocks the compare match of the next count,
/// and with it the output's change.
#[test]
fn a_blocked_compare_match_leaves_oc1x_as_it_is() {
    let mut bench = bench();
    bench.write16(OCR1AL, 9, 0).unwrap();
    bench.write(TCCR1A, com(0, COM_TOGGLE), 0).unwrap();
    bench.start(1, 0, 0);
    bench.write16(TCNT1L, 9, 5).unwrap();
    bench.run_to(100);
    assert_eq!(bench.output(0), [(0, Level::Low)]);
    bench.write16(TCNT1L, 8, 100).unwrap();
    bench.run_to(200);
    assert_eq!(bench.output(0), [(0, Level::Low), (102, Level::High)]);
}

/// Section 16.7.1: writing FOC1x changes OC1x as COM1x says, at once, but
/// "will not set the OCF1x Flag or reload/clear the timer".
#[test]
fn a_forced_compare_changes_oc1x_and_nothing_else() {
    let mut bench = bench();
    bench.write16(OCR1AL, 9, 0).unwrap();
    bench.write(TCCR1A, com(0, COM_TOGGLE) | com(1, COM_SET), 0).unwrap();
    bench.start(1, WGM12, 0);
    bench.write(TCCR1C, 0xC0, 5).unwrap();
    assert_eq!(bench.output(0), [(0, Level::Low), (5, Level::High)]);
    assert_eq!(bench.output(1), [(0, Level::Low), (5, Level::High)]);
    assert_eq!((bench.read16(TCNT1L, 8), bench.read(TIFR1, 8)), (8, 0));
}

/// Section 16.7.3: "The OCnx Register keeps its value even when changing
/// between Waveform Generation modes", and the design "allows
/// initialization of the OCnx state before the output is enabled" (section
/// 16.8). Disconnecting the output keeps OC1x, and connecting it again
/// shows it at once.
#[test]
fn oc1x_keeps_its_value_while_disconnected() {
    let mut bench = bench();
    bench.write(TCCR1A, com(0, COM_SET), 0).unwrap();
    bench.write(TCCR1C, 0x80, 0).unwrap();
    bench.write(TCCR1A, 0, 3).unwrap();
    bench.write(TCCR1A, com(0, COM_CLEAR), 6).unwrap();
    let changes = [(0, Level::High), (3, Level::Floating), (6, Level::High)];
    assert_eq!(bench.output(0), changes);
}

/// Atmel-7766J table 14-1: the third compare unit's OCnC works as the
/// others.
#[test]
fn a_third_compare_unit_drives_ocnc() {
    let mut bench = bench_with(3);
    bench.write16(OCR1CL, 4, 0).unwrap();
    bench.write(TCCR1A, com(2, COM_TOGGLE), 0).unwrap();
    bench.start(1, 0, 0);
    bench.run_to(10);
    assert_eq!(bench.output(2), [(0, Level::Low), (5, Level::High)]);
}

/// Section 16.11.8: an enabled flag requests its interrupt, and entering
/// the handler clears it (section 16.11.9). A flag raised at one edge is
/// seen from the next, as Timer/Counter0's.
#[test]
fn an_enabled_flag_requests_its_vector_until_the_handler_clears_it() {
    let mut bench = bench();
    bench.write16(TCNT1L, 0xFFFE, 0).unwrap();
    bench.write16(OCR1AL, 0x8000, 0).unwrap();
    bench.write16(OCR1BL, 0x8000, 0).unwrap();
    bench.write(TIMSK1, TOV, 0).unwrap();
    bench.start(1, 0, 0);
    let ovf = 1 << Vectors::as_on_the_atmega328p().ovf;
    assert_eq!(bench.read(TIFR1, 2), TOV);
    assert_eq!((bench.timer.interrupts(2), bench.timer.interrupts(3)), (0, ovf));
    bench.timer.acknowledge(13);
    assert_eq!((bench.read(TIFR1, 3), bench.timer.interrupts(4)), (0, 0));
}

mod at_the_pins {
    use microsim_asm::avr_asm;
    use microsim_core::peripheral::Reset;
    use microsim_core::{Fault, FindingKind};

    use super::*;
    use crate::mega::Stop;
    use crate::testing::{crystal, load_elf_for};

    /// Counts capture interrupts in r20, with ICR1 in r22:r21, and Timer/
    /// Counter1 at clk/1 capturing rising edges.
    const CAPTURES: &[u8] = avr_asm!(
        mcu = "atmega328p",
        "
            jmp main
            .org TIMER1_CAPT_vect_num * 4
            rjmp capt
            .org _VECTORS_SIZE, 0xff
        capt:
            inc r20
            lds r21, ICR1L
            lds r22, ICR1H
            reti
        main:
            ldi r16, (1 << ICES1) | (1 << CS10)
            sts TCCR1B, r16
            ldi r16, 1 << ICIE1
            sts TIMSK1, r16
            sei
        done:
            rjmp done
        "
    );

    /// DS40002061B section 16.6: "If enabled (ICIE1 = 1), the Input Capture
    /// Flag generates an Input Capture interrupt", which is vector 11 of
    /// table 12-6. The handler reads the count at the edge, 2.5 to 3.5
    /// cycles after it (section 17.3).
    #[test]
    fn a_rising_edge_on_pb0_runs_the_capture_handler() {
        let mut mcu = load_elf_for(crystal(16_000_000), CAPTURES);
        let pb0 = mcu.pin("PB0").unwrap();
        let button = mcu.nets_mut().add_driver(pb0);
        mcu.drive(button, Drive::Low);
        mcu.schedule_drive(button, Drive::High, mcu.time_of_cycle(100));
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20], 1);
        // The JMP takes cycles 0 to 2, the LDI cycle 3 and the STS to TCCR1B
        // cycles 4 and 5, so the timer counts from cycle 6. The capture is 3
        // cycles after the edge.
        assert_eq!(u16::from(mcu.cpu.r[22]) << 8 | u16::from(mcu.cpu.r[21]), 103 - 6);
    }

    /// DS40002061B section 11.1: "During reset, all I/O Registers are set to
    /// their initial values". The edge detector runs only while the chip
    /// does, so a pin that a reset lets go of starts no capture.
    #[test]
    fn a_reset_that_lets_icp1_go_captures_nothing() {
        let program = avr_asm!(
            mcu = "atmega328p",
            "
                in r17, MCUSR
                sbrc r17, EXTRF
                rjmp again
                sbi DDRB, 0
                sbi PORTB, 0
            first:
                rjmp first
            again:
                in r20, TIFR1
            done:
                rjmp done
            "
        );
        let mut mcu = load_elf_for(crystal(16_000_000), program);
        let pb0 = mcu.pin("PB0").unwrap();
        let pull_down = mcu.nets_mut().add_driver(pb0);
        mcu.drive(pull_down, Drive::PullDown);
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.reset(Reset::External), Ok(()));
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20], 0);
    }

    /// A floating ICP1 while the capture interrupt is enabled is a finding:
    /// it reads as noise on hardware.
    #[test]
    fn a_floating_icp1_with_its_interrupt_enabled_is_a_finding() {
        let mut mcu = load_elf_for(crystal(16_000_000), CAPTURES);
        let pb0 = mcu.pin("PB0").unwrap();
        let button = mcu.nets_mut().add_driver(pb0);
        mcu.drive(button, Drive::Low);
        mcu.schedule_drive(button, Drive::HighZ, mcu.time_of_cycle(100));
        let Err(Fault::Finding { kind, net, by, .. }) = mcu.run(1000) else { panic!("no finding") };
        let finding = (kind, net.as_deref(), by);
        assert_eq!(finding, (FindingKind::FloatingInput, Some("PB0"), "an input capture"));
    }

    /// The changes of a pin from `from` on, in cycles.
    fn changes(mcu: &crate::atmega328p::Standalone, pin: &str, from: u64) -> Vec<(u64, Level)> {
        let net = mcu.pin(pin).unwrap();
        let history = mcu.nets().history(net);
        let cycle = |time| (0..).find(|&cycle| mcu.time_of_cycle(cycle) >= time).unwrap();
        history
            .iter()
            .map(|&(time, level)| (cycle(time), level))
            .filter(|&(c, _)| c >= from)
            .collect()
    }

    /// DS40002061B section 16.9.2: in CTC mode with COM1A1:0 = 1, OC1A on
    /// PB1 toggles at fOC1A = fclk_I/O / (2 N (1 + OCR1A)), once it is an
    /// output (DDR_OC1A = 1).
    #[test]
    fn oc1a_toggles_pb1_at_the_frequency_ocr1a_sets() {
        let program = avr_asm!(
            mcu = "atmega328p",
            "
                ldi r16, 0
                sts OCR1AH, r16
                ldi r16, 4
                sts OCR1AL, r16
                ldi r16, 1 << COM1A0
                sts TCCR1A, r16
                ldi r16, (1 << WGM12) | (1 << CS11)
                sts TCCR1B, r16         ; CTC at clk/8
                sbi DDRB, 1
            done:
                rjmp done
            "
        );
        let mut mcu = load_elf_for(crystal(16_000_000), program);
        assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
        let changes = changes(&mcu, "PB1", 0);
        assert!(changes.len() > 10, "{changes:?}");
        // From the first toggle on, after the pin became an output, half a
        // period apart: N (1 + OCR1A) = 8 * 5 cycles.
        for pair in changes[2..].windows(2) {
            assert_eq!((pair[1].0 - pair[0].0, pair[0].1 != pair[1].1), (40, true));
        }
    }

    /// DS40002061B section 16.7.3: "The setup of the OC1x should be performed
    /// before setting the Data Direction Register for the port pin to
    /// output. The easiest way of setting the OC1x value is to use the Force
    /// Output Compare (FOC1x) strobe bits in Normal mode." Until DDRB2 is
    /// set, PB2 is a plain input.
    #[test]
    fn a_forced_oc1b_shows_on_pb2_once_it_is_an_output() {
        let program = avr_asm!(
            mcu = "atmega328p",
            "
                ldi r16, (1 << COM1B1) | (1 << COM1B0)
                sts TCCR1A, r16
                ldi r16, 1 << FOC1B
                sts TCCR1C, r16
                nop
                nop
                sbi DDRB, 2
            done:
                rjmp done
            "
        );
        let mut mcu = load_elf_for(crystal(16_000_000), program);
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        // The SBI starts at cycle 8. Until then the pin is not driven.
        let changes = changes(&mcu, "PB2", 1);
        assert!(matches!(changes[..], [(cycle, Level::High)] if cycle > 8), "{changes:?}");
    }
}
