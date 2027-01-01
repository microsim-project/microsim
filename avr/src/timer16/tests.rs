//! Timer/Counter1 at its registers and its ICP1 pin, from DS40002061B
//! chapter 16.

use microsim_core::FindingKind;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId, Threshold, Thresholds};
use microsim_core::sim::{Clock, Effect, Sim, Time};

use super::*;

mod clock;

/// Timer/Counter1 as on the ATmega328P at 16 MHz, with a driver on ICP1
/// and on T1, and a net for each compare output.
struct Bench {
    sim: Sim,
    clock: Clock,
    timer: Timer16,
    icp: DriverId,
    t1: DriverId,
    outputs: Vec<NetId>,
    /// What the timer reported.
    findings: Vec<Finding<()>>,
}

fn bench() -> Bench {
    bench_with(2)
}

/// A bench whose timer has `channels` compare units.
fn bench_with(channels: usize) -> Bench {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let u1 = sim.component_add("U1", Some("ATmega328P-AU"));
    sim.rails_set(u1, rails);
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let nets = sim.nets_mut();
    let net = nets.add("PB0");
    let icp = nets.driver_add(net, bench, Electrical::PLACEHOLDER);
    nets.drive(icp, Drive::Low, Time::ZERO);
    let cmos = Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.6) };
    let input = nets.input_add(net, rails, cmos.always().to_vec(), Time::ZERO);
    let t1_net = nets.add("PD5");
    let t1 = nets.driver_add(t1_net, bench, Electrical::PLACEHOLDER);
    nets.drive(t1, Drive::Low, Time::ZERO);
    let t1_input = nets.input_add(t1_net, rails, cmos.always().to_vec(), Time::ZERO);
    let layout = Layout::as_on_the_atmega328p();
    let mut vectors = Vectors::as_on_the_atmega328p();
    if channels == 3 {
        vectors.compc = Some(20);
    }
    let outputs: Vec<NetId> = (0..channels).map(|x| nets.add(format!("OC1{x}"))).collect();
    let mut drivers = [None; 3];
    for (x, &output) in outputs.iter().enumerate() {
        drivers[x] = Some(nets.driver_add(output, u1, Electrical::PLACEHOLDER));
    }
    let timer = Timer16::placed(
        layout,
        vectors,
        channels,
        Pins { icp: input, tn: Some(t1_input), outputs: drivers },
    );
    let clock = Clock::new(16_000_000);
    Bench { sim, clock, timer, icp, t1, outputs, findings: Vec::new() }
}

impl Bench {
    /// Act on the timer at `cycle`, and drive the nets as it asks.
    fn at<T>(&mut self, cycle: u64, act: impl FnOnce(&mut Timer16, &mut BusCx) -> T) -> T {
        let mut effects = Vec::new();
        let mut cx = BusCx::new(cycle, self.sim.nets(), &self.clock, &mut effects);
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

    /// Run the timer to `cycle` as its `async` function does: catching up
    /// at each cycle it wakes for.
    fn run_to(&mut self, cycle: u64) {
        loop {
            let synced = self.timer.base.synced;
            let wake = self.at(synced, |timer, cx| timer.next_wake(synced, cx));
            match wake {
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

    /// Write a 16-bit register at `low`, the high byte first (section
    /// 16.3).
    fn write16(&mut self, low: u16, value: u16, cycle: u64) -> Result<(), PeripheralFault> {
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
        self.sim.nets_mut().drive(self.icp, drive, time);
    }

    /// Change T1 at `time`.
    fn t1(&mut self, drive: Drive, time: Time) {
        self.sim.nets_mut().drive(self.t1, drive, time);
    }

    /// The kinds of what the timer reported.
    fn finding_kinds(&self) -> Vec<FindingKind> {
        self.findings.iter().map(|finding| finding.kind).collect()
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
/// updating the counter 2.5 to 3.5 cycles after the pin's edge. An ATmega2560
/// on an Elegoo Mega 2560 board (`tests/firmware/analog-edges.c`) captures two
/// cycles sooner than that, at the edge after the pin's, whose synchroniser
/// sample sees it: ICR1 gets the count of the first cycle in which PINx would
/// read the pin changed. Microchip's simulator core for the ATmega168P too
/// raises ICF1 a cycle after a value poked into PINB, though its pins are not
/// connected, so the poke may not go through the synchroniser as a pin would.
#[test]
fn an_edge_on_icp1_of_the_kind_ices1_selects_captures_tcnt1() {
    let mut bench = bench();
    bench.start(1, ICES, 0);
    bench.icp(Drive::High, 100);
    assert_eq!(bench.read(TIFR1, 100), 0);
    assert_eq!(bench.read(TIFR1, 101), ICF);
    assert_eq!(bench.read16(ICR1L, 101), 101);
    bench.icp(Drive::Low, 200);
    assert_eq!(bench.read16(ICR1L, 300), 101, "a falling edge is not captured");
    bench.write(TCCR1B, 1, 300).unwrap();
    bench.icp(Drive::High, 400);
    bench.icp(Drive::Low, 500);
    assert_eq!(bench.read16(ICR1L, 600), 501);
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
    assert_eq!(bench.write(ICR1L, 0x34, 0), Err(PeripheralFault::Undefined { what }));
}

/// What the model does not have faults: the noise canceler of section
/// 16.6.2. The reserved mode 13 of table 16-4 is undefined.
#[test]
fn what_the_model_does_not_have_faults() {
    let mut bench = bench();
    assert_eq!(bench.write(TCCR1B, WGM13 | WGM12, 0), Ok(()));
    let reserved =
        PeripheralFault::Undefined { what: "the reserved waveform generation mode 13 (WGMn)" };
    assert_eq!(bench.write(TCCR1A, 1, 0), Err(reserved));
    bench.write(TCCR1B, 0, 0).unwrap();
    let icnc = PeripheralFault::Unmodelled { what: "the input capture noise canceler (ICNCn)" };
    assert_eq!(bench.write(TCCR1B, 1 << 7, 0), Err(icnc));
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

impl Bench {
    /// Select waveform generation mode `wgm` at `cycle`, with the COM1x bits
    /// `com` and clock select `cs`.
    fn mode(&mut self, wgm: u8, com: u8, cs: u8, cycle: u64) {
        self.write(TCCR1A, com | wgm & 0b11, cycle).unwrap();
        self.write(TCCR1B, (wgm >> 2) << 3 | cs, cycle).unwrap();
    }

    /// Select mode `wgm`, which takes TOP from ICR1, with the timer stopped,
    /// and set ICR1 to `top`.
    fn icr_top(&mut self, wgm: u8, top: u16) {
        self.mode(wgm, 0, 0, 0);
        self.write16(ICR1L, top, 0).unwrap();
    }

    /// TCNT1 at each cycle from `from` to `to`.
    fn counts(&mut self, from: u64, to: u64) -> Vec<u16> {
        (from..=to).map(|cycle| self.read16(TCNT1L, cycle)).collect()
    }
}

/// Section 16.9.3: in fast PWM mode "the counter is incremented until the
/// counter value matches" TOP, and "is then cleared at the following timer
/// clock cycle". Table 16-4 and figure 16-12 have TOV1 set and, where ICR1
/// is TOP, ICF1 too, with that count.
#[test]
fn fast_pwm_counts_to_top_and_sets_tov1_and_icf1_there() {
    let started = || {
        let mut bench = bench();
        bench.write16(OCR1AL, 0x8000, 0).unwrap();
        bench.write16(OCR1BL, 0x8000, 0).unwrap();
        bench.icr_top(14, 4);
        bench.mode(14, 0, 1, 0);
        bench
    };
    let (mut bench, mut flags) = (started(), started());
    assert_eq!(bench.counts(1, 10), [1, 2, 3, 4, 0, 1, 2, 3, 4, 0]);
    assert_eq!(flags.read(TIFR1, 4), 0);
    assert_eq!(flags.read(TIFR1, 5), TOV | ICF);
}

/// Section 16.9.3: "the OC1A or ICF1 Flag is set at the same timer clock
/// cycle as TOV1 is set when either OCR1A or ICR1 is used for defining the
/// TOP value."
#[test]
fn fast_pwm_with_top_from_ocr1a_sets_ocf1a_with_tov1() {
    let mut bench = bench();
    bench.write16(OCR1AL, 4, 0).unwrap();
    bench.write16(OCR1BL, 0x8000, 0).unwrap();
    bench.mode(15, 0, 1, 0);
    assert_eq!(bench.read(TIFR1, 4), 0);
    assert_eq!(bench.read(TIFR1, 5), TOV | OCFA);
}

/// Table 16-4: modes 5, 6 and 7 are fast PWM with TOP at 0x00FF, 0x01FF and
/// 0x03FF, and modes 1, 2 and 3 phase correct with the same TOPs.
#[test]
fn the_fixed_top_modes_count_to_8_9_and_10_bits() {
    for (fast, correct, top) in [(5, 1, 0x00FF), (6, 2, 0x01FF), (7, 3, 0x03FF)] {
        let mut single = bench();
        single.write16(TCNT1L, top - 1, 0).unwrap();
        single.mode(fast, 0, 1, 0);
        assert_eq!(single.counts(1, 3), [top, 0, 1], "mode {fast}");
        let mut dual = bench();
        dual.write16(TCNT1L, top - 1, 0).unwrap();
        dual.mode(correct, 0, 1, 0);
        assert_eq!(dual.counts(1, 3), [top, top - 1, top - 2], "mode {correct}");
    }
}

/// Section 16.9.3: "when using fixed TOP values the unused bits are masked
/// to zero when any of the OCR1x Registers are written."
#[test]
fn ocr1x_writes_are_masked_to_a_fixed_top() {
    for (wgm, masked) in [(5, 0x0034), (6, 0x0034), (7, 0x0234), (1, 0x0034), (3, 0x0234)] {
        let mut bench = bench();
        bench.mode(wgm, 0, 0, 0);
        bench.write16(OCR1BL, 0x1234, 0).unwrap();
        assert_eq!(bench.read16(OCR1BL, 1), masked, "mode {wgm}");
    }
}

/// Section 16.9.3: in non-inverting fast PWM mode "the Output Compare
/// (OC1x) is cleared on the compare match between TCNT1 and OCR1x, and set
/// at BOTTOM. In inverting Compare Output mode output is set on compare
/// match and cleared at BOTTOM" (table 16-2). The output changes with the
/// count that sets the flag.
#[test]
fn fast_pwm_clears_or_sets_oc1x_on_a_match_and_the_other_at_bottom() {
    let mut bench = bench();
    bench.write16(OCR1AL, 3, 0).unwrap();
    bench.write16(OCR1BL, 3, 0).unwrap();
    bench.icr_top(14, 9);
    bench.mode(14, com(0, COM_CLEAR) | com(1, COM_SET), 1, 0);
    bench.run_to(25);
    let low = |cycle| (cycle, Level::Low);
    let high = |cycle| (cycle, Level::High);
    assert_eq!(bench.output(0), [low(0), high(10), low(14), high(20), low(24)]);
    assert_eq!(bench.output(1), [low(0), high(4), low(10), high(14), low(20), high(24)]);
}

/// Section 16.9.3: "If the OCR1x is set equal to BOTTOM (0x0000) the output
/// will be a narrow spike for each TOP+1 timer clock cycle. Setting the
/// OCR1x equal to TOP will result in a constant high or low output". Table
/// 16-2, note 1: with OCR1x at TOP "the compare match is ignored, but the
/// set or clear is done at BOTTOM".
#[test]
fn fast_pwm_with_ocr1x_at_bottom_spikes_and_at_top_stays() {
    let mut bench = bench();
    bench.write16(OCR1AL, 0, 0).unwrap();
    bench.write16(OCR1BL, 9, 0).unwrap();
    bench.icr_top(14, 9);
    bench.mode(14, com(0, COM_CLEAR) | com(1, COM_CLEAR), 1, 0);
    bench.run_to(45);
    let low = |cycle| (cycle, Level::Low);
    let high = |cycle| (cycle, Level::High);
    let spikes =
        [low(0), high(10), low(11), high(20), low(21), high(30), low(31), high(40), low(41)];
    assert_eq!(bench.output(0), spikes);
    assert_eq!(bench.output(1), [low(0), high(10)]);
}

/// Section 16.7: in PWM modes a write to OCR1x goes to its buffer, which
/// reads back, and table 16-4 has fast PWM update OCR1x at BOTTOM: with the
/// count that clears the counter from TOP (figure 16-12).
#[test]
fn fast_pwm_takes_a_new_ocr1x_at_bottom() {
    let mut bench = bench();
    bench.write16(OCR1AL, 3, 0).unwrap();
    bench.icr_top(14, 9);
    bench.mode(14, com(0, COM_CLEAR), 1, 0);
    bench.run_to(21);
    bench.write16(OCR1AL, 7, 21).unwrap();
    assert_eq!(bench.read16(OCR1AL, 21), 7);
    bench.run_to(39);
    let low = |cycle| (cycle, Level::Low);
    let high = |cycle| (cycle, Level::High);
    let changes = [low(0), high(10), low(14), high(20), low(24), high(30), low(38)];
    assert_eq!(bench.output(0), changes);
}

/// Section 16.9.4: in phase correct PWM mode "the counter counts repeatedly
/// from BOTTOM (0x0000) to TOP and then from TOP to BOTTOM", and "will be
/// equal to TOP for one timer clock cycle". "The Timer/Counter Overflow Flag
/// (TOV1) is set each time the counter reaches BOTTOM", and ICF1, where
/// ICR1 is TOP, at TOP. Figure 16-12 has them with the count that leaves
/// the value.
///
/// Microchip's simulator core sets TOV1 with the first count from 0 as the
/// timer starts too. The datasheet does not say: the model follows the
/// core.
#[test]
fn phase_correct_counts_up_and_down_and_sets_tov1_at_bottom() {
    let started = || {
        let mut bench = bench();
        bench.write16(OCR1AL, 0x8000, 0).unwrap();
        bench.write16(OCR1BL, 0x8000, 0).unwrap();
        bench.icr_top(10, 8);
        bench.mode(10, 0, 1, 0);
        bench
    };
    let (mut bench, mut flags) = (started(), started());
    assert_eq!(bench.counts(1, 18), [1, 2, 3, 4, 5, 6, 7, 8, 7, 6, 5, 4, 3, 2, 1, 0, 1, 2]);
    assert_eq!(flags.read(TIFR1, 1), TOV);
    flags.write(TIFR1, TOV, 1).unwrap();
    assert_eq!((flags.read(TIFR1, 8), flags.read(TIFR1, 9)), (0, ICF));
    assert_eq!((flags.read(TIFR1, 16), flags.read(TIFR1, 17)), (ICF, ICF | TOV));
}

/// Section 16.9.4: in phase correct mode with COM1x = 2, OC1x "is cleared
/// on the compare match between TCNT1 and OCR1x while upcounting, and set
/// on the compare match while downcounting", and inverted with COM1x = 3
/// (table 16-3).
#[test]
fn phase_correct_clears_on_a_match_counting_up_and_sets_counting_down() {
    let mut bench = bench();
    bench.write16(OCR1AL, 3, 0).unwrap();
    bench.write16(OCR1BL, 3, 0).unwrap();
    bench.icr_top(10, 8);
    bench.mode(10, com(0, COM_CLEAR) | com(1, COM_SET), 1, 0);
    bench.run_to(30);
    let low = |cycle| (cycle, Level::Low);
    let high = |cycle| (cycle, Level::High);
    assert_eq!(bench.output(0), [low(0), high(14), low(20), high(30)]);
    assert_eq!(bench.output(1), [low(0), high(4), low(14), high(20), low(30)]);
}

/// Section 16.9.4: "If the OCR1x is set equal to BOTTOM the output will be
/// continuously low and if set equal to TOP the output will be
/// continuously high for non-inverted PWM mode."
#[test]
fn phase_correct_with_ocr1x_at_bottom_stays_low_and_at_top_stays_high() {
    let mut bench = bench();
    // OC1A high to start with, set by a forced compare in normal mode.
    bench.write(TCCR1A, com(0, COM_SET), 0).unwrap();
    bench.write(TCCR1C, 0x80, 0).unwrap();
    bench.write16(OCR1AL, 0, 0).unwrap();
    bench.write16(OCR1BL, 8, 0).unwrap();
    bench.icr_top(10, 8);
    bench.mode(10, com(0, COM_CLEAR) | com(1, COM_CLEAR), 1, 0);
    bench.run_to(100);
    assert_eq!(bench.output(0), [(0, Level::High), (17, Level::Low)]);
    assert_eq!(bench.output(1), [(0, Level::Low), (9, Level::High)]);
}

/// Table 16-4: phase correct PWM mode updates OCR1x at TOP, and phase and
/// frequency correct PWM mode at BOTTOM. Section 16.9.5: "the OCR1x
/// Registers are updated with the double buffer value (at BOTTOM)".
#[test]
fn phase_correct_takes_a_new_ocr1x_at_top_and_frequency_correct_at_bottom() {
    for (wgm, changes) in [(10, [14, 20, 28]), (8, [14, 22, 28])] {
        let mut bench = bench();
        bench.write16(OCR1AL, 3, 0).unwrap();
        bench.icr_top(wgm, 8);
        bench.mode(wgm, com(0, COM_CLEAR), 1, 0);
        bench.write16(OCR1AL, 5, 10).unwrap();
        bench.run_to(30);
        let [high, low, high_again] = changes;
        let expected =
            [(0, Level::Low), (high, Level::High), (low, Level::Low), (high_again, Level::High)];
        assert_eq!(bench.output(0), expected, "mode {wgm}");
    }
}

/// Tables 16-2 and 16-3: in a PWM mode COM1x = 1 toggles OC1A on a compare
/// match where TOP is OCR1A or ICR1 in fast PWM mode (14 and 15), and OCR1A
/// in the dual-slope modes (9 and 11). Elsewhere, and always for OC1B, it
/// leaves the pin to the port.
#[test]
fn in_pwm_modes_com1x_1_toggles_oc1a_only_where_the_tables_say() {
    let mut bench = bench();
    bench.write16(OCR1AL, 3, 0).unwrap();
    bench.write16(OCR1BL, 3, 0).unwrap();
    bench.icr_top(14, 9);
    bench.mode(14, com(0, COM_TOGGLE) | com(1, COM_TOGGLE), 1, 0);
    bench.run_to(25);
    let changes = [(0, Level::Low), (4, Level::High), (14, Level::Low), (24, Level::High)];
    assert_eq!(bench.output(0), changes);
    assert_eq!(bench.output(1), [(0, Level::Floating)]);
    for wgm in [1, 2, 3, 5, 6, 7, 8, 10] {
        let mut other = self::bench();
        if matches!(wgm, 8 | 10) {
            other.icr_top(wgm, 100);
        }
        other.mode(wgm, com(0, COM_TOGGLE), 1, 0);
        other.run_to(2000);
        assert_eq!(other.output(0), [(0, Level::Floating)], "mode {wgm}");
    }
}

/// Section 16.11.3: "The FOC1A/FOC1B bits are only active when the WGM13:0
/// bits specifies a non-PWM mode."
#[test]
fn a_forced_compare_does_nothing_in_a_pwm_mode() {
    let mut bench = bench();
    bench.icr_top(14, 9);
    bench.mode(14, com(0, COM_SET), 0, 0);
    bench.write(TCCR1C, 0x80, 5).unwrap();
    assert_eq!(bench.output(0), [(0, Level::Low)]);
}

/// Section 16.6: ICR1 can be written in the modes where it sets TOP, which
/// table 16-4 has as 8, 10, 12 and 14, and there the input capture is off
/// (section 16.11.2).
#[test]
fn icr1_is_written_in_the_modes_where_it_is_top() {
    for wgm in 0..16 {
        let mut bench = bench();
        if wgm == 13 {
            continue;
        }
        bench.mode(wgm, 0, 0, 0);
        bench.write(ICR1H, 0, 0).unwrap();
        let written = bench.write(ICR1L, 0x40, 0).is_ok();
        assert_eq!(written, matches!(wgm, 8 | 10 | 12 | 14), "mode {wgm}");
    }
}

/// Section 16.9.3: if ICR1 "is changed to a low value when the counter is
/// running", the counter "will miss the compare match at the TOP value"
/// and "have to count to the MAX value (0xFFFF) and wrap around starting at
/// 0x0000". What the flags and the outputs do at that wrap is not said, so
/// it is a fault.
#[test]
fn a_pwm_counter_wrapping_past_top_is_undefined() {
    let mut bench = bench();
    bench.icr_top(14, 9);
    bench.write16(TCNT1L, 0xFFFE, 0).unwrap();
    bench.mode(14, 0, 1, 0);
    let what = "a timer's PWM counter wrapping from MAX past TOP";
    let caught = bench.at(5, |timer, cx| timer.catch_up(5, cx));
    assert_eq!(caught, Err(PeripheralFault::Undefined { what }));
}

/// Sections 16.9.4 and 16.9.5: the dual-slope modes take a TOP of 0x0003 at
/// least. With OCR1A written in a PWM mode it waits in its buffer, so that
/// TOP is still 0 as the counter starts at BOTTOM: that is a fault.
///
/// Microchip's simulator core stays at 0 for a count there, taking the
/// buffered OCR1A.
#[test]
fn a_dual_slope_counter_with_top_at_bottom_is_undefined() {
    let mut bench = bench();
    bench.mode(3, 0, 0, 0);
    bench.write16(OCR1AL, 0x11, 0).unwrap();
    bench.mode(11, 0, 1, 0);
    let what = "a timer counting up and down with TOP at 0";
    let caught = bench.at(1, |timer, cx| timer.catch_up(1, cx));
    assert_eq!(caught, Err(PeripheralFault::Undefined { what }));
}

mod at_the_pins {
    use microsim_asm::avr_asm;
    use microsim_core::peripheral::Reset;
    use microsim_core::{ComponentFault, Fault, FindingKind};

    use super::*;
    use crate::chip::Stop;
    use crate::testing::{crystal, elf_load_for, part_on};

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
    /// table 12-6. The handler reads the count at the edge after the pin's,
    /// as on an ATmega2560 on an Elegoo Mega 2560 board
    /// (`tests/firmware/analog-edges.c`).
    #[test]
    fn a_rising_edge_on_pb0_runs_the_capture_handler() {
        let mut mcu = elf_load_for(crystal(16_000_000), CAPTURES);
        let pb0 = mcu.pad("PB0").unwrap();
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let button = mcu.nets_mut().driver_add(pb0, bench, Electrical::PLACEHOLDER);
        mcu.drive(button, Drive::Low);
        mcu.start().unwrap();
        mcu.driver_schedule(button, Drive::High, mcu.time_of_cycle(100));
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20], 1);
        // The JMP takes cycles 0 to 2, the LDI cycle 3 and the STS to TCCR1B
        // cycles 4 and 5, so the timer counts from cycle 6. The capture is at
        // the edge after the pin's.
        assert_eq!(u16::from(mcu.cpu.r[22]) << 8 | u16::from(mcu.cpu.r[21]), 101 - 6);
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
        let mut mcu = elf_load_for(crystal(16_000_000), program);
        let pb0 = mcu.pad("PB0").unwrap();
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let pull_down = mcu.nets_mut().driver_add(pb0, bench, Electrical::PLACEHOLDER);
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
        let mut mcu = elf_load_for(crystal(16_000_000), CAPTURES);
        let pb0 = mcu.pad("PB0").unwrap();
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let button = mcu.nets_mut().driver_add(pb0, bench, Electrical::PLACEHOLDER);
        mcu.drive(button, Drive::Low);
        mcu.start().unwrap();
        mcu.driver_schedule(button, Drive::HighZ, mcu.time_of_cycle(100));
        let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) =
            mcu.run(1000)
        else {
            panic!("no finding")
        };
        let finding = (kind, net.as_deref(), by);
        assert_eq!(finding, (FindingKind::FloatingInput, Some("PB0"), "an input capture"));
    }

    /// ICP1 reads by its voltage against the thresholds of the port pins: a
    /// part on 3.3 V raises it on a chip on 5 V, but one on 2.5 V leaves it
    /// neither low nor high, which is a finding while the capture interrupt
    /// is enabled.
    ///
    /// DS40002061B table 30-1: from a VCC of 2.4 V, VIH is 0.6 VCC, 3 V at
    /// 5 V.
    #[test]
    fn icp1_reads_high_from_0v6_of_vcc() {
        let mut mcu = elf_load_for(crystal(16_000_000), CAPTURES);
        let (button, _) = part_on(&mut mcu, 5.0, 3.3, "PB0");
        mcu.start().unwrap();
        mcu.driver_schedule(button, Drive::High, mcu.time_of_cycle(100));
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20], 1);

        let mut mcu = elf_load_for(crystal(16_000_000), CAPTURES);
        let (button, _) = part_on(&mut mcu, 5.0, 2.5, "PB0");
        mcu.start().unwrap();
        mcu.driver_schedule(button, Drive::High, mcu.time_of_cycle(100));
        let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) =
            mcu.run(1000)
        else {
            panic!("no finding")
        };
        let finding = (kind, net.as_deref(), by);
        assert_eq!(finding, (FindingKind::UnknownInput, Some("PB0"), "an input capture"));
    }

    /// The changes of a pin from `from` on, in cycles.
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
        let mut mcu = elf_load_for(crystal(16_000_000), program);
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
        let mut mcu = elf_load_for(crystal(16_000_000), program);
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        // The SBI starts at cycle 8. Until then the pin is not driven.
        let changes = changes(&mcu, "PB2", 1);
        assert!(matches!(changes[..], [(cycle, Level::High)] if cycle > 8), "{changes:?}");
    }

    /// The cycles at which a pin rose, from `from` on.
    fn rises(mcu: &crate::atmega328p::Standalone, pin: &str, from: u64) -> Vec<u64> {
        let rising = changes(mcu, pin, from).into_iter().filter(|&(_, level)| level == Level::High);
        rising.map(|(cycle, _)| cycle).collect()
    }

    /// DS40002061B section 16.9.3: fast PWM runs at fclk_I/O / (N (1 + TOP)),
    /// and section 16.9.4: phase correct PWM at fclk_I/O / (2 N TOP). Here
    /// OC1A on PB1 runs in fast PWM with TOP from ICR1 = 99 at clk/8, a
    /// period of 800 cycles high for 8 (1 + OCR1A) = 200, and OC1B on PB2
    /// is off.
    #[test]
    fn fast_pwm_on_pb1_runs_at_the_frequency_top_sets() {
        let program = avr_asm!(
            mcu = "atmega328p",
            "
                ldi r16, (1 << COM1A1) | (1 << WGM11)
                sts TCCR1A, r16
                ldi r16, (1 << WGM13) | (1 << WGM12)
                sts TCCR1B, r16
                ldi r16, 0
                sts ICR1H, r16
                sts OCR1AH, r16
                ldi r16, 99
                sts ICR1L, r16
                ldi r16, 24
                sts OCR1AL, r16
                ldi r16, (1 << WGM13) | (1 << WGM12) | (1 << CS11)
                sts TCCR1B, r16
                sbi DDRB, 1
            done:
                rjmp done
            "
        );
        let mut mcu = elf_load_for(crystal(16_000_000), program);
        assert_eq!(mcu.run(5000), Ok(Stop::Deadline));
        let changes = changes(&mcu, "PB1", 1000);
        assert!(changes.len() > 6, "{changes:?}");
        for pair in changes.windows(2) {
            let expected = if pair[0].1 == Level::High { 200 } else { 600 };
            assert_eq!(pair[1].0 - pair[0].0, expected, "{changes:?}");
        }
    }

    /// DS40002061B section 16.9.4: phase correct PWM runs at fclk_I/O /
    /// (2 N TOP). Here OC1B on PB2 runs with TOP from ICR1 = 100 at clk/1, a
    /// period of 200 cycles. Non-inverting, it is set on the match counting
    /// down and cleared on the match counting up, so high while the counter
    /// is below OCR1B = 25.
    #[test]
    fn phase_correct_pwm_on_pb2_runs_at_the_frequency_top_sets() {
        let program = avr_asm!(
            mcu = "atmega328p",
            "
                ldi r16, (1 << COM1B1) | (1 << WGM11)
                sts TCCR1A, r16
                ldi r16, 1 << WGM13
                sts TCCR1B, r16
                ldi r16, 0
                sts ICR1H, r16
                sts OCR1BH, r16
                ldi r16, 100
                sts ICR1L, r16
                ldi r16, 25
                sts OCR1BL, r16
                ldi r16, (1 << WGM13) | (1 << CS10)
                sts TCCR1B, r16
                sbi DDRB, 2
            done:
                rjmp done
            "
        );
        let mut mcu = elf_load_for(crystal(16_000_000), program);
        assert_eq!(mcu.run(2000), Ok(Stop::Deadline));
        let rises = rises(&mcu, "PB2", 300);
        assert!(rises.len() > 4, "{rises:?}");
        assert!(rises.windows(2).all(|pair| pair[1] - pair[0] == 200), "{rises:?}");
        // From 25 down to BOTTOM and back up to 25: 50 counts.
        let changes = changes(&mcu, "PB2", 300);
        let high = changes.windows(2).find(|pair| pair[0].1 == Level::High).unwrap();
        assert_eq!(high[1].0 - high[0].0, 50, "{changes:?}");
    }
}

/// Half a clock period, in picoseconds, at 16 MHz.
const HALF_CYCLE: u64 = 31_250;

/// Table 16-5: CSn2:0 = 7 counts the rising edges of T1, and 6 its falling
/// ones. Section 17.3: the count comes 2.5 to 3.5 cycles after the edge on
/// the pin. An edge at a clock edge counts three edges later, and one just
/// before the middle of a cycle two and a half cycles later.
#[test]
fn cs1_6_and_7_count_the_falling_or_rising_edges_of_t1() {
    let mut bench = bench();
    bench.start(7, 0, 10);
    let edge = |bench: &Bench, cycle| bench.clock.time_of_edge(cycle);
    bench.t1(Drive::High, edge(&bench, 100));
    assert_eq!(bench.read16(TCNT1L, 102), 0);
    assert_eq!(bench.read16(TCNT1L, 103), 1);
    bench.t1(Drive::Low, edge(&bench, 200));
    assert_eq!(bench.read16(TCNT1L, 210), 1, "a falling edge does not count with CS1 = 7");
    // Just before the middle of cycle 299, where the synchroniser samples
    // for edge 300.
    let before_middle = Time::from_ps(edge(&bench, 300).as_ps() - HALF_CYCLE - 1);
    bench.t1(Drive::High, before_middle);
    assert_eq!(bench.read16(TCNT1L, 301), 1);
    assert_eq!(bench.read16(TCNT1L, 302), 2);
    bench.write(TCCR1B, 6, 400).unwrap();
    bench.t1(Drive::Low, edge(&bench, 500));
    assert_eq!(bench.read16(TCNT1L, 503), 3, "CS1 = 6 counts the falling edge");
    assert!(bench.findings.is_empty(), "{:?}", bench.findings);
}

/// A count from T1 raises the flags a prescaled count does: here TOV1, as
/// the counter wraps from 0xFFFF, at the count itself.
#[test]
fn a_count_from_t1_raises_the_flags_of_a_count() {
    let mut bench = bench();
    bench.write16(TCNT1L, 0xFFFF, 0).unwrap();
    bench.start(7, 0, 0);
    bench.t1(Drive::High, bench.clock.time_of_edge(10));
    bench.run_to(12);
    assert_eq!(bench.read(TIFR1, 12), 0);
    bench.run_to(13);
    assert_eq!((bench.read(TIFR1, 13), bench.read16(TCNT1L, 13)), (TOV, 0));
}

/// Section 17.3: "Each half period of the external clock applied must be
/// longer than one system clock cycle to ensure correct sampling." A
/// shorter pulse is a finding.
#[test]
fn a_pulse_on_t1_shorter_than_a_cycle_is_a_finding() {
    let mut bench = bench();
    bench.start(7, 0, 0);
    let at = bench.clock.time_of_edge(100);
    bench.t1(Drive::High, at);
    bench.t1(Drive::Low, Time::from_ps(at.as_ps() + HALF_CYCLE));
    bench.run_to(110);
    assert_eq!(bench.finding_kinds(), [FindingKind::PulseDuration]);
}

/// Section 17.3: "Enabling and disabling of the clock input must be done
/// when T1/T0 has been stable for at least one system clock cycle". A
/// change in the cycle before the switch is a finding.
#[test]
fn switching_to_t1_while_it_changes_is_a_finding() {
    let mut bench = bench();
    bench.t1(Drive::High, Time::from_ps(bench.clock.time_of_edge(100).as_ps() - HALF_CYCLE));
    bench.start(7, 0, 100);
    assert_eq!(bench.finding_kinds(), [FindingKind::SetupTime]);
}

/// Switching from T1 while a count from it is on its way: the datasheet
/// does not say whether the count still comes.
#[test]
fn switching_from_t1_with_a_count_on_its_way_faults() {
    let mut bench = bench();
    bench.start(7, 0, 0);
    bench.t1(Drive::High, bench.clock.time_of_edge(100));
    bench.run_to(101);
    let what = "switching a timer from Tn while a count from it is on its way";
    assert_eq!(bench.write(TCCR1B, 1, 101), Err(PeripheralFault::Undefined { what }));
}

/// A floating T1 the counter counts is a finding, as for any input read.
#[test]
fn counting_a_floating_t1_is_a_finding() {
    let mut bench = bench();
    bench.t1(Drive::HighZ, Time::ZERO);
    bench.start(7, 0, 10);
    assert_eq!(bench.finding_kinds(), [FindingKind::FloatingInput]);
}
