//! Timer/Counter0 of the ATtiny861A at its registers and its pins, from
//! doc8197C chapter 11.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Threshold, Thresholds};
use microsim_core::sim::{Clock, Effect, Sim, Time};
use microsim_core::{Finding, FindingKind};

use super::*;
use crate::shared::Shared;

mod attiny40;

// The flags in TIFR and their enable bits in TIMSK, sections 11.10.7 and
// 11.10.8.
const OCF0A: u8 = 1 << 4;
const OCF0B: u8 = 1 << 3;
const TOV0: u8 = 1 << 1;
const ICF0: u8 = 1 << 0;

const VECTORS: Vectors = Vectors { compa: 14, compb: 15, ovf: 6, capt: 16 };

/// Timer/Counter0 as on the ATtiny861A at 8 MHz, with drivers on ICP0, T0 and
/// the comparator's ACO and ACIC.
struct Bench {
    sim: Sim,
    clock: Clock,
    timer: Timer8Or16,
    shared: Shared,
    icp: DriverId,
    icp_net: NetId,
    t0: DriverId,
    aco: DriverId,
    acic: DriverId,
    /// What the timer reported.
    findings: Vec<Finding<()>>,
}

fn bench() -> Bench {
    bench_of(Kind::Attiny261)
}

fn bench_of(kind: Kind) -> Bench {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let u1 = sim.component_add("U1", Some("ATtiny861A-PU"));
    sim.rails_set(u1, rails);
    let nets = sim.nets_mut();
    let cmos = Thresholds { low: Threshold::of_supply(0.2), high: Threshold::of_supply(0.7) };
    let [(icp, icp_net, icp_input), (t0, _, t0_input)] = ["PA4", "PB6"].map(|name| {
        let net = nets.add(name);
        let driver = nets.driver_add(net, u1, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::Low, Time::ZERO);
        (driver, net, nets.input_add(net, rails, cmos.always().to_vec(), Time::ZERO))
    });
    let [(aco, aco_net), (acic, acic_net)] = ["ACO", "ACIC"].map(|name| {
        let net = nets.add(name);
        let driver = nets.driver_add(net, u1, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::Low, Time::ZERO);
        (driver, net)
    });
    let layout =
        Layout::default().with_flags([(OCF0A, OCFA), (OCF0B, OCFB), (TOV0, TOV), (1, ICF)]);
    let capture =
        Source { pin: icp_input, aco: aco_net, acic: (kind == Kind::Attiny40).then_some(acic_net) };
    let wires = Wires { tn: Some(t0_input), capture, triggers: Vec::new(), matches: None };
    let timer = placed(kind, layout, VECTORS, wires).registers().clone();
    Bench {
        sim,
        clock: Clock::new(8_000_000),
        timer,
        shared: Shared::default(),
        icp,
        icp_net,
        t0,
        aco,
        acic,
        findings: Vec::new(),
    }
}

impl Bench {
    fn at<T>(&mut self, cycle: u64, act: impl FnOnce(&mut Timer8Or16, &mut BusCx) -> T) -> T {
        let mut effects = Vec::new();
        let mut cx = BusCx::new(cycle, self.sim.nets(), &self.clock, &mut effects)
            .with_shared(&mut self.shared);
        let result = act(&mut self.timer, &mut cx);
        self.findings.extend(effects.into_iter().map(|effect| match effect {
            Effect::Finding(finding) => finding,
            _ => unreachable!("the timer drives nothing here"),
        }));
        result
    }

    fn read(&mut self, addr: u16, cycle: u64) -> u8 {
        self.at(cycle, |timer, cx| timer.register_read(addr, cx)).unwrap()
    }

    fn write(&mut self, addr: u16, value: u8, cycle: u64) {
        self.try_write(addr, value, cycle).unwrap();
    }

    fn try_write(&mut self, addr: u16, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        self.at(cycle, |timer, cx| timer.register_write(addr, value, cx))
    }

    /// Write TCNT0 in a 16-bit mode, or OCR0B and OCR0A, the high byte first
    /// (section 11.9).
    fn write16(&mut self, [high, low]: [u16; 2], value: u16, cycle: u64) {
        self.write(high, (value >> 8) as u8, cycle);
        self.write(low, value as u8, cycle);
    }

    /// Read one of those, the low byte first.
    fn read16(&mut self, [high, low]: [u16; 2], cycle: u64) -> u16 {
        let low = self.read(low, cycle);
        u16::from_le_bytes([low, self.read(high, cycle)])
    }

    /// Change what `driver` drives at the clock edge `cycle`.
    fn drive(&mut self, driver: DriverId, drive: Drive, cycle: u64) {
        let time = self.clock.time_of_edge(cycle);
        self.sim.nets_mut().drive(driver, drive, time);
    }

    fn next_wake(&mut self, cycle: u64) -> Option<u64> {
        self.at(cycle, |timer, cx| timer.next_wake(cycle, cx))
    }
}

const TCNT0: [u16; 2] = [TCNT0H, TCNT0L];
/// OCR0B and OCR0A, together one register in the 16-bit modes.
const OCR0: [u16; 2] = [OCR0B, OCR0A];

/// Sections 11.10.1 to 11.10.8.
#[test]
fn the_registers_reset_to_zero() {
    let mut bench = bench();
    for addr in REGISTERS.iter().flat_map(|register| register.bytes) {
        assert_eq!(bench.read(*addr, 0), 0, "{addr:#x}");
    }
}

/// Sections 11.10.1 and 11.10.2: bits 2 and 1 of TCCR0A and 7 to 5 of TCCR0B
/// "are reserved and will always read zero".
#[test]
fn reserved_bits_read_zero() {
    let mut bench = bench();
    bench.write(TCCR0A, 0xFF, 0);
    assert_eq!(bench.read(TCCR0A, 1), 0b1111_1001);
    bench.write(TCCR0B, 0b1111_0101, 2);
    assert_eq!(bench.read(TCCR0B, 3), 0b0001_0101);
}

/// Table 11-4.
#[test]
fn the_clock_select_divides_the_clock() {
    for (cs, division) in [(1, 1), (2, 8), (3, 64), (4, 256), (5, 1024)] {
        let mut bench = bench();
        bench.write(TCCR0B, cs, 0);
        assert_eq!(bench.read(TCNT0L, 10 * division), 10, "CS0 = {cs}");
        assert_eq!(bench.read(TCNT0L, 11 * division - 1), 10, "CS0 = {cs}");
    }
}

/// Table 11-4 and section 11.3.2: CS0 = 6 counts the falling edges of T0, and 7
/// the rising ones, "2.5 to 3.5 system clock cycles" after the edge.
#[test]
fn cs0_6_and_7_count_the_edges_of_t0() {
    for (cs, rising, falling) in [(6, 0, 1), (7, 1, 1)] {
        let mut bench = bench();
        bench.write(TCCR0B, cs, 0);
        bench.drive(bench.t0, Drive::High, 10);
        assert_eq!(bench.read(TCNT0L, 12), 0);
        assert_eq!(bench.read(TCNT0L, 14), rising, "CS0 = {cs}");
        bench.drive(bench.t0, Drive::Low, 20);
        assert_eq!(bench.read(TCNT0L, 24), falling, "CS0 = {cs}");
    }
}

/// Section 11.7.1: the 8-bit counter "restarts from the bottom (0x00)", and
/// TOV0 is set "in the same timer clock cycle as when TCNT0L becomes zero".
#[test]
fn in_8_bits_the_counter_overflows_past_0xff() {
    let mut bench = bench();
    bench.write(TCCR0B, 1, 0);
    assert_eq!((bench.read(TCNT0L, 255), bench.read(TIFR, 255) & TOV0), (0xFF, 0));
    assert_eq!((bench.read(TCNT0L, 256), bench.read(TIFR, 256) & TOV0), (0, TOV0));
}

/// Section 11.7.3: the same with 16 bits past 0xFFFF.
#[test]
fn in_16_bits_the_counter_overflows_past_0xffff() {
    let mut bench = bench();
    bench.write(TCCR0A, TCW, 0);
    bench.write(TCCR0B, 1, 0);
    assert_eq!((bench.read16(TCNT0, 0x1234), bench.read(TIFR, 0x1234) & TOV0), (0x1234, 0));
    assert_eq!((bench.read16(TCNT0, 0xFFFF), bench.read(TIFR, 0xFFFF) & TOV0), (0xFFFF, 0));
    assert_eq!((bench.read16(TCNT0, 0x1_0000), bench.read(TIFR, 0x1_0000) & TOV0), (0, TOV0));
}

/// Section 11.7.2: "In CTC mode the counter is cleared to zero when the counter
/// value (TCNT0) matches the OCR0A." Figure 11-10: OCF0A is set as it is.
#[test]
fn ctc_mode_clears_the_counter_at_ocr0a() {
    let mut bench = bench();
    bench.write(OCR0A, 9, 0);
    bench.write(TCCR0A, CTC, 0);
    bench.write(TCCR0B, 1, 0);
    assert_eq!((bench.read(TCNT0L, 9), bench.read(TIFR, 9)), (9, 0));
    assert_eq!((bench.read(TCNT0L, 10), bench.read(TIFR, 10) & OCF0A), (0, OCF0A));
    assert_eq!(bench.read(TIFR, 100) & TOV0, 0, "TOV0 is set at 0xFF only");
}

/// Table 11-3: CTC0 is "X" in the 16-bit modes and the input capture modes,
/// whose TOP is 0xFF or 0xFFFF.
#[test]
fn ctc0_does_nothing_in_the_other_modes() {
    for mode in [TCW, ICEN, TCW | ICEN] {
        let mut bench = bench();
        bench.write(TCCR0A, mode | CTC, 0);
        bench.write16(OCR0, 9, 0);
        bench.write(TCCR0B, 1, 0);
        assert_eq!(bench.read(TCNT0L, 20), 20, "{mode:#x}");
    }
}

/// Section 11.6: "In 8-bit mode the match can set either the Output Compare
/// Flag OCF0A or OCF0B", at the next timer clock cycle.
#[test]
fn in_8_bits_each_compare_register_sets_its_flag() {
    let mut bench = bench();
    bench.write(OCR0A, 5, 0);
    bench.write(OCR0B, 7, 0);
    bench.write(TCCR0B, 1, 0);
    let flags = [5, 6, 7, 8].map(|cycle| bench.read(TIFR, cycle));
    assert_eq!(flags, [0, OCF0A, OCF0A, OCF0A | OCF0B]);
}

/// Section 11.6: "in 16-bit mode the match can set only the Output Compare Flag
/// OCF0A as there is only one Output Compare Unit". Section 11.10.8 has it
/// compare with OCR0B and OCR0A.
#[test]
fn in_16_bits_ocr0b_and_ocr0a_are_one_compare_register() {
    let mut bench = bench();
    bench.write(TCCR0A, TCW, 0);
    bench.write16(OCR0, 0x0205, 0);
    bench.write(TCCR0B, 1, 0);
    assert_eq!(bench.read(TIFR, 0x0205), 0, "neither the low nor the high byte alone matches");
    assert_eq!(bench.read(TIFR, 0x0206), OCF0A);
}

/// Section 11.6.1: a write to TCNT0 "will block any Compare Match that occur in
/// the next timer clock cycle, even when the timer is stopped".
#[test]
fn writing_tcnt0_blocks_the_next_compare_match() {
    let mut bench = bench();
    bench.write(TCCR0A, TCW, 0);
    bench.write16(OCR0, 0x1000, 0);
    bench.write16(TCNT0, 0x1000, 0);
    bench.write(TCCR0B, 1, 0);
    assert_eq!((bench.read16(TCNT0, 5), bench.read(TIFR, 5)), (0x1005, 0));
}

/// Section 11.9: a write of the low byte takes the high byte from the temporary
/// register, and a read of it leaves the high byte there.
#[test]
fn the_high_byte_of_tcnt0_goes_through_temp() {
    let mut bench = bench();
    bench.write(TCCR0A, TCW, 0);
    bench.write(TCNT0H, 0x12, 0);
    assert_eq!(bench.read(TCNT0L, 0), 0, "the write waits for the low byte");
    bench.write16(TCNT0, 0x12FF, 1);
    bench.write(TCCR0B, 1, 1);
    assert_eq!(bench.read(TCNT0L, 1), 0xFF);
    assert_eq!(bench.read(TCNT0H, 2), 0x12, "though the counter is at 0x1300");
    assert_eq!(bench.read16(TCNT0, 3), 0x1301);
}

/// Section 11.9: "In the Output Compare mode the 16-bit Output Compare Register
/// OCR0A/B is read without the temporary register". Section 11.9.1: the high
/// byte "only needs to be written once" for several registers.
#[test]
fn ocr0_reads_without_temp_and_temp_is_shared() {
    let mut bench = bench();
    bench.write(TCCR0A, TCW, 0);
    bench.write(TCNT0H, 0x34, 0);
    bench.write(TCNT0L, 0x01, 0);
    bench.write(OCR0A, 0x02, 0);
    bench.write(TCNT0H, 0x56, 0);
    assert_eq!((bench.read(OCR0A, 0), bench.read(OCR0B, 0)), (0x02, 0x34));
    assert_eq!(bench.read(TCNT0H, 0), 0x56, "OCR0A left TEMP alone");
}

/// Section 11.10.4 has TCNT0H for the 16-bit mode, and nothing says what it is
/// in the others.
#[test]
fn tcnt0h_in_an_8_bit_mode_is_undefined() {
    let mut bench = bench();
    assert_eq!(bench.read(TCNT0H, 0), 0);
    bench.write(TCNT0H, 0, 0);
    let what = "an access of TCNTnH in an 8-bit mode of the Timer/Counter (TCCRnA TCWn)";
    let fault = Err(PeripheralFault::Undefined { what });
    assert_eq!(bench.try_write(TCNT0H, 1, 0), fault);
    bench.write(TCCR0A, TCW, 0);
    bench.write(TCNT0H, 1, 0);
    bench.write(TCCR0A, 0, 0);
    assert_eq!(bench.at(0, |timer, cx| timer.register_read(TCNT0H, cx)), fault.map(|()| 0));
}

/// Nothing says whether an 8-bit mode clears TCNT0H, or counts on in it.
#[test]
fn back_in_16_bits_a_high_byte_from_before_is_undefined() {
    for (count, fails) in [(0x00FF, false), (0x0100, true)] {
        let mut bench = bench();
        bench.write(TCCR0A, TCW, 0);
        bench.write16(TCNT0, count, 0);
        bench.write(TCCR0A, 0, 1);
        assert_eq!(bench.read(TCNT0L, 2), count as u8);
        assert_eq!(bench.try_write(TCCR0A, TCW, 3).is_err(), fails, "{count:#x}");
    }
}

/// Section 11.5: an edge on ICP0 of the kind ICES0 selects has the counter
/// "written to the Input Capture Register (ICR0)" and sets ICF0. In 8 bits that
/// is OCR0A alone.
#[test]
fn an_edge_on_icp0_captures_the_counter() {
    for (ices, edge) in [(ICES, 100), (0, 120)] {
        let mut bench = bench();
        bench.write(TCCR0A, ICEN | ices, 0);
        bench.write(OCR0B, 0xEE, 0);
        bench.write(TIFR, 0xFF, 0);
        bench.write(TCCR0B, 1, 0);
        bench.drive(bench.icp, Drive::High, 100);
        bench.drive(bench.icp, Drive::Low, 120);
        assert_eq!((bench.read(TIFR, edge), bench.read(OCR0A, edge)), (0, 0));
        let flags = bench.read(TIFR, 140);
        let captured = u64::from(bench.read(OCR0A, 140));
        assert_eq!(flags, ICF0);
        // The edge that sees the change is the next one, or the one after it.
        assert!((edge..=edge + 2).contains(&captured), "{captured} for {edge}");
        assert_eq!(bench.read(OCR0B, 140), 0xEE);
    }
}

/// Section 11.5: "In 16-bit Input Capture mode the Output Compare Register
/// OCR0B serves as the high byte". Section 11.9: ICR0 "must be accessed with
/// the temporary register".
#[test]
fn in_16_bits_the_capture_register_is_ocr0b_and_ocr0a() {
    let mut bench = bench();
    bench.write(TCCR0A, TCW | ICEN | ICES, 0);
    bench.write16(TCNT0, 0x1200, 0);
    bench.write(TCCR0B, 1, 0);
    bench.drive(bench.icp, Drive::High, 0x20);
    let low = bench.read(OCR0A, 0x40);
    assert!((0x20..=0x22).contains(&low), "{low:#x}");
    // Another capture before the high byte is read.
    bench.drive(bench.icp, Drive::Low, 0x50);
    bench.drive(bench.icp, Drive::High, 0x200);
    assert_eq!(bench.read(OCR0B, 0x210), 0x12, "from TEMP");
    assert_eq!(bench.read16(OCR0, 0x211) >> 8, 0x14);
}

/// Section 11.5.2: the canceler's input "is monitored over four samples, and
/// all four must be equal for changing the output", which adds "four system
/// clock cycles of delay".
#[test]
fn the_noise_canceler_delays_by_four_cycles_and_drops_short_pulses() {
    let captured = |icnc: u8, width: u64| {
        let mut bench = bench();
        bench.write(TCCR0A, ICEN | ICES | icnc, 0);
        bench.write(TCCR0B, 1, 0);
        bench.drive(bench.icp, Drive::High, 100);
        bench.drive(bench.icp, Drive::Low, 100 + width);
        (bench.read(TIFR, 140) & ICF0 != 0).then(|| bench.read(OCR0A, 140))
    };
    let at = captured(0, 20).unwrap();
    assert_eq!(captured(ICNC, 20), Some(at + 4));
    assert_eq!(captured(0, 3), Some(at));
    assert_eq!(captured(ICNC, 3), None);
}

/// Section 11.10.1: with ACIC0 set the capture is "triggered by the Analog
/// Comparator".
#[test]
fn acic0_captures_on_the_comparator() {
    for acic in [0, ACIC] {
        let mut bench = bench();
        bench.write(TCCR0A, ICEN | ICES | acic, 0);
        bench.write(TCCR0B, 1, 0);
        bench.drive(bench.aco, Drive::High, 50);
        assert_eq!(bench.read(TIFR, 60) & ICF0 != 0, acic != 0);
    }
}

/// Section 11.5.1: "Be aware that changing trigger source can trigger a
/// capture."
#[test]
fn a_change_of_the_source_can_capture() {
    for (icp, captures) in [(Drive::Low, false), (Drive::High, true)] {
        let mut bench = bench();
        bench.drive(bench.icp, icp, 5);
        bench.write(TCCR0A, ICEN | ICES | ACIC, 20);
        bench.write(TCCR0B, 1, 20);
        assert_eq!(bench.read(TIFR, 40) & ICF0, 0);
        bench.write(TCCR0A, ICEN | ICES, 50);
        assert_eq!(bench.read(TIFR, 60) & ICF0 != 0, captures, "{icp:?}");
    }
}

/// Section 11.10.1: ICEN0 enables the input capture mode, and OCR0A is a
/// compare register without it.
#[test]
fn icp0_captures_nothing_without_icen0() {
    let mut bench = bench();
    bench.write(OCR0A, 0x99, 0);
    bench.write(TCCR0A, ICES, 0);
    bench.write(TCCR0B, 1, 0);
    bench.drive(bench.icp, Drive::High, 50);
    assert_eq!((bench.read(TIFR, 100), bench.read(OCR0A, 100)), (0, 0x99));
}

/// Section 11.10.8: "The OCF0A is not set in Input Capture mode when the Output
/// Compare Register OCR0A is used as an Input Capture Register", and OCF0B is
/// not in the 16-bit one. Section 11.5: in 8 bits "OCR0B is free to be used as
/// a normal Output Compare Register".
#[test]
fn what_is_icr0_raises_no_compare_flag() {
    for (tcw, expected) in [(0, OCF0B), (TCW, 0)] {
        let mut bench = bench();
        bench.write(TCCR0A, tcw | ICEN, 0);
        bench.write(OCR0B, 5, 0);
        bench.write(OCR0A, 5, 0);
        bench.write(TCCR0B, 1, 0);
        assert_eq!(bench.read(TIFR, 0x2000) & (OCF0A | OCF0B), expected);
    }
}

/// Section 11.10.2: with TSM set PSR0 "is kept", so that the timer "is halted",
/// and as TSM is cleared "the PSR0 bit is cleared by hardware, and the
/// Timer/Counter start counting".
#[test]
fn tsm_holds_the_prescaler_in_reset() {
    let mut bench = bench();
    bench.write(TCCR0B, TSM | PSR | 2, 0);
    assert_eq!((bench.read(TCNT0L, 100), bench.read(TCCR0B, 100)), (0, TSM | PSR | 2));
    bench.write(TCCR0B, 2, 101);
    assert_eq!(bench.read(TCCR0B, 101), 2);
    assert_eq!((bench.read(TCNT0L, 108), bench.read(TCNT0L, 109)), (0, 1));
}

/// Section 11.10.2: PSR0 resets the prescaler, and "is normally cleared
/// immediately by hardware".
#[test]
fn psr0_resets_the_prescaler_and_reads_zero() {
    let mut bench = bench();
    bench.write(TCCR0B, 2, 0);
    bench.write(TCCR0B, PSR | 2, 13);
    assert_eq!((bench.read(TCCR0B, 13), bench.read(TCNT0L, 20)), (2, 1));
    assert_eq!(bench.read(TCNT0L, 21), 2);
}

/// Section 11.10.8: writing a one clears a flag, and the vector clears its own.
/// The other bits of TIFR and TIMSK are Timer/Counter1's.
#[test]
fn each_flag_requests_its_vector_until_it_is_cleared() {
    let mut bench = bench();
    bench.write(TIMSK, 0xFF, 0);
    let ours = OCF0A | OCF0B | TOV0 | ICF0;
    assert_eq!(bench.read(TIMSK, 0), ours);
    bench.write(TCCR0A, ICEN | ICES, 0);
    bench.write(OCR0B, 5, 0);
    bench.write(TCCR0B, 1, 0);
    bench.drive(bench.icp, Drive::High, 50);
    assert_eq!(bench.read(TIFR, 300), OCF0B | TOV0 | ICF0);
    let requests = |bench: &Bench| bench.timer.interrupts(301);
    assert_eq!(requests(&bench), 1 << 15 | 1 << 6 | 1 << 16);
    assert!(bench.at(301, |timer, cx| timer.acknowledge(16, cx)));
    bench.write(TIFR, OCF0B, 301);
    assert_eq!((bench.read(TIFR, 301), requests(&bench)), (TOV0, 1 << 6));
}

/// The timer wakes for a capture only if an interrupt awaits it, and else finds
/// it when a register is read.
#[test]
fn a_capture_wakes_the_timer_for_its_interrupt() {
    for (ticie, wakes) in [(0, false), (ICF0, true)] {
        let mut bench = bench();
        bench.write(TCCR0A, ICEN | ICES | ICNC, 10);
        bench.write(TIMSK, ticie, 10);
        bench.drive(bench.icp, Drive::High, 10);
        assert_eq!(bench.next_wake(10), wakes.then_some(11));
        bench.at(13, |timer, cx| timer.catch_up(13, cx)).unwrap();
        let wake = bench.next_wake(13);
        assert_eq!(wake.is_some(), wakes);
        assert!(wake.is_none_or(|wake| (14..=16).contains(&wake)), "{wake:?}");
    }
}

/// An input capture from a pin that nothing drives works by luck.
#[test]
fn a_floating_icp0_is_a_finding_only_where_it_captures() {
    for (icen, expected) in [(0, 0), (ICEN, 1)] {
        let mut bench = bench();
        let other = bench.sim.component_add("bench", None);
        bench.sim.nets_mut().driver_add(bench.icp_net, other, Electrical::PLACEHOLDER);
        bench.write(TCCR0A, icen, 0);
        bench.drive(bench.icp, Drive::HighZ, 20);
        bench.read(TIFR, 40);
        let floating = bench.findings.iter().filter(|f| f.kind == FindingKind::FloatingInput);
        assert_eq!(floating.count(), expected);
    }
}
