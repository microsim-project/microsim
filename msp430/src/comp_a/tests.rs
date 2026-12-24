//! Comparator_A+ of the MSP430G2553, at its pins. SLAU144K chapter 21.
//!
//! CACTL1, CACTL2 and CAPD are at 59h to 5Bh, SLAS735J table 15, and CA0 to
//! CA7 are P1.0 to P1.7, SLAS735J tables 16 to 19. The chip runs on 3 V,
//! with SLAS735J's typical values: V(offset) 10 mV, VCAREF 0.24 and 0.48 of
//! VCC, and t(response) 120 ns, or 1.5 µs with CAF. The programs stop the
//! watchdog and wait, and the tests set the registers as a debugger does.

use std::collections::BTreeMap;

use microsim_asm::msp430_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Level, SourceId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_loader::{EM_MSP430, parse_elf};

use super::{ctl1, ctl2};
use crate::chip::Standalone;
use crate::chip::tests::{config, of_u1, r, standalone};
use crate::usci_a::tests::transitions;

const CACTL1: u32 = 0x0059;
const CACTL2: u32 = 0x005A;
const CAPD: u32 = 0x005B;
const P1IN: u32 = 0x0020;
const P1DIR: u32 = 0x0022;
const P1SEL: u32 = 0x0026;
const ADC10AE0: u32 = 0x004A;

/// CAREFx = 1, 0.25 VCC, and 2, 0.5 VCC.
const QUARTER: u8 = 0x10;
const HALF: u8 = 0x20;

/// CA1 to CA7 on the second side, P2CA3 to P2CA1.
fn second(y: u8) -> u8 {
    y << 3
}

/// The chip on 3 V, its watchdog stopped, with sources that hold its pins.
struct Bench {
    mcu: Standalone,
    sources: BTreeMap<&'static str, SourceId>,
}

/// A bench whose chip runs `elf`.
fn bench_with(elf: &[u8]) -> Bench {
    let mut mcu = standalone(config()).unwrap();
    mcu.set_volts(3.0);
    mcu.load(&parse_elf(elf, EM_MSP430).unwrap()).unwrap();
    Bench { mcu, sources: BTreeMap::new() }
}

/// A bench whose chip waits.
fn bench() -> Bench {
    let mut bench = bench_with(msp430_asm!(
        "mov #0x5a80, &0x0120
         jmp ."
    ));
    bench.run_us(20);
    bench
}

impl Bench {
    /// Put `pin` at `volts` now.
    fn volts(&mut self, pin: &'static str, volts: f64) -> &mut Self {
        let now = self.mcu.now();
        if let Some(&source) = self.sources.get(pin) {
            self.mcu.nets_mut().set_source(source, volts, now);
        } else {
            let (net, gnd) = (self.mcu.pad(pin).unwrap(), self.mcu.rails.gnd);
            let source = self.mcu.sim.add_source(net, gnd, volts);
            self.sources.insert(pin, source);
        }
        self
    }

    fn put(&mut self, addr: u32, value: u8) -> &mut Self {
        self.mcu.write(addr, Size::Byte, value.into()).unwrap();
        self
    }

    fn get(&mut self, addr: u32) -> u8 {
        self.mcu.read(addr, Size::Byte).unwrap() as u8
    }

    /// CAOUT, as CACTL2 reads it.
    fn out(&mut self) -> bool {
        self.get(CACTL2) & ctl2::CAOUT != 0
    }

    /// Run on for `us` microseconds.
    fn run_us(&mut self, us: u64) -> &mut Self {
        let to = self.mcu.now() + Time::from_us(us);
        let stop = self.mcu.advance_to(to);
        assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
        self
    }

    /// The finding that a write of `value` to `addr` makes.
    fn finding(&mut self, addr: u32, value: u8) -> (FindingKind, &'static str) {
        match self.mcu.write(addr, Size::Byte, value.into()).map_err(of_u1) {
            Err(ComponentFault::Finding { kind, by, .. }) => (kind, by),
            other => panic!("no finding: {other:?}"),
        }
    }

    /// CAIFG, cleared as it is read.
    fn take_flag(&mut self) -> bool {
        let ctl1 = self.get(CACTL1);
        self.put(CACTL1, ctl1 & !ctl1::CAIFG);
        ctl1 & ctl1::CAIFG != 0
    }
}

/// Comparator_A+'s fault that a write of `value` to `addr` makes.
fn write_fault(b: &mut Bench, addr: u32, value: u8) -> PeripheralFault {
    let fault = b.mcu.write(addr, Size::Byte, value.into()).unwrap_err();
    match of_u1(fault) {
        ComponentFault::Peripheral { peripheral, fault } if peripheral == "COMP_A" => fault,
        other => panic!("not Comparator_A+'s: {other:?}"),
    }
}

/// Whether `fault` is unmodelled behaviour that `what` describes.
fn unmodelled(fault: &PeripheralFault, what: &str) -> bool {
    matches!(fault, PeripheralFault::Unmodelled { what: by } if by.contains(what))
}

// ---- comparison ----

/// "If the + terminal is more positive than the – terminal, the comparator
/// output CAOUT is high": CA0 on the + terminal, with P2CA0, against
/// VCAREF, 0.25 VCC, on the − terminal, with CARSEL set. SLAU144K sections
/// 21.2.1 and 21.2.5, tables 21-2 and 21-3.
#[test]
fn caout_is_high_while_a_pin_is_above_the_reference() {
    let mut b = bench();
    b.volts("P1.0", 1.0).put(CACTL2, ctl2::P2CA0);
    b.put(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON).run_us(10);
    assert!(b.out());
    b.volts("P1.0", 0.5).run_us(10);
    assert!(!b.out());
    b.volts("P1.0", 1.0).run_us(10);
    assert!(b.out());
}

/// V(Ref025) is 0.24 VCC, 0.72 V at 3 V, and CAOUT rises once CA0 is
/// V(offset), 10 mV, above it, as CAIFG shows, and falls once CA0 is
/// V(offset) below it, which CAIFG shows with CAIES set. SLAS735J
/// "Comparator_A+".
#[test]
fn the_quarter_tap_is_0_24_of_vcc_within_the_offset() {
    let mut b = bench();
    b.volts("P1.0", 0.70).put(CACTL2, ctl2::P2CA0);
    b.put(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON).run_us(10);
    b.volts("P1.0", 0.729).run_us(10);
    assert!(!b.take_flag());
    b.volts("P1.0", 0.731).run_us(10);
    assert!(b.take_flag());
    b.put(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON | ctl1::CAIES);
    b.volts("P1.0", 0.711).run_us(10);
    assert!(!b.take_flag());
    b.volts("P1.0", 0.709).run_us(10);
    assert!(b.take_flag());
}

/// V(Ref050) is 0.48 VCC, 1.44 V at 3 V. SLAS735J "Comparator_A+".
#[test]
fn the_half_tap_is_0_48_of_vcc_within_the_offset() {
    let mut b = bench();
    b.volts("P1.0", 1.0).put(CACTL2, ctl2::P2CA0);
    b.put(CACTL1, ctl1::CARSEL | HALF | ctl1::CAON).run_us(10);
    b.volts("P1.0", 1.449).run_us(10);
    assert!(!b.take_flag());
    b.volts("P1.0", 1.451).run_us(10);
    assert!(b.take_flag());
}

/// With CARSEL clear, VCAREF is on the + terminal, so CAOUT is high while
/// the pin on the − terminal, CA1 with P2CA3 to P2CA1 = 001, is below it.
/// SLAU144K tables 21-2 and 21-3.
#[test]
fn vcaref_on_the_plus_terminal_has_caout_high_below_it() {
    let mut b = bench();
    b.volts("P1.1", 0.5).put(CACTL2, second(1));
    b.put(CACTL1, QUARTER | ctl1::CAON).run_us(10);
    assert!(b.out());
    b.volts("P1.1", 1.0).run_us(10);
    assert!(!b.out());
}

/// "This bit exchanges the comparator inputs and inverts the comparator
/// output", so CAOUT is the same. VCAREF stays on the side that CARSEL
/// selects: with CARSEL set it is "applied to the positive terminal" with
/// CAEX set. SLAU144K table 21-2.
#[test]
fn caex_exchanges_the_terminals_and_inverts_the_output() {
    for caex in [0, ctl1::CAEX] {
        let mut b = bench();
        b.volts("P1.0", 1.0).put(CACTL2, ctl2::P2CA0);
        b.put(CACTL1, caex | ctl1::CARSEL | QUARTER | ctl1::CAON).run_us(10);
        assert!(b.out(), "CAEX = {caex:#x}");
        b.volts("P1.0", 0.5).run_us(10);
        assert!(!b.out(), "CAEX = {caex:#x}");
    }
}

/// "Application of an external signal to the + and – terminals": CA2,
/// P2CA4 and P2CA0, against CA7, P2CA3 to P2CA1 = 111. SLAU144K section
/// 21.2.2, table 21-3.
#[test]
fn caout_compares_two_pins() {
    let mut b = bench();
    b.volts("P1.2", 1.0).volts("P1.7", 1.5);
    b.put(CACTL2, ctl2::P2CA4 | ctl2::P2CA0 | second(7)).put(CACTL1, ctl1::CAON).run_us(10);
    assert!(!b.out());
    b.volts("P1.7", 0.5).run_us(10);
    assert!(b.out());
}

/// "When the comparator is switched off, the CAOUT is always low."
/// SLAU144K section 21.2.1.
#[test]
fn caout_is_low_while_the_comparator_is_off() {
    let mut b = bench();
    b.volts("P1.0", 1.0).put(CACTL2, ctl2::P2CA0);
    b.put(CACTL1, ctl1::CARSEL | QUARTER).run_us(10);
    assert!(!b.out());
    b.put(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON).run_us(10);
    assert!(b.out());
    b.put(CACTL1, ctl1::CARSEL | QUARTER).run_us(10);
    assert!(!b.out());
}

/// CAOUT "reflects the value of the comparator output. Writing this bit
/// has no effect." SLAU144K table 21-3.
#[test]
fn a_write_of_caout_has_no_effect() {
    let mut b = bench();
    b.put(CACTL2, ctl2::CAOUT | ctl2::CAF);
    assert_eq!(b.get(CACTL2), ctl2::CAF);
}

/// The reference is a fraction of VCC, so it moves with the supply: CA0 at
/// 0.8 V is above 0.24 × 3 V and below 0.24 × 3.6 V. SLAU144K section
/// 21.2.5.
#[test]
fn the_reference_follows_vcc() {
    let mut b = bench();
    b.volts("P1.0", 0.8).put(CACTL2, ctl2::P2CA0);
    b.put(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON).run_us(10);
    assert!(b.out());
    b.mcu.set_volts(3.6);
    b.run_us(10);
    assert!(!b.out());
}

// ---- timing ----

/// The time at which P1.7, given to CAOUT with P1SEL.7 and P1DIR.7, goes
/// high after CA0 steps from 0.5 V to 1 V against 0.25 VCC at 100 µs, with
/// CACTL2's `caf`. SLAS735J table 19.
fn caout_on_p1_7(caf: u8) -> Time {
    let mut b = bench();
    b.put(P1DIR, 0x80).put(P1SEL, 0x80);
    b.volts("P1.0", 0.5).put(CACTL2, ctl2::P2CA0 | caf);
    b.put(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON);
    let stop = b.mcu.advance_to(Time::from_us(100));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    b.volts("P1.0", 1.0).run_us(10);
    assert_eq!(b.mcu.nets().level(b.mcu.pad("P1.7").unwrap()), Level::High);
    *transitions(&b.mcu, "P1.7").last().unwrap()
}

/// t(response) is 120 ns without the filter. SLAS735J "Comparator_A+".
#[test]
fn caout_follows_the_inputs_in_120_ns() {
    assert_eq!(caout_on_p1_7(0), Time::from_us(100) + Time::from_ns(120));
}

/// t(response) is 1.5 µs with the filter, CAF set. SLAS735J
/// "Comparator_A+", SLAU144K section 21.2.4.
#[test]
fn the_filter_has_caout_follow_in_1_5_us() {
    assert_eq!(caout_on_p1_7(ctl2::CAF), Time::from_us(100) + Time::from_ns(1500));
}

/// A comparison that changes back within t(response) does not reach
/// CAOUT.
#[test]
fn a_pulse_shorter_than_the_response_time_does_not_reach_caout() {
    let mut b = bench();
    b.volts("P1.0", 0.5).put(CACTL2, ctl2::P2CA0 | ctl2::CAF);
    b.put(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON).run_us(10);
    b.volts("P1.0", 1.0).run_us(1).volts("P1.0", 0.5).run_us(10);
    assert_eq!(b.get(CACTL1) & ctl1::CAIFG, 0);
}

// ---- interrupts ----

/// "The interrupt flag CAIFG is set on either the rising or falling edge of
/// the comparator output, selected by the CAIES bit", and with CAIE and GIE
/// set requests the interrupt at 0FFF6h, vector 27, whose handler clears
/// it. The CPU waits in LPM4, whose clocks are all off, for CA0 to cross
/// 0.25 VCC. SLAU144K section 21.2.7, SLAS735J table 5.
#[test]
fn a_pin_crossing_the_reference_wakes_the_cpu_from_lpm4() {
    let mut b = bench_with(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         clr r15
         mov.b #0x04, &0x005a
         mov.b #0x5a, &0x0059
         bic.b #0x01, &0x0059
         bis #0x00f8, sr
         mov #1, r14
         jmp .
     isr:
         inc r15
         bic #0x00f0, 0(sp)
         reti
         .section .vectors, \"a\"
         .space 2 * 27
         .word isr
         "
    ));
    b.volts("P1.0", 0.5).run_us(1000);
    assert_eq!((r(&b.mcu, 15), r(&b.mcu, 14)), (0, 0));
    assert_eq!(b.get(CACTL1), 0x5a);
    b.volts("P1.0", 1.0).run_us(1000);
    assert_eq!((r(&b.mcu, 15), r(&b.mcu, 14)), (1, 1));
    assert_eq!(b.get(CACTL1) & ctl1::CAIFG, 0);
}

/// With CAIES set, CAIFG is set on the falling edge of CAOUT, and not on
/// the rising one. SLAU144K table 21-2.
#[test]
fn caies_sets_caifg_on_the_falling_edge() {
    let mut b = bench();
    b.volts("P1.0", 0.5).put(CACTL2, ctl2::P2CA0);
    b.put(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON | ctl1::CAIES).run_us(10);
    b.take_flag();
    b.volts("P1.0", 1.0).run_us(10);
    assert_eq!(b.get(CACTL1) & ctl1::CAIFG, 0);
    b.volts("P1.0", 0.5).run_us(10);
    assert_ne!(b.get(CACTL1) & ctl1::CAIFG, 0);
}

/// "Changing the value of the CAIES bit might set the comparator interrupt
/// flag CAIFG. This can happen even when the comparator is disabled":
/// CAIES selects CAOUT or its inverse as the clock of CAIFG's flip-flop, so
/// setting it with CAOUT low makes that clock rise. SLAU144K section
/// 21.2.7, figure 21-5.
#[test]
fn setting_caies_with_caout_low_sets_caifg() {
    let mut b = bench();
    b.put(CACTL1, ctl1::CAIES);
    assert_eq!(b.get(CACTL1), ctl1::CAIES | ctl1::CAIFG);
    b.put(CACTL1, 0);
    assert_eq!(b.get(CACTL1), 0);
}

/// CAIFG is set on the rising edge with CAIES clear. SLAU144K table 21-2.
#[test]
fn caifg_is_set_on_the_rising_edge() {
    let mut b = bench();
    b.volts("P1.0", 0.5).put(CACTL2, ctl2::P2CA0);
    b.put(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON).run_us(10);
    assert_eq!(b.get(CACTL1) & ctl1::CAIFG, 0);
    b.volts("P1.0", 1.0).run_us(10);
    assert_ne!(b.get(CACTL1) & ctl1::CAIFG, 0);
}

// ---- pins ----

/// "The CAPDx bits, when set, disable the corresponding pin input and
/// output buffers", so P1IN reads the pin as 0, and P1.0 is still analog
/// with CAPD.0 set after ADC10AE0.0 is cleared. SLAU144K section 21.2.6.
#[test]
fn capd_disables_a_pins_buffers_whatever_the_adc10() {
    let mut b = bench();
    b.volts("P1.0", 3.0);
    assert_eq!(b.get(P1IN) & 0x01, 0x01);
    b.put(CAPD, 0x01).put(ADC10AE0, 0x01).put(ADC10AE0, 0).run_us(10);
    assert_eq!(b.get(P1IN) & 0x01, 0);
    b.put(CAPD, 0).run_us(10);
    assert_eq!(b.get(P1IN) & 0x01, 0x01);
}

/// "Selecting an input pin to the comparator multiplexer with the P2CAx
/// bits automatically disables the input and output buffers for that pin,
/// regardless of the state of the associated CAPDx bit." SLAU144K section
/// 21.2.6.
#[test]
fn selecting_a_pin_disables_its_buffers() {
    let mut b = bench();
    b.volts("P1.5", 3.0).put(CACTL2, second(5)).run_us(10);
    assert_eq!(b.get(P1IN) & 0x20, 0);
}

// ---- findings ----

/// "When the comparator is on, the input terminals should be connected to a
/// signal, power, or ground": the − terminal with no connection floats.
/// SLAU144K section 21.2.2.
#[test]
fn a_terminal_with_no_connection_is_a_floating_input() {
    let mut b = bench();
    b.volts("P1.0", 1.0).put(CACTL2, ctl2::P2CA0);
    assert_eq!(b.finding(CACTL1, ctl1::CAON).0, FindingKind::FloatingInput);
}

/// A pin that nothing drives floats.
#[test]
fn a_floating_pin_is_a_floating_input() {
    let mut b = bench();
    b.put(CACTL2, ctl2::P2CA0);
    let finding = b.finding(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON);
    assert_eq!(finding.0, FindingKind::FloatingInput);
}

/// Inputs within V(offset), ±10 mV, of each other give either level: CA0
/// at 0.725 V against 0.72 V as the comparator turns on. SLAS735J
/// "Comparator_A+".
#[test]
fn inputs_within_the_offset_are_a_finding() {
    let mut b = bench();
    b.volts("P1.0", 0.725).put(CACTL2, ctl2::P2CA0);
    let finding = b.finding(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON);
    assert_eq!(finding, (FindingKind::UnknownInput, super::BY_BAND));
}

/// V(IC), the common-mode input voltage, is 0 to VCC − 1 V: CA0 at 2.5 V
/// on 3 V is outside it. SLAS735J "Comparator_A+".
#[test]
fn an_input_above_the_common_mode_range_is_a_finding() {
    let mut b = bench();
    b.volts("P1.0", 2.5).put(CACTL2, ctl2::P2CA0);
    let finding = b.finding(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON);
    assert_eq!(finding, (FindingKind::UnknownInput, super::BY_RANGE));
}

// ---- faults ----

/// CASHORT "shorts the positive and negative input terminals", a
/// sample-and-hold whose switches SLAU144K gives only as "typically in the
/// range of 2 to 10 kΩ". Section 21.2.3.
#[test]
fn cashort_is_not_modelled() {
    let mut b = bench();
    assert!(unmodelled(&write_fault(&mut b, CACTL2, ctl2::CASHORT), "CASHORT"));
}

/// CAREFx = 3, "Diode reference is selected", whose voltage depends on the
/// temperature, SLAS735J figures 21 and 22.
#[test]
fn the_diode_reference_is_not_modelled() {
    let mut b = bench();
    assert!(unmodelled(&write_fault(&mut b, CACTL1, 0x30), "diode"));
}

/// The input switches allow "Routing of an internal reference voltage to an
/// associated output port pin": VCAREF on the + terminal with CA0 selected
/// there. SLAU144K section 21.2.2.
#[test]
fn vcaref_routed_out_to_a_pin_is_not_modelled() {
    let mut b = bench();
    b.put(CACTL2, ctl2::P2CA0);
    assert!(unmodelled(&write_fault(&mut b, CACTL1, QUARTER), "VCAREF"));
}

/// The registers are bytes, SLAU144K table 21-1, which leaves a word
/// access unsettled.
#[test]
fn a_word_access_faults() {
    let mut b = bench();
    let fault = b.mcu.write(CACTL1, Size::Half, 0).unwrap_err();
    assert!(matches!(
        of_u1(fault),
        ComponentFault::Peripheral { fault: PeripheralFault::Undefined { .. }, .. }
    ));
}

// ---- resets ----

/// The registers are "00h with POR", and keep their values through a PUC,
/// such as a write of the watchdog's password that is wrong. SLAU144K table
/// 21-1, section 10.2.
#[test]
fn the_registers_keep_their_values_through_a_puc() {
    let mut b = bench();
    b.put(CAPD, 0x81).put(CACTL1, ctl1::CAIE).put(P1DIR, 0x01);
    b.mcu.write(0x0120, Size::Half, 0).unwrap();
    b.run_us(10);
    // PxDIR is "00h with PUC", SLAU144K table 8-2.
    assert_eq!(b.get(P1DIR), 0);
    assert_eq!((b.get(CAPD), b.get(CACTL1)), (0x81, ctl1::CAIE));
}

// ---- Timer_A ----

/// CAOUT is Timer0_A3's CCI1B, SLAS735J table 12, so the timer captures the
/// moment that CA0 crosses VCAREF, as for a slope conversion: TACCR1
/// captures TAR, counting SMCLK at 1 MHz, as CAOUT rises 120 ns after the
/// step at 300 µs, before the next count. SLAU144K sections 12.2.4 and
/// 21.2.8.
#[test]
fn timer0_a3_captures_caout_as_cci1b() {
    let mut b = bench();
    b.volts("P1.0", 0.5).put(CACTL2, ctl2::P2CA0);
    b.put(CACTL1, ctl1::CARSEL | QUARTER | ctl1::CAON);
    let stop = b.mcu.advance_to(Time::from_us(100));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    // TACCTL1: CM = rising, CCIS = CCI1B, CAP. TACTL: SMCLK, continuous,
    // TACLR.
    b.mcu.write(0x0164, Size::Half, 0x5100).unwrap();
    b.mcu.write(0x0160, Size::Half, 0x0224).unwrap();
    let stop = b.mcu.advance_to(Time::from_us(300));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    let tar = b.mcu.read(0x0170, Size::Half).unwrap();
    assert!(tar > 150, "the timer counts: {tar}");
    b.volts("P1.0", 1.0).run_us(50);
    let cctl1 = b.mcu.read(0x0164, Size::Half).unwrap();
    assert_eq!(cctl1 & 0x0001, 0x0001, "CCIFG");
    assert_eq!(b.mcu.read(0x0174, Size::Half).unwrap(), tar);
}
