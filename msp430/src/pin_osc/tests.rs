//! The pin oscillator of the MSP430G2553, by its fit and at its pins, with
//! capacitors on the board. SLAU144K section 8.2.6 and SLAS735J,
//! "Pin-Oscillator Frequency – Ports Px".
//!
//! The programs stop the watchdog, select the oscillator of a pin with P1SEL2
//! at 41h or P2SEL2 at 42h, and count Timer0_A3's INCLK, which is the pin
//! oscillators', with TASSELx = 11b in continuous mode, TA0CTL at 160h. TA0R is
//! at 170h. SLAS735J tables 12 and 14.

use microsim_asm::msp430_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical, Element};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::{Capacitance, Frequency, Resistance};
use microsim_core::{ComponentFault, PeripheralFault};
use microsim_loader::{EM_MSP430, elf_parse};
use microsim_parts::passive::capacitor;

use super::{Fit, LOADS};
use crate::chip::Standalone;
use crate::chip::tests::{config, of_u1, r, standalone};

const TA0R: u32 = 0x0170;

/// P1.x's fit: 1400 kHz at 10 pF and 900 kHz at 20 pF.
fn p1() -> Fit {
    Fit::new([Frequency::from_khz(1400), Frequency::from_khz(900)])
}

fn unmodelled(fault: &PeripheralFault) -> bool {
    matches!(fault, PeripheralFault::Unmodelled { .. })
}

// ---- the fit ----

/// SLAS735J's foP1.x: 1400 kHz with CL = 10 pF, and 900 kHz with 20 pF.
#[test]
fn the_fit_passes_through_the_datasheets_frequencies() {
    let at = |load| p1().frequency(load).unwrap();
    assert_eq!(LOADS.map(at), [Frequency::from_khz(1400), Frequency::from_khz(900)]);
}

/// The period grows by the same for each picofarad, as a capacitor charges
/// through a resistor in a time that is in proportion to its capacitance:
/// 15 pF is halfway between 714.3 ns and 1111.1 ns, and 100 pF nine
/// times their difference beyond the first.
#[test]
fn the_period_grows_in_proportion_to_the_load() {
    let at = |pf| p1().frequency(Capacitance::from_pf(pf)).unwrap().as_hz();
    assert_eq!([at(15), at(100)], [1_095_652, 233_333]);
    assert_eq!(at(11), 1_326_316, "1 326 315.8 Hz, to the nearest hertz");
}

/// SLAS735J figure 10 shows loads from 10 pF to 100 pF.
#[test]
fn a_load_beyond_the_datasheets_figure_is_not_modelled() {
    let at = |af| p1().frequency(Capacitance::from_af(af));
    assert!(at(10_000_000).is_ok() && at(100_000_000).is_ok());
    assert!(unmodelled(&at(9_999_999).unwrap_err()));
    assert!(unmodelled(&at(100_000_001).unwrap_err()));
}

// ---- at the pins ----

/// The G2553 with `elf` loaded, and on the board a capacitor of each
/// `(pin, pF)` of `capacitors` and a resistor of each `(pin, ohms)` of
/// `resistors`, from the pin to ground.
fn board(elf: &[u8], capacitors: &[(&str, u64)], resistors: &[(&str, u64)]) -> Standalone {
    let mut mcu = standalone(config()).unwrap();
    mcu.load(&elf_parse(elf, EM_MSP430).unwrap()).unwrap();
    let capacitors = capacitors.iter().map(|&(pin, pf)| (pin, Some(pf), None));
    let resistors = resistors.iter().map(|&(pin, ohms)| (pin, None, Some(ohms)));
    for (n, (pin, pf, ohms)) in capacitors.chain(resistors).enumerate() {
        let ends = [mcu.pad(pin).unwrap(), mcu.rails.gnd];
        let element = match (pf, ohms) {
            (Some(pf), _) => Element::Capacitor { ends, capacitance: Capacitance::from_pf(pf) },
            (_, ohms) => {
                let resistance = Resistance::from_ohms(ohms.unwrap());
                Element::Resistor { ends, resistance }
            }
        };
        mcu.sim.component_build(format!("E{n}"), None).element_add(element);
    }
    mcu
}

/// The counts of TA0R from 505 µs to 1005 µs.
fn counted(mcu: &mut Standalone) -> u32 {
    let mut at = |us| {
        assert_eq!(mcu.advance_to(Time::from_us(us)), Ok(Stop::Deadline));
        mcu.read(TA0R, Size::Half).unwrap()
    };
    let before = at(505);
    at(1005) - before
}

/// The fault of the port that `mcu` stops with.
fn port_fault(mut mcu: Standalone) -> PeripheralFault {
    let fault = of_u1(mcu.run(10_000).unwrap_err());
    let ComponentFault::Peripheral { peripheral, fault } = fault else { panic!("{fault:?}") };
    assert!(peripheral.starts_with('P'), "{peripheral}: {fault:?}");
    fault
}

/// The oscillator of P1.0, counted at INCLK.
const COUNTS_P1_0: &[u8] = msp430_asm!(
    "mov #0x5a80, &0x0120
     bis.b #0x01, &0x0041
     mov #0x0320, &0x0160
     jmp ."
);

/// With 10 pF, P1.0 oscillates at foP1.x's 1400 kHz, 700 rises in 500 µs, and
/// with 20 pF at 900 kHz, 450. SLAS735J, "Pin-Oscillator Frequency – Ports
/// Px". Timer0_A3 counts it at INCLK, SLAS735J table 12.
#[test]
fn timer0_counts_the_oscillator_of_a_pin_at_the_frequency_its_load_sets() {
    for (pf, counts) in [(10, 700), (20, 450)] {
        let mut mcu = board(COUNTS_P1_0, &[("P1.0", pf)], &[]);
        assert_eq!(counted(&mut mcu), counts, "{pf} pF");
        assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    }
}

/// P2.0 to P2.5 have foP2.x, 1800 kHz with 10 pF: 900 rises in 500 µs.
#[test]
fn the_pins_of_p2_oscillate_at_their_own_frequency() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x01, &0x0042
         mov #0x0320, &0x0160
         jmp ."
    );
    let mut mcu = board(elf, &[("P2.0", 10)], &[]);
    assert_eq!(counted(&mut mcu), 900);
}

/// Capacitors beside each other add up, whether to ground or to VCC, which
/// a supply holds as well: two of 5 pF are the 10 pF of 1400 kHz.
#[test]
fn the_load_is_every_capacitor_on_the_pin_to_a_supply() {
    let mut mcu = standalone(config()).unwrap();
    mcu.load(&elf_parse(COUNTS_P1_0, EM_MSP430).unwrap()).unwrap();
    let pin = mcu.pad("P1.0").unwrap();
    for (reference, other) in [("C1", mcu.rails.gnd), ("C2", mcu.rails.vcc)] {
        capacitor::add(
            &mut mcu.sim.component_build(reference, None),
            [pin, other],
            Capacitance::from_pf(5),
        );
    }
    assert_eq!(counted(&mut mcu), 700);
}

/// "When the pin oscillator function is enabled, other pin configurations
/// are overwritten", SLAU144K section 8.2.6: P1DIR.0 and P1REN.0 change
/// nothing.
#[test]
fn the_oscillator_overrides_the_pins_direction_and_pull() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x01, &0x0041
         bis.b #0x01, &0x0022
         bis.b #0x01, &0x0027
         mov #0x0320, &0x0160
         jmp ."
    );
    let mut mcu = board(elf, &[("P1.0", 10)], &[]);
    assert_eq!(counted(&mut mcu), 700);
}

/// Timer0_A3's CCI2B is the pin oscillators' too, SLAS735J table 12. With
/// 100 pF, P1.0's period is 4.29 µs, so two captures of SMCLK at 8 MHz are
/// 34 counts apart. The program sets the DCO to RSELx = 13 and DCOx = 3,
/// BCSCTL1 at 57h and DCOCTL at 56h, which the test has run at 8 MHz.
#[test]
fn timer0_captures_the_oscillator_of_a_pin_at_cci2b() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x8d, &0x0057
         mov.b #0x60, &0x0056
         bis.b #0x01, &0x0041
         mov #0x5100, &0x0166
         mov #0x0220, &0x0160
     first:
         bit #1, &0x0166
         jz first
         mov &0x0176, r5
         bic #1, &0x0166
     second:
         bit #1, &0x0166
         jz second
         mov &0x0176, r6
         jmp ."
    );
    let config = config().dco_at(13, 0x60, 8_000_000);
    let mut mcu = standalone(config).unwrap();
    mcu.load(&elf_parse(elf, EM_MSP430).unwrap()).unwrap();
    let pin = mcu.pad("P1.0").unwrap();
    let ends = [pin, mcu.rails.gnd];
    capacitor::add(&mut mcu.sim.component_build("C1", None), ends, Capacitance::from_pf(100));
    assert_eq!(mcu.advance_to(Time::from_us(100)), Ok(Stop::Deadline));
    let apart = r(&mcu, 6).wrapping_sub(r(&mcu, 5));
    assert!((34..=35).contains(&apart), "{apart}");
}

/// SLAU144K section 8.2.6 gives no frequency for a pin without a load, but
/// "1 MHz to 3 MHz".
#[test]
fn a_pin_oscillator_without_a_capacitor_is_not_modelled() {
    assert!(unmodelled(&port_fault(board(COUNTS_P1_0, &[], &[]))));
}

/// A resistor on the pin changes how it charges, which the datasheet's
/// values do not cover.
#[test]
fn a_pin_oscillator_with_a_resistor_on_its_pin_is_not_modelled() {
    let mcu = board(COUNTS_P1_0, &[("P1.0", 10)], &[("P1.0", 100_000)]);
    assert!(unmodelled(&port_fault(mcu)));
}

/// SLAS735J gives P2.6 and P2.7 a frequency at 20 pF only, so no fit. P2SEL
/// gives them to the crystal after a PUC, which the program takes back.
#[test]
fn the_oscillator_of_p2_6_is_not_modelled() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         bic.b #0xc0, &0x002e
         bis.b #0x40, &0x0042
         jmp ."
    );
    assert!(unmodelled(&port_fault(board(elf, &[("P2.6", 20)], &[]))));
}

/// "Only one pin oscillator should be enabled at a time", SLAU144K section
/// 8.2.6, in one port or in two.
#[test]
fn a_second_pin_oscillator_is_undefined() {
    let in_p1 = msp430_asm!("mov #0x5a80, &0x0120\n bis.b #0x03, &0x0041\n jmp .");
    let in_p2 =
        msp430_asm!("mov #0x5a80, &0x0120\n bis.b #0x01, &0x0041\n bis.b #0x01, &0x0042\n jmp .");
    for elf in [in_p1, in_p2] {
        let loads = [("P1.0", 10), ("P1.1", 10), ("P2.0", 10)];
        let fault = port_fault(board(elf, &loads, &[]));
        assert!(matches!(fault, PeripheralFault::Undefined { .. }), "{fault:?}");
    }
}

/// A capacitor from the pin to a net that no supply holds, such as another
/// pin, is no load to ground.
#[test]
fn a_pin_oscillator_with_a_capacitor_to_another_pin_is_not_modelled() {
    let mut mcu = board(COUNTS_P1_0, &[], &[]);
    let ends = ["P1.0", "P1.1"].map(|pin| mcu.pad(pin).unwrap());
    capacitor::add(&mut mcu.sim.component_build("C1", None), ends, Capacitance::from_pf(10));
    assert!(unmodelled(&port_fault(mcu)));
}

/// Something else that pulls the pin decides how it charges too.
#[test]
fn a_pin_oscillator_whose_pin_something_else_pulls_is_not_modelled() {
    let mut mcu = board(COUNTS_P1_0, &[("P1.0", 10)], &[]);
    let net = mcu.pad("P1.0").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::PullUp);
    assert!(unmodelled(&port_fault(mcu)));
}

/// ADC10AE0.0, at 4Ah, makes P1.0 analog, which disables its Schmitt
/// trigger, the oscillator's. SLAS735J table 16.
#[test]
fn the_oscillator_of_a_pin_that_is_analog_is_not_modelled() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         bis.b #0x01, &0x004a
         bis.b #0x01, &0x0041
         jmp ."
    );
    assert!(unmodelled(&port_fault(board(elf, &[("P1.0", 10)], &[]))));
}
