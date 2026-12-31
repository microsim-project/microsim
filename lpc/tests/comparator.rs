//! The analog comparator of the LPC55S69 against the user manual, UM11126 rev
//! 2.8 chapter 39, and table 45 of the data sheet, LPC55S6x rev 2.5.

use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_core::units::Voltage;

use crate::bench::{Bench, PMC, SYSCON, config};
use crate::dma::{BYTES, CFGVALID, DMA0, ENABLESET, FROM, TO, cfg, xfercfg};

const PRESETCTRLSET2: u32 = SYSCON + 0x128;
const PRESETCTRLCLR2: u32 = SYSCON + 0x148;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const AHBCLKCTRLCLR2: u32 = SYSCON + 0x248;
const COMP_INT_CTRL: u32 = SYSCON + 0xB10;
const COMP_INT_STATUS: u32 = SYSCON + 0xB14;
const COMP: u32 = PMC + 0x50;
const PDRUNCFGSET0: u32 = PMC + 0xC0;
const PDRUNCFGCLR0: u32 = PMC + 0xC8;
const IOCON: u32 = 0x4000_1000;
const COMP_BIT: u32 = 1 << 2;
const PDEN_COMP: u32 = 1 << 13;

/// COMP (table 745).
const HYST: u32 = 1 << 1;
const VDDA: u32 = 1 << 2;
const LOWPOWER: u32 = 1 << 3;
const fn mux(positive: u32, negative: u32) -> u32 {
    positive << 4 | negative << 7
}
const fn vref(step: u32) -> u32 {
    step << 10
}
/// COMP_INT_CTRL (table 746).
const INT_ENABLE: u32 = 1;
const INT_CLEAR: u32 = 1 << 1;
const fn int_ctrl(kind: u32) -> u32 {
    kind << 2
}
/// COMP_INT_STATUS (table 747).
const STATUS: u32 = 1;
const INT_STATUS: u32 = 1 << 1;
const VAL: u32 = 1 << 2;

const ASW: u32 = 1 << 10;
const DIGIMODE: u32 = 1 << 8;
/// The supply, in volts.
const SUPPLY: f64 = 3.6;

fn at(volts: f64) -> Drive {
    Drive::Voltage(Voltage::from_uv((volts * 1e6).round() as i64))
}

/// Turn the comparator of `b` on with this COMP.
fn on(mut b: Bench, comp: u32) -> Bench {
    b.write(AHBCLKCTRLSET0, 1 << 13);
    b.write(AHBCLKCTRLSET2, COMP_BIT);
    b.write(COMP, comp);
    b.write(PDRUNCFGCLR0, PDEN_COMP);
    b
}

fn comparator(comp: u32) -> Bench {
    on(Bench::new(), comp)
}

impl Bench {
    /// Connect the pin `number` to the comparator, and have it at `volts`.
    fn input_drive(&mut self, number: u32, volts: f64) -> DriverId {
        self.write(IOCON + 4 * number, ASW);
        let driver = self.driver_add(&format!("PIO{}_{}", number / 32, number % 32));
        self.drive(driver, at(volts));
        driver
    }

    /// Whether VAL is set, once the comparator has settled.
    fn val(&mut self) -> bool {
        self.wait(Time::from_us(5)).unwrap();
        self.read(COMP_INT_STATUS) & VAL != 0
    }
}

/// Tables 743, 744 and 745: HYST and LOWPOWER are 1 after reset.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET2, COMP_BIT);
    let registers = [COMP, COMP_INT_CTRL, COMP_INT_STATUS];
    assert_eq!(registers.map(|register| b.read(register)), [0xA, 0, 0]);
}

/// Table 745: PMUX and NMUX select from the same four pins.
#[test]
fn the_comparator_compares_the_pins_that_are_selected() {
    let mut b = comparator(0);
    // Each is above those before it.
    for (step, pin) in [0, 9, 18, 46].into_iter().enumerate() {
        b.input_drive(pin, 0.5 + 0.5 * step as f64);
    }
    for positive in 1..5 {
        for negative in (1..5).filter(|&negative| negative != positive) {
            b.write(COMP, mux(positive, negative));
            assert_eq!(b.val(), positive > negative, "{positive} {negative}");
        }
    }
    assert_eq!(b.findings(), []);
}

/// Section 39.5.2 and table 745: VREF selects steps of a 31st of VDDA, on
/// either side.
#[test]
fn the_voltage_ladder_has_steps_of_a_31st_of_the_supply() {
    let mut b = comparator(0);
    let pin = b.input_drive(0, 0.0);
    for step in [1, 7, 16, 31] {
        let ladder = SUPPLY * f64::from(step) / 31.0;
        for (volts, is_above) in [(ladder - 0.01, false), (ladder + 0.01, true)] {
            b.drive(pin, at(volts));
            b.write(COMP, VDDA | vref(step) | mux(1, 0));
            assert_eq!(b.val(), is_above, "{volts} V on the positive side");
            b.write(COMP, VDDA | vref(step) | mux(0, 1));
            assert_eq!(b.val(), !is_above, "{volts} V on the negative side");
        }
    }
}

/// Table 745: with VREFINPUT at 0 the ladder is on ACMPVREF, PIO1_19.
#[test]
fn the_voltage_ladder_follows_the_reference_pin() {
    let mut b = comparator(vref(16) | mux(1, 0));
    b.input_drive(0, 1.0);
    let reference = b.input_drive(51, 2.0);
    assert!(!b.val());
    // The ladder is at 0.98 V, and then at 1.03 V.
    b.drive(reference, at(1.9));
    assert!(b.val());
    b.drive(reference, at(2.0));
    assert!(!b.val());
    // A slow slope has it follow, too.
    for step in 1..=100 {
        b.drive(reference, at(2.0 - 0.0008 * f64::from(step)));
        b.wait(Time::from_ns(200)).unwrap();
    }
    assert!(b.val());
}

/// Table 45: a hysteresis of 100 mV, which revision 0A does not have:
/// ES_LPC55S6x rev 2.9 section 3.6, CMP.1.
#[test]
fn only_revision_1b_has_a_hysteresis() {
    for (revision, switches) in [("1B", [1.76, 1.84]), ("0A", [1.79, 1.81])] {
        let mut b = Bench::with(config().revision(revision).unwrap());
        b = on(b, HYST | VDDA | mux(4, 2));
        let pin = b.input_drive(46, 1.0);
        let other = b.input_drive(9, 1.8);
        if revision == "0A" {
            b.write(IOCON + 4 * 9, 0);
        }
        assert!(!b.val());
        let [low, high] = switches;
        for (volts, is_above) in
            [(high, revision == "0A"), (1.86, true), (low, revision == "1B"), (1.74, false)]
        {
            b.drive(pin, at(volts));
            assert_eq!(b.val(), is_above, "{revision} {volts}");
        }
        // The same on the negative side.
        b.drive(pin, at(1.0));
        b.write(COMP, HYST | mux(2, 4));
        assert!(b.val());
        b.drive(pin, at(high));
        assert_eq!(b.val(), revision == "1B");
        b.drive(other, at(1.0));
        assert!(!b.val());
    }
}

/// The same against the ladder, on either side.
#[test]
fn the_hysteresis_is_around_the_voltage_ladder() {
    let ladder = SUPPLY * 16.0 / 31.0;
    for (sides, is_positive) in [(mux(1, 0), true), (mux(0, 1), false)] {
        let mut b = comparator(HYST | VDDA | vref(16) | sides);
        let pin = b.input_drive(0, 0.0);
        b.val();
        for (offset, is_above) in
            [(0.0, false), (0.04, false), (0.06, true), (-0.04, true), (-0.06, false)]
        {
            b.drive(pin, at(ladder + offset));
            assert_eq!(b.val(), is_above == is_positive, "{sides:#x} {offset}");
        }
    }
}

/// No document says what it is then.
#[test]
fn the_output_is_low_with_the_same_input_on_both_sides() {
    let mut b = comparator(VDDA | vref(16));
    b.input_drive(0, 1.0);
    for hysteresis in [0, HYST] {
        for input in [0, 1] {
            b.write(COMP, hysteresis | VDDA | vref(16) | mux(input, input));
            assert!(!b.val());
        }
    }
}

/// How long the output on PIO0_1 takes to follow a step of the input.
fn delay(comp: u32) -> u64 {
    let mut b = comparator(comp | VDDA | vref(16) | mux(1, 0));
    b.write(IOCON + 4, 7);
    let pin = b.input_drive(0, 0.0);
    b.wait(Time::from_us(10)).unwrap();
    let start = b.0.now();
    b.drive(pin, at(SUPPLY));
    b.wait(Time::from_us(5)).unwrap();
    let mut changes = b.0.sim.nets().changes_in(b.0.pad("PIO0_1").unwrap(), start..);
    let change = changes.next().unwrap();
    assert_eq!(change.to, Level::High);
    (change.time - start).as_ps() / 1000
}

/// Table 45: a tdelay of 210 ns in high speed mode and 900 ns in low power
/// mode, typical values with the largest overdrive and an input at half the
/// supply. The output changes at the next edge of the system clock, of 83 ns.
#[test]
fn the_output_follows_after_the_propagation_delay() {
    assert!((210..=294).contains(&delay(0)), "{}", delay(0));
    assert!((900..=984).contains(&delay(LOWPOWER)), "{}", delay(LOWPOWER));
}

/// The comparison changes with COMP, however long the pin has its voltage.
#[test]
fn the_delay_of_another_comparison_starts_with_it() {
    let mut b = comparator(VDDA | vref(31) | mux(1, 0));
    b.write(IOCON + 4, 7);
    b.input_drive(0, 1.8);
    b.wait(Time::from_us(10)).unwrap();
    let start = b.0.now();
    b.write(COMP, VDDA | vref(1) | mux(1, 0));
    b.wait(Time::from_us(5)).unwrap();
    let mut changes = b.0.sim.nets().changes_in(b.0.pad("PIO0_1").unwrap(), start..);
    let took = (changes.next().unwrap().time - start).as_ps() / 1000;
    assert!((210..=378).contains(&took), "{took}");
}

#[test]
fn a_pulse_within_the_delay_is_not_seen() {
    let mut b = comparator(LOWPOWER | VDDA | vref(16) | mux(1, 0));
    let pin = b.input_drive(0, 0.0);
    b.write(IOCON + 4, 7);
    b.wait(Time::from_us(10)).unwrap();
    let start = b.0.now();
    b.drive(pin, at(SUPPLY));
    b.wait(Time::from_ns(500)).unwrap();
    b.drive(pin, at(0.0));
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.0.sim.nets().changes_in(b.0.pad("PIO0_1").unwrap(), start..).count(), 0);
}

/// Table 341: CMP0_OUT is function 7 of PIO0_1 and PIO0_29.
#[test]
fn the_output_can_be_on_two_pins() {
    let mut b = comparator(VDDA | vref(16) | mux(1, 0));
    let pin = b.input_drive(0, SUPPLY);
    for output in [1, 29] {
        b.write(IOCON + 4 * output, 7);
    }
    for (volts, level) in [(SUPPLY, Level::High), (0.0, Level::Low)] {
        b.drive(pin, at(volts));
        b.val();
        assert_eq!([b.level("PIO0_1"), b.level("PIO0_29")], [level; 2]);
    }
}

/// Table 45: a tstartup of 3.3 us.
#[test]
fn the_comparator_takes_a_while_to_start() {
    let mut b = comparator(VDDA | mux(1, 0));
    b.0.sim.allow(FindingKind::Busy);
    b.input_drive(0, SUPPLY);
    b.wait(Time::from_us(3)).unwrap();
    assert_eq!(b.read(COMP_INT_STATUS), 0);
    assert_eq!(b.findings(), [(FindingKind::Busy, "a comparator that has not started yet")]);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!(b.read(COMP_INT_STATUS), VAL);
    assert_eq!(b.findings().len(), 1);
}

/// PDEN_COMP (table 311).
#[test]
fn the_comparator_is_low_without_power() {
    let mut b = comparator(VDDA | mux(1, 0));
    b.input_drive(0, SUPPLY);
    assert!(b.val());
    b.write(PDRUNCFGSET0, PDEN_COMP);
    assert!(!b.val());
    b.write(PDRUNCFGCLR0, PDEN_COMP);
    assert!(b.val());
}

/// Section 39.5.5: "The comparator can be used with the bus clock disabled".
#[test]
fn the_comparator_works_without_its_bus_clock() {
    let mut b = comparator(VDDA | vref(16) | mux(1, 0));
    let pin = b.input_drive(0, 0.0);
    b.write(IOCON + 4, 7);
    b.wait(Time::from_us(5)).unwrap();
    b.write(AHBCLKCTRLCLR2, COMP_BIT);
    b.drive(pin, at(SUPPLY));
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.level("PIO0_1"), Level::High);
    for register in [COMP, COMP_INT_CTRL] {
        assert!(b.refusal(register, 0).contains("while its clock is off"));
    }
}

/// Section 15.4.2.7 has the switch closed and the digital input off for an
/// analog input.
#[test]
fn a_pin_that_is_not_an_analog_input_is_a_finding() {
    for iocon in [0, ASW | DIGIMODE] {
        let mut b = comparator(VDDA | mux(1, 0));
        b.0.sim.allow(FindingKind::InputDisabled);
        b.input_drive(0, SUPPLY);
        b.write(IOCON, iocon);
        assert!(!b.val());
        b.wait(Time::from_us(100)).unwrap();
        assert_eq!(b.findings(), [(FindingKind::InputDisabled, "the comparator")]);
        // It works once the pin is one.
        b.write(IOCON, ASW);
        assert!(b.val());
        // And is another finding once it is not again.
        b.write(IOCON, iocon);
        assert!(!b.val());
        assert_eq!(b.findings().len(), 2);
    }
}

#[test]
fn a_floating_input_is_a_finding() {
    for comp in [VDDA | mux(1, 0), mux(1, 2), mux(2, 1), mux(2, 0)] {
        let mut b = comparator(comp);
        b.0.sim.allow(FindingKind::FloatingInput);
        b.input_drive(9, 1.0);
        for floating in [0, 51] {
            b.write(IOCON + 4 * floating, ASW);
        }
        assert!(!b.val());
        assert_eq!(b.findings(), [(FindingKind::FloatingInput, "the comparator")], "{comp:#x}");
    }
}

/// Table 746: INT_CTRL has the edges and the levels that request the interrupt.
#[test]
fn edges_and_levels_request_the_interrupt() {
    // Whether it is requested by the level before, as the output rises, as it
    // stays high and as it falls.
    let kinds = [
        (0, [false, false, false, false]),
        (1, [false, false, false, false]),
        (2, [false, true, false, false]),
        (3, [false, true, true, false]),
        (4, [false, false, false, true]),
        (5, [true, false, false, true]),
        (6, [false, true, false, true]),
        (7, [false, false, false, false]),
    ];
    for (kind, requests) in kinds {
        let mut b = comparator(VDDA | vref(16) | mux(1, 0));
        let pin = b.input_drive(0, 0.0);
        b.wait(Time::from_us(5)).unwrap();
        for (volts, requested) in [0.0, SUPPLY, SUPPLY, 0.0].into_iter().zip(requests) {
            // Off while it clears, as a level sets it again at once.
            b.write(COMP_INT_CTRL, INT_CLEAR);
            assert_eq!(b.read(COMP_INT_STATUS) & STATUS, 0);
            b.write(COMP_INT_CTRL, int_ctrl(kind));
            assert_eq!(b.read(COMP_INT_CTRL), int_ctrl(kind));
            let before = b.read(COMP_INT_STATUS) & VAL != 0;
            b.drive(pin, at(volts));
            if (volts > 0.0) != before {
                // The level before has requested it already.
                b.write(COMP_INT_CTRL, INT_CLEAR);
                b.write(COMP_INT_CTRL, if kind % 2 == 0 { int_ctrl(kind) } else { 0 });
            }
            b.val();
            b.write(COMP_INT_CTRL, int_ctrl(kind));
            assert_eq!(b.read(COMP_INT_STATUS) & STATUS != 0, requested, "{kind} {volts}");
        }
    }
}

/// Table 747: STATUS is "BEFORE interrupt enable" and INT_STATUS after it. The
/// interrupt is number 24 (table 8), and INT_CLEAR clears it.
#[test]
fn the_interrupt_needs_its_enable() {
    let edge = int_ctrl(2);
    let clear = edge | INT_ENABLE | INT_CLEAR;
    let mut b = on(Bench::counting(COMP_INT_CTRL, clear), VDDA | vref(16) | mux(1, 0));
    let pin = b.input_drive(0, 0.0);
    b.write(COMP_INT_CTRL, edge);
    b.wait(Time::from_us(5)).unwrap();
    b.drive(pin, at(SUPPLY));
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!((b.read(COMP_INT_STATUS), b.interrupts(24)), (STATUS | VAL, 0));
    b.write(COMP_INT_CTRL, edge | INT_ENABLE);
    assert_eq!(b.read(COMP_INT_STATUS), STATUS | INT_STATUS | VAL);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!((b.read(COMP_INT_STATUS), b.interrupts(24)), (VAL, 1));
    assert_eq!(b.read(COMP_INT_CTRL), edge | INT_ENABLE);
}

/// Table 304 has only resets of the chip for COMP, and NXP's `CMP_Init` changes
/// what is in it after a reset of the comparator.
#[test]
fn a_peripheral_reset_resets_the_interrupt() {
    let comp = VDDA | mux(1, 0);
    let mut b = comparator(comp);
    b.input_drive(0, SUPPLY);
    b.write(COMP_INT_CTRL, int_ctrl(2) | INT_ENABLE);
    b.val();
    b.write(PRESETCTRLSET2, COMP_BIT);
    b.write(PRESETCTRLCLR2, COMP_BIT);
    let registers = [COMP, COMP_INT_CTRL, COMP_INT_STATUS];
    assert_eq!(registers.map(|register| b.read(register)), [comp, 0, VAL]);
}

/// Table 373: COMP_OUTPUT is input 0x16 of the captures of the CTIMERs.
#[test]
fn the_output_can_be_captured() {
    const TIMER: u32 = 0x4000_8000;
    let mut b = comparator(VDDA | vref(16) | mux(1, 0));
    let pin = b.input_drive(0, 0.0);
    b.write(AHBCLKCTRLSET0, 1 << 11);
    b.write(AHBCLKCTRLSET1, 1 << 26);
    b.write(SYSCON + 0x26C, 0);
    b.write(0x4000_6020, 0x16);
    // Capture a rising edge in CR0, and start.
    b.write(TIMER + 0x28, 1);
    b.write(TIMER + 0x04, 1);
    b.wait(Time::from_us(10)).unwrap();
    b.drive(pin, at(SUPPLY));
    b.wait(Time::from_us(10)).unwrap();
    let captured = b.read(TIMER + 0x2C);
    let count = b.read(TIMER + 0x08);
    // The edge was 10 us of 12 MHz ago, less the delay.
    assert!((112..=120).contains(&(count - captured)), "{count} {captured}");
}

/// Table 738: the comparator is the hardware trigger 10 of the ADC.
#[test]
fn the_output_can_trigger_the_adc() {
    const ADC: u32 = 0x400A_0000;
    let mut b = comparator(VDDA | vref(16) | mux(1, 0));
    let pin = b.input_drive(0, 0.0);
    b.write(AHBCLKCTRLSET0, 1 << 27);
    b.write(AHBCLKCTRLSET2, 1 << 27);
    b.write(PDRUNCFGCLR0, 1 << 19);
    b.write(0x4001_30B4, 0x0007_03A2);
    b.write(SYSCON + 0x2A4, 0);
    b.write(SYSCON + 0x394, 0);
    for (offset, value) in [
        (0x20, 0x0080_0080),
        (0xF8, 1 << 24),
        (0xFC, 1 << 24),
        (0x10, 1),
        (0x100, 13),
        (0xA0 + 40, 1 << 24 | 1),
    ] {
        b.write(ADC + offset, value);
    }
    b.wait(Time::from_us(60)).unwrap();
    assert_eq!(b.read(ADC + 0xE0), 0);
    b.drive(pin, at(SUPPLY));
    b.wait(Time::from_us(60)).unwrap();
    assert_eq!(b.read(ADC + 0x300) >> 16, 0x810A);
}

/// Table 416: the comparator is the trigger input 14 of DMA0.
#[test]
fn the_output_can_trigger_a_dma() {
    let mut b = comparator(VDDA | vref(16) | mux(1, 0));
    let pin = b.input_drive(0, 0.0);
    b.dma_on();
    b.write(0x4000_60E0, 14);
    b.write(FROM, 0x5A);
    b.descriptor_set(0, FROM, TO, 0);
    // HWTRIGEN, by a rising edge.
    b.write(DMA0 + cfg(0), 1 << 1 | 1 << 4);
    b.write(DMA0 + ENABLESET, 1);
    b.write(DMA0 + xfercfg(0), CFGVALID | BYTES);
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!(b.read(TO), 0);
    b.drive(pin, at(SUPPLY));
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!(b.read(TO), 0x5A);
}

#[test]
fn what_the_comparator_has_no_model_for_is_a_fault() {
    let refusals = [
        (COMP, 1 << 16, "the filter of the comparator"),
        (COMP, mux(5, 0), "a reserved input of the comparator"),
        (COMP, mux(0, 5), "a reserved input of the comparator"),
        (COMP, 1, "a reserved bit"),
        (COMP, 1 << 15, "a reserved bit"),
        (COMP_INT_CTRL, 1 << 6, "a reserved bit"),
        (COMP_INT_STATUS, 0, "only read"),
    ];
    for (register, value, what) in refusals {
        let refused = comparator(0).refusal(register, value);
        assert!(refused.contains(what), "{refused}");
    }
}
