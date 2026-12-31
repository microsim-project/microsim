//! PINT with INPUTMUX, and the GINTs, against the user manual, UM11126 rev 2.8.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId};

use crate::bench::{Bench, SYSCON};

const PRESETCTRLSET0: u32 = SYSCON + 0x120;
const PRESETCTRLCLR0: u32 = SYSCON + 0x140;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLCLR0: u32 = SYSCON + 0x240;
/// The clocks of INPUTMUX, IOCON, both ports, PINT and the GINTs.
const PINT_BIT: u32 = 1 << 18;
const GINT_BIT: u32 = 1 << 19;
const CLOCKS: u32 = 1 << 11 | 1 << 13 | 3 << 14 | PINT_BIT | GINT_BIT;

const PINTSEL0: u32 = 0x4000_60C0;
const NO_PIN: u32 = 0x7F;

/// The registers of table 394.
const PINT: u32 = 0x4000_4000;
const ISEL: u32 = PINT;
const IENR: u32 = PINT + 0x04;
const SIENR: u32 = PINT + 0x08;
const CIENR: u32 = PINT + 0x0C;
const IENF: u32 = PINT + 0x10;
const SIENF: u32 = PINT + 0x14;
const CIENF: u32 = PINT + 0x18;
const RISE: u32 = PINT + 0x1C;
const FALL: u32 = PINT + 0x20;
const IST: u32 = PINT + 0x24;
const PMCTRL: u32 = PINT + 0x28;
const PMSRC: u32 = PINT + 0x2C;
const PMCFG: u32 = PINT + 0x30;

/// The registers of GINT0 (table 409).
const GINT0: u32 = 0x4000_2000;
const GINT1: u32 = 0x4000_3000;
const PORT_POL0: u32 = 0x20;
const PORT_ENA0: u32 = 0x40;
const PORT_ENA1: u32 = 0x44;
const INT: u32 = 1 << 0;
const COMB: u32 = 1 << 1;
const TRIG: u32 = 1 << 2;

const DIGIMODE: u32 = 1 << 8;

/// Turn on the digital inputs of the pins `pads`, by their number through both
/// ports, which the bench drives low.
fn pins<const N: usize>(b: &mut Bench, pads: [u32; N]) -> [DriverId; N] {
    b.write(AHBCLKCTRLSET0, CLOCKS);
    pads.map(|pin| {
        let driver = b.driver_add(&format!("PIO{}_{}", pin / 32, pin % 32));
        b.drive(driver, Drive::Low);
        b.write(0x4000_1000 + 4 * pin, DIGIMODE);
        driver
    })
}

/// A chip with the pins `pads` as the inputs of PINT from 0 on.
fn inputs<const N: usize>(pads: [u32; N]) -> (Bench, [DriverId; N]) {
    let mut b = Bench::new();
    let drivers = pins(&mut b, pads);
    for (n, pin) in (0..).zip(pads) {
        b.write(PINTSEL0 + 4 * n, pin);
    }
    b.wait(Time::from_us(1)).unwrap();
    (b, drivers)
}

fn drive(b: &mut Bench, driver: DriverId, drive: Drive) {
    b.drive(driver, drive);
    b.wait(Time::from_us(1)).unwrap();
}

/// Table 374.
#[test]
fn pintsel_selects_no_pin_after_reset() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET0, CLOCKS);
    for input in 0..8 {
        assert_eq!(b.read(PINTSEL0 + 4 * input), NO_PIN);
    }
    b.write(PINTSEL0 + 4, 33);
    assert_eq!(b.read(PINTSEL0 + 4), 33);
    assert!(b.refusal(PINTSEL0, 64).contains("a pin number of 64 or more"));
}

/// Table 371: the timers' inputs, which have no model.
#[test]
fn another_input_of_inputmux_is_a_fault() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET0, CLOCKS);
    let refusal = b.refusal(0x4000_6020, 1);
    assert!(refusal.contains("INPUTMUX") && refusal.contains("TIMER0CAPTSEL0"), "{refusal}");
}

/// Section 19.6.8: "All edges are detected for all pins selected by the
/// PINTSELn registers, regardless of whether they are interrupt-enabled", and
/// "Writing ones to this register clears rising edge detection."
#[test]
fn rise_and_fall_hold_the_edges_of_the_selected_pins() {
    let (mut b, [first, second]) = inputs([5, 32 + 9]);
    assert_eq!((b.read(RISE), b.read(FALL)), (0, 0));
    drive(&mut b, first, Drive::High);
    assert_eq!((b.read(RISE), b.read(FALL)), (1, 0));
    drive(&mut b, second, Drive::High);
    drive(&mut b, first, Drive::Low);
    assert_eq!((b.read(RISE), b.read(FALL)), (3, 1));
    b.write(RISE, 1);
    assert_eq!((b.read(RISE), b.read(FALL)), (2, 1));
    b.write(FALL, 1);
    assert_eq!((b.read(RISE), b.read(FALL)), (2, 0));
    assert_eq!(b.read(IST), 0);
}

/// Two changes between two accesses.
#[test]
fn a_pulse_leaves_both_edges() {
    let (mut b, [pin]) = inputs([5]);
    b.drive(pin, Drive::High);
    b.wait(Time::from_ns(1)).unwrap();
    b.drive(pin, Drive::Low);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!((b.read(RISE), b.read(FALL)), (1, 1));
}

/// Tables 396 to 401.
#[test]
fn the_enables_have_registers_to_set_and_to_clear_their_bits() {
    let (mut b, []) = inputs([]);
    for (enable, set, clear) in [(IENR, SIENR, CIENR), (IENF, SIENF, CIENF)] {
        b.write(enable, 0x0F);
        b.write(set, 0x30);
        assert_eq!(b.read(enable), 0x3F);
        b.write(clear, 0x03);
        assert_eq!(b.read(enable), 0x3C);
        assert!(b.refusal(enable, 0x100).contains("a reserved bit"));
    }
}

/// Table 404, for edges: "Read 1: Interrupt is being requested", and "Write 1
/// (edge-sensitive): Clear rising- and falling-edge detection for this pin."
#[test]
fn ist_has_the_enabled_edges_and_clears_them() {
    let (mut b, [pin, other]) = inputs([5, 6]);
    b.write(SIENR, 1);
    b.write(SIENF, 2);
    drive(&mut b, pin, Drive::High);
    drive(&mut b, other, Drive::High);
    assert_eq!(b.read(IST), 1);
    b.write(IST, 1);
    assert_eq!((b.read(IST), b.read(RISE)), (0, 2));
    drive(&mut b, pin, Drive::Low);
    drive(&mut b, other, Drive::Low);
    assert_eq!(b.read(IST), 2);
}

/// Tables 399 and 404, for levels: IENF is the active level, and "Write 1
/// (level-sensitive): Switch the active level for this pin".
#[test]
fn a_level_interrupt_lasts_as_long_as_the_level() {
    let (mut b, [pin]) = inputs([5]);
    b.write(ISEL, 1);
    b.write(IENF, 1);
    b.write(IENR, 1);
    assert_eq!(b.read(IST), 0);
    drive(&mut b, pin, Drive::High);
    assert_eq!(b.read(IST), 1);
    b.write(IST, 1);
    assert_eq!((b.read(IST), b.read(IENF)), (0, 0));
    drive(&mut b, pin, Drive::Low);
    assert_eq!(b.read(IST), 1);
}

/// The fields of PMSRC and PMCFG for the slices from 0 on: their inputs, their
/// conditions, and the slices that end a product term.
fn pattern(b: &mut Bench, slices: &[(u32, u32)], endpoints: u32) {
    let field = |of: fn(&(u32, u32)) -> u32| {
        let fields = slices.iter().map(of).chain([0; 8]).take(8).zip(0..);
        fields.fold(0, |register, (field, n)| register | field << (8 + 3 * n))
    };
    let unused = (slices.len()..8).fold(0, |unused, n| unused | CONSTANT_0 << (8 + 3 * n));
    b.write(PMSRC, field(|slice| slice.0));
    b.write(PMCFG, field(|slice| slice.1) | unused | endpoints);
    b.write(PMCTRL, 1);
}

fn matches(b: &mut Bench) -> u32 {
    b.read(PMCTRL) >> 24
}

/// CFG of table 407.
const STICKY_RISE: u32 = 1;
const STICKY_FALL: u32 = 2;
const STICKY_EDGE: u32 = 3;
const HIGH: u32 = 4;
const LOW: u32 = 5;
const CONSTANT_0: u32 = 6;
const EVENT: u32 = 7;

/// The example of section 19.5.2.1, but for the edge: IN0 and not IN1, or IN1
/// and IN2, or IN0 and not IN2 and not IN3.
#[test]
fn the_pattern_match_ends_a_product_term_at_an_endpoint() {
    let (mut b, [in0, in1, in2, in3]) = inputs([0, 1, 3, 4]);
    let slices = [(0, HIGH), (1, LOW), (1, HIGH), (2, HIGH), (0, HIGH), (2, LOW), (3, LOW)];
    pattern(&mut b, &slices, 1 << 1 | 1 << 3 | 1 << 6);
    assert_eq!(matches(&mut b), 0);
    drive(&mut b, in0, Drive::High);
    assert_eq!(matches(&mut b), 1 << 1 | 1 << 6);
    drive(&mut b, in3, Drive::High);
    assert_eq!(matches(&mut b), 1 << 1);
    drive(&mut b, in1, Drive::High);
    assert_eq!(matches(&mut b), 0);
    drive(&mut b, in2, Drive::High);
    assert_eq!(matches(&mut b), 1 << 3);
    // Table 405: with SEL_PMATCH clear, nothing matches.
    b.write(PMCTRL, 0);
    assert_eq!(b.read(PMCTRL), 0);
}

/// Table 407: "Bit slice 7 is automatically considered a product end point",
/// and a condition of 0 is "Constant HIGH".
#[test]
fn slice_7_always_ends_a_term() {
    let (mut b, []) = inputs([]);
    pattern(&mut b, &[(0, 0); 8], 0);
    assert_eq!(matches(&mut b), 1 << 7);
}

/// Table 407 and the remark of section 19.6.12: "Writing any value to either
/// the PMCFG register or the PMSRC register, or disabling the pattern-match
/// feature [...] will erase all edge-detect history."
#[test]
fn a_sticky_edge_lasts_until_the_pattern_is_written() {
    let (mut b, [pin]) = inputs([5]);
    let slices = [(0, STICKY_RISE), (0, STICKY_FALL), (0, STICKY_EDGE)];
    pattern(&mut b, &slices, 7);
    drive(&mut b, pin, Drive::High);
    assert_eq!(matches(&mut b), 0b101);
    drive(&mut b, pin, Drive::Low);
    assert_eq!(matches(&mut b), 0b111);
    let source = b.read(PMSRC);
    b.write(PMSRC, source);
    assert_eq!(matches(&mut b), 0);
    drive(&mut b, pin, Drive::High);
    assert_eq!(matches(&mut b), 0b101);
    b.write(PMCTRL, 0);
    b.write(PMCTRL, 1);
    assert_eq!(matches(&mut b), 0);
}

/// Counts at 0x20000000 the interrupts of each exception number, in words, and
/// has each write the word at 0x20000004 to the address at 0x20000000.
fn counter() -> Bench {
    Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 14, 4, 0
            .rept 48
            .word handler
            .endr
            .thumb_func
        main:
            ldr r0, =0xE000E100
            mov r1, #0xFC
            str r1, [r0]
            mov r1, #0xF
            str r1, [r0, #4]
            b .
            .thumb_func
        handler:
            mrs r0, ipsr
            ldr r1, =0x20000000
            ldr r2, [r1, r0, lsl #2]
            add r2, #1
            str r2, [r1, r0, lsl #2]
            ldr r2, [r1]
            ldr r3, [r1, #4]
            str r3, [r2]
            ldr r3, [r2]
            bx lr
        "
    ))
}

/// Have the handler of [`counter`] write `value` to `addr`.
fn acknowledges(b: &mut Bench, addr: u32, value: u32) {
    b.wait(Time::from_us(10)).unwrap();
    b.write(0x2000_0000, addr);
    b.write(0x2000_0004, value);
}

/// How often it ran for `irq`.
fn count(b: &mut Bench, irq: u32) -> u32 {
    b.wait(Time::from_us(20)).unwrap();
    b.read(0x2000_0000 + 4 * (16 + irq))
}

/// Section 19.3: "interrupts #4 through #7 for pin interrupts 0 to 3, and 32
/// through 35 for pin interrupts 4 through 7".
#[test]
fn each_input_has_an_interrupt_of_its_own() {
    let mut b = counter();
    acknowledges(&mut b, IST, 0xFF);
    let [pin] = pins(&mut b, [5]);
    b.write(IENR, 0xFF);
    for (input, irq) in (0..).zip([4, 5, 6, 7, 32, 33, 34, 35]) {
        b.write(PINTSEL0 + 4 * input, 5);
        drive(&mut b, pin, Drive::High);
        assert_eq!(count(&mut b, irq), 1, "input {input}");
        drive(&mut b, pin, Drive::Low);
        b.write(PINTSEL0 + 4 * input, NO_PIN);
    }
}

/// Table 407: "This bit is cleared after one clock cycle", so that it requests
/// one interrupt, at each edge. Figures 61 and 62: only within the level.
#[test]
fn a_non_sticky_edge_requests_one_interrupt() {
    let mut b = counter();
    // Which changes nothing.
    acknowledges(&mut b, PINTSEL0 + 4 * 7, NO_PIN);
    let [level, edge] = pins(&mut b, [0, 1]);
    b.write(PINTSEL0, 0);
    b.write(PINTSEL0 + 4, 1);
    pattern(&mut b, &[(0, HIGH), (1, EVENT)], 1 << 1);
    drive(&mut b, edge, Drive::High);
    drive(&mut b, edge, Drive::Low);
    drive(&mut b, level, Drive::High);
    assert_eq!(count(&mut b, 5), 0);
    drive(&mut b, edge, Drive::High);
    assert_eq!(count(&mut b, 5), 1);
    drive(&mut b, edge, Drive::Low);
    assert_eq!(count(&mut b, 5), 2);
}

/// Table 405.
#[test]
fn the_event_to_the_cores_is_a_fault() {
    let (mut b, []) = inputs([]);
    assert!(b.refusal(PMCTRL, 2).contains("ENA_RXEV"));
}

/// Section 18.4: "Multiplexer inputs from external pins work independently of
/// any other function assigned to the pin as long as no analog function is
/// enabled." Without its digital input the pin tells PINT nothing.
#[test]
fn a_pin_interrupt_without_the_digital_input_is_a_finding() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET0, CLOCKS);
    b.0.sim.allow(FindingKind::InputDisabled);
    b.write(PINTSEL0, 4);
    b.write(IENR, 1);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!(b.findings(), [(FindingKind::InputDisabled, "PINT")]);
}

/// A level that no pin gives.
#[test]
fn a_level_interrupt_without_a_pin_is_a_fault() {
    let (mut b, []) = inputs([]);
    b.write(ISEL, 1);
    b.write(IENR, 1);
    let fault = b.wait(Time::from_us(1)).unwrap_err().to_string();
    assert!(fault.contains("an input without a pin"), "{fault}");
}

/// Section 19.3: "Enable the clock to the pin interrupt register block".
#[test]
fn a_pin_interrupt_without_its_clock_is_a_fault() {
    let (mut b, [pin]) = inputs([5]);
    b.write(AHBCLKCTRLCLR0, PINT_BIT);
    drive(&mut b, pin, Drive::High);
    drive(&mut b, pin, Drive::Low);
    b.write(AHBCLKCTRLSET0, PINT_BIT);
    assert_eq!(b.read(RISE), 0);
    b.write(IENR, 1);
    b.write(AHBCLKCTRLCLR0, PINT_BIT);
    b.drive(pin, Drive::High);
    let fault = b.wait(Time::from_us(1)).unwrap_err().to_string();
    assert!(fault.contains("while the clock of PINT is off"), "{fault}");
}

/// Section 4.5.6: PRESETCTRL0 has a bit for PINT and for INPUTMUX.
#[test]
fn presetctrl_resets_pint_and_inputmux() {
    let (mut b, [pin]) = inputs([5]);
    b.write(IENR, 1);
    drive(&mut b, pin, Drive::High);
    b.write(PRESETCTRLSET0, PINT_BIT | 1 << 11);
    b.write(PRESETCTRLCLR0, PINT_BIT | 1 << 11);
    assert_eq!([IENR, RISE, FALL, IST].map(|register| b.read(register)), [0; 4]);
    assert_eq!(b.read(PINTSEL0), NO_PIN);
}

/// Tables 410 to 412: without COMB any one of the enabled pins, active by its
/// polarity, sets INT, which "is cleared by writing a one to it".
#[test]
fn any_pin_of_a_group_sets_int() {
    let mut b = Bench::new();
    let [high, low] = pins(&mut b, [4, 32 + 4]);
    b.drive(low, Drive::High);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!(b.read(GINT0 + PORT_POL0), u32::MAX);
    b.write(GINT0 + PORT_POL0 + 4, !(1 << 4));
    b.write(GINT0 + PORT_ENA0, 1 << 4);
    b.write(GINT0 + PORT_ENA1, 1 << 4);
    assert_eq!(b.read(GINT0), 0);
    drive(&mut b, high, Drive::High);
    assert_eq!(b.read(GINT0), INT);
    b.write(GINT0, INT);
    assert_eq!(b.read(GINT0), 0);
    // The group is active already.
    drive(&mut b, low, Drive::Low);
    assert_eq!(b.read(GINT0), 0);
    drive(&mut b, high, Drive::Low);
    drive(&mut b, low, Drive::High);
    drive(&mut b, low, Drive::Low);
    assert_eq!(b.read(GINT0), INT);
}

/// Table 410: "An interrupt is generated when all enabled bits are active."
#[test]
fn all_pins_of_a_group_set_int_with_comb() {
    let mut b = Bench::new();
    let [first, second] = pins(&mut b, [4, 32 + 4]);
    b.write(GINT1, COMB);
    b.write(GINT1 + PORT_ENA0, 1 << 4);
    b.write(GINT1 + PORT_ENA1, 1 << 4);
    drive(&mut b, first, Drive::High);
    assert_eq!(b.read(GINT1), COMB);
    drive(&mut b, second, Drive::High);
    assert_eq!(b.read(GINT1), COMB | INT);
}

/// Table 410, TRIG: "Level-triggered".
#[test]
fn a_level_triggered_group_sets_int_again() {
    let mut b = Bench::new();
    let [pin] = pins(&mut b, [4]);
    b.write(GINT0, TRIG);
    b.write(GINT0 + PORT_ENA0, 1 << 4);
    drive(&mut b, pin, Drive::High);
    b.write(GINT0, TRIG | INT);
    assert_eq!(b.read(GINT0), TRIG | INT);
    drive(&mut b, pin, Drive::Low);
    b.write(GINT0, TRIG | INT);
    assert_eq!(b.read(GINT0), TRIG);
}

/// Table 8: interrupts 2 and 3.
#[test]
fn each_group_has_an_interrupt_of_its_own() {
    for (gint, irq) in [(GINT0, 2), (GINT1, 3)] {
        let mut b = counter();
        acknowledges(&mut b, gint, INT);
        let [pin] = pins(&mut b, [4]);
        b.write(gint + PORT_ENA0, 1 << 4);
        drive(&mut b, pin, Drive::High);
        assert_eq!(count(&mut b, irq), 1);
        assert_eq!(count(&mut b, 5 - irq), 0);
    }
}

/// Section 20.2: "enable the clock to both the GROUP0 and GROUP1 register
/// interfaces".
#[test]
fn a_group_interrupt_without_its_clock_is_a_fault() {
    let mut b = Bench::new();
    let [pin] = pins(&mut b, [4]);
    b.write(GINT0 + PORT_ENA0, 1 << 4);
    b.write(AHBCLKCTRLCLR0, GINT_BIT);
    b.drive(pin, Drive::High);
    let fault = b.wait(Time::from_us(1)).unwrap_err().to_string();
    assert!(fault.contains("while the clock of GINT is off"), "{fault}");
}
