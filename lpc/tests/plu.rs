//! The programmable logic unit of the LPC55S69 against the user manual, UM11126
//! rev 2.8 chapter 37.

use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};

use crate::bench::{Bench, SYSCON};

const PRESETCTRLSET2: u32 = SYSCON + 0x128;
const PRESETCTRLCLR2: u32 = SYSCON + 0x148;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const AHBCLKCTRLCLR2: u32 = SYSCON + 0x248;
const CLOCK_CTRL: u32 = SYSCON + 0xA18;
const PLU_DEGLITCH_CLK_ENA: u32 = 1 << 9;
const PLU_BIT: u32 = 1 << 20;
const IOCON: u32 = 0x4000_1000;
const DIGIMODE: u32 = 1 << 8;

const PLU: u32 = 0x4003_D000;
const OUTPUTS: u32 = PLU + 0x900;
const WAKEINT_CTRL: u32 = PLU + 0x904;
const fn input_mux(lut: u32, input: u32) -> u32 {
    PLU + 0x20 * lut + 4 * input
}
const fn truth(lut: u32) -> u32 {
    PLU + 0x800 + 4 * lut
}
const fn output_mux(output: u32) -> u32 {
    PLU + 0xC00 + 4 * output
}

/// What a LUT's input selects (table 702).
const fn lut(n: u32) -> u32 {
    6 + n
}
const fn state(n: u32) -> u32 {
    32 + n
}
const NONE: u32 = 0x3F;

/// Truth tables, where each input has the one of its own level.
const IN: [u32; 5] = [0xAAAA_AAAA, 0xCCCC_CCCC, 0xF0F0_F0F0, 0xFF00_FF00, 0xFFFF_0000];

/// WAKEINT_CTRL (table 706).
const fn filter(cycles: u32, clock: u32) -> u32 {
    cycles << 8 | clock << 10
}
const LATCH_ENABLE: u32 = 1 << 12;
const INTR_CLEAR: u32 = 1 << 13;

/// The pins of the inputs, of the clock and of the outputs, with their function
/// (table 341), counted through both ports.
const INPUT_PINS: [[(u32, u32); 6]; 2] = [
    [(13, 9), (14, 9), (17, 9), (18, 9), (19, 9), (20, 9)],
    [(63, 7), (62, 7), (61, 7), (60, 7), (59, 7), (58, 7)],
];
const CLOCK_PINS: [(u32, u32); 2] = [(21, 9), (57, 7)];
const OUTPUT_PINS: [&[(u32, u32)]; 2] = [
    &[(27, 9), (28, 9), (29, 9), (32, 9), (33, 9), (34, 9), (35, 9), (22, 9)],
    &[(50, 7), (51, 7), (52, 7), (53, 7), (54, 7), (55, 7), (56, 7)],
];

const HIGH: [Drive; 2] = [Drive::Low, Drive::High];

fn name(pin: u32) -> String {
    format!("PIO{}_{}", pin / 32, pin % 32)
}

/// A chip whose PLU has its clock.
fn plu() -> Bench {
    on(Bench::new())
}

fn on(mut b: Bench) -> Bench {
    b.write(AHBCLKCTRLSET0, 1 << 13);
    b.write(AHBCLKCTRLSET2, PLU_BIT);
    b
}

impl Bench {
    /// Have the LUT `n` give `table` of `inputs`.
    fn lut_set(&mut self, n: u32, inputs: &[u32], table: u32) {
        for (at, &source) in (0..).zip(inputs) {
            self.write(input_mux(n, at), source);
        }
        self.write(truth(n), table);
    }

    /// Have `pin` have the function of the PLU, and drive it as `is_high` says.
    fn plu_input(&mut self, (pin, function): (u32, u32), is_high: bool) -> DriverId {
        let i2c = if matches!(pin, 13 | 14) { 0x5000 } else { 0 };
        self.write(IOCON + 4 * pin, function | DIGIMODE | i2c);
        let driver = self.driver_add(&name(pin));
        self.drive(driver, HIGH[usize::from(is_high)]);
        driver
    }

    /// The first `count` inputs, which are low.
    fn plu_inputs(&mut self, count: usize) -> Vec<DriverId> {
        INPUT_PINS[0][..count].iter().map(|&pin| self.plu_input(pin, false)).collect()
    }

    fn bits_drive(&mut self, drivers: &[DriverId], bits: u32) {
        for (n, &driver) in drivers.iter().enumerate() {
            self.drive(driver, HIGH[(bits >> n & 1) as usize]);
        }
    }

    /// OUTPUTS a while later.
    fn plu_outputs(&mut self) -> u32 {
        self.wait(Time::from_us(1)).unwrap();
        self.read(OUTPUTS)
    }

    /// A clock pulse on `clock`.
    fn pulse(&mut self, clock: DriverId) {
        for drive in [Drive::High, Drive::Low] {
            self.drive(clock, drive);
            self.wait(Time::from_us(1)).unwrap();
        }
    }
}

/// Table 701: the multiplexers select nothing after reset, and a reset by
/// SYSCON gives that back.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = plu();
    let inputs = (0..26).flat_map(|n| (0..5).map(move |input| (input_mux(n, input), 0x3F, 35)));
    let tables = (0..26).map(|n| (truth(n), 0, 0x1234_5678));
    let outputs = (0..8).map(|n| (output_mux(n), 0x1F, 29));
    let registers: Vec<_> =
        inputs.chain(tables).chain(outputs).chain([(WAKEINT_CTRL, 0, 0x0700)]).collect();
    for &(register, reset, value) in &registers {
        assert_eq!(b.read(register), reset, "{register:#x}");
        b.write(register, value);
        assert_eq!(b.read(register), value, "{register:#x}");
    }
    b.write(PRESETCTRLSET2, PLU_BIT);
    b.write(PRESETCTRLCLR2, PLU_BIT);
    for (register, reset, _) in registers {
        assert_eq!(b.read(register), reset, "{register:#x}");
    }
    assert_eq!(b.read(OUTPUTS), 0);
}

/// Section 37.4: "the five LUT inputs control the select lines of the
/// multiplexer" on the truth table.
#[test]
fn a_lut_gives_the_bit_of_its_truth_table_that_the_inputs_select() {
    let mut b = plu();
    let pins = b.plu_inputs(5);
    let table = 0x9E37_79B9;
    b.lut_set(7, &[0, 1, 2, 3, 4], table);
    b.write(output_mux(2), 7);
    for bits in 0..32 {
        b.bits_drive(&pins, bits);
        assert_eq!(b.plu_outputs(), (table >> bits & 1) << 2, "{bits:#b}");
    }
    assert_eq!(b.findings(), []);
}

/// Table 341 has two pins for each input but PLU_OUT7.
#[test]
fn the_inputs_and_outputs_are_on_their_pins() {
    for (inputs, outputs) in INPUT_PINS.iter().zip(OUTPUT_PINS) {
        let mut b = plu();
        let pins: Vec<_> = inputs.iter().map(|&pin| b.plu_input(pin, false)).collect();
        for &(pin, function) in outputs {
            b.write(IOCON + 4 * pin, function);
        }
        for n in 0..6 {
            b.lut_set(n, &[n], IN[0]);
        }
        for (first, bits) in [(0, 0b10_1100), (0, 0b01_0011), (2, 0b10_1100), (2, 0b01_0011)] {
            for output in 0..8 {
                b.write(output_mux(output), (output + first) % 8);
            }
            b.bits_drive(&pins, bits);
            b.wait(Time::from_us(1)).unwrap();
            for (n, &(pin, _)) in (0..).zip(outputs) {
                let level = [Level::Low, Level::High][(bits >> ((n + first) % 8) & 1) as usize];
                assert_eq!(b.level(&name(pin)), level, "{first} {bits:#b} {}", name(pin));
            }
        }
        assert_eq!(b.findings(), []);
    }
}

/// Table 702, and figure 139: "The Input slot associated with LUT1_out is tied
/// low".
#[test]
fn a_lut_can_select_every_other_lut_and_its_own_slot_is_low() {
    let mut b = plu();
    for n in 0..26 {
        b.write(truth(n), !0);
    }
    for n in 0..26 {
        // It gives what its input 3 has.
        b.write(truth(n), IN[3]);
        b.write(output_mux(0), n);
        for source in 0..26 {
            b.write(input_mux(n, 3), lut(source));
            assert_eq!(b.read(OUTPUTS), u32::from(source != n), "{n} {source}");
        }
        b.write(input_mux(n, 3), NONE);
        assert_eq!(b.read(OUTPUTS), 0);
        b.write(truth(n), !0);
    }
}

/// Table 704: LUT0 to LUT25, the flip-flops and, by the note to table 701, a
/// low level.
#[test]
fn an_output_can_select_every_lut_and_flip_flop() {
    let mut b = plu();
    let clock = b.plu_input(CLOCK_PINS[0], false);
    for n in 0..26 {
        b.write(truth(n), !0);
        for output in 0..8 {
            b.write(output_mux(output), n);
            assert_eq!(b.read(OUTPUTS), 1 << output, "{n}");
            b.write(output_mux(output), 0x1F);
        }
        b.write(truth(n), 0);
    }
    for n in 0..4 {
        b.write(truth(n), !0);
        b.pulse(clock);
        b.write(truth(n), 0);
        for source in 26..30 {
            b.write(output_mux(5), source);
            assert_eq!(b.read(OUTPUTS), u32::from(source == 26 + n) << 5, "{n} {source}");
        }
    }
}

/// A random network against one that is worked out from the last LUT to the
/// first. The order of the LUTs is mixed, so that each can depend on any.
#[test]
fn a_network_of_all_luts_gives_what_its_tables_say() {
    let mut seed = 0x2545_F491_4F6C_DD1D_u64;
    let mut random = |below: u32| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 32) as u32 % below
    };
    for _ in 0..8 {
        let mut b = plu();
        let pins = b.plu_inputs(6);
        let mut order: Vec<u32> = (0..26).collect();
        for n in (1..26).rev() {
            order.swap(n, random(n as u32 + 1) as usize);
        }
        // Each selects from the pins and the LUTs before it.
        let network: Vec<(u32, [u32; 5], u32)> = (0..26)
            .map(|at| {
                let inputs = [(); 5].map(|()| match random(6 + at) {
                    pin @ 0..6 => pin,
                    before => lut(order[before as usize - 6]),
                });
                (order[at as usize], inputs, random(u32::MAX))
            })
            .collect();
        for &(n, inputs, table) in &network {
            b.lut_set(n, &inputs, table);
        }
        for output in 0..8 {
            b.write(output_mux(output), order[18 + output as usize]);
        }
        for _ in 0..16 {
            let bits = random(64);
            let mut levels = u64::from(bits);
            for &(n, inputs, table) in &network {
                let at = |input: usize| ((levels >> inputs[input] & 1) as u32) << input;
                let output = table >> (0..5).map(at).sum::<u32>() & 1;
                levels |= u64::from(output) << lut(n);
            }
            let expected = (0..8).map(|n| ((levels >> lut(order[18 + n]) & 1) as u32) << n).sum();
            b.bits_drive(&pins, bits);
            assert_eq!(b.plu_outputs(), expected, "{bits:#b}");
        }
        assert_eq!(b.findings(), []);
    }
}

/// Each LUT takes the one after it, against their order.
#[test]
fn a_level_goes_through_a_chain_of_all_luts() {
    let mut b = plu();
    let pins = b.plu_inputs(1);
    for n in 0..26 {
        b.lut_set(n, &[if n == 25 { 0 } else { lut(n + 1) }], IN[0]);
    }
    b.write(output_mux(0), 0);
    for bits in [1, 0, 1] {
        b.bits_drive(&pins, bits);
        assert_eq!(b.plu_outputs(), bits);
    }
}

/// Section 37.4: the outputs of LUT0 to LUT3 "can be captured in one of the
/// four state flip-flops", by the rising edge of PLU_CLKIN.
#[test]
fn the_flip_flops_make_a_counter() {
    for clock in CLOCK_PINS {
        let mut b = plu();
        let clock = b.plu_input(clock, false);
        let bits = [state(0), state(1), state(2), state(3)];
        for n in 0..4 {
            // A bit changes if all below it are high.
            let below = IN[..n as usize].iter().fold(!0, |all, &table| all & table);
            b.lut_set(n, &bits, IN[n as usize] ^ below);
            b.write(output_mux(n), 26 + n);
        }
        for count in 0..20 {
            assert_eq!(b.plu_outputs(), count % 16);
            b.drive(clock, Drive::High);
            assert_eq!(b.plu_outputs(), (count + 1) % 16);
            b.drive(clock, Drive::Low);
        }
        assert_eq!(b.findings(), []);
    }
}

/// Table 3 of the data sheet, LPC55S6x rev 2.5: "Maximum frequency on PLU clock
/// input is 25 MHz", which is more than twice the system clock here.
#[test]
fn the_flip_flops_follow_a_clock_of_25_mhz() {
    for (half, findings) in [(20, 0), (19, 9)] {
        let mut b = plu();
        b.0.sim.allow(FindingKind::ClockFrequency);
        let clock = b.plu_input(CLOCK_PINS[0], false);
        b.lut_set(0, &[state(0)], !IN[0]);
        b.lut_set(1, &[state(0), state(1)], IN[0] ^ IN[1]);
        b.write(output_mux(0), 26);
        b.write(output_mux(1), 27);
        b.write(IOCON + 4 * 28, 9);
        let start = b.0.now() + Time::from_us(1);
        let edges =
            (0..20).map(|n| (start + Time::from_ns(half * n), HIGH[usize::from(n % 2 == 0)]));
        b.drive_at(clock, edges.collect());
        b.wait(Time::from_us(5)).unwrap();
        assert_eq!(b.read(OUTPUTS), 10 % 4);
        // The second bit changes with every second rising edge, at its time.
        let changes = b.0.sim.nets().changes_in(b.0.pad("PIO0_28").unwrap(), start..);
        let times: Vec<_> = changes.map(|change| (change.time - start).as_ps() / 1000).collect();
        assert_eq!(times, [1, 3, 5, 7, 9].map(|n| 2 * half * n));
        assert_eq!(b.findings(), vec![(FindingKind::ClockFrequency, "the PLU"); findings]);
    }
}

/// Section 37.4: the flip-flops "are automatically cleared to '0'" by a reset.
#[test]
fn a_reset_clears_the_flip_flops() {
    let mut b = plu();
    let clock = b.plu_input(CLOCK_PINS[0], false);
    b.write(truth(2), !0);
    b.pulse(clock);
    b.write(output_mux(0), 28);
    assert_eq!(b.read(OUTPUTS), 1);
    b.write(IOCON + 4 * 27, 9);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!(b.level("PIO0_27"), Level::High);
    b.write(PRESETCTRLSET2, PLU_BIT);
    b.write(PRESETCTRLCLR2, PLU_BIT);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!(b.level("PIO0_27"), Level::Low);
    b.write(output_mux(0), 28);
    assert_eq!(b.read(OUTPUTS), 0);
}

/// A flip-flop takes the level from before the edge.
#[test]
fn an_input_that_changes_with_the_clock_is_taken_an_edge_later() {
    let mut b = plu();
    let pins = b.plu_inputs(1);
    let clock = b.plu_input(CLOCK_PINS[0], false);
    b.lut_set(0, &[0], IN[0]);
    b.write(output_mux(0), 26);
    b.wait(Time::from_us(1)).unwrap();
    for (data, before) in [(Drive::High, 0), (Drive::Low, 1)] {
        b.drive(pins[0], data);
        b.pulse(clock);
        assert_eq!(b.read(OUTPUTS), before);
        b.pulse(clock);
        assert_eq!(b.read(OUTPUTS), 1 - before);
    }
}

/// The LUTs can be in a loop, such as that of a latch.
#[test]
fn two_luts_make_a_latch() {
    let mut b = plu();
    let pins = b.plu_inputs(2);
    // Two NOR gates, set by the input 0 and cleared by the input 1.
    b.lut_set(20, &[1, lut(3)], !(IN[0] | IN[1]));
    b.lut_set(3, &[0, lut(20)], !(IN[0] | IN[1]));
    b.write(output_mux(0), 20);
    b.write(output_mux(1), 3);
    for (bits, outputs) in
        [(0b10, 0b10), (0b00, 0b10), (0b01, 0b01), (0b00, 0b01), (0b10, 0b10), (0b11, 0b00)]
    {
        b.bits_drive(&pins, bits);
        assert_eq!(b.plu_outputs(), outputs, "{bits:#b}");
    }
    assert_eq!(b.findings(), []);
}

/// A ring of one inverter and a LUT that passes it on. An input stops it.
#[test]
fn a_loop_that_never_settles_is_unknown() {
    let mut b = plu();
    b.0.sim.allow(FindingKind::UnknownInput);
    let pins = b.plu_inputs(1);
    b.lut_set(5, &[lut(6), 0], !IN[0] & IN[1]);
    b.lut_set(6, &[lut(5)], IN[0]);
    b.write(output_mux(0), 6);
    b.write(IOCON + 4 * 27, 9);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!((b.level("PIO0_27"), b.findings().len()), (Level::Low, 0));
    b.drive(pins[0], Drive::High);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!(b.level("PIO0_27"), Level::Unknown);
    assert_eq!(b.findings(), [(FindingKind::UnknownInput, "a loop of the PLU")]);
    b.drive(pins[0], Drive::Low);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!((b.level("PIO0_27"), b.plu_outputs()), (Level::Low, 0));
    assert_eq!(b.findings().len(), 1);
}

/// Section 37.4: "once the PLU module is configured, the PLU bus clock can be
/// shut-off", but to read OUTPUTS.
#[test]
fn the_plu_works_without_its_bus_clock() {
    let mut b = plu();
    let pins = b.plu_inputs(1);
    b.lut_set(0, &[0], !IN[0]);
    b.write(output_mux(0), 0);
    b.write(IOCON + 4 * 27, 9);
    b.write(AHBCLKCTRLCLR2, PLU_BIT);
    for bits in [0, 1, 0] {
        b.bits_drive(&pins, bits);
        b.wait(Time::from_us(1)).unwrap();
        assert_eq!(b.level("PIO0_27"), [Level::High, Level::Low][bits as usize]);
    }
    assert!(b.refusal(truth(0), 0).contains("while its clock is off"));
}

/// The kind of the finding for an input on PIO0_17 that `iocon` configures,
/// for each use of an output that depends on it, and that there is none
/// without.
fn doubtful(iocon: Option<u32>, drive: Drive, kind: FindingKind) {
    let uses: [fn(&mut Bench); 3] = [
        |b| b.write(IOCON + 4 * 27, 9),
        |b| b.write(WAKEINT_CTRL, 1),
        |b| {
            b.read(OUTPUTS);
        },
    ];
    for used in uses {
        let mut b = plu();
        b.0.sim.allow(kind);
        if let Some(iocon) = iocon {
            b.write(IOCON + 4 * 17, iocon);
        }
        let driver = b.driver_add("PIO0_17");
        b.drive(driver, drive);
        // The LUT 1 gives the same for either level, as the other input is low.
        b.lut_set(0, &[2], IN[0]);
        b.lut_set(1, &[2, NONE], IN[0] & IN[1]);
        b.write(output_mux(0), 1);
        b.wait(Time::from_us(1)).unwrap();
        used(&mut b);
        b.wait(Time::from_us(1)).unwrap();
        assert_eq!(b.findings(), []);
        b.write(output_mux(0), 0);
        used(&mut b);
        b.wait(Time::from_us(1)).unwrap();
        assert_eq!(b.findings(), [(kind, "the PLU")]);
    }
}

/// A LUT whose unknown inputs change nothing has a level.
#[test]
fn a_lut_is_unknown_only_if_its_unknown_inputs_matter() {
    let drives = [Drive::Low, Drive::High, Drive::Unknown];
    for table in [0x80, 0xFE, 0x96, 0xE8, 0xCA, 0x1B, 0x40, 0x7F] {
        let mut b = plu();
        b.0.sim.allow(FindingKind::UnknownInput);
        let pins = b.plu_inputs(3);
        b.lut_set(4, &[0, 1, 2], table);
        b.write(output_mux(0), 4);
        b.write(IOCON + 4 * 27, 9);
        for combination in 0..27 {
            let inputs = [1, 3, 9].map(|weight| combination / weight % 3);
            for (&pin, &input) in pins.iter().zip(&inputs) {
                b.drive(pin, drives[input]);
            }
            b.wait(Time::from_us(1)).unwrap();
            let is_possible = |bits: usize| {
                inputs.iter().enumerate().all(|(n, &input)| input == 2 || bits >> n & 1 == input)
            };
            let mut outputs =
                (0..8).filter(|&bits| is_possible(bits)).map(|bits| table >> bits & 1);
            let first = outputs.next().unwrap();
            let level = match outputs.all(|output| output == first) {
                true => [Level::Low, Level::High][first as usize],
                false => Level::Unknown,
            };
            assert_eq!(b.level("PIO0_27"), level, "{table:#x} {inputs:?}");
        }
    }
}

#[test]
fn an_input_without_a_clear_level_is_a_finding_if_an_output_depends_on_it() {
    doubtful(Some(9 | DIGIMODE), Drive::HighZ, FindingKind::FloatingInput);
    doubtful(Some(9 | DIGIMODE), Drive::Unknown, FindingKind::UnknownInput);
    doubtful(Some(9), Drive::High, FindingKind::InputDisabled);
    // Without a pin.
    doubtful(None, Drive::High, FindingKind::FloatingInput);
}

/// "An external clock to drive the four flip-flops must be applied" (section
/// 37.2). One whose level is not clear may have an edge.
#[test]
fn a_clock_without_a_clear_level_is_a_finding_if_a_flip_flop_changes() {
    let mut b = plu();
    b.0.sim.allow(FindingKind::FloatingInput);
    let clock = b.plu_input(CLOCK_PINS[0], false);
    b.write(output_mux(0), 26);
    b.wait(Time::from_us(1)).unwrap();
    b.drive(clock, Drive::HighZ);
    assert_eq!((b.plu_outputs(), b.findings().len()), (0, 0));
    b.drive(clock, Drive::Low);
    b.write(truth(0), !0);
    assert_eq!((b.plu_outputs(), b.findings().len()), (0, 0));
    b.drive(clock, Drive::HighZ);
    b.plu_outputs();
    assert_eq!(b.findings(), [(FindingKind::FloatingInput, "the PLU")]);
    // A clear edge has it be known again.
    b.drive(clock, Drive::Low);
    b.wait(Time::from_us(1)).unwrap();
    b.drive(clock, Drive::High);
    assert_eq!((b.plu_outputs(), b.findings().len()), (1, 1));
    // One that was high cannot rise.
    b.write(truth(0), 0);
    b.drive(clock, Drive::HighZ);
    assert_eq!((b.plu_outputs(), b.findings().len()), (1, 1));
}

/// A flip-flop keeps an unknown level that it took.
#[test]
fn a_flip_flop_that_took_an_unknown_level_is_a_finding() {
    let mut b = plu();
    b.0.sim.allow(FindingKind::UnknownInput);
    let pins = b.plu_inputs(1);
    let clock = b.plu_input(CLOCK_PINS[0], false);
    b.lut_set(0, &[0], IN[0]);
    b.wait(Time::from_us(1)).unwrap();
    b.drive(pins[0], Drive::Unknown);
    b.wait(Time::from_us(1)).unwrap();
    b.pulse(clock);
    b.drive(pins[0], Drive::Low);
    b.write(output_mux(0), 26);
    b.plu_outputs();
    assert_eq!(b.findings(), [(FindingKind::UnknownInput, "a flip-flop of the PLU")]);
}

/// The interrupt is number 52 (table 8).
const IRQ: u32 = 52;

/// A chip that disables the interrupt in WAKEINT_CTRL as it takes it, whose
/// output 3 is the input 0 of the PLU, and its driver.
fn interrupting(control: u32) -> (Bench, DriverId) {
    let mut b = on(Bench::counting(WAKEINT_CTRL, 0));
    let pins = b.plu_inputs(1);
    b.lut_set(9, &[0], IN[0]);
    b.write(output_mux(3), 9);
    b.write(WAKEINT_CTRL, control);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.interrupts(IRQ), 0);
    (b, pins[0])
}

/// Table 706: a 1 in MASK "enables the corresponding PLU Output".
#[test]
fn an_enabled_output_requests_the_interrupt() {
    for (mask, count) in [(0xF7, 0), (0x08, 1), (0xFF, 1)] {
        let (mut b, pin) = interrupting(mask);
        b.drive(pin, Drive::High);
        b.wait(Time::from_us(5)).unwrap();
        assert_eq!(b.interrupts(IRQ), count, "{mask:#x}");
    }
}

/// An output that is high is enough, also with one that is unknown.
#[test]
fn an_unknown_output_does_not_matter_beside_one_that_is_high() {
    let (mut b, pin) = interrupting(0x08);
    b.drive(pin, Drive::High);
    b.lut_set(10, &[1], IN[0]);
    b.wait(Time::from_us(5)).unwrap();
    b.write(output_mux(4), 10);
    b.write(WAKEINT_CTRL, 0x18);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!((b.interrupts(IRQ), b.findings().len()), (2, 0));
}

/// Table 706: with FILTER_MODE a pulse shorter than one, two or three cycles
/// "will be filtered-out", and one up to a cycle longer may be.
#[test]
fn the_filter_takes_out_short_pulses() {
    for (clock, period) in [(0, 1_000_000), (1, 83_334)] {
        for cycles in 1..=3 {
            let limit = period * cycles;
            for (length, count) in [(limit - 5_000, 0), (limit + period + 5_000, 1)] {
                let (mut b, pin) = interrupting(0x08 | filter(cycles as u32, clock));
                b.write(CLOCK_CTRL, PLU_DEGLITCH_CLK_ENA);
                // At several phases of the filter's clock.
                for phase in 0..7 {
                    let start = b.0.now() + Time::from_ps(10_000_000 + phase * period / 7);
                    let end = start + Time::from_ps(length);
                    b.drive_at(pin, vec![(start, Drive::High), (end, Drive::Low)]);
                    b.wait(Time::from_us(30)).unwrap();
                    b.write(WAKEINT_CTRL, 0x08 | filter(cycles as u32, clock));
                }
                assert_eq!(b.interrupts(IRQ), 7 * count, "{clock} {cycles} {length}");
            }
        }
    }
}

/// The level has to last, and not come back.
#[test]
fn the_filter_starts_again_with_each_pulse() {
    let (mut b, pin) = interrupting(0x08 | filter(3, 0));
    b.write(CLOCK_CTRL, PLU_DEGLITCH_CLK_ENA);
    let start = b.0.now() + Time::from_us(10);
    let edges = [(0, 1), (1500, 0), (2700, 1), (4200, 0)];
    b.drive_at(pin, edges.map(|(at, level)| (start + Time::from_ns(at), HIGH[level])).into());
    b.wait(Time::from_us(30)).unwrap();
    assert_eq!(b.interrupts(IRQ), 0);
}

/// Section 37.5.5: a filter of one cycle of 1 MHz "will also result in a 1-2 uS
/// delay in assertion".
#[test]
fn the_filter_delays_the_interrupt() {
    let (mut b, pin) = interrupting(0x08 | filter(1, 0));
    b.write(CLOCK_CTRL, PLU_DEGLITCH_CLK_ENA);
    b.wait(Time::from_us(5)).unwrap();
    b.drive(pin, Drive::High);
    b.wait(Time::from_ns(950)).unwrap();
    assert_eq!(b.interrupts(IRQ), 0);
    // The handler takes a few cycles of 12 MHz.
    b.wait(Time::from_us(4)).unwrap();
    assert_eq!(b.interrupts(IRQ), 1);
}

/// PLU_DEGLITCH_CLK_ENA (table 140).
#[test]
fn the_filter_does_nothing_without_its_clock() {
    let (mut b, pin) = interrupting(0x08 | filter(3, 0));
    b.drive(pin, Drive::High);
    b.wait(Time::from_us(50)).unwrap();
    assert_eq!(b.interrupts(IRQ), 0);
    b.write(CLOCK_CTRL, PLU_DEGLITCH_CLK_ENA);
    b.wait(Time::from_us(2)).unwrap();
    assert_eq!(b.interrupts(IRQ), 0);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.interrupts(IRQ), 1);
}

/// Table 706: with LATCH_ENABLE the request "will be set on the rising-edge of
/// plu_clkin whenever the raw wake-up/interrupt signal is high", and INTR_CLEAR
/// clears it within 1.5 cycles, which it reads as 1 for.
#[test]
fn the_latch_holds_the_request_until_it_is_cleared() {
    let latched = 0x08 | LATCH_ENABLE;
    let (mut b, pin) = interrupting(latched);
    let clock = b.plu_input(CLOCK_PINS[0], false);
    b.wait(Time::from_us(5)).unwrap();
    // Between two edges it counts for nothing.
    b.drive(pin, Drive::High);
    b.wait(Time::from_us(5)).unwrap();
    b.drive(pin, Drive::Low);
    b.wait(Time::from_us(5)).unwrap();
    b.pulse(clock);
    assert_eq!(b.interrupts(IRQ), 0);
    b.drive(pin, Drive::High);
    b.wait(Time::from_us(5)).unwrap();
    b.drive(clock, Drive::High);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.interrupts(IRQ), 1);
    // The handler has disabled it. It is still there without its cause.
    b.drive(pin, Drive::Low);
    b.drive(clock, Drive::Low);
    b.wait(Time::from_us(5)).unwrap();
    b.pulse(clock);
    b.write(WAKEINT_CTRL, latched);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.interrupts(IRQ), 2);
    b.write(WAKEINT_CTRL, INTR_CLEAR);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.read(WAKEINT_CTRL), INTR_CLEAR);
    b.drive(clock, Drive::High);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.read(WAKEINT_CTRL), INTR_CLEAR);
    b.drive(clock, Drive::Low);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.read(WAKEINT_CTRL), 0);
    b.write(WAKEINT_CTRL, latched);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.interrupts(IRQ), 2);
}

/// Section 37.5.5: "if the condition which initially caused the
/// wake-up/interrupt is still active after the registered request is cleared,
/// it will be set again on the next rising edge".
#[test]
fn the_latch_is_set_again_while_its_cause_lasts() {
    let latched = 0x08 | LATCH_ENABLE;
    let (mut b, pin) = interrupting(latched);
    let clock = b.plu_input(CLOCK_PINS[0], false);
    b.drive(pin, Drive::High);
    b.wait(Time::from_us(5)).unwrap();
    b.pulse(clock);
    b.write(WAKEINT_CTRL, INTR_CLEAR);
    b.pulse(clock);
    b.write(WAKEINT_CTRL, latched);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.interrupts(IRQ), 1);
    b.pulse(clock);
    assert_eq!(b.interrupts(IRQ), 2);
}

/// An edge without the cause leaves the request as it is.
#[test]
fn the_latch_stays_set_through_more_edges() {
    let latched = 0x08 | LATCH_ENABLE;
    // The handler changes nothing, and so is called again and again.
    let mut b = on(Bench::counting(WAKEINT_CTRL, latched));
    let pins = b.plu_inputs(1);
    let clock = b.plu_input(CLOCK_PINS[0], false);
    b.lut_set(9, &[0], IN[0]);
    b.write(output_mux(3), 9);
    b.write(WAKEINT_CTRL, latched);
    b.drive(pins[0], Drive::High);
    b.wait(Time::from_us(5)).unwrap();
    b.pulse(clock);
    b.drive(pins[0], Drive::Low);
    b.wait(Time::from_us(5)).unwrap();
    b.pulse(clock);
    let count = b.interrupts(IRQ);
    b.wait(Time::from_us(50)).unwrap();
    assert!(b.interrupts(IRQ) > count + 5);
}

/// The latch takes the request from before the edge, as the flip-flops do.
#[test]
fn the_latch_takes_a_flip_flop_an_edge_later() {
    let latched = 0x08 | LATCH_ENABLE;
    let (mut b, _) = interrupting(latched);
    let clock = b.plu_input(CLOCK_PINS[0], false);
    b.write(truth(0), !0);
    b.write(output_mux(3), 26);
    b.wait(Time::from_us(5)).unwrap();
    b.pulse(clock);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!((b.read(OUTPUTS), b.interrupts(IRQ)), (8, 0));
    b.pulse(clock);
    b.wait(Time::from_us(5)).unwrap();
    assert_eq!(b.interrupts(IRQ), 1);
}

#[test]
fn what_the_plu_has_no_model_for_is_a_fault() {
    let refusals = [
        (input_mux(0, 0), 36, "a reserved input of a LUT"),
        (input_mux(25, 4), 0x3E, "a reserved input of a LUT"),
        (input_mux(0, 0), 0x40, "a reserved bit"),
        (output_mux(0), 30, "a reserved source of an output"),
        (output_mux(7), 0x20, "a reserved bit"),
        (OUTPUTS, 0, "only reads"),
        (WAKEINT_CTRL, filter(0, 2), "a third clock"),
        (WAKEINT_CTRL, filter(0, 3), "a third clock"),
        (WAKEINT_CTRL, LATCH_ENABLE | filter(1, 0), "the latch"),
        (WAKEINT_CTRL, 1 << 14, "a reserved bit"),
        (PLU + 0x14, 0, "offset 0x14"),
        (truth(26), 0, "offset 0x868"),
    ];
    for (register, value, what) in refusals {
        let refused = plu().refusal(register, value);
        assert!(refused.contains(what), "{refused}");
    }
}
