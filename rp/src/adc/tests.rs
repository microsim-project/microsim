//! The sections and tables are those of the RP2040-datasheet build
//! 4c5ccacb2c2f. The chip has its system clock and `clk_adc` from the USB PLL,
//! both at 48 MHz, so that a cycle of one is a cycle of the other.

use microsim_arm::Cpu;
use microsim_arm::mcu::{Mcu, Standalone};
use microsim_arm::scs::exception::IRQ0;
use microsim_core::chip::MachineBuilder;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Crystal, NetId, Rails};
use microsim_core::sim::{Quantity, Sim, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

use crate::rp2040::Config;
use crate::tests::{code, config, crystal_add, in_u1, release, rom_with};

const ADC: u32 = 0x4004_C000;
// The offsets of table 588.
const CS: u32 = 0x00;
const RESULT: u32 = 0x04;
const FCS: u32 = 0x08;
const FIFO: u32 = 0x0C;
const DIV: u32 = 0x10;
const INTR: u32 = 0x14;
const INTE: u32 = 0x18;
const INTF: u32 = 0x1C;
const INTS: u32 = 0x20;
/// The alias for the atomic set (section 2.1.2).
const SET: u32 = 0x2000;
/// The alias for the atomic clear.
const CLEAR: u32 = 0x3000;

// CS (table 589).
const READY: u32 = 1 << 8;
const START_MANY: u32 = 1 << 3;
const START_ONCE: u32 = 1 << 2;
const TS_EN: u32 = 1 << 1;
const EN: u32 = 1 << 0;

// FCS (table 591).
const OVER: u32 = 1 << 11;
const UNDER: u32 = 1 << 10;
const FULL: u32 = 1 << 9;
const EMPTY: u32 = 1 << 8;
const DREQ_EN: u32 = 1 << 3;
const SHIFT: u32 = 1 << 1;
const FCS_EN: u32 = 1 << 0;

const CLK_ADC_CTRL: u32 = 0x4000_8060;
const PLL_USB: u32 = 0x4002_C000;
const DMA: u32 = 0x5000_0000;
const SRAM: u32 = 0x2000_0000;

/// The cycles from a write that starts a conversion to its result: one to the
/// next edge of `clk_adc`, 7 more to the conversion, and its 96.
const TO_RESULT: u64 = 104;
/// Those to READY, 7 after the result.
const TO_READY: u64 = TO_RESULT + 7;

/// The ROM's code: wfi, and a branch back to it. A core that sleeps lets time
/// pass by single cycles.
const SLEEP: [u8; 4] = [0x30, 0xBF, 0xFD, 0xE7];

/// The results of the pins' voltages in [`ready`], of 3.3 V in 4096 steps.
const CODES: [u32; 4] = [372, 745, 1117, 1489];

/// AINSEL, in CS.
fn ainsel(input: u32) -> u32 {
    input << 12
}

/// RROBIN, in CS.
fn rrobin(inputs: u32) -> u32 {
    inputs << 16
}

/// THRESH, in FCS.
fn thresh(samples: u32) -> u32 {
    samples << 24
}

fn unmodelled(what: &'static str) -> Fault {
    in_u1(ComponentFault::Peripheral {
        peripheral: "ADC".into(),
        fault: PeripheralFault::Unmodelled { what },
    })
}

fn read(chip: &mut Standalone, register: u32) -> u32 {
    chip.read(ADC + register, Size::Word).unwrap()
}

fn write(chip: &mut Standalone, register: u32, value: u32) {
    chip.write(ADC + register, Size::Word, value).unwrap();
}

/// LEVEL, in FCS.
fn level(chip: &mut Standalone) -> u32 {
    read(chip, FCS) >> 16 & 0xF
}

fn run(chip: &mut Standalone, cycles: u64) {
    let to = chip.time_of_cycle(chip.cycles() + cycles);
    chip.advance_to(to).unwrap();
}

/// A simulation with supplies of 3.3 V.
fn sim() -> (Sim, Rails) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    (sim, rails)
}

/// The chip that `builder` builds in `sim`, with its clocks running and the ADC
/// and the DMA out of reset.
fn build((mut sim, rails): (Sim, Rails), builder: MachineBuilder<Cpu>) -> Standalone {
    let id = builder.rails(rails).build(&mut sim).unwrap();
    let mut chip = Standalone { sim, id, rails };
    crystal_add(&mut chip, Crystal::new(Frequency::from_mhz(12)));
    // XOSC's STARTUP and CTRL.
    chip.write(0x4002_400C, Size::Word, 1).unwrap();
    chip.write(0x4002_4000, Size::Word, 0xFAB_AA0).unwrap();
    let start = chip.now();
    chip.advance_to(start + Time::from_us(22)).unwrap();
    release(&mut chip, "PLL_USB");
    // Section 2.18.3: 48 MHz as "12MHz * 100 = 1200MHz / 5 / 5".
    for (register, value) in [(0x8, 100), (0xC, 5 << 16 | 5 << 12), (0x4, 0x04)] {
        chip.write(PLL_USB + register, Size::Word, value).unwrap();
    }
    crate::tests::pll_lock(&mut chip);
    // clk_adc starts a cycle of the ring oscillator before the system clock
    // changes to the PLL, so that their edges do not fall together.
    chip.write(CLK_ADC_CTRL, Size::Word, 1 << 11).unwrap();
    run(&mut chip, 1);
    // CLK_SYS_CTRL: the USB PLL as the auxiliary source, and then that.
    chip.write(0x4000_803C, Size::Word, 1 << 5).unwrap();
    chip.write(0x4000_803C, Size::Word, 1 << 5 | 1).unwrap();
    release(&mut chip, "ADC");
    release(&mut chip, "DMA");
    run(&mut chip, 2);
    chip
}

/// What the chip is built from, with [`SLEEP`] in its ROM.
fn asleep() -> Config {
    config(&rom_with(&SLEEP))
}

fn chip() -> Standalone {
    build(sim(), Mcu::builder("U1", asleep()))
}

fn pin(chip: &Standalone, input: usize) -> NetId {
    chip.pad(["GPIO26", "GPIO27", "GPIO28", "GPIO29"][input]).unwrap()
}

/// A chip whose ADC is ready, with 0.3 V, 0.6 V, 0.9 V and 1.2 V on the pins of
/// inputs 0 to 3.
fn ready() -> Standalone {
    let mut chip = chip();
    for (input, volts) in [0.3, 0.6, 0.9, 1.2].into_iter().enumerate() {
        let (net, gnd) = (pin(&chip, input), chip.rails.gnd);
        chip.sim.source_add(net, gnd, volts);
    }
    write(&mut chip, CS, EN);
    run(&mut chip, 13);
    assert_eq!(read(&mut chip, CS), EN | READY);
    chip
}

/// Convert `input` once, and return the result.
fn convert(chip: &mut Standalone, input: u32) -> u32 {
    write(chip, CS, EN | TS_EN | ainsel(input) | START_ONCE);
    run(chip, TO_READY);
    assert_eq!(read(chip, CS) & READY, READY);
    read(chip, RESULT)
}

/// Every sample in the FIFO, oldest first.
fn drain(chip: &mut Standalone) -> Vec<u32> {
    let mut samples = Vec::new();
    while read(chip, FCS) & EMPTY == 0 {
        samples.push(read(chip, FIFO));
    }
    samples
}

// ---- the clock and the power-up ----

/// READY rises a few cycles after EN is set, and falls with it.
///
/// Section 4.9.2: "After a few clock cycles, CS.READY will go high, indicating
/// the ADC is ready to start its first conversion." It does not say how many:
/// it was 11 to 13 on an RP2040 B1. The model has 12, from the edge after the
/// write.
#[test]
fn the_adc_is_ready_a_few_cycles_after_it_is_enabled() {
    let mut chip = chip();
    write(&mut chip, CS, EN);
    assert_eq!(read(&mut chip, CS), EN);
    run(&mut chip, 12);
    assert_eq!(read(&mut chip, CS), EN);
    run(&mut chip, 1);
    assert_eq!(read(&mut chip, CS), EN | READY);
    write(&mut chip, CS, 0);
    assert_eq!(read(&mut chip, CS), 0);
}

/// Section 4.9.2: "The ADC requires a 48 MHz clock (clk_adc)" and "The clock
/// must be set up correctly before enabling the ADC."
#[test]
fn enabling_the_adc_needs_a_clk_adc_of_48_mhz() {
    let mut chip = chip();
    let what = "enabling the ADC without a clk_adc of 48 MHz";
    chip.write(CLK_ADC_CTRL, Size::Word, 0).unwrap();
    assert_eq!(chip.write(ADC + CS, Size::Word, EN), Err(unmodelled(what)));
    // The crystal's 12 MHz (table 232: AUXSRC 3).
    chip.write(CLK_ADC_CTRL, Size::Word, 3 << 5).unwrap();
    chip.write(CLK_ADC_CTRL, Size::Word, 3 << 5 | 1 << 11).unwrap();
    assert_eq!(chip.write(ADC + CS, Size::Word, EN), Err(unmodelled(what)));
    // TS_EN alone starts nothing that needs the clock.
    assert_eq!(chip.write(ADC + CS, Size::Word, TS_EN), Ok(()));
}

/// The datasheet does not say what a conversion does then.
#[test]
fn clk_adc_cannot_change_while_the_adc_is_enabled() {
    let mut chip = ready();
    let what = "a change of clk_adc while the ADC is enabled";
    let fault = in_u1(ComponentFault::Peripheral {
        peripheral: "CLOCKS".into(),
        fault: PeripheralFault::Unmodelled { what },
    });
    assert_eq!(chip.write(CLK_ADC_CTRL, Size::Word, 0), Err(fault));
    write(&mut chip, CS, 0);
    assert_eq!(chip.write(CLK_ADC_CTRL, Size::Word, 0), Ok(()));
}

/// Table 589, READY: "1 if the ADC is ready to start a new conversion." What a
/// start does before, the datasheet does not say. On an RP2040 B1, START_ONCE
/// in the write that set EN gave no sample.
#[test]
fn start_once_before_the_adc_is_ready_does_nothing() {
    let mut chip = chip();
    write(&mut chip, FCS, FCS_EN);
    write(&mut chip, CS, EN | START_ONCE);
    write(&mut chip, CS, EN | START_ONCE);
    run(&mut chip, 13);
    assert_eq!(read(&mut chip, CS), EN | READY);
    run(&mut chip, 200);
    assert_eq!(level(&mut chip), 0);
}

/// As above, for what is not measured: START_MANY, and a start without EN.
#[test]
fn start_many_before_the_adc_is_ready_faults() {
    let mut chip = chip();
    let what = "a start of the ADC in the write that enables it";
    assert_eq!(chip.write(ADC + CS, Size::Word, EN | START_MANY), Err(unmodelled(what)));
    let what = "a start of the ADC without EN in CS";
    for start in [START_ONCE, START_MANY] {
        assert_eq!(chip.write(ADC + CS, Size::Word, start), Err(unmodelled(what)));
    }
    write(&mut chip, CS, EN);
    let what = "START_MANY of the ADC before it is ready";
    assert_eq!(chip.write(ADC + CS, Size::Word, EN | START_MANY), Err(unmodelled(what)));
}

// ---- one-shot conversions ----

/// Section 4.9.2.1: "Writing a 1 to CS.START_ONCE will immediately start a new
/// conversion. CS.READY will go low, to show that a conversion is currently in
/// progress. After 96 cycles of clk_adc, CS.READY will go high. The 12-bit
/// conversion result is available in RESULT." Table 589: START_ONCE is
/// "Self-clearing". On an RP2040 B1 READY was low for 14 cycles more, and the
/// model has 7 on each side of the conversion.
#[test]
fn a_one_shot_conversion_takes_96_cycles() {
    let mut chip = ready();
    write(&mut chip, SET + CS, START_ONCE);
    assert_eq!(read(&mut chip, CS), EN);
    run(&mut chip, TO_RESULT - 1);
    assert_eq!((read(&mut chip, CS), read(&mut chip, RESULT)), (EN, 0));
    run(&mut chip, 1);
    assert_eq!((read(&mut chip, CS), read(&mut chip, RESULT)), (EN, CODES[0]));
    run(&mut chip, TO_READY - TO_RESULT - 1);
    assert_eq!(read(&mut chip, CS), EN);
    run(&mut chip, 1);
    assert_eq!(read(&mut chip, CS), EN | READY);
    // One conversion, and no more.
    run(&mut chip, 1000);
    assert_eq!(read(&mut chip, CS), EN | READY);
}

/// Section 4.9.2.1: AINSEL 0 to 3 "selects the ADC input on GPIO" 26 to 29. The
/// SDK selects the input before it starts a conversion.
#[test]
fn ainsel_selects_the_pin() {
    let mut chip = ready();
    for input in 0..4 {
        assert_eq!(convert(&mut chip, input), CODES[input as usize]);
    }
    assert!(chip.sim.findings().is_empty());
    let what = "an input that the ADC does not have";
    for input in 5..8 {
        let written = chip.write(ADC + CS, Size::Word, EN | ainsel(input));
        assert_eq!(written, Err(unmodelled(what)));
    }
}

/// The result is of 12 bits, from 0 at ground to 4095 at the supply and above.
#[test]
fn the_result_goes_from_0_at_ground_to_4095_at_the_supply() {
    let mut chip = chip();
    write(&mut chip, CS, EN);
    run(&mut chip, 10);
    let (net, gnd) = (pin(&chip, 0), chip.rails.gnd);
    let source = chip.sim.source_add(net, gnd, 0.0);
    let step = 3.3 / 4096.0;
    let volts = [(-0.1, 0), (0.0, 0), (step, 1), (1.65, 2048), (3.3 - step, 4095), (3.4, 4095)];
    for (volts, code) in volts {
        chip.sim.source_set(source, volts);
        assert_eq!(convert(&mut chip, 0), code, "{volts} V");
    }
}

/// Section 4.9.2.7: "The ADC supply is separated out on its own pin". That is
/// pin 43 (table 642).
#[test]
fn the_adc_measures_against_adc_avdd() {
    let (mut sim, rails) = sim();
    let avdd = sim.net_add("ADC_VREF");
    sim.source_add(avdd, rails.gnd, 3.0);
    let mut chip = build((sim, rails), Mcu::builder("U1", asleep()).supply("43", avdd));
    let net = pin(&chip, 0);
    chip.sim.source_add(net, rails.gnd, 1.5);
    write(&mut chip, CS, EN);
    run(&mut chip, 13);
    assert_eq!(convert(&mut chip, 0), 2048);
}

/// A pin that nothing drives has no voltage to convert. Its pull-down, which a
/// pad has after reset (table 339), gives it one.
#[test]
fn a_conversion_of_a_floating_pin_is_a_finding() {
    let mut chip = chip();
    chip.sim.allow(FindingKind::FloatingInput);
    release(&mut chip, "PADS_BANK0");
    write(&mut chip, CS, EN);
    run(&mut chip, 13);
    assert_eq!(convert(&mut chip, 0), 0);
    assert!(chip.sim.findings().is_empty());
    // GPIO26's pad without pulls, input or output.
    chip.write(0x4001_C06C, Size::Word, 1 << 7).unwrap();
    assert_eq!(convert(&mut chip, 0), 0);
    let [finding] = chip.sim.findings() else { panic!("one finding") };
    assert_eq!((finding.kind, finding.by), (FindingKind::FloatingInput, "the ADC"));
    assert_eq!(finding.net, Some(pin(&chip, 0)));
}

/// The datasheet does not say what START_ONCE does during a conversion. On an
/// RP2040 B1, two of them a microsecond apart gave one sample.
#[test]
fn start_once_during_a_conversion_does_nothing() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN);
    write(&mut chip, CS, EN | START_ONCE);
    write(&mut chip, CS, EN | START_ONCE);
    run(&mut chip, 48);
    write(&mut chip, CS, EN | START_ONCE);
    run(&mut chip, TO_READY - 48);
    assert_eq!(read(&mut chip, CS), EN | READY);
    run(&mut chip, 200);
    assert_eq!(level(&mut chip), 1);
}

/// Section 4.9.2: "The ADC can be disabled again at any time by clearing
/// CS.EN".
#[test]
fn disabling_the_adc_ends_the_conversion_without_a_result() {
    let mut chip = ready();
    write(&mut chip, CS, EN | START_ONCE);
    run(&mut chip, 50);
    write(&mut chip, CS, 0);
    write(&mut chip, CS, EN);
    run(&mut chip, 13);
    assert_eq!(read(&mut chip, CS), EN | READY);
    // A new conversion takes its full time.
    write(&mut chip, CS, EN | ainsel(1) | START_ONCE);
    run(&mut chip, TO_RESULT - 1);
    assert_eq!(read(&mut chip, RESULT), 0);
    run(&mut chip, 1);
    assert_eq!(read(&mut chip, RESULT), CODES[1]);
}

// ---- free-running conversions ----

/// The cycles after the present one at which the FIFO takes its first `count`
/// samples, and keeps them.
fn sample_cycles(chip: &mut Standalone, count: u32) -> Vec<u64> {
    let start = chip.cycles();
    let mut cycles = Vec::new();
    for samples in 1..=count {
        while level(chip) < samples {
            run(chip, 1);
        }
        cycles.push(chip.cycles() - start);
    }
    cycles
}

/// Section 4.9.2.2: "By default (DIV = 0), new conversions start immediately
/// upon the previous conversion finishing, so a new sample is produced every 96
/// cycles."
#[test]
fn free_running_conversions_follow_each_other_every_96_cycles() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN);
    write(&mut chip, SET + CS, START_MANY);
    assert_eq!(sample_cycles(&mut chip, 4), [104, 200, 296, 392]);
    assert_eq!(read(&mut chip, CS), EN | START_MANY);
}

/// Section 4.9.2.2: "Setting DIV.INT to some positive value n will trigger the
/// ADC once per n + 1 cycles, though the ADC ignores this if a conversion is
/// currently in progress". On an RP2040 B1 it ignored one at the end of a
/// conversion too: with INT at 95 a sample came every 192 cycles, and with 96
/// every 97.
#[test]
fn div_sets_the_interval_of_free_running_conversions() {
    for (int, samples) in [
        (199, [304, 504, 704]),
        (96, [201, 298, 395]),
        // Every other trigger comes during a conversion, or at its end.
        (95, [200, 392, 584]),
        (59, [164, 284, 404]),
    ] {
        let mut chip = ready();
        write(&mut chip, FCS, FCS_EN);
        write(&mut chip, DIV, int << 8);
        write(&mut chip, CS, EN | START_MANY);
        assert_eq!(sample_cycles(&mut chip, 3), samples, "INT {int}");
    }
}

/// Section 4.9.2.2: with FRAC, a conversion starts "once per" 1 + INT +
/// FRAC / 256 cycles "on average, by changing the sample interval between INT +
/// 1 and INT + 2".
#[test]
fn frac_stretches_some_intervals_by_a_cycle() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN);
    write(&mut chip, DIV, 99 << 8 | 64);
    write(&mut chip, CS, EN | START_MANY);
    let cycles = sample_cycles(&mut chip, 8);
    let intervals: Vec<_> = cycles.windows(2).map(|pair| pair[1] - pair[0]).collect();
    assert_eq!(intervals, [100, 100, 100, 101, 100, 100, 100]);
}

/// Table 593: "The divider is reset when either of these fields are written."
#[test]
fn a_write_to_div_begins_a_new_interval() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN);
    write(&mut chip, DIV, 999 << 8);
    write(&mut chip, CS, EN | START_MANY);
    run(&mut chip, 1500);
    assert_eq!(level(&mut chip), 1);
    write(&mut chip, DIV, 999 << 8);
    let start = chip.cycles();
    while level(&mut chip) < 2 {
        run(&mut chip, 1);
    }
    assert_eq!(chip.cycles() - start, 1000 + TO_RESULT);
}

/// As above. On an RP2040 B1 the first trigger after START_MANY came at another
/// time for each DIV, which fits a timer that runs from the write to DIV on.
#[test]
fn the_pacing_timer_runs_while_start_many_is_clear() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN);
    write(&mut chip, DIV, 999 << 8);
    run(&mut chip, 700);
    write(&mut chip, CS, EN | START_MANY);
    assert_eq!(sample_cycles(&mut chip, 2), [300 + TO_RESULT, 1300 + TO_RESULT]);
}

/// Section 4.9.2.5: "After clearing CS.START_MANY to halt the ADC, software
/// should also poll CS.READY to make sure the last conversion has finished".
#[test]
fn clearing_start_many_lets_the_last_conversion_finish() {
    let mut chip = ready();
    write(&mut chip, CS, EN | START_MANY);
    run(&mut chip, 50);
    write(&mut chip, CLEAR + CS, START_MANY);
    assert_eq!((read(&mut chip, CS), read(&mut chip, RESULT)), (EN, 0));
    run(&mut chip, TO_READY - 50);
    assert_eq!((read(&mut chip, CS), read(&mut chip, RESULT)), (EN | READY, CODES[0]));
    run(&mut chip, 200);
    assert_eq!(read(&mut chip, CS), EN | READY);
}

/// Table 589, START_ONCE: "Ignored if start_many is asserted."
#[test]
fn start_once_is_ignored_with_start_many() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN);
    write(&mut chip, CS, EN | START_MANY | START_ONCE);
    run(&mut chip, 50);
    write(&mut chip, CS, EN | START_MANY | START_ONCE);
    run(&mut chip, 100);
    assert_eq!(level(&mut chip), 1);
}

/// Section 4.9.2.3: "if AINSEL is initially 0, and RROBIN is set to 0x06 (bits
/// 1 and 2 are set), the ADC will sample channels in the following order": 0,
/// 1, 2, 1, 2, 1. Table 589: "AINSEL will be updated after each conversion with
/// the newly-selected channel."
#[test]
fn the_round_robin_goes_through_the_inputs_it_names() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN);
    write(&mut chip, CS, EN | rrobin(0x06) | START_MANY);
    run(&mut chip, 6 * 96 + 8);
    assert_eq!(read(&mut chip, CS) & ainsel(7), ainsel(2));
    assert_eq!(drain(&mut chip), [0, 1, 2, 1, 2, 1].map(|input| CODES[input]));
}

// ---- the FIFO, its interrupt and the DMA ----

/// Section 4.9.2.4: "If the FIFO is full when a conversion completes, the
/// sticky error flag FCS.OVER is set. The current FIFO contents are not changed
/// by this event". It has 8 entries. Table 591: OVER is cleared by writing 1.
#[test]
fn a_sample_that_finds_the_fifo_full_is_lost() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN);
    write(&mut chip, CS, EN | rrobin(0x03) | START_MANY);
    run(&mut chip, 8 * 96 + 8);
    assert_eq!(read(&mut chip, FCS), FCS_EN | FULL | 8 << 16);
    run(&mut chip, 96);
    write(&mut chip, CS, EN);
    assert_eq!(read(&mut chip, FCS), FCS_EN | FULL | OVER | 8 << 16);
    write(&mut chip, SET + FCS, SHIFT);
    assert_eq!(read(&mut chip, FCS) & OVER, OVER, "a write of 0 keeps it");
    write(&mut chip, FCS, FCS_EN | OVER);
    assert_eq!(read(&mut chip, FCS), FCS_EN | FULL | 8 << 16);
    assert_eq!(drain(&mut chip), [0, 1, 0, 1, 0, 1, 0, 1].map(|input| CODES[input]));
}

/// Table 591, UNDER: "1 if the FIFO has been underflowed. Write 1 to clear."
/// What the read gives, the datasheet does not say. On an RP2040 B1 it was an
/// old sample.
#[test]
fn a_read_of_the_empty_fifo_is_an_underflow_and_a_finding() {
    let mut chip = ready();
    chip.sim.allow(FindingKind::UndefinedRegister);
    assert_eq!(read(&mut chip, FCS), EMPTY);
    read(&mut chip, FIFO);
    assert_eq!(read(&mut chip, FCS), EMPTY | UNDER);
    write(&mut chip, CLEAR + FCS, UNDER);
    assert_eq!(read(&mut chip, FCS), EMPTY);
    let [finding] = chip.sim.findings() else { panic!("one finding") };
    assert_eq!(finding.kind, FindingKind::UndefinedRegister);
}

/// Section 4.9.2.4: "FCS.SHIFT will right-shift the FIFO data to eight bits in
/// size (i.e. FIFO bits 7:0 are conversion result bits 11:4)." Without
/// FCS.EN, no sample enters it.
#[test]
fn the_fifo_takes_samples_when_enabled_and_shifts_them() {
    let mut chip = ready();
    convert(&mut chip, 3);
    assert_eq!(read(&mut chip, FCS), EMPTY);
    write(&mut chip, FCS, FCS_EN | SHIFT);
    assert_eq!(convert(&mut chip, 3), CODES[3]);
    assert_eq!(drain(&mut chip), [CODES[3] >> 4]);
}

/// Section 4.9.2.6: "An interrupt can be generated when the FIFO level reaches
/// a configurable threshold FCS.THRESH", and it "is cleared by draining the
/// FIFO to a level lower than FCS.THRESH". Table 81: ADC_IRQ_FIFO is IRQ 22.
#[test]
fn the_fifo_requests_an_interrupt_at_its_threshold() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN | thresh(2));
    write(&mut chip, INTE, 1);
    convert(&mut chip, 0);
    assert_eq!((read(&mut chip, INTR), read(&mut chip, INTS)), (0, 0));
    assert!(!chip.cpu.scs.is_pending(IRQ0 + 22));
    convert(&mut chip, 0);
    assert_eq!((read(&mut chip, INTR), read(&mut chip, INTS)), (1, 1));
    run(&mut chip, 2);
    assert!(chip.cpu.scs.is_pending(IRQ0 + 22));
    write(&mut chip, INTE, 0);
    assert_eq!((read(&mut chip, INTR), read(&mut chip, INTS)), (1, 0));
    write(&mut chip, INTE, 1);
    read(&mut chip, FIFO);
    assert_eq!((read(&mut chip, INTR), read(&mut chip, INTS)), (0, 0));
}

/// The datasheet does not say what a threshold of 0 does. On an RP2040 B1, INTR
/// was set for the empty FIFO.
#[test]
fn a_threshold_of_0_sets_intr_for_the_empty_fifo() {
    let mut chip = ready();
    assert_eq!(read(&mut chip, INTR), 0);
    write(&mut chip, FCS, FCS_EN);
    assert_eq!(read(&mut chip, INTR), 1);
    write(&mut chip, FCS, FCS_EN | thresh(1));
    assert_eq!(read(&mut chip, INTR), 0);
}

/// The interrupt is requested from the edge of `clk_adc` after the one that the
/// FIFO reaches the threshold at. The datasheet gives no delay: the model has
/// that of a flip-flop, as for the UART's interrupts.
#[test]
fn the_interrupt_is_requested_a_cycle_after_the_sample() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN | thresh(1));
    write(&mut chip, INTE, 1);
    write(&mut chip, CS, EN | START_ONCE);
    run(&mut chip, TO_RESULT);
    assert_eq!(read(&mut chip, INTS), 1);
    // The core takes a request in at the edge of its clock after it.
    run(&mut chip, 1);
    assert!(!chip.cpu.scs.is_pending(IRQ0 + 22));
    run(&mut chip, 1);
    assert!(chip.cpu.scs.is_pending(IRQ0 + 22));
}

/// Table 596: INTF forces the interrupt, whatever INTE says: INTS is the
/// "status after masking & forcing" (table 597).
#[test]
fn intf_forces_the_interrupt() {
    let mut chip = ready();
    write(&mut chip, INTF, 1);
    assert_eq!((read(&mut chip, INTR), read(&mut chip, INTS)), (0, 1));
    run(&mut chip, 2);
    assert!(chip.cpu.scs.is_pending(IRQ0 + 22));
}

/// Set DMA channel 0 up to copy `count` samples to the SRAM, of the size that
/// `size` has in DATA_SIZE, paced by DREQ_ADC.
fn dma(chip: &mut Standalone, count: u32, size: u32) {
    // CTRL (table 125): EN, DATA_SIZE, INCR_WRITE and TREQ_SEL, which is 36 for
    // DREQ_ADC (table 120).
    let ctrl = 1 | size << 2 | 1 << 5 | 36 << 15;
    for (register, value) in [(0x0, ADC + FIFO), (0x4, SRAM), (0x8, count), (0xC, ctrl)] {
        chip.write(DMA + register, Size::Word, value).unwrap();
    }
}

/// Section 4.9.2.5: the DMA "can fetch ADC samples from the sample FIFO",
/// "paced by the ADC_DREQ system data request signal", with 8 bits each if
/// FCS.SHIFT is set. "the DMA channel should be started first, and the ADC
/// conversion should be started second".
#[test]
fn the_dma_fetches_the_samples_of_a_round_robin() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN | DREQ_EN | SHIFT | thresh(1));
    dma(&mut chip, 20, 0);
    write(&mut chip, CS, EN | rrobin(0x0F) | START_MANY);
    run(&mut chip, 20 * 96 + 17);
    let samples: Vec<_> =
        (0..20).map(|index| chip.read(SRAM + index, Size::Byte).unwrap()).collect();
    let expected: Vec<_> = (0..20).map(|index| CODES[index % 4] >> 4).collect();
    assert_eq!(samples, expected);
    // The channel is done.
    assert_eq!(chip.read(DMA + 0x8, Size::Word), Ok(0));
    assert!(chip.sim.findings().is_empty());
}

/// Section 2.5.3.2: "the DMA attempts to keep as many transfers in flight as
/// the peripheral has capacity for". So it fetches the samples that wait in the
/// FIFO one after the other.
///
/// Section 2.1.3: a read of the APB takes two cycles, and "the bridge adds an
/// additional cycle to read accesses".
#[test]
fn the_dma_fetches_waiting_samples_without_a_gap() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN | DREQ_EN | thresh(1));
    for _ in 0..6 {
        convert(&mut chip, 0);
    }
    dma(&mut chip, 6, 1);
    run(&mut chip, 4);
    let before = level(&mut chip);
    run(&mut chip, 9);
    assert_eq!(before - level(&mut chip), 3);
}

/// Section 4.9.2.5: "The ADC's data request handshake (DREQ) must be enabled,
/// via FCS.DREQ_EN", and its threshold "should be set to 1".
#[test]
fn the_dma_gets_nothing_without_dreq_en() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN | thresh(1));
    dma(&mut chip, 2, 1);
    convert(&mut chip, 0);
    run(&mut chip, 10);
    assert_eq!(level(&mut chip), 1);
    write(&mut chip, FCS, FCS_EN | DREQ_EN | thresh(1));
    run(&mut chip, 10);
    assert_eq!(level(&mut chip), 0);
    let what = "DREQ_EN of the ADC with a THRESH other than 1";
    let written = chip.write(ADC + FCS, Size::Word, FCS_EN | DREQ_EN | thresh(4));
    assert_eq!(written, Err(unmodelled(what)));
}

/// Section 2.5.3.2: "the user must not access a FIFO which is currently being
/// serviced by the DMA".
#[test]
fn a_core_cannot_read_the_fifo_while_the_dma_serves_it() {
    // Wait for a word in SRAM, and read from the address it gives.
    let program = code(microsim_asm::thumb_asm!(
        "
            ldr r0, 2f
        1:  ldr r1, [r0]
            cmp r1, #0
            beq 1b
            ldr r1, [r1]
            b .
            .p2align 2
        2:  .word 0x20000100
        "
    ));
    let mut chip = build(sim(), Mcu::builder("U1", config(&rom_with(&program))));
    write(&mut chip, FCS, FCS_EN | DREQ_EN | thresh(1));
    dma(&mut chip, 2, 1);
    chip.write(SRAM + 0x100, Size::Word, ADC + FIFO).unwrap();
    let what = "a core's read of the ADC's FIFO while the DMA serves it";
    let stopped = chip.advance_to(chip.now() + Time::from_us(1));
    assert_eq!(stopped, Err(unmodelled(what)));
}

// ---- the temperature sensor ----

/// Section 4.9.5: "T = 27 - (ADC_voltage - 0.706)/0.001721", on input 4. "If
/// the ADC returns a value of 891 this would correspond to a temperature of
/// 20.1°C." At 27 °C, 0.706 V of 3.3 V are 876.3 steps.
#[test]
fn input_4_measures_the_temperature_of_the_die() {
    let (sim, rails) = sim();
    let temperature = Quantity::new(&sim, 27.0);
    let config = asleep().temperature(temperature.clone());
    let mut chip = build((sim, rails), Mcu::builder("U1", config));
    write(&mut chip, CS, EN | TS_EN);
    run(&mut chip, 13);
    for (celsius, code) in [(27.0, 876), (20.1, 891), (85.0, 752), (-20.0, 977)] {
        temperature.set_now(&mut chip.sim, celsius);
        run(&mut chip, 1);
        assert_eq!(convert(&mut chip, 4), code, "{celsius} °C");
    }
}

/// Section 4.9.5: "The temperature sensor's bias source must be enabled before
/// use, via CS.TS_EN."
#[test]
fn the_temperature_sensor_needs_ts_en_and_a_temperature() {
    let stopped = |chip: &mut Standalone, cs: u32| {
        write(chip, CS, EN | cs);
        run(chip, 13);
        write(chip, CS, EN | cs | ainsel(4) | START_ONCE);
        chip.advance_to(chip.now() + Time::from_us(1))
    };
    let mut chip = build(sim(), Mcu::builder("U1", asleep().temperature(20.0)));
    let what = "a conversion of the temperature sensor with TS_EN in CS clear";
    assert_eq!(stopped(&mut chip, 0), Err(unmodelled(what)));
    let what = "the temperature sensor without a temperature for it to measure \
                (Config::temperature, or the Die of a part built by name)";
    assert_eq!(stopped(&mut self::chip(), TS_EN), Err(unmodelled(what)));
}

// ---- resets and the registers ----

/// Table 203: ADC is bit 0 of RESET, which "means the peripheral is in reset"
/// (table 202). Tables 589 to 597 have the values after reset, but the FIFO is
/// empty then.
#[test]
fn the_adc_comes_out_of_reset_with_its_reset_values() {
    let mut chip = ready();
    write(&mut chip, FCS, FCS_EN | DREQ_EN | thresh(1));
    write(&mut chip, DIV, 0x3456);
    assert_eq!(read(&mut chip, DIV), 0x3456);
    write(&mut chip, INTE, 1);
    write(&mut chip, CS, EN | ainsel(2) | START_MANY);
    run(&mut chip, 200);
    assert_eq!(level(&mut chip), 1);
    chip.write(0x4000_C000 + SET, Size::Word, 1).unwrap();
    // The clock may change again.
    chip.write(CLK_ADC_CTRL, Size::Word, 0).unwrap();
    chip.write(CLK_ADC_CTRL, Size::Word, 1 << 11).unwrap();
    release(&mut chip, "ADC");
    run(&mut chip, 200);
    let registers = [CS, RESULT, FCS, DIV, INTR, INTE, INTF, INTS];
    let values = registers.map(|register| read(&mut chip, register));
    assert_eq!(values, [0, 0, EMPTY, 0, 0, 0, 0, 0]);
    // The DREQ has no samples.
    dma(&mut chip, 1, 1);
    run(&mut chip, 10);
    assert_eq!(chip.read(DMA + 0x8, Size::Word), Ok(1));
}

/// Tables 590, 592, 594 and 597 have only read-only fields.
#[test]
fn a_write_to_a_read_only_register_faults() {
    let mut chip = ready();
    for register in [RESULT, FIFO, INTR, INTS] {
        let written = chip.write(ADC + register, Size::Word, 1);
        assert_eq!(written, Err(unmodelled("a write to a read-only register")));
    }
}
