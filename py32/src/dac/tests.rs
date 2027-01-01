//! Tests of the DAC against the PY32F07X Reference Manual V0.2 ("RM") and the
//! PY32F072 Datasheet V1.3 ("DS"), on [`crate::testing`]'s bench.
//!
//! The chip is on 3.3 V. PCLK runs at 8 MHz, so a cycle is 125 ns.

use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;
use microsim_loader::Segment;

use super::*;
use crate::Param;
use crate::py32f072::{Config, device};
use crate::testing::{Bench, RCC_APBENR1};

mod l090;

const DAC: u32 = 0x4000_7400;
const RCC_APBRSTR1: u32 = 0x4002_102C;
const RCC_APBENR2: u32 = 0x4002_1040;
/// DACEN in RCC_APBENR1, and DACRST in RCC_APBRSTR1.
const DACEN: u32 = 1 << 29;
const SYSCFG: u32 = 0x4001_0000;
const DMA: u32 = 0x4002_0000;
const RAM: u32 = 0x2000_0800;
/// RM section 13.1.3.
const IRQ: u32 = 17;
const VCC: f64 = 3.3;
/// Cycles of tWAKEUP and of tSETTLING, 10 µs at most.
const AWAKE: u64 = 80;
const SETTLED: u64 = 80;
const DHR12R1: u32 = reg::DHR[0][0];
const DHR12R2: u32 = reg::DHR[1][0];
const TIM6: u32 = 0x4000_1000;

fn bench() -> Bench {
    bench_of(Config::new(device()))
}

/// The bench of a PY32F072-E.
fn e_bench() -> Bench {
    bench_of(Config::new(crate::py32f072_e::device()))
}

fn bench_of(config: Config) -> Bench {
    let mut b = Bench::with(config, DAC).enable(RCC_APBENR1, DACEN);
    b.mcu.volts_set(VCC);
    b.at(100);
    b
}

fn wait(b: &mut Bench, cycles: u64) {
    let now = b.mcu.cycles();
    b.at(now + cycles);
}

fn volts(b: &Bench, pin: &str) -> Option<f64> {
    b.mcu.nets().voltage(b.mcu.pad(pin).unwrap(), b.mcu.rails.gnd)
}

#[track_caller]
fn assert_volts(b: &Bench, pin: &str, expected: f64) {
    let volts = volts(b, pin).expect("the pin has a voltage");
    assert!((volts - expected).abs() < 1e-5, "{volts} V, not {expected} V");
}

fn found(b: &Bench) -> Vec<FindingKind> {
    b.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
}

/// The text of the fault within `cycles`.
#[track_caller]
fn fault(b: &mut Bench, cycles: u64) -> String {
    let end = b.mcu.time_of_cycle(b.mcu.cycles() + cycles);
    b.mcu.advance_to(end).unwrap_err().to_string()
}

fn write(b: &mut Bench, address: u32, value: u32) {
    b.mcu.write(address, Size::Word, value).unwrap();
}

/// Trigger channel 1 by software, and DOR1 after that.
#[track_caller]
fn trigger(b: &mut Bench) -> u32 {
    b.set(reg::SWTRIGR, 1);
    wait(b, 8);
    b.read(reg::DOR[0])
}

/// The bench with an update of TIM6 every `period` cycles as its TRGO.
fn with_tim6(period: u32) -> Bench {
    let mut b = bench();
    b.or(RCC_APBENR1, 1 << 4);
    write(&mut b, TIM6 + 4, 0b010 << 4); // TIM6_CR2: MMS
    write(&mut b, TIM6 + 0x2C, period - 1); // TIM6_ARR
    b
}

/// Start TIM6.
fn run(b: &mut Bench) {
    write(b, TIM6, 1);
}

/// The cycles at which TRGO of `timer` rose.
fn rises(b: &Bench, timer: &str) -> Vec<u64> {
    let nets = b.mcu.nets();
    let name = format!("{timer}_TRGO");
    let net = nets.find(&name).or_else(|| nets.find(&format!("U1.{name}"))).unwrap();
    let levels = nets.history(net);
    let highs = levels.iter().filter(|(_, level)| *level == Level::High);
    highs.map(|&(time, _)| b.mcu.chip.clock().edge_at_or_after(time)).collect()
}

/// RM section 15.3.3 and figure 15-2: "actually it is stored in the register
/// DHRx[11:4] bits", and the same for the other forms.
#[test]
fn data_is_written_in_three_forms() {
    for (which, registers) in reg::DHR.into_iter().enumerate() {
        for (form, value) in [(0, 0xABC), (1, 0xABC0), (2, 0xAB)] {
            let mut b = bench();
            b.set(registers[form], value);
            wait(&mut b, 1);
            let dhr = if form == 2 { 0xAB0 } else { 0xABC };
            assert_eq!(b.read(reg::DOR[which]), dhr);
            assert_eq!(b.read(reg::DOR[1 - which]), 0);
            assert_eq!(registers.map(|at| b.read(at)), [dhr, dhr << 4, 0xAB]);
        }
    }
}

/// RM section 15.3.3 and figure 15-3.
#[test]
fn a_dual_register_has_the_data_of_both_channels() {
    for (form, value, dhr) in [
        (0, 0x0123_0ABC, [0xABC, 0x123]),
        (1, 0x1230_ABC0, [0xABC, 0x123]),
        (2, 0x12AB, [0xAB0, 0x120]),
    ] {
        let mut b = bench();
        b.set(reg::DHRD[form], value);
        wait(&mut b, 1);
        assert_eq!(reg::DOR.map(|at| b.read(at)), dhr);
        assert_eq!(b.read(reg::DHRD[form]), value);
    }
}

/// RM section 15.3.4 and figure 15-4: "automatically passed to register
/// DAC_DORx after 1 APB clock cycle".
#[test]
fn data_is_converted_a_cycle_after_a_write_without_a_trigger() {
    let mut b = bench();
    b.set(DHR12R1, 0xABC);
    assert_eq!(b.read(reg::DOR[0]), 0);
    wait(&mut b, 1);
    assert_eq!(b.read(reg::DOR[0]), 0xABC);
    // DAC_DORx is read-only.
    b.set(reg::DOR[0], 1);
    assert_eq!(b.read(reg::DOR[0]), 0xABC);
}

/// RM section 15.3.6: "data transfer from register DAC_DHRx to register
/// DAC_DORx takes only 1 APB clock cycle", and then SWTRIG is cleared.
#[test]
fn a_software_trigger_converts_after_a_cycle() {
    let mut b = bench();
    b.set(reg::CR, both([TEN | SOFTWARE; 2])).set(reg::DHRD[0], 0x0123_0ABC);
    wait(&mut b, 10);
    assert_eq!(reg::DOR.map(|at| b.read(at)), [0, 0]);
    b.set(reg::SWTRIGR, 0b10);
    assert_eq!((b.read(reg::SWTRIGR), b.read(reg::DOR[1])), (0b10, 0));
    wait(&mut b, 1);
    assert_eq!((b.read(reg::SWTRIGR), b.read(reg::DOR[1])), (0, 0x123));
    assert_eq!(b.read(reg::DOR[0]), 0);
    b.set(reg::SWTRIGR, 0b01);
    wait(&mut b, 1);
    assert_eq!(b.read(reg::DOR[0]), 0xABC);
}

/// With an APB prescaler of 4 the cycle is one of PCLK.
#[test]
fn a_software_trigger_converts_after_a_cycle_of_pclk() {
    let mut b = bench();
    b.or(crate::testing::RCC_CFGR, 0b101 << 12);
    wait(&mut b, 20);
    b.set(reg::CR, TEN | SOFTWARE).set(DHR12R1, 0xABC).set(reg::SWTRIGR, 1);
    wait(&mut b, 3);
    assert_eq!(b.read(reg::DOR[0]), 0);
    wait(&mut b, 1);
    assert_eq!(b.read(reg::DOR[0]), 0xABC);
}

/// RM section 15.3.6 and table 15-2: "After 3 APB clock cycles, register
/// DAC_DORx is updated to the new value".
#[test]
fn trgo_of_the_selected_timer_converts_after_three_cycles() {
    // RCC_APBENR1 has TIM2, TIM3, TIM6 and TIM7, and RCC_APBENR2 TIM15.
    let timers = [
        ("TIM6", TIM6),
        ("TIM3", 0x4000_0400),
        ("TIM7", 0x4000_1400),
        ("TIM15", 0x4001_4000),
        ("TIM2", 0x4000_0000),
    ];
    for (select, (selected, _)) in timers.into_iter().enumerate() {
        for (name, timer) in timers {
            let mut b = bench();
            b.or(RCC_APBENR1, 0b11_0011).or(RCC_APBENR2, 1 << 16);
            write(&mut b, timer + 4, 0b010 << 4);
            write(&mut b, timer + 0x2C, 999);
            b.set(reg::CR, TEN | (select as u32) << 3).set(DHR12R1, 0xABC);
            write(&mut b, timer, 1);
            wait(&mut b, 1010);
            let rose = rises(&b, name)[0];
            let mut b = bench();
            b.or(RCC_APBENR1, 0b11_0011).or(RCC_APBENR2, 1 << 16);
            write(&mut b, timer + 4, 0b010 << 4);
            write(&mut b, timer + 0x2C, 999);
            b.set(reg::CR, TEN | (select as u32) << 3).set(DHR12R1, 0xABC);
            write(&mut b, timer, 1);
            assert_eq!(b.at(rose + 2).read(reg::DOR[0]), 0);
            let expected = if name == selected { 0xABC } else { 0 };
            assert_eq!(b.at(rose + 3).read(reg::DOR[0]), expected, "{selected}, {name}");
        }
    }
}

/// RM section 15.3.5: "DAC output = VREF x (DOR / 4096)". DS table 3-1 has the
/// outputs on PA4 and PA5.
#[test]
fn an_output_has_its_part_of_vcc() {
    let mut b = bench();
    b.set(reg::CR, both([EN; 2]));
    for (first, second) in [(0x800, 0x400), (0x400, 0x801), (0x7FF, 0xC00)] {
        b.set(reg::DHRD[0], first | second << 16);
        wait(&mut b, AWAKE + SETTLED);
        assert_volts(&b, "PA4", VCC * f64::from(first) / 4096.0);
        assert_volts(&b, "PA5", VCC * f64::from(second) / 4096.0);
    }
    b.mcu.volts_set(3.0);
    wait(&mut b, SETTLED);
    assert_volts(&b, "PA5", 2.25);
    assert_eq!(found(&b), []);
}

/// DS table 5-26, DAC_OUT min and max: 0.2 V and VCCA - 0.2 V with the buffer,
/// and 0.5 mV and VCCA - 10 mV without.
#[test]
fn an_output_stays_within_the_range_of_its_buffer() {
    for (boff, low, high) in [(0, 0.2, 3.1), (BOFF, 0.0005, 3.29)] {
        let mut b = bench();
        b.set(reg::CR, EN | boff);
        for (dhr, expected) in [(0xFFF, high), (0, low)] {
            b.set(DHR12R1, dhr);
            wait(&mut b, AWAKE + SETTLED);
            assert_volts(&b, "PA4", expected);
        }
    }
}

/// DS table 5-26, RO and RLOAD: 15 kΩ without the buffer, and a load of at
/// least 5 kΩ with it.
#[test]
fn an_output_without_its_buffer_has_15_kilohms() {
    for (boff, ohms, expected, findings) in [
        (BOFF, 15_000, 0.825, &[][..]),
        (0, 5_000, 1.65, &[]),
        (0, 1_000, 1.65, &[FindingKind::Overcurrent]),
    ] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::Overcurrent);
        let ends = [b.mcu.pad("PA4").unwrap(), b.mcu.rails.gnd];
        let resistance = Resistance::from_ohms(ohms);
        let mut part = b.mcu.sim.component_build("R1", None);
        part.element_add(Element::Resistor { ends, resistance });
        b.set(reg::CR, EN | boff).set(DHR12R1, 0x800);
        wait(&mut b, AWAKE + SETTLED);
        let volts = volts(&b, "PA4").unwrap();
        assert!((volts - expected).abs() < 0.002, "{volts} V, not {expected} V");
        assert_eq!(found(&b), findings);
    }
}

/// DS table 5-26, tSETTLING: 4 µs typical and 10 µs at most between the lowest
/// and the highest code. The model takes a part of it for a part of the range,
/// from the DAC_CLK two cycles after the write (RM section 15.3.11).
#[test]
fn an_output_takes_the_settling_time() {
    for (param, whole) in [(Param::Typical, 32.0), (Param::Maximum, 80.0)] {
        let config = Config::new(device()).param("tSETTLING", param).unwrap();
        let mut b = bench_of(config);
        b.set(reg::CR, EN | BOFF).set(DHR12R1, 0x400);
        wait(&mut b, AWAKE + SETTLED);
        for (dhr, before, after) in [(0xC00, 0.825, 2.475), (0x800, 2.475, 1.65)] {
            b.set(DHR12R1, dhr);
            let part = (after - before) / VCC;
            let cycles = 2 + (whole * f64::abs(part)).round() as u64;
            wait(&mut b, cycles - 1);
            assert_volts(&b, "PA4", before);
            wait(&mut b, 1);
            assert_volts(&b, "PA4", after);
        }
    }
}

/// A step that comes before the last has settled starts from where that got to.
#[test]
fn a_step_starts_from_where_the_output_is() {
    let config = Config::new(device()).param("tSETTLING", Param::Maximum).unwrap();
    let mut b = bench_of(config);
    b.set(reg::CR, EN | BOFF).set(DHR12R1, 0x400);
    wait(&mut b, AWAKE + SETTLED);
    // 40 cycles up to 0xC00, of which 20 pass.
    b.set(DHR12R1, 0xC00);
    wait(&mut b, 20);
    b.set(DHR12R1, 0x400);
    wait(&mut b, 2);
    assert_volts(&b, "PA4", 1.65);
    wait(&mut b, 20);
    assert_volts(&b, "PA4", 0.825);
}

/// DS table 5-26, tWAKEUP: 10 µs at most.
#[test]
fn an_output_is_unknown_until_every_channel_would_be_awake() {
    let mut b = bench();
    let pin = b.mcu.pad("PA4").unwrap();
    assert_eq!(b.mcu.nets().level(pin), Level::Floating);
    b.set(reg::CR, EN).set(DHR12R1, 0x800);
    wait(&mut b, AWAKE - 1);
    assert_eq!(volts(&b, "PA4"), None);
    wait(&mut b, 1);
    assert_volts(&b, "PA4", 1.65);
    b.set(reg::CR, 0);
    wait(&mut b, 1);
    assert_eq!(b.mcu.nets().level(pin), Level::Floating);
}

/// RM section 15.3.11: DAC_CLK "is only valid when DAC_ENx is 1", and without a
/// trigger only comes after a change of the data. What the output is until then
/// is not said.
#[test]
fn an_output_is_unknown_until_the_converter_takes_in_what_was_loaded_before() {
    let mut b = bench();
    b.set(DHR12R1, 0x800);
    wait(&mut b, 10);
    b.set(reg::CR, EN);
    wait(&mut b, AWAKE + SETTLED);
    assert_eq!(volts(&b, "PA4"), None);
    // The same data has no DAC_CLK.
    b.set(DHR12R1, 0x800);
    wait(&mut b, SETTLED + 3);
    assert_eq!(volts(&b, "PA4"), None);
    b.set(DHR12R1, 0x801);
    wait(&mut b, SETTLED + 3);
    assert_volts(&b, "PA4", VCC * 2049.0 / 4096.0);
    // As Puya's example DAC_SingleGeneration does it: data, ENx and SWTRIGx.
    let mut b = bench();
    b.set(reg::CR, TEN | SOFTWARE).set(DHR12R1, 0x800);
    b.set(reg::CR, EN | TEN | SOFTWARE).set(reg::SWTRIGR, 1);
    wait(&mut b, AWAKE + SETTLED);
    assert_volts(&b, "PA4", 1.65);
}

/// RM section 15.4.1, DACCENx: "0: output via IO, 1: internal interconnect to
/// COMP/ADC". Section 16.3.5 has DAC1_VIN and DAC2_VIN as the ADC's channels 19
/// and 20, and so has the PY32F07X-E's V0.2.
#[test]
fn the_adc_converts_an_output_inside_the_chip() {
    adc_converts(bench());
    adc_converts(e_bench());
}

fn adc_converts(mut b: Bench) {
    const ADC: u32 = 0x4001_2400;
    b.or(RCC_APBENR2, 1 << 9);
    b.set(reg::CR, both([EN | DACCEN; 2])).set(reg::DHRD[0], 0x0400_0800);
    wait(&mut b, AWAKE + SETTLED);
    let pin = b.mcu.pad("PA4").unwrap();
    assert_eq!(b.mcu.nets().level(pin), Level::Floating);
    write(&mut b, ADC + 0x0C, 0o7);
    write(&mut b, ADC + 0x10, 0o7 << 27);
    write(&mut b, ADC + 0x08, 0x001E_0001);
    wait(&mut b, 200);
    for (channel, expected) in [(19, 0x800), (20, 0x400)] {
        write(&mut b, ADC + 0x38, channel);
        write(&mut b, ADC + 0x08, 0x005E_0001);
        wait(&mut b, 600);
        assert_eq!(b.mcu.read(ADC + 0x50, Size::Word), Ok(expected), "channel {channel}");
    }
    assert_eq!(found(&b), []);
}

/// RM sections 18.4.1, 18.4.3 and 18.4.5: the inputs of the comparators from
/// DAC1_VIN and DAC2_VIN. The PY32F07X-E's V0.2 has the same.
#[test]
fn the_comparators_compare_the_outputs() {
    comparators_compare(bench);
    comparators_compare(e_bench);
}

fn comparators_compare(bench: fn() -> Bench) {
    const OUT: u32 = 1 << 30;
    // The other input is PA0, or PB1 of COMP3.
    let cases = [
        // COMP1's INPSEL 15 against INNSEL 0, and INPSEL 4 against INNSEL 10.
        (0x4001_0200, 0, 15 << 6, 4 << 6 | 10 << 2),
        // COMP2's INPSEL 15 against INNSEL 4, and INPSEL 0 against INNSEL 10.
        (0x4001_0210, 1, 15 << 6 | 4 << 2, 10 << 2),
        (0x4001_0220, 0, 5 << 6 | 1 << 2, 1 << 6 | 5 << 2),
        (0x4001_0220, 1, 6 << 6 | 1 << 2, 1 << 6 | 6 << 2),
    ];
    for (comp, which, plus, minus) in cases {
        for (csr, inverted) in [(plus, false), (minus, true)] {
            let mut b = bench();
            b.or(RCC_APBENR2, 0b111 << 20);
            for pin in ["PA0", "PB1"] {
                let (net, gnd) = (b.mcu.pad(pin).unwrap(), b.mcu.rails.gnd);
                b.mcu.sim.source_add(net, gnd, 1.65);
            }
            b.set(reg::CR, both([EN | DACCEN; 2])).set(reg::DHRD[0], both([0x400; 2]));
            wait(&mut b, AWAKE + SETTLED);
            write(&mut b, comp, csr | 1);
            wait(&mut b, 200);
            assert_eq!(b.mcu.read(comp, Size::Word).unwrap() & OUT != 0, inverted);
            b.set(reg::DHR[which][0], 0xC00);
            wait(&mut b, SETTLED + 10);
            assert_eq!(b.mcu.read(comp, Size::Word).unwrap() & OUT != 0, !inverted);
            assert_eq!(found(&b), []);
        }
    }
}

/// RM section 15.3.8 and figures 15-5 and 15-6: the LFSR starts at 0xAAA, and
/// bits 0, 1, 4 and 6 make its next bit 11.
#[test]
fn noise_is_added_with_the_lfsr() {
    let mut b = bench();
    b.set(reg::CR, TEN | SOFTWARE | NOISE | 0b1011 << 8);
    let mut lfsr = 0xAAA_u32;
    for _ in 0..20 {
        assert_eq!(trigger(&mut b), lfsr);
        let bit = (lfsr ^ lfsr >> 1 ^ lfsr >> 4 ^ lfsr >> 6) & 1;
        lfsr = lfsr >> 1 | bit << 11;
    }
    let mut b = bench();
    b.set(reg::CR, TEN | SOFTWARE | NOISE | 0b1011 << 8);
    assert_eq!([(); 2].map(|()| trigger(&mut b)), [0xAAA, 0xD55]);
}

/// RM section 15.4.1, MAMPx, and section 15.3.8: "If the value obtained has
/// overflow, the maximum value that the register can keep".
#[test]
fn mamp_masks_the_noise() {
    for (mamp, mask) in [(0, 1), (1, 3), (6, 0x7F), (10, 0x7FF), (11, 0xFFF), (15, 0xFFF)] {
        let mut b = bench();
        b.set(DHR12R1, 0x500).set(reg::CR, TEN | SOFTWARE | NOISE | mamp << 8);
        let expected = [0xAAA, 0xD55].map(|lfsr| (0x500 + (lfsr & mask)).min(0xFFF));
        assert_eq!([(); 2].map(|()| trigger(&mut b)), expected, "{mamp}");
    }
}

/// RM section 15.3.9 and figure 15-9: the counter is added from 0 up to the
/// amplitude and down to 0.
#[test]
fn a_triangle_wave_is_added() {
    for (wave, mamp, amplitude) in [(0b10, 0, 1), (0b11, 1, 3), (0b10, 2, 7)] {
        let mut b = bench();
        b.set(DHR12R1, 0xABC).set(reg::CR, TEN | SOFTWARE | wave << 6 | mamp << 8);
        for period in 0..2 {
            for count in (0..amplitude).chain((1..=amplitude).rev()) {
                assert_eq!(trigger(&mut b), 0xABC + count, "{mamp}, {period}");
            }
        }
    }
}

/// RM section 15.3.9: "When the base value is the maximum value of register
/// DAC_DORx, the output of DAC_DORx will be its maximum value". For others the
/// text discards the overflow, where the wave would jump.
#[test]
fn a_triangle_wave_above_the_range_is_refused() {
    let mut b = bench();
    b.set(DHR12R1, 0xFFF).set(reg::CR, TEN | SOFTWARE | 0b10 << 6 | 1 << 8);
    assert_eq!([(); 4].map(|()| trigger(&mut b)), [0xFFF; 4]);
    let mut b = bench();
    b.set(DHR12R1, 0xFFE).set(reg::CR, TEN | SOFTWARE | 0b10 << 6 | 1 << 8);
    assert_eq!([(); 2].map(|()| trigger(&mut b)), [0xFFE, 0xFFF]);
    b.set(reg::SWTRIGR, 1);
    assert!(fault(&mut b, 4).contains("a triangle wave of the DAC above 4095"));
}

/// RM sections 15.3.8 and 15.3.9: WAVEx at 0, a change of DHR and TENx clear
/// each start the waves again. AN1033E V1.7 section 7 has an erratum for the
/// second.
#[test]
fn a_wave_starts_again() {
    let on = TEN | SOFTWARE | 0b10 << 6 | 2 << 8;
    let change = |act: fn(&mut Bench, u32)| {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.set(DHR12R1, 0x100).set(reg::CR, on);
        assert_eq!([(); 3].map(|()| trigger(&mut b)), [0x100, 0x101, 0x102]);
        act(&mut b, on);
        wait(&mut b, 8);
        (trigger(&mut b), found(&b).len())
    };
    assert_eq!(change(|_, _| ()), (0x103, 0));
    assert_eq!(change(|b, on| _ = b.set(reg::CR, on & !WAVE).set(reg::CR, on)), (0x100, 0));
    assert_eq!(change(|b, on| _ = b.set(reg::CR, on & !TEN).set(reg::CR, on)), (0x100, 0));
    assert_eq!(change(|b, _| _ = b.set(DHR12R1, 0x200)), (0x200, 1));
    assert_eq!(change(|b, _| _ = b.set(DHR12R1, 0x100)), (0x103, 0));
}

/// AN1033E V1.7 is about the PY32F071 and the PY32F072 alone. The PY32F07X-E
/// Reference Manual V0.2 section 15.3.9 has a change of DHR during a wave as
/// the PY32F07x's has it. No hardware test has settled it.
#[test]
fn a_change_of_the_data_during_a_wave_is_no_finding_on_the_py32f07x_e() {
    let mut b = e_bench();
    b.set(DHR12R1, 0x100).set(reg::CR, TEN | SOFTWARE | 0b10 << 6 | 2 << 8);
    assert_eq!([(); 3].map(|()| trigger(&mut b)), [0x100, 0x101, 0x102]);
    b.set(DHR12R1, 0x200);
    wait(&mut b, 8);
    assert_eq!(trigger(&mut b), 0x200);
    assert_eq!(found(&b), []);
}

/// PY32F07X-E Reference Manual V0.2 section 15.3.5: "DAC output = VCCAx (DOR /
/// 4095)", where the PY32F07x's has 4096.
#[test]
fn the_output_of_the_py32f07x_e_is_a_part_in_4095() {
    let mut b = e_bench();
    b.set(DHR12R1, 0x800).set(reg::CR, EN);
    wait(&mut b, AWAKE + SETTLED);
    b.set(DHR12R1, 0xC00);
    wait(&mut b, SETTLED + 3);
    assert_volts(&b, "PA4", VCC * 3072.0 / 4095.0);
}

/// RM section 15.3.11: "When TEN is lowered from 1 to 0 for 1 APB cycle, the
/// data in DAC_DOR is updated to the data in the DAC_DHR register".
#[test]
fn clearing_ten_converts_the_data() {
    let mut b = bench();
    b.set(reg::CR, TEN | SOFTWARE).set(DHR12R1, 0xABC);
    wait(&mut b, 5);
    b.set(reg::CR, 0);
    assert_eq!(b.read(reg::DOR[0]), 0);
    wait(&mut b, 1);
    assert_eq!(b.read(reg::DOR[0]), 0xABC);
}

/// Have the DMA's channel 1 write `items` from the RAM to DAC_DHR12R1 or
/// DAC_DHR12R2, for requests by channel `which`. RM section 11.1.3: 1 is
/// DAC_Channel1 and 2 DAC_Channel2.
fn serve(b: &mut Bench, which: usize, items: &[u32]) {
    b.or(crate::testing::RCC_AHBENR, 1).or(RCC_APBENR2, 1);
    for (address, &item) in (RAM..).step_by(4).zip(items) {
        write(b, address, item);
    }
    write(b, SYSCFG + 8, 0x3F3F_3F00 | (which as u32 + 1));
    write(b, DMA + 0x0C, items.len() as u32);
    write(b, DMA + 0x10, DAC + reg::DHR[which][0]);
    write(b, DMA + 0x14, RAM);
    // Words, MINC, from the memory, and EN.
    write(b, DMA + 0x08, 0b10 << 10 | 0b10 << 8 | 1 << 7 | 1 << 4 | 1);
}

/// RM section 15.3.7.1: "once an external trigger (not a software trigger)
/// occurs, a DMA request is generated after 3 clock cycles, and then the data
/// in the DAC_DHRx register is transferred to the DAC_DORx register".
#[test]
fn a_timers_trigger_requests_the_next_data() {
    for which in [0, 1] {
        let mut b = with_tim6(100);
        b.set(reg::DHR[which][0], 0x111);
        serve(&mut b, which, &[0x222, 0x333, 0x444]);
        b.set(reg::CR, (TEN | DMAEN) << (16 * which));
        let start = b.mcu.cycles();
        run(&mut b);
        for (index, expected) in (1..).zip([0x111, 0x222, 0x333, 0x444]) {
            b.at(start + 100 * index + 20);
            assert_eq!(b.read(reg::DOR[which]), expected);
        }
        // The fourth trigger's request is never served.
        assert_eq!(b.read(reg::SR), 0);
        b.at(start + 520);
        assert_eq!(b.read(reg::SR), DMAUDR << (16 * which));
    }
}

#[test]
fn a_software_trigger_requests_no_data() {
    let mut b = bench();
    b.set(DHR12R1, 0x111);
    serve(&mut b, 0, &[0x222]);
    b.set(reg::CR, TEN | SOFTWARE | DMAEN);
    assert_eq!([(); 3].map(|()| trigger(&mut b)), [0x111; 3]);
    assert_eq!((b.read(reg::SR), b.read(DHR12R1)), (0, 0x111));
}

/// RM section 15.3.7.2: a second trigger before the first request is served
/// sets DMAUDRx, which requests the interrupt with DMAUDRIEx. "The DAC channel
/// continues to convert old data."
#[test]
fn a_request_that_is_not_served_sets_dmaudr() {
    for (which, enable, requested) in
        [(0, DMAUDRIE, true), (0, 0, false), (1, DMAUDRIE << 16, true), (1, DMAUDRIE, false)]
    {
        let mut b = with_tim6(100);
        b.set(reg::DHR[which][0], 0x111);
        b.set(reg::CR, (TEN | DMAEN) << (16 * which) | enable);
        let start = b.mcu.cycles();
        run(&mut b);
        b.at(start + 180);
        assert_eq!(b.read(reg::SR), 0);
        b.at(start + 220);
        assert_eq!(b.read(reg::SR), DMAUDR << (16 * which));
        assert_eq!(b.read(reg::DOR[which]), 0x111);
        assert_eq!(b.requests(IRQ), requested);
        b.set(reg::SR, DMAUDR << (16 * (1 - which)));
        assert_ne!(b.read(reg::SR), 0);
        b.set(reg::SR, DMAUDR << (16 * which));
        wait(&mut b, 2);
        assert_eq!((b.read(reg::SR), b.requests(IRQ)), (0, false));
    }
}

/// RM section 15.3.6: "The frequency of Trigger trigger cannot exceed 1M".
#[test]
fn triggers_less_than_a_microsecond_apart_are_a_finding() {
    for (period, expected) in [(8, &[][..]), (7, &[FindingKind::ClockFrequency])] {
        let mut b = with_tim6(period);
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        b.set(reg::CR, TEN);
        run(&mut b);
        wait(&mut b, u64::from(period) * 5 / 2);
        assert_eq!(found(&b), expected, "{period}");
    }
}

#[test]
fn what_is_reserved_or_not_modelled_is_refused() {
    let cases = [
        (reg::CR, 1 << 15, "a reserved bit"),
        (reg::CR, 1 << 31, "a reserved bit"),
        (reg::CR, TEN | 0b101 << 3, "a reserved TSELx"),
        (reg::CR, (TEN | EXTI_9) << 16, "EXTI line 9"),
        (reg::SWTRIGR, 0b100, "a reserved bit"),
        (reg::SWTRIGR, 0b1, "SWTRIGx without TENx"),
        (DHR12R1, 0x1000, "a reserved bit"),
        (DHR12R2, 0x1000, "a reserved bit"),
        (reg::DHR[0][1], 0x1, "a reserved bit"),
        (reg::DHR[1][2], 0x100, "a reserved bit"),
        (reg::DHRD[0], 0x1000_0000, "a reserved bit"),
        (reg::DHRD[1], 0x1_0000, "a reserved bit"),
        (reg::DHRD[2], 0x1_0000, "a reserved bit"),
        (reg::SR, 1, "a reserved bit"),
    ];
    for (offset, value, what) in cases {
        let text = bench().refused(offset, value);
        assert!(text.contains(what), "{offset:#x}: {text}");
    }
    let half = bench().mcu.write(DAC + DHR12R1, Size::Half, 1).unwrap_err().to_string();
    assert!(half.contains("half-word access to a DAC register"), "{half}");
}

/// RM sections 15.3.6 and 15.3.9: TSELx "cannot be changed again when ENx is
/// 1", and MAMPx "must be set prior to enabling the DAC".
#[test]
fn the_trigger_and_the_amplitude_are_fixed_while_a_channel_is_on() {
    for bits in [SOFTWARE, 1 << 8] {
        let mut b = bench();
        b.set(reg::CR, EN);
        assert!(b.refused(reg::CR, EN | bits).contains("a change of TSELx or MAMPx"));
        // Those of the other channel are free.
        b.set(reg::CR, EN | bits << 16);
        assert_eq!(b.read(reg::CR), EN | bits << 16);
    }
}

/// DS table 5-26: VCCA from 2.2 V on.
#[test]
fn a_channel_needs_2_2_volts() {
    let mut b = bench();
    b.set(reg::CR, EN);
    wait(&mut b, AWAKE + SETTLED);
    b.mcu.volts_set(2.1);
    assert!(fault(&mut b, 2).contains("VCC below 2.2 V"));
}

/// No document says what a DAC does without its clock.
#[test]
fn the_clock_of_a_dac_that_is_on_cannot_be_stopped() {
    for (cr, stops) in [(0, true), (EN, false), (TEN << 16, false)] {
        let mut b = bench();
        b.set(reg::CR, cr);
        let on = b.mcu.read(RCC_APBENR1, Size::Word).unwrap();
        let result = b.mcu.write(RCC_APBENR1, Size::Word, on & !DACEN);
        assert_eq!(result.is_ok(), stops);
        if stops {
            assert!(b.unreadable(reg::CR).contains("clock disabled"));
        }
    }
}

/// RM section 8.5.11: DACRST.
#[test]
fn a_reset_by_rcc_switches_the_dac_off() {
    let mut b = bench();
    b.set(reg::CR, EN).set(DHR12R1, 0x800);
    wait(&mut b, AWAKE + SETTLED);
    write(&mut b, RCC_APBRSTR1, DACEN);
    write(&mut b, RCC_APBRSTR1, 0);
    wait(&mut b, 4);
    assert_eq!([reg::CR, DHR12R1, reg::DOR[0]].map(|at| b.read(at)), [0; 3]);
    let pin = b.mcu.pad("PA4").unwrap();
    assert_eq!(b.mcu.nets().level(pin), Level::Floating);
    b.set(reg::CR, EN).set(DHR12R1, 0x400);
    wait(&mut b, AWAKE + SETTLED);
    assert_volts(&b, "PA4", 0.825);
}

/// RM table 6-2: the DAC does not work in Stop mode, whose end no document says
/// anything of for it.
#[test]
fn stop_mode_with_the_dac_on_is_refused() {
    for on in [true, false] {
        let mut b = bench();
        // Sets SLEEPDEEP in the SCR and sleeps: `ldr r0, =0xE000ED10`,
        // `movs r1, #4`, `str r1, [r0]`, `wfi`, `b .`.
        let words =
            [0x2000_1000_u32, 0x0800_0009, 0x2104_4802, 0xBF30_6001, 0xBF00_E7FE, 0xE000_ED10];
        let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        b.mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
        write(&mut b, RCC_APBENR1, DACEN);
        b.set(reg::CR, if on { EN } else { 0 });
        let end = b.mcu.now() + Time::from_us(50);
        let result = b.mcu.advance_to(end).map_err(|fault| fault.to_string());
        assert_eq!(result.is_err_and(|fault| fault.contains("Stop mode with the DAC on")), on);
    }
}
