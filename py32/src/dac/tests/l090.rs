//! Tests of the PY32L090's DAC against the PY32L090 Reference Manual (Chinese)
//! V0.2 ("RM") and the PY32L090 Datasheet V1.4 ("DS"). What it shares with the
//! PY32F07x's is tested there.
//!
//! The chip is on 3.3 V, as VREFP is unless the test says otherwise.

use microsim_core::sim::net::SourceId;

use super::*;
use crate::py32l090;

const DHR: u32 = reg::DHR[0][0];
const DOR: u32 = reg::DOR[0];
const VREFBUF_CR: u32 = 0x4001_0800;
/// VREFBUF on at 2.5 V. RM section 34.2.1.
const VREFBUF_ON: u32 = 1 << 3 | 3;
/// The cycles of tstart_VREFBUF, 450 µs at most.
const REFERENCE: u64 = 3600;

/// The bench of an LQFP64, and the source at VREFP.
fn bench() -> (Bench, SourceId) {
    let mut b = bench_of(Config::new(py32l090::device()));
    b.or(RCC_APBENR2, 1 << 26 | 1); // VREFBUF and SYSCFG
    b.mcu.sim.allow(FindingKind::LoadCapacitor);
    let (vrefp, gnd) = (b.mcu.nets().find("VREFP").unwrap(), b.mcu.rails.gnd);
    let source = b.mcu.sim.source_add(vrefp, gnd, VCC);
    (b, source)
}

/// What the output inside the chip has.
fn inside(b: &Bench) -> Option<f64> {
    let net = b.mcu.nets().find("DAC1_VIN").unwrap();
    b.mcu.nets().voltage(net, b.mcu.rails.gnd)
}

fn is_near(volts: Option<f64>, expected: f64) -> bool {
    volts.is_some_and(|volts| (volts - expected).abs() < 1e-5)
}

/// RM sections 13.4.1 to 13.4.8.
#[test]
fn the_registers_are_those_of_one_channel() {
    let (mut b, _) = bench();
    for register in L090_REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    for offset in [0x14, 0x18, 0x1C, 0x20, 0x24, 0x28, 0x30] {
        b.unreadable(offset);
        b.refused(offset, 0);
    }
    for (offset, value) in
        [(reg::CR, 1 << 16), (reg::CR2, 1 << 3), (reg::SR, 1 << 29), (DHR, 1 << 12)]
    {
        assert!(b.refused(offset, value).contains("reserved"), "{offset:#x}");
    }
    assert!(b.refused(reg::CR, BUF_CAL).contains("BUF_CAL"));
    for value in [1, 1 << 6, 1 << 16] {
        assert!(b.refused(reg::CALR, value).contains("DAC_CALR"));
    }
    b.set(reg::CR2, VREFSEL | INTEREN);
    assert_eq!(b.read(reg::CR2), VREFSEL | INTEREN);
}

/// RM section 13.3.5 has the three forms of the data, and section 13.3.6 the
/// cycle that it takes to DAC_DOR.
#[test]
fn data_is_written_in_three_forms() {
    for (form, value, dhr) in [(0, 0xABC, 0xABC), (1, 0xABC0, 0xABC), (2, 0xAB, 0xAB0)] {
        let (mut b, _) = bench();
        b.set(reg::DHR[0][form], value);
        assert_eq!(b.read(DOR), 0);
        wait(&mut b, 1);
        assert_eq!((b.read(DOR), b.read(DHR)), (dhr, dhr));
    }
}

/// The table of RM section 13.3.13: where the output is by BOFF, INTEREN and
/// DACCEN. DS table 3-1: DAC_OUT is PC6.
#[test]
fn the_output_is_on_pc6_or_inside_the_chip() {
    for (cr1, cr2, on_pin, is_inside) in [
        (BOFF, INTEREN, false, true),
        (DACCEN, 0, true, true),
        (DACCEN, INTEREN, true, true),
        (0, 0, true, false),
        (0, INTEREN, true, false),
        (BOFF, 0, true, false),
    ] {
        let (mut b, _) = bench();
        b.set(DHR, 0x800).set(reg::CR2, cr2).set(reg::CR, EN | cr1);
        wait(&mut b, AWAKE + SETTLED);
        let expected = VCC / 2.0;
        assert_eq!(is_near(volts(&b, "PC6"), expected), on_pin, "{cr1:#x} {cr2:#x}");
        assert_eq!(is_near(inside(&b), expected), is_inside, "{cr1:#x} {cr2:#x}");
        b.set(reg::CR, cr1);
        wait(&mut b, 1);
        assert_eq!((volts(&b, "PC6"), inside(&b)), (None, None));
    }
    let (mut b, _) = bench();
    assert!(b.refused(reg::CR, EN | BOFF | DACCEN).contains("no output"));
}

/// RM section 13.3.7: "DAC output = VREF x (DOR / 4096)". DS table 5-39: with
/// the buffer it stays 0.2 V from either end, and without 0.5 mV and 10 mV.
#[test]
fn the_output_has_its_part_of_vrefp() {
    for (reference, cr1, dhr, expected) in [
        (VCC, 0, 0x400, VCC / 4.0),
        (2.0, 0, 0x400, 0.5),
        (2.0, 0, 0xFFF, 1.8),
        (2.0, 0, 0, 0.2),
        (2.0, BOFF, 0xFFF, 1.99),
        (2.0, BOFF, 0, 0.0005),
    ] {
        let (mut b, source) = bench();
        b.mcu.sim.source_set(source, reference);
        b.set(DHR, dhr).set(reg::CR, EN | cr1);
        wait(&mut b, AWAKE + SETTLED);
        assert_volts(&b, "PC6", expected);
    }
    // It follows VREFP.
    let (mut b, source) = bench();
    b.set(DHR, 0x800).set(reg::CR, EN);
    wait(&mut b, AWAKE + SETTLED);
    b.mcu.sim.source_set(source, 2.4);
    wait(&mut b, SETTLED);
    assert_volts(&b, "PC6", 1.2);
}

/// RM section 13.4.2: VREFSEL selects VREFBUF. DS section 2.12: "the VREFBUF of
/// the DAC only supports 2.5 V", and table 5-40 has VCC from 2.8 V.
#[test]
fn vrefsel_converts_against_vrefbuf() {
    let (mut b, _) = bench();
    write(&mut b, VREFBUF_CR, VREFBUF_ON);
    b.set(DHR, 0x400).set(reg::CR2, VREFSEL).set(reg::CR, EN);
    wait(&mut b, REFERENCE - 10);
    assert_eq!(volts(&b, "PC6"), None, "VREFBUF starts");
    wait(&mut b, 20 + SETTLED);
    assert_volts(&b, "PC6", 0.625);
    b.set(DHR, 0xFFF);
    wait(&mut b, 10 + SETTLED);
    assert_volts(&b, "PC6", 2.3);

    for (cr, vcc, what) in
        [(0, VCC, "VREFBUF_EN clear"), (1 << 3 | 2, VCC, "than 2.5 V"), (VREFBUF_ON, 2.7, "2.8 V")]
    {
        let (mut b, source) = bench();
        b.mcu.sim.source_set(source, vcc);
        b.mcu.volts_set(vcc);
        write(&mut b, VREFBUF_CR, cr);
        b.set(reg::CR2, VREFSEL).set(reg::CR, EN);
        let fault = fault(&mut b, AWAKE + 1);
        assert!(fault.contains(what), "{fault}");
    }
}

/// DS table 5-33 has VREFP from 1.8 V to VCC, and table 5-39 VCC from 2.2 V.
#[test]
fn the_references_have_their_ranges() {
    for (vrefp, vcc, what) in
        [(1.7, VCC, "below 1.8 V"), (3.4, VCC, "above VCC"), (2.0, 2.1, "below 2.2 V")]
    {
        let (mut b, source) = bench();
        b.mcu.sim.source_set(source, vrefp);
        b.mcu.volts_set(vcc);
        b.set(reg::CR, EN);
        let fault = fault(&mut b, AWAKE + 1);
        assert!(fault.contains(what), "{fault}");
    }
}

/// The table of RM section 13.3.8, and its notes: DAC_DOR has the data three
/// cycles after TRGO, and one after SWTRIG.
#[test]
fn five_timers_and_software_trigger_a_conversion() {
    for (tsel, timer, enable) in [
        (0, 0x4000_1000, (RCC_APBENR1, 1 << 4)),
        (1, 0x4000_0400, (RCC_APBENR1, 1 << 1)),
        (2, 0x4000_1400, (RCC_APBENR1, 1 << 5)),
        (3, 0x4001_4000, (RCC_APBENR2, 1 << 16)),
        (4, 0x4000_0000, (RCC_APBENR1, 1 << 0)),
    ] {
        let (mut b, _) = bench();
        b.or(enable.0, enable.1);
        write(&mut b, timer + 4, 0b001 << 4); // MMS: CEN
        b.set(reg::CR, TEN | tsel << 3).set(DHR, 0x123);
        wait(&mut b, 20);
        assert_eq!(b.read(DOR), 0);
        write(&mut b, timer, 1);
        wait(&mut b, 6);
        assert_eq!(b.read(DOR), 0x123, "TSEL {tsel}");
    }
    let (mut b, _) = bench();
    b.set(reg::CR, TEN | SOFTWARE).set(DHR, 0x123).set(reg::CR2, SWTRIG | INTEREN);
    assert_eq!((b.read(DOR), b.read(reg::CR2)), (0, SWTRIG | INTEREN));
    wait(&mut b, 1);
    assert_eq!((b.read(DOR), b.read(reg::CR2)), (0x123, INTEREN));
    for (tsel, what) in [(5, "reserved"), (6, "EXTI line 9")] {
        assert!(b.refused(reg::CR, TEN | tsel << 3).contains(what));
    }
}

/// RM section 13.3.11: where the base and the amplitude are above 4095, "the
/// counter starts to decrement when DAC_DOR gets to its maximum", down to the
/// base. With a base of 4095 the output stays there.
#[test]
fn a_triangle_wave_turns_at_the_maximum() {
    let (mut b, _) = bench();
    // An amplitude of 7.
    b.set(DHR, 0xFFD).set(reg::CR, TEN | SOFTWARE | 0b10 << 6 | 2 << 8);
    let next = |b: &mut Bench| {
        b.set(reg::CR2, SWTRIG);
        wait(b, 8);
        b.read(DOR)
    };
    let wave = [(); 7].map(|()| next(&mut b));
    assert_eq!(wave, [0xFFD, 0xFFE, 0xFFF, 0xFFE, 0xFFD, 0xFFE, 0xFFF]);
    b.set(DHR, 0xFFF);
    assert_eq!([(); 3].map(|()| next(&mut b)), [0xFFF; 3]);
    assert_eq!(found(&b), []);
}

/// RM section 13.3.9.1: a trigger by a timer requests the next data from the
/// DMA, whose request 1 the DAC is (section 9.3.2). Section 13.3.9.2: one that
/// comes before that is served sets DMAUDR.
#[test]
fn a_timers_trigger_requests_the_next_data() {
    let (mut b, _) = bench();
    b.or(RCC_APBENR1, 1 << 4).or(crate::testing::RCC_AHBENR, 1);
    write(&mut b, TIM6 + 4, 0b010 << 4);
    write(&mut b, TIM6 + 0x2C, 99);
    for (address, item) in [(RAM, 0x222), (RAM + 4, 0x333)] {
        write(&mut b, address, item);
    }
    write(&mut b, SYSCFG + 8, 0x3F_3F01);
    write(&mut b, DMA + 0x0C, 2);
    write(&mut b, DMA + 0x10, DAC + DHR);
    write(&mut b, DMA + 0x14, RAM);
    // Words, MINC and DIR, and then EN.
    let ccr = 0b1010 << 12 | 1 << 10 | 1 << 5;
    write(&mut b, DMA + 0x08, ccr);
    write(&mut b, DMA + 0x08, ccr | 1);
    b.set(DHR, 0x111).set(reg::CR, TEN | DMAEN | DMAUDRIE);
    let start = b.mcu.cycles();
    write(&mut b, TIM6, 1);
    for (index, expected) in (1..).zip([0x111, 0x222, 0x333]) {
        b.at(start + 100 * index + 20);
        assert_eq!((b.read(DOR), b.read(reg::SR)), (expected, 0));
    }
    b.at(start + 420);
    assert_eq!(b.read(reg::SR), DMAUDR);
    assert!(b.requests(IRQ));
    write(&mut b, TIM6, 0);
    b.set(reg::SR, DMAUDR);
    assert_eq!(b.read(reg::SR), 0);
}

/// RM section 12.5.11: channel 30 of the ADC is the DAC's output. Section
/// 13.3.4.1 has the ADC calibrate the DAC over it, with DACCEN.
#[test]
fn the_adc_converts_the_output() {
    const ADC: u32 = 0x4001_2400;
    let (mut b, _) = bench();
    b.or(RCC_APBENR2, 1 << 20);
    b.set(DHR, 2047).set(reg::CR, EN | DACCEN);
    write(&mut b, ADC + 0x308, 0b11 << 16); // CKMODE
    write(&mut b, ADC + 0x20, 0b111); // ADC_SMPR4: 640.5 cycles
    write(&mut b, ADC + 0x30, 30 << 6);
    write(&mut b, ADC + 8, 1);
    wait(&mut b, AWAKE + SETTLED);
    write(&mut b, ADC + 8, 1 << 2);
    wait(&mut b, 700);
    let code = b.mcu.read(ADC + 0x40, Size::Word).unwrap();
    assert!((2046..=2048).contains(&code), "{code}");
    assert_eq!(found(&b), []);
}
