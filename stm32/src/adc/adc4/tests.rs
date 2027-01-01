//! Tests of ADC4 on the STM32U545, against RM0456 rev 7 chapter 34 and DS14216
//! rev 5 tables 37, 108 and 111 to 113.
//!
//! The chip is on 3.3 V, and typical. HCLK is 4 MHz and clocks the ADC, so a
//! cycle of either is 250 ns, unless a test says otherwise.

use microsim_core::FindingKind;
use microsim_core::sim::net::Level;
use microsim_loader::{EM_ARM, elf_parse};

use super::super::u5::NO_CLOCK;
use super::super::u5::tests::*;
use super::*;
use crate::rcc::u5::hse_tests::with_crystal;
use crate::rcc::u5::kernels::tests::{hse_start, hsi16_start, pll2_start};
use crate::rcc::u5::tests::{SPIN, chip, of, one_wait_state};
use crate::stm32u545::{Config, Param, Standalone};
use crate::stm32u585;

mod concurrent;
mod dma;
mod inside;
mod watchdog;

const ADC: u32 = 0x4602_1000;
const AHB3RSTR: u32 = 0x4602_0C6C;
const CFGR2: u32 = 0x4602_0C20;
const PLL2CFGR: u32 = 0x4602_0C2C;
/// ADC4EN in RCC_AHB3ENR, and ADC4RST in RCC_AHB3RSTR.
const ADC4EN: u32 = 1 << 5;
/// ADC4 in table 186.
const IRQ: u32 = 113;

/// EXTEN for rising edges, and EXTSEL for TRGO of TIM6: tables 329 and 331.
const RISING: u32 = 0b01 << 10;
const FALLING: u32 = 0b10 << 10;
const BY_TIM6: u32 = RISING | 4 << 6;
/// A period of the clock.
const CYCLE: Time = Time::from_ns(250);

type Bench = super::super::u5::tests::Bench<ADC>;

fn bench() -> Bench {
    bench_of(chip())
}

/// The chip with PLL2's output R at 160 MHz divided by `r`, and the HSE at 8
/// MHz.
fn clocked(r: u32) -> Standalone {
    let mut mcu = with_crystal(8_000_000);
    pll2_start(&mut mcu, r);
    hse_start(&mut mcu);
    mcu
}

/// The chip with what the ADC needs.
fn bench_of(mcu: Standalone) -> Bench {
    let mut b = Bench::of(mcu);
    b.or(AHB3ENR, ADC4EN).us(1);
    b
}

/// The bench with the ADC calibrated and enabled, and ADC_ISR clear.
fn ready() -> Bench {
    let mut b = bench();
    b.on();
    b
}

impl Bench {
    /// Give a command in ADC_CR.
    #[track_caller]
    fn command(&mut self, bit: u32) -> &mut Self {
        self.set(reg::CR, ADVREGEN | bit)
    }

    /// The steps of sections 34.4.3 to 34.4.5.
    #[track_caller]
    fn calibrated(&mut self) -> &mut Self {
        self.command(0).us(30).command(ADCAL).us(40);
        self.set(reg::ISR, FLAGS)
    }

    #[track_caller]
    fn on(&mut self) -> &mut Self {
        self.calibrated().command(ADEN).us(10).set(reg::ISR, FLAGS)
    }

    /// PC0 to PC3, channels 1 to 4, at 1/16 to 4/16 of VDDA: 0x100 to 0x400.
    fn four(&mut self) -> &mut Self {
        for (pin, sixteenths) in [("PC0", 1.0), ("PC1", 2.0), ("PC2", 3.0), ("PC3", 4.0)] {
            self.volts(pin, VDDA * sixteenths / 16.0);
        }
        self
    }

    /// Convert by software, and read each result as it comes.
    #[track_caller]
    fn converted(&mut self, count: usize) -> Vec<u32> {
        self.command(ADSTART);
        (0..count).map(|_| self.result()).collect()
    }

    /// Wait for EOC, and read ADC_DR.
    #[track_caller]
    fn result(&mut self) -> u32 {
        for _ in 0..4000 {
            if self.get(reg::ISR) & EOC != 0 {
                return self.get(reg::DR);
            }
            self.cycles(1);
        }
        panic!("no conversion ends");
    }

    /// Whether the ADC requests its interrupt.
    fn interrupts(&mut self) -> bool {
        let cycle = self.mcu.cycles();
        self.mcu.chip.io.interrupts(cycle).contains(IRQ)
    }

    /// The time from TRGO of TIM6 to the DMA request for the result.
    fn latency(&self) -> Time {
        self.rises("ADC4_DMA")[0] - self.rises("TIM6_TRGO")[0]
    }
}

// ---- power ----

/// Section 34.4.3: "LDORDY is set after the ADC voltage regulator startup
/// time", and cleared by writing 1. DS14216 table 108 has 25 µs at most.
#[test]
fn ldordy_is_set_once_the_regulator_has_started() {
    let mut b = bench();
    b.command(0);
    assert_eq!(b.get(reg::ISR), 0);
    assert_eq!(b.us(26).get(reg::ISR), LDORDY);
    assert_eq!(b.set(reg::ISR, LDORDY).get(reg::ISR), 0);
    assert_eq!(b.us(26).get(reg::ISR), 0);
}

/// Section 34.4.3: "The software must wait for the ADC voltage regulator
/// startup time … before launching a calibration or enabling the ADC."
#[test]
fn a_regulator_in_use_too_soon_is_a_finding() {
    for command in [ADCAL, ADEN] {
        let mut b = bench();
        b.allow(FindingKind::Busy).command(0).us(5).command(command);
        assert_eq!(b.kinds(), [FindingKind::Busy]);
    }
    // A look at LDORDY counts until the regulator goes off.
    let mut b = bench();
    b.allow(FindingKind::Busy).command(0).us(30);
    assert_eq!(b.get(reg::ISR), LDORDY);
    b.set(reg::CR, 0).command(0).command(ADCAL);
    assert_eq!(b.kinds(), [FindingKind::Busy]);
    // Waiting for the longest time does too, without a look at LDORDY.
    let mut b = bench();
    b.command(0).us(26).command(ADCAL).us(40);
    assert_eq!(b.kinds(), []);
}

/// Section 34.4.4: "ADCAL bit stays at 1 during all the calibration sequence",
/// for the 123 cycles of DS14216 table 108. "After this, the calibration factor
/// can be read" from ADC_DR and ADC_CALFACT, and EOCAL is set.
#[test]
fn a_calibration_takes_123_cycles() {
    for (presc, divider) in [(0, 1), (1, 2), (3, 6)] {
        let mut b = bench();
        b.set(reg::CCR, presc << 18).command(0).us(30).set(reg::ISR, FLAGS);
        let start = b.mcu.cycles();
        b.command(ADCAL);
        assert_eq!(b.get(reg::CR), ADCAL | ADVREGEN);
        while b.get(reg::CR) & ADCAL != 0 {
            assert_eq!([b.get(reg::ISR), b.get(reg::DR), b.get(reg::CALFACT)], [0; 3]);
            b.cycles(1);
        }
        let cycles = b.mcu.cycles() - start;
        assert!((123 * divider..123 * divider + 3).contains(&cycles), "{cycles}");
        assert_eq!(b.get(reg::ISR), EOCAL);
        assert_eq!([b.get(reg::DR), b.get(reg::CALFACT)], [FACTOR; 2]);
    }
}

/// Section 34.4.4: "It can be initiated only when all the following conditions
/// are met", and the procedure with DPD and DMAEN.
#[test]
fn a_calibration_needs_the_adc_off_and_the_regulator_on() {
    let what = "ADCAL in ADC4_CR without ADVREGEN, or with ADEN, AUTOFF, DPD or DMAEN set";
    assert_eq!(bench().refused(reg::CR, ADCAL), what);
    assert_eq!(ready().refused(reg::CR, ADVREGEN | ADCAL), what);
    for (register, value) in [(reg::PWRR, AUTOFF), (reg::PWRR, AUTOFF | DPD), (reg::CFGR1, DMAEN)] {
        let mut b = bench();
        b.command(0).us(30).set(register, value);
        assert_eq!(b.refused(reg::CR, ADVREGEN | ADCAL), what);
    }
}

/// Section 34.4.3, note: "When the internal voltage regulator is disabled, the
/// internal analog calibration factor is reset, and a new calibration must be
/// performed."
#[test]
fn a_conversion_without_a_calibration_is_a_finding() {
    let mut b = bench();
    b.allow(FindingKind::SetupTime).calibrated().set(reg::CR, 0).command(0).us(30);
    b.command(ADEN).us(10).four().set(reg::CHSELR, 1 << 1);
    assert_eq!(b.converted(1), [0x100]);
    assert_eq!(b.kinds(), [FindingKind::SetupTime]);
}

/// Section 34.4.4: "The calibration factor can be written if the ADC is enabled
/// but not converting", for "the next start of conversion".
#[test]
fn a_kept_calibration_factor_may_be_written() {
    let mut b = bench();
    b.command(0).us(30);
    let what = "a write of ADC4_CALFACT without ADEN or with ADSTART set";
    assert_eq!(b.refused(reg::CALFACT, FACTOR), what);
    b.command(ADEN).us(10).set(reg::CALFACT, FACTOR).four().set(reg::CHSELR, 1 << 1);
    assert_eq!(b.converted(1), [0x100]);
    assert_eq!((b.get(reg::CALFACT), b.kinds()), (FACTOR, vec![]));
    let what = "an ADC4 conversion with a calibration factor of another chip";
    assert_eq!(b.set(reg::CALFACT, FACTOR + 1).refused(reg::CR, ADVREGEN | ADSTART), what);
    assert_eq!(b.refused(reg::CALFACT, 0x80), RESERVED);
}

/// Section 34.4.5: "The ADEN bit cannot be set while the ADCAL bit is set, and
/// during four ADC clock cycles after the ADCAL bit is cleared".
#[test]
fn aden_waits_for_four_cycles_after_a_calibration() {
    let what = "ADEN in ADC4_CR during a calibration or in the 4 cycles after it";
    let calibrating = || {
        let mut b = bench();
        b.set(reg::CCR, 3 << 18).command(0).us(30).command(ADCAL).us(1);
        b
    };
    assert_eq!(calibrating().refused(reg::CR, ADVREGEN | ADEN), what);
    // Four cycles are 24 of HCLK here.
    for (cycles, is_refused) in [(20, true), (25, false)] {
        let mut b = calibrating();
        while b.get(reg::CR) & ADCAL != 0 {
            b.cycles(1);
        }
        b.cycles(cycles);
        let write = b.mcu.write(ADC + reg::CR, Size::Word, ADVREGEN | ADEN);
        assert_eq!(write.is_err(), is_refused);
    }
}

/// DS14216 table 108, tSTAB: "(3 × 1/fADC) + 1 conversion". Section 34.4.5:
/// "The ADRDY flag is set as soon as the ADC is ready for operation."
#[test]
fn adrdy_is_set_after_three_cycles_and_a_conversion() {
    for (smpr, cfgr1, cycles) in [(0, 0, 17), (3, 0, 28), (0, RES, 11)] {
        let mut b = bench();
        b.calibrated().set(reg::SMPR, smpr).set(reg::CFGR1, cfgr1);
        let start = b.mcu.cycles();
        b.command(ADEN);
        while b.get(reg::ISR) & ADRDY == 0 {
            b.cycles(1);
        }
        let taken = b.mcu.cycles() - start;
        assert!((cycles..cycles + 3).contains(&taken), "{taken}");
        assert_eq!(b.get(reg::CR), ADVREGEN | ADEN);
    }
}

/// Section 34.4.8: ADSTART "only if the ADC is enabled", and ADSTP too.
#[test]
fn conversions_need_the_adc_enabled() {
    let what = "ADSTART in ADC4_CR before ADC4 is enabled and ADRDY set";
    let mut b = bench();
    b.calibrated().set(reg::CHSELR, 1 << 1);
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTP), "ADSTP in ADC4_CR with ADEN clear");
    assert_eq!(b.command(ADEN).refused(reg::CR, ADVREGEN | ADSTART), what);
    let mut b = bench();
    assert_eq!(b.refused(reg::CR, ADEN), "ADEN in ADC4_CR with ADVREGEN clear");
}

/// Sections 34.4.5 and 34.7.3: ADDIS clears ADEN and itself, and "is only
/// effective when ADEN = 1 and ADSTART = 0". ADVREGEN "can be cleared only if
/// ADEN is set to 0".
#[test]
fn addis_disables_the_adc() {
    let mut b = ready();
    let what = "a change of ADVREGEN in ADC4_CR while ADC4 is not disabled";
    assert_eq!(b.refused(reg::CR, 0), what);
    assert_eq!(b.command(ADDIS).get(reg::CR), ADVREGEN);
    assert_eq!(b.command(ADDIS).get(reg::CR), ADVREGEN);
    assert_eq!(b.set(reg::CR, 0).get(reg::CR), 0);
    // The factor stays while the ADC is off, not while the regulator is.
    let mut b = ready();
    b.command(ADDIS).command(ADEN).us(10).four().set(reg::CHSELR, 1 << 1);
    assert_eq!((b.converted(1), b.kinds()), (vec![0x100], vec![]));
    let mut b = ready();
    b.set(reg::CFGR1, BY_TIM6).set(reg::CHSELR, 1 << 1).command(ADSTART);
    let what = "ADDIS in ADC4_CR while ADSTART is set";
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADDIS), what);
    let what = "several commands in one write of ADC4_CR";
    assert_eq!(bench().refused(reg::CR, ADEN | ADSTART), what);
}

// ---- conversions ----

/// Table 332 and section 34.7.6, and table 330 with 4 cycles from the trigger:
/// the result comes after the sampling time and tSAR.
#[test]
fn a_conversion_takes_its_sampling_time_and_the_bits() {
    let samplings = [1.5, 3.5, 7.5, 12.5, 19.5, 39.5, 79.5, 814.5];
    let sars = [12.5, 10.5, 8.5, 6.5];
    for (smp, sampling) in samplings.into_iter().enumerate() {
        for (res, sar) in sars.into_iter().enumerate() {
            // Both selections, with SMPSEL1 for the second.
            for smpr in [smp, smp << 4 | 1 << 9] {
                let mut b = bench();
                b.calibrated().tim6(4000).four();
                b.set(reg::SMPR, smpr as u32).set(reg::CHSELR, 1 << 1);
                b.set(reg::CFGR1, BY_TIM6 | (res as u32) << 2 | DMAEN);
                b.set(reg::CFGR2, LFTRIG).command(ADEN).us(300).command(ADSTART).run().us(1300);
                // LFTRIG adds two.
                let cycles = (4.0 + 2.0 + sampling + sar) as u64;
                assert_eq!(b.latency(), CYCLE * cycles, "SMP {smp}, RES {res}");
            }
        }
    }
}

/// Table 330: 4 cycles of the ADC's clock from the trigger to the conversion
/// with HCLK or half of it, and 3.75 with a quarter. With an odd number of
/// cycles of HCLK, a conversion ends between two edges of the ADC's clock.
#[test]
fn the_latency_of_a_trigger_is_that_of_table_330() {
    for (presc, hclks) in [(0, 18), (1, 36), (2, 15 + 14 * 4), (3, 108), (7, 288)] {
        let mut b = bench();
        b.set(reg::CCR, presc << 18).calibrated_slowly(1 << presc).tim6(320).four();
        b.set(reg::CHSELR, 1 << 1).set(reg::CFGR1, BY_TIM6 | DMAEN);
        b.command(ADSTART).run().us(170);
        assert_eq!(b.latency(), CYCLE * hclks, "PRESC {presc}");
    }
}

impl Bench {
    /// [`Bench::on`] for a clock that is up to `divider` times slower.
    fn calibrated_slowly(&mut self, divider: u64) -> &mut Self {
        self.command(0).us(30).command(ADCAL).us(520).command(ADEN).us(5 * divider.min(16))
    }
}

/// Section 34.4.14: ADSTART has the same latency with EXTEN at 00. Section
/// 34.4.19: EOSMP is set at the end of the sampling.
#[test]
fn a_start_by_software_converts_at_once() {
    let mut b = ready();
    b.four().set(reg::CHSELR, 1 << 1).set(reg::SMPR, 1);
    let start = b.mcu.cycles();
    b.command(ADSTART);
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN | ADSTART);
    let mut seen = Vec::new();
    while seen.len() < 2 {
        let isr = b.get(reg::ISR);
        if seen.last().is_none_or(|&(_, last)| last != isr) && isr != 0 {
            seen.push((b.mcu.cycles() - start, isr));
        }
        b.cycles(1);
    }
    // The sampling ends 7.5 cycles after the start, and the conversion 20.
    let [(sampled, first), (done, second)] = seen[..] else { unreachable!() };
    assert_eq!((first, second), (EOSMP, EOSMP | EOC | EOS));
    assert!((8..10).contains(&sampled), "{sampled}");
    assert!((20..22).contains(&done), "{done}");
    // Section 34.4.13: ADSTART is cleared with EOS.
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN);
}

/// The channels of DS14216 table 27 on this package.
#[test]
fn each_pin_has_its_channel() {
    for (pin, channel) in [
        ("PC0", 1),
        ("PC1", 2),
        ("PC2", 3),
        ("PC3", 4),
        ("PA4", 9),
        ("PA5", 10),
        ("PA6", 11),
        ("PB0", 18),
        ("PB1", 19),
        ("PA7", 20),
    ] {
        let mut b = ready();
        b.volts(pin, 1.65).set(reg::CHSELR, 1 << channel);
        assert_eq!(b.converted(1), [0x800], "{pin}");
    }
}

/// DS13086 rev 10 table 27 has channels on more pins, here of a UFBGA169. They
/// are "ADC4_IN5" to "ADC4_IN8", "ADC4_IN15" to "ADC4_IN17", and those of PC4
/// and PC5.
#[test]
fn each_pin_of_a_larger_package_has_its_channel() {
    for (pin, channel) in [
        ("PF14", 5),
        ("PF15", 6),
        ("PG0", 7),
        ("PG1", 8),
        ("PD11", 15),
        ("PD12", 16),
        ("PD13", 17),
        ("PC4", 22),
        ("PC5", 23),
    ] {
        let config = Config::new(stm32u585::device()).params(Param::Typical).skip_start_up();
        let mut b = bench_of(of(config));
        b.vref(VDDA).on();
        b.volts(pin, VDDA / 2.0).set(reg::CHSELR, 1 << channel);
        assert_eq!(b.converted(1), [0x800], "{pin}");
    }
}

/// Figure 291: DR by RES and ALIGN, for 0xABC with 12 bits.
#[test]
fn a_result_has_the_bits_of_res_at_either_end() {
    let expected = [[0xABC, 0xABC0], [0x2AF, 0xABC0], [0xAC, 0xAC00], [0x2B, 0xAC]];
    for (res, row) in expected.into_iter().enumerate() {
        for (align, expected) in [0, ALIGN].into_iter().zip(row) {
            let mut b = bench();
            b.calibrated().volts("PC0", VDDA * f64::from(0xABC) / 4096.0);
            b.set(reg::CFGR1, (res as u32) << 2 | align).set(reg::CHSELR, 1 << 1);
            assert_eq!(b.command(ADEN).us(10).converted(1), [expected], "{res}, {align}");
        }
    }
}

/// DS14216 table 108: VAIN is from 0 to VREF+.
#[test]
fn a_result_ends_at_4095() {
    let mut b = ready();
    b.set(reg::CHSELR, 1 << 1);
    for (volts, code) in [(0.0, 0), (VDDA, 4095), (VDDA * 4094.4 / 4096.0, 4094)] {
        assert_eq!(b.volts("PC0", volts).converted(1), [code]);
    }
}

/// Section 34.4.9: "the channels are scanned in a forward direction … or
/// backward direction".
#[test]
fn channels_are_converted_by_number_in_either_direction() {
    let mut b = ready();
    b.four().set(reg::CHSELR, 0b1_1010);
    assert_eq!(b.converted(3), [0x100, 0x300, 0x400]);
    b.command(ADSTP).set(reg::CFGR1, SCANDIR);
    assert_eq!(b.converted(3), [0x400, 0x300, 0x100]);
}

/// Section 34.4.9: "Any order can be configured", and "If the sequencer detects
/// SQx[3:0] = 0b1111, the following SQx[3:0] registers are ignored".
#[test]
fn a_sequence_may_have_any_order() {
    let mut b = ready();
    b.four().set(reg::CFGR1, CHSELRMOD | SCANDIR).set(reg::CHSELR, 0x1111_F214);
    assert_eq!(b.converted(3), [0x400, 0x100, 0x200]);
    assert_eq!(b.us(10).get(reg::ISR) & (EOC | EOS), EOS);
    b.command(ADSTP).set(reg::CHSELR, 0x1234_4321);
    let eight = [0x100, 0x200, 0x300, 0x400, 0x400, 0x300, 0x200, 0x100];
    assert_eq!(b.converted(8), eight);
    assert_eq!(b.get(reg::CR) & ADSTART, 0);
}

/// Section 34.4.12: "a new sequence restarts immediately", without a latency.
/// Section 34.4.15: ADSTP ends it.
#[test]
fn a_continuous_sequence_goes_on_until_adstp() {
    let mut b = ready();
    b.four().set(reg::CFGR1, CONT).set(reg::CHSELR, 0b110);
    assert_eq!(b.converted(5), [0x100, 0x200, 0x100, 0x200, 0x100]);
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN | ADSTART);
    b.command(ADSTP);
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN);
    b.set(reg::ISR, FLAGS);
    assert_eq!(b.us(20).get(reg::ISR), 0);
    // "restarting the ADC would re-start a new sequence"
    assert_eq!(b.converted(1), [0x100]);
}

/// Sections 34.4.12 and 34.4.14: the period of continuous conversions is
/// tSMPL + tSAR.
#[test]
fn continuous_conversions_follow_without_a_gap() {
    let mut b = ready();
    b.four().set(reg::CFGR1, CONT | DMAEN | DMACFG).set(reg::CHSELR, 1 << 1);
    b.command(ADSTART);
    for _ in 0..3 {
        b.us(5).get(reg::DR);
    }
    let rises = b.rises("ADC4_DMA");
    let gaps = rises.windows(2).map(|pair| pair[1] - pair[0]);
    assert!(gaps.into_iter().all(|gap| gap.as_ps().is_multiple_of((CYCLE * 14).as_ps())));
}

/// Section 34.4.17's example.
#[test]
fn a_discontinuous_sequence_converts_a_channel_for_each_start() {
    let mut b = ready();
    b.four().set(reg::CFGR1, DISCEN).set(reg::CHSELR, 0b1_0110);
    for (code, eos) in [(0x100, 0), (0x200, 0), (0x400, EOS), (0x100, 0)] {
        assert_eq!(b.converted(1), [code]);
        assert_eq!(b.us(10).get(reg::ISR) & (EOC | EOS), eos);
        // Section 34.4.13: ADSTART is cleared with EOC.
        assert_eq!(b.get(reg::CR) & ADSTART, 0);
        b.set(reg::ISR, FLAGS);
    }
    b.command(ADSTP);
    assert_eq!(b.converted(1), [0x100]);
    let what = "CONT together with DISCEN or TOVS in ADC4_CFGR1 and ADC4_CFGR2";
    b.command(ADSTP).set(reg::CFGR1, DISCEN | CONT);
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
}

/// Section 34.4.24: "a new conversion can start only if the previous data has
/// been treated, once the ADC_DR register has been read or if the EOC bit has
/// been cleared".
#[test]
fn wait_holds_the_next_conversion_until_adc_dr_is_read() {
    let mut b = ready();
    b.four().set(reg::CFGR1, WAIT).set(reg::CHSELR, 0b1110).command(ADSTART).us(50);
    assert_eq!(b.get(reg::ISR) & (EOS | OVR | EOC), EOC);
    assert_eq!(b.get(reg::DR), 0x100);
    assert_eq!(b.us(3).get(reg::ISR) & EOC, 0);
    assert_eq!(b.us(20).get(reg::ISR) & (EOS | OVR | EOC), EOC);
    // Clearing EOC does too, without a read of 0x200.
    b.set(reg::ISR, EOC).us(20);
    assert_eq!(b.get(reg::ISR) & (EOS | OVR | EOC), EOC | EOS);
    // A start waits as well.
    b.command(ADSTART).us(20);
    assert_eq!(b.get(reg::CR) & ADSTART, ADSTART);
    assert_eq!(b.get(reg::DR), 0x300);
    assert_eq!(b.result(), 0x100);
}

/// Section 34.4.24, note: "Any hardware triggers which occur while a conversion
/// is ongoing or during the wait time preceding the read access are ignored."
#[test]
fn a_trigger_during_the_wait_is_ignored() {
    let mut b = ready();
    b.four().tim6(80).set(reg::CFGR1, BY_TIM6 | WAIT).set(reg::CHSELR, 0b10);
    b.command(ADSTART).run().us(70);
    assert_eq!(b.get(reg::ISR) & (EOC | OVR), EOC);
    b.get(reg::DR);
    assert_eq!(b.us(5).get(reg::ISR) & EOC, 0);
    assert_eq!(b.us(20).get(reg::ISR) & EOC, EOC);
}

/// Table 329, but for the LPTIMs and EXTI. By table 331 EXTEN takes rising
/// edges, falling ones or both, here those of TIM6's pulses.
#[test]
fn each_trigger_has_its_number() {
    // The timer, its enable bit, the field of TIMx_CR2 for an update, and its
    // number.
    let timers = [
        ("TIM1", 0x4001_2C00, APB2ENR, 11, 0b0010 << 20, 0),
        ("TIM2", 0x4000_0000, APB1ENR1, 0, 0b010 << 4, 2),
        ("TIM15", 0x4001_4000, APB2ENR, 16, 0b010 << 4, 3),
        ("TIM6", TIM6, APB1ENR1, 4, 0b010 << 4, 4),
    ];
    for (name, base, enable, bit, cr2, select) in timers {
        for selected in 0..7 {
            let mut b = ready();
            b.or(enable, 1 << bit).us(1).put(base + 4, cr2);
            b.four().set(reg::CHSELR, 0b10).set(reg::CFGR1, RISING | selected << 6);
            // TIMx_EGR's UG.
            b.command(ADSTART).put(base + 0x14, 1).us(20);
            let expected = if selected == select { EOC } else { 0 };
            assert_eq!(b.get(reg::ISR) & EOC, expected, "{name}, {selected}");
        }
    }
}

/// Table 329: tim1_oc4.
#[test]
fn channel_4_of_tim1_triggers_a_conversion() {
    const TIM1: u32 = 0x4001_2C00;
    let mut b = ready();
    b.or(APB2ENR, 1 << 11).us(1);
    // CCMR2's OC4M for PWM mode 2, CCER's CC4E, ARR, CCR4 and BDTR's MOE.
    b.put(TIM1 + 0x1C, 0b111 << 12).put(TIM1 + 0x20, 1 << 12);
    b.put(TIM1 + 0x2C, 199).put(TIM1 + 0x40, 100).put(TIM1 + 0x44, 1 << 15);
    b.four().set(reg::CHSELR, 0b10).set(reg::CFGR1, RISING | 1 << 6);
    b.command(ADSTART).us(10).put(TIM1, 1).us(24);
    assert_eq!(b.get(reg::ISR) & EOC, 0);
    assert_eq!(b.us(10).get(reg::ISR) & EOC, EOC);
}

/// Table 329: lptim1_ch1 and lptim3_ch2.
#[test]
fn the_lptims_trigger_a_conversion() {
    for (base, bit, signal, select) in
        [(0x4600_4400, 11, "LPTIM1_CH1", 5), (0x4600_4800, 12, "LPTIM3_CH2", 6)]
    {
        let mut b = ready();
        b.or(APB3ENR, 1 << bit).or(RCC_CR, 1 << 4).us(10);
        b.four().set(reg::CHSELR, 0b10).set(reg::CFGR1, RISING | select << 6);
        b.command(ADSTART);
        // LPTIM_CCMR1's CC1E and CC2E, LPTIM_CR, LPTIM_ARR, LPTIM_CCR1 and
        // LPTIM_CCR2, and a start.
        b.put(base + 0x2C, 1 << 1 | 1 << 17).put(base + 0x10, 1).us(5);
        b.put(base + 0x18, 40).put(base + 0x14, 20).put(base + 0x34, 20).us(5);
        assert_eq!(b.get(reg::ISR) & EOC, 0);
        b.put(base + 0x10, 0b11).us(40);
        assert!(!b.rises(signal).is_empty());
        assert_eq!(b.get(reg::ISR) & EOC, EOC, "{signal}");
    }
}

/// Table 329, exti15, and table 331.
#[test]
fn exten_selects_the_edges_of_line_15() {
    for (exten, rising, falling) in
        [(RISING, true, false), (FALLING, false, true), (RISING | FALLING, true, true)]
    {
        let mut b = ready();
        // PA15 as an input, which EXTI_EXTICR4 has on line 15 after a reset.
        b.or(AHB2ENR1, 1).put(0x4202_0000, 0xABFF_FFFF & !(0b11 << 30));
        // GPIOA_PUPDR without the pull-up of JTDI.
        b.put(0x4202_000C, 0).volts("PA15", 0.0).four().set(reg::CHSELR, 0b10);
        b.set(reg::CFGR1, exten | 7 << 6).command(ADSTART).us(10);
        for (volts, expected) in [(VDDA, rising), (0.0, falling)] {
            b.volts("PA15", volts).us(10);
            assert_eq!(b.get(reg::ISR) & EOC != 0, expected);
            b.set(reg::ISR, FLAGS);
        }
    }
}

/// Section 34.4.16: "Any hardware triggers which occur while a conversion is
/// ongoing are ignored" and "If bit ADSTART is cleared, any hardware triggers
/// which occur are ignored". ADSTART stays set (section 34.4.13).
#[test]
fn a_trigger_during_a_conversion_is_ignored() {
    let mut b = ready();
    b.four().set(reg::CHSELR, 0b1_1110).set(reg::CFGR1, BY_TIM6 | DMAEN | DMACFG | OVRMOD);
    b.tim6(40).run().us(30);
    assert_eq!(b.get(reg::ISR), 0);
    // A sequence takes 4 + 4 × 14 cycles, so every second trigger starts one.
    b.command(ADSTART);
    let ends: Vec<_> = (0..12).map(|_| (b.result(), b.mcu.cycles()).1).collect();
    for (from, to) in [(0, 4), (4, 8)] {
        assert!((77..=83).contains(&(ends[to] - ends[from])), "{ends:?}");
    }
    assert_eq!(b.get(reg::CR) & ADSTART, ADSTART);
}

/// Section 34.4.15: "any ongoing conversion is aborted and the result is
/// discarded".
#[test]
fn adstp_discards_the_conversion() {
    let mut b = ready();
    b.four().set(reg::CHSELR, 0b110).command(ADSTART).cycles(25).command(ADSTP);
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN);
    assert_eq!(b.us(10).get(reg::DR), 0x100);
    assert_eq!(b.get(reg::ISR) & (EOS | EOC), 0);
}

/// Section 34.4.23: OVR is set if EOC "is still at 1 at the time when a new
/// conversion completes". OVRMOD keeps the old data or takes the new.
#[test]
fn an_overrun_keeps_or_replaces_the_data() {
    for (ovrmod, first, second) in [(0, 0x100, 0x100), (OVRMOD, 0x300, 0x300)] {
        let mut b = ready();
        b.four().set(reg::CFGR1, ovrmod).set(reg::CHSELR, 0b1110).command(ADSTART).us(20);
        assert_eq!(b.get(reg::ISR) & (OVR | EOC | EOS), OVR | EOC | EOS);
        assert_eq!(b.get(reg::DR), first);
        // "If OVR remains at 1, further conversions can be performed but the
        // resulting data is discarded."
        b.command(ADSTART).cycles(20);
        let expected = if ovrmod == 0 { OVR } else { OVR | EOC };
        assert_eq!(b.get(reg::ISR) & (OVR | EOC), expected);
        assert_eq!(b.us(20).get(reg::DR), second);
        b.set(reg::ISR, OVR);
        assert_eq!(b.get(reg::ISR) & OVR, 0);
    }
}

/// Section 34.4.22: LFTRIG for "a time longer than the maximum tIDLE value".
/// DS14216 table 108 has the lowest sampling rates, 0.01 Msps with 12 bits and
/// 0.0175 with 6. AUTOFF needs none.
#[test]
fn a_start_long_after_the_last_needs_lftrig() {
    let idle = |cfgr1, cfgr2, pwrr, us: [u64; 2]| {
        let mut b = bench();
        b.allow(FindingKind::ClockFrequency).calibrated().four().set(reg::PWRR, pwrr);
        b.set(reg::CFGR1, cfgr1).set(reg::CFGR2, cfgr2).set(reg::CHSELR, 0b10);
        b.command(ADEN).us(us[0]).converted(1);
        b.us(us[1]).converted(1);
        b.kinds().len()
    };
    assert_eq!(idle(0, 0, 0, [90, 90]), 0);
    assert_eq!(idle(0, 0, 0, [110, 90]), 1);
    assert_eq!(idle(0, 0, 0, [90, 110]), 1);
    assert_eq!(idle(RES, 0, 0, [50, 65]), 1);
    assert_eq!(idle(0, LFTRIG, 0, [200, 200]), 0);
    assert_eq!(idle(0, 0, AUTOFF, [200, 200]), 0);
}

// ---- what the ADC needs ----

/// Section 34.4.8: these "only … if the ADC is not converting", as section 34.7
/// says of each register. HT and LT may change (section 34.4.25).
#[test]
fn settings_may_not_change_while_adstart_is_set() {
    let armed = || {
        let mut b = ready();
        b.set(reg::CHSELR, 0b10).set(reg::CFGR1, BY_TIM6).command(ADSTART);
        b
    };
    for (register, value) in [
        (reg::IER, EOC),
        (reg::CFGR1, BY_TIM6 | DMAEN),
        (reg::CFGR2, LFTRIG),
        (reg::SMPR, 1),
        (reg::CHSELR, 0b100),
        (reg::AWDCR[0], 1),
        (reg::AWDCR[1], 1),
        (reg::OR, 1),
        (reg::CCR, VREFEN),
    ] {
        assert_eq!(armed().refused(register, value), STARTED, "{register:#x}");
    }
    let mut b = armed();
    b.set(reg::CFGR1, BY_TIM6).set(reg::AWDTR[2], 0x0123_0045);
    assert_eq!(b.get(reg::AWDTR[2]), 0x0123_0045);
    let what = "a write of ADC4_CALFACT without ADEN or with ADSTART set";
    assert_eq!(b.refused(reg::CALFACT, FACTOR), what);
}

/// Sections 34.7.13 and 34.7.18 for ADC_PWRR and PRESC, and section 34.4.18:
/// "The RES[1:0] bit must only be changed when the ADEN bit is reset", where
/// section 34.7.4 has "ADSTART".
#[test]
fn some_settings_may_not_change_while_aden_is_set() {
    for (register, value) in [(reg::PWRR, AUTOFF), (reg::CCR, 1 << 18), (reg::CFGR1, 0b01 << 2)] {
        assert_eq!(ready().refused(register, value), ENABLED, "{register:#x}");
        let mut b = bench();
        assert_eq!(b.set(register, value).get(register), value);
    }
    let mut b = bench();
    b.command(0).us(30).command(ADCAL);
    assert_eq!(b.refused(reg::CCR, 1 << 18), ENABLED);
}

/// Section 34.4.13, note: "It is necessary to set ADSTP to 1 … before
/// reconfiguring or disabling the ADC, even if ADSTART bit is cleared".
#[test]
fn a_change_after_a_start_by_software_without_adstp_is_a_finding() {
    let changes: [fn(&mut Bench) -> &mut Bench; 3] =
        [|b| b.set(reg::SMPR, 1), |b| b.set(reg::CHSELR, 0b100), |b| b.command(ADDIS)];
    for change in changes {
        for (stops, findings) in [(false, vec![FindingKind::Busy]), (true, vec![])] {
            let mut b = ready();
            b.allow(FindingKind::Busy).four().set(reg::CHSELR, 0b10).converted(1);
            // HAL's interrupt handler does this.
            b.set(reg::IER, EOC).set(reg::IER, 0);
            if stops {
                b.command(ADSTP);
            }
            change(&mut b);
            assert_eq!(b.kinds(), findings);
        }
    }
}

/// Section 34.7: "Reserved, must be kept at reset value", and the reserved
/// values of OVSS and PRESC.
#[test]
fn reserved_bits_are_refused() {
    for (register, value) in [
        (reg::IER, 1 << 5),
        (reg::CR, 1 << 3),
        (reg::CFGR1, 1 << 9),
        (reg::CFGR1, AWD1EN | AWD1SGL | 24 << 26),
        (reg::CFGR2, 1 << 1),
        (reg::CFGR2, 9 << 5),
        (reg::SMPR, 1 << 3),
        (reg::AWDTR[0], 1 << 12),
        (reg::CHSELR, 1 << 24),
        (reg::AWDCR[0], 1 << 24),
        (reg::PWRR, 1 << 4),
        (reg::OR, 1 << 1),
        (reg::CCR, 1 << 17),
        (reg::CCR, 12 << 18),
    ] {
        assert_eq!(bench().refused(register, value), RESERVED, "{register:#x}");
    }
    let mut b = bench();
    assert_eq!(b.set(reg::CCR, 11 << 18).get(reg::CCR), 11 << 18);
    assert_eq!(b.set(reg::CFGR2, 8 << 5).get(reg::CFGR2), 8 << 5);
    // Section 34.4.29: "VREFSECSMP and VREFPROTEN bits must be set
    // simultaneously."
    let what = "VREFSECSMP in ADC4_PWRR without VREFPROT";
    assert_eq!(b.refused(reg::PWRR, VREFSECSMP), what);
    b.set(reg::PWRR, VREFPROT).set(reg::PWRR, VREFPROT | VREFSECSMP);
    assert_eq!(b.refused(reg::PWRR, DPD), "DPD in ADC4_PWRR without AUTOFF");
}

/// Section 34.4.9 and figure 283.
#[test]
fn a_start_needs_a_channel_that_the_chip_has() {
    for (chselr, what) in [
        (0, "a start of ADC4 without a channel in ADC4_CHSELR"),
        (1 << 5, "a channel of ADC4 that is reserved or that the package has no pin for"),
        (1 << 8, "a channel of ADC4 that is reserved or that the package has no pin for"),
        (1 << 15, "a channel of ADC4 that is reserved or that the package has no pin for"),
    ] {
        assert_eq!(ready().set(reg::CHSELR, chselr).refused(reg::CR, ADVREGEN | ADSTART), what);
    }
}

/// Section 13.3.2: "For the ADC, DAC, OPAMP and COMP, configure the desired I/O
/// in analog mode". A floating pin has no voltage.
#[test]
fn a_pin_has_to_be_analog_and_have_a_voltage() {
    let mut b = ready();
    // PC0 as an input.
    b.or(AHB2ENR1, 1 << 2).put(0x4202_0800, 0xFFFF_FFFC).four().set(reg::CHSELR, 0b10);
    let what = "an ADC channel on a pin that is not in analog mode";
    assert_eq!(b.command(ADSTART).fault(Time::from_us(5)), what);
    let mut b = ready();
    b.allow(FindingKind::FloatingInput).allow(FindingKind::UndefinedRegister);
    b.set(reg::CHSELR, 0b10).converted(1);
    assert_eq!(b.kinds(), [FindingKind::FloatingInput, FindingKind::UndefinedRegister]);
}

/// DS14216 table 108: VDDA from 1.62 V. PWR_SVMCR's ASV has it in use (section
/// 10.5.4).
#[test]
fn the_adc_needs_vdda() {
    let mut b = bench();
    b.command(0).us(30).put(PWR_SVMCR, 0);
    let what = "an ADC on with VDDA isolated (ASV in PWR_SVMCR clear)";
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADCAL), what);
    for (volts, is_refused) in [(1.6, true), (1.63, false)] {
        let mut b = bench_with_vdda(volts);
        let write = b.mcu.write(ADC + reg::CR, Size::Word, ADVREGEN | ADCAL);
        assert_eq!(write.map_err(self::what).err(), is_refused.then_some(LOW));
    }
}

const LOW: &str = "an ADC on with VDDA below 1.62 V";

/// The bench with the regulator on, and VDDA at `volts` on its own.
fn bench_with_vdda(volts: f64) -> Bench {
    let mcu = Standalone::wired(config(), |sim, rails, chip| {
        let net = sim.net_add("VDDA");
        sim.source_add(net, rails.gnd, volts);
        chip.supply("13", net)
    });
    let mut mcu = mcu.unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    let mut b = bench_of(mcu);
    b.command(0).us(30);
    b
}

/// DS14216 table 108: fADC from 0.14 to 55 MHz.
#[test]
fn a_clock_outside_its_range_is_a_finding() {
    // 4 MHz divided by 32 is 125 kHz, and by 16 250 kHz.
    for (presc, findings) in [(7, vec![]), (8, vec![FindingKind::ClockFrequency])] {
        let mut b = bench();
        b.allow(FindingKind::ClockFrequency).set(reg::CCR, presc << 18).command(0).us(30);
        b.command(ADCAL);
        assert_eq!(b.kinds(), findings);
    }
    // Enabling it checks the clock again.
    let mut b = bench();
    b.allow(FindingKind::ClockFrequency).calibrated().set(reg::CCR, 8 << 18).command(ADEN);
    assert_eq!(b.kinds(), [FindingKind::ClockFrequency]);
}

/// ES0587 rev 6 section 2.5.4, on revision Z only (table 3): the switches work
/// with ANASWVDD set and BOOSTEN clear. Otherwise they need one of the two
/// below 2.4 V: table 132, and note 2 of DS14216 table 108.
#[test]
fn the_analog_switches_need_their_supply() {
    for (cfgr1, findings) in [(ON_VDD, 0), (0, 1), (BOOSTER, 1), (ON_VDD | BOOSTER, 1)] {
        let mut b = bench_of(of(config().revision("Z").unwrap()));
        b.allow(FindingKind::Erratum).on().four().set(reg::CHSELR, 0b10);
        b.put(SYSCFG_CFGR1, cfgr1).us(1).converted(1);
        assert_eq!(b.kinds(), vec![FindingKind::Erratum; findings], "{cfgr1:#x}");
    }
    for (volts, cfgr1, findings) in [(2.3, 0, 1), (2.5, 0, 0), (2.3, ON_VDD, 0), (2.3, BOOSTER, 0)]
    {
        let mut b = bench_with_vdda(volts);
        b.allow(FindingKind::SetupTime).command(ADCAL).us(40).command(ADEN).us(10);
        b.put(SYSCFG_CFGR1, cfgr1).volts("PC0", volts / 2.0).set(reg::CHSELR, 0b10);
        assert_eq!(b.converted(1), [0x800]);
        assert_eq!(b.kinds(), vec![FindingKind::SetupTime; findings], "{volts}, {cfgr1:#x}");
    }
}

// ---- the kernel clock ----

/// RCC_CCIPR3's ADCDACSEL, section 11.8.48: 100 is the HSI16 and 101 MSIK. The
/// first edge of the clock comes within a period of the trigger, and that of
/// HCLK within one of its own.
#[test]
fn a_kernel_clock_of_its_own_clocks_the_adc() {
    for (adcdacsel, hz) in [(0b100, 16_000_000), (0b101, 4_000_000)] {
        let mut b = bench();
        hsi16_start(&mut b.mcu);
        b.or(RCC_CR, 1 << 4).us(10).or(CCIPR3, adcdacsel << 12);
        b.on().tim6(200).four().set(reg::SMPR, 4).set(reg::CHSELR, 0b10);
        b.set(reg::CFGR1, BY_TIM6 | DMAEN).command(ADSTART).run().us(80);
        let period = Time::from_ps(1_000_000_000_000 / hz);
        // 4 + 19.5 + 12.5.
        let latency = b.latency();
        assert!(latency >= period * 36, "{latency:?}");
        assert!(latency <= period * 37 + CYCLE, "{latency:?}");
        let changed = "a change of a clock of the ADCs or the DAC in RCC_CCIPR3 while it is in use";
        assert_eq!(what(b.mcu.write(CCIPR3, Size::Word, 0).unwrap_err()), changed);
    }
}

/// ADCDACSEL's 001 is SYSCLK, 010 the output R of PLL2 and 011 the HSE. HCLK is
/// half of SYSCLK, by HPRE.
#[test]
fn sysclk_pll2_and_the_hse_clock_the_adc() {
    for (adcdacsel, hz) in [(0b001, 4_000_000), (0b010, 16_000_000), (0b011, 8_000_000)] {
        let mut b = bench_of(clocked(10));
        b.put(CFGR2, 0b1000).or(CCIPR3, adcdacsel << 12);
        b.on().tim6(100).four().set(reg::SMPR, 4).set(reg::CHSELR, 0b10);
        b.set(reg::CFGR1, BY_TIM6 | DMAEN).command(ADSTART).run().us(80);
        let period = Time::from_ps(1_000_000_000_000 / hz);
        // 4 + 19.5 + 12.5.
        let latency = b.latency();
        assert!(latency >= period * 36, "{adcdacsel}: {latency:?}");
        assert!(latency <= period * 37 + CYCLE * 2, "{adcdacsel}: {latency:?}");
        let changed = "a change of a clock of the ADCs or the DAC in RCC_CCIPR3 while it is in use";
        assert_eq!(what(b.mcu.write(CCIPR3, Size::Word, 0).unwrap_err()), changed);
    }
}

/// With HPRE at 16, an edge of HCLK has 16 of SYSCLK. DS14216 table 108 has
/// fADC from 0.14 MHz, so HCLK at 250 kHz divided by 2 would be too slow.
#[test]
fn an_adc_on_sysclk_counts_the_edges_between_those_of_hclk() {
    let mut b = bench();
    b.put(CFGR2, 0b1011).or(CCIPR3, 0b001 << 12).set(reg::CCR, 1 << 18);
    b.command(0).us(30).command(ADCAL).us(200).set(reg::ISR, FLAGS).command(ADEN).us(20);
    b.set(reg::ISR, FLAGS).tim6(8).four().set(reg::SMPR, 4).set(reg::CHSELR, 0b10);
    b.set(reg::CFGR1, BY_TIM6 | DMAEN).command(ADSTART).run().us(80);
    // 36 cycles of 500 ns are 4.5 of HCLK.
    assert_eq!(b.latency(), Time::from_us(5 * 4));
}

/// The clock of an ADC that is on neither stops nor changes its frequency.
#[test]
fn rcc_keeps_the_clock_that_an_adc_runs_from() {
    let cr = |on: u32| (RCC_CR, on, 0);
    let pll2 = "PLL2's output R stopping or changing its frequency while an ADC or the DAC runs \
                from it";
    let hse = "switching off the HSE while an ADC or the DAC runs from it";
    let changed = "a change of a clock of the ADCs or the DAC in RCC_CCIPR3 while it is in use";
    let hpre = "a change of HPRE while an ADC or the DAC runs from SYSCLK";
    for (adcdacsel, (address, clear, set), expected) in [
        (0b001, (CFGR2, 0, 0b1000), hpre),
        // PLL2ON, and PLL2REN of RCC_PLL2CFGR.
        (0b010, cr(1 << 26), pll2),
        (0b010, (PLL2CFGR, 1 << 18, 0), pll2),
        (0b011, cr(1 << 16), hse),
        // Another selection.
        (0b000, (CCIPR3, 0, 0b001 << 12), changed),
    ] {
        for is_on in [true, false] {
            let mut b = bench_of(clocked(10));
            b.or(CCIPR3, adcdacsel << 12);
            if is_on {
                b.on();
            }
            let value = b.mcu.read(address, Size::Word).unwrap() & !clear | set;
            let result = b.mcu.write(address, Size::Word, value).map_err(what);
            assert_eq!(result, if is_on { Err(expected) } else { Ok(()) }, "{adcdacsel}");
        }
    }
}

/// Section 11.4.13: "the AHB clock, when selected as ADC clock, must not be
/// divided with HPRE prescaler. If pll2_r_ck is selected as ADC clock, the
/// PLL2R division factor must be even".
#[test]
fn a_kernel_clock_with_no_even_duty_cycle_is_refused() {
    let mut b = bench();
    b.command(0).us(30).put(CFGR2, 0b1000);
    let expected = "an ADC on HCLK (ADCDACSEL) with HCLK divided by HPRE";
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADCAL), expected);
    b.put(CFGR2, 0).command(ADCAL);
    let mut b = bench_of(clocked(5));
    b.or(CCIPR3, 0b010 << 12).command(0).us(30);
    let expected = "an ADC on PLL2's output R (ADCDACSEL) with an odd PLL2R";
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADCAL), expected);
}

#[test]
fn a_kernel_clock_that_is_off_is_refused() {
    for adcdacsel in [0b010, 0b011, 0b100] {
        let mut b = bench();
        b.or(CCIPR3, adcdacsel << 12).command(0).us(30);
        assert_eq!(b.refused(reg::CR, ADVREGEN | ADCAL), NO_CLOCK);
    }
}

/// ADCDACSEL's 110 and 111 are reserved.
#[test]
fn a_reserved_kernel_clock_is_refused() {
    for adcdacsel in [0b110, 0b111] {
        let write = bench().mcu.write(CCIPR3, Size::Word, adcdacsel << 12);
        assert_eq!(what(write.unwrap_err()), "setting a reserved bit in an RCC register");
    }
}

// ---- AUTOFF ----

/// Section 34.4.24: "a startup time is inserted between the trigger event and
/// the ADC sampling time", and "the ADRDY flag is not set" (section 34.4.5).
/// With WAIT, the ADC is off during the wait too (figure 296).
#[test]
fn with_autoff_the_start_up_time_comes_before_the_conversions() {
    let mut b = bench();
    b.calibrated().tim6(320).four().set(reg::PWRR, AUTOFF).set(reg::CHSELR, 0b110);
    b.set(reg::CFGR1, BY_TIM6 | DMAEN | DMACFG).command(ADEN).us(20);
    assert_eq!((b.get(reg::ISR), b.get(reg::CR)), (0, ADVREGEN | ADEN));
    b.command(ADSTART).run().us(80 + 9);
    assert_eq!(b.get(reg::DR), 0x100);
    b.us(4);
    assert_eq!(b.latency(), CYCLE * (17 + 4 + 14));
    let rises = b.rises("ADC4_DMA");
    assert_eq!(rises.len(), 2);
    assert_eq!(rises[1] - rises[0], CYCLE * 14);
    let mut b = bench();
    b.calibrated().four().set(reg::PWRR, AUTOFF).set(reg::CHSELR, 0b110);
    b.set(reg::CFGR1, WAIT).command(ADEN).command(ADSTART);
    assert_eq!(b.result(), 0x100);
    let read = b.mcu.cycles();
    assert_eq!(b.result(), 0x200);
    let cycles = b.mcu.cycles() - read;
    assert!((31..34).contains(&cycles), "{cycles}");
}

// ---- interrupts and resets ----

/// Table 337: each flag has its enable bit, at the same place.
#[test]
fn each_flag_requests_the_interrupt() {
    let mut b = bench();
    b.set(reg::IER, LDORDY).command(0);
    assert!(!b.interrupts());
    assert!(b.us(30).interrupts());
    assert!(!b.set(reg::ISR, LDORDY).cycles(2).interrupts());
    b.set(reg::IER, EOCAL).command(ADCAL).us(40);
    assert!(b.interrupts());
    b.set(reg::ISR, FLAGS).set(reg::IER, ADRDY).command(ADEN).us(10);
    assert!(b.interrupts());
    b.set(reg::ISR, FLAGS).four().set(reg::CHSELR, 0b110);
    for flag in [EOSMP, EOC, EOS, OVR] {
        b.command(ADSTP).set(reg::IER, flag).set(reg::ISR, FLAGS).cycles(2);
        assert!(!b.interrupts());
        assert!(b.command(ADSTART).us(20).interrupts(), "{flag:#x}");
    }
    // Reading ADC_DR clears EOC.
    b.command(ADSTP).set(reg::IER, EOC).cycles(2);
    assert!(b.interrupts());
    b.get(reg::DR);
    assert!(!b.cycles(2).interrupts());
}

/// Section 11.8.13: ADC4RST. The calibration factor is lost (section 34.4.4).
#[test]
fn a_reset_by_rcc_puts_the_registers_back() {
    let mut b = ready();
    b.four().set(reg::CHSELR, 0b10).set(reg::CFGR1, CONT | DMAEN).set(reg::SMPR, 1);
    b.command(ADSTART).us(10);
    assert_eq!(b.rises("ADC4_DMA").len(), 1);
    b.put(AHB3RSTR, ADC4EN).put(AHB3RSTR, 0).us(1);
    for register in REGISTERS {
        assert_eq!(Some(b.get(register.offset)), register.reset, "{}", register.name);
    }
    assert_eq!(b.went("ADC4_DMA", Level::Low).len(), 2);
    b.on().four().set(reg::CHSELR, 0b10);
    assert_eq!(b.converted(1), [0x100]);
}

#[test]
fn an_adc_at_work_keeps_its_clock_in_rcc() {
    let what = "stopping the clock of ADC4 while it is enabled or calibrates";
    let mut b = ready();
    let enr = b.mcu.read(AHB3ENR, Size::Word).unwrap();
    let write = b.mcu.write(AHB3ENR, Size::Word, enr & !ADC4EN);
    assert_eq!(self::what(write.unwrap_err()), what);
    b.command(ADDIS).put(AHB3ENR, enr & !ADC4EN);
    let what = "ADC4 with its clock disabled in RCC_AHB3ENR";
    assert_eq!(b.refused(reg::CR, 0), what);
}

/// ADC_DR may be read by half-words, as a DMA does.
#[test]
fn adc_dr_reads_by_half_words() {
    let mut b = ready();
    b.four().set(reg::CHSELR, 0b10).command(ADSTART).us(10);
    assert_eq!(b.mcu.read(ADC + reg::DR, Size::Half), Ok(0x100));
    assert_eq!(b.get(reg::ISR) & EOC, 0);
    let write = b.mcu.write(ADC + reg::DR, Size::Half, 0);
    assert_eq!(what(write.unwrap_err()), "a byte or half-word write to an ADC4 register");
}

// ---- VREF+ ----

/// Section 34.4.27: the result is relative to VREF+. DS14216 rev 5 table 108:
/// VREF+ is 1 V to VDDA.
#[test]
fn a_conversion_is_against_vref() {
    let bench = || {
        let mut b = bench_of(of(with_vref()));
        b.vref(3.0).on();
        b.volts("PC0", 0.5);
        b
    };
    for (volts, code) in [(1.0, 0x800), (2.5, 819), (3.3, 621)] {
        let mut b = bench();
        b.vref(volts).set(reg::CHSELR, 1 << 1);
        assert_eq!(b.converted(1), [code], "{volts} V");
    }
    for (volts, why) in [
        (0.99, "an ADC conversion with VREF+ below its minimum"),
        (3.31, "an ADC conversion with VREF+ above VDDA"),
    ] {
        let mut b = bench();
        b.vref(volts).set(reg::CHSELR, 1 << 1).command(ADSTART);
        assert_eq!(b.fault(Time::from_us(100)), why);
    }
}

/// Table 13: ADC4 is not connected to a secure pin unless it is secure, which
/// the TZSC says in GTZC2_TZSC_SECCFGR1.
#[test]
fn a_secure_pin_needs_a_secure_adc() {
    let converts = |adc_is_secure: bool, secure_pins: u32| {
        let mut mcu = of(config().option("TZEN", 1));
        // The secure alias of the flash.
        mcu.cpu.pc += 0x0400_0000;
        let mut b = bench_of(mcu);
        b.on();
        // GTZC2EN, GPIOCEN, and GPIOC_SECCFGR. PC0 is channel 1.
        b.or(AHB3ENR, 1 << 12).or(AHB2ENR1, 1 << 2);
        b.put(0x4602_3010, u32::from(adc_is_secure) << 8).put(0x4202_0830, secure_pins);
        b.four().set(reg::CHSELR, 0b10).command(ADSTART);
        let later = b.mcu.now() + Time::from_us(10);
        b.mcu.advance_to(later).map(|_| ()).map_err(|fault| fault.to_string())
    };
    let error = converts(false, 1 << 0).unwrap_err();
    assert!(error.contains("an ADC that is not secure on a secure pin"), "{error}");
    assert_eq!(converts(true, 1 << 0), Ok(()));
    assert_eq!(converts(false, 0xFFFE), Ok(()));
}
