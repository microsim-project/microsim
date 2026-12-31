//! Tests of ADC1 on the STM32U545, against RM0456 rev 7 chapter 33 and DS14216
//! rev 5 table 105.
//!
//! The chip is on 3.3 V, and typical. HCLK is 16 MHz and clocks the ADC, so a
//! cycle of either is 62.5 ns, unless a test says otherwise.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::sim::net::Level;
use microsim_loader::{EM_ARM, elf_parse};

use super::super::u5::tests::*;
use super::super::u5::{NO_CLOCK, VBATEN, VREFEN, VSENSESEL};
use super::*;
use crate::Config;
use crate::rcc::u5::kernels::tests::hsi16_start;
use crate::rcc::u5::tests::one_wait_state;
use crate::stm32u545::Standalone;

mod calibration;
mod data;
mod injected;
mod oversampling;
mod starts;
mod watchdog;

const ADC: u32 = 0x4202_8000;
const RCC_CFGR1: u32 = 0x4602_0C1C;
const AHB2RSTR1: u32 = 0x4602_0C64;
/// ADC12EN in RCC_AHB2ENR1, and ADC12RST in RCC_AHB2RSTR1.
const ADC12EN: u32 = 1 << 10;
/// ADC1 in table 186.
const IRQ: u32 = 37;
/// EXTEN and JEXTEN for rising edges, and with TRGO of TIM6: tables 307, 308,
/// 310 and 311.
const RISING: u32 = 0b01 << 10;
const BY_TIM6: u32 = RISING | 13 << 5;
const J_RISING: u32 = 0b01 << 7;
const J_BY_TIM6: u32 = J_RISING | 14 << 2;
/// A period of the clock.
const CYCLE: Time = Time::from_ps(62_500);
/// The cycles from a start to the sampling, and those of a conversion of 14
/// bits with the shortest sampling.
const LATENCY: u64 = 3;
const CONVERSION: u64 = 5 + 17;

type Bench = super::super::u5::tests::Bench<ADC>;

fn bench() -> Bench {
    bench_of(asleep(config()))
}

/// Sleep, so that the bench may act at any cycle and not only between
/// instructions.
const SLEEP: &[u8] = thumb_asm!(".word 0x20001000, main\n .thumb_func\nmain:\n wfi\n b main");

/// The chip of `config`, asleep.
pub fn asleep(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    mcu
}

/// The chip with what the ADC needs, and SYSCLK at the 16 MHz of the HSI16.
fn bench_of(mut mcu: Standalone) -> Bench {
    one_wait_state(&mut mcu);
    hsi16_start(&mut mcu);
    let mut b = Bench::of(mcu);
    b.put(RCC_CFGR1, 1).or(AHB2ENR1, ADC12EN).us(1);
    b
}

/// The bench with the ADC calibrated and enabled.
fn ready() -> Bench {
    let mut b = bench();
    b.on();
    b
}

/// The bench with the regulator on.
fn powered() -> Bench {
    let mut b = bench();
    b.power();
    b
}

/// ADC_JSQR's channels.
fn jsqr(channels: &[u32]) -> u32 {
    let fields = channels.iter().enumerate().map(|(place, channel)| channel << (9 + 6 * place));
    fields.sum::<u32>() | (channels.len() as u32 - 1)
}

impl Bench {
    /// Give a command in ADC_CR.
    #[track_caller]
    fn command(&mut self, bit: u32) -> &mut Self {
        self.set(reg::CR, ADVREGEN | bit)
    }

    /// The steps of section 33.4.6.
    #[track_caller]
    fn power(&mut self) -> &mut Self {
        self.set(reg::CR, 0).command(0).us(18)
    }

    #[track_caller]
    fn on(&mut self) -> &mut Self {
        self.power().command(ADCAL).us(60).command(ADEN).us(5).set(reg::ISR, ADRDY)
    }

    /// Set more bits of a register of the ADC.
    #[track_caller]
    fn set_more(&mut self, register: u32, bits: u32) -> &mut Self {
        self.or(ADC + register, bits)
    }

    /// Have the regular group convert `channels`.
    #[track_caller]
    fn regular(&mut self, channels: &[u32]) -> &mut Self {
        let mut sqr = [channels.len() as u32 - 1, 0, 0, 0];
        for (place, channel) in channels.iter().enumerate() {
            let place = place + 1;
            sqr[place / 5] |= channel << (6 * (place % 5));
            self.set_more(reg::PCSEL, 1 << channel);
        }
        for (register, value) in reg::SQR.into_iter().zip(sqr) {
            self.set(register, value);
        }
        self
    }

    /// Have the injected group convert `channels`, on the trigger of `trigger`.
    #[track_caller]
    fn injected(&mut self, channels: &[u32], trigger: u32) -> &mut Self {
        for channel in channels {
            self.set_more(reg::PCSEL, 1 << channel);
        }
        self.set(reg::JSQR, jsqr(channels) | trigger)
    }

    /// PC0 to PC3, channels 1 to 4, at 1/16 to 4/16 of VDDA: 0x400 to 0x1000.
    fn four(&mut self) -> &mut Self {
        for (pin, sixteenths) in [("PC0", 1.0), ("PC1", 2.0), ("PC2", 3.0), ("PC3", 4.0)] {
            self.volts(pin, VDDA * sixteenths / 16.0);
        }
        self
    }

    /// The cycles until `flag` of ADC_ISR is set.
    #[track_caller]
    fn until(&mut self, flag: u32) -> u64 {
        let start = self.mcu.cycles();
        for _ in 0..40_000 {
            if self.get(reg::ISR) & flag != 0 {
                return self.mcu.cycles() - start;
            }
            self.cycles(1);
        }
        panic!("{flag:#x} is never set");
    }

    /// Wait for EOC, and read ADC_DR.
    #[track_caller]
    fn result(&mut self) -> u32 {
        self.until(EOC);
        self.get(reg::DR)
    }

    /// Convert by software, and read each result as it comes.
    #[track_caller]
    fn converted(&mut self, count: usize) -> Vec<u32> {
        self.command(ADSTART);
        (0..count).map(|_| self.result()).collect()
    }

    /// Whether the ADC requests its interrupt.
    fn interrupts(&mut self) -> bool {
        let cycle = self.mcu.cycles();
        self.mcu.chip.io.interrupts(cycle).contains(IRQ)
    }
}

// ---- power ----

/// Section 33.4.6: "By default, the ADC is in Deep-power-down mode", and "First
/// exit Deep-power-down mode by clearing the DEEPPWD bit. … Then, enable the
/// ADC internal voltage regulator by setting the ADVREGEN bit". "Setting
/// DEEPPWD automatically disables the ADC voltage regulator".
#[test]
fn the_adc_starts_in_deep_power_down() {
    let mut b = bench();
    assert_eq!(b.get(reg::CR), DEEPPWD);
    let what = "ADVREGEN set in ADC1_CR together with DEEPPWD";
    assert_eq!(b.refused(reg::CR, DEEPPWD | ADVREGEN), what);
    b.set(reg::CR, 0).command(0);
    assert_eq!(b.get(reg::CR), ADVREGEN);
    assert_eq!(b.set(reg::CR, ADVREGEN | DEEPPWD).get(reg::CR), DEEPPWD);
}

/// Section 33.6.1: LDORDY "indicates that the ADC internal supply is ready". It
/// is read-only. DS14216 table 105 has 17 µs at most.
#[test]
fn ldordy_shows_the_regulator() {
    let mut b = bench();
    b.set(reg::CR, 0).command(0);
    assert_eq!(b.get(reg::ISR), 0);
    assert_eq!(b.us(18).get(reg::ISR), LDORDY);
    assert_eq!(b.set(reg::ISR, FLAGS | LDORDY).get(reg::ISR), LDORDY);
    assert_eq!(b.set(reg::CR, 0).get(reg::ISR), 0);
}

/// Section 33.4.6: "The software must wait for the startup time of the ADC
/// voltage regulator (tADCVREG_STUP) before launching a calibration or enabling
/// the ADC."
#[test]
fn a_regulator_in_use_too_soon_is_a_finding() {
    for command in [ADCAL, ADEN] {
        let mut b = bench();
        b.allow(FindingKind::Busy).set(reg::CR, 0).command(0).us(3).command(command);
        assert_eq!(b.kinds(), [FindingKind::Busy]);
    }
    // A look at LDORDY counts until the regulator goes off.
    let mut b = powered();
    assert_eq!(b.get(reg::ISR), LDORDY);
    b.allow(FindingKind::Busy).set(reg::CR, 0).command(0).command(ADCAL);
    assert_eq!(b.kinds(), [FindingKind::Busy]);
    // One that comes too soon does not.
    let mut b = bench();
    b.set(reg::CR, 0).command(0);
    assert_eq!(b.get(reg::ISR), 0);
    b.allow(FindingKind::Busy).command(ADCAL);
    assert_eq!(b.kinds(), [FindingKind::Busy]);
    // Waiting for the longest time does too, without a look at LDORDY.
    let mut b = powered();
    b.command(ADCAL);
    assert_eq!(b.kinds(), []);
}

/// DS14216 table 105, tSTAB: "(3 × 1/fADC) + 1 conversion".
#[test]
fn adrdy_is_set_after_three_cycles_and_a_conversion() {
    for (res, sar) in [(0b00, 17), (0b11, 11)] {
        for (presc, divider) in [(0, 1), (1, 2)] {
            let mut b = powered();
            b.set(reg::CFGR1, CFGR1_RESET | res << 2).set(reg::CCR, presc << 18).command(ADEN);
            assert_eq!(b.get(reg::CR), ADVREGEN | ADEN);
            let expected = (3 + 5 + sar) * divider;
            let cycles = b.until(ADRDY);
            assert!((expected..expected + divider).contains(&cycles), "{cycles}");
        }
    }
}

/// Section 33.4.9 and the notes of section 33.6.3.
#[test]
fn commands_need_their_state() {
    let calibrating = || {
        let mut b = powered();
        b.command(ADCAL);
        b
    };
    let off = "ADEN in ADC1_CR with ADVREGEN clear or during a calibration";
    let cal = "ADCAL in ADC1_CR without ADVREGEN, or with ADEN set";
    let start = "a start of ADC1 before it is enabled and ADRDY set";
    let dis = "ADDIS in ADC1_CR with ADEN clear or a start bit set";
    let stop = "ADSTP or JADSTP in ADC1_CR with its start bit clear";
    let several = "several commands in one write of ADC1_CR";
    assert_eq!(bench().refused(reg::CR, ADEN), off);
    assert_eq!(calibrating().refused(reg::CR, ADVREGEN | ADEN), off);
    assert_eq!(bench().refused(reg::CR, ADCAL), cal);
    assert_eq!(ready().refused(reg::CR, ADVREGEN | ADCAL), cal);
    for bit in [ADSTART, JADSTART] {
        assert_eq!(powered().refused(reg::CR, ADVREGEN | bit), start);
        assert_eq!(powered().command(ADEN).refused(reg::CR, ADVREGEN | bit), start);
    }
    assert_eq!(powered().refused(reg::CR, ADVREGEN | ADDIS), dis);
    for started in [ADSTART, JADSTART] {
        let mut b = ready();
        b.four().regular(&[1]).injected(&[1], J_BY_TIM6).set(reg::CFGR1, CFGR1_RESET | BY_TIM6);
        assert_eq!(b.command(started).refused(reg::CR, ADVREGEN | ADDIS), dis);
        let other = if started == ADSTART { JADSTP } else { ADSTP };
        assert_eq!(b.refused(reg::CR, ADVREGEN | other), stop);
        assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTP | JADSTP), stop);
    }
    assert_eq!(ready().refused(reg::CR, ADVREGEN | ADDIS | ADSTART), several);
    // Bits that are set already are no command.
    let mut b = ready();
    b.four().regular(&[1]).injected(&[2], 0).set_more(reg::CR, ADSTART).set_more(reg::CR, JADSTART);
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN | ADSTART | JADSTART);
}

/// Section 33.4.9: "The ADEN bit is … cleared by hardware" with ADDIS, and
/// both groups are over.
#[test]
fn addis_disables_the_adc() {
    let mut b = ready();
    b.command(ADDIS);
    assert_eq!(b.get(reg::CR), ADVREGEN);
    // The calibration is kept.
    b.command(ADEN).us(5).four().regular(&[1]);
    assert_eq!((b.converted(1), b.kinds()), (vec![0x400], vec![]));
}

/// Section 33.6.3: DEEPPWD, ADVREGEN and ADCALLIN are written with the ADC off,
/// as DIFSEL and ADC12_CCR.
#[test]
fn some_settings_need_the_adc_disabled() {
    for calibrates in [false, true] {
        let mut b = if calibrates { powered() } else { ready() };
        if calibrates {
            b.command(ADCAL);
        }
        for (register, value) in [
            (reg::CR, 0),
            (reg::CR, ADVREGEN | DEEPPWD),
            (reg::CR, ADVREGEN | ADCALLIN),
            (reg::DIFSEL, 1 << 1),
            (reg::CCR, 1 << 18),
        ] {
            assert_eq!(b.refused(register, value), ENABLED, "{register:#x}");
        }
    }
}

/// DS14216 table 105: VDDA from 1.62 V.
#[test]
fn the_adc_needs_vdda() {
    let what = "an ADC on with VDDA isolated (ASV in PWR_SVMCR clear)";
    for command in [ADCAL, ADEN] {
        let mut b = powered();
        assert_eq!(b.put(PWR_SVMCR, 0).refused(reg::CR, ADVREGEN | command), what);
    }
    let mut b = ready();
    b.regular(&[1]).put(PWR_SVMCR, 0);
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
}

// ---- the clock ----

/// DS14216 table 105: fADC from 5 to 55 MHz.
#[test]
fn a_clock_outside_its_range_is_a_finding() {
    for (presc, findings) in [(1, vec![]), (2, vec![FindingKind::ClockFrequency])] {
        for command in [ADCAL, ADEN] {
            let mut b = powered();
            b.allow(FindingKind::ClockFrequency).set(reg::CCR, presc << 18).command(command);
            assert_eq!(b.kinds(), findings);
        }
    }
}

/// RCC_CCIPR3's ADCDACSEL, section 11.8.48: 100 is the HSI16.
#[test]
fn a_kernel_clock_of_its_own_clocks_the_adc() {
    let mut b = bench();
    // SYSCLK is MSIS again, at 4 MHz.
    b.put(RCC_CFGR1, 0).us(1).or(CCIPR3, 0b100 << 12).on().four().regular(&[1]);
    // 3 + 391 + 17 cycles of 62.5 ns are 103 of HCLK.
    b.set(reg::SMPR[0], 6 << 3).command(ADSTART);
    let cycles = b.until(EOC);
    assert!((103..=104).contains(&cycles), "{cycles}");
    let changed = "a change of a clock of the ADCs or the DAC in RCC_CCIPR3 while it is in use";
    assert_eq!(what(b.mcu.write(CCIPR3, Size::Word, 0).unwrap_err()), changed);
}

#[test]
fn a_kernel_clock_that_is_off_is_refused() {
    let mut b = bench();
    // MSIKON off.
    let cr = b.mcu.read(RCC_CR, Size::Word).unwrap();
    b.put(RCC_CR, cr & !(1 << 4)).or(CCIPR3, 0b101 << 12).power();
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADCAL), NO_CLOCK);
}

#[test]
fn an_adc_at_work_keeps_its_clock_in_rcc() {
    let mut b = ready();
    let enr = b.mcu.read(AHB2ENR1, Size::Word).unwrap();
    let write = b.mcu.write(AHB2ENR1, Size::Word, enr & !ADC12EN);
    let expected = "stopping the clock of ADC1 while it is enabled or calibrates";
    assert_eq!(what(write.unwrap_err()), expected);
    b.command(ADDIS).put(AHB2ENR1, enr & !ADC12EN);
    let expected = "ADC1 with its clock disabled in RCC_AHB2ENR1";
    assert_eq!(b.refused(reg::CR, 0), expected);
    let read = b.mcu.read(ADC + reg::CCR, Size::Word);
    assert_eq!(what(read.unwrap_err()), expected);
}

// ---- the registers ----

/// Section 11.8.7: ADC12RST. Section 33.6 has the reset values.
#[test]
fn a_reset_by_rcc_puts_the_registers_back() {
    let mut b = ready();
    b.four().regular(&[1]).set(reg::CFGR1, CFGR1_RESET | CONT | DMA_CIRCULAR);
    b.command(ADSTART).us(3);
    assert_eq!(b.rises("ADC1_DMA").len(), 1);
    b.put(AHB2RSTR1, ADC12EN).put(AHB2RSTR1, 0).us(1);
    for register in REGISTERS {
        assert_eq!(Some(b.get(register.offset)), register.reset, "{}", register.name);
    }
    assert_eq!(b.get(reg::CCR), 0);
    assert_eq!(b.went("ADC1_DMA", Level::Low).len(), 2);
    b.on().four().regular(&[1]);
    assert_eq!(b.converted(1), [0x400]);
}

/// A reset also ends the hold on its clocks.
#[test]
fn a_reset_by_rcc_releases_the_clocks() {
    let mut b = bench();
    b.or(CCIPR3, 0b100 << 12).on().put(AHB2RSTR1, ADC12EN).put(AHB2RSTR1, 0).us(1);
    b.put(CCIPR3, 0);
    let enr = b.mcu.read(AHB2ENR1, Size::Word).unwrap();
    b.put(AHB2ENR1, enr & !ADC12EN);
}

/// Section 33.6: the settings read back, and reserved bits "must be kept at
/// reset value".
#[test]
fn registers_keep_their_bits_and_refuse_reserved_ones() {
    let settings = [
        (reg::IER, 0x3FF),
        (reg::CFGR1, 0xFFDF_7FEF),
        (reg::SMPR[0], 0x3FFF_FFFF),
        (reg::SMPR[1], 0x3FFF_FFFF),
        (reg::PCSEL, 0xF_FFFF),
        (reg::SQR[0], 0x1F7D_F7CF),
        (reg::SQR[1], 0x1F7D_F7DF),
        (reg::SQR[2], 0x1F7D_F7DF),
        (reg::SQR[3], 0x7DF),
        (reg::JSQR, 0xFBEF_BFFF),
        (reg::OFR[3], 0xFFFF_FFFF),
        (reg::GCOMP, 0x8000_3FFF),
        (reg::AWDCR[0], 0xF_FFFF),
        (reg::AWDCR[1], 0xF_FFFF),
        (reg::LTR[0], 0x1FF_FFFF),
        (reg::HTR[0], 0xE1FF_FFFF),
        (reg::HTR[2], 0x1FF_FFFF),
        (reg::DIFSEL, 0x1_FFFE),
        (reg::CCR, 0x1FC_0000),
    ];
    for (register, bits) in settings {
        // AWD1CH ends at channel 19, and PRESC at 11.
        let value = match register {
            reg::CFGR1 => bits & !AWD1CH | 19 << 26,
            reg::CCR => bits & !(1 << 20),
            _ => bits,
        };
        assert_eq!(bench().set(register, value).get(register), value, "{register:#x}");
        for bit in (0..32).map(|bit| 1 << bit).filter(|bit| bits & bit == 0) {
            let what = match register {
                reg::DIFSEL => "a differential channel of ADC1 whose negative input is VSSA",
                _ => RESERVED,
            };
            let reset = if register == reg::CFGR1 { CFGR1_RESET } else { 0 };
            assert_eq!(bench().refused(register, reset ^ bit), what, "{register:#x}, {bit:#x}");
        }
    }
    for (register, value) in [
        (reg::CR, 1 << 6),
        (reg::CR, 10 << 24),
        (reg::CFGR1, 0),
        (reg::CFGR1, CFGR1_RESET | 20 << 26),
        (reg::CFGR2, 1 << 2),
        (reg::CFGR2, 11 << 5),
        (reg::CCR, 12 << 18),
    ] {
        assert_eq!(bench().refused(register, value), RESERVED);
    }
}

/// The settings that have no model.
#[test]
fn modes_without_a_model_are_refused() {
    let modes = "BULB, SMPTRIG or SWTRIG in ADC1_CFGR2";
    for (register, value, expected) in [
        (reg::CFGR1, CFGR1_RESET | 0b10, "the MDF as the reader of ADC1's results (DMNGT)"),
        (reg::CFGR2, BULB, modes),
        (reg::CFGR2, SMPTRIG, modes),
        (reg::CFGR2, SWTRIG, modes),
    ] {
        assert_eq!(bench().refused(register, value), expected);
    }
}

/// Section 33.4.11: "ADC_SQRy registers must not be modified while regular
/// conversions are ongoing", and so on. The bits of a register by the start
/// bits that lock them: sections 33.6.2 to 33.6.26.
#[test]
fn settings_of_a_group_are_locked_while_it_is_started() {
    let bits = |register: u32, bits: &[u32]| -> Vec<(u32, u32)> {
        bits.iter().map(|&bit| (register, bit)).collect()
    };
    let regular = [
        bits(reg::IER, &[EOSMP, EOC, EOS, OVR]),
        bits(reg::CFGR1, &[1 << 5, 1 << 11, OVRMOD, CONT, DISCEN, 1 << 17, AWD1EN]),
        bits(reg::CFGR2, &[TROVS, ROVSM, 1 << 16, 1 << 28, 1 << 5]),
        bits(reg::GCOMP, &[GCOMP]),
        reg::SQR.into_iter().map(|register| (register, 0b10 << 6)).collect(),
    ];
    let injected = [
        bits(reg::IER, &[JEOC, JEOS]),
        bits(reg::CFGR1, &[JAWD1EN, JDISCEN]),
        bits(reg::JSQR, &[1, 1 << 2, 1 << 8, 1 << 9]),
    ];
    let both = [
        bits(reg::IER, &[ADRDY, AWD1, AWD1 << 2]),
        bits(reg::CFGR1, &[DMA_ONE_SHOT, 1 << 2, AUTDLY, AWD1SGL, JAUTO, 1 << 26]),
        bits(reg::CFGR2, &[ROVSE, JOVSE]),
        bits(reg::SMPR[0], &[1]),
        bits(reg::SMPR[1], &[1]),
        bits(reg::PCSEL, &[1 << 9]),
        bits(reg::OFR[0], &[1]),
        bits(reg::AWDCR[0], &[1]),
        bits(reg::HTR[0], &[1 << 29]),
    ];
    let neither = [bits(reg::LTR[1], &[1]), bits(reg::HTR[0], &[1])];
    let groups = [
        ([true, false], regular.concat()),
        ([false, true], injected.concat()),
        ([true, true], both.concat()),
        ([false, false], neither.concat()),
    ];
    for (started, is_injected) in [(ADSTART, false), (JADSTART, true)] {
        let mut b = ready();
        b.injected(&[1], J_BY_TIM6).regular(&[1]).set(reg::CFGR1, CFGR1_RESET | BY_TIM6);
        b.command(started);
        for (locks, settings) in &groups {
            for &(register, bit) in settings {
                let value = b.get(register);
                let write = b.mcu.write(ADC + register, Size::Word, value ^ bit).map_err(what);
                let expected = if locks[usize::from(is_injected)] { Err(STARTED) } else { Ok(()) };
                assert_eq!(write, expected, "{register:#x}, {bit:#x}");
                b.set(register, value);
            }
        }
    }
}

/// Table 319: each flag has its enable bit. All but LDORDY request the
/// interrupt.
#[test]
fn each_flag_requests_the_interrupt() {
    for flag in [EOSMP, EOC, EOS, OVR, JEOC, JEOS, AWD1, AWD1 << 1, AWD1 << 2] {
        for is_enabled in [false, true] {
            let mut b = ready();
            b.four().regular(&[1]).injected(&[1], 0).set(reg::AWDCR[0], 2).set(reg::AWDCR[1], 2);
            for register in reg::LTR {
                b.set(register, 0x1000);
            }
            b.set(reg::CFGR1, CFGR1_RESET | CONT | AWD1EN);
            b.set(reg::IER, if is_enabled { flag } else { FLAGS & !flag & !ADRDY });
            assert!(!b.interrupts());
            b.command(ADSTART).us(20).command(JADSTART).us(5).command(ADSTP).cycles(2);
            assert_eq!(b.get(reg::ISR) & flag, flag);
            assert!(b.interrupts());
            // With its own bit only, it ends with the flag.
            if is_enabled {
                b.set(reg::ISR, flag).cycles(2);
                assert!(!b.interrupts(), "{flag:#x}");
            }
        }
    }
    let mut b = powered();
    b.set(reg::IER, ADRDY).command(ADEN).us(5);
    assert!(b.interrupts());
}

/// ADC_DR may be read by half-words, as a DMA does.
#[test]
fn adc_dr_reads_by_half_words() {
    let mut b = ready();
    b.four().regular(&[1]).command(ADSTART).us(5);
    assert_eq!(b.mcu.read(ADC + reg::DR, Size::Half), Ok(0x400));
    let write = b.mcu.write(ADC + reg::DR, Size::Half, 0);
    assert_eq!(what(write.unwrap_err()), "a byte or half-word write to an ADC1 register");
}

/// The registers of dual mode, "available only the devices that support dual
/// mode", which table 301 has as the STM32U59x and up.
#[test]
fn the_registers_of_dual_mode_fault() {
    for offset in [0x00, 0x0C, 0x10] {
        assert!(bench().mcu.read(ADC + reg::COMMON + offset, Size::Word).is_err());
    }
}

// ---- VREF+ ----

/// Section 33.4.34: the result is relative to VREF+. DS14216 rev 5 table 105:
/// VREF+ is "2" to VDDA, for a VDDA of 2 V or more.
#[test]
fn a_conversion_is_against_vref() {
    let bench = || {
        let mut b = bench_of(asleep(with_vref()));
        b.vref(3.0).on();
        b.volts("PC0", 0.5);
        b
    };
    for (volts, code) in [(2.0, 0x1000), (2.5, 3277), (3.3, 2482)] {
        let mut b = bench();
        b.vref(volts).regular(&[1]);
        assert_eq!(b.converted(1), [code], "{volts} V");
    }
    for (volts, why) in [
        (1.99, "an ADC conversion with VREF+ below its minimum"),
        (3.31, "an ADC conversion with VREF+ above VDDA"),
    ] {
        let mut b = bench();
        b.vref(volts).regular(&[1]).command(ADSTART);
        assert_eq!(b.fault(Time::from_us(100)), why);
    }
    // "VDDA" below 2 V.
    let mut b = bench();
    b.mcu.volts_set(1.8);
    b.vref(1.8).regular(&[1]);
    assert_eq!(b.converted(1), [4551]);
    b.vref(1.7).command(ADSTART);
    assert_eq!(b.fault(Time::from_us(100)), "an ADC conversion with VREF+ below its minimum");
}

/// Table 13: ADC1 is not connected to a secure pin unless it is secure, which
/// the TZSC says in GTZC1_TZSC_SECCFGR3.
#[test]
fn a_secure_pin_needs_a_secure_adc() {
    let converts = |adc_is_secure: bool, secure_pins: u32| {
        let mut mcu = asleep(config().option("TZEN", 1));
        // The secure alias of the flash.
        mcu.cpu.pc += 0x0400_0000;
        let mut b = bench_of(mcu);
        // GTZC1EN, GPIOCEN, and GPIOC_SECCFGR.
        b.or(0x4602_0C88, 1 << 24).or(AHB2ENR1, 1 << 2);
        b.put(0x4003_2418, u32::from(adc_is_secure) << 8).put(0x4202_0830, secure_pins);
        b.on().four().regular(&[1]).command(ADSTART);
        let later = b.mcu.now() + Time::from_us(10);
        b.mcu.advance_to(later).map(|_| ()).map_err(|fault| fault.to_string())
    };
    let error = converts(false, 1 << 0).unwrap_err();
    assert!(error.contains("an ADC that is not secure on a secure pin"), "{error}");
    assert_eq!(converts(true, 1 << 0), Ok(()));
    assert_eq!(converts(false, 0xFFFE), Ok(()));
}
