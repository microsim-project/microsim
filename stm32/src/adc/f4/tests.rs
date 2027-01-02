//! Tests of the STM32F4's ADC against RM0383 rev 4 ("RM"), DS10314 rev 8
//! ("DS") and ES0287 rev 6.
//!
//! The chip is on 3.3 V, and HCLK and PCLK2 run at the HSI's 16 MHz. ADCCLK is
//! half that unless ADCPRE says otherwise, so a conversion of 12 bits with the
//! shortest sampling takes 30 cycles.

use microsim_asm::thumb_asm;
use microsim_core::Lines;
use microsim_core::sim::Stop;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::dma::f4 as dma;
use crate::stm32f411::{Config, Param, Standalone, device};
use crate::testing::boot0_low;

/// RM table 1.
const ADC: u32 = 0x4001_2000;
const RCC: u32 = 0x4002_3800;
const DMA2: u32 = 0x4002_6400;
const TIM: [u32; 5] = [0x4001_0000, 0x4000_0000, 0x4000_0400, 0x4000_0800, 0x4000_0C00];
/// RCC_CFGR, RCC_APB2RSTR, RCC_AHB1ENR, RCC_APB1ENR and RCC_APB2ENR: RM table
/// 22.
const RCC_CFGR: u32 = RCC + 0x08;
const RCC_APB2RSTR: u32 = RCC + 0x24;
const RCC_AHB1ENR: u32 = RCC + 0x30;
const RCC_APB1ENR: u32 = RCC + 0x40;
const RCC_APB2ENR: u32 = RCC + 0x44;
/// ADC1EN and ADCRST.
const ADC1: u32 = 1 << 8;

const BUFFER: u32 = 0x2000_0400;
const VDDA: f64 = 3.3;
/// The cycles of a conversion of 12 bits with the shortest sampling.
const CONVERSION: u64 = 30;
/// The cycles of the longest tSTAB, 3 µs.
const TSTAB: u64 = 48;

/// EXTSEL for TRGO of TIM2 and TIM3, with a rising edge.
const TIM2_TRGO: u32 = 0b0110 << 24 | 0b01 << 28;
const TIM3_TRGO: u32 = 0b1000 << 24 | 0b01 << 28;
/// EXTSEL for EXTI's line 11.
const LINE_11: u32 = 0xF << 24;

const EXTI: u32 = 0x4001_3C00;
/// SYSCFG_EXTICR3, and its clock in RCC_APB2ENR.
const EXTICR3: u32 = 0x4001_3810;
const SYSCFGEN: u32 = 1 << 14;

/// OCxM that forces OCxREF, and CCxE and CCxP of channel 1: RM sections 13.4.7
/// and 13.4.9.
const FORCED_LOW: u32 = 0b100;
const FORCED_HIGH: u32 = 0b101;
const CCE: u32 = 1 << 0;
const CCP: u32 = 1 << 1;

struct Bench {
    mcu: Standalone,
}

impl Bench {
    /// The chip with its core asleep, and the ADC, the GPIO ports, DMA2 and
    /// TIM1 to TIM5 clocked.
    fn new() -> Self {
        Bench::of(Config::new(device()).params(Param::Typical))
    }

    fn of(config: Config) -> Self {
        Bench::on(boot0_low(config.skip_start_up()).unwrap())
    }

    fn on(mut mcu: Standalone) -> Self {
        let elf = thumb_asm!(
            "
                .word 0x20001000, main
                .thumb_func
            main:
                wfi
                b main
            "
        );
        mcu.volts_set(VDDA);
        mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
        let mut b = Bench { mcu };
        for (register, bits) in
            [(RCC_AHB1ENR, 0x40_001F), (RCC_APB1ENR, 0b1111), (RCC_APB2ENR, ADC1 | 1)]
        {
            b.mcu.write(register, Size::Word, bits).unwrap();
        }
        b.pass(100);
        b
    }

    /// The same with a source at the pin of each channel, which are the
    /// sequence.
    fn with_inputs(volts: &[(usize, f64)]) -> Self {
        let mut b = Bench::new();
        for &(channel, volts) in volts {
            b.supply(channel, volts);
        }
        let channels: Vec<_> = volts.iter().map(|&(channel, _)| channel).collect();
        b.list(&channels);
        b
    }

    fn supply(&mut self, channel: usize, volts: f64) {
        let (port, pin) = PINS[channel];
        let (net, gnd) = (self.mcu.pad(&format!("P{port}{pin}")).unwrap(), self.mcu.rails.gnd);
        self.mcu.sim.source_add(net, gnd, volts);
    }

    fn cycle(&self) -> u64 {
        self.mcu.cycles()
    }

    #[track_caller]
    fn pass(&mut self, cycles: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(self.cycle() + cycles);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self
    }

    #[track_caller]
    fn set(&mut self, register: u32, value: u32) -> &mut Self {
        self.mcu.write(ADC + register, Size::Word, value).unwrap();
        self
    }

    #[track_caller]
    fn get(&mut self, register: u32) -> u32 {
        self.mcu.read(ADC + register, Size::Word).unwrap()
    }

    /// What the ADC refuses in a write.
    #[track_caller]
    fn refused(&mut self, register: u32, value: u32) -> String {
        self.mcu.write(ADC + register, Size::Word, value).unwrap_err().to_string()
    }

    /// Have the sequence convert `channels`.
    #[track_caller]
    fn list(&mut self, channels: &[usize]) -> &mut Self {
        let mut sqr = [0; 3];
        for (index, &channel) in channels.iter().enumerate() {
            sqr[2 - index / 6] |= (channel as u32) << (5 * (index % 6));
        }
        sqr[0] |= (channels.len() as u32 - 1) << 20;
        for (offset, value) in reg::SQR.into_iter().zip(sqr) {
            self.set(offset, value);
        }
        self
    }

    /// Have the injected group convert `channels`: RM section 11.12.12, which
    /// has the last of them in JSQ4.
    #[track_caller]
    fn list_injected(&mut self, channels: &[usize]) -> &mut Self {
        let fields = (4 - channels.len()..).zip(channels);
        let listed = fields.fold(0, |jsqr, (field, &channel)| jsqr | channel << (5 * field));
        self.set(reg::JSQR, listed as u32 | (channels.len() as u32 - 1) << 20)
    }

    fn injected<const N: usize>(&mut self) -> [u32; N] {
        std::array::from_fn(|i| self.get(reg::JDR[i]))
    }

    /// Set ADON with `extra` in ADC_CR2, and wait for tSTAB.
    #[track_caller]
    fn power_up(&mut self, extra: u32) -> &mut Self {
        self.set(reg::CR2, ADON | extra).pass(TSTAB)
    }

    /// Set ADON, wait for tSTAB and start, with `extra` in ADC_CR2. The cycle
    /// of the start.
    #[track_caller]
    fn convert(&mut self, extra: u32) -> u64 {
        self.power_up(extra).set(reg::CR2, ADON | SWSTART | extra);
        self.cycle()
    }

    /// Wait for `flag` in ADC_SR, and return the first cycle that has it.
    #[track_caller]
    fn until_flag(&mut self, flag: u32) -> u64 {
        for _ in 0..20_000 {
            if self.get(reg::SR) & flag != 0 {
                return self.cycle();
            }
            self.pass(1);
        }
        panic!("ADC_SR is {:#x}, without {flag:#x}", self.get(reg::SR));
    }

    /// Wait for EOC, and read the result.
    #[track_caller]
    fn data(&mut self) -> u32 {
        self.until_flag(EOC);
        self.get(reg::DR)
    }

    /// The text of the fault or finding that stops the chip within `cycles`.
    #[track_caller]
    fn stops_within(&mut self, cycles: u64) -> String {
        let later = self.mcu.time_of_cycle(self.cycle() + cycles);
        self.mcu.advance_to(later).unwrap_err().to_string()
    }

    /// The kinds of the findings so far.
    fn found(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }

    /// The interrupts that are requested now.
    fn requests(&self) -> Lines {
        *self.mcu.chip.io.interrupts(self.cycle())
    }

    /// A pulse on TRGO of TIM1 to TIM5 by an update that UG makes: RM section
    /// 13.4.2, MMS 000.
    #[track_caller]
    fn trigger(&mut self, timer: usize) -> &mut Self {
        self.mcu.write(TIM[timer - 1] + 0x14, Size::Word, 1).unwrap();
        self
    }

    /// Have channel `channel` of TIM1 to TIM5 be an output with `mode` in OCxM
    /// and `ccer` as its bits of TIMx_CCER. MOE lets TIM1's reach the pins.
    #[track_caller]
    fn output(&mut self, timer: usize, channel: usize, mode: u32, ccer: u32) -> &mut Self {
        let (base, index) = (TIM[timer - 1], channel as u32 - 1);
        let ccmr = base + 0x18 + 4 * (index / 2);
        self.mcu.write(ccmr, Size::Word, mode << (4 + 8 * (index % 2))).unwrap();
        self.mcu.write(base + 0x20, Size::Word, ccer << (4 * index)).unwrap();
        if timer == 1 {
            self.mcu.write(base + 0x44, Size::Word, 1 << 15).unwrap();
        }
        self
    }

    /// Have DMA2's stream 0 or 4 move `count` results to [`BUFFER`]: channel 0
    /// (RM table 28), in half-words.
    fn dma(&mut self, stream: u32, count: u32, extra: u32) -> &mut Self {
        let at = DMA2 + dma::reg::STRIDE * stream;
        let halves = 1 << 11 | 1 << 13;
        let cr = halves | dma::MINC | extra | dma::EN;
        for (register, value) in [
            (dma::reg::PAR, ADC + reg::DR),
            (dma::reg::M0AR, BUFFER),
            (dma::reg::NDTR, count),
            (dma::reg::CR, cr),
        ] {
            self.mcu.write(at + register, Size::Word, value).unwrap();
        }
        self
    }

    fn buffered<const N: usize>(&mut self) -> [u32; N] {
        std::array::from_fn(|i| self.mcu.read(BUFFER + 2 * i as u32, Size::Half).unwrap())
    }
}

/// The code of `volts`, from the step of DS figure 40, VREF+ / 4096.
fn scaled(volts: f64) -> u32 {
    (volts / VDDA * 4096.0).round().min(4095.0) as u32
}

fn codes<const N: usize>(volts: [f64; N]) -> [u32; N] {
    volts.map(scaled)
}

const THREE: [(usize, f64); 3] = [(1, 0.5), (4, 1.0), (9, 2.0)];
const THREE_VOLTS: [f64; 3] = [0.5, 1.0, 2.0];

// ---- results ----

/// DS figure 40: a step is VREF+ / 4096, and the highest code is 4095.
#[test]
fn a_result_is_the_voltage_of_the_pin_as_a_part_of_vdda_in_4096ths() {
    for (volts, expected) in
        [(0.0, 0), (VDDA / 4096.0, 1), (1.65, 2048), (2.0, 2482), (3.0, 3724), (VDDA, 4095)]
    {
        let mut b = Bench::with_inputs(&[(1, volts)]);
        b.convert(0);
        assert_eq!(b.data(), expected, "{volts} V");
    }
}

/// RM figures 35 to 37: with ALIGN, a result has its highest bit in bit 15, or
/// one of 6 bits in bit 7. Without, its lowest is in bit 0.
#[test]
fn a_result_is_aligned_by_the_resolution_and_align() {
    // 2.0625 V is 0b1010 of 16.
    for (res, right, left) in
        [(0, 0xA00, 0xA000), (1, 0x280, 0xA000), (2, 0xA0, 0xA000), (3, 0x28, 0xA0)]
    {
        for (align, expected) in [(0, right), (ALIGN, left)] {
            let mut b = Bench::with_inputs(&[(1, 2.0625)]);
            b.set(reg::CR1, res << 24).convert(align);
            assert_eq!(b.data(), expected, "RES {res}, ALIGN {align:#x}");
        }
    }
}

/// DS table 8: ADC1_0 to ADC1_7 are on PA0 to PA7, ADC1_8 and ADC1_9 on PB0 and
/// PB1, and ADC1_10 to ADC1_15 on PC0 to PC5.
#[test]
fn every_channel_reads_its_own_pin() {
    let pins = [
        "PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PB0", "PB1", "PC0", "PC1", "PC2",
        "PC3", "PC4", "PC5",
    ];
    let chip = crate::f4::stm32f411xe().unwrap();
    let mut b = Bench::new();
    let volts = |channel: usize| 0.2 * (channel + 1) as f64;
    for (channel, pin) in pins.into_iter().enumerate() {
        let pad = chip.pads.iter().find(|pad| pad.name == pin).unwrap();
        let signal = format!("IN{channel}");
        assert!(pad.functions.iter().any(|function| function.signal == signal), "{pin}");
        let (net, gnd) = (b.mcu.pad(pin).unwrap(), b.mcu.rails.gnd);
        b.mcu.sim.source_add(net, gnd, volts(channel));
    }
    b.power_up(0);
    for channel in 0..16 {
        b.list(&[channel]).set(reg::CR2, ADON | SWSTART);
        assert_eq!(b.data(), scaled(volts(channel)), "channel {channel}");
    }
}

/// A floating pin is a finding, and ADC_DR then has no defined value.
#[test]
fn a_floating_pin_is_a_finding() {
    let mut b = Bench::new();
    b.list(&[1]).convert(0);
    let text = b.stops_within(CONVERSION);
    assert!(text.contains("an ADC input") && text.contains("floating"), "{text}");

    let mut b = Bench::new();
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.list(&[1]).convert(0);
    b.data();
    assert_eq!(b.found(), [FindingKind::FloatingInput, FindingKind::UndefinedRegister]);
}

// ---- time ----

/// RM section 11.5: "Tconv = Sampling time + 12 cycles", with the sampling
/// times of section 11.12.4, for each channel by its own field of ADC_SMPRx.
#[test]
fn a_conversion_takes_its_channels_sampling_time_and_12_cycles() {
    for (smp, sampling) in (0..).zip([3, 15, 28, 56, 84, 112, 144, 480]) {
        for channel in [0, 9, 10, 15] {
            let mut b = Bench::with_inputs(&[(channel, 1.0)]);
            let (register, at) = if channel < 10 { (0x10, channel) } else { (0x0C, channel - 10) };
            let start = b.set(register, smp << (3 * at)).convert(0);
            assert_eq!(b.until_flag(EOC) - start, 2 * (sampling + 12), "{smp} on {channel}");
        }
    }
}

/// RM section 11.7: 15, 13, 11 and 9 cycles of ADCCLK for 12, 10, 8 and 6 bits.
#[test]
fn a_result_of_fewer_bits_takes_fewer_cycles() {
    for (res, cycles) in [(0, 15), (1, 13), (2, 11), (3, 9)] {
        let mut b = Bench::with_inputs(&[(1, 1.0)]);
        let start = b.set(reg::CR1, res << 24).convert(0);
        assert_eq!(b.until_flag(EOC) - start, 2 * cycles, "RES {res}");
    }
}

/// RM section 11.12.15: ADCPRE divides PCLK2 by 2, 4, 6 or 8. Section 6.3.3:
/// PPRE2 divides HCLK for it.
#[test]
fn adcclk_is_pclk2_by_adcpre() {
    for (adcpre, divider) in [(0, 2), (1, 4), (2, 6), (3, 8)] {
        for (ppre2, apb) in [(0, 1), (0b100, 2)] {
            let mut b = Bench::with_inputs(&[(1, 1.0)]);
            b.mcu.write(RCC_CFGR, Size::Word, ppre2 << 13).unwrap();
            let start = b.set(reg::CCR, adcpre << 16).convert(0);
            assert_eq!(b.until_flag(EOC) - start, 15 * divider * apb, "{adcpre} {ppre2}");
        }
    }
}

/// DS table 65: fADC is 0.6 MHz at least.
#[test]
fn an_adcclk_out_of_range_is_a_finding() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    // 16 MHz / 4 / 8 is 500 kHz.
    b.mcu.write(RCC_CFGR, Size::Word, 0b101 << 13).unwrap();
    b.mcu.sim.allow(FindingKind::ClockFrequency);
    b.set(reg::CCR, ADCPRE).convert(0);
    assert_eq!(b.found(), [FindingKind::ClockFrequency]);
}

/// The voltage counts as the sampling ends.
#[test]
fn a_conversion_takes_the_voltage_at_the_end_of_its_sampling() {
    for (after, expected) in [(5, 2.0), (7, 1.0)] {
        let mut b = Bench::new();
        let (net, gnd) = (b.mcu.pad("PA1").unwrap(), b.mcu.rails.gnd);
        let source = b.mcu.sim.source_add(net, gnd, 1.0);
        b.list(&[1]).convert(0);
        b.pass(after);
        b.mcu.sim.source_set(source, 2.0);
        assert_eq!(b.data(), scaled(expected), "changed after {after} cycles");
    }
}

/// RM section 11.3.6: "the ADC needs a stabilization time of tSTAB before it
/// starts converting accurately". DS table 65: 3 µs at most.
#[test]
fn a_conversion_within_tstab_is_a_finding() {
    for (waited, findings) in [(TSTAB - 1, 1), (TSTAB, 0)] {
        let mut b = Bench::with_inputs(&[(1, 1.0)]);
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.set(reg::CR2, ADON).pass(waited).set(reg::CR2, ADON | SWSTART);
        assert_eq!(b.data(), scaled(1.0));
        assert_eq!(b.found(), vec![FindingKind::SetupTime; findings], "after {waited} cycles");
    }
}

// ---- sequences ----

/// RM section 11.3.4: a single conversion sets EOC, "Then the ADC stops".
/// Section 11.12.1: STRT rises as it starts, both stay until they are cleared,
/// and reading ADC_DR clears EOC.
#[test]
fn a_single_conversion_sets_strt_and_eoc() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    b.convert(0);
    assert_eq!((b.get(reg::SR), b.get(reg::CR2)), (STRT, ADON), "SWSTART is cleared");
    b.until_flag(EOC);
    b.pass(100);
    assert_eq!(b.get(reg::SR), STRT | EOC);
    assert_eq!(b.get(reg::DR), scaled(1.0));
    assert_eq!(b.get(reg::SR), STRT);
    b.set(reg::SR, !STRT).pass(100);
    assert_eq!(b.get(reg::SR), 0);
}

/// RM section 11.12.1: the flags are "rc_w0", so writing 1 leaves one as it is.
#[test]
fn writing_0_clears_a_flag() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    b.convert(0);
    b.until_flag(EOC);
    b.set(reg::SR, !0);
    assert_eq!(b.get(reg::SR), STRT | EOC);
    b.set(reg::SR, !EOC);
    assert_eq!(b.get(reg::SR), STRT);
}

/// RM section 11.12.3: SWSTART "can be set only when ADON = 1 otherwise no
/// conversion is launched".
#[test]
fn swstart_without_adon_starts_nothing() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    b.set(reg::CR2, SWSTART).pass(100);
    assert_eq!((b.get(reg::SR), b.get(reg::CR2)), (0, 0));
}

/// RM section 11.3.8: SCAN has each channel of the sequence converted. Without
/// it, one is.
#[test]
fn without_scan_the_first_channel_alone_is_converted() {
    let mut b = Bench::with_inputs(&THREE);
    let start = b.convert(0);
    assert_eq!(b.until_flag(EOC) - start, CONVERSION);
    assert_eq!(b.get(reg::DR), scaled(0.5));
    b.pass(200);
    assert_eq!(b.get(reg::SR), STRT);
}

/// RM section 11.3.8: without EOCS, EOC is set "At the end of each regular
/// group sequence". Section 11.8.3: overrun detection is off, so ADC_DR has the
/// last result.
#[test]
fn a_scan_sets_eoc_at_its_end() {
    let mut b = Bench::with_inputs(&THREE);
    let start = b.set(reg::CR1, SCAN).convert(0);
    assert_eq!(b.until_flag(EOC) - start, 3 * CONVERSION);
    assert_eq!(b.get(reg::DR), scaled(2.0));
    assert_eq!(b.get(reg::SR), STRT);
}

/// RM section 11.12.3: with EOCS, "The EOC bit is set at the end of each
/// regular conversion".
#[test]
fn with_eocs_each_conversion_sets_eoc() {
    let mut b = Bench::with_inputs(&THREE);
    let start = b.set(reg::CR1, SCAN).convert(EOCS);
    for (n, volts) in (1..).zip(THREE_VOLTS) {
        assert_eq!(b.until_flag(EOC) - start, n * CONVERSION);
        assert_eq!(b.get(reg::DR), scaled(volts));
    }
    b.pass(200);
    assert_eq!(b.get(reg::SR), STRT);
}

/// RM section 11.12.9: L and the fields of the three registers list up to 16
/// channels, in any order and more than once.
#[test]
fn a_sequence_has_up_to_16_conversions_in_any_order() {
    let mut b = Bench::with_inputs(&THREE);
    let channels = [9, 1, 4, 4, 1, 9, 9, 4, 1, 1, 4, 9, 4, 9, 1, 4];
    b.list(&channels).set(reg::CR1, SCAN).convert(EOCS);
    for (n, channel) in channels.into_iter().enumerate() {
        let volts = THREE.iter().find(|&&(known, _)| known == channel).unwrap().1;
        assert_eq!(b.data(), scaled(volts), "conversion {n}");
    }
    b.pass(100);
    assert_eq!(b.get(reg::SR), STRT);
}

/// RM section 11.12.3: with CONT, "conversion takes place continuously until it
/// is cleared". Section 11.3.8: the sequence "continues again from the first
/// selected channel".
#[test]
fn a_continuous_sequence_repeats_until_cont_is_cleared() {
    let mut b = Bench::with_inputs(&THREE);
    let start = b.set(reg::CR1, SCAN).convert(CONT | EOCS);
    for n in 1..=7 {
        assert_eq!(b.until_flag(EOC) - start, n * CONVERSION);
        assert_eq!(b.get(reg::DR), scaled(THREE_VOLTS[(n as usize - 1) % 3]));
    }
    b.set(reg::CR2, ADON | EOCS);
    assert_eq!([b.data(), b.data()], codes([1.0, 2.0]), "the sequence ends");
    b.pass(100);
    assert_eq!(b.get(reg::SR), STRT);
}

/// RM section 11.3.10: each start converts the next DISCNUM + 1 channels. "no
/// rollover occurs", so the last part may be shorter, and the next start goes
/// back to the first channel.
#[test]
fn with_discen_each_start_converts_a_part_of_the_sequence() {
    let mut b = Bench::with_inputs(&THREE);
    b.set(reg::CR1, SCAN | DISCEN | 1 << 13).power_up(EOCS);
    for part in [&[0.5, 1.0][..], &[2.0], &[0.5, 1.0]] {
        b.set(reg::CR2, ADON | EOCS | SWSTART);
        for &volts in part {
            assert_eq!(b.data(), scaled(volts));
        }
        b.pass(100);
        assert_eq!(b.get(reg::SR), STRT, "no conversion after the part");
    }
}

/// Section 11.3.10 has "an EOC event" at each part, without saying with which
/// EOCS. An STM32F411RET6 without EOCS sets EOC after the last part alone.
#[test]
fn with_discen_and_without_eocs_the_last_part_sets_eoc() {
    let mut b = Bench::with_inputs(&THREE);
    b.set(reg::CR1, SCAN | DISCEN).power_up(0);
    for eoc in [0, 0, EOC, 0] {
        b.set(reg::CR2, ADON | SWSTART).pass(100);
        assert_eq!(b.get(reg::SR), STRT | eoc);
        b.set(reg::SR, 0);
    }
}

/// An STM32F411RET6 takes ADC_DR as read once EOC or ADON is cleared, and sets
/// no OVR at the next result. ST's HAL clears EOC before it starts.
#[test]
fn clearing_eoc_or_adon_counts_as_a_read_of_the_result() {
    for (register, value, overrun) in
        [(reg::SR, !EOC, 0), (reg::CR2, EOCS, 0), (reg::CR2, ADON | EOCS, OVR)]
    {
        let mut b = Bench::with_inputs(&[(1, 1.0)]);
        b.convert(EOCS);
        b.until_flag(EOC);
        b.set(register, value).power_up(EOCS).set(reg::CR2, ADON | EOCS | SWSTART).pass(100);
        assert_eq!(b.get(reg::SR) & OVR, overrun, "{register:#x} {value:#x}");
    }
}

/// RM section 11.3.1: "You can stop conversion and put the ADC in power down
/// mode by clearing the ADON bit."
#[test]
fn clearing_adon_stops_the_conversions() {
    let mut b = Bench::with_inputs(&THREE);
    b.set(reg::CR1, SCAN).convert(CONT | EOCS);
    b.data();
    b.pass(10).set(reg::CR2, EOCS).pass(200);
    assert_eq!(b.get(reg::SR), STRT);
    b.convert(EOCS);
    assert_eq!(b.data(), scaled(0.5), "the sequence starts over");
}

/// ES0287 section 2.4.1: when the sequence is written during a conversion that
/// software started, "the current conversion is reset and the ADC does not
/// automatically restart the new conversion sequence".
#[test]
fn a_change_of_the_sequence_ends_a_conversion_that_software_started() {
    let mut b = Bench::with_inputs(&THREE);
    b.mcu.sim.allow(FindingKind::Erratum);
    b.convert(0);
    b.pass(10).set(reg::SQR[2], 4).pass(200);
    assert_eq!((b.get(reg::SR), b.found()), (STRT, vec![FindingKind::Erratum]));
    b.set(reg::CR2, ADON | SWSTART);
    assert_eq!(b.data(), scaled(1.0));
}

/// The same section: with a hardware trigger the ADC "restarts the new sequence
/// when the next hardware trigger occurs".
#[test]
fn a_change_of_the_sequence_waits_for_the_next_trigger() {
    let mut b = Bench::with_inputs(&THREE);
    b.power_up(TIM2_TRGO).trigger(2).pass(10).set(reg::SQR[2], 4).pass(200);
    assert_eq!(b.get(reg::SR), STRT);
    b.trigger(2);
    assert_eq!(b.data(), scaled(1.0));
}

// ---- triggers ----

/// RM tables 41 and 42: TRGO of TIM2 and TIM3 start the conversions, at the
/// edges that EXTEN selects. TRGO's pulse is a cycle long.
#[test]
fn an_edge_of_a_timers_trgo_starts_the_sequence() {
    for (timer, extsel) in [(2, TIM2_TRGO), (3, TIM3_TRGO)] {
        for (exten, delay) in [(0b01, 0), (0b10, 1)] {
            let mut b = Bench::with_inputs(&[(1, 1.0)]);
            b.power_up(extsel & !EXTEN | exten << 28);
            for _ in 0..2 {
                b.trigger(timer);
                let start = b.cycle();
                assert_eq!(b.until_flag(EOC) - start, delay + CONVERSION, "TIM{timer} {exten}");
                assert_eq!(b.get(reg::DR), scaled(1.0));
                b.pass(50);
            }
            b.trigger(5 - timer).pass(100);
            assert_eq!(b.get(reg::SR) & EOC, 0, "the other timer starts nothing");
        }
    }
}

/// RM table 41: with EXTEN at 11 both edges trigger. The second one of this
/// pulse comes during a conversion. The manual does not say what that does, and
/// an STM32F411RET6 ignores a start then: one conversion runs, for as long as
/// ever.
#[test]
fn a_start_during_a_conversion_is_ignored() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    b.power_up(TIM2_TRGO | EXTEN).trigger(2);
    let start = b.cycle();
    b.pass(10).set(reg::CR2, ADON | SWSTART | TIM2_TRGO | EXTEN);
    assert_eq!(b.until_flag(EOC) - start, CONVERSION);
    b.data();
    b.pass(200);
    assert_eq!(b.get(reg::SR), STRT);
}

/// RM tables 42 and 43: the channels of timers that start the regular sequence
/// and the injected group. The manual does not say what their "CCx event" is.
/// On an STM32F411RET6 it is an edge of the output OCx, which EXTEN picks.
/// OCxM forces the output here (RM section 13.4.7).
#[test]
fn an_edge_of_a_timers_output_starts_the_conversions() {
    let regular = [
        (0, 1, 1),
        (1, 1, 2),
        (2, 1, 3),
        (3, 2, 2),
        (4, 2, 3),
        (5, 2, 4),
        (7, 3, 1),
        (9, 4, 4),
        (10, 5, 1),
        (11, 5, 2),
        (12, 5, 3),
    ];
    let injected =
        [(0, 1, 4), (2, 2, 1), (4, 3, 2), (5, 3, 4), (6, 4, 1), (7, 4, 2), (8, 4, 3), (10, 5, 4)];
    let regular = regular.map(|(select, timer, n)| (select << 24, 28, EOC, timer, n));
    let injected = injected.map(|(select, timer, n)| (select << 16, 20, JEOC, timer, n));
    for (select, enable, flag, timer, channel) in regular.into_iter().chain(injected) {
        for (edges, on_rise, on_fall) in [(1, true, false), (2, false, true), (3, true, true)] {
            let mut b = Bench::with_inputs(&[(1, 1.0)]);
            b.list_injected(&[1]).output(timer, channel, FORCED_LOW, CCE);
            b.power_up(select | edges << enable).pass(100);
            for (mode, starts) in [(FORCED_HIGH, on_rise), (FORCED_LOW, on_fall)] {
                b.set(reg::SR, 0).output(timer, channel, mode, CCE).pass(100);
                let started = b.get(reg::SR) & flag != 0;
                assert_eq!(started, starts, "TIM{timer} CH{channel}, {edges:02b}, {mode}");
            }
        }
    }
}

/// On an STM32F411RET6, CCxP turns the edges round, and without CCxE nothing
/// starts. RM table 56: "Output Disabled (OCx=0, OCx_EN=0)".
#[test]
fn a_timers_channel_triggers_after_its_polarity_and_only_while_enabled() {
    let rising = 0b0011 << 24 | 0b01 << 28;
    for (ccer, on_rise, on_fall) in
        [(CCE, true, false), (CCE | CCP, false, true), (0, false, false)]
    {
        let mut b = Bench::with_inputs(&[(1, 1.0)]);
        b.output(2, 2, FORCED_LOW, ccer).power_up(rising).pass(100);
        for (mode, starts) in [(FORCED_HIGH, on_rise), (FORCED_LOW, on_fall)] {
            b.set(reg::SR, 0).output(2, 2, mode, ccer).pass(100);
            assert_eq!(b.get(reg::SR) & EOC != 0, starts, "{ccer:#x}, {mode}");
        }
    }
}

/// A match in the frozen mode starts nothing on an STM32F411RET6, and one that
/// toggles the output does. The match itself is no trigger.
#[test]
fn a_match_that_leaves_the_output_alone_starts_nothing() {
    const FROZEN: u32 = 0;
    const TOGGLE: u32 = 0b011;
    for (mode, starts) in [(FROZEN, false), (TOGGLE, true)] {
        let mut b = Bench::with_inputs(&[(1, 1.0)]);
        let tim2 = TIM[1];
        b.mcu.write(tim2 + 0x2C, Size::Word, 199).unwrap();
        b.mcu.write(tim2 + 0x38, Size::Word, 50).unwrap();
        b.output(2, 2, mode, CCE).power_up(0b0011 << 24 | EXTEN);
        b.mcu.write(tim2, Size::Word, 1).unwrap();
        b.pass(150);
        assert_ne!(b.mcu.read(tim2 + 0x10, Size::Word).unwrap() & 1 << 2, 0, "CC2IF");
        assert_eq!(b.get(reg::SR) & EOC != 0, starts, "OC2M {mode}");
    }
}

/// RM section 11.6 has a "timer capture" as an example of a trigger. What one
/// does was not measured.
#[test]
fn a_capture_of_the_triggering_channel_is_a_fault() {
    for (extsel, faults) in [(0b0011, true), (0b0100, false)] {
        let mut b = Bench::with_inputs(&[(1, 1.0)]);
        let tim2 = TIM[1];
        // CC2S 01, CC2E, and CC2G as the capture.
        b.mcu.sim.allow(FindingKind::FloatingInput);
        b.mcu.write(tim2 + 0x18, Size::Word, 1 << 8).unwrap();
        b.mcu.write(tim2 + 0x20, Size::Word, CCE << 4).unwrap();
        b.power_up(extsel << 24 | 0b01 << 28);
        b.mcu.write(tim2 + 0x14, Size::Word, 1 << 2).unwrap();
        let read = b.mcu.read(tim2 + 0x10, Size::Word);
        if faults {
            let text = b.stops_within(10);
            assert!(text.contains("a capture of a timer's channel"), "{text}");
        } else {
            assert_ne!(read.unwrap() & 1 << 2, 0);
            b.pass(10);
        }
    }
}

/// RM table 42: "EXTI line11" is an "External pin". On an STM32F411RET6 its
/// edges start conversions as EXTEN picks them, whatever EXTI_IMR, EXTI_EMR and
/// EXTI_RTSR have, and a software trigger of the line does not.
#[test]
fn an_edge_of_the_pin_of_exti_line_11_starts_the_sequence() {
    for (port, pin) in [(0, "PA11"), (2, "PC11")] {
        for (edges, on_rise, on_fall) in [(1, true, false), (2, false, true), (3, true, true)] {
            let mut b = Bench::with_inputs(&[(1, 1.0)]);
            b.mcu.write(RCC_APB2ENR, Size::Word, ADC1 | 1 | SYSCFGEN).unwrap();
            b.pass(2).mcu.write(EXTICR3, Size::Word, port << 12).unwrap();
            let pad = b.mcu.pad(pin).unwrap();
            let bench = b.mcu.sim.component_add("bench", None);
            b.mcu.sim.rails_set(bench, b.mcu.rails);
            let driver = b.mcu.nets_mut().driver_add(pad, bench, Electrical::PLACEHOLDER);
            b.mcu.drive(driver, Drive::Low);
            b.pass(1).power_up(LINE_11 | edges << 28);
            for (drive, starts) in [(Drive::High, on_rise), (Drive::Low, on_fall)] {
                b.set(reg::SR, 0).mcu.drive(driver, drive);
                b.pass(100);
                assert_eq!(b.get(reg::SR) & EOC != 0, starts, "{pin}, {edges:02b}, {drive:?}");
            }
            // EXTI_IMR and EXTI_SWIER.
            b.set(reg::SR, 0);
            for register in [0x00, 0x10] {
                b.mcu.write(EXTI + register, Size::Word, 1 << 11).unwrap();
            }
            b.pass(100);
            assert_eq!(b.get(reg::SR), 0, "a software trigger");
        }
    }
}

/// A floating trigger is a finding. No document says whether moving the line to
/// another port is an edge.
#[test]
fn a_floating_pin_or_a_new_port_of_the_triggering_line_is_reported() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.mcu.write(RCC_APB2ENR, Size::Word, ADC1 | 1 | SYSCFGEN).unwrap();
    b.pass(2).power_up(LINE_11 | 0b01 << 28);
    assert_eq!(b.found(), [FindingKind::FloatingInput]);
    let text = b.mcu.write(EXTICR3, Size::Word, 2 << 12).unwrap_err().to_string();
    assert!(text.contains("an EXTI line that triggers a peripheral"), "{text}");
    b.set(reg::CR2, ADON).mcu.write(EXTICR3, Size::Word, 2 << 12).unwrap();
}

/// RM section 11.6: without EXTEN "Trigger detection disabled", whatever EXTSEL
/// has.
#[test]
fn a_disabled_trigger_starts_nothing() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    b.power_up(TIM2_TRGO & !EXTEN).trigger(2).pass(100);
    assert_eq!(b.get(reg::SR), 0);
}

// ---- overrun ----

/// RM section 11.12.1: OVR rises "when data are lost", with EOCS or DMA.
/// Section 11.8.2: the management is that of section 11.8.1, where the
/// conversions stop and "further regular triggers are ignored" until OVR is
/// cleared.
#[test]
fn an_unread_result_is_kept_and_sets_ovr_with_eocs() {
    let mut b = Bench::with_inputs(&THREE);
    let start = b.set(reg::CR1, SCAN).convert(CONT | EOCS);
    assert_eq!(b.until_flag(OVR) - start, 2 * CONVERSION);
    b.pass(200);
    b.set(reg::CR2, ADON | EOCS | SWSTART).pass(200);
    assert_eq!(b.get(reg::DR), scaled(0.5), "the first result");
    b.pass(200);
    assert_eq!(b.get(reg::SR), STRT | OVR);
    b.set(reg::SR, !(STRT | OVR)).set(reg::CR2, ADON | EOCS | SWSTART);
    assert_eq!(b.data(), scaled(0.5), "the sequence starts over");
}

/// RM section 11.8.2: to recover, "Clear the ADC OVR bit" and "Trigger the
/// ADC", without a read of ADC_DR.
#[test]
fn clearing_ovr_is_enough_to_start_again() {
    let mut b = Bench::with_inputs(&THREE);
    b.set(reg::CR1, SCAN).convert(EOCS);
    b.until_flag(OVR);
    b.set(reg::SR, 0).set(reg::CR2, ADON | EOCS | SWSTART).pass(CONVERSION);
    assert_eq!(b.get(reg::SR), STRT | EOC);
}

/// RM section 11.8.1: when OVR rises in DMA mode, "all the data transferred to
/// the RAM can be considered as valid".
#[test]
fn a_result_that_the_dma_does_not_move_sets_ovr() {
    let mut b = Bench::with_inputs(&THREE);
    let start = b.set(reg::CR1, SCAN).convert(DMA);
    assert_eq!(b.until_flag(OVR) - start, 2 * CONVERSION);
    b.dma(0, 3, 0).pass(200);
    assert_eq!(b.buffered(), [scaled(0.5), 0, 0]);
}

// ---- DMA ----

/// RM section 11.3.8: with DMA, the DMA moves each result "after each regular
/// channel conversion". Table 28: on channel 0 of DMA2's streams 0 and 4.
#[test]
fn the_dma_moves_each_result() {
    for stream in [0, 4] {
        let mut b = Bench::with_inputs(&THREE);
        b.dma(stream, 3, 0).set(reg::CR1, SCAN).convert(DMA);
        b.pass(3 * CONVERSION + 20);
        assert_eq!(b.buffered(), codes(THREE_VOLTS), "stream {stream}");
        assert_eq!(b.get(reg::SR) & OVR, 0);
    }
}

/// RM section 11.8.1: without DDS, "No new DMA request is issued" after the
/// DMA's last transfer, not even to a circular stream, which "avoids generating
/// an overrun error". DMA "must be written to 0, then to 1 to start a new
/// transfer".
#[test]
fn without_dds_the_requests_end_with_the_dmas_block() {
    for circular in [0, dma::CIRC] {
        let mut b = Bench::with_inputs(&THREE);
        b.dma(0, 2, circular).set(reg::CR1, SCAN).convert(DMA | CONT);
        b.pass(10 * CONVERSION);
        assert_eq!(b.buffered(), codes([0.5, 1.0]), "two items");
        assert_eq!(b.get(reg::SR) & OVR, 0);
        if circular != 0 {
            b.set(reg::CR2, 0);
            b.convert(DMA);
            b.pass(2 * CONVERSION + 20);
            assert_eq!(b.buffered(), codes([0.5, 1.0]));
            assert_eq!(b.mcu.read(DMA2 + dma::reg::NDTR, Size::Word), Ok(2));
        }
    }
}

/// The same section: "Requests can continue to be generated if the DDS bit is
/// set", for a circular stream.
#[test]
fn with_dds_a_circular_stream_takes_results_without_end() {
    let mut b = Bench::with_inputs(&THREE);
    b.dma(0, 2, dma::CIRC).set(reg::CR1, SCAN).convert(DMA | DDS | CONT);
    b.pass(3 * CONVERSION + 20);
    assert_eq!(b.buffered(), codes([2.0, 1.0]));
    b.pass(CONVERSION);
    assert_eq!(b.buffered(), codes([2.0, 0.5]));
    assert_eq!(b.get(reg::SR) & OVR, 0);
}

// ---- injected conversions ----

/// RM section 11.3.4: an injected conversion stores its result in ADC_JDR1 and
/// sets JEOC. Section 11.12.1: JSTRT rises as it starts. Neither regular flag
/// does.
#[test]
fn jswstart_converts_the_injected_group() {
    let mut b = Bench::with_inputs(&THREE);
    b.list_injected(&[4]).power_up(0).set(reg::CR2, ADON | JSWSTART);
    let start = b.cycle();
    assert_eq!((b.get(reg::SR), b.get(reg::CR2)), (JSTRT, ADON));
    assert_eq!(b.until_flag(JEOC) - start, CONVERSION);
    assert_eq!((b.get(reg::SR), b.injected()), (JSTRT | JEOC, codes([1.0])));
    b.pass(100);
    assert_eq!(b.get(reg::SR), JSTRT | JEOC, "reading ADC_JDR1 clears nothing");
}

/// RM section 11.12.12: a group of JL + 1 channels ends with JSQ4. The results
/// go to ADC_JDR1 and on, and JEOC rises after the last (section 11.12.1).
#[test]
fn a_shorter_injected_group_starts_at_a_later_field() {
    let channels = [9, 1, 4, 9];
    let volts = [2.0, 0.5, 1.0, 2.0];
    for count in 1..=4 {
        let mut b = Bench::with_inputs(&THREE);
        b.list_injected(&channels[4 - count..]).set(reg::CR1, SCAN).power_up(0);
        b.set(reg::CR2, ADON | JSWSTART);
        let start = b.cycle();
        assert_eq!(b.until_flag(JEOC) - start, count as u64 * CONVERSION);
        let mut expected = [0; 4];
        expected[..count].copy_from_slice(&codes(volts)[4 - count..]);
        assert_eq!(b.injected(), expected, "{count} channels");
    }
}

/// RM figures 35 to 37: a result less its offset is signed, and with ALIGN one
/// bit lower than a regular one.
#[test]
fn an_injected_result_has_its_offset_subtracted_and_a_sign() {
    // 1.65 V is 0x800.
    for (res, align, offset, expected) in [
        (0, 0, 0x7FF, 1),
        (0, 0, 0x801, 0xFFFF),
        (0, ALIGN, 0x7FF, 1 << 3),
        (0, ALIGN, 0x801, 0xFFF8),
        (1, 0, 0x201, 0xFFFF),
        (1, ALIGN, 0x1FF, 1 << 5),
        (2, ALIGN, 0x7F, 1 << 7),
        (3, 0, 0x21, 0xFFFF),
        (3, ALIGN, 0x1F, 1 << 1),
        (3, ALIGN, 0x21, 0xFFFE),
    ] {
        let mut b = Bench::with_inputs(&[(1, 1.65)]);
        b.list_injected(&[1]).set(reg::JOFR[0], offset).set(reg::CR1, res << 24);
        b.power_up(align).set(reg::CR2, ADON | align | JSWSTART);
        b.until_flag(JEOC);
        assert_eq!(b.injected(), [expected], "RES {res} {align:#x} {offset:#x}");
    }
}

/// Each of ADC_JOFR1 to ADC_JOFR4 is for the result in the ADC_JDRx of its
/// number: RM section 11.12.6.
#[test]
fn each_injected_channel_has_its_own_offset() {
    let mut b = Bench::with_inputs(&THREE);
    b.list_injected(&[1, 1, 1, 1]).set(reg::CR1, SCAN);
    for (offset, register) in (1..).zip(reg::JOFR) {
        b.set(register, offset);
    }
    b.power_up(0).set(reg::CR2, ADON | JSWSTART).until_flag(JEOC);
    let code = scaled(0.5);
    assert_eq!(b.injected(), [code - 1, code - 2, code - 3, code - 4]);
}

/// RM section 11.3.9: an injected start during a regular conversion resets it,
/// and "the regular conversion of the regular group of channels is resumed from
/// the last interrupted regular conversion".
#[test]
fn an_injected_group_interrupts_the_regular_sequence() {
    let mut b = Bench::with_inputs(&THREE);
    let start = b.list_injected(&[9]).set(reg::CR1, SCAN).convert(EOCS);
    assert_eq!(b.data(), scaled(0.5));
    // In the second conversion.
    b.pass(20).set(reg::CR2, ADON | EOCS | JSWSTART);
    assert_eq!(b.until_flag(JEOC) - start, 50 + CONVERSION);
    assert_eq!((b.injected(), b.get(reg::SR) & EOC), (codes([2.0]), 0));
    assert_eq!(b.until_flag(EOC) - start, 50 + 2 * CONVERSION);
    assert_eq!(b.get(reg::DR), scaled(1.0));
    assert_eq!(b.data(), scaled(2.0));
}

/// The same section: a regular event during an injected conversion does not
/// interrupt it, "but the regular sequence is executed at the end of the
/// injected sequence". Section 11.12.3: SWSTART is cleared as that starts.
#[test]
fn a_regular_start_waits_for_the_injected_group() {
    for by_software in [true, false] {
        let mut b = Bench::with_inputs(&THREE);
        let trigger = if by_software { 0 } else { TIM2_TRGO };
        b.list_injected(&[9]).power_up(trigger).set(reg::CR2, ADON | trigger | JSWSTART);
        let start = b.cycle();
        b.pass(10);
        if by_software {
            b.set(reg::CR2, ADON | SWSTART);
            assert_eq!(b.get(reg::CR2), ADON | SWSTART);
            // As firmware that changes another bit does.
            b.set(reg::CR2, ADON | SWSTART | DDS);
        } else {
            b.trigger(2);
        }
        assert_eq!(b.get(reg::SR), JSTRT);
        b.until_flag(JEOC);
        assert_eq!((b.get(reg::SR), b.get(reg::CR2) & SWSTART), (JSTRT | JEOC | STRT, 0));
        assert_eq!(b.until_flag(EOC) - start, 2 * CONVERSION);
        assert_eq!(b.get(reg::DR), scaled(0.5));
    }
}

/// RM tables 41 and 43: TRGO of TIM1, TIM2, TIM4 and TIM5 start the injected
/// group, at the edges that JEXTEN selects.
#[test]
fn an_edge_of_a_timers_trgo_starts_the_injected_group() {
    for (timer, jextsel) in [(1, 0b0001), (2, 0b0011), (4, 0b1001), (5, 0b1011)] {
        for (jexten, delay) in [(0b01, 0), (0b10, 1)] {
            let mut b = Bench::with_inputs(&THREE);
            b.list_injected(&[4]).power_up(jextsel << 16 | jexten << 20).trigger(timer);
            let start = b.cycle();
            assert_eq!(b.until_flag(JEOC) - start, delay + CONVERSION, "TIM{timer} {jexten}");
            assert_eq!(b.injected(), codes([1.0]));
            b.pass(5).set(reg::SR, 0).trigger(3).pass(100);
            assert_eq!(b.get(reg::SR), 0, "TIM3 starts nothing");
        }
    }
}

/// RM section 11.3.9: with JAUTO, the injected group is converted after the
/// regular one, and with CONT both "are continuously converted".
#[test]
fn jauto_converts_the_injected_group_after_the_regular_one() {
    let mut b = Bench::with_inputs(&THREE);
    b.list(&[1, 4]).list_injected(&[9, 1]).set(reg::CR1, SCAN | JAUTO);
    let start = b.convert(CONT);
    for round in 0..3 {
        let from = start + round * 4 * CONVERSION;
        assert_eq!(b.until_flag(EOC) - from, 2 * CONVERSION);
        assert_eq!(b.get(reg::DR), scaled(1.0));
        assert_eq!(b.until_flag(JEOC) - from, 4 * CONVERSION);
        assert_eq!(b.injected(), codes([2.0, 0.5]));
        b.set(reg::SR, !JEOC);
    }
    b.set(reg::CR2, ADON).pass(200).set(reg::SR, 0).pass(200);
    assert_eq!(b.get(reg::SR), 0);
}

/// RM section 11.3.10: with JDISCEN each start converts one channel of the
/// injected group. The last sets JEOC, and the next start is of the first.
#[test]
fn with_jdiscen_each_start_converts_one_injected_channel() {
    let mut b = Bench::with_inputs(&THREE);
    b.list_injected(&[1, 4, 9]).set(reg::CR1, SCAN | JDISCEN).power_up(0);
    let [one, two, three] = codes(THREE_VOLTS);
    for (flags, results) in
        [(0, [one, 0, 0]), (0, [one, two, 0]), (JEOC, [one, two, three]), (JEOC, [one, two, three])]
    {
        b.set(reg::CR2, ADON | JSWSTART).pass(100);
        assert_eq!((b.get(reg::SR), b.injected()), (JSTRT | flags, results));
    }
}

/// RM section 11.8.1: "Injected channel conversions are not impacted by overrun
/// errors."
#[test]
fn an_overrun_does_not_stop_the_injected_group() {
    let mut b = Bench::with_inputs(&THREE);
    b.list_injected(&[9]).set(reg::CR1, SCAN).convert(EOCS);
    b.until_flag(OVR);
    b.set(reg::CR2, ADON | EOCS | JSWSTART).until_flag(JEOC);
    assert_eq!(b.injected(), codes([2.0]));
}

/// ES0287 section 2.4.1 is about ADC_JSQR as well.
#[test]
fn a_change_of_the_injected_group_ends_its_conversion() {
    let mut b = Bench::with_inputs(&THREE);
    b.mcu.sim.allow(FindingKind::Erratum);
    b.list_injected(&[1]).power_up(0).set(reg::CR2, ADON | JSWSTART).pass(10);
    b.list_injected(&[4]).pass(200);
    assert_eq!((b.get(reg::SR), b.found()), (JSTRT, vec![FindingKind::Erratum]));
    b.set(reg::CR2, ADON | JSWSTART).until_flag(JEOC);
    assert_eq!(b.injected(), codes([1.0]));
}

/// RM section 11.3.9 has firmware keep the interval of the triggers longer than
/// the group.
#[test]
fn an_injected_start_during_the_injected_group_is_a_fault() {
    let mut b = Bench::with_inputs(&THREE);
    b.list_injected(&[1]).power_up(0).set(reg::CR2, ADON | JSWSTART).pass(10);
    assert!(b.refused(reg::CR2, ADON | JSWSTART).contains("during one"));
}

// ---- watchdog ----

/// RM section 11.3.7: AWD rises for a result "below a lower threshold or above
/// a higher threshold", and compares it before the alignment.
#[test]
fn the_watchdog_flags_a_result_outside_its_window() {
    let code = scaled(1.0);
    for (low, high, flagged) in
        [(code, code, false), (code + 1, 0xFFF, true), (0, code - 1, true), (0, 0xFFF, false)]
    {
        for align in [0, ALIGN] {
            let mut b = Bench::with_inputs(&[(1, 1.0)]);
            b.set(reg::LTR, low).set(reg::HTR, high).set(reg::CR1, AWDEN).convert(align);
            b.until_flag(EOC);
            assert_eq!(b.get(reg::SR) & AWD != 0, flagged, "{low} to {high}, {align:#x}");
        }
    }
}

/// RM table 40: AWDEN and JAWDEN have it guard the regular and the injected
/// channels, and AWDSGL only the one of AWDCH.
#[test]
fn the_watchdog_guards_the_channels_of_table_40() {
    // Channel 1 is regular, and channel 4 injected.
    for (cr1, regular, injected) in [
        (0, false, false),
        (JAWDEN, false, true),
        (AWDEN, true, false),
        (AWDEN | JAWDEN, true, true),
        (AWDSGL | JAWDEN | 4, false, true),
        (AWDSGL | JAWDEN | 1, false, false),
        (AWDSGL | AWDEN | 1, true, false),
        (AWDSGL | AWDEN | 4, false, false),
        (AWDSGL | AWDEN | JAWDEN | 1, true, false),
        (AWDSGL | AWDEN | JAWDEN | 4, false, true),
    ] {
        let mut b = Bench::with_inputs(&THREE);
        b.list_injected(&[4]).set(reg::HTR, 0).set(reg::CR1, cr1).convert(0);
        b.until_flag(EOC);
        assert_eq!(b.get(reg::SR) & AWD != 0, regular, "{cr1:#x}, regular");
        b.set(reg::SR, 0).set(reg::CR2, ADON | JSWSTART).until_flag(JEOC);
        assert_eq!(b.get(reg::SR) & AWD != 0, injected, "{cr1:#x}, injected");
    }
}

/// The manual does not say what the watchdog compares below 12 bits. On an
/// STM32F411RET6 it is the result with its lowest bit in bit 0.
#[test]
fn the_watchdog_compares_a_result_of_fewer_bits_as_it_is() {
    // 1 V is code 1241 of 4096, 310 of 1024, 78 of 256 and 19 of 64.
    for (res, code) in (0..).zip([1241, 310, 78, 19]) {
        for (low, high, flagged) in
            [(code, code, false), (code + 1, 0xFFF, true), (0, code - 1, true)]
        {
            for align in [0, ALIGN] {
                let mut b = Bench::with_inputs(&[(1, 1.0)]);
                b.set(reg::LTR, low).set(reg::HTR, high);
                b.set(reg::CR1, AWDEN | res << 24).convert(align);
                b.until_flag(EOC);
                assert_eq!(b.get(reg::SR) & AWD != 0, flagged, "RES {res}, {low} to {high}");
            }
        }
    }
}

/// Nor does it say whether the watchdog compares an injected result before its
/// offset is subtracted. On an STM32F411RET6 it does.
#[test]
fn the_watchdog_compares_an_injected_result_before_its_offset() {
    let code = scaled(1.0);
    for (low, high, flagged) in [(code, code, false), (0, code - 1, true), (code + 1, 0xFFF, true)]
    {
        let mut b = Bench::with_inputs(&[(1, 1.0)]);
        b.list_injected(&[1]).set(reg::JOFR[0], 0x200);
        b.set(reg::LTR, low).set(reg::HTR, high).set(reg::CR1, JAWDEN);
        b.power_up(0).set(reg::CR2, ADON | JSWSTART).until_flag(JEOC);
        assert_eq!(b.injected(), [code - 0x200]);
        assert_eq!(b.get(reg::SR) & AWD != 0, flagged, "{low} to {high}");
    }
}

/// RM section 11.12.2 ends AWDCH at channel 16, but an STM32F411RET6 has it
/// guard channel 17.
#[test]
fn the_watchdog_guards_vrefint() {
    let mut b = inside(17, Bench::new(), TSVREFE);
    b.set(reg::HTR, 0).set(reg::CR1, AWDSGL | AWDEN | 17).set(reg::CR2, ADON | SWSTART);
    b.until_flag(EOC);
    assert_ne!(b.get(reg::SR) & AWD, 0);
}

// ---- the channels inside the chip ----

/// `b` ready to convert `channel`, one inside the chip, with 480 cycles of
/// sampling, 60 µs, and `ccr` in ADC_CCR for long enough.
fn inside(channel: usize, mut b: Bench, ccr: u32) -> Bench {
    b.list(&[channel]).set(reg::SMPR[0], 0o777_000_000).set(reg::CCR, ccr);
    b.power_up(0).pass(160);
    b
}

fn typical() -> Config {
    Config::new(device()).params(Param::Typical)
}

/// DS tables 71 and 74: VREFINT is 1.21 V typically, V25 0.76 V and Avg_Slope
/// 2.5 mV/°C. RM section 11.9: "Temperature (in °C) = {(VSENSE - V25) /
/// Avg_Slope} + 25". It has the sensor on channel 16 too, which the note of
/// figure 38 does not. An STM32F411RET6 reads it on both.
#[test]
fn channels_16_to_18_are_vrefint_and_the_temperature_sensor() {
    for (channel, celsius, volts) in [
        (17, 25.0, 1.21),
        (16, 25.0, 0.76),
        (18, 25.0, 0.76),
        (16, 85.0, 0.91),
        (18, 85.0, 0.91),
        (18, -40.0, 0.5975),
    ] {
        let mut b = inside(channel, Bench::of(typical().temperature(celsius)), TSVREFE);
        b.set(reg::CR2, ADON | SWSTART);
        assert_eq!(b.data(), scaled(volts), "channel {channel} at {celsius} °C");
        assert_eq!(b.found(), []);
    }
}

/// RM section 11.10: VBATE connects "VBAT/4 to the ADC1_IN18 input channel",
/// and with TSVREFE set too "only the VBAT conversion is performed". The
/// board's VBAT is on VDD here, and on a battery in the next test. On an
/// STM32F411RET6, channel 16 is the same.
#[test]
fn channels_16_and_18_are_a_quarter_of_vbat_with_vbate() {
    for (channel, ccr) in [16, 18].into_iter().flat_map(|n| [(n, VBATE), (n, VBATE | TSVREFE)]) {
        let mut b = inside(channel, Bench::new(), ccr);
        b.set(reg::CR2, ADON | SWSTART);
        assert_eq!((b.data(), b.found()), (1024, vec![]));
    }
}

/// The same with VBAT, pin 1 by DS table 8, on a battery.
#[test]
fn channel_18_measures_a_battery_on_vbat() {
    let mcu = Standalone::wired(typical().skip_start_up(), |sim, rails, chip| {
        let battery = sim.net_add("BAT");
        sim.source_add(battery, rails.gnd, 2.8);
        chip.supply("1", battery).pad("BOOT0", rails.gnd)
    });
    let mut b = inside(18, Bench::on(mcu.unwrap()), VBATE);
    b.set(reg::CR2, ADON | SWSTART);
    assert_eq!(b.data(), scaled(0.7));
}

/// DS tables 71, 73 and 74: the sampling takes 10 µs at least for the sensor
/// and VREFINT, and 5 µs for VBAT, and the first two start within 10 µs.
#[test]
fn a_hasty_conversion_inside_the_chip_is_a_finding() {
    // 84 cycles of 8 MHz are 10.5 µs, 56 are 7 µs and 28 are 3.5 µs. The
    // sampling ends 208 cycles, 13 µs, after TSVREFE at least.
    for (channel, ccr, smp, wait, fine) in [
        (17, TSVREFE, 4, 160, true),
        (17, TSVREFE, 3, 160, false),
        (18, TSVREFE, 4, 160, true),
        (18, TSVREFE, 3, 160, false),
        (18, VBATE, 3, 0, true),
        (18, VBATE, 2, 160, false),
        (16, TSVREFE, 4, 160, true),
        (16, TSVREFE, 3, 160, false),
        (16, VBATE, 2, 160, false),
    ] {
        let mut b = Bench::of(typical().temperature(25.0));
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.list(&[channel]).set(reg::SMPR[0], (smp * 0o111) << 18).power_up(0);
        b.set(reg::CCR, ccr).pass(wait).set(reg::CR2, ADON | SWSTART);
        b.data();
        assert_eq!(b.found().is_empty(), fine, "channel {channel}, SMP {smp}");
    }
    // With ADCCLK at 8 MHz, no sampling is long enough and yet ends within the
    // start-up time, so both are found.
    for channel in [17, 18] {
        let mut b = Bench::of(typical().temperature(25.0));
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.list(&[channel]).set(reg::SMPR[0], 0o33 << 21).power_up(0);
        b.set(reg::CCR, TSVREFE).set(reg::CR2, ADON | SWSTART);
        b.data();
        assert_eq!(b.found(), [FindingKind::SetupTime; 2], "channel {channel}");
    }
}

/// RM section 11.9: "The TSVREFE bit must be set to enable the conversion of
/// both internal channels", and the sensor's range is -40 to 125 °C.
#[test]
fn a_channel_inside_the_chip_that_is_off_or_has_nothing_to_measure_is_a_fault() {
    for (channel, config, ccr, what) in [
        (17, typical(), 0, "VREFINT with TSVREFE"),
        (16, typical().temperature(25.0), 0, "TSVREFE and VBATE"),
        (18, typical().temperature(25.0), 0, "TSVREFE and VBATE"),
        (18, typical(), TSVREFE, "without a temperature"),
        (18, typical().temperature(126.0), TSVREFE, "outside -40 to 125"),
    ] {
        let mut b = inside(channel, Bench::of(config), ccr);
        b.set(reg::CR2, ADON | SWSTART);
        let text = b.stops_within(1000);
        assert!(text.contains(what), "{text}");
    }
}

/// DS tables 72 and 75: the half-words at 0x1FFF_7A2A, 0x1FFF_7A2C and
/// 0x1FFF_7A2E have the results for VREFINT, and for the sensor at 30 °C and
/// 110 °C, with VDDA at 3.3 V.
#[test]
fn the_factory_words_measure_the_chip() {
    for (param, vrefint) in [(Param::Minimum, 1.18), (Param::Typical, 1.21), (Param::Maximum, 1.24)]
    {
        let mut b = Bench::of(typical().param("VREFINT", param).unwrap());
        let words = [0x1FFF_7A2A, 0x1FFF_7A2C, 0x1FFF_7A2E]
            .map(|address| b.mcu.read(address, Size::Half).unwrap());
        assert_eq!(words, codes([vrefint, 0.7725, 0.9725]));
    }
}

// ---- interrupts, clock and reset ----

/// RM table 44: EOC, JEOC, AWD and OVR request the interrupt, each with its own
/// enable, and STRT and JSTRT have none. Table 37: it is IRQ18.
#[test]
fn each_flag_with_an_enable_requests_the_interrupt() {
    for (enable, flag) in [(JEOCIE, JEOC), (AWDIE, AWD)] {
        for enabled in [0, enable] {
            let mut b = Bench::with_inputs(&THREE);
            b.list_injected(&[4]).set(reg::HTR, 0).set(reg::CR1, JAWDEN | enabled);
            b.power_up(0).set(reg::CR2, ADON | JSWSTART).pass(CONVERSION + 5);
            let requested = if enabled == 0 { Lines::NONE } else { Lines::line(18) };
            assert_eq!(b.requests(), requested, "{enabled:#x}");
            b.set(reg::SR, !flag).pass(1);
            assert_eq!(b.requests(), Lines::NONE);
        }
    }
    let irq = Lines::line(18);
    for (enable, requested) in [(0, Lines::NONE), (EOCIE, irq), (OVRIE, Lines::NONE)] {
        let mut b = Bench::with_inputs(&[(1, 1.0)]);
        b.set(reg::CR1, enable).convert(0);
        b.pass(CONVERSION + 5);
        assert_eq!(b.requests(), requested, "{enable:#x}");
    }
    let mut b = Bench::with_inputs(&THREE);
    b.set(reg::CR1, SCAN | OVRIE).convert(EOCS);
    b.pass(CONVERSION + 5);
    assert_eq!(b.requests(), Lines::NONE);
    b.pass(CONVERSION);
    assert_eq!(b.requests(), irq);
}

/// Stopping the clock in a conversion is a finding, and the ADC goes on where
/// it was.
#[test]
fn a_conversion_stands_still_without_the_clock() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    b.mcu.sim.allow(FindingKind::ClockStopped);
    let start = b.convert(0);
    b.pass(10).mcu.write(RCC_APB2ENR, Size::Word, 1).unwrap();
    b.pass(100).mcu.write(RCC_APB2ENR, Size::Word, ADC1 | 1).unwrap();
    assert_eq!(b.found(), [FindingKind::ClockStopped]);
    assert_eq!(b.until_flag(EOC) - start, CONVERSION + 100);
}

/// RM section 6.3.8: ADCRST resets the ADC.
#[test]
fn a_reset_by_rcc_stops_the_adc() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    b.convert(CONT);
    b.pass(10).mcu.write(RCC_APB2RSTR, Size::Word, ADC1).unwrap();
    b.pass(10).mcu.write(RCC_APB2RSTR, Size::Word, 0).unwrap();
    b.pass(100);
    let registers = [reg::SR, reg::CR2, reg::SQR[2], reg::HTR].map(|register| b.get(register));
    assert_eq!(registers, [0, 0, 0, 0xFFF]);
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 13).unwrap();
}

// ---- accesses, and what is refused ----

/// RM section 11.12: "The peripheral registers must be written at word level",
/// and reads can be of any size.
#[test]
fn registers_are_read_in_any_size_and_written_as_words() {
    let mut b = Bench::with_inputs(&[(1, 1.65)]);
    b.convert(0);
    b.until_flag(EOC);
    let read = |b: &mut Bench, at, size| b.mcu.read(ADC + at, size).unwrap();
    assert_eq!(read(&mut b, reg::DR, Size::Half), 0x800);
    assert_eq!(read(&mut b, reg::DR + 1, Size::Byte), 0x8);
    assert_eq!(read(&mut b, reg::HTR + 1, Size::Byte), 0xF);
    for size in [Size::Byte, Size::Half] {
        assert!(b.mcu.write(ADC + reg::HTR, size, 1).is_err());
    }
}

/// RM section 6.2: a peripheral needs its clock.
#[test]
fn an_access_without_the_clock_is_a_fault() {
    let mut b = Bench::new();
    b.mcu.write(RCC_APB2ENR, Size::Word, 0).unwrap();
    b.pass(2);
    assert!(b.mcu.read(ADC, Size::Word).unwrap_err().to_string().contains("clock disabled"));
}

/// What has no model, and what the manual reserves or leaves open.
#[test]
fn what_makes_no_sense_or_has_no_model_is_a_fault() {
    let on = |extra| (reg::CR2, extra);
    let cases = [
        (on(ADON | SWSTART), "in the write that sets ADON"),
        (on(1 << 2), "a reserved bit"),
        (on(ADON | JSWSTART), "in the write that sets ADON"),
        (on(0b1100 << 16 | JEXTEN), "a reserved trigger"),
        (on(0xF << 16 | JEXTEN), "EXTI's line 15"),
        (on(0b1101 << 24 | EXTEN), "a reserved trigger"),
        ((reg::CR1, 1 << 27), "a reserved bit"),
        ((reg::CR1, AWDEN | AWDSGL | 18), "a reserved channel"),
        ((reg::JSQR, 1 << 22), "a reserved bit"),
        ((reg::JOFR[3], 1 << 12), "a reserved bit"),
        ((reg::SQR[0], 1 << 24), "a reserved bit"),
        ((reg::SMPR[0], 1 << 27), "a reserved bit"),
        ((reg::HTR, 1 << 12), "a reserved bit"),
        ((reg::CCR, 1), "a reserved bit"),
        ((0x50, 0), ""),
    ];
    for ((register, value), what) in cases {
        let text = Bench::new().refused(register, value);
        assert!(text.contains(what), "{register:#x} {value:#x}: {text}");
    }
    for (cr1, cr2, channel, what) in [
        (DISCEN | SCAN, CONT, 1, "DISCEN in ADC_CR1 together with CONT"),
        (DISCEN | JDISCEN, 0, 1, "DISCEN together with JDISCEN"),
        (DISCEN | JAUTO, 0, 1, "JAUTO together with DISCEN"),
        (JAUTO, 0b1001 << 16 | JEXTEN, 1, "JAUTO in ADC_CR1 together with a trigger"),
        (0, 0, 19, "a reserved channel"),
    ] {
        let mut b = Bench::new();
        b.list(&[channel]).set(reg::CR1, cr1).power_up(cr2);
        let text = b.refused(reg::CR2, ADON | SWSTART | cr2);
        assert!(text.contains(what), "{text}");
    }
    let mut b = Bench::with_inputs(&THREE);
    b.set(reg::CR1, DISCEN).power_up(0);
    assert!(b.refused(reg::CR2, ADON | SWSTART).contains("without SCAN"));
    for (cr1, jsqr, what) in [
        (JAUTO, 0, "with JAUTO"),
        (JDISCEN, JL, "without SCAN"),
        (0, 19 << 15, "a reserved channel"),
    ] {
        let mut b = Bench::new();
        b.set(reg::JSQR, jsqr).set(reg::CR1, cr1).power_up(0);
        let text = b.refused(reg::CR2, ADON | JSWSTART);
        assert!(text.contains(what), "{text}");
    }
}

/// RM section 11.12.4: "During sampling cycles, the channel selection bits must
/// remain unchanged." The other settings of a conversion have no meaning given
/// for a change either.
#[test]
fn a_change_of_the_settings_during_a_conversion_is_a_fault() {
    for (register, value) in [
        (reg::CR1, RES),
        (reg::CR1, SCAN),
        (reg::CR2, ADON | ALIGN),
        (reg::CR2, ADON | EOCS),
        (reg::CCR, ADCPRE),
        (reg::SMPR[1], 1 << 3),
    ] {
        let mut b = Bench::with_inputs(&[(1, 1.0)]);
        b.convert(0);
        assert!(b.pass(3).refused(register, value).contains(" a c"), "{register:#x} {value:#x}");
    }
    // Another channel's sampling time, and this one's after its sampling.
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    let start = b.convert(0);
    b.pass(3).set(reg::SMPR[1], 1 << 6).pass(5).set(reg::SMPR[1], 1 << 3);
    assert_eq!(b.until_flag(EOC) - start, CONVERSION);
}

/// A result is relative to VDDA, which two sources that disagree leave unknown.
/// The fault stops the run, also when the conversion is under way already.
#[test]
fn a_conversion_with_no_voltage_known_for_vdda_is_a_fault() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    b.convert(0);
    let [vcc, gnd] = ["VCC", "GND"].map(|name| b.mcu.nets().find(name).unwrap());
    b.mcu.sim.allow(FindingKind::UnknownVoltage);
    b.mcu.sim.source_add(vcc, gnd, 3.0);
    let text = b.stops_within(100);
    assert!(text.contains("no voltage known for VDDA"), "{text}");
}

/// The ADC works out its time from PCLK2, so its prescaler stays while it
/// converts.
#[test]
fn a_change_of_pclk2_during_a_conversion_is_a_fault() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    b.convert(0);
    assert!(b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 13).is_err());
    b.until_flag(EOC);
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 13).unwrap();
}
