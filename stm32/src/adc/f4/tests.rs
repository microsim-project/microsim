//! Tests of the STM32F4's ADC against RM0383 rev 4 ("RM"), DS10314 rev 8
//! ("DS") and ES0287 rev 6.
//!
//! The chip is on 3.3 V, and HCLK and PCLK2 run at the HSI's 16 MHz. ADCCLK is
//! half that unless ADCPRE says otherwise, so a conversion of 12 bits with the
//! shortest sampling takes 30 cycles.

use microsim_asm::thumb_asm;
use microsim_core::Lines;
use microsim_core::sim::Stop;
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::dma::f4 as dma;
use crate::stm32f411::{Config, Param, Standalone, device};

/// RM table 1.
const ADC: u32 = 0x4001_2000;
const RCC: u32 = 0x4002_3800;
const DMA2: u32 = 0x4002_6400;
const TIM: [u32; 3] = [0x4001_0000, 0x4000_0000, 0x4000_0400];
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

struct Bench {
    mcu: Standalone,
}

impl Bench {
    /// The chip with its core asleep, and the ADC, the GPIO ports, DMA2 and
    /// TIM1 to TIM5 clocked.
    fn new() -> Self {
        let elf = thumb_asm!(
            "
                .word 0x20001000, main
                .thumb_func
            main:
                wfi
                b main
            "
        );
        let config = Config::new(device()).skip_start_up().params(Param::Typical);
        let mut mcu = Standalone::new(config).unwrap();
        mcu.set_volts(VDDA);
        mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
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
        self.mcu.sim.add_source(net, gnd, volts);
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

    /// A pulse on TRGO of TIM1 to TIM3 by an update that UG makes: RM section
    /// 13.4.2, MMS 000.
    #[track_caller]
    fn trigger(&mut self, timer: usize) -> &mut Self {
        self.mcu.write(TIM[timer - 1] + 0x14, Size::Word, 1).unwrap();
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
        b.mcu.sim.add_source(net, gnd, volts(channel));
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
        let source = b.mcu.sim.add_source(net, gnd, 1.0);
        b.list(&[1]).convert(0);
        b.pass(after);
        b.mcu.sim.set_source(source, 2.0);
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
/// pulse comes during a conversion, of which the manual does not say what it
/// does.
#[test]
fn a_trigger_during_a_conversion_is_a_fault() {
    let mut b = Bench::with_inputs(&[(1, 1.0)]);
    b.power_up(TIM2_TRGO | EXTEN).trigger(2);
    let text = b.stops_within(5);
    assert!(text.contains("a start of the ADC's conversions during a conversion"), "{text}");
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

// ---- interrupts, clock and reset ----

/// RM table 44: EOC and OVR request the interrupt with EOCIE and OVRIE, and
/// STRT has none. Table 37: it is IRQ18.
#[test]
fn eoc_and_ovr_request_the_interrupt() {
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
        (on(JSWSTART), "injected"),
        (on(0b01 << 28), "a timer's channel"),
        (on(0b1101 << 24 | EXTEN), "a reserved trigger"),
        (on(0xF << 24 | EXTEN), "EXTI's line 11"),
        ((reg::CR1, 1 << 27), "a reserved bit"),
        ((reg::CR1, AWDEN), "watchdog"),
        ((reg::CR1, JAUTO), "injected"),
        ((reg::JSQR, 1), "injected"),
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
        (0, 0, 17, "inside the chip"),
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
        (reg::CR2, ADON | SWSTART),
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
    b.mcu.sim.add_source(vcc, gnd, 3.0);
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
