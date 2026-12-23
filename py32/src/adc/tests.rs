//! ADC tests against the PY32F030 Reference Manual V1.6 ("RM"), the PY32F030
//! Datasheet V1.8 ("DS") and Puya's application note AN1065 V1.6, on
//! [`crate::testing`]'s bench.
//!
//! The chip is on 3.3 V. PCLK and the ADC's clock run at 8 MHz, so a cycle is
//! 125 ns and a conversion of 12 bits with the shortest sampling takes 16
//! cycles.

use microsim_asm::thumb_asm;
use microsim_core::chip::{Die, Wiring};
use microsim_core::param::Param;
use microsim_core::sim::{Quantity, Sim};
use microsim_core::units::Voltage;
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::py32f030::{Config, device};
use crate::testing::{Bench, RCC_AHBENR, RCC_APBENR1};

mod f002b;
mod f002b_c;

const ADC: u32 = 0x4001_2400;
const RCC_APBENR2: u32 = 0x4002_1040;
const DMA: u32 = 0x4002_0000;
const BUFFER: u32 = 0x2000_0200;
/// The ADC's interrupt. RM section 12.1.3.
const IRQ: u32 = 12;
/// VCC, in volts.
const VCC: f64 = 3.3;
/// Cycles of a conversion of 12 bits with SMP at 0.
const CONVERSION: u64 = 16;
/// `CKMODE` for PCLK / 8, 1 MHz.
const PCLK_8: u32 = 0b0011 << 28;

/// The bench with the ADC clocked, from cycle 100.
fn bench() -> Bench {
    let mut b = Bench::new(ADC).enable(RCC_APBENR2, 1 << 20);
    b.mcu.set_volts(VCC);
    b.at(100);
    b
}

/// The bench with the pins at `volts` and their channels selected.
fn with_inputs(volts: &[(&str, f64)]) -> Bench {
    let mut b = bench();
    let mut channels = 0;
    for &(pin, volts) in volts {
        let (net, gnd) = (b.mcu.pin(pin).unwrap(), b.mcu.rails.gnd);
        b.mcu.sim.add_source(net, gnd, volts);
        let number: u32 = pin[2..].parse().unwrap();
        channels |= 1 << if pin.starts_with("PB") { 8 + number } else { number };
    }
    b.set(reg::CHSELR, channels);
    b
}

impl Bench {
    fn now(&self) -> u64 {
        self.mcu.cycles()
    }

    #[track_caller]
    fn wait(&mut self, cycles: u64) -> &mut Self {
        let now = self.now();
        self.at(now + cycles)
    }

    /// Set ADEN, wait for the 8 cycles of the ADC's clock at up to a 64th of
    /// PCLK, and set ADSTART. Returns the cycle of that.
    #[track_caller]
    fn start(&mut self) -> u64 {
        self.set(reg::CR, ADEN).wait(8 * 64).set(reg::CR, ADSTART);
        self.now()
    }

    /// Wait for `flag` in ADC_ISR, and return the first cycle that has it.
    #[track_caller]
    fn until(&mut self, flag: u32) -> u64 {
        for _ in 0..20_000 {
            if self.read(reg::ISR) & flag != 0 {
                return self.now();
            }
            self.wait(1);
        }
        panic!("ADC_ISR is {:#x}, without {flag:#x}", self.read(reg::ISR));
    }

    /// Wait for a result, and read it.
    #[track_caller]
    fn result(&mut self) -> u32 {
        self.until(EOC);
        self.read(reg::DR)
    }

    /// The kinds of the findings so far.
    fn kinds(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }
}

/// The code of `volts`, by RM section 14.8.
fn code(volts: f64) -> u32 {
    (volts / VCC * 4095.0).round() as u32
}

// ---- results ----

/// RM section 14.8: "VCHANNEL = ADC_DATAx / 4095 × VCC".
#[test]
fn a_result_is_the_voltage_of_the_pin_as_a_part_of_vcc_in_4095ths() {
    for (volts, expected) in [(0.0, 0), (VCC / 4095.0, 1), (1.65, 2048), (2.0, 2482), (VCC, 4095)] {
        let mut b = with_inputs(&[("PA1", volts)]);
        b.start();
        assert_eq!(b.result(), expected, "{volts} V");
    }
}

/// DS table 3-2: ADC_IN0 to ADC_IN7 are on PA0 to PA7, ADC_IN8 and ADC_IN9 on
/// PB0 and PB1.
#[test]
fn every_channel_reads_its_own_pin() {
    let pins = ["PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PB0", "PB1"];
    let volts = |channel: usize| 0.3 * (channel + 1) as f64;
    let inputs: Vec<_> = (0..).zip(pins).map(|(channel, pin)| (pin, volts(channel))).collect();
    let mut b = with_inputs(&inputs);
    assert_eq!(b.read(reg::CHSELR), 0x3FF);
    b.start();
    for channel in 0..10 {
        assert_eq!(b.result(), code(volts(channel)), "channel {channel}");
    }
}

/// The supply is the reference (RM section 14.8), so a lower VCC gives a higher
/// code for the same voltage.
#[test]
fn a_result_follows_vcc() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.mcu.set_volts(5.0);
    b.start();
    assert_eq!(b.result(), 819);
    b.mcu.set_volts(2.5);
    b.start();
    assert_eq!(b.result(), 1638);
}

/// RM section 14.5.1: the results of 10, 8 and 6 bits are in bits 11 to 2, 11
/// to 4 and 11 on, and with ALIGN four bits higher. Puya's LL driver takes them
/// to start at bit 0 without ALIGN (`__LL_ADC_DIGITAL_SCALE`). No hardware test
/// has settled it.
#[test]
fn a_result_has_the_upper_bits_of_the_resolution() {
    let full = code(2.9);
    assert_eq!(full, 0xE0F);
    for (ressel, expected) in [(0, 0xE0F), (1, 0xE0C), (2, 0xE00), (3, 0xE00)] {
        for (align, shift) in [(0, 0), (ALIGN, 4)] {
            let mut b = with_inputs(&[("PA1", 2.9)]);
            b.set(reg::CFGR1, ressel << 3 | align);
            b.start();
            assert_eq!(b.result(), expected << shift, "RESSEL {ressel}, ALIGN {align}");
        }
    }
}

/// The pin is sampled as the sampling ends (RM section 14.3.7).
#[test]
fn a_conversion_takes_the_voltage_at_the_end_of_its_sampling() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    let (net, gnd) = (b.mcu.pin("PA1").unwrap(), b.mcu.rails.gnd);
    let source = b.mcu.sim.nets().source_between(net, gnd).unwrap();
    b.set(reg::SMPR, 3); // 13.5 cycles
    let start = b.start();
    b.at(start + 12);
    b.mcu.sim.set_source(source, 2.0);
    b.at(start + 15);
    b.mcu.sim.set_source(source, 3.0);
    assert_eq!(b.result(), code(2.0));
}

/// A floating pin is a finding, and ADC_DR then has no defined value.
#[test]
fn a_floating_pin_is_a_finding() {
    let mut b = bench();
    b.set(reg::CHSELR, 1 << 1);
    let start = b.start();
    let text = b.mcu.run_to(b.mcu.time_of_cycle(start + 20)).unwrap_err().to_string();
    assert!(text.contains("an ADC input") && text.contains("floating"), "{text}");

    let mut b = bench();
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.set(reg::CHSELR, 1 << 1);
    b.start();
    b.result();
    assert_eq!(b.kinds(), [FindingKind::FloatingInput, FindingKind::UndefinedRegister]);
}

/// AN1065 section 4.2: a channel's voltage "cannot be higher than VCC + 0.3 V",
/// "even if the ADC channel is not configured", or the ADC samples wrongly.
#[test]
fn a_pin_above_the_supply_is_a_fault() {
    for (pin, converted) in [("PA1", 1), ("PA1", 0), ("PB1", 0)] {
        let mut b = with_inputs(&[("PA0", 1.0), (pin, VCC + 0.4)]);
        b.set(reg::CHSELR, 1 << converted);
        let start = b.start();
        let text = b.mcu.run_to(b.mcu.time_of_cycle(start + 20)).unwrap_err().to_string();
        assert!(text.contains("VCC + 0.3 V"), "{pin}: {text}");
    }
    // A pin without a channel does not matter to the ADC.
    let mut b = with_inputs(&[("PA0", 1.0)]);
    let (net, gnd) = (b.mcu.pin("PB2").unwrap(), b.mcu.rails.gnd);
    b.mcu.sim.add_source(net, gnd, VCC + 0.25);
    b.start();
    b.result();
}

// ---- timing ----

/// RM section 14.10.6 has the sampling times, and section 14.4.1 the times of
/// the conversion after them. EOSMP rises after the first and EOC after both.
#[test]
fn a_conversion_takes_the_time_of_its_sampling_and_its_resolution() {
    let sampling = [3.5, 5.5, 7.5, 13.5, 28.5, 41.5, 71.5, 239.5];
    for (smp, sampling) in (0..).zip(sampling) {
        for (ressel, converting) in [(0, 12.5), (1, 10.5), (2, 8.5), (3, 6.5)] {
            let mut b = with_inputs(&[("PA1", 1.0)]);
            b.set(reg::SMPR, smp).set(reg::CFGR1, ressel << 3).set(reg::CFGR2, 1 << 28);
            let start = b.start();
            assert_eq!(b.until(EOSMP) - start, (2.0 * sampling) as u64, "SMP {smp}");
            let expected = (2.0 * (sampling + converting)) as u64;
            assert_eq!(b.until(EOC) - start, expected, "SMP {smp}, RESSEL {ressel}");
        }
    }
}

/// RM section 14.3.7: "tCONV = (3.5 + 12.5) x ADC clock period". Table 14-1:
/// CKMODE divides PCLK or the HSI by up to 64, with no latency.
#[test]
fn ckmode_divides_pclk_or_the_hsi() {
    for (source, mode) in [("PCLK", 0), ("HSI", 8)] {
        for divider in 0..7 {
            let mut b = with_inputs(&[("PA1", 1.0)]);
            b.mcu.sim.allow(FindingKind::ClockFrequency);
            b.set(reg::CFGR2, (mode + divider) << 28);
            let start = b.start();
            assert_eq!(b.until(EOC) - start, CONVERSION << divider, "{source} / 2^{divider}");
        }
    }
}

/// RM section 14.3.4: the ADC's clock can be independent of PCLK.
#[test]
fn the_hsi_clocks_the_adc_whatever_pclk_is() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.mcu.write(0x4002_1008, Size::Word, 0b1001 << 8).unwrap(); // RCC_CFGR: HCLK 2 MHz
    b.set(reg::CFGR2, 0b1000 << 28); // the HSI, 8 MHz
    let start = b.start();
    assert_eq!(b.until(EOC) - start, CONVERSION / 4);
}

/// A change of HCLK would change how the model counts the HSI.
#[test]
fn a_change_of_hclk_during_a_conversion_on_the_hsi_is_a_fault() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.set(reg::CFGR2, 0b1000 << 28).set(reg::SMPR, 7);
    let start = b.start();
    b.mcu.write(0x4002_1008, Size::Word, 0b1000 << 8).unwrap();
    let text = b.mcu.run_to(b.mcu.time_of_cycle(start + 1000)).unwrap_err().to_string();
    assert!(text.contains("a change of HCLK or the HSI"), "{text}");
}

/// DS table 5-25: fADC is 1 to 12 MHz with VCC from 2.3 V, and at most 6 MHz
/// below.
#[test]
fn a_clock_outside_the_datasheets_range_is_a_finding() {
    for (volts, ckmode, fine) in
        [(VCC, 0, true), (VCC, 3, true), (VCC, 4, false), (2.2, 0, false), (2.2, 1, true)]
    {
        let mut b = with_inputs(&[("PA1", 1.0)]);
        b.mcu.set_volts(volts);
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        b.set(reg::CFGR2, ckmode << 28);
        b.start();
        assert_eq!(b.kinds().is_empty(), fine, "{volts} V, CKMODE {ckmode}");
    }
}

/// Figure 14-2 of the RM: the ADC takes 8 cycles of its clock to start after
/// ADEN. AN1065 section 4.1: a conversion started before "affects the sampling
/// accuracy".
#[test]
fn a_conversion_within_8_cycles_of_aden_waits_and_is_a_finding() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    let enabled = b.set(reg::CR, ADEN).now();
    b.at(enabled + 7);
    let text = b.refused(reg::CR, ADSTART);
    assert!(text.contains("within 8 clock cycles of ADEN"), "{text}");

    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.mcu.sim.allow(FindingKind::Busy);
    let enabled = b.set(reg::CR, ADEN).now();
    b.at(enabled + 7).set(reg::CR, ADSTART);
    assert_eq!(b.until(EOC) - enabled, 8 + CONVERSION);

    let mut b = with_inputs(&[("PA1", 1.0)]);
    let enabled = b.set(reg::CR, ADEN).now();
    b.at(enabled + 8).set(reg::CR, ADSTART);
    assert!(b.kinds().is_empty());
}

// ---- sequences ----

/// RM section 14.3.8: a sequence converts "all the channels once", each setting
/// EOC and the last EOSEQ. Section 14.3.6: from the lowest channel up, or from
/// the highest down with SCANDIR. Figures 14-2 and 14-6: ADSTART and ADEN are
/// cleared at the end.
#[test]
fn a_single_sequence_converts_each_channel_once() {
    let inputs = [("PA1", 1.0), ("PA4", 2.0), ("PB1", 3.0)];
    for (scandir, volts) in [(0, [1.0, 2.0, 3.0]), (SCANDIR, [3.0, 2.0, 1.0])] {
        let mut b = with_inputs(&inputs);
        b.set(reg::CFGR1, scandir);
        let start = b.start();
        for (index, volts) in (1..).zip(volts) {
            let done = b.until(EOC);
            assert_eq!(done, start + index * CONVERSION);
            let last = index == 3;
            assert_eq!(b.read(reg::ISR) & EOSEQ != 0, last);
            assert_eq!(b.read(reg::CR), if last { 0 } else { ADEN | ADSTART });
            assert_eq!(b.read(reg::DR), code(volts));
            assert_eq!(b.read(reg::ISR) & EOC, 0, "a read of ADC_DR clears EOC");
        }
        b.wait(100);
        assert_eq!(b.read(reg::ISR), EOSMP | EOSEQ);
    }
}

/// RM section 14.3.9: with CONT "a new sequence restarts immediately", and the
/// ADC repeats it. Section 14.3.13: ADSTP drops the conversion under way, and
/// clears ADSTART and ADSTP, and figure 14-5 ADEN too.
#[test]
fn a_continuous_sequence_repeats_until_adstp() {
    let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 2.0)]);
    b.set(reg::CFGR1, CONT);
    let start = b.start();
    for index in 1..=7 {
        assert_eq!(b.until(EOC), start + index * CONVERSION);
        assert_eq!(b.read(reg::DR), code(if index % 2 == 1 { 1.0 } else { 2.0 }));
    }
    b.wait(10).set(reg::CR, ADSTP);
    assert_eq!(b.read(reg::CR), 0);
    b.wait(100);
    assert_eq!(b.read(reg::ISR) & EOC, 0);
    assert_eq!(b.read(reg::DR), code(1.0), "the last result stays");
    // "Restarting the ADC would restart a new sequence."
    b.start();
    assert_eq!(b.result(), code(1.0));
}

/// RM section 14.3.10: with DISCEN each trigger converts the next channel of
/// the sequence, and the last sets EOSEQ. Section 14.3.11: ADSTART is cleared
/// after each conversion.
#[test]
fn a_discontinuous_sequence_converts_a_channel_for_each_adstart() {
    let mut b = with_inputs(&[("PA0", 0.5), ("PA3", 1.0), ("PA7", 1.5)]);
    b.set(reg::CFGR1, DISCEN);
    for (volts, last) in [(0.5, false), (1.0, false), (1.5, true), (0.5, false)] {
        b.set(reg::ISR, EOSEQ).start();
        assert_eq!(b.result(), code(volts));
        assert_eq!(b.read(reg::ISR) & EOSEQ != 0, last);
        assert_eq!(b.read(reg::CR) & ADSTART, 0);
        b.wait(100);
        assert_eq!(b.read(reg::ISR) & EOC, 0);
    }
}

/// RM section 14.6.1: with WAIT "a new conversion can start only if the
/// previous data has been treated, once the ADC_DR register has been read or if
/// the EOC bit has been cleared".
#[test]
fn wait_mode_holds_the_next_conversion_until_the_last_is_read() {
    let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 2.0)]);
    b.set(reg::CFGR1, CONT | WAIT);
    b.start();
    b.until(EOC);
    b.wait(1000);
    assert_eq!(b.read(reg::ISR) & (OVR | EOSEQ), 0);
    assert_eq!(b.read(reg::DR), code(1.0));
    let read = b.now();
    assert_eq!(b.until(EOC), read + CONVERSION);
    b.wait(1000).set(reg::ISR, EOC);
    let cleared = b.now();
    assert_eq!(b.until(EOC), cleared + CONVERSION);
    assert_eq!(b.read(reg::DR), code(1.0));
}

/// RM section 14.5.2: a result while EOC is set sets OVR. Without OVRMOD
/// ADC_DR keeps the old one, with it ADC_DR has the last.
#[test]
fn an_overrun_keeps_the_old_result_or_takes_the_new_one() {
    for (ovrmod, volts) in [(0, 1.0), (OVRMOD, 2.0)] {
        let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 2.0)]);
        b.set(reg::CFGR1, ovrmod);
        let start = b.start();
        b.at(start + 2 * CONVERSION - 1);
        assert_eq!(b.read(reg::ISR) & OVR, 0);
        b.wait(1);
        assert_eq!(b.read(reg::ISR), EOSMP | EOC | EOSEQ | OVR);
        assert_eq!(b.read(reg::DR), code(volts));
        b.set(reg::ISR, OVR);
        assert_eq!(b.read(reg::ISR), EOSMP | EOSEQ);
    }
}

// ---- interrupts and DMA ----

/// RM section 14.9: each flag requests the interrupt with its bit in ADC_IER.
#[test]
fn each_flag_requests_the_interrupt_that_adc_ier_enables() {
    for flag in [EOSMP, EOC, EOSEQ, OVR, AWD] {
        let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 2.0)]);
        b.set(reg::CFGR1, AWDEN).set(reg::TR, 0x0FF_0000).set(reg::IER, flag);
        b.start();
        b.until(flag);
        assert!(!b.requests(IRQ), "from the next cycle");
        b.wait(1);
        assert!(b.requests(IRQ));
        b.wait(100).set(reg::ISR, flag).wait(1);
        assert!(!b.requests(IRQ));
    }
}

/// Set up DMA channel 1 for `count` half-words from ADC_DR to [`BUFFER`], with
/// `extra` in its DMA_CCR. SYSCFG_CFGR3 has the ADC's request on every channel
/// after reset (RM section 10.1.3).
fn dma(b: &mut Bench, count: u32, extra: u32) {
    b.or(RCC_AHBENR, 1);
    let ccr = 0b0101 << 8 | 1 << 7 | extra | 1; // MSIZE, PSIZE: 16 bits, MINC, EN
    for (offset, value) in [(0x0C, count), (0x10, ADC + reg::DR), (0x14, BUFFER), (0x08, ccr)] {
        b.mcu.write(DMA + offset, Size::Word, value).unwrap();
    }
}

/// The half-word `index` of [`BUFFER`].
fn buffered(b: &mut Bench, index: u32) -> u32 {
    b.mcu.read(BUFFER + 2 * index, Size::Half).unwrap()
}

/// RM section 14.5.5: with DMAEN "a DMA request is generated after the
/// conversion of each channel".
#[test]
fn the_dma_moves_each_result_of_a_sequence() {
    let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 2.0), ("PA3", 3.0)]);
    dma(&mut b, 3, 0);
    b.set(reg::CFGR1, DMAEN);
    b.start();
    b.wait(4 * CONVERSION);
    let results = [0, 1, 2].map(|index| buffered(&mut b, index));
    assert_eq!(results, [1.0, 2.0, 3.0].map(code));
    assert_eq!(b.read(reg::ISR), EOSMP | EOSEQ);
}

/// RM section 14.5.5.1: in one-shot mode, once the DMA is done, "any ongoing
/// conversion is aborted", ADC_DR is frozen, and no request is made, which
/// "avoids generating an overrun error".
#[test]
fn a_one_shot_dma_ends_the_conversions_with_its_last_transfer() {
    let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 2.0)]);
    dma(&mut b, 3, 0);
    b.set(reg::CFGR1, DMAEN | CONT);
    b.start();
    b.wait(3 * CONVERSION + 10);
    let flags = b.read(reg::ISR);
    b.wait(1000);
    assert_eq!(b.read(reg::ISR), flags);
    assert_eq!(flags & (EOC | OVR), 0);
    assert_eq!([0, 1, 2].map(|index| buffered(&mut b, index)), [1.0, 2.0, 1.0].map(code));
    // RM section 14.3.11: with CONT, only ADSTP clears ADSTART.
    assert_eq!(b.read(reg::CR), ADEN | ADSTART);
    b.set(reg::CR, ADSTP);
    assert_eq!(b.read(reg::CR), 0);
}

/// RM section 14.5.5.2: circular mode requests "even if the DMA has reached the
/// last DMA transfer".
#[test]
fn a_circular_dma_goes_on() {
    let circ = 1 << 5;
    let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 2.0), ("PA3", 3.0)]);
    dma(&mut b, 2, circ);
    b.set(reg::CFGR1, DMAEN | DMACFG | CONT);
    b.start();
    // Results 4 and 5 of 1, 2, 3, 1, 2 went over 2 and 3.
    b.wait(5 * CONVERSION + 12);
    assert_eq!([0, 1].map(|index| buffered(&mut b, index)), [2.0, 1.0].map(code));
    assert_eq!(b.read(reg::ISR) & OVR, 0);
}

/// RM section 14.5.5: after an overrun "the DMA transfer requests are blocked
/// until the software clears the OVR bit".
#[test]
fn an_overrun_blocks_the_dma_until_ovr_is_cleared() {
    let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 2.0)]);
    b.set(reg::CFGR1, DMAEN);
    b.start();
    b.until(OVR);
    dma(&mut b, 1, 0);
    b.wait(50);
    assert_ne!(b.read(reg::ISR) & EOC, 0, "nothing read ADC_DR");
    b.set(reg::ISR, OVR).wait(50);
    assert_eq!(b.read(reg::ISR) & EOC, 0);
    assert_eq!(buffered(&mut b, 0), code(1.0));
}

// ---- the watchdog ----

/// RM section 14.7: AWD is set for a voltage "below a lower threshold or above
/// a higher threshold", and table 14-4: of all channels, or one with AWDSGL.
#[test]
fn the_watchdog_flags_a_result_outside_its_window() {
    let at = code(1.0);
    for (window, flagged) in [
        (at << 16 | at, false),
        ((at - 1) << 16, true),
        (0xFFF << 16 | (at + 1), true),
        (0xFFF << 16, false),
    ] {
        let mut b = with_inputs(&[("PA1", 1.0)]);
        b.set(reg::CFGR1, AWDEN).set(reg::TR, window);
        b.start();
        b.until(EOC);
        assert_eq!(b.read(reg::ISR) & AWD != 0, flagged, "{window:#x}");
    }
    for (channel, flagged) in [(1, false), (2, true)] {
        let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 3.0)]);
        b.set(reg::CFGR1, AWDEN | AWDSGL | channel << 26).set(reg::TR, code(2.0) << 16);
        b.start();
        b.until(EOSEQ);
        assert_eq!(b.read(reg::ISR) & AWD != 0, flagged, "AWDCH {channel}");
    }
}

/// RM table 14-3: at 10 bits "the user must configure LT\[1:0] and HT\[1:0] to
/// 00". AN1065 section 4.1: a watchdog on channel 0 alone has no effect.
#[test]
fn a_watchdog_that_cannot_work_is_a_fault() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.set(reg::CFGR1, AWDEN | 1 << 3).set(reg::TR, 0x0FFF_0002).set(reg::CR, ADEN).wait(8);
    assert!(b.refused(reg::CR, ADSTART).contains("bits that the resolution lacks"));
    let mut b = with_inputs(&[("PA0", 1.0)]);
    b.set(reg::CFGR1, AWDEN | AWDSGL).set(reg::CR, ADEN).wait(8);
    assert!(b.refused(reg::CR, ADSTART).contains("watchdog on channel 0 alone"));
}

/// The levels of the watchdog's output from its first conversion on.
fn watchdog_output(b: &Bench) -> Vec<Level> {
    let net = b.mcu.nets().find("ADC_AWD_OUT").unwrap();
    let levels = b.mcu.nets().history(net).iter().map(|&(_, level)| level);
    levels.skip_while(|&level| level != Level::High).collect()
}

/// RM section 14.7.1: ADC_AWD_OUT is set by a conversion that "exceeds the
/// programmed threshold", "reset within the programmed threshold" and "will
/// remain at 1 if the next protected transition still exceeds" it. "Channels
/// not selected as analog watchdog do not affect" it, and "the AWD flag has no
/// effect" on it.
#[test]
fn the_watchdogs_output_follows_the_watched_results() {
    // Channel 1 is inside the window and channel 2 outside.
    let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 3.0)]);
    b.set(reg::CFGR1, CONT | OVRMOD | AWDEN).set(reg::TR, code(2.0) << 16);
    b.start();
    b.wait(4 * CONVERSION + 8);
    assert_eq!(watchdog_output(&b), [Level::High, Level::Low, Level::High]);
    assert_eq!(b.read(reg::ISR) & AWD, AWD, "never cleared");

    let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 3.0)]);
    b.set(reg::CFGR1, CONT | OVRMOD | AWDEN | AWDSGL | 2 << 26).set(reg::TR, code(2.0) << 16);
    b.start();
    b.wait(4 * CONVERSION + 8);
    assert_eq!(watchdog_output(&b), [Level::High], "channel 1 does not reset it");
}

/// RM section 14.7.1: "stopping conversion (ADSTP set to 1) may clear the
/// ADC_AWDx_OUT state."
#[test]
fn the_watchdogs_output_is_unknown_once_its_conversions_stop() {
    let mut b = with_inputs(&[("PA1", 3.0)]);
    b.set(reg::CFGR1, CONT | OVRMOD | AWDEN).set(reg::TR, code(2.0) << 16);
    b.start();
    b.wait(CONVERSION + 8).set(reg::CR, ADSTP).wait(4 * CONVERSION);
    assert_eq!(watchdog_output(&b), [Level::High, Level::Unknown]);
}

/// RM sections 14.7.1 and 10.1.2: with ETR_SRC_TIM1 = 11, the watchdog's output
/// is TIM1's ETR, here its external clock.
#[test]
fn the_watchdog_clocks_tim1() {
    let mut b = with_inputs(&[("PA1", 1.0), ("PA2", 3.0)]);
    b = b.enable(RCC_APBENR2, 1 << 11 | 1);
    b.mcu.write(0x4001_0018, Size::Word, 0b11 << 9).unwrap(); // SYSCFG_CFGR2
    b.mcu.write(TIM1 + 0x08, Size::Word, 1 << 14).unwrap(); // TIM1_SMCR: ECE
    b.mcu.write(TIM1, Size::Word, 1).unwrap(); // TIM1_CR1: CEN
    b.set(reg::CFGR1, CONT | OVRMOD | AWDEN).set(reg::TR, code(2.0) << 16);
    b.start();
    b.wait(6 * CONVERSION + 8);
    assert_eq!(b.mcu.read(TIM1 + 0x24, Size::Word), Ok(3), "every second conversion");
}

// ---- hardware triggers ----

const TIM1: u32 = 0x4001_2C00;
const TIM3: u32 = 0x4000_0400;

/// PA1 to PA3 selected, at 0.5 V, 1 V and 1.5 V, with `timer` giving an update
/// event on TRGO every `period` cycles.
fn triggered_by(timer: u32, period: u32, cfgr1: u32) -> Bench {
    let mut b = with_inputs(&[("PA1", 0.5), ("PA2", 1.0), ("PA3", 1.5)]);
    b = b.enable(RCC_APBENR2, 1 << 11).enable(RCC_APBENR1, 1 << 1);
    b.mcu.write(timer + 0x2C, Size::Word, period - 1).unwrap(); // TIMx_ARR
    b.mcu.write(timer + 0x04, Size::Word, 0b010 << 4).unwrap(); // TIMx_CR2: MMS
    b.set(reg::CFGR1, cfgr1);
    b
}

/// Set CEN in the TIMx_CR1 of `timer`. The cycle of that.
fn run_timer(b: &mut Bench, timer: u32) -> u64 {
    b.mcu.write(timer, Size::Word, 1).unwrap();
    b.now()
}

/// RM section 14.3.11: with EXTEN, ADSTART starts the conversion "at the next
/// selected hardware trigger valid edge", and stays set after EOSEQ, so that
/// "no hardware trigger event is missed". Table 14-2: EXTSEL 000 is TIM1_TRGO
/// and 011 TIM3_TRGO.
#[test]
fn each_trigger_of_a_timer_starts_a_sequence() {
    for (timer, extsel) in [(TIM1, EXTSEL_TIM1_TRGO), (TIM3, EXTSEL_TIM3_TRGO)] {
        let mut b = triggered_by(timer, 1000, extsel | EXTEN_RISING);
        b.start();
        b.wait(200);
        assert_eq!(b.read(reg::ISR), 0, "no trigger yet");
        let start = run_timer(&mut b, timer);
        for update in 1..=3 {
            for (index, volts) in [0.5, 1.0, 1.5].into_iter().enumerate() {
                let end = start + 1000 * update + CONVERSION * (index as u64 + 1);
                assert_eq!(b.until(EOC), end, "update {update}, conversion {index}");
                assert_eq!(b.read(reg::DR), code(volts));
            }
            assert_eq!(b.read(reg::CR), ADEN | ADSTART);
            b.set(reg::ISR, EOSEQ | EOSMP);
        }
    }
}

/// RM section 14.4: EXTEN 01 detects the rising edge, 10 the falling one and 11
/// both. TRGO is TIM1's CEN here, by MMS 001.
#[test]
fn a_trigger_is_an_edge_of_the_polarity_that_exten_selects() {
    for (exten, rising, falling) in
        [(EXTEN_RISING, true, false), (EXTEN_FALLING, false, true), (EXTEN, true, true)]
    {
        let mut b = triggered_by(TIM1, 60_000, exten);
        b.mcu.write(TIM1 + 0x04, Size::Word, 0b001 << 4).unwrap();
        b.start();
        for (cen, starts) in [(1, rising), (0, falling)] {
            b.mcu.write(TIM1, Size::Word, cen).unwrap();
            b.wait(3 * CONVERSION);
            assert_eq!(b.read(reg::ISR) & EOSEQ != 0, starts, "EXTEN {exten:#x}, CEN {cen}");
            b.set(reg::ISR, FLAGS);
        }
    }
}

/// RM section 14.4: "Any hardware triggers which occur while a conversion is
/// ongoing are ignored", and those "if bit ADSTART = 0". A sequence takes 48
/// cycles, so of the triggers every 40 cycles each second one starts one.
#[test]
fn a_trigger_during_a_conversion_or_without_adstart_is_ignored() {
    let mut b = triggered_by(TIM1, 40, EXTEN_RISING | OVRMOD);
    let start = run_timer(&mut b, TIM1);
    b.at(start + 90);
    assert_eq!(b.read(reg::ISR), 0, "ADSTART is clear");
    b.set(reg::CR, ADEN).wait(8).set(reg::CR, ADSTART);
    for update in [3, 5, 7] {
        assert_eq!(b.until(EOSEQ), start + 40 * update + 3 * CONVERSION);
        b.set(reg::ISR, FLAGS);
    }
}

/// RM section 14.6.1: "Any hardware triggers which occur while a conversion is
/// ongoing or during the wait time preceding the read access are ignored."
#[test]
fn with_wait_a_trigger_before_the_result_is_read_is_ignored() {
    let mut b = triggered_by(TIM1, 100, EXTEN_RISING | WAIT);
    b.set(reg::CHSELR, 1 << 1).start();
    let start = run_timer(&mut b, TIM1);
    assert_eq!(b.until(EOC), start + 100 + CONVERSION);
    b.at(start + 250).set(reg::ISR, EOSMP | EOSEQ);
    assert_eq!(b.read(reg::DR), code(0.5));
    b.at(start + 299);
    assert_eq!(b.read(reg::ISR), 0, "the trigger at 200 is lost");
    assert_eq!(b.until(EOC), start + 300 + CONVERSION);
}

/// RM section 14.3.10: with DISCEN each trigger converts one channel of the
/// sequence.
#[test]
fn with_discen_each_trigger_converts_one_channel() {
    let mut b = triggered_by(TIM1, 100, EXTEN_RISING | DISCEN);
    b.start();
    let start = run_timer(&mut b, TIM1);
    for (update, volts) in (1..).zip([0.5, 1.0, 1.5, 0.5]) {
        assert_eq!(b.until(EOC), start + 100 * update + CONVERSION);
        assert_eq!(b.read(reg::DR), code(volts));
        assert_eq!(b.read(reg::ISR) & EOSEQ != 0, update >= 3, "after channel {update}");
    }
}

/// RM figure 14-9: with CONT the first trigger starts sequences that follow one
/// another until ADSTP. After it, triggers do nothing.
#[test]
fn with_cont_one_trigger_starts_sequences_without_an_end() {
    let mut b = triggered_by(TIM1, 100, EXTEN_RISING | CONT);
    b.start();
    let start = run_timer(&mut b, TIM1);
    for index in 1..=9 {
        assert_eq!(b.until(EOC), start + 100 + CONVERSION * index);
        b.read(reg::DR);
    }
    b.set(reg::CR, ADSTP);
    assert_eq!(b.read(reg::CR), 0);
    b.set(reg::ISR, FLAGS).wait(500);
    assert_eq!(b.read(reg::ISR), 0);
}

/// RM section 14.3.13: ADSTP stops the ADC as it waits for a trigger too.
#[test]
fn adstp_ends_the_wait_for_a_trigger() {
    let mut b = triggered_by(TIM1, 1000, EXTEN_RISING);
    b.start();
    run_timer(&mut b, TIM1);
    b.wait(500).set(reg::CR, ADSTP).wait(1000);
    assert_eq!((b.read(reg::CR), b.read(reg::ISR)), (0, 0));
}

/// PY32F002A Reference Manual V1.4 table 13-2: EXTSEL 011 is reserved, as the
/// chip has no TIM3.
#[test]
fn the_py32f002a_has_no_trigger_from_tim3() {
    let config = Config::new(crate::py32f002a::device());
    let mut b = Bench::with(config, ADC).enable(RCC_APBENR2, 1 << 20);
    b.set(reg::CFGR1, EXTEN_RISING | EXTSEL_TIM1_TRGO);
    let text = b.refused(reg::CFGR1, EXTEN_RISING | EXTSEL_TIM3_TRGO);
    assert!(text.contains("a reserved hardware trigger"), "{text}");
}

// ---- the internal channels ----

/// DS table 5-28: VREFINT is 1.17 V to 1.23 V, 1.2 V typical. RM section 14.8:
/// "VREFINT = 1.2 V = ADC_DATAx / 4095 × VCC".
#[test]
fn channel_12_is_vrefint() {
    for (param, volts) in [(Param::Typical, 1.2), (Param::Minimum, 1.17), (Param::Maximum, 1.23)] {
        let config = Config::new(device()).param("VREFINT", param).unwrap();
        let mut b = Bench::with(config, ADC).enable(RCC_APBENR2, 1 << 20);
        b.mcu.set_volts(VCC);
        b.at(100).set(reg::CHSELR, 1 << 12).set(reg::CCR, VREFEN).set(reg::SMPR, 7);
        b.start();
        assert_eq!(b.result(), code(volts));
        assert!(b.kinds().is_empty());
    }
}

/// DS table 5-28: VREFINT takes up to 15 µs to start. AN1065 section 4.3: its
/// conversion has to take at least 20 µs.
#[test]
fn a_hasty_conversion_of_vrefint_is_a_finding() {
    // 239.5 + 12.5 cycles at 8 MHz are 31.5 µs, and 71.5 + 12.5 are 10.5 µs.
    for (smp, fine) in [(7, true), (6, false)] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.set(reg::CHSELR, 1 << 12).set(reg::CCR, VREFEN).set(reg::SMPR, smp).wait(200);
        b.start();
        b.until(EOC);
        assert_eq!(b.kinds().is_empty(), fine, "SMP {smp}");
    }
    // At 1 MHz a short sampling is over 11.5 µs after VREFEN, in 24 µs.
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::SetupTime);
    b.set(reg::CHSELR, 1 << 12).set(reg::CFGR2, PCLK_8).set(reg::SMPR, 0).set(reg::CR, ADEN);
    b.wait(64).set(reg::CCR, VREFEN).set(reg::CR, ADSTART);
    b.until(EOC);
    assert_eq!(b.kinds(), [FindingKind::SetupTime; 2], "16 us long, 3.5 us after VREFEN");
}

/// The bench with the temperature sensor on and selected, sampled for 239.5
/// cycles at 8 MHz, 30 µs, from 200 µs after TSEN.
fn with_sensor(config: Config) -> Bench {
    with_sensor_in(Sim::new(), config)
}

/// The same in `sim`, for a config with something of it.
fn with_sensor_in(sim: Sim, config: Config) -> Bench {
    let mut b = Bench::within(sim, config, ADC).enable(RCC_APBENR2, 1 << 20);
    b.mcu.set_volts(VCC);
    b.at(100).set(reg::CHSELR, 1 << 11).set(reg::CCR, TSEN).set(reg::SMPR, 7).wait(1600);
    b
}

/// DS table 5-27: the sensor's voltage is 0.76 V at 30 °C and rises by 2.5
/// mV/°C, typically, from 0.742 V and 2.3 mV/°C to 0.785 V and 2.7 mV/°C.
#[test]
fn channel_11_is_the_temperature_sensor() {
    let cases = [
        (Param::Typical, 30.0, 0.76),
        (Param::Typical, 85.0, 0.8975),
        (Param::Typical, -40.0, 0.585),
        (Param::Minimum, 80.0, 0.857),
        (Param::Maximum, 80.0, 0.92),
    ];
    for (param, celsius, volts) in cases {
        let config = Config::new(device()).temperature(celsius);
        let config = config.param("V30", param).and_then(|config| config.param("Avg_Slope", param));
        let mut b = with_sensor(config.unwrap());
        b.start();
        assert_eq!(b.result(), code(volts), "{param:?} at {celsius} degrees C");
        assert!(b.kinds().is_empty());
    }
}

/// The sensor is sampled as the sampling ends (RM section 14.3.7), so a step of
/// the die's temperature during the 239.5 cycles of sampling counts, and one
/// during the conversion after it only for the next.
#[test]
fn the_temperature_sensor_follows_a_temperature_that_changes() {
    let sim = Sim::new();
    let temperature = Quantity::new(&sim, 30.0);
    let config = Config::new(device()).temperature(temperature.clone());
    let mut b = with_sensor_in(sim, config);
    let start = b.start();
    b.at(start + 200);
    temperature.set_now(&mut b.mcu.sim, 85.0);
    b.at(start + 245);
    temperature.set_now(&mut b.mcu.sim, -40.0);
    assert_eq!(b.result(), code(0.8975));
    b.start();
    assert_eq!(b.result(), code(0.585));
    assert!(b.kinds().is_empty());
}

/// RM section 14.8: "Temperature (in °C) = (85 °C - 30 °C) / (TSCAL2 - TSCAL1)
/// × (TSDATA - TSCAL1) + 30 °C", with TSCAL1 at 0x1FFF_0F14 and TSCAL2 at
/// 0x1FFF_0F18. "Each chip has subtle differences", which these calibrate out.
/// A code is 0.32 °C, so the rounding of all three is within a degree.
#[test]
fn the_calibration_words_give_the_temperature_on_every_chip() {
    for param in [Param::Minimum, Param::Typical, Param::Maximum] {
        for celsius in [-40.0, 25.0, 85.0] {
            let config = Config::new(device()).temperature(celsius);
            let config = config.param("V30", param);
            let mut b = with_sensor(config.and_then(|c| c.param("Avg_Slope", param)).unwrap());
            let mut word = |address| f64::from(b.mcu.read(address, Size::Word).unwrap());
            let (low, high) = (word(0x1FFF_0F14), word(0x1FFF_0F18));
            b.start();
            let data = f64::from(b.result());
            let measured = 55.0 / (high - low) * (data - low) + 30.0;
            assert!((measured - celsius).abs() < 1.0, "{measured}, not {celsius}, on {param:?}");
        }
    }
}

/// The calibration of a chip whose parameters are typical is that in the
/// family's table.
#[test]
fn the_factory_words_of_a_typical_chip_are_its_calibration() {
    let mut b = bench();
    for (address, value) in FACTORY {
        assert_eq!(b.mcu.read(address, Size::Word), Ok(value), "{address:#x}");
    }
    let config = Config::new(device()).factory_word(TS_CAL1, 950).unwrap();
    let mut b = Bench::with(config, ADC);
    assert_eq!(b.mcu.read(TS_CAL1, Size::Half), Ok(950), "as the test chose it");
}

/// AN1065 V1.6 section 4.3 and appendix 2: the word at 0x1FFF_0E20 has VREFINT
/// in its upper half, whose bytes are BCD, volts and tenths and then hundredths
/// and thousandths. The lower half is the complement.
#[test]
fn the_word_at_1fff_0e20_is_the_chips_vrefint_in_bcd() {
    for (volts, word) in
        [("1.17 V", 0x1170_EE8F), ("1.2 V", 0x1200_EDFF), ("1.2288 V", 0x1229_EDD6)]
    {
        let config = Config::new(device()).param("VREFINT", volts).unwrap();
        let mut b = Bench::with(config, ADC);
        assert_eq!(b.mcu.read(0x1FFF_0E20, Size::Word), Ok(word), "{volts}");
        assert!(b.mcu.read(0x1FFF_0E24, Size::Word).is_err());
    }
}

/// PY32F003 Reference Manual V1.5 section 14.8: "TSCAL2 represents the
/// calibration value of the 105 °C temperature sensor" on the x7 version, and
/// of 85 °C on the x6. The PY32F030's manual has 85 °C alone.
#[test]
fn ts_cal2_is_at_105_degrees_on_the_py32f003_for_105_degrees() {
    use crate::{py32f003, py32f030};
    let typical = [("V30", 760_000), ("Avg_Slope", 2_500), ("VREFINT", 1_200_000)];
    let voltages = typical.map(|(symbol, uv)| (symbol.to_owned(), Voltage::from_uv(uv))).into();
    let ts_cal2 = |part: Description| calibration(&part, &voltages)[1];
    let hot = code(0.76 + 0.0025 * 75.0);
    assert_eq!(ts_cal2(py32f003::part("PY32F003F18P7").unwrap()), (TS_CAL2, hot));
    assert_eq!(ts_cal2(py32f003::part("PY32F003F68P7-E").unwrap()), (TS_CAL2, hot));
    assert_eq!(ts_cal2(py32f003::part("PY32F003F18P6").unwrap()), (TS_CAL2, code(0.8975)));
    assert_eq!(ts_cal2(py32f030::part("PY32F030K28T7").unwrap()), (TS_CAL2, code(0.8975)));
}

/// DS table 5-27: the sensor takes up to 120 µs to start, and has to be sampled
/// for at least 9 µs. PY32F003 Datasheet V1.9 table 5-24 has 15 µs for that.
#[test]
fn a_hasty_conversion_of_the_temperature_sensor_is_a_finding() {
    use crate::py32f003;
    // At 8 MHz, 71.5 cycles are 8.9 µs, and 239.5 are 29.9 µs. At 4 MHz, 41.5
    // cycles are 10.4 µs.
    let cases = [
        (device(), 7, 0, 1600, true),
        (device(), 6, 0, 1600, false),
        (device(), 5, 1 << 28, 1600, true),
        (py32f003::device(), 5, 1 << 28, 1600, false),
        (device(), 7, 0, 160, false),
    ];
    for (chip, smp, ckmode, wait, fine) in cases {
        let mut b = Bench::with(Config::new(chip).temperature(25.0), ADC);
        b = b.enable(RCC_APBENR2, 1 << 20);
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.at(100).set(reg::CHSELR, 1 << 11).set(reg::SMPR, smp).set(reg::CFGR2, ckmode);
        b.set(reg::CCR, TSEN).set(reg::CR, ADEN).wait(wait).set(reg::CR, ADSTART);
        b.until(EOC);
        assert_eq!(b.kinds().is_empty(), fine, "{}, SMP {smp}, {wait}", chip.name);
    }
}

/// RM section 14.8: VREFEN enables VREFINT, and TSEN the temperature sensor. DS
/// table 5-4: the junction may be at -40 °C to 110 °C, on the x7 version.
#[test]
fn an_internal_channel_that_is_off_or_has_nothing_to_measure_is_a_fault() {
    let config = || Config::new(device());
    let cases = [
        (config(), 12, 0, "VREFEN clear"),
        (config().temperature(25.0), 11, 0, "TSEN clear"),
        (config(), 11, TSEN, "without a temperature"),
        (config().temperature(111.0), 11, TSEN, "outside -40 to 110"),
        (config().temperature(f64::NAN), 11, TSEN, "outside -40 to 110"),
    ];
    for (config, channel, ccr, why) in cases {
        let mut b = Bench::with(config, ADC).enable(RCC_APBENR2, 1 << 20);
        b.set(reg::CHSELR, 1 << channel).set(reg::CCR, ccr);
        let start = b.start();
        let text = b.mcu.run_to(b.mcu.time_of_cycle(start + 20)).unwrap_err().to_string();
        assert!(text.contains(why), "{text}");
    }
}

/// Measures the temperature for ever, and has PA0 high while the result is
/// above 1030, 0.83 V: between the 0.785 V of any chip at 30 °C and the 0.8685
/// V at 85 °C, by DS table 5-27. It waits for more than the sensor's 120 µs
/// first, and sets ADEN for each conversion, as the hardware clears it after
/// one.
const THERMOSTAT: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021000
        movs r1, #1
        str r1, [r0, #0x34]
        lsls r1, r1, #20
        str r1, [r0, #0x40]
        ldr r2, =0x50000000
        ldr r1, [r2]
        movs r3, #2
        bics r1, r3
        str r1, [r2]
        ldr r0, =0x40012400
        ldr r1, =0x40012708
        ldr r3, =0x00800000
        str r3, [r1]
        movs r1, #7
        str r1, [r0, #0x14]
        ldr r1, =0x800
        str r1, [r0, #0x28]
        ldr r1, =1000
    settle:
        subs r1, #1
        bne settle
        ldr r5, =1030
    again:
        movs r1, #1
        str r1, [r0, #0x08]
        movs r1, #8
    enable:
        subs r1, #1
        bne enable
        movs r1, #4
        str r1, [r0, #0x08]
    wait:
        ldr r3, [r0]
        tst r3, r1
        beq wait
        ldr r3, [r0, #0x40]
        movs r4, #1
        cmp r3, r5
        bhi set
        lsls r4, r4, #16
    set:
        str r4, [r2, #0x18]
        b again
        .pool
    "
);

/// A part built by its name has its temperature from its handle. DS table 5-6:
/// it starts within 7.5 ms, tRSTTEMPO at most.
#[test]
fn a_part_built_by_name_measures_the_temperature_of_its_die() {
    let chip = crate::f0::py32f030().unwrap();
    let mut sim = Sim::new();
    let (rails, pa0) = (sim.add_supply("VCC", "GND", VCC), sim.add_net("PA0"));
    let pins = [("PA0".to_owned(), pa0)].into();
    let wiring = Wiring { rails: Some(rails), pins, ..Wiring::default() };
    let firmware = parse_elf(THERMOSTAT, EM_ARM).unwrap();
    let blueprint = crate::blueprint::blueprint(&chip, "PY32F030K28T6").unwrap();
    let part = blueprint.build("U1", wiring, &firmware, &mut sim).unwrap();
    let die = part.handle::<Die>().unwrap();
    die.set_temperature(&mut sim, 30.0);
    die.temperature().set(&mut sim, Time::from_ms(10), 85.0);
    sim.run_until(Time::from_ms(10)).unwrap();
    assert_eq!(sim.nets().level(pa0), Level::Low);
    sim.run_until(Time::from_ms(11)).unwrap();
    assert_eq!(sim.nets().level(pa0), Level::High);
}

// ---- calibration ----

/// RM section 14.3.2: ADCAL starts a calibration and "is cleared by hardware
/// when calibration is complete". Section 14.10.10: CALON shows it, and CALFAIL
/// stays clear if it succeeds.
#[test]
fn a_calibration_clears_adcal_when_it_is_done() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.set(reg::CCSR, CALSEL | 0b01 << 12).set(reg::CR, ADCAL);
    assert_eq!(b.read(reg::CR), ADCAL);
    assert_eq!(b.read(reg::CCSR), CALON | CALSEL | 0b01 << 12);
    b.wait(1000);
    assert_eq!(b.read(reg::CR), 0);
    assert_eq!(b.read(reg::CCSR), CALSEL | 0b01 << 12);
    b.start();
    assert_eq!(b.result(), code(1.0));
}

/// `HAL_ADC_Calibration_Start` of Puya's HAL 1.5.0 reads two factors that a
/// calibration found, writes both back and sets CALSET. The manual has none of
/// the registers. The model's ADC has no offset, so its factors are 0.
#[test]
fn the_factors_of_a_calibration_can_be_set() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    assert!(b.unreadable(reg::FOUND[0]).contains("before a calibration"));
    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.set(reg::CR, ADCAL).wait(1000);
    for (found, factor) in std::iter::zip(reg::FOUND, reg::FACTORS) {
        assert_eq!(b.read(found), 0);
        b.set(factor, 0);
    }
    b.set(reg::CCSR, CALSET);
    assert_eq!(b.read(reg::CCSR), CALSET);
    b.start();
    assert_eq!(b.result(), code(1.0));

    assert!(bench().refused(reg::FACTORS[0], 1).contains("a calibration factor other than"));
    assert!(bench().refused(reg::CCSR, CALSET).contains("without calibration factors"));
}

/// RM section 14.3.2: a calibration "can only be started when the ADC is not
/// enabled (ADEN = 0), and only the system clock can be selected". Section
/// 14.3.3: ADEN cannot be set during it, nor "during 4 ADC clocks after".
#[test]
fn a_calibration_needs_the_adc_off_and_on_pclk() {
    let mut b = bench();
    assert!(b.set(reg::CR, ADEN).refused(reg::CR, ADCAL).contains("ADCAL with ADEN set"));
    let mut b = bench();
    assert!(b.set(reg::CFGR2, 1 << 31).refused(reg::CR, ADCAL).contains("on the HSI"));
    let mut b = bench();
    assert!(b.set(reg::CR, ADCAL).refused(reg::CR, ADEN).contains("in a calibration"));
    let mut b = bench();
    b.set(reg::CR, ADCAL);
    while b.read(reg::CR) & ADCAL != 0 {
        b.wait(1);
    }
    assert!(b.wait(3).refused(reg::CR, ADEN).contains("4 ADC clock cycles after"));
}

// ---- what is ruled out ----

/// RM section 14.10: "Software is allowed to write these bits only when
/// ADSTART = 0", and RESSEL and CKMODE only with ADEN clear.
#[test]
fn the_settings_are_locked_during_conversions() {
    let settings = [
        (reg::IER, EOC),
        (reg::CFGR1, CONT | OVRMOD),
        (reg::CFGR2, 1 << 28),
        (reg::SMPR, 1),
        (reg::TR, 0),
        (reg::CHSELR, 1 << 2),
        (reg::CCR, VREFEN),
    ];
    for (offset, value) in settings {
        let mut b = with_inputs(&[("PA1", 1.0)]);
        b.set(reg::CFGR1, CONT).start();
        let text = b.refused(offset, value);
        assert!(text.contains("undefined"), "{offset:#x}: {text}");
    }
    for (offset, value) in [(reg::CFGR1, 1 << 3), (reg::CFGR2, 1 << 28)] {
        let mut b = bench();
        let text = b.set(reg::CR, ADEN).refused(offset, value);
        assert!(text.contains("ADEN"), "{offset:#x}: {text}");
    }
}

/// AN1065 section 4.1: the channels have to be set before ADEN, the ADC has to
/// be off to go from continuous to other conversions, channel 0 alone needs
/// SCANDIR with CONT or DISCEN, and a single conversion clears ADEN.
#[test]
fn what_the_application_note_says_fails_is_a_fault() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    assert!(b.set(reg::CR, ADEN).refused(reg::CHSELR, 1).contains("channels with ADEN set"));

    let mut b = bench();
    let text = b.set(reg::CFGR1, CONT).set(reg::CR, ADEN).refused(reg::CFGR1, 0);
    assert!(text.contains("clearing CONT"), "{text}");

    for mode in [CONT, DISCEN] {
        let mut b = with_inputs(&[("PA0", 1.0)]);
        b.set(reg::CFGR1, mode).set(reg::CR, ADEN).wait(8);
        assert!(b.refused(reg::CR, ADSTART).contains("channel 0 alone"));
        let mut b = with_inputs(&[("PA0", 1.0)]);
        b.set(reg::CFGR1, mode | SCANDIR).start();
        assert_eq!(b.result(), code(1.0));
    }

    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.start();
    b.result();
    assert!(b.refused(reg::CR, ADSTART).contains("ADSTART with ADEN clear"));
}

/// RM sections 14.3.5, 14.4 and 14.10.
#[test]
fn what_makes_no_sense_or_has_no_model_is_a_fault() {
    let cases: [(u32, u32, &str); 10] = [
        (reg::CR, ADSTP, "ADSTP with ADSTART clear"),
        (reg::CFGR1, CONT | DISCEN, "CONT together with DISCEN"),
        (reg::CFGR1, EXTEN_RISING | EXTSEL_TIM1_CC4, "TIM1_CC4 as the hardware trigger"),
        (reg::CFGR1, EXTEN_RISING | 0b010 << 6, "a reserved hardware trigger"),
        (reg::CFGR1, AWDEN | 10 << 26, "a reserved channel"),
        (reg::CFGR1, 1 << 9, "a reserved bit"),
        (reg::CFGR2, 0b0111 << 28, "a reserved CKMODE"),
        (reg::CHSELR, 1 << 10, "a reserved bit"),
        (reg::ISR, 1, "a reserved bit"),
        (reg::CR, ADEN | ADSTART, "ADSTART with ADEN clear"),
    ];
    for (offset, value, why) in cases {
        let text = bench().refused(offset, value);
        assert!(text.contains(why), "{offset:#x}, {value:#x}: {text}");
    }
    let mut b = bench();
    assert!(b.set(reg::CR, ADEN).wait(8).refused(reg::CR, ADSTART).contains("no channel"));
    let mut b = Bench::new(ADC);
    assert!(b.unreadable(reg::ISR).contains("clock disabled"));
    let mut b = bench();
    assert!(b.mcu.read(ADC + reg::ISR, Size::Half).is_err());
}

/// RM section 14.10.3: ADEN and ADSTART are "RS" bits, which software only
/// sets. AN1065 section 4.1: software cannot turn the ADC off.
#[test]
fn writing_0_to_aden_does_not_disable_the_adc() {
    let mut b = bench();
    b.set(reg::CR, ADEN).set(reg::CR, 0);
    assert_eq!(b.read(reg::CR), ADEN);
}

/// RCC cannot take the ADC's clock away while it is on, and can afterwards.
#[test]
fn the_clock_stays_on_while_the_adc_is_enabled() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.set(reg::CR, ADEN);
    assert!(b.mcu.write(RCC_APBENR2, Size::Word, 0).is_err());
    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.start();
    b.result();
    b.mcu.write(RCC_APBENR2, Size::Word, 0).unwrap();
}
