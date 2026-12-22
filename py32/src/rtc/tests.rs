//! RTC tests against the PY32F030 Reference Manual V1.6 ("RM"), on
//! [`crate::testing`]'s bench.
//!
//! The LSI starts at cycle [`START`] and clocks the RTC from then, so [`edge`]
//! gives the cycle of each of RTCCLK's edges, 244.14 apart, and the RTC counts
//! from edge 0.

use super::*;
use crate::testing::{Bench, RCC_APBENR1, RCC_CSR, lsi_edge};

const RTC: u32 = 0x4000_2800;
const PWR_CR1: u32 = 0x4000_7000;
const RCC_BDCR: u32 = 0x4002_105C;
/// RTCEN, with the LSI in RTCSEL. RM section 8.6.18.
const RTC_ON_LSI: u32 = 1 << 15 | 0b10 << 8;
const BDRST: u32 = 1 << 16;
const DBP: u32 = 1 << 8;
/// The clocks of the RTC and PWR. RM section 8.6.15.
const CLOCKS: u32 = 1 << 10 | 1 << 28;
/// The RTC's interrupt. RM section 12.1.3.
const IRQ: u32 = 2;

const START: u64 = 100;

fn edge(k: u64) -> u64 {
    lsi_edge(START, k)
}

/// The RTC on the LSI, with DBP set.
fn bench() -> Bench {
    let mut b = Bench::new(RTC).enable(RCC_APBENR1, CLOCKS).enable(PWR_CR1, DBP);
    b.at(START).or(RCC_CSR, 1).or(RCC_BDCR, RTC_ON_LSI);
    b
}

impl Bench {
    /// Write registers with CNF set, and clear it.
    #[track_caller]
    fn configure(&mut self, values: &[(u32, u32)]) -> &mut Self {
        self.set(reg::CRL, CNF | FLAGS | RSF);
        for &(offset, value) in values {
            self.set(offset, value);
        }
        self.set(reg::CRL, FLAGS | RSF)
    }

    fn count(&mut self) -> u32 {
        self.read(reg::CNTH) << 16 | self.read(reg::CNTL)
    }

    fn divider(&mut self) -> u32 {
        self.read(reg::DIVH) << 16 | self.read(reg::DIVL)
    }

    fn flags(&mut self) -> u32 {
        self.read(reg::CRL) & FLAGS
    }
}

/// The RTC with RTC_PRL at 3, RTC_CNT at `count` and RTC_ALR at `alarm` from
/// edge 14: CNF is cleared at edge 10.
fn counting(count: u32, alarm: u32) -> Bench {
    let mut b = bench();
    b.at(edge(10)).configure(&[
        (reg::PRLH, 0),
        (reg::PRLL, 3),
        (reg::CNTH, count >> 16),
        (reg::CNTL, count & 0xFFFF),
        (reg::ALRH, alarm >> 16),
        (reg::ALRL, alarm & 0xFFFF),
    ]);
    b
}

/// RM sections 24.4.1 to 24.4.11: the reset values.
#[test]
fn registers_reset_to_the_manuals_values() {
    let mut b = Bench::new(RTC).enable(RCC_APBENR1, CLOCKS);
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "RTC_{}", register.name);
    }
}

/// RM section 24.3.1: "The system time is accumulated in TR_CLK cycles", of
/// RTC_PRL + 1 cycles of RTCCLK. Figure 24-2: with 3 in RTC_PRL, RTC_DIV counts
/// 2, 1, 0, 3, and RTC_CNT steps with the 3.
#[test]
fn the_counter_steps_every_prl_plus_one_edges() {
    let mut b = counting(0, 100);
    for (k, divider, count) in
        [(14, 3, 0), (15, 2, 0), (16, 1, 0), (17, 0, 0), (18, 3, 1), (21, 0, 1), (22, 3, 2)]
    {
        b.at(edge(k));
        assert_eq!((b.divider(), b.count()), (divider, count), "edge {k}");
    }
    b.at(edge(14 + 4 * 70_000) - 1);
    assert_eq!(b.count(), 69_999);
    b.at(edge(14 + 4 * 70_000));
    assert_eq!(b.count(), 70_000);
}

/// RM sections 24.4.4 and 24.4.6: RTC_PRL and RTC_DIV are 0x8000 after reset,
/// and RTC_CNT is 0. The RTC counts as soon as RTCCLK runs.
#[test]
fn the_rtc_counts_with_its_reset_values() {
    let mut b = bench();
    b.at(edge(0));
    assert_eq!((b.divider(), b.count()), (0x8000, 0));
    b.at(edge(0x8000));
    assert_eq!((b.divider(), b.count(), b.flags()), (0, 0, SECF));
    b.at(edge(0x8001));
    assert_eq!((b.divider(), b.count()), (0x8000, 1));
}

/// RM section 24.3.5: "On every RTC clock cycle, before changing the RTC
/// counter, the hardware sets the RTC seconds flag". Section 24.4.2: SECF "can
/// only be cleared by software, writing '1' has no effect".
#[test]
fn secf_rises_a_cycle_before_the_counter_steps() {
    let mut b = counting(0, 100);
    b.at(edge(17) - 1);
    assert_eq!(b.flags(), 0);
    b.at(edge(17));
    assert_eq!((b.flags(), b.count()), (SECF, 0));
    b.set(reg::CRL, FLAGS | RSF);
    assert_eq!(b.flags(), SECF);
    b.set(reg::CRL, !SECF & (FLAGS | RSF));
    assert_eq!(b.flags(), 0);
    b.at(edge(21));
    assert_eq!(b.flags(), SECF);
}

/// RM section 24.4.2: writing 0 clears SECF. Puya's HAL writes its complement,
/// with ones to the reserved bits, which sets CNF too.
#[test]
fn writing_a_flags_complement_clears_it() {
    let mut b = counting(0, 100);
    b.at(edge(17)).set(reg::CRL, !SECF);
    assert_eq!(b.read(reg::CRL), RTOFF | CNF | RSF);
}

/// RM section 24.3.5: ALRF is "set in the RTC clock cycle before the value of
/// the counter reaches the value of the alarm register plus 1".
#[test]
fn alrf_rises_a_cycle_before_the_counter_passes_the_alarm() {
    let mut b = counting(5, 7);
    b.at(edge(14 + 3 * 4 - 1) - 1);
    assert_eq!((b.flags(), b.count()), (SECF, 7));
    b.at(edge(14 + 3 * 4 - 1));
    assert_eq!((b.flags(), b.count()), (SECF | ALRF, 7));
}

/// RM section 24.3.5: "On the last RTC clock cycle before the counter reaches
/// 0x0000, the RTC overflow flag (OWF) is set."
#[test]
fn owf_rises_a_cycle_before_the_counter_wraps() {
    let mut b = counting(0xFFFF_FFFE, 7);
    b.at(edge(21) - 1);
    assert_eq!((b.flags(), b.count()), (SECF, 0xFFFF_FFFF));
    b.at(edge(21));
    assert_eq!((b.flags(), b.count()), (SECF | OWF, 0xFFFF_FFFF));
    b.at(edge(22));
    assert_eq!(b.count(), 0);
}

/// RM section 24.4.1: SECIE, ALRIE and OWIE each let their flag request the
/// interrupt, from the cycle after it rises.
#[test]
fn each_flag_requests_the_interrupt_with_its_enable() {
    for (flag, at) in [(SECF, 17), (ALRF, 21), (OWF, 21)] {
        let mut b = counting(0xFFFF_FFFE, 0xFFFF_FFFF);
        b.at(edge(15)).set(reg::CRH, flag);
        assert_eq!(b.read(reg::CRH), flag);
        assert!(!b.at(edge(at)).requests(IRQ), "{flag}");
        assert!(b.at(edge(at) + 1).requests(IRQ), "{flag}");
        b.set(reg::CRL, FLAGS & !flag | RSF);
        assert!(!b.at(edge(at) + 2).requests(IRQ), "{flag}");
    }
}

/// RM section 24.3.4: "The write operation is performed only when the CNF bit
/// is cleared, and at least 3 RTC_CLK cycles are required to complete the write
/// operation", and RTOFF is 0 until then.
#[test]
fn clearing_cnf_writes_the_registers_after_three_cycles() {
    let mut b = bench();
    b.at(edge(10) + 5).set(reg::CRL, CNF);
    assert_eq!(b.read(reg::CRL) & (CNF | RTOFF), CNF | RTOFF);
    b.set(reg::CNTH, 1).set(reg::CNTL, 2);
    assert_eq!((b.count(), b.divider()), (0, 0x8000 - 10));
    b.set(reg::CRL, 0);
    assert_eq!(b.read(reg::CRL) & (CNF | RTOFF), 0);
    b.at(edge(14) - 1);
    assert_eq!((b.read(reg::CRL) & RTOFF, b.count()), (0, 0));
    b.at(edge(14));
    assert_eq!((b.read(reg::CRL) & RTOFF, b.count()), (RTOFF, 0x0001_0002));
}

/// RM section 24.4.5: RTC_DIV is reloaded "when the value of the RTC_PRL or
/// RTC_CNT register changes", so a new alarm leaves it. Section 24.4.7: a write
/// of one half of RTC_CNT is loaded "into the corresponding programmable
/// counter".
#[test]
fn rtc_div_reloads_with_a_new_prescaler_or_count_but_not_alarm() {
    let mut b = bench();
    b.at(edge(10)).configure(&[(reg::ALRL, 5)]);
    b.at(edge(14));
    assert_eq!((b.divider(), b.read(reg::ALRL)), (0x8000 - 14, 5));
    b.configure(&[(reg::CNTH, 7)]);
    b.at(edge(18));
    assert_eq!((b.divider(), b.count()), (0x8000, 0x0007_0000));
    b.at(edge(20)).configure(&[(reg::PRLL, 0x1234)]);
    b.at(edge(24));
    assert_eq!((b.divider(), b.count()), (0x1234, 0x0007_0000));
}

/// RM section 24.4.2, CNF: only with it can RTC_CNT, RTC_ALR and RTC_PRL be
/// written. Section 24.3.1: "the RTC register can be written only after the
/// software sets the DBP".
#[test]
fn registers_ignore_writes_without_cnf_or_dbp() {
    let mut b = bench();
    b.at(edge(1)).set(reg::CNTL, 5).set(reg::ALRL, 5).set(reg::PRLL, 5);
    b.set(reg::CRL, CNF).set(reg::CRL, 0).at(edge(5));
    assert_eq!((b.count(), b.read(reg::ALRL), b.read(reg::PRLL)), (0, 0xFFFF, 0x8000));
    b.mcu.write(PWR_CR1, Size::Word, 0x0003_0000).unwrap();
    b.set(reg::CRH, 1).set(reg::CRL, CNF);
    assert_eq!((b.read(reg::CRH), b.read(reg::CRL) & CNF), (0, 0));
}

/// RM section 24.3.4: "A new value can be written to the RTC register only when
/// the RTOFF status bit is 1."
#[test]
fn a_write_before_rtoff_is_a_finding() {
    let mut b = counting(0, 100);
    let text = b.refused(reg::CRH, 1);
    assert!(text.contains("the RTC, written with RTC_CRL's RTOFF clear"), "{text}");
}

/// RM section 24.4.2, RSF: "When the RTC_CNT register and the RTC_DIV register
/// are updated, the hardware sets this bit to '1', and the software clears this
/// bit."
#[test]
fn rsf_is_set_at_the_next_edge_after_it_is_cleared() {
    let mut b = bench();
    assert_eq!(b.read(reg::CRL) & RSF, 0);
    b.at(edge(0));
    assert_eq!(b.read(reg::CRL) & RSF, RSF);
    b.at(edge(3) + 1).set(reg::CRL, 0);
    b.at(edge(4) - 1);
    assert_eq!(b.read(reg::CRL) & RSF, 0);
    b.at(edge(4));
    assert_eq!(b.read(reg::CRL) & RSF, RSF);
}

/// RM section 24.3.2: a system reset has "no effect" on the RTC, which counts
/// on. Section 24.3.3: after one, software "must wait for the RSF bit" before
/// it reads the counter.
#[test]
fn a_system_reset_leaves_the_rtc_counting() {
    let mut b = counting(1000, 5);
    b.at(edge(20)).set(reg::CRH, ALRF);
    b.system_reset();
    b.or(RCC_APBENR1, CLOCKS);
    assert_eq!((b.read(reg::CRH), b.read(reg::PRLL), b.read(reg::ALRL)), (ALRF, 3, 5));
    b.set(reg::CRL, 0);
    let now = b.mcu.cycles();
    let text = b.unreadable(reg::CNTL);
    assert!(text.contains("before RSF was cleared and set again"), "{text}");

    // Again, without the finding.
    let mut b = counting(1000, 5);
    b.at(edge(20)).set(reg::CRH, ALRF);
    b.system_reset();
    b.or(RCC_APBENR1, CLOCKS);
    b.set(reg::CRL, 0);
    b.at(now + 250);
    assert_eq!(b.read(reg::CRL) & RSF, RSF);
    let edges = (0..).take_while(|&k| edge(k) <= now + 250).last().unwrap();
    assert_eq!(u64::from(b.count()), 1000 + (edges - 14) / 4);
}

/// RM section 24.3.2: "software reset of RTC (RCC_BDCR.16)".
#[test]
fn bdrst_resets_the_rtc() {
    let mut b = counting(1000, 5);
    b.at(edge(20)).set(reg::CRH, ALRF);
    b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
    let text = b.unreadable(reg::CRH);
    assert!(text.contains("BDRST holds it in reset"), "{text}");
    b.mcu.write(RCC_BDCR, Size::Word, 0).unwrap();
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "RTC_{}", register.name);
    }
    b.at(edge(30) + 5);
    assert_eq!(b.divider(), 0x8000, "RTCEN is clear");
    // The RTC counts from edge 31.
    b.or(RCC_BDCR, RTC_ON_LSI).at(edge(33));
    assert_eq!(b.divider(), 0x8000 - 2);
}

/// The edges of RTCCLK stay where they are when HCLK changes.
#[test]
fn a_change_of_hclk_leaves_rtcclk_as_it_is() {
    let mut b = counting(0, 100);
    b.at(edge(14)).set(reg::CRH, SECF);
    // HCLK at 4 MHz from cycle edge(14).
    b.or(crate::testing::RCC_CFGR, 0b1000 << 8);
    let flag = edge(14) + (edge(17) - edge(14)).div_ceil(2);
    b.at(flag - 1);
    assert_eq!(b.flags(), 0);
    b.at(flag + 1);
    assert_eq!((b.flags(), b.requests(IRQ)), (SECF, true));
}

/// RM section 24.2: "PCLK clock frequency is more than four times faster than
/// RTC clock frequency".
#[test]
fn a_pclk_too_slow_for_rtcclk_is_a_fault() {
    let mut b = bench();
    // HCLK is the LSI, once it runs.
    b.at(edge(1));
    b.or(crate::testing::RCC_CFGR, 3);
    let text = b.unreadable(reg::CRL);
    assert!(text.contains("PCLK not above four times RTCCLK"), "{text}");
}

/// What the model does not do is refused.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    b.at(edge(1));
    for (offset, value, what) in [
        (reg::CRH, 1 << 3, "a reserved bit of RTC_CRH"),
        (reg::PRLH, 1 << 4, "a reserved bit of RTC_PRL"),
        (reg::CNTL, 1 << 16, "a reserved bit of RTC_PRL, RTC_CNT"),
        (reg::RTCCR, 1 << 10, "a reserved bit of BKP_RTCCR"),
        (reg::RTCCR, 1, "the RTC's calibration"),
        (reg::RTCCR, 1 << 7, "its output RTC_OUT"),
        (reg::RTCCR, 1 << 8, "its output RTC_OUT"),
        (0x28, 0, "0x28"),
    ] {
        let text = b.refused(offset, value);
        assert!(text.contains(what), "{what}: {text}");
    }
    b.set(reg::CRL, CNF).set(reg::PRLL, 0);
    let text = b.refused(reg::CRL, 0);
    assert!(text.contains("an RTC_PRL of 0"), "{text}");
    let text = b.mcu.read(RTC, Size::Half).unwrap_err().to_string();
    assert!(text.contains("narrower than a word"), "{text}");

    let mut b = Bench::new(RTC).enable(RCC_APBENR1, CLOCKS).enable(PWR_CR1, DBP);
    let text = b.set(reg::CRL, CNF).refused(reg::CRL, 0);
    assert!(text.contains("without RTCCLK"), "{text}");
    let text = Bench::new(RTC).unreadable(reg::CRL);
    assert!(text.contains("the RTC with its clock disabled"), "{text}");
}

/// RCC keeps the RTC's bus clock while the RTC counts, as the model would go on
/// without it.
#[test]
fn rcc_refuses_to_stop_a_counting_rtc() {
    let mut b = bench();
    b.at(edge(1)).read(reg::CRL);
    let text = b.mcu.write(RCC_APBENR1, Size::Word, 0).unwrap_err().to_string();
    assert!(text.contains("stopping the clock of a peripheral that is running"), "{text}");
}
