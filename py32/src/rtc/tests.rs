//! RTC tests against the PY32F030 Reference Manual V1.6 ("RM"), on
//! [`crate::testing`]'s bench.
//!
//! The LSI starts at cycle [`START`] and clocks the RTC from then, so [`edge`]
//! gives the cycle of each of RTCCLK's edges, 244.14 apart, and the RTC counts
//! from edge 0.

use microsim_core::peripheral::Reset;
use microsim_core::sim::net::{Level, NetId};

use super::*;
use crate::testing::{Bench, HSE_PADS, RCC_APBENR1, RCC_CSR, add_crystal, lsi_edge};

const RTC: u32 = 0x4000_2800;
const PWR_CR1: u32 = 0x4000_7000;
const RCC_CR: u32 = 0x4002_1000;
const RCC_ECSCR: u32 = 0x4002_1010;
const HSEON: u32 = 1 << 16;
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
/// RTC_PRL + 1 cycles of RTCCLK. Section 24.4.5: "At each TR_CLK cycle, the
/// value of the RTC_PRL register is reloaded into the RTC prescaler counter."
// Figure 24-2 has RTC_CNT step a cycle after RTC_DIV is reloaded, not with it.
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
        (reg::RTCCR, CCO | ASOE, "RTC_OUT with both CCO and ASOE set"),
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

/// CAL keeps that many of 2²⁰ cycles of RTCCLK from the RTC.
///
/// RM section 24.4.11: "This value shows the negligible number of clock pulses
/// per 2²⁰ clock pulses, which allows the RTC to calibrate to slow down the
/// clock in steps of 1000000/2²⁰ PPM."
#[test]
fn cal_slows_the_rtc_down() {
    let mut b = bench();
    b.at(edge(10)).configure(&[(reg::PRLH, 0), (reg::PRLL, 255), (reg::CNTL, 0)]);
    b.at(edge(14)).set(reg::RTCCR, 127);
    assert_eq!(b.read(reg::RTCCR), 127);
    // 2²⁰ - 127 edges are 4095 steps of 256 and 129 edges more.
    b.at(edge(14 + (1 << 20)));
    assert_eq!((b.count(), b.divider()), (4095, 255 - 129));
    // 4 * (2²⁰ - 127) edges are 16382 steps and 4 edges.
    b.at(edge(14 + 4 * (1 << 20)));
    assert_eq!((b.count(), b.divider()), (16_382, 255 - 4));
    // From here on at full speed again.
    b.set(reg::RTCCR, 0);
    b.at(edge(14 + 4 * (1 << 20) + 2560));
    assert_eq!((b.count(), b.divider()), (16_392, 255 - 4));
}

/// The calibrated edges and RTCCLK's belong to each other.
///
/// RM section 24.4.11, as above.
#[test]
fn each_calibrated_edge_is_one_of_rtcclks() {
    for cal in [0, 1, 64, 127] {
        let calibration = Calibration { cal, from: 1000, edges: 900 };
        for k in (900..200_000).chain(1 << 40..(1 << 40) + 20_000) {
            let edge = calibration.edge(k);
            assert_eq!(calibration.calibrated(edge), k, "CAL {cal}");
            assert!(k == 900 || calibration.calibrated(edge - 1) == k - 1, "CAL {cal}");
        }
    }
}

/// Put RTC_OUT on PA4.
///
/// DS table 3-3: RTC_OUT is AF15 of PA4.
fn output(b: &mut Bench) -> NetId {
    b.or(0x4002_1034, 1); // RCC_IOPENR
    let moder = b.mcu.read(0x5000_0000, Size::Word).unwrap();
    b.mcu.write(0x5000_0000, Size::Word, moder & !(0b11 << 8) | 0b10 << 8).unwrap();
    b.or(0x5000_0020, 0xF << 16);
    b.mcu.pin("PA4").unwrap()
}

/// The changes of `net` after the cycle `start`, in cycles.
fn changes(b: &Bench, net: NetId, start: u64) -> Vec<(u64, Level)> {
    let history = b.mcu.nets().history(net);
    let changes = history.iter().map(|&(time, level)| (time.as_ps() / 125_000, level));
    changes.filter(|&(cycle, _)| cycle > start).collect()
}

/// With CCO, RTC_OUT has RTCCLK divided by 64, which the calibration does not
/// change.
///
/// RM section 24.3.6: "For measurement purposes, the RTC clock divided by 64
/// can be output on the IO pin (PA4)." Figure 24-4: DIV64 comes before "Clock
/// calibration".
#[test]
fn cco_puts_rtcclk_divided_by_64_on_rtc_out() {
    let mut b = bench();
    let pin = output(&mut b);
    b.at(edge(40)).set(reg::RTCCR, CCO | 127);
    b.at(edge(20_000));
    let expected: Vec<_> = (2..=625)
        .map(|n| (edge(32 * n), if n % 2 == 1 { Level::High } else { Level::Low }))
        .collect();
    assert_eq!(changes(&b, pin, edge(41)), expected);
}

/// With ASOE, RTC_OUT has a pulse of one cycle of RTCCLK for each second with
/// ASOS, and for the alarm without.
///
/// RM section 24.4.11, ASOS and ASOE. Figure 24-2 has both pulses last
/// "1RTCCLK", until RTC_CNT steps.
#[test]
fn asoe_puts_the_pulse_of_the_second_or_the_alarm_on_rtc_out() {
    for (asos, pulses) in [(ASOS, vec![17, 21, 25, 29]), (0, vec![25])] {
        let mut b = counting(0, 2);
        let pin = output(&mut b);
        b.at(edge(14)).set(reg::RTCCR, ASOE | asos);
        b.at(edge(31));
        let expected: Vec<_> = pulses
            .into_iter()
            .flat_map(|k| [(edge(k), Level::High), (edge(k + 1), Level::Low)])
            .collect();
        assert_eq!(changes(&b, pin, edge(15)), expected);
    }
}

/// The RTC counts the HSE divided by 128, and RCC does not let the HSE stop
/// under it.
///
/// RM section 8.6.18, RTCSEL: "11: HSE divided by 128".
#[test]
fn the_rtc_counts_the_hse_divided_by_128() {
    let mut b = Bench::new(RTC).enable(RCC_APBENR1, CLOCKS).enable(PWR_CR1, DBP);
    let ends = HSE_PADS.map(|pad| b.mcu.pin(pad).unwrap());
    let ground = b.mcu.rails.gnd;
    add_crystal(&mut b.mcu.sim, ends, ground, 16_000_000, Some(Time::from_us(100)));
    b.or(0x4002_1034, 1 << 5).or(RCC_ECSCR, 0b11 << 2).or(RCC_CR, HSEON);
    b.or(RCC_BDCR, 1 << 15 | 0b11 << 8);
    // The first edge comes as the HSE is ready, and the others 128 cycles of 16
    // MHz apart, which are 64 of HCLK.
    let first = 800;
    let edge = |k: u64| first + 64 * k;
    b.at(edge(10));
    assert_eq!(b.divider(), 0x8000 - 10);
    b.at(edge(11) - 1);
    assert_eq!(b.divider(), 0x8000 - 10);
    b.at(edge(0x8001));
    assert_eq!((b.divider(), b.count(), b.flags()), (0x8000, 1, SECF));
    let cr = b.mcu.read(RCC_CR, Size::Word).unwrap();
    let text = b.mcu.write(RCC_CR, Size::Word, cr & !HSEON).unwrap_err().to_string();
    assert!(text.contains("clearing HSEON while the HSE clocks the RTC"), "{text}");
    let text = b.mcu.reset(Reset::Software).unwrap_err().to_string();
    assert!(text.contains("a system reset, which stops the HSE"), "{text}");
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
