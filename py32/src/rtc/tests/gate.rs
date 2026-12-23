//! What the RTC does without its bus clock, once RCC_APBENR1 has stopped it. RM
//! section 24.3.3: "The RTC core and the APB clock are completely independent."

use super::*;

/// RTCAPBEN clear.
const PWR_ALONE: u32 = 1 << 28;

/// The RTC counts on, and RTC_CNT reads right once RSF was cleared and set
/// again. RM section 24.4.2, RSF: "This bit must be cleared to '0' by software
/// after an APB reset, or after the APB clock is stopped."
#[test]
fn the_rtc_counts_on_without_the_bus_clock() {
    let mut b = counting(1000, 5);
    assert_eq!(b.clocks(RCC_APBENR1, PWR_ALONE, edge(20)), Ok(()));
    assert_eq!(b.clocks(RCC_APBENR1, CLOCKS, edge(60) + 5), Ok(()));
    b.set(reg::CRL, 0);
    assert_eq!(b.at(edge(61) - 1).read(reg::CRL) & RSF, 0);
    assert_eq!(b.at(edge(61)).read(reg::CRL) & RSF, RSF);
    assert_eq!(b.count(), 1000 + (61 - 14) / 4);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// Without that, the read "may be corrupted" (RM section 24.3.3), whatever RCC
/// does to PCLK before it.
#[test]
fn a_read_right_after_the_bus_clock_is_back_is_a_finding() {
    for ppre in [0, 0b100 << 12] {
        let mut b = counting(1000, 5);
        assert_eq!(b.clocks(RCC_APBENR1, PWR_ALONE, edge(20)), Ok(()));
        assert_eq!(b.clocks(RCC_APBENR1, CLOCKS, edge(60) + 5), Ok(()));
        b.mcu.write(0x4002_1008, Size::Word, ppre).unwrap(); // RCC_CFGR
        assert_eq!(b.at(edge(64)).read(reg::CRL) & RSF, RSF, "it was not cleared");
        let text = b.unreadable(reg::CNTL);
        assert!(text.contains("before RSF was cleared and set again"), "{text}");
    }
}

/// What the manual does not say: whether an interrupt is requested without the
/// bus clock, and what becomes of a write.
#[test]
fn rcc_refuses_to_stop_the_bus_clock_with_an_interrupt_or_a_write_to_come() {
    let mut b = counting(1000, 5);
    b.at(edge(20)).set(reg::CRH, ALRF);
    let text = b.clocks(RCC_APBENR1, PWR_ALONE, edge(20)).unwrap_err();
    assert!(text.contains("an interrupt enabled in RTC_CRH"), "{text}");

    let mut b = counting(1000, 5);
    b.at(edge(20));
    for crl in [CNF, 0] {
        b.set(reg::CRL, crl);
        let now = b.mcu.cycles();
        let text = b.clocks(RCC_APBENR1, PWR_ALONE, now).unwrap_err();
        assert!(text.contains("CNF set or RTOFF clear"), "{text}");
    }
    assert_eq!(b.clocks(RCC_APBENR1, PWR_ALONE, edge(24) + 1), Ok(()));
}
