//! Tests of the PVD and the supply monitors in Stop mode: RM0456 rev 7 sections
//! 10.6.2 and 10.6.3 and table 110.

use super::*;
use crate::pwr::u5::reg::{SVMCR, SVMSR};

/// PVD_PVM, table 186.
const PVD_PVM_IRQ: u32 = 1 << 1;
/// Table 189.
const LINE: u32 = 1 << 16;
/// PVDE, with PVDLS for VPVD4, 2.62 V falling, and PVDO.
const PVD_4: u32 = 4 << 5 | 1 << 4;
const PVDO: u32 = 1 << 4;

/// The bench at 3.3 V with the PVD on, and its rising edge under EXTI.
fn watching() -> Bench {
    let mut b = bench();
    b.mcu.volts_set(3.3);
    b.after(Time::from_us(1)).set(PWR + SVMCR, PVD_4);
    b.modify(EXTI, 0, LINE).modify(EXTI_IMR1, 0, LINE).set(ISER, EXTI0_IRQ | PVD_PVM_IRQ);
    b
}

/// "The PVD can remain active in Stop 0, Stop 1, and Stop 2 modes, and the PVM
/// interrupt can wake up from Stop mode."
#[test]
fn the_pvd_wakes_the_chip_from_stop_0_to_stop_2() {
    for lpms in 0..3 {
        let mut b = watching();
        b.stop(lpms).mcu.volts_set(2.7);
        b.after(Time::from_ms(1));
        assert!(b.stopped(), "Stop {lpms}");
        b.mcu.volts_set(2.6);
        b.after(Time::from_ms(1));
        assert!(!b.stopped(), "Stop {lpms}");
        assert_eq!(b.read(EXTI_RPR1) & LINE, LINE);
        assert_eq!(b.read(PWR + SVMSR) & PVDO, PVDO);
    }
}

/// "The PVD is not functional in Stop 3 mode." PWR_S3WU is the only wake-up
/// there.
#[test]
fn the_pvd_does_not_work_in_stop_3() {
    for (volts, expected) in [
        (3.3, Ok(Stop::Deadline)),
        (
            2.6,
            refusal_of(
                "PWR",
                "a supply that crossed the threshold of its monitor in Stop 3 mode, after which \
                 RM0456 does not say what EXTI sees",
            ),
        ),
    ] {
        let mut b = watching();
        b.set(PWR + pwr::WUCR1, 1).set(ISER2, S3WU_IRQ).stop(3).mcu.volts_set(2.6);
        b.after(Time::from_ms(1));
        assert!(b.stopped());
        b.mcu.volts_set(volts);
        b.after(Time::from_ms(1));
        assert!(b.stopped());
        b.mcu.drive(b.pa0, Drive::High);
        assert_eq!(b.run(Time::from_ms(1)), expected, "{volts} V");
    }
}
