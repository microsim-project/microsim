//! What the tests of the peripherals with triggers share.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;

use crate::rcc::u5::tests::pass;
use crate::stm32u545::Standalone;

/// Have the RTC, on the LSI, trigger with its wakeup timer 2.5 ms from now, and
/// with alarm A at each second.
///
/// RM0456 rev 7 section 63.6 and 11.8.49: a reload value of 4 at
/// RTCCLK / 16, and an alarm that all of its fields' masks have for each
/// second.
pub fn rtc_start(mcu: &mut Standalone) {
    const RTC: u32 = 0x4600_7800;
    const RCC: u32 = 0x4602_0C00;
    let mut set = |addr, bits| {
        let old = mcu.read(addr, Size::Word).unwrap();
        mcu.write(addr, Size::Word, old | bits).unwrap();
    };
    // PWREN, RTCAPBEN and PWR_DBPR's DBP, then RCC_BDCR's LSION.
    set(RCC + 0x94, 1 << 2);
    set(RCC + 0xA8, 1 << 21);
    set(0x4602_0828, 1);
    set(RCC + 0xF0, 1 << 26);
    pass(mcu, Time::from_us(500));
    // RTCEN, with RTCSEL for the LSI.
    mcu.write(RCC + 0xF0, Size::Word, 1 << 26 | 1 << 15 | 0b10 << 8).unwrap();
    let mut write = |values: &[(u32, u32)]| {
        for &(offset, value) in values {
            mcu.write(RTC + offset, Size::Word, value).unwrap();
        }
        pass(mcu, Time::from_us(100));
    };
    // RTC_WPR's keys, and INIT in RTC_ICSR for a date in RTC_DR.
    write(&[(0x24, 0xCA), (0x24, 0x53), (0x0C, 1 << 7)]);
    write(&[(0x04, 0x2101), (0x0C, 0)]);
    // RTC_ALRMAR and RTC_WUTR, and WUTE and ALRAE in RTC_CR.
    write(&[(0x40, 0x8080_8080), (0x14, 4), (0x18, 1 << 10 | 1 << 8)]);
}
