//! The clocks and the supply of the USB.

use microsim_core::units::Frequency;

use super::*;
use crate::rcc::u5::reg::{CCIPR1, CR, ICSCR1, PLL1CFGR, PLL1DIVR, PLL2CFGR, PLL2DIVR};
use crate::rcc::u5::{MSIKON, PLL1ON, PLL2ON};

/// Section 71.4.3: the registers are on PCLK, so they work without USB_ker_ck.
/// RCC_APB2ENR has to have it.
#[test]
fn the_registers_need_pclk2_alone() {
    let mut b = Bench::new();
    b.modify(RCC + CR, HSI48ON, 0).pass(Time::from_us(1));
    b.set(reg::CNTR, 0).set(reg::SRAM, 5);
    assert_eq!((b.read(reg::CNTR), b.read(reg::SRAM)), (0, 5));
    b.modify(RCC + APB2ENR, USB_BIT, 0);
    for offset in [reg::CNTR, reg::SRAM] {
        let refused = b.mcu.read(USB + offset, Size::Word).unwrap_err().to_string();
        assert!(refused.contains("clock disabled in RCC_APB2ENR"), "{refused}");
    }
}

#[test]
fn attaching_without_a_clock_of_48_mhz_is_a_fault() {
    let mut b = Bench::new();
    b.set(reg::CNTR, 0).pass(Time::from_us(1));
    b.modify(RCC + CR, HSI48ON, 0).pass(Time::from_us(1));
    let refused = b.refused(reg::BCDR, DPPU_DPD);
    assert!(refused.contains("without USB_ker_ck"), "{refused}");
    // The MSIK, at 4 MHz after a reset.
    let mut b = Bench::new();
    b.set(reg::CNTR, 0).modify(RCC + CR, 0, 1 << 4).modify(RCC + CCIPR1, 0, 0b11 << 26);
    b.pass(Time::from_us(10));
    let refused = b.refused(reg::BCDR, DPPU_DPD);
    assert!(refused.contains("not at 48 MHz"), "{refused}");
}

/// Section 11.8.46: ICLKSEL selects the HSI48, PLL2's output Q, PLL1's, or the
/// MSIK.
#[test]
fn iclksel_selects_the_clock_of_the_usb() {
    // The HSI16 over PLLM 1, PLLN 12 and PLLQ 4, and output Q alone.
    const CFGR: u32 = 1 << 17 | 0b11 << 2 | 0b10;
    const DIVR: u32 = 1 << 24 | 3 << 16 | 1 << 9 | 11;
    for (select, on) in [(0b00, HSI48ON), (0b01, PLL2ON), (0b10, PLL1ON), (0b11, MSIKON)] {
        let mut b = Bench::new();
        b.modify(RCC + CR, HSI48ON, 0);
        for (cfgr, divr) in [(PLL1CFGR, PLL1DIVR), (PLL2CFGR, PLL2DIVR)] {
            b.modify(RCC + cfgr, 0, CFGR).modify(RCC + divr, u32::MAX, DIVR);
        }
        // MSIRGSEL, with the MSIK in range 0, at 48 MHz.
        b.modify(RCC + ICSCR1, 0xF << 24, 1 << 23);
        b.modify(RCC + CCIPR1, 0, select << 26).modify(RCC + CR, 0, on);
        b.pass(Time::from_us(100)).attach().host_reset();
        b.set(reg::DADDR, EF).chep_set(1, BULK | tx(NAK) | 1);
        assert_eq!(b.r#in(&mut Pipe::new(0, 1)), Err(Failure::Nak), "{select}");
        // It is that one alone.
        b.modify(RCC + CR, on, 0);
        let fault = b.try_pass(Time::from_ms(2)).unwrap_err();
        assert!(fault.contains("without USB_ker_ck"), "{select}: {fault}");
    }
}

/// USB 2.0 section 7.1.11 has a full-speed device within 0.25%. It hears the
/// host with more, which the CRS makes use of.
#[test]
fn an_answer_with_a_clock_more_than_a_quarter_of_a_percent_off_is_a_fault() {
    for (khz, answers) in [(47_870, false), (47_900, true), (48_100, true), (48_130, false)] {
        let hsi48 = Frequency::from_khz(khz);
        let mut b = Bench::of(config().param("fHSI48", hsi48).unwrap());
        b.attach().host_reset();
        b.set(reg::DADDR, EF).chep_set(1, BULK | tx(NAK) | 1);
        // It hears the starts of the frames.
        assert_eq!(b.read(reg::ISTR) & (SOF | ERR), 0, "{khz}");
        b.pass(Time::from_ms(2));
        assert_eq!(b.read(reg::ISTR) & (SOF | ERR), SOF, "{khz}");
        let answer = b.try_in(&mut Pipe::new(0, 1));
        assert_eq!(answer.is_ok(), answers, "{khz} {answer:?}");
        assert!(answers || answer.unwrap_err().contains("0.25%"));
    }
}

/// DS14216 rev 5 table 138, note 1: "USB functionality is ensured down to 2.7
/// V". VDDUSB is VDD here, as the chip has it on one net with it.
#[test]
fn the_usb_works_down_to_2_7_v() {
    for (mv, works) in [(2_710, true), (2_690, false)] {
        let mut b = Bench::new();
        b.set(reg::CNTR, 0).mcu.volts_set(Voltage::from_mv(mv));
        b.pass(Time::from_us(1));
        let attached = b.write(reg::BCDR, DPPU_DPD).map_err(|fault| fault.to_string());
        assert_eq!(attached.is_ok(), works, "{attached:?}");
        assert!(works || attached.unwrap_err().contains("VDDUSB below 2.7 V"));
    }
    let mut b = Bench::ready();
    b.chep_set(1, BULK | tx(NAK) | 1).mcu.volts_set(Voltage::from_mv(2_690));
    let fault = b.try_in(&mut Pipe::new(0, 1)).unwrap_err();
    assert!(fault.contains("VDDUSB below 2.7 V"), "{fault}");
}

/// DS14216 rev 5 table 10: "USB is functional in voltage scaling range 1, 2 and
/// 3."
#[test]
fn an_answer_in_range_4_is_a_fault() {
    let mut b = Bench::ready();
    b.chep_set(1, BULK | tx(NAK) | 1).modify(PWR + VOSR, 0b11 << 16, 0);
    let fault = b.try_in(&mut Pipe::new(0, 1)).unwrap_err();
    assert!(fault.contains("the USB in voltage range 4"), "{fault}");
}

/// Section 71.5.2: PCLK2 must "have a minimum frequency of 12 MHz to avoid data
/// overrun/underrun problems".
#[test]
fn an_answer_with_pclk2_below_12_mhz_is_a_fault() {
    let mut b = Bench::ready();
    b.chep_set(1, BULK | tx(NAK) | 1);
    // PPRE2 for a division by 2.
    b.modify(RCC + rcc::CFGR2, 0b111 << 8, 0b100 << 8);
    let fault = b.try_in(&mut Pipe::new(0, 1)).unwrap_err();
    assert!(fault.contains("PCLK2 below 12 MHz"), "{fault}");
}

/// Section 10.4.4: USV removes the isolation of VDDUSB.
#[test]
fn attaching_without_usv_is_a_fault() {
    let mut b = Bench::new();
    b.set(reg::CNTR, 0).modify(PWR + SVMCR, USV, 0).pass(Time::from_us(1));
    let refused = b.refused(reg::BCDR, DPPU_DPD);
    assert!(refused.contains("USV"), "{refused}");
}

/// PA11 and PA12 are analog after a reset.
#[test]
fn attaching_with_the_pins_in_analog_mode_is_a_fault() {
    for pin in [11, 12] {
        let mut b = Bench::new();
        b.set(reg::CNTR, 0).modify(GPIOA, 0, 0b11 << (2 * pin)).pass(Time::from_us(1));
        let refused = b.refused(reg::BCDR, DPPU_DPD);
        assert!(refused.contains("analog mode"), "{refused}");
    }
}

#[test]
fn stopping_the_clock_in_rcc_while_it_is_attached_is_a_fault() {
    let mut b = Bench::attached();
    let value = b.mcu.read(RCC + APB2ENR, Size::Word).unwrap();
    let refused = b.mcu.write(RCC + APB2ENR, Size::Word, value & !USB_BIT).unwrap_err();
    assert!(refused.to_string().contains("the USB while it is attached"), "{refused}");
    let mut b = Bench::attached();
    b.set(reg::CNTR, PDWN).modify(RCC + APB2ENR, USB_BIT, 0);
}

/// Without USB_ker_ck the device misses what the host says.
#[test]
fn signalling_without_the_clock_is_a_fault() {
    let mut b = Bench::attached();
    // There is nothing to miss before the host says something.
    b.modify(RCC + CR, HSI48ON, 0).pass(Time::from_ms(1));
    let fault = b.try_run(async |mut host| host.reset().await).unwrap_err();
    assert!(fault.contains("without USB_ker_ck"), "{fault}");
}
