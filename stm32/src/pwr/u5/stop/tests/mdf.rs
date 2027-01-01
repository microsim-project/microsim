//! Tests of MDF1 at work in Stop mode: RM0456 rev 7 sections 39.4.14 and 39.5.

use super::dma::{GPDMA1, SRAM1};
use super::*;
use crate::dma::u5::{DINC, TCF, reg as dma};
use crate::mdf::reg as mdf;

/// RM0456 rev 7 table 6.
const MDF1: u32 = 0x4002_5000;
/// MDF1EN in RCC_AHB1ENR, and MDF1SEL in RCC_CCIPR2.
const AHB1ENR: u32 = 0x88;
const MDF1EN: u32 = 1 << 3;
const ON_MSIK: u32 = 0b100;
/// The vector of filter 0 is 102: table 186.
const MDF1_IRQ: u32 = 1 << (102 - 96);

/// The bench with MDF1 on the kernel clock `source`. A modulator on PB8 and PB1
/// sends bits that alternate for `quiet`, and then a constant.
fn sensing(source: u32, quiet: Time) -> Bench {
    let mut b = bench();
    b.modify(RCC + AHB2ENR1, 0, 0b10).modify(RCC + rcc::CCIPR2, 0b111, source);
    b.modify(RCC + AHB1ENR, 0, MDF1EN);
    b.modify(0x4202_0420, 0xF << 4, 6 << 4).modify(0x4202_0424, 0xF, 5);
    b.modify(0x4202_0400, 0b11 << 16 | 0b11 << 2, 0b10 << 16 | 0b10 << 2);
    let rails = b.mcu.rails;
    let [cck, sdi] = ["PB8", "PB1"].map(|pad| b.mcu.pad(pad).unwrap());
    let mut part = b.mcu.sim.component_build("modulator", None).on(rails);
    let driver = part.driver_add(sdi, Electrical::PLACEHOLDER);
    part.spawn(move |cx| async move {
        let mut is_high = false;
        loop {
            cx.changed(cck).await;
            if cx.level(cck) == Level::Low {
                is_high = !is_high || cx.now() > quiet;
                cx.delay(Time::from_ns(50)).await;
                cx.drive(driver, if is_high { Drive::High } else { Drive::Low });
            }
        }
    });
    // CCK0 at 1 MHz, and a Sinc4 that decimates by 16.
    b.set(MDF1 + mdf::CKGCR, 1 << 24 | 1 << 16 | 0x23).after(Time::from_us(10));
    b.set(MDF1 + mdf::SITFCR, 0x1F01).set(MDF1 + mdf::DFLTCICR, 15 << 8 | 4 << 4);
    b.set(MDF1 + mdf::DFLTRSFR, 0x81);
    b
}

/// The interrupt of a filter wakes the chip from Stop 0 and Stop 1.
#[test]
fn a_short_circuit_wakes_the_chip_from_stop_mode() {
    for lpms in 0..2 {
        let mut b = sensing(ON_MSIK, Time::from_ms(5));
        b.set(ISER3, MDF1_IRQ).set(MDF1 + mdf::DFLTIER, 1 << 8);
        b.set(MDF1 + mdf::SCDCR, 99 << 12 | 1).after(Time::from_us(20)).stop(lpms);
        b.after(Time::from_ms(4));
        assert!(b.stopped(), "{lpms}");
        b.after(Time::from_ms(2));
        assert!(!b.stopped(), "{lpms}");
        assert_eq!(b.read(MDF1 + mdf::DFLTISR) & 1 << 8, 1 << 8);
        assert_eq!(b.mcu.sim.findings(), []);
    }
}

/// The GPDMA takes the samples into the SRAM meanwhile, by request 92 of RM0456
/// rev 7 table 137.
#[test]
fn the_gpdma_takes_samples_in_stop_mode() {
    for lpms in 0..2 {
        let mut b = sensing(ON_MSIK, Time::ZERO);
        b.dmas();
        let words = DINC | 0b10 | 0b10 << 16;
        b.channel(GPDMA1, [MDF1 + mdf::DFLTDR, SRAM1, 64], words, 92);
        b.set(MDF1 + mdf::DFLTCR, 0b11).stop(lpms);
        b.after(Time::from_us(100));
        assert!(b.stopped(), "{lpms}");
        b.after(Time::from_us(400));
        assert!(!b.stopped(), "{lpms}");
        assert_eq!(b.read(GPDMA1 + dma::SR) & TCF, TCF);
        assert_eq!(b.read(SRAM1 + 60), 0x0100_0000);
        assert_eq!(b.mcu.sim.findings(), []);
    }
}

#[test]
fn the_mdf_has_to_be_set_up_for_stop_mode() {
    let refused = |source, lpms| sensing(source, Time::ZERO).sleep(lpms).unwrap_err();
    let what = "Stop mode with a peripheral that is to work there on PCLK or SYSCLK (RCC_CCIPR), \
                which stop";
    assert_eq!(Err::<Stop, _>(refused(0, 1)), refusal(what));
    let what = "a Stop mode in which a peripheral has no function that is to work there: Stop 3, \
                and Stop 2 but for LPUART1, SPI3, I2C3 and ADF1";
    for lpms in 2..4 {
        assert_eq!(Err::<Stop, _>(refused(ON_MSIK, lpms)), refusal(what));
    }
}
