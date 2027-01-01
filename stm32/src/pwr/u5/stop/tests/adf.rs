//! Tests of ADF1 at work in Stop mode: RM0456 rev 7 sections 40.4.10 and 40.5.

use super::dma::SRAM4;
use super::*;
use crate::dma::u5::{DINC, TCF, reg as dma};
use crate::mdf::reg as adf;

/// RM0456 rev 7 table 6.
const ADF1: u32 = 0x4602_4000;
const LPDMA1: u32 = 0x4602_5000;
/// ADF1EN in RCC_AHB3ENR, ADF1SEL in RCC_CCIPR3 and ADF1AMEN in RCC_SRDAMR.
const ADF1EN: u32 = 1 << 10;
const ON_MSIK: u32 = 0b100 << 16;
const ADF1AMEN: u32 = 1 << 29;
/// Its vector is 112: table 186.
const ADF1_IRQ: u32 = 1 << (112 - 96);

/// The bench with ADF1 on the kernel clock `source`. A microphone on PB3 and
/// PB4 is silent for `quiet`, and then sends a constant.
fn listening(source: u32, quiet: Time) -> Bench {
    let mut b = bench();
    b.modify(RCC + AHB2ENR1, 0, 0b10).modify(RCC + rcc::CCIPR3, 0, source);
    b.modify(RCC + AHB3ENR, 0, ADF1EN).modify(RCC + rcc::SRDAMR, 0, ADF1AMEN);
    b.modify(0x4202_0420, 0xFF << 12, 0x33 << 12).modify(0x4202_0400, 0xF << 6, 0b1010 << 6);
    let rails = b.mcu.rails;
    let [cck, sdi] = ["PB3", "PB4"].map(|pad| b.mcu.pad(pad).unwrap());
    let mut part = b.mcu.sim.component_build("microphone", None).on(rails);
    let driver = part.driver_add(sdi, Electrical::PLACEHOLDER);
    part.spawn(move |cx| async move {
        let mut is_high = false;
        loop {
            cx.changed(cck).await;
            if cx.level(cck) == Level::Low {
                // Alternate bits are silence.
                is_high = !is_high || cx.now() > quiet;
                cx.delay(Time::from_ns(50)).await;
                cx.drive(driver, if is_high { Drive::High } else { Drive::Low });
            }
        }
    });
    // CCK0 at 1 MHz, and a Sinc4 that decimates by 64.
    b.set(ADF1 + adf::CKGCR, 1 << 24 | 1 << 16 | 0x23).after(Time::from_us(10));
    b.set(ADF1 + adf::SITFCR, 0x1F01).set(ADF1 + adf::DFLTCICR, 63 << 8 | 4 << 4);
    b.set(ADF1 + adf::DFLTRSFR, 0x81);
    b
}

/// "When the SAD detects a sound higher than the programmed threshold, the ADF
/// requests the bus clock", and its interrupt wakes the chip. RM0456 rev 7
/// section 11.8.48: "The ADF1 is functional in Stop 0, Stop 1, and Stop 2
/// modes only when the kernel clock is AUDIOCLK or MSIK."
#[test]
fn a_sound_wakes_the_chip_from_stop_mode() {
    for lpms in 0..3 {
        let mut b = listening(ON_MSIK, Time::from_ms(20));
        b.set(ISER3, ADF1_IRQ).set(ADF1 + adf::DFLTIER, 1 << 12);
        b.set(ADF1 + adf::SADCFGR, 100 << 16).set(ADF1 + adf::SADCR, 1 << 12 | 1);
        b.after(Time::from_us(20)).set(ADF1 + adf::DFLTCR, 1).stop(lpms);
        b.after(Time::from_ms(17));
        assert!(b.stopped(), "{lpms}");
        b.after(Time::from_ms(6));
        assert!(!b.stopped(), "{lpms}");
        // SDDETF, with SADST at DETECT.
        assert_eq!(b.read(ADF1 + adf::DFLTISR) & 1 << 12, 1 << 12);
        assert_eq!(b.read(ADF1 + adf::SADCR) >> 4 & 0b11, 0b11);
        assert_eq!(b.mcu.sim.findings(), []);
    }
}

/// The LPDMA takes the samples into the SRAM4 meanwhile, by request 10 of
/// RM0456 rev 7 table 148.
#[test]
fn the_lpdma_takes_samples_in_stop_mode() {
    for lpms in 0..3 {
        let mut b = listening(ON_MSIK, Time::ZERO);
        b.dmas();
        let words = DINC | 0b10 | 0b10 << 16;
        b.channel(LPDMA1, [ADF1 + adf::DFLTDR, SRAM4, 64], words, 10);
        b.set(ADF1 + adf::DFLTCR, 0b11).stop(lpms);
        b.after(Time::from_us(800));
        assert!(b.stopped(), "{lpms}");
        b.after(Time::from_us(400));
        assert!(!b.stopped(), "{lpms}");
        assert_eq!(b.read(LPDMA1 + dma::SR) & TCF, TCF);
        // 64 to the power of 4 is more than 24 bits have.
        assert_eq!(b.read(SRAM4 + 60), 0x7FFF_FF00);
        assert_eq!(b.mcu.sim.findings(), []);
    }
}

#[test]
fn the_adf_has_to_be_set_up_for_stop_mode() {
    let refused = |source, srdamr: u32, lpms| {
        let mut b = listening(source, Time::ZERO);
        b.modify(RCC + rcc::SRDAMR, ADF1AMEN, srdamr);
        b.sleep(lpms).unwrap_err()
    };
    let what = "Stop mode with a peripheral of the SmartRun domain that is to work there and its \
                AMEN bit in RCC_SRDAMR clear";
    assert_eq!(Err::<Stop, _>(refused(ON_MSIK, 0, 1)), refusal(what));
    let what = "Stop mode with a peripheral that is to work there on PCLK or SYSCLK (RCC_CCIPR), \
                which stop";
    assert_eq!(Err::<Stop, _>(refused(0, ADF1AMEN, 1)), refusal(what));
    let what = "a Stop mode in which a peripheral has no function that is to work there: Stop 3, \
                and Stop 2 but for LPUART1, SPI3, I2C3 and ADF1";
    assert_eq!(Err::<Stop, _>(refused(ON_MSIK, ADF1AMEN, 3)), refusal(what));
}
