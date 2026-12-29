//! The DMA requests of the LPTIMs, on the whole chip (RM0456 rev 7 section
//! 58.4.21).

use super::inputs::{capture, etr, pin, pulses};
use super::*;
use crate::dma::u5::{self as dma, BREQ, DINC, DREQ, EN, SINC, TCF};

/// RCC_AHB1ENR and RCC_AHB3ENR, sections 11.8.29 and 11.8.32, with the bits of
/// the DMAs, and their channels 0 (table 6).
const GPDMA1: (u32, u32, u32) = (RCC + 0x88, 1 << 0, 0x4002_0000);
const LPDMA1: (u32, u32, u32) = (RCC + 0x94, 1 << 9, 0x4602_5000);
/// SRAM4, which both reach.
const SRAM4: u32 = 0x2800_0000;
/// CxTR1 for words.
const WORDS: u32 = 0b10 | 0b10 << 16;

/// Set channel `x` of a DMA up for `bytes`, and enable it.
fn channel(
    mcu: &mut Standalone,
    (enr, bit, base): (u32, u32, u32),
    x: u32,
    [tr1, tr2, br1, sar, dar]: [u32; 5],
) -> Result<(), Fault> {
    let old = mcu.read(enr, Size::Word).unwrap();
    mcu.write(enr, Size::Word, old | bit).unwrap();
    let base = base + x * dma::reg::STRIDE;
    for (offset, value) in [
        (dma::reg::TR1, tr1),
        (dma::reg::TR2, tr2),
        (dma::reg::BR1, br1),
        (dma::reg::SAR, sar),
        (dma::reg::DAR, dar),
    ] {
        mcu.write(base + offset, Size::Word, value).unwrap();
    }
    mcu.write(base + dma::reg::CR, Size::Word, EN)
}

/// "A DMA request is generated (if CCxDE bit is set in LPTIM_DIER) and CCxIF is
/// set each time a capture is ready", and "The CCxIF is automatically cleared
/// by hardware when the captured value in LPTIM_CCRx register is read". Tables
/// 137 and 148 have the requests.
#[test]
fn the_dma_stores_the_captured_values() {
    for (dma, request) in [(GPDMA1, 105), (LPDMA1, 11)] {
        let mut mcu = asleep();
        let ch1 = capture(&mut mcu, 0, 0);
        LPTIM1.set(&mut mcu, reg::DIER, CC1DE);
        step(&mut mcu, 3);
        LPTIM1.set(&mut mcu, reg::ICR, DIEROK);
        let from = LPTIM1.base + reg::CCR1;
        channel(&mut mcu, dma, 0, [WORDS | DINC, request, 16, from, SRAM4]).unwrap();
        let mut captured = Vec::new();
        for _ in 0..4 {
            captured.push(LPTIM1.read(&mut mcu, reg::CNT) + 2);
            pulses(&mut mcu, ch1, 1, 20);
            assert_eq!(LPTIM1.read(&mut mcu, reg::ISR), 0);
        }
        let stored: Vec<_> = (0..4).map(|i| mcu.read(SRAM4 + 4 * i, Size::Word).unwrap()).collect();
        assert_eq!(stored, captured);
        assert_eq!(mcu.read(dma.2 + dma::reg::SR, Size::Word).unwrap() & TCF, TCF);
        // It is over, so that the next capture stays.
        pulses(&mut mcu, ch1, 1, 20);
        assert_eq!(LPTIM1.read(&mut mcu, reg::ISR), CC1IF);
    }
}

/// "DMA request can be used to regularly update the LPTIM_ARR, the LPTIM_RCR or
/// the LPTIM_CCRx registers permitting to generate custom PWM waveforms. The UE
/// is automatically cleared by hardware upon any bus master (like CPU or DMA)
/// write access to the LPTIM_ARR register."
///
/// Sections 17.3.4 and 18.3.4: the DMA moves a block for each request, here
/// LPTIM_CCR1 and LPTIM_ARR.
#[test]
fn an_update_event_has_the_dma_write_a_block() {
    let mut mcu = asleep();
    let waves = [[20, 99], [40, 79], [60, 89], [10, 69]];
    for (i, [ccr, arr]) in (0..).zip(waves) {
        mcu.write(SRAM4 + 8 * i, Size::Word, ccr).unwrap();
        mcu.write(SRAM4 + 8 * i + 4, Size::Word, arr).unwrap();
    }
    LPTIM1.prepare(&mut mcu, PRELOAD, &[(reg::ARR, 49), (reg::DIER, UEDE)]);
    // Channel 12 repeats its block three times, and goes back to LPTIM_CCR1
    // after each: BRC and BRDDEC in GPDMA_C12BR1, and BRDAO in GPDMA_C12BR2
    // (sections 17.8.13 and 17.8.18).
    let br2 = GPDMA1.2 + 12 * dma::reg::STRIDE + dma::reg::BR2;
    let old = mcu.read(GPDMA1.0, Size::Word).unwrap();
    mcu.write(GPDMA1.0, Size::Word, old | GPDMA1.1).unwrap();
    mcu.write(br2, Size::Word, 8 << 16).unwrap();
    let br1 = 1 << 31 | 3 << 16 | 8;
    let to = LPTIM1.base + reg::CCR1;
    let tr2 = 107 | BREQ | DREQ;
    channel(&mut mcu, GPDMA1, 12, [WORDS | SINC | DINC, tr2, br1, SRAM4, to]).unwrap();
    let start = mcu.sim.now();
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 700);
    // The first two periods are 50, as the values wait for the next
    // update event.
    let edges = edges(&mcu, LPTIM1.output(&mcu, 0), start);
    let rises = edges.iter().filter(|edge| edge.1 == Level::High).map(|edge| edge.0);
    let falls = edges.iter().filter(|edge| edge.1 == Level::Low).map(|edge| edge.0);
    let highs: Vec<_> = rises.zip(falls).map(|(rise, fall)| fall - rise).collect();
    assert_eq!(highs[..7], [49, 49, 79, 39, 29, 59, 59], "{edges:?}");
}

/// Section 17.8.11: with BREQ, a request is for a whole block, so the DMA moves
/// all of it though its first write to LPTIM_ARR ends the request.
#[test]
fn a_block_goes_on_after_its_request_has_ended() {
    for (dma, tr2) in [(GPDMA1, 107 | BREQ | DREQ), (LPDMA1, 13 | BREQ)] {
        let mut mcu = asleep();
        LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 9), (reg::DIER, UEDE)]);
        mcu.write(SRAM4, Size::Word, 19).unwrap();
        mcu.write(SRAM4 + 4, Size::Word, 29).unwrap();
        let to = LPTIM1.base + reg::ARR;
        channel(&mut mcu, dma, 0, [WORDS | SINC, tr2, 8, SRAM4, to]).unwrap();
        LPTIM1.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
        step(&mut mcu, 30);
        assert_eq!(mcu.read(dma.2 + dma::reg::SR, Size::Word).unwrap() & TCF, TCF);
        assert_eq!(LPTIM1.read(&mut mcu, reg::ARR), 29);
    }
}

/// The request of an update event ends as UE is cleared, as UEDE is, with
/// ENABLE, and with CCxE of the last enabled channel: the note in section
/// 58.4.21.
#[test]
fn a_request_ends_with_what_made_it() {
    let net = |mcu: &Standalone, signal: &str| {
        let net = mcu.nets().find(&format!("LPTIM1_{signal}_DMA")).unwrap();
        mcu.nets().level(net) == Level::High
    };
    let requesting = |ccmr: u32| {
        let mut mcu = asleep();
        LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 9), (reg::DIER, UEDE)]);
        step(&mut mcu, 3);
        LPTIM1.set(&mut mcu, reg::CCMR1, 0);
        step(&mut mcu, 3);
        LPTIM1.set(&mut mcu, reg::CCMR1, ccmr);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
        step(&mut mcu, 12);
        assert!(!net(&mcu, "UE"));
        step(&mut mcu, 1);
        assert!(net(&mcu, "UE"));
        mcu
    };
    for (offset, value, after) in [
        (reg::ICR, UE, 0),
        (reg::ARR, 9, 0),
        (reg::DIER, 0, 3),
        (reg::CCMR1, 0, 0),
        (reg::CR, 0, 0),
    ] {
        let mut mcu = requesting(CC1E);
        LPTIM1.set(&mut mcu, reg::ICR, !UE & 0x1F);
        assert!(net(&mcu, "UE"));
        LPTIM1.set(&mut mcu, offset, value);
        step(&mut mcu, after);
        assert!(!net(&mcu, "UE"), "{offset:#x}");
    }
    // The other channel is still enabled.
    let mut mcu = requesting(BOTH);
    LPTIM1.set(&mut mcu, reg::CCMR1, CC1E << 16);
    assert!(net(&mcu, "UE"));
}

/// Without UEDE or CCxDE an event makes no request, also not one that is there
/// as the enable is set. The request of a capture ends with CCxE.
#[test]
fn a_request_wants_its_enable_before_the_event() {
    let mut mcu = asleep();
    let ch1 = capture(&mut mcu, 0, 0);
    let net = mcu.nets().find("LPTIM1_IC1_DMA").unwrap();
    pulses(&mut mcu, ch1, 1, 10);
    LPTIM1.set(&mut mcu, reg::DIER, CC1DE);
    step(&mut mcu, 10);
    assert_eq!(mcu.nets().level(net), Level::Low);
    pulses(&mut mcu, ch1, 1, 10);
    assert_eq!(mcu.nets().level(net), Level::High);
    LPTIM1.set(&mut mcu, reg::CCMR1, CC1SEL << 16 | CC1SEL);
    assert_eq!(mcu.nets().level(net), Level::Low);
}

/// CC2IF and CC2DE are the same for channel 2, on PB4: requests 106 and 12.
#[test]
fn channel_2_has_a_request_of_its_own() {
    for (dma, request) in [(GPDMA1, 106), (LPDMA1, 12)] {
        let mut mcu = asleep();
        capture(&mut mcu, 0, 0);
        let ch2 = pin(&mut mcu, "PB4", 1);
        step(&mut mcu, 3);
        LPTIM1.set(&mut mcu, reg::CCMR1, CC1SEL | (CC1SEL | CC1E) << 16);
        LPTIM1.set(&mut mcu, reg::DIER, CC2DE);
        step(&mut mcu, 3);
        let from = LPTIM1.base + reg::CCR2;
        channel(&mut mcu, dma, 0, [WORDS, request, 4, from, SRAM4]).unwrap();
        let captured = LPTIM1.read(&mut mcu, reg::CNT) + 2;
        pulses(&mut mcu, ch2, 1, 20);
        assert_eq!(mcu.read(SRAM4, Size::Word).unwrap(), captured);
    }
}

/// Tables 138 and 149: the update events are "block requests", for which "BREQ
/// … must be set", and the captures are not. The GPDMA's table does not have
/// LPTIM3's update event.
#[test]
fn a_request_of_the_wrong_kind_is_refused() {
    let kind = "a DMA request by block that is for a burst, or the other way (BREQ)";
    let unknown = "a DMA request that is reserved or has no model (REQSEL)";
    for (name, dma, tr2, what) in [
        ("GPDMA1", GPDMA1, 107, kind),
        ("GPDMA1", GPDMA1, 110, kind),
        ("GPDMA1", GPDMA1, 105 | BREQ, kind),
        ("GPDMA1", GPDMA1, 113 | BREQ, unknown),
        ("LPDMA1", LPDMA1, 16, kind),
        ("LPDMA1", LPDMA1, 15 | BREQ, kind),
    ] {
        let mut mcu = asleep();
        let result = channel(&mut mcu, dma, 0, [WORDS, tr2, 4, SRAM4, SRAM4]);
        assert_eq!(result, refusal_of(name, what), "{tr2:#x}");
    }
}

/// Sections 58.7.8 and 58.7.9: CCxDE is a bit of LPTIM_DIER in input capture
/// mode only. LPTIM4 has no DMA requests (section 58.7.7).
#[test]
fn an_output_makes_no_dma_request() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, 0, &[]);
    let what = "a DMA request of a channel of an LPTIM that is an output (CCxDE)";
    LPTIM1.refuses(&mut mcu, reg::DIER, CC1DE, what);
    LPTIM1.refuses(&mut mcu, reg::DIER, CC2DE, what);
    LPTIM4.prepare(&mut mcu, 0, &[]);
    LPTIM4.refuses(&mut mcu, reg::DIER, UEDE, "a reserved bit of LPTIM_DIER");
}

/// The end of a transfer that an LPTIM starts can start another: a capture is
/// stored, and the counter that the trigger started goes on.
#[test]
fn a_triggered_lptim_captures_for_the_dma() {
    let mut mcu = asleep();
    let etr = etr(&mut mcu);
    let ch1 = capture(&mut mcu, 0b01 << 17, 0);
    LPTIM1.set(&mut mcu, reg::DIER, CC1DE);
    step(&mut mcu, 3);
    let from = LPTIM1.base + reg::CCR1;
    channel(&mut mcu, LPDMA1, 0, [WORDS | DINC, 11, 4, from, SRAM4]).unwrap();
    pulses(&mut mcu, etr, 1, 10);
    pulses(&mut mcu, ch1, 1, 20);
    // The start is 3 cycles after the trigger, and the latency 2.
    assert_eq!(mcu.read(SRAM4, Size::Word).unwrap(), 19);
}
