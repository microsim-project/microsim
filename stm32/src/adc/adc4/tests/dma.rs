//! Tests of ADC4's DMA request: RM0456 rev 7 section 34.4.23.

use super::*;
use crate::dma::u5::{DINC, DREQ, EN as CHANNEL, TCF, reg as channel};

const GPDMA1: u32 = 0x4002_0000;
const LPDMA1: u32 = 0x4602_5000;
const SRAM1: u32 = 0x2000_0000;
const SRAM4: u32 = 0x2800_0000;
/// Tables 137 and 148: adc4_dma.
const GPDMA_REQUEST: u32 = 1;
const LPDMA_REQUEST: u32 = 7;
/// CxTR1 for half-words.
const HALVES: u32 = DINC | 0b01 | 0b01 << 16;

/// Have channel 0 of the DMA at `base` read ADC_DR `items` times.
fn serve(b: &mut Bench, base: u32, items: u32) -> u32 {
    let (sram, request) =
        if base == LPDMA1 { (SRAM4, LPDMA_REQUEST) } else { (SRAM1, GPDMA_REQUEST) };
    b.or(AHB1ENR, 1).or(AHB3ENR, 1 << 9 | 1 << 31).us(1);
    b.put(sram, 0).put(sram + 4, 0).put(sram + 8, 0);
    b.put(base + channel::TR1, HALVES).put(base + channel::TR2, request);
    b.put(base + channel::BR1, 2 * items);
    b.put(base + channel::SAR, ADC + reg::DR).put(base + channel::DAR, sram);
    b.put(base + channel::CR, CHANNEL);
    sram
}

fn halves(b: &mut Bench, sram: u32, count: u32) -> Vec<u32> {
    (0..count).map(|index| b.mcu.read(sram + 2 * index, Size::Half).unwrap()).collect()
}

/// "When DMA mode is enabled …, a DMA request is generated after the conversion
/// of each channel." Either DMA serves it.
#[test]
fn each_conversion_requests_a_transfer() {
    // The request is of a source.
    assert_ne!(DREQ, 0);
    for base in [GPDMA1, LPDMA1] {
        let mut b = ready();
        let sram = serve(&mut b, base, 4);
        b.four().set(reg::CHSELR, 0b1_1110).set(reg::CFGR1, DMAEN).command(ADSTART).us(40);
        assert_eq!(halves(&mut b, sram, 4), [0x100, 0x200, 0x300, 0x400]);
        assert_eq!(b.get(reg::ISR) & (EOC | EOS | OVR), EOS);
        assert_eq!(b.mcu.read(base + channel::SR, Size::Word).unwrap() & TCF, TCF);
    }
}

/// "The content of the ADC data register is frozen. Any ongoing conversion is
/// aborted …. No new DMA request is issued", with DMACFG clear. In circular
/// mode, the requests go on "even if the DMA has reached the last DMA
/// transfer".
#[test]
fn the_dmas_last_item_ends_the_conversions_in_one_shot_mode() {
    for dmacfg in [0, DMACFG] {
        let mut b = ready();
        let sram = serve(&mut b, GPDMA1, 3);
        b.four().set(reg::CHSELR, 0b110).set(reg::CFGR1, CONT | DMAEN | dmacfg);
        b.command(ADSTART).us(60);
        assert_eq!(halves(&mut b, sram, 4), [0x100, 0x200, 0x100, 0]);
        let is_one_shot = dmacfg == 0;
        assert_eq!(b.rises("ADC4_DMA").len(), if is_one_shot { 3 } else { 4 });
        assert_eq!(b.get(reg::ISR) & (OVR | EOC), if is_one_shot { 0 } else { OVR | EOC });
        let expected = if is_one_shot { 0x100 } else { 0x200 };
        assert_eq!(b.get(reg::DR), expected);
    }
}

/// The end of one-shot mode lasts until DMAEN is cleared.
#[test]
fn clearing_dmaen_starts_one_shot_mode_over() {
    let mut b = ready();
    serve(&mut b, GPDMA1, 1);
    b.four().set(reg::CHSELR, 0b10).set(reg::CFGR1, DMAEN).command(ADSTART).us(20);
    let what = "a start of ADC4 by software after the DMA's last item, with DMAEN still set and \
                DMACFG clear";
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
    b.command(ADSTP).set(reg::CFGR1, 0).set(reg::CFGR1, DMAEN);
    let sram = serve(&mut b, GPDMA1, 1);
    b.command(ADSTART).us(20);
    assert_eq!(halves(&mut b, sram, 1), [0x100]);
    // A hardware trigger converts nothing after it.
    let mut b = ready();
    serve(&mut b, GPDMA1, 1);
    b.four().set(reg::CHSELR, 0b10).set(reg::CFGR1, DMAEN | BY_TIM6).command(ADSTART);
    b.tim6(100).run().us(40);
    assert_eq!(b.get(reg::ISR), EOSMP | EOS);
    b.set(reg::ISR, EOSMP | EOS).us(160);
    assert_eq!(b.get(reg::ISR), 0);
    assert_eq!(b.rises("ADC4_DMA").len(), 1);
    assert_eq!(b.get(reg::ISR) & (OVR | EOC), 0);
}

/// Section 34.7.4: DMAEN "enable[s] the generation of DMA requests".
#[test]
fn clearing_dmaen_takes_the_request_back() {
    let mut b = ready();
    b.four().set(reg::CHSELR, 0b10).set(reg::CFGR1, DMAEN).command(ADSTART).us(10);
    let net = b.mcu.nets().find("ADC4_DMA").unwrap();
    assert_eq!(b.mcu.nets().level(net), Level::High);
    b.command(ADSTP).set(reg::CFGR1, 0).cycles(1);
    assert_eq!(b.mcu.nets().level(net), Level::Low);
}

/// "The DMA transfer requests are blocked until the software clears the OVR
/// bit."
#[test]
fn an_overrun_blocks_the_requests() {
    for (ovrmod, data) in [(0, 0x100), (OVRMOD, 0x200)] {
        let mut b = ready();
        b.four().set(reg::CHSELR, 0b110).set(reg::CFGR1, DMAEN | DMACFG | ovrmod);
        b.command(ADSTART).us(20);
        assert_eq!(b.get(reg::ISR) & OVR, OVR);
        assert_eq!(b.get(reg::DR), data);
        b.command(ADSTART).us(20);
        assert_eq!(b.rises("ADC4_DMA").len(), 1);
        b.get(reg::DR);
        b.set(reg::ISR, OVR).command(ADSTART).us(20);
        assert_eq!(b.rises("ADC4_DMA").len(), 2);
    }
}
