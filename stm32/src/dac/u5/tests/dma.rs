//! Tests of the DAC's DMA requests: RM0456 rev 7 section 35.4.9.

use super::*;
use crate::dma::u5::{DREQ, EN as CHANNEL, SINC, reg as channel};

const GPDMA1: u32 = 0x4002_0000;
const LPDMA1: u32 = 0x4602_5000;
const SRAM1: u32 = 0x2000_0000;
const SRAM4: u32 = 0x2800_0000;
/// Tables 137 and 148: dac1_ch1_dma. That of channel 2 is the next.
const GPDMA_REQUEST: u32 = 2;
const LPDMA_REQUEST: u32 = 8;
/// DAC1 in table 186.
pub const IRQ: u32 = 38;
/// CxTR1 for words.
const WORDS: u32 = SINC | 0b10 | 0b10 << 16;

/// Have channel 0 of the DMA at `base` write `items` to `register` for the
/// requests of the DAC's channel `which`.
fn serve(b: &mut Bench, base: u32, which: usize, register: u32, items: &[u32]) {
    let (sram, request) =
        if base == LPDMA1 { (SRAM4, LPDMA_REQUEST) } else { (SRAM1, DREQ | GPDMA_REQUEST) };
    b.or(AHB1ENR, 1).or(AHB3ENR, 1 << 9 | 1 << 31);
    for (at, &item) in (sram..).step_by(4).zip(items) {
        b.put(at, item);
    }
    b.put(base + channel::TR1, WORDS).put(base + channel::TR2, request + which as u32);
    b.put(base + channel::BR1, 4 * items.len() as u32);
    b.put(base + channel::SAR, sram).put(base + channel::DAR, DAC + register);
    b.put(base + channel::CR, CHANNEL);
}

/// DOR of the channel `which` after each of the next `count` triggers of TIM6,
/// at a period of 25 µs.
fn converted(b: &mut Bench, which: usize, count: usize) -> Vec<u32> {
    b.us(13);
    (0..count).map(|_| b.us(25).get(reg::DOR[which])).collect()
}

/// "The value of the DAC_DHRx register is transferred into the DAC_DORx
/// register …, and a DMA request is generated." Either DMA serves it.
#[test]
fn a_timers_trigger_requests_the_next_data() {
    for base in [GPDMA1, LPDMA1] {
        for which in [0, 1] {
            let mut b = bench();
            serve(&mut b, base, which, reg::DHR[which][0], &[0x222, 0x333, 0x444]);
            let cr = (BY_TIM6 | DMAEN) << (16 * which);
            b.tim6(100).set(reg::DHR[which][0], 0x111).set(reg::CR, cr).run();
            let converted = converted(&mut b, which, 5);
            // The last trigger's request is not served.
            assert_eq!(converted, [0x111, 0x222, 0x333, 0x444, 0x444], "{base:#x}, {which}");
            assert_eq!(b.get(reg::SR), DMAUDR << (16 * which));
        }
    }
}

/// "If only one DMA request is needed, only the corresponding DMAENx bit must
/// be set. In this way, the application can manage both DAC channels in dual
/// mode by using one DMA request".
#[test]
fn one_request_may_be_for_both_channels() {
    let mut b = bench();
    serve(&mut b, GPDMA1, 0, reg::DHRD[0], &[0x0123_0ABC, 0x0456_0DEF]);
    b.tim6(100).set(reg::CR, both([BY_TIM6 | DMAEN, BY_TIM6])).run().us(38);
    let mut both_of = || {
        b.us(25);
        [b.get(reg::DOR[0]), b.get(reg::DOR[1])]
    };
    assert_eq!([both_of(), both_of()], [[0xABC, 0x123], [0xDEF, 0x456]]);
}

/// "When an external trigger (but not a software trigger) occurs".
#[test]
fn a_software_trigger_requests_no_data() {
    let mut b = bench();
    serve(&mut b, GPDMA1, 0, DHR12R1, &[0x222]);
    b.set(DHR12R1, 0x111).us(1).set(reg::CR, TEN | DMAEN);
    assert_eq!([b.trigger(), b.trigger()], [0x111; 2]);
}

/// "If a second external trigger arrives before the acknowledgment for the
/// first external trigger is received (first request), then no new request is
/// issued and the DMA channelx underrun flag DMAUDRx in the DAC_SR register is
/// set … The DAC channelx continues to convert old data." DMAUDRIEx requests
/// the interrupt.
#[test]
fn a_request_that_is_not_served_sets_dmaudr() {
    for which in [0, 1] {
        let shift = 16 * which;
        let mut b = bench();
        b.tim6(100).set(reg::DHR[which][0], 0x111);
        b.set(reg::CR, (BY_TIM6 | DMAEN) << shift).run().us(38);
        assert_eq!(b.get(reg::SR), 0);
        b.us(25);
        assert_eq!(b.get(reg::SR), DMAUDR << shift);
        assert!(!b.interrupts());
        b.set(reg::CR, (BY_TIM6 | DMAEN | DMAUDRIE) << shift);
        // From the next cycle on.
        assert!(!b.interrupts());
        assert!(b.cycles(1).interrupts());
        // The other channel's flag is another.
        b.set(reg::SR, DMAUDR << (16 - shift));
        assert_eq!(b.get(reg::SR), DMAUDR << shift);
        // Written as 1 it is cleared. Clearing DMAENx takes the request back.
        b.set(reg::CR, 0).set(reg::SR, both([DMAUDR; 2]));
        assert_eq!(b.get(reg::SR), 0);
        b.set(reg::CR, (BY_TIM6 | DMAEN) << shift).us(25);
        assert_eq!(b.get(reg::SR), 0);
    }
}

/// "A DAC DMA request is generated every two external triggers": the first
/// loads DOR and DORB, and the second converts DORB, which DORSTATx shows. The
/// B half is the upper one of DAC_DHR12Rx and DAC_DHR12Lx, and bits 15 to 8 of
/// DAC_DHR8Rx.
#[test]
fn a_request_for_two_data_comes_every_second_trigger() {
    for (form, [first, second]) in
        [(0, [0x0222_0111, 0x0444_0333]), (1, [0x2220_1110, 0x4440_3330]), (2, [0x2211, 0x4433])]
    {
        let mut b = bench();
        let register = reg::DHR[0][form];
        serve(&mut b, GPDMA1, 0, register, &[second]);
        b.set(reg::MCR, DMADOUBLE | 0b001).set(reg::CR, 5 << 2).set(reg::CR, BY_TIM6);
        b.set(register, first);
        assert_eq!(b.get(register), first);
        b.set(reg::CR, BY_TIM6 | DMAEN | EN).us(8).tim6(100).run();
        let data = if form == 2 { 0xFF0 } else { 0xFFF };
        b.us(13);
        for (expected, dorstat) in [(0x111, 0), (0x222, 1), (0x333, 0), (0x444, 1)] {
            b.us(25);
            assert_volts(b.pin("PA4"), VDDA * f64::from(expected & data) / 4096.0);
            assert_eq!(b.get(reg::SR), RDY | (DORSTAT * dorstat));
        }
        let both_data = both([0x333 & data, 0x444 & data]);
        assert_eq!(b.get(reg::DOR[0]), both_data);
    }
}

/// Table 343: SINFORMATx has the highest bit of both data inverted. DMADOUBLEx
/// starts with the first of two.
#[test]
fn two_data_may_be_signed() {
    let mut b = bench();
    b.set(reg::MCR, DMADOUBLE | SINFORMAT).set(reg::CR, BY_TIM6).set(DHR12R1, 0x0123_0ABC);
    b.tim6(100).run().us(38);
    assert_eq!(b.get(reg::DOR[0]), 0x0923_02BC);
    b.set(reg::CR, 0).set(reg::MCR, 0).set(reg::MCR, DMADOUBLE).set(reg::CR, BY_TIM6);
    b.set(DHR12R1, 0x0456_0DEF).us(25);
    assert_eq!((b.get(reg::DOR[0]), b.get(reg::SR)), (0x0456_0DEF, 0));
    // A channel that is on would convert one of them without a trigger.
    b.set(reg::CR, BY_TIM6 | EN).us(8).set(reg::CR, BY_TIM6 ^ TEN | EN);
    let what = "data for the DAC with DMADOUBLEx but no hardware trigger";
    assert_eq!(b.fault(Time::from_us(1)), what);
}
