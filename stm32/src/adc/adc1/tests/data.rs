//! Tests of the data path: the FIFO, the offset, the gain and the DMA, by
//! RM0456 rev 7 section 33.4.26.

use super::*;
use crate::dma::u5::{DINC, EN as CHANNEL, reg as channel};

const GPDMA1: u32 = 0x4002_0000;
const SRAM1: u32 = 0x2000_0000;

/// Section 33.4.26: "The output data register features an eight-stage FIFO",
/// and with OVRMOD clear "the old data is maintained up to ADC_DR FIFO depth
/// (eight data) and the new conversion is discarded and lost".
#[test]
fn the_fifo_holds_eight_results() {
    let mut b = ready();
    b.four().regular(&[1, 2, 3, 4, 1, 2, 3, 4, 2]).command(ADSTART);
    b.cycles(LATENCY + 8 * CONVERSION);
    assert_eq!(b.get(reg::ISR) & (EOC | OVR | EOS), EOC);
    b.cycles(CONVERSION);
    assert_eq!(b.get(reg::ISR) & (EOC | OVR | EOS), EOC | OVR | EOS);
    let expected = [0x400, 0x800, 0xC00, 0x1000, 0x400, 0x800, 0xC00, 0x1000];
    assert_eq!([0; 8].map(|_| b.get(reg::DR)), expected);
    // Then ADC_DR keeps the last.
    assert_eq!(b.get(reg::DR), 0x1000);
}

/// "If OVR remains at 1, further conversions occur but the result data are also
/// discarded."
#[test]
fn results_are_discarded_until_ovr_is_cleared() {
    let mut b = ready();
    b.four().regular(&[1]).set(reg::CFGR1, CFGR1_RESET | CONT).command(ADSTART).us(20);
    b.command(ADSTP);
    assert_eq!(b.get(reg::ISR) & OVR, OVR);
    for _ in 0..8 {
        b.get(reg::DR);
    }
    b.command(ADSTART).us(5).command(ADSTP);
    assert_eq!(b.get(reg::ISR) & EOC, 0);
    b.set(reg::ISR, OVR).command(ADSTART).us(5);
    assert_eq!(b.get(reg::ISR) & EOC, EOC);
}

/// With OVRMOD set, "the data register is overwritten with the last conversion
/// result", and the "FIFO is disabled".
#[test]
fn ovrmod_keeps_the_last_result() {
    let mut b = ready();
    b.four().regular(&[1, 2, 3]).set(reg::CFGR1, CFGR1_RESET | OVRMOD).command(ADSTART);
    b.cycles(LATENCY + CONVERSION);
    assert_eq!(b.get(reg::ISR) & OVR, 0);
    b.cycles(CONVERSION);
    assert_eq!(b.get(reg::ISR) & OVR, OVR);
    b.cycles(CONVERSION);
    assert_eq!([b.get(reg::DR), b.get(reg::DR)], [0xC00; 2]);
}

/// Convert `code` of 14 bits on channel 1, and read ADC_DR.
fn converts(b: &mut Bench, code: f64) -> u32 {
    b.volts("PC0", VDDA * code / 16384.0).regular(&[1]).converted(1)[0]
}

/// Tables 313 and 315: the offset is taken off or added, a signed result is
/// extended to 32 bits, and SSAT and USAT keep the original width.
#[test]
fn an_offset_is_taken_off_or_added() {
    // The data formats of table 315, for 0x3FFF, 0x2000 and 0.
    let half = 0x2000 | 1 << 27;
    for (ofr, expected) in [
        (half, [0x1FFF, 0, 0xFFFF_E000]),
        (half | POSOFF, [0x5FFF, 0x4000, 0x2000]),
        (half | SSAT, [0x1FFF, 0, 0xFFFF_E000]),
        (0x1000 | 1 << 27 | SSAT, [0x1FFF, 0x1000, 0xFFFF_F000]),
        (half | POSOFF | SSAT, [0x1FFF, 0x1FFF, 0x1FFF]),
        (half | USAT, [0x1FFF, 0, 0]),
        (half | POSOFF | USAT, [0x3FFF, 0x3FFF, 0x2000]),
        // Of another channel.
        (0x2000 | 2 << 27, [0x3FFF, 0x2000, 0]),
    ] {
        let mut b = ready();
        b.set(reg::OFR[2], ofr);
        let results = [16383.0, 8192.0, 0.0].map(|code| converts(&mut b, code));
        assert_eq!(results, expected, "{ofr:#x}");
    }
    let mut b = ready();
    b.volts("PC0", 0.0).regular(&[1]).set(reg::OFR[0], half | SSAT | USAT).command(ADSTART);
    let what = "SSAT together with USAT in ADC1_OFRy";
    assert_eq!(b.fault(Time::from_us(3)), what);
}

/// Table 313 takes the offset off data that are left-aligned, and has its bits
/// below them at 0. "The offset value must be lower than the maximum conversion
/// value".
#[test]
fn an_offset_is_aligned_to_the_resolution() {
    for (res, bits, code) in [(1, 0x3FFC_u32, 0x300), (2, 0x3FF0, 0xC0), (3, 0x3FC0, 0x30)] {
        let mut b = ready();
        b.set(reg::CFGR1, CFGR1_RESET | res << 2).set(reg::OFR[0], 0x400 | 1 << 27);
        assert_eq!(converts(&mut b, 4096.0), code);
        let what = "an offset in ADC1_OFRy with bits outside its resolution";
        let lowest = bits & bits.wrapping_neg();
        for (offset, is_refused) in [(lowest, false), (lowest >> 1, true), (0x4000, true)] {
            b.set(reg::OFR[0], offset | 1 << 27).command(ADSTART);
            if is_refused {
                assert_eq!(b.fault(Time::from_us(3)), what);
                b.command(ADSTP);
                break;
            }
            b.result();
        }
    }
}

/// Section 33.6.15: with several offsets for a channel, that of the lowest y
/// counts. "An offset … can be applied to a channel by programming a value
/// different from 0".
#[test]
fn the_lowest_offset_register_of_a_channel_counts() {
    let mut b = ready();
    b.set(reg::OFR[0], 1 << 27).set(reg::OFR[1], 0x100 | 1 << 27).set(reg::OFR[3], 1 | 1 << 27);
    assert_eq!(converts(&mut b, 4096.0), 0xF00);
}

/// "Gain compensation": the data × GCOMPCOEFF / 4096, rounded, and LSHIFT
/// shifts the result.
#[test]
fn the_gain_multiplies_and_lshift_shifts() {
    for (coefficient, lshift, expected) in
        [(4096, 0, 0x1000), (2048, 0, 0x800), (0x3FFF, 0, 0x3FFF), (4097, 3, 0x8008), (0, 0, 0)]
    {
        let mut b = ready();
        b.set(reg::GCOMP, GCOMP | coefficient).set(reg::CFGR2, lshift << 28);
        assert_eq!(converts(&mut b, 4096.0), expected);
    }
    // 3 × 0.5 + 0.5, down.
    let mut b = ready();
    b.set(reg::GCOMP, GCOMP | 2048);
    assert_eq!(converts(&mut b, 3.0), 2);
    // The coefficient has no effect with GCOMP clear.
    b.set(reg::GCOMP, 2048);
    assert_eq!(converts(&mut b, 4096.0), 0x1000);
}

/// Have channel 0 of the GPDMA read ADC_DR `items` times, for table 137's
/// request 0, adc1_dma.
fn serve(b: &mut Bench, items: u32) {
    const HALVES: u32 = DINC | 0b01 | 0b01 << 16;
    b.or(AHB1ENR, 1).us(1);
    for word in 0..4 {
        b.put(SRAM1 + 4 * word, 0);
    }
    b.put(GPDMA1 + channel::TR1, HALVES).put(GPDMA1 + channel::TR2, 0);
    b.put(GPDMA1 + channel::BR1, 2 * items);
    b.put(GPDMA1 + channel::SAR, ADC + reg::DR).put(GPDMA1 + channel::DAR, SRAM1);
    b.put(GPDMA1 + channel::CR, CHANNEL);
}

fn halves(b: &mut Bench, count: u32) -> Vec<u32> {
    (0..count).map(|index| b.mcu.read(SRAM1 + 2 * index, Size::Half).unwrap()).collect()
}

/// Section 33.4.26: "a DMA request is generated after each conversion of a
/// channel".
#[test]
fn each_conversion_requests_a_transfer() {
    let mut b = ready();
    serve(&mut b, 4);
    b.four().regular(&[1, 2, 3, 4]).set(reg::CFGR1, CFGR1_RESET | DMA_CIRCULAR);
    b.command(ADSTART).us(10);
    assert_eq!(halves(&mut b, 4), [0x400, 0x800, 0xC00, 0x1000]);
    assert_eq!(b.get(reg::ISR) & (EOC | EOS | OVR), EOS);
    // Injected conversions make none.
    b.injected(&[1], 0).command(JADSTART).us(3);
    assert_eq!(b.rises("ADC1_DMA").len(), 4);
}

/// DMNGT of 01: the ADC "stops generating DMA requests once the DMA has reached
/// the last DMA transfer", "The content of the ADC data register is frozen" and
/// "Any ongoing conversion is aborted with partial result discarded". With 11
/// it goes on.
#[test]
fn the_dmas_last_item_ends_the_conversions_in_one_shot_mode() {
    for dmngt in [DMA_ONE_SHOT, DMA_CIRCULAR] {
        let mut b = ready();
        serve(&mut b, 3);
        b.four().regular(&[1, 2]).set(reg::CFGR1, CFGR1_RESET | CONT | dmngt);
        b.command(ADSTART).us(30);
        assert_eq!(halves(&mut b, 4), [0x400, 0x800, 0x400, 0]);
        let is_one_shot = dmngt == DMA_ONE_SHOT;
        assert_eq!(b.get(reg::ISR) & (OVR | EOC), if is_one_shot { 0 } else { OVR | EOC });
        assert_eq!(b.get(reg::DR), if is_one_shot { 0x400 } else { 0x800 });
        // DMNGT cleared starts it over.
        b.command(ADSTP).set(reg::ISR, FLAGS);
        let what = "a start of ADC1 by software after the DMA's last item, with DMNGT still in \
                    one-shot mode";
        if is_one_shot {
            let cfgr1 = b.get(reg::CFGR1);
            b.set(reg::CFGR1, cfgr1 & !CONT);
            assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
            b.command(ADSTP);
        }
        b.set(reg::CFGR1, CFGR1_RESET);
        for _ in 0..8 {
            b.get(reg::DR);
        }
        assert_eq!(b.converted(1), [0x400]);
    }
}

/// With an overrun "because the DMA cannot serve the DMA transfer request in
/// time, the ADC stops generating DMA requests", which "are blocked until the
/// software clears the OVR bit".
#[test]
fn an_overrun_stops_the_dma_requests() {
    let mut b = ready();
    b.four().regular(&[1]).set(reg::CFGR1, CFGR1_RESET | CONT | DMA_CIRCULAR).command(ADSTART);
    b.us(20);
    assert_eq!((b.get(reg::ISR) & OVR, b.rises("ADC1_DMA").len()), (OVR, 1));
    assert_eq!(b.went("ADC1_DMA", Level::Low).len(), 2);
    b.set(reg::ISR, OVR).cycles(1);
    assert_eq!(b.rises("ADC1_DMA").len(), 2);
}

/// Results that the FIFO has besides that of the DMA's last item are lost, and
/// triggers after it convert nothing.
#[test]
fn nothing_follows_the_dmas_last_item_in_one_shot_mode() {
    let mut b = ready();
    b.four().regular(&[1, 2]).set(reg::CFGR1, CFGR1_RESET | DMA_ONE_SHOT | BY_TIM6).tim6(160);
    b.command(ADSTART).run().us(15);
    serve(&mut b, 1);
    b.us(20);
    assert_eq!(halves(&mut b, 2), [0x400, 0]);
    assert_eq!((b.get(reg::ISR) & EOC, b.get(reg::DR), b.get(reg::DR)), (0, 0x400, 0x400));
    assert_eq!(b.get(reg::CR) & ADSTART, ADSTART);
}

/// RM0456 rev 7 section 33.4.27: with DMNGT at 10 the "16 least significant
/// bits of the regular data register" go to the MDF, as signed samples, and
/// "the transfer resets the EOC flag". Filter 1 has them by its DATSRC of 10.
#[test]
fn the_mdf_takes_the_results() {
    const MDF1: u32 = 0x4002_5000;
    let (one, adcitf1) = (mdf::reg::FILTER, 0b10);
    let mut b = ready();
    b.or(0x4602_0C88, 1 << 3).put(MDF1 + mdf::reg::CKGCR, mdf::CKGDEN).us(1);
    // A Sinc1 that decimates by 4, without the other filters.
    b.put(MDF1 + one + mdf::reg::DFLTCICR, 3 << 8 | 1 << 4 | adcitf1);
    b.put(MDF1 + one + mdf::reg::DFLTRSFR, 0x81).put(MDF1 + one + mdf::reg::DFLTCR, 1).us(1);
    b.four().regular(&[1, 2, 3, 4]).set(reg::OFR[0], 0x3500 | 1 << 27);
    b.set(reg::CFGR1, CFGR1_RESET | MDF).command(ADSTART);
    b.cycles(LATENCY + 4 * CONVERSION);
    assert_eq!(b.get(reg::ISR) & (EOC | EOS | OVR), EOS);
    b.us(1);
    let sum = 0x400 - 0x3500 + 0x800 + 0xC00 + 0x1000;
    let sample = b.mcu.read(MDF1 + one + mdf::reg::DFLTDR, Size::Word).unwrap();
    assert_eq!(sample as i32 >> 8, sum);
    // ADC_DR keeps the last, and the ADC does not overrun.
    assert_eq!(b.get(reg::DR), 0x1000);
    b.set(reg::ISR, EOS);
    for _ in 0..3 {
        b.command(ADSTART).cycles(LATENCY + 4 * CONVERSION);
    }
    assert_eq!(b.get(reg::ISR) & OVR, 0);
}
