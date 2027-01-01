//! Tests of the registers, of what protects them, and of RCC.

use super::*;

/// RM0456 rev 7 section 40.8: the bits that are not read-only.
#[test]
fn the_registers_keep_what_they_get() {
    let mut b = bench();
    for (offset, value) in [
        (reg::CKGCR, 0x7F0F_0174),
        (reg::SITFCR, 0x1036),
        (reg::BSMXCR, 1),
        (reg::DFLTCR, 0xFF0_2146),
        (reg::DFLTCICR, 0x0101_FF71),
        (reg::DFLTRSFR, 0x391),
        (reg::DFLTIER, 0x3E03),
        (reg::SADCR, 0x378E),
        (reg::SADCFGR, 0x1FFF_7779),
    ] {
        b.set(offset, value);
        assert_eq!(b.get(offset), value, "{offset:#x}");
        b.set(offset, 0);
        assert_eq!(b.get(offset), 0, "{offset:#x}");
    }
}

/// "All the ADF registers must be accessed either in word (32-bit) or half-word
/// (16-bit) formats" (RM0456 rev 7 section 40.8).
#[test]
fn a_half_word_leaves_the_other_half() {
    let mut b = bench();
    let half = |b: &mut Bench, offset, value| {
        b.mcu.write(ADF1 + offset, Size::Half, value).unwrap();
    };
    half(&mut b, reg::DFLTCICR, 0x0F40);
    half(&mut b, reg::DFLTCICR + 2, 0x0010);
    assert_eq!(b.get(reg::DFLTCICR), 0x0010_0F40);
    assert_eq!(b.mcu.read(ADF1 + reg::DFLTCICR + 2, Size::Half).unwrap(), 0x10);
    // DFLTEN reads as 0, and stays set.
    b.start(HALF, LF).filter(SINC5, BARE, 0).pass(10);
    half(&mut b, reg::DFLTCR + 2, 0);
    b.pass(10);
    assert!(b.is_running());
    let fault = b.mcu.read(ADF1 + reg::CKGCR, Size::Byte).unwrap_err();
    assert_eq!(what(fault), "an access to a register of an MDF or ADF that is of a byte");
}

#[test]
fn reserved_bits_and_values_are_refused() {
    for (offset, value) in [
        (reg::GCR, 2),
        (reg::CKGCR, 1 << 7),
        (reg::SITFCR, 1 << 3),
        (reg::BSMXCR, 1 << 5),
        (reg::DFLTCR, 1 << 7),
        (reg::DFLTCICR, 1 << 2),
        (reg::DFLTRSFR, 1 << 1),
        (reg::DLYCR, 1 << 7),
        (reg::DFLTIER, 1 << 3),
        (reg::SADCR, 1 << 6),
        (reg::SADCFGR, 1 << 15),
    ] {
        assert_eq!(bench().refused(offset, value), RESERVED, "{offset:#x}");
    }
    let scale = "a reserved gain of a digital filter (DFLTxCICR SCALE)";
    assert_eq!(bench().refused(reg::DFLTCICR, 0x19 << 20), scale);
    assert_eq!(bench().refused(reg::DFLTCICR, 0x30 << 20), scale);
    let stream = "a reserved bitstream of an ADF (ADF_BSMX0CR BSSEL)";
    assert_eq!(bench().refused(reg::BSMXCR, 2), stream);
}

/// What the enable bits start the blocks with has to be valid.
#[test]
fn a_block_does_not_start_with_a_reserved_configuration() {
    let clocked = |ckgcr| {
        let mut b = bench();
        b.set(reg::CKGCR, ckgcr).pass(5);
        b
    };
    let sth = "a threshold of a serial interface of less than 4 (SITFxCR STH)";
    assert_eq!(clocked(QUARTER).refused(reg::SITFCR, 3 << 8 | 1 << 4 | 1), sth);
    let source = "a reserved clock of a serial interface (SITFxCR SCKSRC)";
    assert_eq!(clocked(QUARTER).refused(reg::SITFCR, LF | 2 << 1), source);
    // RM0456 rev 7 table 393.
    let slow = "a processing clock that is less than twice the clock of a serial interface in the \
                LF_MASTER SPI mode, or less than four times in the normal one";
    assert_eq!(clocked(HALF & !CCKDIV).refused(reg::SITFCR, LF), slow);
    assert_eq!(clocked(QUARTER & !CCKDIV | 2 << 16).refused(reg::SITFCR, SPI), slow);
    clocked(QUARTER).set(reg::SITFCR, SPI);
    let cic = "a reserved CIC filter of the ADF (ADF_DFLT0CICR CICMOD)";
    assert_eq!(clocked(HALF).refused(reg::DFLTCR, 1), cic);
    let mut b = clocked(HALF);
    let adc = "the ADC as the source of the ADF, which the chip does not connect";
    assert_eq!(b.set(reg::DFLTCICR, SINC5 | 2).refused(reg::DFLTCR, 1), adc);
    let hysteresis = "the hysteresis of a SAD with SADMOD at 1x (ADF_SADCR HYSTEN)";
    assert_eq!(clocked(HALF).refused(reg::SADCR, 2 << 12 | 1 << 7 | 1), hysteresis);
    let mut b = clocked(HALF);
    let threshold = "a reserved threshold of a SAD (ADF_SADCFGR SNTHR)";
    assert_eq!(b.set(reg::SADCFGR, 10).refused(reg::SADCR, 1), threshold);
    clocked(HALF).set(reg::DFLTCICR, SINC5 | 1).set(reg::DFLTCR, 1);
    for sadcr in [2 << 12, 1 << 12 | 1 << 7, 1 << 7] {
        clocked(HALF).set(reg::SADCFGR, 9).set(reg::SADCR, sadcr | 1);
    }
}

/// RM0456 rev 7 section 40.4.5: "The adf_proc_ck must be enabled (by CKGDEN =
/// 1) before enabling other blocks".
#[test]
fn the_blocks_need_the_clock_generator() {
    let needs = "enabling a block of an MDF or ADF without its processing clock (CKGDEN)";
    assert_eq!(bench().refused(reg::SITFCR, LF), needs);
    assert_eq!(bench().refused(reg::SADCR, 1), needs);
    assert_eq!(bench().set(reg::DFLTCICR, SINC5).refused(reg::DFLTCR, 1), needs);
    assert_eq!(bench().refused(reg::GCR, 1), needs);
    let mut b = listening(HALF, LF);
    let enabled = "clearing CKGDEN of an MDF or ADF with an interface, a filter, a detector or its \
                   SAD enabled";
    assert_eq!(b.refused(reg::CKGCR, 0), enabled);
    let mut b = bench();
    b.set(reg::CKGCR, 99 << 24 | CKGDEN).pass(100).set(reg::SADCR, 1);
    assert_eq!(b.refused(reg::CKGCR, 0), enabled);
}

/// RM0456 rev 7 section 40.4.5: CKGACTIVE follows CKGDEN after "two periods of
/// adf_hclk and two periods of adf_proc_ck", and so do the flags of the blocks.
/// The HAL clears CKGDEN without waiting for them.
#[test]
fn the_blocks_end_before_a_clock_that_stops_after_them() {
    let mut b = listening(HALF, LF);
    b.filter(SINC5, BARE, 1).set(reg::SADCR, 1).pass(100);
    b.set(reg::SADCR, 0).set(reg::DFLTCR, 0).set(reg::SITFCR, LF & !1);
    assert_ne!(b.get(reg::SITFCR) & ACTIVE, 0);
    b.set(reg::CKGCR, HALF & !CKGDEN).pass(100);
    for offset in [reg::SADCR, reg::DFLTCR, reg::BSMXCR, reg::SITFCR, reg::CKGCR] {
        assert_eq!(b.get(offset) & ACTIVE, 0, "{offset:#x}");
    }
    // And they start again.
    b.start(HALF, LF);
    assert_eq!(b.get(reg::SITFCR), ACTIVE | LF);
}

/// RM0456 rev 7 table 401: the fields that are protected while an ACTIVE flag
/// is set.
#[test]
fn an_active_block_keeps_its_configuration() {
    let mut b = listening(HALF, LF);
    b.filter(SINC5, BARE, 0).set(reg::SADCFGR, 1).set(reg::SADCR, 1 << 12 | 1).pass(10);
    b.set(reg::CKGCR, 0x7F0F_2110 | HALF | CCK1DIR);
    assert_eq!(b.get(reg::CKGCR), ACTIVE | HALF);
    b.set(reg::SITFCR, SPI | 2);
    assert_eq!(b.get(reg::SITFCR), ACTIVE | LF);
    b.set(reg::BSMXCR, 1);
    assert_eq!(b.get(reg::BSMXCR), ACTIVE);
    b.set(reg::DFLTCR, 0xFF0_0047);
    assert_eq!(b.get(reg::DFLTCR), ACTIVE | filter::DFLTRUN);
    b.set(reg::DFLTRSFR, 0);
    assert_eq!(b.get(reg::DFLTRSFR), BARE);
    // But for SCALE.
    b.set(reg::DFLTCICR, 2 << 20 | 0xFF << 8 | 4 << 4).pass(10);
    assert_eq!(b.get(reg::DFLTCICR), 2 << 20 | SINC5);
    b.set(reg::SADCFGR, 2);
    assert_eq!(b.get(reg::SADCFGR), 1);
    b.set(reg::SADCR, 1);
    assert_eq!(b.get(reg::SADCR), ACTIVE | 1 << 12 | 1);
}

/// "The delay between a transition on CKGDEN and a transition on CKGACTIVE is
/// two periods of AHB clock and two periods of adf_proc_ck", and so for the
/// others (RM0456 rev 7 section 40.8).
#[test]
fn an_active_flag_follows_its_enable_bit() {
    for (offset, on) in
        [(reg::CKGCR, 99 << 24 | CKGDEN), (reg::SITFCR, SPI), (reg::DFLTCR, 1), (reg::SADCR, 1)]
    {
        let mut b = bench();
        // A processing clock of 40 kHz, whose period is 25 us.
        if offset != reg::CKGCR {
            b.set(reg::CKGCR, 99 << 24 | CKGDEN).pass(100).set(reg::DFLTCICR, SINC5);
        }
        for is_on in [true, false] {
            b.set(offset, if is_on { on } else { on & !1 });
            assert_eq!(b.get(offset) & ACTIVE != 0, !is_on);
            b.pass(48);
            assert_eq!(b.get(offset) & ACTIVE != 0, !is_on, "{offset:#x}");
            b.pass(30);
            assert_eq!(b.get(offset) & ACTIVE != 0, is_on, "{offset:#x}");
        }
        b.set(offset, on);
        let hurried = b.refused(offset, on & !1);
        let expected = "a change of an enable bit of an MDF or ADF before its ACTIVE flag has followed the last";
        assert_eq!(hurried, expected);
    }
}

/// RM0456 rev 7 section 11.8.31, and the kernel clocks of section 11.8.48.
#[test]
fn rcc_clocks_and_resets_the_adf() {
    let mut b = listening(HALF, LF);
    let stops = "stopping the clock of an MDF or ADF with CKGDEN set";
    let ahb3enr = read(&mut b.mcu, rcc::AHB3ENR);
    assert_eq!(what(write(&mut b.mcu, rcc::AHB3ENR, ahb3enr & !ADF1EN).unwrap_err()), stops);
    write(&mut b.mcu, AHB3RSTR, ADF1EN).unwrap();
    b.pass(1);
    write(&mut b.mcu, AHB3RSTR, 0).unwrap();
    assert_eq!((b.get(reg::CKGCR), b.get(reg::SITFCR)), (0, 0x1F00));
    assert_eq!(b.pad_level("PB3"), Level::Floating);
    write(&mut b.mcu, rcc::AHB3ENR, ahb3enr & !ADF1EN).unwrap();
    let fault = b.mcu.read(ADF1 + reg::CKGCR, Size::Word).unwrap_err();
    assert_eq!(what(fault), "an MDF or ADF with its clock disabled in RCC");
}

/// The ADF works from HCLK too.
#[test]
fn hclk_can_be_the_kernel_clock() {
    let mut b = bench_on(0);
    b.microphone("PB3", |_| [true, true]);
    b.start(HALF, LF).filter(SINC5, BARE, 4 << 20);
    assert_eq!(b.samples(3), [FULL; 3]);
}

/// Two periods of HCLK are in that delay, which at 4 MHz are as long as those
/// of a processing clock that is not divided.
#[test]
fn an_active_flag_waits_for_hclk_too() {
    let mut b = bench();
    b.set(reg::CKGCR, CKGDEN);
    pass(&mut b.mcu, Time::from_ns(750));
    assert_eq!(b.get(reg::CKGCR), CKGDEN);
    pass(&mut b.mcu, Time::from_ns(250));
    assert_eq!(b.get(reg::CKGCR), ACTIVE | CKGDEN);
}
