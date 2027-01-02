//! Tests of automatic status-polling mode.

use super::*;

/// Set the interface up to poll a status register of the memory, against
/// `value` under `mask`, with `bits` in OCTOSPI_CR.
fn poll(b: &mut Bench, mask: u32, value: u32, interval: u32, bits: u32) {
    b.format(ccr(1, 0, 1), 0).set(reg::DLR, 0);
    b.set(reg::PSMKR, mask).set(reg::PSMAR, value).set(reg::PIR, interval);
    b.set(reg::CR, EN | POLLING << 28 | bits).set(reg::IR, 0x05);
}

/// The interface reads the status until the memory is ready, and stops there
/// with APMS.
///
/// RM0456 rev 7 section 28.4.10: "If APMS is set in OCTOSPI_CR, the operation
/// stops and BUSY goes to 0 as soon as a match is detected." W25Q16JV datasheet
/// revision H page 62: a sector erase takes up to 400 ms.
#[test]
fn polling_ends_as_the_memory_has_finished_an_erase() {
    let mut b = bench();
    b.instruct(0x06).format(ccr(1, 1, 0), 0).set(reg::IR, 0x20).set(reg::AR, 0x1000).complete();
    let from = b.now();
    poll(&mut b, 1, 0, 1000, APMS | SMIE);
    b.pass(Time::from_ms(399));
    assert_eq!(b.get(reg::SR) & (SMF | BUSY), BUSY);
    assert!(!b.interrupt());
    // 1000 cycles of CLK at 2 MHz, and the read.
    assert!((775..=799).contains(&b.commands(from)), "{}", b.commands(from));
    b.pass(Time::from_ms(2));
    assert_eq!(b.get(reg::SR) & (SMF | BUSY | TCF), SMF);
    assert!(b.interrupt());
    b.set(reg::FCR, SMF);
    assert_eq!(b.get(reg::SR) & SMF, 0);
    let memory = b.flash.memory(&mut b.mcu.sim);
    assert_eq!(memory[0x0FFF..0x1001], [image()[0x0FFF], 0xFF]);
    b.clean();
}

/// Without APMS it goes on after a match, every INTERVAL cycles of CLK, until
/// an abort.
///
/// RM0456 rev 7 section 28.4.10: "Otherwise, BUSY stays at 1 and the periodic
/// accesses continue until there is an abort". Section 28.7.13.
#[test]
fn polling_goes_on_after_a_match_without_apms() {
    let mut b = bench();
    let from = b.now();
    poll(&mut b, 1, 0, 40, 0);
    b.until(SMF).pass(Time::from_us(200));
    assert_eq!(b.get(reg::SR) & BUSY, BUSY);
    let ncs = b.edges(b.ncs, from);
    assert!(ncs.len() > 6);
    // From a rise to the next fall: 40 cycles of CLK, of two cycles each.
    assert_eq!((ncs[2].0 - ncs[1].0) / 2, 40);
    b.set(reg::FCR, SMF).set(reg::CR, EN | POLLING << 28 | ABORT).pass(Time::from_us(5));
    assert_eq!(b.get(reg::SR) & !FTF, TCF);
    let commands = b.commands(from);
    b.pass(Time::from_us(200));
    assert_eq!(b.commands(from), commands);
}

/// OCTOSPI_DR has the status, unmasked, and reading it clears FTF, which each
/// read of the status sets. FLEVEL is 0.
///
/// RM0456 rev 7 section 28.4.10: "The content of this register is not affected
/// by the masking used in the matching logic", and section 28.7.6.
#[test]
fn the_data_register_has_the_latest_status() {
    let mut b = bench();
    b.instruct(0x06);
    poll(&mut b, 1, 0, 100, 0);
    assert_eq!(b.get(reg::SR) & FTF, 0);
    let fault = b.mcu.read(OCTOSPI1 + reg::DR, Size::Word).unwrap_err();
    assert_eq!(what(fault), "an OCTOSPI's or HSPI's DR before the first status was read");
    b.until(FTF);
    assert_eq!(b.get(reg::SR) >> 8, 0);
    assert_eq!(b.get(reg::DR), 0b10);
    assert_eq!(b.get(reg::SR) & FTF, 0);
    assert_eq!(b.get(reg::DR), 0b10, "it stays");
    b.until(FTF);
}

/// PMM has the status match if all of the unmasked bits do, or any.
///
/// RM0456 rev 7 section 28.4.10. The status is 02h, and the memory repeats it
/// for as long as it is read, so four bytes have it four times.
#[test]
fn pmm_matches_all_unmasked_bits_or_any() {
    for (mask, value, bits, bytes, matches) in [
        (0b11, 0b10, 0, 1, true),
        (0b11, 0b11, 0, 1, false),
        (0b11, 0b11, PMM, 1, true),
        (0b11, 0b01, PMM, 1, false),
        (0b01, 0b01, 0, 1, false),
        (0, 0, 0, 1, true),
        (0, 0, PMM, 1, false),
        (0xFFFF_FFFF, 0x0202_0202, 0, 4, true),
        // "If more data is requested in OCTOSPI_DLR, it is ignored."
        (0xFFFF_FFFF, 0x0202_0202, 0, 9, true),
        (0xFFFF_FFFF, 0x0202_0202, 0, 3, false),
    ] {
        let mut b = bench();
        b.instruct(0x06).set(reg::PSMKR, mask).set(reg::PSMAR, value);
        b.format(ccr(1, 0, 1), 0).set(reg::DLR, bytes - 1).set(reg::PIR, 0x4000);
        b.set(reg::CR, EN | POLLING << 28 | bits).set(reg::IR, 0x05).until(FTF);
        assert_eq!(b.get(reg::SR) & SMF != 0, matches, "{mask:#x} {value:#x} {bits:#x} {bytes}");
        assert_eq!(b.sampled(Time::ZERO).len(), 16 + 8 * bytes.min(4) as usize);
    }
}
