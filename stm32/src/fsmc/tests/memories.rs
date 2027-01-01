//! Tests of the FSMC with memories on its pins, at an HCLK of 160 MHz.

use microsim_parts::memory::as6c62256::{self, Ram};
use microsim_parts::memory::at27c1024;

use super::*;
use crate::rcc::u5::pll_tests::to_160_mhz;

/// The chip at 160 MHz, without the drivers of the test on the data bus.
fn fast() -> Bench {
    let mut b = bench();
    b.mcu = to_160_mhz(b.mcu);
    b
}

/// An AS6C62256-55 of 32 Kbytes on D0 to D7 and NE1.
fn with_sram() -> (Bench, Ram) {
    let mut b = fast();
    let pins = as6c62256::Pins {
        address: std::array::from_fn(|bit| b.net(ADDRESS[bit])),
        data: std::array::from_fn(|bit| b.net(DATA[bit])),
        ce: b.net(NE[0]),
        oe: b.net(NOE),
        we: b.net(NWE),
    };
    let rails = b.mcu.rails;
    let mut part = b.mcu.sim.component_build("U2", Some("AS6C62256")).on(rails);
    let ram = as6c62256::add(&mut part, pins, as6c62256::Timing::AS6C62256_55);
    drop(part);
    (b, ram)
}

/// FMC_BTR1 for it: an address setup of 12.5 ns, and a data phase of 62.5 ns,
/// of which a read needs tAA of 55 ns and tsu(Data_NOE) of 15 ns in both. NE
/// and NOE are high for 25 ns after an access, in which the memory lets go of
/// the bus within 20 ns.
const SLOW: u32 = times([2, 15, 10, 0], 3);

/// RM0456 rev 7 section 27.4.1 on a memory of 8 bits, in the modes 1 and A.
#[test]
fn an_sram_keeps_what_is_written_to_it() {
    for (mode, bwtr) in [(0, TIMES_RESET), (EXTMOD, SLOW)] {
        let (mut b, ram) = with_sram();
        b.bank(1, bcr(SRAM) & !MWID | mode, SLOW, bwtr);
        let read = b.run(&[
            Write(Size::Word, WINDOW, 0x7654_3210),
            Write(Size::Half, WINDOW + 0x7FFE, 0xBEEF),
            Write(Size::Byte, WINDOW + 1, 0x5A),
            Read(Size::Word, WINDOW),
            Read(Size::Half, WINDOW + 0x7FFE),
            Read(Size::Byte, WINDOW + 3),
            // The next 32 Kbytes are the same ones.
            Read(Size::Byte, WINDOW + 0x8002),
        ]);
        assert_eq!(read[3..], [0x7654_5A10, 0xBEEF, 0x76, 0x54]);
        let memory = ram.memory(&mut b.mcu.sim);
        assert_eq!(memory[..5], [Some(0x10), Some(0x5A), Some(0x54), Some(0x76), None]);
        assert_eq!(memory[0x7FFE..], [Some(0xEF), Some(0xBE)]);
        assert_eq!(b.findings(), []);
    }
}

/// A data phase that is too short for the memory reads what is not there yet.
#[test]
fn an_sram_that_is_read_too_fast_is_a_finding() {
    let (mut b, _) = with_sram();
    b.bank(1, bcr(SRAM) & !MWID, SLOW, TIMES_RESET);
    b.run(&[Write(Size::Byte, WINDOW, 0x5A)]);
    assert_eq!(b.findings(), []);
    for kind in [FindingKind::UnknownInput, FindingKind::FloatingInput, FindingKind::SetupTime] {
        b.mcu.sim.allow(kind);
    }
    // The data come 55 ns after the address. They are read after 62.5 ns,
    // which is less than tsu(Data_NOE) later, or after 31.25 ns.
    for (datast, kind) in [(8, FindingKind::SetupTime), (3, FindingKind::UnknownInput)] {
        b.bank(1, bcr(SRAM) & !MWID, times([2, 15, datast, 0], 3), TIMES_RESET);
        b.run(&[Read(Size::Byte, WINDOW)]);
        let findings = b.findings();
        assert!(!findings.is_empty());
        assert!(findings.iter().all(|&finding| finding == (kind, BY)), "{findings:?}");
    }
}

/// A write pulse of 12.5 ns is too short for a memory that needs 45 ns.
#[test]
fn an_sram_that_is_written_too_fast_is_a_finding_of_it() {
    let (mut b, _) = with_sram();
    b.mcu.sim.allow(FindingKind::PulseDuration);
    b.mcu.sim.allow(FindingKind::SetupTime);
    b.bank(1, bcr(SRAM) & !MWID, times([8, 15, 2, 0], 3), TIMES_RESET);
    b.run(&[Write(Size::Byte, WINDOW, 0x5A)]);
    assert!(b.findings().iter().any(|finding| finding.0 == FindingKind::PulseDuration));
}

/// An AT27C1024 on bank 2, which reads as a NOR flash of 16 bits. The
/// controller "reads the entire 16-bit memory word and uses only the required
/// byte" (section 27.4.1).
#[test]
fn a_rom_of_16_bits_is_read_in_mode_2_and_c() {
    let mut b = fast();
    let pins = at27c1024::Pins {
        address: std::array::from_fn(|bit| b.net(ADDRESS[bit])),
        data: std::array::from_fn(|bit| b.net(DATA[bit])),
        ce: b.net(NE[1]),
        oe: b.net(NOE),
    };
    let words: Vec<u16> = (0..at27c1024::WORDS).map(|n| ((n * 0x9E37) >> 3) as u16).collect();
    let rails = b.mcu.rails;
    let mut part = b.mcu.sim.component_build("U2", Some("AT27C1024")).on(rails);
    at27c1024::add(&mut part, pins, at27c1024::Timing::AT27C1024_45, words.clone());
    drop(part);
    let window = WINDOW + BANK_SIZE;
    let word = |index: usize| u32::from(words[index]);
    for (mode, btr) in [(0, times([2, 15, 8, 0], 3)), (EXTMOD, times([4, 15, 6, 0], 3) | 2 << 28)] {
        b.bank(2, bcr(NOR) | mode, btr, btr);
        // FMCEN is in FMC_BCR1 alone.
        b.poke(FMC + reg::BCR1, BCR_RESET[0] & !MBKEN | FMCEN);
        let read = b.run(&[
            Read(Size::Word, window + 0x1234),
            Read(Size::Half, window + 0x1_FFFE),
            Read(Size::Byte, window + 0x1234),
            Read(Size::Byte, window + 0x1235),
        ]);
        let first = word(0x91A);
        let expected = [first | word(0x91B) << 16, word(0xFFFF), first & 0xFF, first >> 8];
        assert_eq!(read, expected);
        assert_eq!(b.findings(), []);
    }
}

/// DS13086 rev 10 table 128: tsu(Data_NOE) is 15 ns.
#[test]
fn data_has_to_be_there_15_ns_before_noe_rises() {
    for (early, findings) in [(16, vec![]), (14, vec![(FindingKind::SetupTime, BY)])] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.bank(1, bcr(SRAM), times([1, 15, 4, 0], 0), TIMES_RESET);
        let data = b.data;
        b.ops_write(&[Read(Size::Half, WINDOW)]);
        let ne = b.net(NE[0]);
        while b.mcu.nets().level(ne) != Level::Low {
            b.step();
        }
        for driver in data {
            b.mcu.sim.drive(driver, Drive::High);
        }
        let falls = b.mcu.nets().history(ne).last().unwrap().0;
        b.pass(falls + CYCLE * 5 - Time::from_ns(early) - b.now());
        b.mcu.sim.drive(data[3], Drive::Low);
        b.pass(CYCLE);
        for driver in data {
            b.mcu.sim.drive(driver, Drive::HighZ);
        }
        b.pass(CYCLE * 40);
        assert_eq!(b.findings(), findings);
        assert_eq!(b.peek(MAILBOX + 24), 0xFFF7);
    }
}
