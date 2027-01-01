//! Tests of DCACHE1 on a whole STM32U545, in front of a W25Q16JV on OCTOSPI1:
//! see [`crate::octospi::tests`].

use microsim_core::sim::Time;
use microsim_core::{ComponentFault, Fault};

use super::*;
use crate::octospi::tests::{Bench, READER, WINDOW, bench, ccr, chip, what, word};
use crate::octospi::{self, reg as ospi};
use crate::rcc::u5::tests::{of, pass};
use crate::{Config, stm32u595};

/// RM0456 rev 7 table 6, and RCC_AHB1ENR (section 11.8.30).
const DCACHE1: u32 = 0x4003_1400;
const AHB1ENR: u32 = 0x4602_0C88;
/// DCACHE1's interrupt: section 22 table 186.
const IRQ: u32 = 111;
const ERASED: u32 = u32::MAX;

impl Bench {
    fn cache_write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(DCACHE1 + offset, Size::Word, value)
    }

    fn cache_set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.cache_write(offset, value).unwrap();
        self
    }

    fn cache_get(&mut self, offset: u32) -> u32 {
        self.peek(DCACHE1 + offset)
    }

    fn cache_refused(&mut self, offset: u32, value: u32) -> String {
        what(self.cache_write(offset, value).unwrap_err())
    }

    fn cache_requests(&mut self) -> bool {
        self.pass(Time::from_us(1));
        self.mcu.chip.io.interrupts(self.mcu.cycles()).contains(IRQ)
    }

    /// Erase the memory's sector at 0, out of memory-mapped mode and back in.
    fn sector_erase(&mut self) {
        self.set(ospi::CR, octospi::EN | octospi::ABORT).pass(Time::from_us(5));
        self.set(ospi::FCR, 2).set(ospi::CR, octospi::EN);
        self.instruct(0x06).format(ccr(1, 1, 0), 0).set(ospi::IR, 0x20).set(ospi::AR, 0);
        self.complete().pass(Time::from_ms(401)).map(0);
    }

    /// Have the core read a word that the cache would give other data for.
    #[track_caller]
    fn is_stale(&mut self, address: u32) {
        self.reads_start(Size::Word, &[address]);
        assert_eq!(what(self.stops(Time::from_us(100))), STALE);
    }
}

/// The board with the cache enabled and the memory mapped.
fn cached() -> Bench {
    let mut b = bench();
    b.map(0).cache_set(reg::CR, EN);
    b
}

/// It is invalid and off after a reset.
///
/// RM0456 rev 7 section 9.4.2: "making the DCACHE busy (DCACHE_SR = 0x0000
/// 0001)", and after that "DCACHE_SR = 0x0000 0002".
#[test]
fn a_reset_invalidates_it() {
    let mut mcu = chip(READER);
    assert_eq!(mcu.read(DCACHE1 + reg::SR, Size::Word).unwrap(), BUSYF);
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(mcu.read(DCACHE1 + reg::SR, Size::Word).unwrap(), BSYENDF);
    assert_eq!(mcu.read(DCACHE1 + reg::CR, Size::Word).unwrap(), 0);
}

/// CACHEINV invalidates all lines, and clears itself. BSYENDF requests the
/// interrupt with BSYENDIE.
///
/// RM0456 rev 7 section 9.4.8 and table 93.
#[test]
fn a_full_invalidation_ends_with_bsyendf() {
    let mut b = cached();
    b.cache_set(reg::FCR, BSYENDF).cache_set(reg::IER, BSYENDF);
    assert!(!b.cache_requests());
    b.cache_set(reg::CR, EN | CACHEINV);
    assert_eq!((b.cache_get(reg::CR), b.cache_get(reg::SR)), (EN, BUSYF));
    b.pass(Time::from_us(50));
    assert_eq!(b.cache_get(reg::SR), BSYENDF);
    assert!(b.cache_requests());
    b.cache_set(reg::FCR, BSYENDF);
    assert_eq!(b.cache_get(reg::SR), 0);
    assert!(!b.cache_requests());
}

/// The commands of a range set BUSYCMDF, and then CMDENDF, which requests the
/// interrupt with CMDENDIE.
///
/// RM0456 rev 7 section 9.4.8.
#[test]
fn a_command_ends_with_cmdendf() {
    for command in [CLEAN, INVALIDATE, CLEAN | INVALIDATE] {
        let mut b = cached();
        b.cache_set(reg::FCR, BSYENDF).cache_set(reg::IER, CMDENDF);
        b.cache_set(reg::CR, EN | command).cache_set(reg::CR, EN | command | STARTCMD);
        assert_eq!((b.cache_get(reg::CR), b.cache_get(reg::SR)), (EN | command, BUSYCMDF));
        assert!(!b.cache_requests());
        let what = b.cache_refused(reg::CR, EN);
        assert!(what.contains("while a command runs"), "{what}");
        assert!(b.cache_refused(reg::CMDRSADDRR, 0).contains("range"));
        b.pass(Time::from_us(50));
        assert_eq!(b.cache_get(reg::SR), CMDENDF);
        assert!(b.cache_requests());
        b.cache_set(reg::FCR, CMDENDF);
        assert!(!b.cache_requests());
    }
}

/// What the core reads after the memory has changed is a fault, until the cache
/// is invalidated, as the cache has the old data if the MPU has the memory
/// cacheable.
///
/// RM0456 rev 7 section 9.4.6: for a "cache read hit, the data is read from
/// cache".
#[test]
fn a_read_of_what_has_changed_since_is_a_fault() {
    type Invalidation = fn(&mut Bench);
    let none: Invalidation = |_| {};
    let full: Invalidation = |b| {
        b.cache_set(reg::CR, EN | CACHEINV);
    };
    let disabled: Invalidation = |b| {
        b.cache_set(reg::CR, 0).pass(Time::from_us(50)).cache_set(reg::CR, EN);
    };
    let range: Invalidation = |b| b.range(INVALIDATE, 0x40, 0x4F);
    let both: Invalidation = |b| b.range(CLEAN | INVALIDATE, 0x30, 0x4F);
    let clean: Invalidation = |b| b.range(CLEAN, 0x40, 0x4F);
    let before: Invalidation = |b| b.range(INVALIDATE, 0x00, 0x3F);
    let after: Invalidation = |b| b.range(INVALIDATE, 0x50, 0xFFF);
    // RTCAPBEN, PWREN and DBP, and TAMP_CR2's BKERASE, which is as a tamper:
    // table 644 has the DCACHE erased.
    let tamper: Invalidation = |b| {
        b.or(0x4602_0CA8, 1 << 21);
        b.or(0x4602_0C94, 1 << 2);
        b.mcu.write(0x4602_0828, Size::Word, 1).unwrap();
        b.mcu.write(0x4600_7C04, Size::Word, 1 << 23).unwrap();
    };
    for (index, (invalidate, is_stale)) in [
        (none, true),
        (full, false),
        (disabled, false),
        (range, false),
        (both, false),
        (clean, true),
        (before, true),
        (after, true),
        (tamper, false),
    ]
    .into_iter()
    .enumerate()
    {
        let mut b = cached();
        assert_eq!(b.reads(Size::Word, &[0x44]), [word(0x44)], "{index}");
        b.sector_erase();
        invalidate(&mut b);
        b.pass(Time::from_us(50));
        // A word that was not cached, and one of which nothing has changed.
        assert_eq!(b.reads(Size::Word, &[0x84, 0x2000]), [ERASED, word(0x2000)], "{index}");
        if is_stale {
            b.is_stale(0x44);
        } else {
            assert_eq!(b.reads(Size::Word, &[0x44]), [ERASED], "{index}");
        }
    }
}

impl Bench {
    /// Have the cache do `command` for the lines from `first` to that of
    /// `last`.
    fn range(&mut self, command: u32, first: u32, last: u32) {
        // As ST's HAL does it: the address of the last byte.
        self.cache_set(reg::CMDRSADDRR, WINDOW + first).cache_set(reg::CMDREADDRR, WINDOW + last);
        self.cache_set(reg::CR, EN | command).cache_set(reg::CR, EN | command | STARTCMD);
    }
}

/// Without EN nothing is cached.
///
/// RM0456 rev 7 section 9.4.4: "When DCACHE is disabled, it is bypassed".
#[test]
fn a_disabled_cache_has_no_stale_data() {
    let mut b = bench();
    b.map(0);
    assert_eq!(b.reads(Size::Word, &[0x44]), [word(0x44)]);
    b.sector_erase();
    b.cache_set(reg::CR, EN);
    assert_eq!(b.reads(Size::Word, &[0x44]), [ERASED]);
}

/// Two lines with the same index stay, and a third replaces the one that was
/// used longest ago.
///
/// RM0456 rev 7 table 91: 128 lines a way of 16 bytes, so an index comes again
/// every 2 Kbytes. Section 9.4.6 has the pLRU-t algorithm.
#[test]
fn a_third_line_replaces_the_one_used_longest_ago() {
    let (a, b2, c) = (0x040, 0x840, 0x1040);
    for (reads, stale) in [
        (&[a, b2][..], [true, true]),
        (&[a, b2, c], [false, true]),
        (&[a, b2, a, c], [true, false]),
        // Other indices take no line of these.
        (&[a, b2, 0x050, 0x850, 0x1050, 0x1030, 0x440, 0xC40], [true, true]),
    ] {
        for (address, is_stale) in [a, b2].into_iter().zip(stale) {
            let mut b = cached();
            b.reads(Size::Word, reads);
            b.sector_erase();
            if is_stale {
                b.is_stale(address);
            } else {
                assert_eq!(b.reads(Size::Word, &[address]), [ERASED], "{reads:x?}");
            }
        }
    }
}

/// The STM32U59x and STM32U5Ax have four ways, and 128 lines a way of 32 bytes,
/// so an index comes again every 4 Kbytes. The fifth line with an index
/// replaces the one that the tree points at.
///
/// RM0456 rev 7 table 91 and section 9.4.6, pLRU-t.
#[test]
fn a_fifth_line_replaces_the_one_of_the_tree_in_four_ways() {
    let lines = [0x040, 0x1040, 0x2040, 0x3040];
    for (again, replaced) in [
        // The tree has the lines take the ways 0, 2, 1 and 3.
        (&[][..], 0),
        // The other half, and there the line that was used first.
        (&[0], 1),
        (&[0, 2], 1),
        (&[2, 1], 0),
        (&[0, 1], 2),
    ] {
        let reads = lines.into_iter().chain(again.iter().map(|&way: &usize| lines[way]));
        let mut cache = Lines { is_enabled: true, ..Lines::new(Geometry::LARGE) };
        // Others take no line of these, and the last is of the next line.
        for address in reads.chain([0x4040, 0x4020, 0x5060]) {
            cache.read(address, 4, 1).unwrap();
        }
        for (way, address) in lines.into_iter().enumerate() {
            // A line that is not there has no other data.
            let is_replaced = cache.clone().read(address, 4, 2).is_ok();
            assert_eq!(is_replaced, way == replaced, "{again:?} {address:#x}");
            assert!(cache.clone().read(address + 0x10, 4, 2).is_ok());
        }
    }
}

/// RM0456 rev 7 section 9.7.9: "bit 4 is reserved on the STM32U59x/5Ax", whose
/// lines have 32 bytes.
#[test]
fn a_range_is_of_lines_of_32_bytes_on_the_u595() {
    let mut mcu = of(Config::new(stm32u595::device()));
    let enabled = mcu.read(AHB1ENR, Size::Word).unwrap();
    mcu.write(AHB1ENR, Size::Word, enabled | 1 << 30).unwrap();
    for (offset, value, kept) in
        [(reg::CMDRSADDRR, 0x9000_0030, 0x9000_0020), (reg::CMDREADDRR, 0x9000_01FF, 0x9000_01E0)]
    {
        mcu.write(DCACHE1 + offset, Size::Word, value).unwrap();
        assert_eq!(mcu.read(DCACHE1 + offset, Size::Word), Ok(kept));
    }
}

/// Each byte of a line has what was read of it.
#[test]
fn a_line_has_the_bytes_that_were_read() {
    let mut b = cached();
    b.reads(Size::Byte, &[0x45]);
    b.sector_erase();
    assert_eq!(b.reads(Size::Byte, &[0x44, 0x46]), [0xFF; 2]);
    b.is_stale(0x44);
}

/// An unaligned read is of both lines that it reaches into.
#[test]
fn an_unaligned_read_fills_two_lines() {
    for address in [0x4C, 0x50] {
        let mut b = cached();
        let expected = word(0x4C) >> 16 | word(0x50) << 16;
        assert_eq!(b.reads(Size::Word, &[0x4E]), [expected]);
        b.sector_erase();
        b.is_stale(address);
    }
}

/// A DMA does not go through the cache: section 9.3 has it on "Cortex®-M33
/// S-AHB bus".
#[test]
fn a_dma_reads_around_the_cache() {
    use crate::dma::u5::{self as dma, reg as dma_reg};
    let mut b = cached();
    assert_eq!(b.reads(Size::Word, &[0x44]), [word(0x44)]);
    b.sector_erase();
    // GPDMA1's channel 0: a word to SRAM1, on software request.
    let base = 0x4002_0000;
    b.or(AHB1ENR, 1).poke(base + dma_reg::TR1, 2 | 2 << 16);
    b.poke(base + dma_reg::TR2, 1 << 9).poke(base + dma_reg::SAR, WINDOW + 0x44);
    b.poke(base + dma_reg::DAR, 0x2000_2000).poke(base + dma_reg::BR1, 4);
    b.poke(base + dma_reg::CR, dma::EN).pass(Time::from_us(100));
    assert_eq!(b.peek(0x2000_2000), ERASED);
}

/// RM0456 rev 7 section 9.7.
#[test]
fn what_the_manual_does_not_allow_is_refused() {
    let mut b = bench();
    b.pass(Time::from_us(50));
    // Disabled.
    for (value, expected) in [
        (CACHEINV, "CACHEINV"),
        (EN | CACHEINV, "CACHEINV"),
        (INVALIDATE | STARTCMD, "STARTCMD"),
        (EN | INVALIDATE | STARTCMD, "STARTCMD"),
        (1 << 2, "reserved"),
        (1 << 24, "reserved"),
        (0b100 << 8, "reserved"),
        (1 << 16, "monitors"),
        (1 << 21, "monitors"),
    ] {
        let what = b.cache_refused(reg::CR, value);
        assert!(what.contains(expected), "{value:#x}: {what}");
    }
    // ST's HAL_DCACHE_DeInit resets the monitors.
    b.cache_set(reg::CR, MONITOR_RESETS | HBURST);
    assert_eq!(b.cache_get(reg::CR), MONITOR_RESETS | HBURST);
    b.cache_set(reg::CR, EN);
    assert!(b.cache_refused(reg::CR, EN | HBURST).contains("HBURST"));
    for value in [EN, CLEAN, EN | CLEAN | CACHEINV] {
        assert!(b.cache_refused(reg::CR, value | STARTCMD).contains("STARTCMD"));
    }
    b.cache_set(reg::CR, EN | CACHEINV);
    assert!(b.cache_refused(reg::CR, EN | CLEAN | STARTCMD).contains("STARTCMD"));
    assert!(b.cache_refused(reg::CR, EN | CACHEINV).contains("while it is busy"));
    assert!(b.cache_refused(reg::CR, 0).contains("while it is busy"));
    for offset in [reg::IER, reg::FCR] {
        for bit in [0, 3, 5] {
            assert!(b.cache_refused(offset, 1 << bit).contains("reserved"));
        }
    }
    let fault = b.mcu.write(DCACHE1, Size::Byte, 0).unwrap_err();
    assert!(what(fault).contains("narrower"));
    let clocks = b.peek(AHB1ENR);
    b.poke(AHB1ENR, clocks & !(1 << 30));
    let fault = b.mcu.read(DCACHE1, Size::Word).unwrap_err();
    let Fault::Component { fault: ComponentFault::Peripheral { fault, .. }, .. } = fault else {
        panic!("{fault:?}")
    };
    assert_eq!(
        fault,
        PeripheralFault::Unmodelled { what: "DCACHE1 with its clock disabled in RCC" }
    );
}

/// Bits 3 to 0 of a range's addresses are reserved: sections 9.7.9 and 9.7.10.
#[test]
fn a_range_is_of_whole_lines() {
    let mut b = bench();
    b.cache_set(reg::CMDRSADDRR, 0x9000_0001).cache_set(reg::CMDREADDRR, 0x9000_00FF);
    assert_eq!(
        [reg::CMDRSADDRR, reg::CMDREADDRR].map(|r| b.cache_get(r)),
        [0x9000_0000, 0x9000_00F0]
    );
}
