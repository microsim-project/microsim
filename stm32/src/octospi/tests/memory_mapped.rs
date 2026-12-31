//! Tests of memory-mapped mode.

use super::*;

/// The board with the memory mapped, read with Fast Read (0Bh), and `bits` in
/// OCTOSPI_CR.
fn mapped(bits: u32) -> Bench {
    let mut b = bench();
    b.map(bits);
    b
}

impl Bench {
    /// Map the memory, read with Fast Read (0Bh).
    pub fn map(&mut self, bits: u32) -> &mut Self {
        self.format(ccr(1, 1, 1), 8).set(reg::IR, 0x0B);
        self.set(reg::CR, EN | MEMORY_MAPPED << 28 | bits)
    }
}

/// The core reads the memory in its window, in bytes, halfwords and words.
///
/// RM0456 rev 7 section 28.4.11: "the external SPI device is seen as an
/// internal memory", and "Byte, half-word, and word access types are all
/// supported."
#[test]
fn the_core_reads_the_memory_in_its_window() {
    let addresses = [0x0, 0x12344, 0x12346, 0x1_FFFC, 0x4, 0x2, 0x1F_FFFC];
    for size in [Size::Byte, Size::Half, Size::Word] {
        let mut b = mapped(0);
        let mask = u32::MAX >> (32 - 8 * size.bytes());
        let addresses: Vec<_> = addresses.into_iter().map(|a| a & !(size.bytes() - 1)).collect();
        let expected: Vec<_> = addresses.iter().map(|&address| word(address) & mask).collect();
        assert_eq!(b.reads(size, &addresses), expected);
        b.clean();
    }
}

/// The STM32U535 has no OTFDEC1 between the window and the bus: DS14217 rev 5
/// table 2.
#[test]
fn the_window_works_on_a_chip_without_otfdec1() {
    let mut b = board(chip_of(crate::stm32u535::device(), READER));
    b.set(reg::DCR1, SIZED).set(reg::DCR2, 1).map(0);
    assert_eq!(b.reads(Size::Word, &[0x100, 0x1F_FFFC]), [word(0x100), word(0x1F_FFFC)]);
    b.clean();
}

/// Reads that follow each other are of one command, which goes on until the
/// FIFO is full. It has BUSY set and NCS low until an abort.
///
/// RM0456 rev 7 section 28.4.11: "the OCTOSPI continues to load the bytes to
/// the addresses following the most recent access", and "BUSY does not fall
/// until there is an abort, or the peripheral is disabled".
#[test]
fn reads_that_follow_each_other_are_prefetched() {
    let mut b = mapped(0);
    assert_eq!(b.get(reg::SR), 0);
    let from = b.now();
    let addresses: Vec<u32> = (0..40).map(|index| 0x800 + 4 * index).collect();
    let expected: Vec<_> = addresses.iter().map(|&address| word(address)).collect();
    assert_eq!(b.reads(Size::Word, &addresses), expected);
    assert_eq!(b.commands(from), 1);
    b.pass(Time::from_us(300));
    assert_eq!(b.get(reg::SR), 32 << 8 | BUSY);
    let levels = [b.ncs, b.clk].map(|net| b.mcu.nets().level(net));
    assert_eq!(levels, [Level::Low; 2]);
    // The word that was read last is still there, and those that follow.
    let clocks = b.sampled(from).len();
    assert_eq!(b.reads(Size::Word, &[0x89C, 0x89C]), [word(0x89C); 2]);
    assert_eq!(b.sampled(from).len(), clocks);
    assert_eq!(b.reads(Size::Word, &[0x8A0]), [word(0x8A0)]);
    // One before it is not.
    assert_eq!(b.reads(Size::Word, &[0x89C]), [word(0x89C)]);
    assert_eq!(b.commands(from), 2);
    b.set(reg::CR, EN | MEMORY_MAPPED << 28 | ABORT).pass(Time::from_us(5));
    assert_eq!(b.get(reg::SR), TCF);
    assert_eq!(b.mcu.nets().level(b.ncs), Level::High);
    // And the next read has a command of its own again.
    assert_eq!(b.reads(Size::Word, &[0x8A4]), [word(0x8A4)]);
    assert_eq!(b.commands(from), 3);
    b.clean();
}

/// The memory ends the prefetch with NCS high.
#[test]
fn the_prefetch_ends_with_the_memory() {
    let mut b = mapped(0);
    let last = SIZE as u32 - 4;
    assert_eq!(b.reads(Size::Word, &[last]), [word(last)]);
    b.pass(Time::from_us(50));
    assert_eq!(b.get(reg::SR), 4 << 8 | BUSY);
    assert_eq!(b.mcu.nets().level(b.ncs), Level::High);
    assert_eq!(b.reads(Size::Word, &[0]), [word(0)]);
    b.clean();
}

/// With TCEN, NCS rises once CLK has stood still for TIMEOUT cycles, which sets
/// TOF. A later read goes on with another command.
///
/// RM0456 rev 7 sections 28.4.11 and 28.7.18.
#[test]
fn the_timeout_releases_ncs() {
    let mut b = bench();
    b.set(reg::LPTR, 100).map(TCEN | TOIE);
    let from = b.now();
    b.reads(Size::Word, &[0x400]);
    b.pass(Time::from_us(300));
    assert_eq!(b.get(reg::SR), 32 << 8 | BUSY | TOF);
    assert!(b.interrupt());
    let (last, ncs) = (*b.edges(b.clk, from).last().unwrap(), b.edges(b.ncs, from));
    assert_eq!(ncs.len(), 2);
    // 100 cycles of CLK, of two cycles each.
    assert_eq!(ncs[1].0 - last.0, 200);
    b.set(reg::FCR, TOF);
    assert_eq!(b.get(reg::SR), 32 << 8 | BUSY);
    let addresses: Vec<u32> = (0..12).map(|index| 0x400 + 4 * index).collect();
    let expected: Vec<_> = addresses.iter().map(|&address| word(address)).collect();
    assert_eq!(b.reads(Size::Word, &addresses), expected);
    assert_eq!(b.commands(from), 2);
    b.clean();
}

/// ES0587 rev 6 section 2.3.2 has the timeout among what splits a transfer.
#[test]
fn a_timeout_in_clock_mode_3_is_an_erratum() {
    let mut b = bench();
    b.set(reg::DCR1, SIZED | CKMODE).set(reg::LPTR, 100).map(TCEN);
    b.reads(Size::Word, &[0x400]);
    let (kind, by) = finding(b.stops(Time::from_us(300)));
    assert_eq!(kind, FindingKind::Erratum);
    assert!(by.contains("2.3.2"), "{by}");
}

/// So does the refresh of the memory (section 28.4.7).
#[test]
fn a_refresh_in_clock_mode_3_is_an_erratum() {
    let mut b = bench();
    // The first command ends before the FIFO is full.
    b.set(reg::DCR1, SIZED | CKMODE).set(reg::DCR4, 60).map(0);
    let from = b.now();
    b.reads_start(Size::Word, &[0x400]);
    let (kind, by) = finding(b.stops(Time::from_us(300)));
    assert_eq!(kind, FindingKind::Erratum);
    assert!(by.contains("2.3.2"), "{by}");
    assert_eq!(b.commands(from), 1);
}

/// Section 28.7.5: NCS is low for "REFRESH + 4 clock cycles for reads" at most,
/// here while the FIFO still has room.
#[test]
fn a_refresh_limits_the_prefetch() {
    let mut b = bench();
    b.set(reg::DCR4, 60).map(0);
    let from = b.now();
    assert_eq!(b.reads(Size::Word, &[0x404]), [word(0x404)]);
    b.pass(Time::from_us(200));
    let edges = b.edges(b.ncs, from);
    let (pairs, _) = edges.as_chunks::<2>();
    // Two cycles of the kernel clock are one of CLK.
    let cycles: Vec<_> = pairs.iter().map(|[low, high]| (high.0 - low.0) / 2).collect();
    assert!(cycles.len() > 2 && cycles.iter().all(|&cycles| cycles <= 65), "{cycles:?}");
    b.clean();
}

/// Section 28.7.5: a byte on one line takes eight cycles of CLK, and does not
/// begin if they do not fit into REFRESH + 4.
#[test]
fn a_refresh_leaves_room_for_whole_bytes() {
    let mut b = bench();
    let from = b.now();
    b.set(reg::DCR4, 40).mode(INDIRECT_READ).format(ccr(1, 1, 1), 0);
    b.set(reg::DLR, 3).set(reg::IR, 3).set(reg::AR, 0x100);
    assert_eq!(b.data_take(4), &image()[0x100..0x104]);
    b.complete();
    // Each has 32 cycles before the data, and 40 after one byte.
    assert_eq!(b.commands(from), 4);
    b.clean();
}

/// NCS boundaries split the reads here too.
#[test]
fn an_ncs_boundary_splits_the_prefetch() {
    let mut b = bench();
    b.set(reg::DCR3, 3 << 16).map(0);
    let from = b.now();
    let addresses: Vec<u32> = (0..8).map(|index| 0x404 + 4 * index).collect();
    let expected: Vec<_> = addresses.iter().map(|&address| word(address)).collect();
    assert_eq!(b.reads(Size::Word, &addresses), expected);
    b.pass(Time::from_us(300));
    // 404 to 407, and eights up to the 32 bytes from 420 on.
    assert_eq!(b.commands(from), 1 + (0x440 - 0x408) / 8);
    b.clean();
}

/// With SIOO only the first command after a write of OCTOSPI_CCR has the
/// instruction, and so has the next one after another write.
///
/// RM0456 rev 7 section 28.4.15. The W25Q16JV takes the next address without
/// one after mode bits of Axh.
#[test]
fn sioo_sends_the_instruction_once() {
    let mut b = bench();
    let format = ccr(1, 3, 3) | 3 << 16 | SIOO;
    b.format(format, 4).set(reg::ABR, 0xA0).set(reg::IR, 0xEB);
    b.set(reg::CR, EN | MEMORY_MAPPED << 28);
    let from = b.now();
    assert_eq!(b.reads(Size::Word, &[0x100, 0x200, 0x300]), [0x100, 0x200, 0x300].map(word));
    b.clean();
    let abort = EN | MEMORY_MAPPED << 28 | ABORT;
    // Mode bits of FFh have the memory take an instruction again.
    b.set(reg::CR, abort).pass(Time::from_us(5)).set(reg::ABR, 0xFF);
    assert_eq!(b.reads(Size::Word, &[0x400]), [word(0x400)]);
    b.set(reg::CR, abort).pass(Time::from_us(5)).set(reg::CCR, format);
    assert_eq!(b.reads(Size::Word, &[0x500]), [word(0x500)]);
    b.set(reg::CR, abort).pass(Time::from_us(5)).clean();
    let nets = b.mcu.nets();
    let history = |net| nets.history(net).iter().filter(move |&&(time, _)| time > from);
    let falls: Vec<_> = history(b.ncs).filter(|edge| edge.1 == Level::Low).map(|e| e.0).collect();
    let rises: Vec<_> = history(b.clk).filter(|edge| edge.1 == Level::High).map(|e| e.0).collect();
    let single = |fall: Time| {
        let after = rises.iter().filter(move |&&rise| rise > fall).take(8);
        after.filter(|&&rise| nets.level_at(b.io[1], rise) == Level::Floating).count()
    };
    // IO1 is an input for an instruction.
    assert_eq!(falls.into_iter().map(single).collect::<Vec<_>>(), [8, 0, 0, 0, 8]);
}

/// Accesses that the interface cannot serve are errors on the bus: outside the
/// memory, in another mode, disabled, or without a data phase.
///
/// RM0456 rev 7 section 28.4.17.
#[test]
fn an_access_that_cannot_be_served_is_a_bus_error() {
    let error = |b: &mut Bench, address: u32| {
        let addr = WINDOW + address;
        let fault = b.mcu.read(addr, Size::Word).unwrap_err();
        let Fault::Component { fault: ComponentFault::Peripheral { fault, .. }, .. } = fault else {
            panic!("{fault:?}")
        };
        assert_eq!(fault, PeripheralFault::BadDataAddress { addr });
    };
    let mut b = mapped(0);
    error(&mut b, SIZE as u32);
    error(&mut b, SIZE as u32 - 2);
    error(&mut b, WINDOW_SIZE - 4);
    b.set(reg::CR, EN);
    error(&mut b, 0);
    b.set(reg::CR, MEMORY_MAPPED << 28);
    error(&mut b, 0);
    b.format(ccr(1, 1, 0), 0).set(reg::CR, EN | MEMORY_MAPPED << 28);
    error(&mut b, 0);
    // The window ends with 256 Mbytes, however large the memory is.
    let mut b = bench();
    b.set(reg::DCR1, DEVSIZE).map(0);
    error(&mut b, WINDOW_SIZE - 2);
}

/// An abort while the bus waits ends the access with an error: section 28.4.17.
#[test]
fn an_abort_ends_a_read_that_waits_with_an_error() {
    let mut b = mapped(0);
    b.reads_start(Size::Word, &[0x100]);
    b.pass(Time::from_us(10)).set(reg::CR, EN | MEMORY_MAPPED << 28 | ABORT);
    let Fault::Component { fault: ComponentFault::Peripheral { fault, .. }, .. } =
        b.stops(Time::from_us(10))
    else {
        panic!("another fault")
    };
    assert_eq!(fault, PeripheralFault::BadDataAddress { addr: WINDOW + 0x100 });
}

/// RM0456 rev 7 section 28.4.15: "Any access to OCTOSPI_DR in this mode returns
/// zero." Section 28.7.9: OCTOSPI_AR "can be modified only when BUSY = 0 and
/// FMODE ≠ 11".
#[test]
fn the_data_and_address_registers_are_of_no_use() {
    let mut b = bench();
    b.set(reg::AR, 0x123).map(0).set(reg::DR, 5).set(reg::AR, 0x456);
    assert_eq!((b.get(reg::DR), b.get(reg::AR)), (0, 0x123));
    assert_eq!(b.get(reg::SR), 0);
}
