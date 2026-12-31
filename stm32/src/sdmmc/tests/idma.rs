//! Tests of the IDMA: section 31.5.6.

use super::*;

const READ: u32 = 17 | SHORT | CMDTRANS;
const WRITE: u32 = 24 | SHORT | CMDTRANS;
const ENDS: u32 = DATAEND | DCRCFAIL | DTIMEOUT | TXUNDERR | RXOVERR | DABORT;

impl Bench {
    fn memory_fill(&mut self, address: u32, bytes: &[u8]) -> &mut Self {
        for (at, &byte) in (address..).zip(bytes) {
            self.mcu.write(at, Size::Byte, byte.into()).unwrap();
        }
        self
    }

    fn memory(&mut self, address: u32, count: u32) -> Vec<u8> {
        (0..count).map(|n| self.mcu.read(address + n, Size::Byte).unwrap() as u8).collect()
    }

    fn idma(&mut self, address: u32) -> &mut Self {
        self.set(reg::IDMABASER, address).set(reg::IDMACTRLR, IDMAEN)
    }
}

/// "In single buffer configuration the data at the memory side is accessed in a
/// linear matter starting from the base address IDMABASE. When the IDMA has
/// finished transferring all data the and the DPSM has completed the transfer
/// the DATAEND flag is set."
#[test]
fn the_idma_stores_what_the_card_sends() {
    let mut b = bench_with(WIDE_8);
    let bytes = counted(1024);
    let blocks: Vec<_> = bytes.chunks(512).flat_map(|block| block_of(block, 8, 6)).collect();
    b.idma(SRAM).transfer(1024, 9 << 4 | DTDIR).command(READ, short(17, 0).with(blocks));
    let star = b.until(ENDS);
    assert_eq!(star, DATAEND | CMDREND);
    assert_eq!(b.memory(SRAM, 1024), bytes);
    b.clean();
}

/// "the last remaining data (1, 2 or 3 bytes) are stored with halfword and or
/// byte transfers." What follows them stays as it is.
#[test]
fn the_idma_stores_the_last_bytes_alone() {
    for count in [1, 2, 3, 4, 5, 7, 34, 35] {
        let mut b = bench_with(WIDE_4);
        let bytes = counted(count);
        b.memory_fill(SRAM, &[0xEE; 40]).idma(SRAM).transfer(count as u32, MULTIBYTE | DTDIR);
        b.command(READ, short(17, 0).with(block_of(&bytes, 4, 6)));
        assert_eq!(b.until(ENDS) & ENDS, DATAEND, "{count}");
        let expected = [bytes, vec![0xEE; 40 - count]].concat();
        assert_eq!(b.memory(SRAM, 40), expected, "{count}");
        b.clean();
    }
}

/// The other way, from SRAM1 and from the flash, with "a word transfer" for the
/// last bytes.
#[test]
fn the_idma_fetches_what_the_card_receives() {
    let mut b = bench_with(WIDE_4);
    let bytes = counted(1024);
    b.card().block = 512;
    b.memory_fill(SRAM, &bytes).idma(SRAM).transfer(1024, 9 << 4);
    b.command(WRITE, short(24, 0));
    assert_eq!(b.until(ENDS) & ENDS, DATAEND);
    assert_eq!(b.card().received.concat(), bytes);
    b.clean();

    let mut b = bench_with(WIDE_4);
    b.card().block = 35;
    b.idma(0x0800_0000).transfer(35, MULTIBYTE).command(WRITE, short(24, 0));
    assert_eq!(b.until(ENDS) & ENDS, DATAEND);
    let flash = b.memory(0x0800_0000, 35);
    assert_eq!(b.card().received, [flash]);
    b.clean();
}

/// "Data are stored in burst in to memory whenever the FIFO contains the number
/// of burst transfers", which is eight words.
#[test]
fn the_idma_stores_in_bursts_of_eight() {
    let mut b = bench();
    let bytes = counted(64);
    b.memory_fill(SRAM, &[0; 64]).idma(SRAM).transfer(64, 6 << 4 | DTDIR);
    b.command(READ, short(17, 0).with(block_of(&bytes, 1, 6)));
    let stored = |b: &mut Bench| {
        b.memory(SRAM, 64).chunks(4).filter(|word| word.iter().any(|&byte| byte != 0)).count()
    };
    while stored(&mut b) == 0 {
        assert_eq!(b.star() & ENDS, 0);
        b.pass(Time::from_ns(250));
    }
    assert_eq!(b.get(reg::DCNTR), 32);
    // A word for each cycle of the kernel clock.
    assert!(stored(&mut b) < 4);
    b.pass(Time::from_us(2));
    assert_eq!(stored(&mut b), 8);
    b.cycles(200);
    assert_eq!(stored(&mut b), 8);
    b.until(DATAEND);
    assert_eq!(b.memory(SRAM, 64), bytes);
}

/// Table 287: with IDMAEN, the FIFO is not the firmware's.
#[test]
fn the_firmware_leaves_the_fifo_to_the_idma() {
    let mut b = bench();
    b.idma(SRAM).transfer(64, 6 << 4 | DTDIR | DTEN);
    let fault = b.mcu.read(SDMMC1 + reg::FIFOR, Size::Word).unwrap_err();
    assert!(what(fault).contains("IDMAEN"));
}

/// An abort in either direction needs no reset of the FIFO, which "when IDMAEN
/// = 1 [...] is fully handled by the IDMA".
#[test]
fn an_abort_ends_a_transfer_of_the_idma() {
    let mut b = bench();
    let bytes = counted(512);
    b.idma(SRAM).transfer(512, 9 << 4 | DTDIR);
    b.command(READ, short(17, 0).with(block_of(&bytes, 1, 6))).until(CMDREND);
    b.cycles(300).command(12 | SHORT | CMDSTOP, short(12, 0));
    assert_eq!(b.until(ENDS) & (ENDS | DPSMACT), DABORT);
    // All that came is stored.
    let count = 512 - b.get(reg::DCNTR);
    assert!(count > 30, "{count}");
    assert_eq!(b.memory(SRAM, count), bytes[..count as usize]);

    let mut b = bench();
    b.card().block = 512;
    b.idma(SRAM).transfer(512, 9 << 4).command(WRITE, short(24, 0)).until(CMDREND);
    b.cycles(100).command(12 | SHORT | CMDSTOP, short(12, 0));
    assert_eq!(b.until(ENDS) & (ENDS | DPSMACT), DABORT);
}

/// A CRC failure before the last block: with DTEN the path is idle once the
/// IDMA has the FIFO empty.
#[test]
fn a_failed_reception_is_stored_too() {
    let mut b = bench();
    let bytes = counted(32);
    let mut data = block_of(&bytes[..16], 1, 6);
    let (_, bits) = data[7 + 5].as_mut().unwrap();
    *bits ^= 1;
    b.idma(SRAM).transfer(32, 4 << 4 | DTDIR | DTEN);
    b.command(51 | SHORT, short(51, 0).with(data)).until(DCRCFAIL);
    b.cycles(20);
    assert_eq!(b.star(), DCRCFAIL | CMDREND);
    assert_eq!(b.memory(SRAM + 4, 12), bytes[4..16]);
}

/// Section 2.1.10: its bus goes to the flash, the SRAMs and the external
/// memories, and not to a peripheral. IDMATE has no model.
#[test]
fn the_idma_reaches_the_memories_alone() {
    for address in [0x2800_0000, 0x4002_4000, 0x2004_0000] {
        let mut b = bench();
        b.idma(address).transfer(4, 2 << 4).command(WRITE, short(24, 0));
        let fault = b.stops(Time::from_us(100));
        assert!(what(fault).contains("IDMATE"), "{address:#x}");
    }
}

/// Flow control needs no help from the IDMA to keep up, and an IDMA that does
/// not is refused.
#[test]
fn the_idma_keeps_up_with_eight_lines() {
    let mut b = bench_with(WIDE_8 | HWFC_EN);
    let bytes = counted(512);
    b.card().block = 512;
    b.memory_fill(SRAM, &bytes).idma(SRAM).transfer(512, 9 << 4).command(WRITE, short(24, 0));
    b.until(DPSMACT);
    let from = b.now();
    assert_eq!(b.until(ENDS) & ENDS, DATAEND);
    let rises = b.rises(from);
    assert!(rises.windows(2).all(|pair| pair[1] - pair[0] == CYCLE), "no stall");
    assert_eq!(b.card().received, [bytes]);
}

/// An abort waits for the IDMA to be off the bus, here on a flash that is being
/// erased, before the data and within them.
#[test]
fn an_abort_waits_for_the_bus() {
    for busy_after in [0, 100] {
        let mut b = bench();
        b.card().block = 512;
        // The second page of the second bank, with FLASH_NSKEYR's keys, and
        // PER, PNB, BKER and STRT in FLASH_NSCR (section 7.9).
        b.poke(0x4002_2008, 0x4567_0123).poke(0x4002_2008, 0xCDEF_89AB);
        let erase = |b: &mut Bench| {
            b.poke(0x4002_2028, 1 << 1 | 1 << 3 | 1 << 11 | 1 << 16);
        };
        if busy_after == 0 {
            erase(&mut b);
        }
        b.idma(0x0804_0000).transfer(512, 9 << 4).command(WRITE, short(24, 0));
        b.until(CMDREND);
        if busy_after > 0 {
            b.cycles(busy_after);
            erase(&mut b);
            b.cycles(200);
        }
        b.command(12 | SHORT | CMDSTOP, short(12, 0)).cycles(200);
        assert_eq!(b.star() & (DABORT | DPSMACT), DPSMACT, "{busy_after}");
        assert_eq!(b.until(ENDS) & (ENDS | DPSMACT), DABORT, "{busy_after}");
        // The erase takes 1.5 ms.
        assert!(b.now() > Time::from_ms(1));
    }
}

/// The IDMA reads ahead only what the FIFO has room for, which is 16 words: a
/// burst, or in the end a single word. What the firmware changes behind them
/// still reaches the card.
#[test]
fn the_idma_reads_no_more_than_the_fifo_holds() {
    // The first word is with the card by then, so a single one has followed.
    for (count, fetched) in [(128, 64), (92, 68)] {
        let mut b = bench();
        let bytes = counted(count);
        b.card().block = count;
        b.memory_fill(SRAM, &bytes).idma(SRAM).transfer(count as u32, MULTIBYTE);
        b.command(WRITE, short(24, 0)).until(CMDREND);
        b.cycles(15);
        assert!(b.get(reg::DCNTR) > count as u32 - 4);
        b.memory_fill(SRAM + fetched as u32, &[0xEE; 128][fetched..count]);
        assert_eq!(b.until(ENDS) & ENDS, DATAEND, "{count}");
        let expected = [&bytes[..fetched], &[0xEE; 128][fetched..count]].concat();
        assert_eq!(b.card().received, [expected], "{count}");
        b.clean();
    }
}
