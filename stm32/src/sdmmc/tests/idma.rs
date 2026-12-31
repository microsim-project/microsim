//! Tests of the IDMA: section 31.5.6.

use super::*;

const READ: u32 = 17 | SHORT | CMDTRANS;
const WRITE: u32 = 24 | SHORT | CMDTRANS;
const ENDS: u32 = DATAEND | DCRCFAIL | DTIMEOUT | TXUNDERR | RXOVERR | DABORT;

impl Bench {
    /// Wait for the end of a transfer, and return the flags but for those of
    /// the FIFO.
    fn ended(&mut self) -> u32 {
        self.until(ENDS) & !(TXFIFOHE | TXFIFOE | RXFIFOHF | RXFIFOF)
    }

    pub(super) fn memory_fill(&mut self, address: u32, bytes: &[u8]) -> &mut Self {
        for (at, &byte) in (address..).zip(bytes) {
            self.mcu.write(at, Size::Byte, byte.into()).unwrap();
        }
        self
    }

    pub(super) fn memory(&mut self, address: u32, count: u32) -> Vec<u8> {
        (0..count).map(|n| self.mcu.read(address + n, Size::Byte).unwrap() as u8).collect()
    }

    pub(super) fn idma(&mut self, address: u32) -> &mut Self {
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

/// GTZC1_TZSC's SECCFGR3 and PRIVCFGR3, GTZC1_MPCBB1's SECCFGR0 and PRIVCFGR0,
/// and SDMMC1's bit in the first two (sections 5.6.4, 5.6.7, 5.8.4 and 5.8.5).
const SECCFGR3: u32 = 0x4003_2418;
const PRIVCFGR3: u32 = 0x4003_2428;
const BLOCKS_SECURE: u32 = 0x4003_2D00;
const BLOCKS_PRIVILEGED: u32 = 0x4003_2E00;
const SDMMC1_BIT: u32 = 1 << 17;
/// Another super-block than that of [`READER`]'s mailbox.
const PROTECTED: u32 = 0x2000_8000;

/// Section 3.5.4: an SDMMC that the GTZC makes secure "automatically issues
/// secure transactions", and one that it makes privileged privileged ones.
/// Section 5.4.2: an illegal write is ignored, and a read gives 0.
#[test]
fn the_idma_has_the_rights_of_its_sdmmc() {
    // Whether TrustZone is on, SECCFGR3 and PRIVCFGR3, whether the blocks are
    // secure and privileged, and whether the IDMA reaches them.
    for (trustzone, sec, privileged, blocks, reaches) in [
        (0, 0, 0, [0, 0], true),
        (0, 0, 0, [0, u32::MAX], false),
        (0, 0, SDMMC1_BIT, [0, u32::MAX], true),
        (1, 0, SDMMC1_BIT, [0, u32::MAX], true),
        (1, 0, SDMMC1_BIT, [u32::MAX, u32::MAX], false),
        (1, SDMMC1_BIT, 0, [u32::MAX, u32::MAX], false),
        (1, SDMMC1_BIT, 0, [u32::MAX, 0], true),
        (1, SDMMC1_BIT, SDMMC1_BIT, [u32::MAX, u32::MAX], true),
    ] {
        let alias = if trustzone == 1 { 0x1000_0000 } else { 0 };
        for address in [PROTECTED, PROTECTED + alias] {
            let mut b = bench_of(chip_with(READER, trustzone), WIDE_4);
            // GTZC1EN.
            b.or(0x4602_0C88, 1 << 24);
            b.poke(SECCFGR3, sec).poke(PRIVCFGR3, privileged);
            b.poke(BLOCKS_SECURE + 8, blocks[0]).poke(BLOCKS_PRIVILEGED + 8, blocks[1]);
            let bytes = counted(32);
            b.idma(address).transfer(32, 5 << 4 | DTDIR);
            b.command(READ, short(17, 0).with(block_of(&bytes, 4, 6)));
            assert_eq!(b.until(ENDS) & ENDS, DATAEND);
            let expected = if reaches { bytes.clone() } else { vec![0; 32] };
            assert_eq!(b.memory(PROTECTED, 32), expected);

            b.memory_fill(PROTECTED, &bytes);
            b.set(reg::ICR, STATIC);
            b.card().block = 32;
            b.idma(address).transfer(32, 5 << 4).command(WRITE, short(24, 0));
            assert_eq!(b.until(ENDS) & ENDS, DATAEND);
            assert_eq!(b.card().received, [expected]);
        }
    }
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
/// memories, and not to a peripheral. "When reading or writing a reserved
/// address space", an error stops the IDMA, and IDMATE "is set at the same time
/// as the SDMMC transfer error flag".
/// The last is the secure alias of SRAM1, with TrustZone off.
#[test]
fn an_address_without_memory_is_a_transfer_error() {
    for address in [0x2800_0000, 0x4002_4000, 0x2004_0000, SRAM + 0x1000_0000] {
        let mut b = bench();
        b.idma(address).transfer(4, 2 << 4).command(WRITE, short(24, 0));
        assert_eq!(b.ended(), TXUNDERR | IDMATE | CMDREND | DPSMACT, "{address:#x}");
        b.command(12 | SHORT | CMDSTOP, short(12, 0));
        assert_eq!(b.until(DABORT) & (IDMATE | DPSMACT), IDMATE);

        let mut b = bench();
        b.idma(address).transfer(128, 7 << 4 | DTDIR);
        b.command(READ, short(17, 0).with(block_of(&counted(128), 1, 6)));
        assert_eq!(b.ended(), RXOVERR | IDMATE | CMDREND | DPSMACT, "{address:#x}");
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

/// Where the tests have the items of a linked list, and its buffers.
const LIST: u32 = SRAM + 0x1000;
pub(super) const BUFFERS: [u32; 3] = [SRAM + 0x100, SRAM + 0x400, SRAM + 0x200];
/// An item at the offset of a last SDMMC_IDMALAR, which has no next one.
const NOT_LOADED: [(u32, &[u32]); 1] = [(0, &[ABR, BUFFERS[1]])];
const LINKED: u32 = IDMAEN | IDMABMODE;

impl Bench {
    /// Program the first buffer and `lar`, and put `items` at their offsets.
    pub(super) fn linked(&mut self, size: u32, lar: u32, items: &[(u32, &[u32])]) -> &mut Self {
        for &(offset, words) in items {
            for (at, &word) in (LIST + offset..).step_by(4).zip(words) {
                self.poke(at, word);
            }
        }
        self.set(reg::IDMABAR, LIST).set(reg::IDMALAR, lar);
        self.set(reg::IDMABASER, BUFFERS[0]).set(reg::IDMABSIZER, size);
        self.set(reg::IDMACTRLR, LINKED)
    }

    /// Three buffers of 32, 64 and 64 bytes: "there is no restriction on mixing
    /// both linked list item structures", of three words and of two.
    fn three_buffers(&mut self) -> &mut Self {
        let items: [(u32, &[u32]); 2] = [
            (0x20, &[ULA | ABR | 0x40, BUFFERS[1], 64]),
            // Without ULS in the item before, its third word is not a size.
            (0x40, &[ABR, BUFFERS[2], 0xFFFF_FFFF]),
        ];
        self.linked(32, ULA | ULS | 0x20, &items)
    }
}

/// "When the IDMA has finished transferring all the data of one linked list
/// buffer, according IDMABSIZE, and when the linked list item ULA bit is set,
/// the IDMA loads the new linked list item". Section 31.10.18: ABR "is not
/// taken into account when starting the first linked list buffer".
#[test]
fn a_linked_list_stores_into_its_buffers() {
    let mut b = bench_with(WIDE_4);
    let bytes = counted(160);
    b.memory_fill(SRAM, &[0xEE; 0x500]).three_buffers();
    b.transfer(160, 5 << 4 | DTDIR);
    let blocks: Vec<_> = bytes.chunks(32).flat_map(|block| block_of(block, 4, 6)).collect();
    b.command(READ, short(17, 0).with(blocks));
    assert_eq!(b.until(ENDS), DATAEND | IDMABTC | CMDREND);
    assert_eq!(b.memory(BUFFERS[0], 33), [&bytes[..32], &[0xEE]].concat());
    assert_eq!(b.memory(BUFFERS[1], 65), [&bytes[32..96], &[0xEE]].concat());
    assert_eq!(b.memory(BUFFERS[2], 65), [&bytes[96..], &[0xEE]].concat());
    let last = [reg::IDMALAR, reg::IDMABASER, reg::IDMABSIZER].map(|offset| b.get(offset));
    assert_eq!(last, [ABR, BUFFERS[2], 64]);
    b.clean();
}

/// The same to the card.
#[test]
fn a_linked_list_fetches_from_its_buffers() {
    let mut b = bench_with(WIDE_4);
    let bytes = counted(160);
    b.card().block = 32;
    let [first, second, third] = BUFFERS;
    b.memory_fill(first, &bytes[..32]).memory_fill(second, &bytes[32..96]);
    b.memory_fill(third, &bytes[96..]).three_buffers();
    b.transfer(160, 5 << 4).command(WRITE, short(24, 0));
    assert_eq!(b.until(ENDS), DATAEND | IDMABTC | CMDREND);
    assert_eq!(b.card().received.concat(), bytes);
    b.clean();
}

/// "Whenever a linked list buffer has been transfered and the current buffer
/// ULA = 1, an end-of-linked-list-buffer-transfer-complete interrupt (IDMABTC)
/// may be generated".
#[test]
fn idmabtc_tells_that_a_buffer_is_done() {
    let mut b = bench();
    let bytes = counted(96);
    b.memory_fill(SRAM, &[0xEE; 0x500]);
    let items: [(u32, &[u32]); 2] =
        [(0x20, &[ULA | ABR | 0x40, BUFFERS[1]]), (0x40, &[ABR, BUFFERS[2]])];
    b.linked(32, ULA | 0x20, &items).set(reg::MASKR, IDMABTC);
    b.transfer(96, MULTIBYTE | DTDIR).command(READ, short(17, 0).with(block_of(&bytes, 1, 6)));
    for (index, buffer) in BUFFERS[..2].iter().enumerate() {
        assert!(!b.interrupt());
        b.until(IDMABTC);
        assert!(b.interrupt());
        assert_eq!(b.memory(*buffer, 32), bytes[32 * index..][..32]);
        assert_eq!(b.memory(BUFFERS[index + 1], 1), [0xEE]);
        b.set(reg::ICR, IDMABTC);
    }
    // The last has ULA = 0.
    assert_eq!(b.until(ENDS), DATAEND | CMDREND);
    assert_eq!(b.memory(BUFFERS[2], 32), bytes[64..]);
}

/// "The linked list provides more buffer space than the data to transfer": that
/// is no error, whether the last buffer is full or not. What the item after a
/// full one has does not matter.
#[test]
fn a_linked_list_may_be_longer_than_the_data() {
    for (count, flags) in [(64, IDMABTC), (50, 0)] {
        let mut b = bench();
        let bytes = counted(count);
        b.linked(64, ULA | ULS | 0x20, &[(0x20, &[0, 0, 0])]);
        b.transfer(count as u32, MULTIBYTE | DTDIR);
        b.command(READ, short(17, 0).with(block_of(&bytes, 1, 6)));
        assert_eq!(b.until(ENDS), DATAEND | CMDREND | flags, "{count}");
        assert_eq!(b.memory(BUFFERS[0], count as u32), bytes);
        b.clean();
    }
}

/// "When there is no more linked list buffer space to store received SDMMC
/// data", "subsequent IDMA transfers are disabled [...] and hardware flow
/// control is disabled", which ends in an overrun. If the rest fits in the
/// FIFO, "the IDMATE flag is set at the end of the SDMMC transfer".
#[test]
fn a_linked_list_too_short_for_what_comes_is_an_error() {
    for (count, flow, end) in
        [(128, 0, RXOVERR | DPSMACT), (128, HWFC_EN, RXOVERR | DPSMACT), (96, 0, DATAEND)]
    {
        let mut b = bench_with(flow);
        let bytes = counted(count);
        b.memory_fill(SRAM, &[0xEE; 0x500]).linked(32, 0, &NOT_LOADED);
        b.transfer(count as u32, MULTIBYTE | DTDIR);
        b.command(READ, short(17, 0).with(block_of(&bytes, 1, 6)));
        assert_eq!(b.ended(), end | IDMATE | CMDREND, "{count} {flow}");
        assert_eq!(b.memory(BUFFERS[0], 33), [&bytes[..32], &[0xEE]].concat());
        if end & RXOVERR != 0 {
            b.set(reg::ICR, STATIC).command(12 | SHORT | CMDSTOP, short(12, 0));
            // The error has been told with RXOVERR.
            assert_eq!(b.until(DABORT) & (IDMATE | DPSMACT), 0);
        }
    }
}

/// "When all linked list buffer data has been transfered and still more SDMMC
/// data needs to be sent", within a block and after one.
#[test]
fn a_linked_list_too_short_for_what_goes_is_an_error() {
    for (block, size, flow) in [(128, 7, 0), (128, 7, HWFC_EN), (32, 5, 0), (32, 5, HWFC_EN)] {
        let mut b = bench_with(flow);
        let bytes = counted(32);
        b.card().block = block;
        b.memory_fill(BUFFERS[0], &bytes).linked(32, 0, &NOT_LOADED);
        b.transfer(128, size << 4).command(WRITE, short(24, 0));
        assert_eq!(b.ended(), TXUNDERR | IDMATE | CMDREND | DPSMACT, "{block} {flow}");
        assert_eq!(b.get(reg::DCNTR), 96);
        if block == 32 {
            assert_eq!(b.card().received, [bytes]);
        }
        b.command(12 | SHORT | CMDSTOP, short(12, 0));
        assert_eq!(b.until(DABORT) & DPSMACT, 0);
    }
}

/// "When ABR indicates that the new linked list buffer is not ready, an IDMA
/// transfer error is generated", and so it is when the item is not in memory.
#[test]
fn an_item_that_is_not_ready_is_an_error() {
    for (item, lar) in [(ULA, ULA | 0x20), (ABR, ULA | 0xFFFC)] {
        let mut b = bench();
        let bytes = counted(128);
        b.memory_fill(SRAM, &[0xEE; 0x500]).linked(32, lar, &[(0x20, &[item, BUFFERS[1]])]);
        if item == ABR {
            // Beyond the last SRAM.
            b.set(reg::IDMABAR, 0x2800_0000);
        }
        b.transfer(128, 7 << 4 | DTDIR);
        b.command(READ, short(17, 0).with(block_of(&bytes, 1, 6)));
        assert_eq!(b.ended(), RXOVERR | IDMATE | IDMABTC | CMDREND | DPSMACT);
        assert_eq!(b.memory(BUFFERS[1], 1), [0xEE]);
    }
}

/// "An IDMA transfer error is detected during a STOP_TRANSNMISSION command: the
/// IDMATE flag is set at the same time as the DABORT flag."
#[test]
fn an_error_shows_with_an_abort() {
    let mut b = bench();
    b.linked(32, 0, &NOT_LOADED).transfer(512, 9 << 4 | DTDIR);
    b.command(READ, short(17, 0).with(block_of(&counted(512), 1, 6))).until(CMDREND);
    // The 32 bytes are stored, and the FIFO has room for 64 more.
    while b.get(reg::DCNTR) > 512 - 40 {
        b.cycles(1);
    }
    assert_eq!(b.star() & (ENDS | IDMATE), 0);
    b.command(12 | SHORT | CMDSTOP, short(12, 0));
    assert_eq!(b.until(ENDS) & (ENDS | IDMATE | DPSMACT), DABORT | IDMATE);
}

/// "The IDMA linked list is stopped and the FIFO is flushed/reset" by a
/// transfer error. The model stores nothing after it.
#[test]
fn a_failed_reception_stops_a_linked_list() {
    let mut data = block_of(&counted(16), 1, 6);
    let (_, bits) = data[7 + 5].as_mut().unwrap();
    *bits ^= 1;
    for (cmdr, dctrl, state) in [(51, DTEN, 0), (READ, 0, DPSMACT)] {
        let mut b = bench();
        b.memory_fill(SRAM, &[0xEE; 0x500]).linked(32, 0, &NOT_LOADED);
        b.transfer(32, 4 << 4 | DTDIR | dctrl);
        b.command(cmdr | SHORT, short(cmdr as u8 & 0x3F, 0).with(data.clone())).until(DCRCFAIL);
        b.cycles(20);
        assert_eq!(b.star() & (ENDS | IDMATE | DPSMACT), DCRCFAIL | state);
        assert_eq!(b.memory(BUFFERS[0], 1), [0xEE]);
    }
}

/// Section 31.10.16: the size is IDMABNDT times 32 bytes, of which 0 makes no
/// buffer.
#[test]
fn a_buffer_without_a_size_is_undefined() {
    let mut b = bench();
    b.linked(0, 0, &[]);
    b.set(reg::DTIMER, 0xFFFF).set(reg::DLENR, 32);
    assert!(b.refused(reg::DCTRL, 5 << 4 | DTDIR | DTEN).contains("IDMABNDT"));

    let mut b = bench();
    b.linked(32, ULA | ULS | 0x20, &[(0x20, &[ABR, BUFFERS[1], 0])]);
    b.transfer(64, 6 << 4 | DTDIR);
    b.command(READ, short(17, 0).with(block_of(&counted(64), 1, 6)));
    assert!(what(b.stops(Time::from_ms(1))).contains("IDMABNDT"));
}

/// Table 286: an IDMA that is kept off the bus, here by a flash that is being
/// erased, underruns the FIFO. That is no error of the IDMA.
#[test]
fn a_busy_bus_underruns_the_fifo() {
    let mut b = bench();
    b.card().block = 512;
    b.poke(0x4002_2008, 0x4567_0123).poke(0x4002_2008, 0xCDEF_89AB);
    b.idma(0x0804_0000).transfer(512, 9 << 4).command(WRITE, short(24, 0)).until(CMDREND);
    b.cycles(100).poke(0x4002_2028, 1 << 1 | 1 << 3 | 1 << 11 | 1 << 16);
    assert_eq!(b.ended(), TXUNDERR | CMDREND | DPSMACT);
    b.command(12 | SHORT | CMDSTOP, short(12, 0));
    assert_eq!(b.until(DABORT) & (IDMATE | DPSMACT), 0);
}
