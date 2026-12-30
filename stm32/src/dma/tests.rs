//! DMA tests, on a whole STM32C031 whose core sleeps while the test reads and
//! writes registers at chosen cycles, as a debugger would.
//!
//! The timing is that of AN2548 rev 9 section 5.1: a channel enabled at cycle
//! e arbitrates at e and e + 1, reads at e + 2 and writes at e + 4, and
//! DMA_CNDTRx counts the item at its write.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::sim::net::Level;
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32c031::{Config, device};
use crate::testing::in_u1;

const DMA: u32 = 0x4002_0000;
pub(super) const RCC_AHBENR: u32 = 0x4002_1038;
/// RCC_AHBENR's DMA1EN, which clocks DMA1 and the DMAMUX, and FLASHEN, on
/// after reset. RM0490 rev 6 section 6.4.13.
pub(super) const DMA1EN: u32 = 1 << 0;
pub(super) const FLASHEN: u32 = 1 << 8;
/// RM0490 rev 6 table 56: DMA1_Channel1 and DMA1_Channel2_3.
const IRQ_CHANNEL1: u32 = 9;
const IRQ_CHANNEL2_3: u32 = 10;

/// Where the tests' blocks are, in SRAM.
pub(super) const SOURCE: u32 = 0x2000_0100;
pub(super) const DESTINATION: u32 = 0x2000_0200;

/// The cycle at which most tests enable their channel.
pub(super) const E: u64 = 100;

/// DMA1 refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "DMA1".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// The offset of channel `x`'s register `register`, as `reg` gives it for
/// channel 1.
fn at_channel(x: u32, register: u32) -> u32 {
    register + reg::STRIDE * (x - 1)
}

/// MSIZE and PSIZE for 8, 16 and 32 bits.
const fn msize(bits: u32) -> u32 {
    (bits / 16) << 10
}

const fn psize(bits: u32) -> u32 {
    (bits / 16) << 8
}

/// Sleeps in a WFI loop.
const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

pub(super) struct Bench {
    pub(super) mcu: Standalone,
}

/// A C031 sleeping in a WFI loop, with DMA1 clocked.
pub(super) fn bench() -> Bench {
    bench_on(device())
}

/// [`bench`] with the chip `device`.
pub(super) fn bench_on(device: &'static Description) -> Bench {
    let config = Config::new(device).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    mcu.write(RCC_AHBENR, Size::Word, DMA1EN | FLASHEN).unwrap();
    Bench { mcu }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    pub(super) fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(DMA + offset, Size::Word, value)
    }

    pub(super) fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(DMA + offset, Size::Word).unwrap()
    }

    pub(super) fn ndt(&mut self, x: u32) -> u32 {
        self.read(at_channel(x, reg::CNDTR))
    }

    /// Fill memory from `addr` with `bytes`.
    pub(super) fn fill(&mut self, addr: u32, bytes: &[u8]) -> &mut Self {
        for (i, &byte) in (0..).zip(bytes) {
            self.mcu.write(addr + i, Size::Byte, byte.into()).unwrap();
        }
        self
    }

    /// The `count` bytes of memory from `addr`.
    pub(super) fn bytes(&mut self, addr: u32, count: u32) -> Vec<u8> {
        (0..count).map(|i| self.mcu.read(addr + i, Size::Byte).unwrap() as u8).collect()
    }

    /// Set channel `x` up to move `count` items from `from` to `to`, reading
    /// through DMA_CPARx unless DIR says otherwise.
    fn point(&mut self, x: u32, from: u32, to: u32, count: u32) -> &mut Self {
        self.set(at_channel(x, reg::CPAR), from)
            .set(at_channel(x, reg::CMAR), to)
            .set(at_channel(x, reg::CNDTR), count)
    }

    /// Set channel `x` up as [`Bench::point`] does, and enable it in
    /// memory-to-memory mode with the bits `ccr` at the cycle the bench is
    /// at.
    pub(super) fn copy(&mut self, x: u32, from: u32, to: u32, count: u32, ccr: u32) -> &mut Self {
        self.point(x, from, to, count).set(at_channel(x, reg::CCR), MEM2MEM | ccr | EN)
    }

    fn requested(&self, irq: u32, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() >> irq & 1 != 0
    }
}

/// Words from SRAM to SRAM.
pub(super) const WORDS: u32 = MINC | PINC | msize(32) | psize(32);

/// A memory-to-memory transfer copies the block, and the channel stays
/// enabled with DMA_CNDTRx at 0.
///
/// RM0490 rev 6 section 11.4.5: "If the MEM2MEM bit in the DMA_CCRx register is
/// set, the channel, if enabled, initiates transfers. The transfer stops once
/// the DMA_CNDTRx register reaches zero." Section 11.6.4: NDT "is kept at zero
/// when the programmed amount of data to transfer is reached".
#[test]
fn a_memory_to_memory_transfer_copies_the_block() {
    let mut b = bench();
    let block: Vec<u8> = (1..=16).collect();
    b.fill(SOURCE, &block).at(E).copy(1, SOURCE, DESTINATION, 4, WORDS);
    b.at(E + 100);
    assert_eq!(b.bytes(DESTINATION, 16), block);
    assert_eq!(b.ndt(1), 0);
    assert_eq!(b.read(reg::CCR) & EN, EN, "EN stays set");
    assert_eq!(b.read(reg::CPAR), SOURCE, "DMA_CPARx keeps its value");
    assert_eq!(b.read(reg::CMAR), DESTINATION, "DMA_CMARx keeps its value");
}

/// A channel alone moves an item every five cycles: two of arbitration, two
/// to read and one to write, and DMA_CNDTRx counts it at the write.
///
/// AN2548 rev 9 section 5.1.1: tA is a "minimum of two AHB clock cycles", tRD a
/// "minimum of two AHB clock cycles" and tWR "1 AHB clock cycle". RM0490 rev 6
/// section 11.4.3: each read followed by write is followed by
/// "postdecrementing of the programmed DMA_CNDTRx register".
#[test]
fn a_channel_alone_moves_an_item_every_five_cycles() {
    let mut b = bench();
    b.fill(SOURCE, &[1, 2, 3, 4, 5, 6, 7, 8]).at(E).copy(1, SOURCE, DESTINATION, 2, WORDS);
    b.at(E + 3);
    assert_eq!((b.ndt(1), b.bytes(DESTINATION, 4)), (2, vec![0; 4]));
    b.at(E + 4);
    assert_eq!((b.ndt(1), b.bytes(DESTINATION, 4)), (1, vec![1, 2, 3, 4]));
    b.at(E + 8);
    assert_eq!((b.ndt(1), b.bytes(DESTINATION + 4, 4)), (1, vec![0; 4]));
    b.at(E + 9);
    assert_eq!((b.ndt(1), b.bytes(DESTINATION + 4, 4)), (0, vec![5, 6, 7, 8]));
}

/// The DMA reads each item at the third cycle of its five: a change to the
/// source before then is copied, and one after is not.
///
/// AN2548 rev 9 section 5.1.1: the read follows two cycles of arbitration.
#[test]
fn the_dma_reads_an_item_after_two_cycles_of_arbitration() {
    let mut b = bench();
    b.fill(SOURCE, &[1, 2, 3, 4]).at(E).copy(1, SOURCE, DESTINATION, 1, WORDS);
    b.at(E + 1).fill(SOURCE, &[5]);
    b.at(E + 2).fill(SOURCE, &[6]);
    b.at(E + 10);
    assert_eq!(b.bytes(DESTINATION, 4), [5, 2, 3, 4]);
}

/// Two memory-to-memory channels take turns, whatever their priorities, and
/// while both request the arbitration hides behind the bus transfer, so an
/// item takes three cycles.
///
/// RM0490 rev 6 section 11.4.4: "Whenever there is another concurrent active
/// requested channel, the DMA arbiter automatically alternates and grants the
/// other highest-priority requested channel, which may be of lower priority
/// than the memory-to-memory channel." AN2548 rev 9 section 5.2: "When more
/// than one channel is requesting a DMA transfer, the DMA request arbitration
/// can be performed meanwhile the two last cycles of when the AHB bus is
/// accessed by the DMA."
#[test]
fn two_memory_to_memory_channels_take_turns_three_cycles_an_item() {
    let mut b = bench();
    b.fill(SOURCE, &[1, 2, 3, 4]).fill(SOURCE + 0x40, &[5, 6, 7, 8]);
    b.at(E).copy(1, SOURCE, DESTINATION, 4, MINC | PINC | PL);
    b.at(E + 1).copy(2, SOURCE + 0x40, DESTINATION + 0x40, 4, MINC | PINC);
    // Channel 1's first item, alone at its arbitration, is written at E + 4.
    // Then they alternate, an item every three cycles.
    let mut writes = Vec::new();
    for cycle in E + 4..E + 30 {
        b.at(cycle);
        writes.push((b.ndt(1), b.ndt(2)));
    }
    let changes: Vec<_> = (E + 4..)
        .zip(writes.windows(2))
        .filter(|(_, pair)| pair[0] != pair[1])
        .map(|(cycle, pair)| (cycle + 1, pair[1]))
        .collect();
    assert_eq!(writes[0], (3, 4));
    assert_eq!(
        changes,
        [
            (E + 7, (3, 3)),
            (E + 10, (2, 3)),
            (E + 13, (2, 2)),
            (E + 16, (1, 2)),
            (E + 19, (1, 1)),
            (E + 22, (0, 1)),
            // Channel 2 is alone again, so its arbitration takes its two
            // cycles.
            (E + 27, (0, 0)),
        ]
    );
    assert_eq!(b.bytes(DESTINATION, 4), [1, 2, 3, 4]);
    assert_eq!(b.bytes(DESTINATION + 0x40, 4), [5, 6, 7, 8]);
}

/// After an item of a memory-to-memory transfer, the arbiter grants the other
/// requesting channel with the highest priority, PL first and then the lowest
/// number, so a third channel waits while two others take turns.
///
/// RM0490 rev 6 section 11.4.4: "if two requests have the same software
/// priority level, the channel with the lowest index gets priority", and the
/// alternation quoted above.
#[test]
fn the_arbiter_grants_by_priority_then_by_channel_number() {
    for (pl, starved) in [([1, 0, 2], 2), ([0, 0, 0], 3), ([0, 3, 0], 3)] {
        let mut b = bench();
        b.at(E).copy(1, SOURCE, DESTINATION, 8, MINC | PINC | pl[0] << 12);
        b.at(E + 1).copy(2, SOURCE, DESTINATION + 0x20, 8, MINC | PINC | pl[1] << 12);
        b.at(E + 2).copy(3, SOURCE, DESTINATION + 0x40, 8, MINC | PINC | pl[2] << 12);
        b.at(E + 30);
        let left: Vec<_> = (1..=3).map(|x| b.ndt(x)).collect();
        let served: Vec<_> = (1..=3).filter(|&x| left[x as usize - 1] < 8).collect();
        assert!(!served.contains(&starved), "PL {pl:?}: channel {starved} waits, {left:?}");
        assert_eq!(served.len(), 2, "PL {pl:?}: {left:?}");
    }
}

/// From a narrower source, an item is zero-extended. To a narrower
/// destination, its low bits are written. Each address moves on by its own
/// size.
///
/// RM0490 rev 6 table 45, rows 8/16, 8/32, 16/8, 32/8 and 32/16 (DIR = 0, so
/// the source is DMA_CPARx with PSIZE).
#[test]
fn items_are_packed_as_table_45_gives() {
    let source = [0xB0, 0xB1, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xBB];
    let cases: [(u32, u32, &[u8]); 5] = [
        (8, 16, &[0xB0, 0, 0xB1, 0, 0xB2, 0]),
        (8, 32, &[0xB0, 0, 0, 0, 0xB1, 0, 0, 0, 0xB2, 0, 0, 0]),
        (16, 8, &[0xB0, 0xB2, 0xB4]),
        (32, 8, &[0xB0, 0xB4, 0xB8]),
        (32, 16, &[0xB0, 0xB1, 0xB4, 0xB5, 0xB8, 0xB9]),
    ];
    for (from, to, expected) in cases {
        let mut b = bench();
        b.fill(SOURCE, &source).at(E);
        b.copy(1, SOURCE, DESTINATION, 3, MINC | PINC | psize(from) | msize(to));
        b.at(E + 50);
        let written = u32::try_from(expected.len()).unwrap();
        assert_eq!(b.bytes(DESTINATION, written), expected, "{from} to {to} bits");
        assert_eq!(b.bytes(DESTINATION + written, 4), [0; 4], "{from} to {to} bits: no more");
    }
}

/// With DIR set, DMA_CMARx is the source, with MSIZE and MINC, and DMA_CPARx
/// the destination.
///
/// RM0490 rev 6 section 11.6.3, DIR: "1: Read from memory … Destination
/// attributes are defined by PSIZE and PINC, plus the DMA_CPARx register. This
/// is still valid in a memory-to-memory mode."
#[test]
fn dir_reads_through_cmar() {
    let mut b = bench();
    b.fill(SOURCE, &[1, 2, 3, 4]).at(E);
    b.copy(1, DESTINATION, SOURCE, 2, DIR | MINC | PINC | msize(16) | psize(8));
    b.at(E + 50);
    assert_eq!(b.bytes(DESTINATION, 3), [1, 3, 0]);
}

/// Without PINC and MINC, every item is read from and written to the same
/// addresses.
///
/// RM0490 rev 6 section 11.4.5: the pointers are incremented "depending on the
/// PINC and MINC bits of the DMA_CCRx register".
#[test]
fn addresses_stay_without_pinc_and_minc() {
    let mut b = bench();
    b.fill(SOURCE, &[1, 2, 3]).at(E).copy(1, SOURCE, DESTINATION, 3, PINC);
    b.at(E + 50);
    assert_eq!(b.bytes(DESTINATION, 3), [3, 0, 0], "the last item written over the others");
    let mut b = bench();
    b.fill(SOURCE, &[1, 2, 3]).at(E).copy(1, SOURCE, DESTINATION, 3, MINC);
    b.at(E + 50);
    assert_eq!(b.bytes(DESTINATION, 3), [1, 1, 1], "the first item read again");
}

/// An address is aligned to its item's size: its low bits are ignored.
///
/// RM0490 rev 6 section 11.6.5: "When PSIZE[1:0] = 01 (16 bits), bit 0 of
/// PA[31:0] is ignored", and for 32 bits "bits 1 and 0". Section 11.6.6 says
/// the same of MA.
#[test]
fn an_address_is_aligned_to_its_size() {
    let mut b = bench();
    b.fill(SOURCE, &[1, 2, 3, 4]).at(E);
    b.copy(1, SOURCE + 3, DESTINATION + 1, 1, psize(32) | msize(16));
    b.at(E + 50);
    assert_eq!(b.bytes(DESTINATION, 4), [1, 2, 0, 0]);
}

/// The DMA reads flash.
///
/// RM0490 rev 6 section 11.2: the DMA reaches "on-chip memory-mapped devices
/// such as flash memory, SRAM".
#[test]
fn the_dma_reads_flash() {
    let mut b = bench();
    b.at(E).copy(1, 0x0800_0000, DESTINATION, 1, psize(32) | msize(32));
    b.at(E + 50);
    assert_eq!(b.bytes(DESTINATION, 4), 0x2000_1000_u32.to_le_bytes(), "the initial SP");
}

/// HTIF rises when half the items are moved, and TCIF with the last, each
/// with GIF.
///
/// RM0490 rev 6 section 11.6.1: HTIF1 "An HT event occurred", TCIF1 "A TC event
/// occurred", and GIF1 for "a TE, HT, or TC event".
#[test]
fn htif_rises_halfway_and_tcif_at_the_end() {
    let mut b = bench();
    b.at(E).copy(1, SOURCE, DESTINATION, 4, WORDS);
    b.at(E + 8);
    assert_eq!(b.read(reg::ISR), 0, "one item moved");
    b.at(E + 9);
    assert_eq!(b.read(reg::ISR), HTIF | GIF, "two items moved");
    b.at(E + 18);
    assert_eq!(b.read(reg::ISR), HTIF | GIF);
    b.at(E + 19);
    assert_eq!(b.read(reg::ISR), TCIF | HTIF | GIF);
}

/// HTIF rises once, when half the items are moved, however many there are.
///
/// RM0490 rev 6 section 11.6.1: HTIF1 "An HT event occurred".
#[test]
fn htif_rises_once_at_half_of_a_longer_block() {
    let mut b = bench();
    b.at(E).copy(1, SOURCE, DESTINATION, 8, WORDS);
    b.at(E + 18);
    assert_eq!(b.read(reg::ISR), 0, "three items moved");
    b.at(E + 19);
    assert_eq!(b.read(reg::ISR), HTIF | GIF, "four items moved");
    b.set(reg::IFCR, HTIF).at(E + 39);
    assert_eq!(b.read(reg::ISR), TCIF | GIF, "not again");
}

/// With an odd number of items, HTIF rises once more than half are moved.
///
/// Not settled: RM0490 rev 6 says nothing of an odd number. The model's choice.
#[test]
fn htif_rises_after_the_middle_item_of_an_odd_number() {
    let mut b = bench();
    b.at(E).copy(1, SOURCE, DESTINATION, 5, WORDS);
    b.at(E + 13);
    assert_eq!(b.read(reg::ISR), 0, "two items moved");
    b.at(E + 14);
    assert_eq!(b.read(reg::ISR), HTIF | GIF, "three items moved");
    let mut b = bench();
    b.at(E).copy(1, SOURCE, DESTINATION, 1, WORDS);
    b.at(E + 4);
    assert_eq!(b.read(reg::ISR), TCIF | HTIF | GIF, "one item is the half and the end");
}

/// Each channel has its flags in its own four bits of DMA_ISR.
///
/// RM0490 rev 6 section 11.6.1: channel x's GIF, TCIF, HTIF and TEIF are bits
/// 4(x - 1) to 4(x - 1) + 3.
#[test]
fn each_channel_has_its_own_flags() {
    let mut b = bench();
    b.at(E).copy(3, SOURCE, DESTINATION, 1, WORDS);
    b.at(E + 10);
    assert_eq!(b.read(reg::ISR), (TCIF | HTIF | GIF) << 8);
    b.set(reg::IFCR, GIF << 8);
    assert_eq!(b.read(reg::ISR), 0);
}

/// An enabled flag requests the channel's interrupt from the cycle after it
/// rises: channel 1 its own, and channels 2 and 3 the one they share. A flag
/// whose enable is clear requests nothing.
///
/// RM0490 rev 6 section 11.5 and table 46: TCIFx with TCIEx, HTIFx with HTIEx
/// and TEIFx with TEIEx. Table 56: vector 9 for channel 1 and 10 for channels
/// 2 and 3.
#[test]
fn an_enabled_flag_requests_the_channels_interrupt() {
    for (x, irq) in [(1, IRQ_CHANNEL1), (2, IRQ_CHANNEL2_3), (3, IRQ_CHANNEL2_3)] {
        let mut b = bench();
        b.at(E).copy(x, SOURCE, DESTINATION, 2, WORDS | TCIE);
        b.at(E + 5);
        assert!(!b.requested(irq, E + 5), "channel {x}: HTIF only");
        b.at(E + 9);
        assert!(!b.requested(irq, E + 9), "channel {x}: TCIF at {}", E + 9);
        b.at(E + 10);
        assert!(b.requested(irq, E + 10), "channel {x}");
        let other = IRQ_CHANNEL1 + IRQ_CHANNEL2_3 - irq;
        assert!(!b.requested(other, E + 10), "channel {x}: not the other");
    }
    let mut b = bench();
    b.at(E).copy(1, SOURCE, DESTINATION, 2, WORDS | HTIE);
    b.at(E + 5);
    assert!(b.requested(IRQ_CHANNEL1, E + 5), "HTIF with HTIE");
    let mut b = bench();
    b.at(E).copy(1, SOURCE, DESTINATION, 2, WORDS);
    b.at(E + 20);
    assert!(!b.requested(IRQ_CHANNEL1, E + 20), "no enables");
}

/// The interrupt enables may change while the channel is enabled.
///
/// RM0490 rev 6 section 11.6.3: TCIE, HTIE and TEIE are "not read-only when the
/// channel is enabled".
#[test]
fn the_interrupt_enables_change_while_enabled() {
    let mut b = bench();
    b.at(E).copy(1, SOURCE, DESTINATION, 0, WORDS);
    let ccr = MEM2MEM | WORDS | EN;
    b.set(reg::CCR, ccr | TCIE | HTIE | TEIE);
    assert_eq!(b.read(reg::CCR), ccr | TCIE | HTIE | TEIE);
    b.set(reg::CCR, ccr);
    assert_eq!(b.read(reg::CCR), ccr);
}

/// CGIFx clears all of a channel's flags. CTCIFx, CHTIFx and CTEIFx clear their
/// own, and GIFx with the last. Writing 0 does nothing.
///
/// RM0490 rev 6 section 11.6.2: an individual clear bit clears "the global flag
/// GIFx in the DMA_ISR register, provided that none of the two other individual
/// flags is set. Writing 0 into any flag clear bit has no effect."
#[test]
fn ifcr_clears_flags() {
    let mut b = bench();
    b.at(E).copy(1, SOURCE, DESTINATION, 1, WORDS).at(E + 10);
    b.set(reg::IFCR, 0);
    assert_eq!(b.read(reg::ISR), TCIF | HTIF | GIF);
    b.set(reg::IFCR, TCIF);
    assert_eq!(b.read(reg::ISR), HTIF | GIF);
    b.set(reg::IFCR, HTIF);
    assert_eq!(b.read(reg::ISR), 0);
    let mut b = bench();
    b.at(E).copy(2, SOURCE, DESTINATION, 1, WORDS).at(E + 10);
    b.set(reg::IFCR, GIF);
    assert_eq!(b.read(reg::ISR), (TCIF | HTIF | GIF) << 4, "channel 1's CGIF");
    b.set(reg::IFCR, GIF << 4);
    assert_eq!(b.read(reg::ISR), 0);
    assert_eq!(b.read(reg::IFCR), 0, "write-only");
}

/// DMA_ISR is read-only.
///
/// RM0490 rev 6 section 11.6.1: every bit is "r".
#[test]
fn isr_is_read_only() {
    let mut b = bench();
    b.at(E).copy(1, SOURCE, DESTINATION, 1, WORDS).at(E + 10);
    b.set(reg::ISR, 0);
    assert_eq!(b.read(reg::ISR), TCIF | HTIF | GIF);
}

/// A read from an address that nothing answers is a transfer error: the
/// channel is disabled, TEIF rises and requests the interrupt, and the item
/// is not counted. EN cannot be set again until TEIF is cleared.
///
/// RM0490 rev 6 section 11.4.7: "A DMA transfer error is generated when reading
/// from or writing to a reserved address space", the channel "is
/// automatically disabled", "The TEIFx bit of the DMA_ISR register is set. An
/// interrupt is then generated if the TEIE bit … is set", and EN "cannot be set
/// again by software … until the TEIFx bit of the DMA_ISR register is cleared".
#[test]
fn a_read_of_nothing_is_a_transfer_error() {
    let mut b = bench();
    let nothing = 0x2000_3000;
    b.at(E).copy(1, nothing, DESTINATION, 2, WORDS | TEIE);
    b.at(E + 1);
    assert_eq!(b.read(reg::CCR) & EN, EN);
    b.at(E + 2);
    assert_eq!(b.read(reg::CCR) & EN, 0);
    assert_eq!((b.read(reg::ISR), b.ndt(1)), (TEIF | GIF, 2));
    assert!(!b.requested(IRQ_CHANNEL1, E + 2));
    assert!(b.requested(IRQ_CHANNEL1, E + 3));
    b.at(E + 20);
    assert_eq!(b.ndt(1), 2, "nothing more");
    let ccr = MEM2MEM | WORDS | TEIE;
    b.set(at_channel(1, reg::CPAR), SOURCE).set(reg::CCR, ccr | EN);
    assert_eq!(b.read(reg::CCR), ccr, "EN stays clear while TEIF is set");
    b.set(reg::IFCR, TEIF).set(reg::CCR, ccr | EN);
    assert_eq!(b.read(reg::CCR), ccr | EN);
}

/// RCC may stop the clock once a transfer error has disabled the last
/// enabled channel and the error is seen to.
#[test]
fn a_transfer_error_lets_the_clock_stop() {
    let mut b = bench();
    b.at(E).copy(1, 0x2000_3000, DESTINATION, 1, WORDS).at(E + 10);
    b.set(reg::IFCR, TEIF);
    assert_eq!(b.mcu.write(RCC_AHBENR, Size::Word, FLASHEN), Ok(()));
}

/// After a transfer error, the arbiter starts again the next cycle, with its
/// two cycles of arbitration.
///
/// AN2548 rev 9 section 5.1.2: "When the DMA is idle or after the third step
/// has been completed on one channel, the DMA arbiter compares the priorities
/// of any pending DMA request".
#[test]
fn the_arbiter_starts_again_after_a_transfer_error() {
    // A read error at E + 2, and channel 2's arbitration from E + 3.
    let mut b = bench();
    b.at(E).copy(1, 0x2000_3000, DESTINATION, 1, WORDS);
    b.at(E + 1).copy(2, SOURCE, DESTINATION, 1, WORDS);
    b.at(E + 6);
    assert_eq!(b.ndt(2), 1);
    b.at(E + 7);
    assert_eq!(b.ndt(2), 0);
    // A write error at E + 4, and channel 2's arbitration from E + 5.
    let mut b = bench();
    b.at(E).copy(1, SOURCE, 0x2000_3000, 1, WORDS);
    b.at(E + 1).copy(2, SOURCE, DESTINATION, 1, WORDS);
    b.at(E + 8);
    assert_eq!(b.ndt(2), 1);
    b.at(E + 9);
    assert_eq!(b.ndt(2), 0);
}

/// A write to an address that nothing answers is a transfer error too.
///
/// RM0490 rev 6 section 11.4.7, as above.
#[test]
fn a_write_to_nothing_is_a_transfer_error() {
    let mut b = bench();
    b.at(E).copy(2, SOURCE, 0x2000_3000, 2, WORDS);
    b.at(E + 3);
    assert_eq!(b.read(reg::ISR), 0);
    b.at(E + 4);
    assert_eq!(b.read(reg::ISR), (TEIF | GIF) << 4);
    assert_eq!(b.read(at_channel(2, reg::CCR)) & EN, 0);
}

/// A channel enabled with DMA_CNDTRx at 0 moves nothing.
///
/// RM0490 rev 6 section 11.6.4: "If this bitfield is zero, no transfer can be
/// served whatever the channel status".
#[test]
fn a_channel_with_no_items_moves_nothing() {
    let mut b = bench();
    b.fill(SOURCE, &[1]).at(E).copy(1, SOURCE, DESTINATION, 0, WORDS);
    b.at(E + 20);
    assert_eq!((b.bytes(DESTINATION, 1), b.read(reg::ISR)), (vec![0], 0));
}

/// A channel without MEM2MEM waits for requests, and no peripheral makes any
/// yet, so it moves nothing. Disabled, it may then be set up again.
///
/// RM0490 rev 6 section 11.4.5: an enabled channel "may serve any DMA request
/// from the peripheral connected to this channel", and "Abort and restart a
/// channel … is supported".
#[test]
fn a_channel_waits_for_requests_without_mem2mem() {
    let mut b = bench();
    b.fill(SOURCE, &[1]).at(E);
    b.point(1, SOURCE, DESTINATION, 1).set(reg::CCR, WORDS | EN);
    b.at(E + 20);
    assert_eq!((b.bytes(DESTINATION, 1), b.ndt(1)), (vec![0], 1));
    b.set(reg::CCR, WORDS).set(reg::CNDTR, 2).set(reg::CCR, WORDS | EN);
    assert_eq!(b.ndt(1), 2);
}

/// Enabling a channel again after stopping it, without a new DMA_CNDTRx, is a
/// fault.
///
/// RM0490 rev 6 section 11.4.5: "Suspend and resume a channel … This case is
/// not supported by the DMA hardware".
#[test]
fn resuming_a_stopped_channel_is_refused() {
    let mut b = bench();
    b.at(E).point(1, SOURCE, DESTINATION, 1).set(reg::CCR, WORDS | EN);
    b.set(reg::CCR, WORDS);
    assert_eq!(
        b.write(reg::CCR, WORDS | EN),
        refused("a DMA channel enabled again without a new DMA_CNDTRx after it was stopped")
    );
}

/// Disabling a channel while it transfers is a fault: a memory-to-memory
/// channel transfers until its last item.
///
/// RM0490 rev 6 section 11.4.5: a channel may be stopped and restarted if "when
/// the software is disabling the channel, a DMA data transfer is not occurring
/// at the same time".
#[test]
fn disabling_a_channel_while_it_transfers_is_refused() {
    let mut b = bench();
    b.at(E).copy(1, SOURCE, DESTINATION, 4, WORDS);
    b.at(E + 7);
    let ccr = MEM2MEM | WORDS;
    assert_eq!(b.write(reg::CCR, ccr), refused("a DMA channel disabled while it transfers"));
    b.at(E + 30).set(reg::CCR, ccr);
    assert_eq!(b.read(reg::CCR), ccr, "done");
}

/// While EN is set, a change to DMA_CCRx other than of the interrupt enables
/// and EN, or to DMA_CNDTRx, DMA_CPARx or DMA_CMARx, is a fault. Writing what
/// they hold is not.
///
/// RM0490 rev 6 sections 11.6.3 to 11.6.6: each field "must not be written when
/// the channel is enabled".
#[test]
fn changes_while_enabled_are_refused() {
    let mut b = bench();
    let ccr = WORDS | EN;
    b.at(E).point(1, SOURCE, DESTINATION, 1).set(reg::CCR, ccr);
    let ccr_refusal = "a change of DMA_CCRx other than of TCIE, HTIE, TEIE or EN while EN is set";
    for bit in [DIR, CIRC, PINC, MINC, 1 << 8, 1 << 10, 1 << 12, MEM2MEM] {
        assert_eq!(b.write(reg::CCR, ccr ^ bit), refused(ccr_refusal), "{bit:#x}");
    }
    let refusal = "a change of DMA_CNDTRx, DMA_CPARx, DMA_CMARx or DMA_CCCFGRx while EN is set";
    for (register, value) in [(reg::CNDTR, 1), (reg::CPAR, SOURCE), (reg::CMAR, DESTINATION)] {
        assert_eq!(b.write(register, value + 1), refused(refusal));
        assert_eq!(b.write(register, value), Ok(()));
    }
}

/// MEM2MEM with CIRC, the reserved sizes and reserved bits are faults.
///
/// RM0490 rev 6 section 11.4.5: "The memory-to-memory mode must not be used in
/// circular mode." Section 11.6.3: PSIZE and MSIZE "11: Reserved", and bits
/// 31:15 "Reserved, must be kept at reset value". Section 11.6.4: bits 31:16 of
/// DMA_CNDTRx are reserved. Section 11.6.2: bits 31:28 of DMA_IFCR are
/// reserved, and table 43 gives the C031 three channels.
#[test]
fn reserved_settings_are_refused() {
    let mut b = bench();
    assert_eq!(
        b.write(reg::CCR, MEM2MEM | CIRC | EN),
        refused("a DMA channel enabled with both MEM2MEM and CIRC")
    );
    assert_eq!(b.write(reg::CCR, MEM2MEM | CIRC), Ok(()), "only enabling them is");
    for size in [PSIZE, MSIZE] {
        assert_eq!(b.write(reg::CCR, size), refused("a reserved size (11) in DMA_CCRx"));
    }
    assert_eq!(b.write(reg::CCR, 1 << 15), refused("a reserved bit of DMA_CCRx"));
    assert_eq!(b.write(reg::CNDTR, 0x1_0000), refused("a reserved bit of DMA_CNDTRx"));
    assert_eq!(b.write(reg::CNDTR, 0xFFFF), Ok(()));
    assert_eq!(
        b.write(reg::IFCR, 1 << 12),
        refused("a bit of DMA_IFCR that is reserved, or for a channel the chip does not have")
    );
}

/// A transfer to or from the registers of a peripheral off the APB, such as
/// RCC on the AHB, is a fault, as AN2548 rev 9 gives no time for a write to
/// one.
#[test]
fn a_transfer_with_a_peripheral_off_the_apb_is_refused() {
    let mut b = bench();
    b.at(E).copy(1, 0x4002_1038, DESTINATION, 1, WORDS);
    let time = b.mcu.time_of_cycle(E + 10);
    assert_eq!(
        b.mcu.advance_to(time),
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "DMA1".into(),
            fault: PeripheralFault::Unmodelled {
                what: "a DMA transfer to or from the registers of a peripheral off the APB"
            },
        }))
    );
}

/// A write to flash stops the run, as the flash interface does not model
/// programming by the DMA.
#[test]
fn a_transfer_to_flash_is_refused() {
    let mut b = bench();
    b.at(E).copy(1, SOURCE, 0x0800_1000, 1, WORDS);
    let time = b.mcu.time_of_cycle(E + 10);
    let fault = ComponentFault::Peripheral {
        peripheral: "FLASH".into(),
        fault: PeripheralFault::Unmodelled { what: "a write to the flash by a debugger or a DMA" },
    };
    assert_eq!(b.mcu.advance_to(time), Err(in_u1(fault)));
}

/// Byte and halfword accesses are faults, and so are accesses with the clock
/// off.
///
/// RM0490 rev 6 section 11.6: "The DMA registers have to be accessed by words
/// (32-bit)."
#[test]
fn accesses_are_words_with_the_clock_on() {
    let mut b = bench();
    let refusal = "a byte or halfword access to a DMA register";
    assert_eq!(b.mcu.read(DMA, Size::Byte), refused(refusal));
    assert_eq!(b.mcu.write(DMA + reg::CCR, Size::Half, 0), refused(refusal));
    b.mcu.write(RCC_AHBENR, Size::Word, FLASHEN).unwrap();
    assert_eq!(b.mcu.read(DMA, Size::Word), refused("a DMA with its clock disabled in RCC"));
}

/// The registers reset to 0, and the reserved space between channels has no
/// model.
///
/// RM0490 rev 6 table 47.
#[test]
fn the_registers_reset_to_zero() {
    let mut b = bench();
    for offset in (0..0x40).step_by(4).filter(|offset| offset % reg::STRIDE != 4) {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
    }
    for offset in [0x18, 0x40, 0x44] {
        let no_model = Err(in_u1(ComponentFault::Peripheral {
            peripheral: "DMA1".into(),
            fault: PeripheralFault::NoModel { register: None, offset },
        }));
        assert_eq!(b.mcu.read(DMA + offset, Size::Word), no_model, "{offset:#x}");
    }
}

/// Copies a table from flash to SRAM with channel 1, and in its interrupt
/// handler shows the copy on PA0 to PA7.
///
/// RM0490 rev 6 section 11.4.5 for the channel's set-up, and table 56 for the
/// vector.
#[test]
fn firmware_copies_a_table_and_takes_the_interrupt() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .org 0x40 + 9 * 4
            .word channel1
            .thumb_func
        main:
            ldr r0, =0x40021000   @ RCC
            movs r1, #1
            str r1, [r0, #0x34]   @ IOPENR: GPIOA
            ldr r1, =0x101
            str r1, [r0, #0x38]   @ AHBENR: DMA1, and FLASH as after reset
            ldr r0, =0x50000000   @ GPIOA_MODER: PA0 to PA7 outputs
            ldr r1, =0xEBFF5555
            str r1, [r0]
            ldr r0, =0x40020000   @ DMA1
            ldr r1, =table
            str r1, [r0, #0x10]   @ CPAR1
            ldr r1, =0x20000400
            str r1, [r0, #0x14]   @ CMAR1
            movs r1, #4
            str r1, [r0, #0x0C]   @ CNDTR1
            ldr r1, =0x40C3       @ MEM2MEM, MINC, PINC, bytes, TCIE, EN
            str r1, [r0, #0x08]
            ldr r0, =0xE000E100   @ NVIC_ISER
            ldr r1, =1 << 9
            str r1, [r0]
        idle:
            wfi
            b idle

            .thumb_func
        channel1:
            ldr r0, =0x40020000
            movs r1, #1
            str r1, [r0, #0x04]   @ IFCR: CGIF1
            ldr r1, =0x20000400
            ldrb r2, [r1, #3]     @ the last byte copied
            ldr r0, =0x50000014   @ GPIOA_ODR
            str r2, [r0]
            bx lr

            .ltorg
            .align 2
        table:
            .byte 0x11, 0x22, 0x33, 0xA5
        "
    );
    let config = Config::new(device()).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(2000)), Ok(Stop::Deadline));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    let shown = (0..8).fold(0u32, |byte, bit| {
        let pin = mcu.pad(&format!("PA{bit}")).unwrap();
        match mcu.nets().level(pin) {
            Level::High => byte | 1 << bit,
            Level::Low => byte,
            level => panic!("PA{bit} is {level:?}"),
        }
    });
    assert_eq!(shown, 0xA5);
    assert_eq!(mcu.read(0x2000_0400, Size::Word), Ok(0xA533_2211));
}

/// USART2, on the APB, and its USART_BRR, whose bits 31:16 are reserved.
const USART2_BRR: u32 = 0x4000_4400 + 0x0C;

/// A byte or halfword that the DMA writes to a register that takes words, as
/// USART_BRR does, is a word with it in every lane, and a byte read from one
/// is the lane of its address: the DMA's access is the CPU's.
///
/// RM0490 rev 6 section 11.4.6: "An AHB byte write transfer of 0xB0 to one of
/// the 0x0, 0x1, 0x2, or 0x3 addresses, is converted to an APB word write
/// transfer of 0xB0B0B0B0 to the 0x0 address", and the same for a half-word,
/// and section 2.1: "the bridge duplicates the 16- or 8-bit data to feed the
/// 32-bit vector".
#[test]
fn a_narrow_item_goes_to_every_lane_of_a_peripheral_register() {
    let mut b = bench();
    b.mcu.write(0x4002_103C, Size::Word, 1 << 17).unwrap(); // RCC_APBENR1: USART2
    b.fill(SOURCE, &[0x21]);
    b.point(1, USART2_BRR + 1, SOURCE, 1).set(reg::CCR, MEM2MEM | DIR | EN);
    b.at(E);
    assert_eq!(b.mcu.read(USART2_BRR, Size::Word), Ok(0x2121));
    b.mcu.write(USART2_BRR, Size::Word, 0x1234).unwrap();
    b.point(2, USART2_BRR + 1, DESTINATION, 1).set(at_channel(2, reg::CCR), MEM2MEM | EN);
    b.at(2 * E);
    assert_eq!(b.bytes(DESTINATION, 1), [0x12]);
    b.fill(SOURCE, &[0xCD, 0xAB]);
    b.point(3, USART2_BRR + 2, SOURCE, 1);
    b.set(at_channel(3, reg::CCR), MEM2MEM | DIR | msize(16) | psize(16) | EN);
    b.at(3 * E);
    assert_eq!(b.mcu.read(USART2_BRR, Size::Word), Ok(0xABCD), "the upper half in the lower");
}

/// PWR's registers, at its base in RM0490 rev 6 table 7.
const PWR: u32 = 0x4000_7000;

/// The bench at cycle `E`, with PWR clocked (RCC_APBENR1's PWREN, RM0490 rev 6
/// section 6.4.14) and channel 1 copying `count` words `word` from `from` to
/// `to`, the same register each time if `to` is PWR's.
fn copying(from: u32, to: u32, count: u32, word: u32) -> Bench {
    let mut b = bench();
    let apbenr1 = b.mcu.read(0x4002_103C, Size::Word).unwrap();
    b.mcu.write(0x4002_103C, Size::Word, apbenr1 | 1 << 28).unwrap();
    let word = word.to_le_bytes();
    b.fill(SOURCE, &[word, word].concat());
    let ccr = if to >= PWR { WORDS & !MINC } else { WORDS };
    b.at(E).copy(1, from, to, count, ccr);
    b
}

/// A write to most of PWR's registers takes three APB cycles more than
/// another peripheral's, and to PWR_CR1 none, which delays the next item: of
/// two, the second is written at E + 10 with none, and at E + 13 with three.
///
/// RM0490 rev 6 sections 5.4.1, 5.4.7 and 5.4.18: PWR_SCR "Requires three
/// extra APB clock cycles", and PWR_BKPxR "three (writing) or two (reading)".
/// AN2548 rev 9 section 5.1.2: two APB cycles otherwise.
#[test]
fn a_dma_write_to_pwr_takes_its_extra_apb_cycles() {
    use pwr::reg;
    // PWR_CR1's reset value leaves it as it is, and 0 clears nothing in
    // PWR_SCR.
    let cr1 = pwr::CR1_RESET;
    for (register, word, extra) in [(reg::CR1, cr1, 0), (reg::SCR, 0, 3), (reg::BKP0R, 1, 3)] {
        let mut b = copying(SOURCE, PWR + register, 2, word);
        b.at(E + 9 + extra);
        assert_eq!(b.ndt(1), 1, "{register:#x}");
        b.at(E + 10 + extra);
        assert_eq!(b.ndt(1), 0, "{register:#x}");
    }
}

/// A read of most of PWR's registers takes two APB cycles more than another
/// peripheral's, and of PWR_SR2 none: the item is written to memory at E + 4
/// with none, and at E + 6 with two.
///
/// RM0490 rev 6 sections 5.4.5, 5.4.6 and 5.4.18: PWR_SR1 "Requires two extra
/// APB clock cycles", and PWR_BKPxR "three (writing) or two (reading)".
#[test]
fn a_dma_read_from_pwr_takes_its_extra_apb_cycles() {
    use pwr::reg;
    for (register, extra) in [(reg::SR2, 0), (reg::SR1, 2), (reg::BKP0R, 2)] {
        let mut b = copying(PWR + register, DESTINATION, 1, 0);
        b.at(E + 3 + extra);
        assert_eq!(b.ndt(1), 1, "{register:#x}");
        b.at(E + 4 + extra);
        assert_eq!(b.ndt(1), 0, "{register:#x}");
    }
}

/// A C031 whose DMA has the seven channels and the three interrupts of the
/// STM32G071's: RM0444 rev 6 table 61. The third is this chip's DMAMUX's.
fn seven_channels() -> &'static Description {
    let mut device = device().clone();
    let dma = device.peripherals.iter_mut().find(|peripheral| peripheral.name == "DMA1").unwrap();
    let third: Vec<_> = dma.registers.iter().filter(|r| r.name.ends_with('3')).cloned().collect();
    for x in 4..=7 {
        dma.registers.extend(third.iter().cloned().map(|mut register| {
            register.name = register.name.replace('3', &x.to_string());
            register.address += (x - 3) * reg::STRIDE;
            register
        }));
    }
    dma.interrupts.push(11);
    dma.interrupt_names.push("Channel4_5_6_7".to_string());
    Box::leak(Box::new(device))
}

/// Each channel of a DMA with seven copies, and requests the interrupt that
/// the description names for it.
#[test]
fn a_dma_with_seven_channels_requests_the_interrupt_of_each() {
    for (x, irq) in (1..).zip([9, 10, 10, 11, 11, 11, 11]) {
        let mut b = bench_on(seven_channels());
        b.fill(SOURCE, &[1, 2, 3, 4])
            .at(E)
            .copy(x, SOURCE, DESTINATION, 1, WORDS | TCIE)
            .at(E + 20);
        assert_eq!(b.bytes(DESTINATION, 4), [1, 2, 3, 4], "channel {x}");
        assert_eq!(b.read(reg::ISR), (GIF | TCIF | HTIF) << (4 * (x - 1)), "channel {x}");
        let requested: Vec<_> = (9..=11).filter(|&irq| b.requested(irq, E + 20)).collect();
        assert_eq!(requested, [irq], "channel {x}");
    }
}
