//! Tests of the STM32F4's DMA on a whole STM32F411 whose core sleeps, while the
//! test reads and writes registers at chosen cycles, as a debugger would.
//!
//! The timing is that of AN4031 rev 3 tables 4 and 5: a port granted at cycle
//! c, for arbitration, reaches memory at c + 2, after the address, and is done
//! with that cycle. A peripheral on an APB at HCLK's frequency takes it until
//! c + 4. TIM2's update event is the request where one is needed, and TIM3's
//! compare registers are what a stream reads or writes at the peripheral port.

use microsim_arm::v7m::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::{ComponentFault, Fault, FindingKind, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32f411::{Config, device};
use crate::testing::boot0_low;

/// RM0383 rev 4 table 1.
const DMA1: u32 = 0x4002_6000;
const DMA2: u32 = 0x4002_6400;
const TIM1: u32 = 0x4001_0000;
const TIM2: u32 = 0x4000_0000;
const TIM3: u32 = 0x4000_0400;
const RCC: u32 = 0x4002_3800;
const GPIOA: u32 = 0x4002_0000;

/// RCC_AHB1ENR's GPIOAEN, DMA1EN and DMA2EN (section 6.3.9).
const AHB1ENR: u32 = GPIOAEN | 1 << 21 | 1 << 22;
const GPIOAEN: u32 = 1 << 0;

/// TIMx_DIER, TIMx_EGR and TIMx_CCR1 (section 13.4).
const DIER: u32 = 0x0C;
const EGR: u32 = 0x14;
const CCR1: u32 = 0x34;
/// TIMx_DIER's UDE and CC1DE, and TIMx_EGR's UG and CC1G.
const UDE: u32 = 1 << 8;
const CC1DE: u32 = 1 << 9;
const UG: u32 = 1 << 0;
const CC1G: u32 = 1 << 1;

/// Where the tests' blocks are, in SRAM.
const SOURCE: u32 = 0x2000_0400;
const DESTINATION: u32 = 0x2000_0800;

/// The cycle at which most tests enable their stream.
const E: u64 = 200;

/// PSIZE and MSIZE of 8, 16 and 32 bits.
const fn psize(bits: u32) -> u32 {
    (bits / 16) << 11
}

const fn msize(bits: u32) -> u32 {
    (bits / 16) << 13
}

/// CHSEL.
const fn channel(y: u32) -> u32 {
    y << 25
}

/// MBURST and PBURST.
const fn mburst(bits: u32) -> u32 {
    bits << 23
}

const fn pburst(bits: u32) -> u32 {
    bits << 21
}

/// Words from memory to memory.
const WORDS: u32 = MEMORY_TO_MEMORY | MINC | PINC | psize(32) | msize(32);
/// Words from TIM3 to memory at each update of TIM2, on DMA1's stream 1 or 7,
/// and from memory to TIM3 (table 27).
const FROM_TIM3: u32 = channel(3) | MINC | psize(32) | msize(32);
const TO_TIM3: u32 = FROM_TIM3 | TO_PERIPHERAL;

struct Bench {
    mcu: Standalone,
}

/// A DMA of the bench.
struct Dma<'a> {
    b: &'a mut Bench,
    base: u32,
}

impl Bench {
    /// The chip with its core asleep, the DMAs, GPIOA and TIM1 to TIM3 clocked,
    /// and TIM2 requesting the DMA at its update events.
    fn new() -> Self {
        let elf = thumb_asm!(
            "
                .word 0x20001000, main
                .thumb_func
            main:
                wfi
                b main
            "
        );
        let mut mcu = boot0_low(Config::new(device()).skip_start_up()).unwrap();
        mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
        let mut b = Bench { mcu };
        b.set(RCC + 0x30, AHB1ENR).set(RCC + 0x40, 0b11).set(RCC + 0x44, 1);
        b.set(TIM2 + DIER, UDE);
        b
    }

    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    /// Let the chip run up to `cycle`, where the run stops before. Returns what
    /// the model refused.
    fn refused_by(&mut self, cycle: u64) -> String {
        let time = self.mcu.time_of_cycle(cycle);
        what(self.mcu.advance_to(time).unwrap_err())
    }

    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn get(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    /// Fill memory from `addr` with `bytes`.
    fn fill(&mut self, addr: u32, bytes: &[u8]) -> &mut Self {
        for (i, &byte) in (0..).zip(bytes) {
            self.mcu.write(addr + i, Size::Byte, byte.into()).unwrap();
        }
        self
    }

    /// The `count` bytes of memory from `addr`.
    fn bytes(&mut self, addr: u32, count: u32) -> Vec<u8> {
        (0..count).map(|i| self.mcu.read(addr + i, Size::Byte).unwrap() as u8).collect()
    }

    /// Request the DMA by an update event of TIM2 at `cycle`.
    fn request(&mut self, cycle: u64) -> &mut Self {
        self.at(cycle).set(TIM2 + EGR, UG)
    }

    fn dma1(&mut self) -> Dma<'_> {
        Dma { b: self, base: DMA1 }
    }

    fn dma2(&mut self) -> Dma<'_> {
        Dma { b: self, base: DMA2 }
    }

    fn findings(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }
}

/// What a model refused with `fault`.
fn what(fault: Fault) -> String {
    match fault {
        Fault::Component {
            fault: ComponentFault::Peripheral { fault: PeripheralFault::Unmodelled { what }, .. },
            ..
        } => what.into(),
        fault => panic!("{fault:?}"),
    }
}

impl Dma<'_> {
    fn set(&mut self, x: u32, register: u32, value: u32) -> &mut Self {
        self.b.set(self.base + register + reg::STRIDE * x, value);
        self
    }

    fn get(&mut self, x: u32, register: u32) -> u32 {
        self.b.get(self.base + register + reg::STRIDE * x)
    }

    /// Set stream `x` up to move `count` items between `par` and `m0ar`.
    fn point(&mut self, x: u32, par: u32, m0ar: u32, count: u32) -> &mut Self {
        self.set(x, reg::PAR, par).set(x, reg::M0AR, m0ar).set(x, reg::NDTR, count)
    }

    fn enable(&mut self, x: u32, cr: u32) -> &mut Self {
        self.set(x, reg::CR, cr | EN)
    }

    /// What the model refuses in enabling stream `x`.
    fn refused(&mut self, x: u32, cr: u32) -> String {
        let addr = self.base + reg::CR + reg::STRIDE * x;
        what(self.b.mcu.write(addr, Size::Word, cr | EN).unwrap_err())
    }

    fn ndt(&mut self, x: u32) -> u32 {
        self.get(x, reg::NDTR)
    }

    fn enabled(&mut self, x: u32) -> bool {
        self.get(x, reg::CR) & EN != 0
    }

    /// The flags of stream `x`, as those of stream 0.
    fn flags(&mut self, x: u32) -> u32 {
        let register = if x < 4 { reg::LISR } else { reg::HISR };
        self.b.get(self.base + register) >> FLAGS_AT[x as usize % 4] & 0x3F
    }
}

// ---- memory to memory ----

/// A memory-to-memory stream copies the block without a request, and is
/// disabled after it.
///
/// RM0383 rev 4 section 9.3.6: "the stream immediately starts to fill the FIFO
/// up to the threshold level". Section 9.3.13: after the end of the transfer
/// "the DMA is stopped (EN bit in DMA_SxCR register is cleared by Hardware)".
/// Section 9.5.6: NDT stays at zero.
#[test]
fn a_memory_to_memory_stream_copies_the_block_and_is_disabled() {
    let mut b = Bench::new();
    let block: Vec<u8> = (1..=24).collect();
    b.fill(SOURCE, &block).at(E).dma2().point(0, SOURCE, DESTINATION, 6).enable(0, WORDS);
    b.at(E + 100);
    assert_eq!(b.bytes(DESTINATION, 28), [&block[..], &[0; 4]].concat());
    let mut dma = b.dma2();
    assert_eq!((dma.ndt(0), dma.enabled(0), dma.flags(0)), (0, false, TCIF | HTIF));
    assert_eq!((dma.get(0, reg::PAR), dma.get(0, reg::M0AR)), (SOURCE, DESTINATION));
}

/// Each port takes three cycles for an access to memory: arbitration, the
/// address and the transfer.
///
/// AN4031 rev 3 tables 4 and 5, with tBMA "equal to zero" on the STM32F411. The
/// stream is granted the peripheral port at E and reads at E + 2. The memory
/// port, granted at E + 3, writes at E + 5.
#[test]
fn an_access_to_memory_takes_three_cycles_at_each_port() {
    let mut b = Bench::new();
    b.fill(SOURCE, &[1, 2, 3, 4]);
    b.at(E).dma2().set(0, reg::FCR, DMDIS).point(0, SOURCE, DESTINATION, 1).enable(0, WORDS);
    b.at(E + 1).fill(SOURCE, &[9]);
    assert_eq!(b.dma2().ndt(0), 1);
    b.at(E + 2).fill(SOURCE, &[7]);
    assert_eq!(b.dma2().ndt(0), 0);
    b.at(E + 4);
    assert_eq!((b.bytes(DESTINATION, 1), b.dma2().flags(0)), (vec![0], 0));
    b.at(E + 5);
    assert_eq!((b.bytes(DESTINATION, 1), b.dma2().flags(0)), (vec![9], TCIF | HTIF));
}

/// Data are packed and unpacked between PSIZE and MSIZE, little-endian, and
/// DMA_SxNDTR counts items of PSIZE.
///
/// RM0383 rev 4 section 9.3.10 and table 31, with PINCOS clear and set. With
/// PINCOS the peripheral address moves by 4 for each item.
#[test]
fn data_are_packed_as_table_31_gives() {
    let source: Vec<u8> = (0..64).collect();
    for (from, to, pincos) in [8, 16, 32]
        .into_iter()
        .flat_map(|from| [8, 16, 32].map(|to| (from, to)))
        .flat_map(|(from, to)| [(from, to, false), (from, to, true)])
    {
        let mut b = Bench::new();
        let (item, count) = (from / 8, 16 / (from / 8));
        let offset = if pincos { PINCOS } else { 0 };
        let cr = MEMORY_TO_MEMORY | MINC | PINC | psize(from) | msize(to) | offset;
        b.fill(SOURCE, &source).at(E);
        b.dma2().point(0, SOURCE, DESTINATION, count).enable(0, cr);
        b.at(E + 200);
        let step = if pincos { 4 } else { item };
        let expected: Vec<u8> =
            (0..count).flat_map(|i| (0..item).map(move |j| (i * step + j) as u8)).collect();
        assert_eq!(b.bytes(DESTINATION, 16), expected, "{from} to {to} bits, {pincos}");
        assert_eq!(b.bytes(DESTINATION + 16, 1), [0]);
        assert_eq!(b.dma2().flags(0) & TCIF, TCIF);
    }
}

/// The memory port starts once the FIFO is filled to FTH, and FS shows the
/// level.
///
/// RM0383 rev 4 section 9.5.10: FTH's quarters of the FIFO, and FS's ranges.
/// Words arrive at the peripheral port at E + 3 and every three cycles after.
/// The memory port writes the first two cycles after the one that reaches the
/// threshold.
#[test]
fn the_fifo_is_emptied_from_its_threshold() {
    for threshold in 0..4 {
        let mut b = Bench::new();
        b.fill(SOURCE, &[1; 64]).at(E);
        b.dma2().set(0, reg::FCR, DMDIS | threshold);
        b.dma2().point(0, SOURCE, DESTINATION, 16).enable(0, WORDS);
        assert_eq!(b.dma2().get(0, reg::FCR) & FS, 0b100 << 3, "empty");
        for words in 1..=threshold + 1 {
            b.at(E + 3 * u64::from(words));
            let status = if words == 4 { 0b101 } else { words };
            assert_eq!(b.dma2().get(0, reg::FCR) & FS, status << 3, "{words} words");
        }
        let reached = E + 3 * u64::from(threshold + 1);
        b.at(reached + 1);
        assert_eq!(b.bytes(DESTINATION, 1), [0], "{threshold}");
        b.at(reached + 2);
        assert_eq!(b.bytes(DESTINATION, 1), [1], "{threshold}");
    }
}

/// A memory burst moves its beats in cycles that follow each other.
///
/// RM0383 rev 4 section 9.3.11: "each group of transfers that form a burst are
/// indivisible". AN4031 rev 3 table 4 note 3: "INC4 tEDT= 4 AHB cycles". With a
/// full FIFO as the threshold, the fourth word arrives at E + 12.
#[test]
fn a_burst_of_four_takes_four_cycles_of_transfer() {
    let mut b = Bench::new();
    b.fill(SOURCE, &[1; 16]).at(E);
    b.dma2().set(0, reg::FCR, DMDIS | 0b11);
    b.dma2().point(0, SOURCE, DESTINATION, 4).enable(0, WORDS | mburst(0b01));
    for (cycle, words) in [(13, 0), (14, 1), (15, 2), (16, 3), (17, 4)] {
        b.at(E + cycle);
        let written = b.bytes(DESTINATION, 16).iter().map(|&byte| u32::from(byte)).sum::<u32>();
        assert_eq!(written, 4 * words, "E + {cycle}");
    }
    assert_eq!(b.dma2().flags(0), TCIF | HTIF);
}

/// What is left at the end of a block and makes no whole burst goes in single
/// transfers.
///
/// RM0383 rev 4 section 9.3.12: "the remaining data to be transferred is
/// managed in single mode by the DMA, even if a burst transaction was
/// requested".
#[test]
fn the_end_of_a_block_goes_in_single_transfers() {
    for burst in [mburst(0b01), pburst(0b01), mburst(0b10) | pburst(0b10)] {
        let mut b = Bench::new();
        let block: Vec<u8> = (1..=27).collect();
        b.fill(SOURCE, &block).at(E).dma2().set(0, reg::FCR, DMDIS | 0b11);
        let cr = MEMORY_TO_MEMORY | MINC | PINC | burst;
        b.dma2().point(0, SOURCE, DESTINATION, 27).enable(0, cr);
        b.at(E + 200);
        assert_eq!(b.bytes(DESTINATION, 28), [&block[..], &[0]].concat(), "{burst:#x}");
        assert!(!b.dma2().enabled(0));
    }
}

/// A threshold that is not a whole number of memory bursts sets FEIF as the
/// stream is enabled, and disables it.
///
/// RM0383 rev 4 table 33. Section 9.3.12: "a FIFO error … is generated when the
/// stream is enabled, then the stream is automatically disabled".
#[test]
fn a_memory_burst_that_does_not_fit_the_threshold_sets_feif() {
    // For each MSIZE, the thresholds allowed for INCR4, INCR8 and INCR16.
    let allowed: [(u32, [&[u32]; 3]); 3] =
        [(8, [&[0, 1, 2, 3], &[1, 3], &[3]]), (16, [&[1, 3], &[3], &[]]), (32, [&[3], &[], &[]])];
    for (size, bursts) in allowed {
        for (burst, allowed) in (1..).zip(bursts) {
            for threshold in 0..4 {
                let mut b = Bench::new();
                b.at(E).dma2().set(0, reg::FCR, DMDIS | threshold);
                let cr = MEMORY_TO_MEMORY | psize(size) | msize(size) | mburst(burst);
                b.dma2().point(0, SOURCE, DESTINATION, 64).enable(0, cr);
                let fits = allowed.contains(&threshold);
                let expected = if fits { 0 } else { FEIF };
                let mut dma = b.dma2();
                assert_eq!(dma.flags(0), expected, "{size} {burst} {threshold}");
                assert_eq!(dma.enabled(0), fits, "{size} {burst} {threshold}");
            }
        }
    }
}

/// The stream with the higher PL goes first, and of equals the one with the
/// lower number. In the last cycle of its access the port takes another
/// stream, so two at once take turns.
///
/// RM0383 rev 4 section 9.3.4. AN4031 rev 3 figure 16: the next stream's tPA is
/// in the last cycle of the first's transfer.
#[test]
fn a_port_serves_the_stream_with_the_highest_priority_first() {
    for (levels, first) in [([0, 0], 2), ([0, 1], 5), ([3, 2], 2), ([1, 1], 2)] {
        let mut b = Bench::new();
        b.at(E).fill(SOURCE, &[1; 8]);
        // Stream 0 has the port as the others are enabled.
        b.dma2().point(0, SOURCE, DESTINATION + 0x100, 1).enable(0, WORDS);
        for (x, level) in [(2, levels[0]), (5, levels[1])] {
            b.dma2().point(x, SOURCE, DESTINATION + 0x10 * x, 2).enable(x, WORDS | level << 16);
        }
        let second = 7 - first;
        // Stream 0 reads at E + 2, its last cycle, in which the first of the
        // others is granted. It reads at E + 4, and the other at E + 6.
        b.at(E + 3);
        assert_eq!((b.dma2().ndt(first), b.dma2().ndt(second)), (2, 2), "{levels:?}");
        b.at(E + 4);
        assert_eq!((b.dma2().ndt(first), b.dma2().ndt(second)), (1, 2), "{levels:?}");
        b.at(E + 6);
        assert_eq!((b.dma2().ndt(first), b.dma2().ndt(second)), (1, 1), "{levels:?}");
        b.at(E + 8);
        assert_eq!((b.dma2().ndt(first), b.dma2().ndt(second)), (0, 1), "{levels:?}");
    }
}

/// Clearing EN lets the access under way end, sends what the FIFO holds to
/// memory, and sets TCIF. EN reads 1 until then, and DMA_SxNDTR keeps what was
/// left.
///
/// RM0383 rev 4 section 9.3.12, "FIFO flush", and section 9.3.14: "The stream
/// may take time to be disabled (ongoing transfer is completed first)."
#[test]
fn clearing_en_flushes_the_fifo_and_sets_tcif() {
    let mut b = Bench::new();
    let block: Vec<u8> = (1..=64).collect();
    b.fill(SOURCE, &block).at(E).dma2().set(0, reg::FCR, DMDIS | 0b11);
    b.dma2().point(0, SOURCE, DESTINATION, 16).enable(0, WORDS);
    // The third word is under way: granted at E + 6, read at E + 8.
    b.at(E + 7).dma2().set(0, reg::CR, 0);
    assert_eq!((b.dma2().enabled(0), b.dma2().flags(0)), (true, 0));
    // The words are written at E + 9, 12 and 15.
    b.at(E + 14);
    assert_eq!((b.dma2().enabled(0), b.dma2().flags(0)), (true, 0));
    assert_eq!(b.bytes(DESTINATION, 12), [&block[..8], &[0; 4]].concat());
    b.at(E + 20);
    let mut dma = b.dma2();
    assert_eq!((dma.enabled(0), dma.flags(0), dma.ndt(0)), (false, TCIF, 13));
    assert_eq!(b.bytes(DESTINATION, 16), [&block[..12], &[0; 4]].concat());
}

/// A flush that has less than an item for memory is refused: section 9.3.12
/// has "memory is written with an undesired value".
#[test]
fn a_flush_of_half_an_item_is_refused() {
    let mut b = Bench::new();
    b.at(E).dma2().point(0, SOURCE, DESTINATION, 8);
    b.dma2().enable(0, MEMORY_TO_MEMORY | psize(8) | msize(32));
    b.at(E + 1).dma2().set(0, reg::CR, 0);
    let what = b.refused_by(E + 20);
    assert_eq!(what, "a DMA stream disabled with less than an item of MSIZE in its FIFO");
}

/// An access that nothing answers sets TEIF and disables the stream, and TEIE
/// requests the interrupt.
///
/// RM0383 rev 4 section 9.3.18: TEIF is set when "A bus error occurs during a
/// DMA read or a write access", and "the faulty stream is automatically
/// disabled".
#[test]
fn a_bus_error_sets_teif_and_disables_the_stream() {
    const NOTHING: u32 = 0x3000_0000;
    for (from, to) in [(NOTHING, DESTINATION), (SOURCE, NOTHING)] {
        let mut b = Bench::new();
        b.at(E).dma2().point(0, from, to, 4).enable(0, WORDS | TEIE);
        b.at(E + 50);
        assert_eq!((b.dma2().flags(0) & (TEIF | TCIF), b.dma2().enabled(0)), (TEIF, false));
        assert_eq!(*b.mcu.chip.io.interrupts(E + 50), Lines::line(56));
    }
}

/// Each stream has its interrupt, which each flag requests with its enable, and
/// its flags in DMA_LISR or DMA_HISR, which DMA_LIFCR and DMA_HIFCR clear.
///
/// RM0383 rev 4 table 37, sections 9.4 and 9.5.1 to 9.5.4.
#[test]
fn each_stream_has_its_flags_and_its_interrupt() {
    let irqs = [56, 57, 58, 59, 60, 68, 69, 70];
    let shifts = [0, 6, 16, 22, 0, 6, 16, 22];
    for (x, (irq, shift)) in (0..).zip(irqs.into_iter().zip(shifts)) {
        let mut b = Bench::new();
        b.at(E).dma2().point(x, SOURCE, DESTINATION, 1).enable(x, WORDS | TCIE);
        b.at(E + 50);
        let (status, clear) = if x < 4 { (reg::LISR, reg::LIFCR) } else { (reg::HISR, reg::HIFCR) };
        assert_eq!(b.get(DMA2 + status), (TCIF | HTIF) << shift, "stream {x}");
        assert_eq!(*b.mcu.chip.io.interrupts(E + 50), Lines::line(irq), "stream {x}");
        b.set(DMA2 + clear, TCIF << shift);
        assert_eq!(b.get(DMA2 + status), HTIF << shift, "stream {x}");
        assert_eq!(*b.mcu.chip.io.interrupts(E + 50), Lines::NONE, "stream {x}");
        // ST's drivers write all six bits, though bit 1 is reserved.
        b.set(DMA2 + clear, 0x3F << shift);
        assert_eq!(b.get(DMA2 + status), 0, "stream {x}");
    }
}

/// HTIF rises once half the data are at the destination: after the second of
/// four words, and after the third of five.
///
/// RM0383 rev 4 section 9.3.17. It does not say when for an odd number: an
/// STM32F411RET6 set HTIF after 2 of 3 items, 3 of 5 and 4 of 7.
#[test]
fn htif_rises_with_half_the_data_at_the_destination() {
    for (count, half) in [(1, 1), (4, 2), (5, 3)] {
        let mut b = Bench::new();
        b.fill(SOURCE, &[1; 32]).at(E).dma2().set(0, reg::FCR, DMDIS);
        b.dma2().point(0, SOURCE, DESTINATION, count).enable(0, WORDS);
        // Words are written from E + 5, every three cycles.
        let risen = (E..E + 40).find(|&cycle| b.at(cycle).dma2().flags(0) & HTIF != 0);
        assert_eq!(risen, Some(E + 2 + 3 * half), "{count}");
    }
}

// ---- requests ----

/// Every request of tables 27 and 28 reaches its streams on its channel, and a
/// stream on a channel with a dash is refused.
///
/// RM0383 rev 4 tables 27 and 28, transcribed here as they are printed, with
/// the requests of one cell joined by `+`.
#[test]
fn the_streams_serve_the_requests_of_the_manuals_tables() {
    let dma1 = [
        "SPI3_RX I2C1_TX SPI3_RX SPI2_RX SPI2_TX SPI3_TX - SPI3_TX",
        "I2C1_RX I2C3_RX - - - I2C1_RX I2C1_TX I2C1_TX",
        "TIM4_CH1 - I2S3ext_RX TIM4_CH2 I2S2ext_TX I2S3ext_TX TIM4_UP TIM4_CH3",
        "I2S3ext_RX TIM2_UP+TIM2_CH3 I2C3_RX I2S2ext_RX I2C3_TX TIM2_CH1 TIM2_CH2+TIM2_CH4 \
         TIM2_UP+TIM2_CH4",
        "- - - - - USART2_RX USART2_TX -",
        "- - TIM3_CH4+TIM3_UP - TIM3_CH1+TIM3_TRGI TIM3_CH2 - TIM3_CH3",
        "TIM5_CH3+TIM5_UP TIM5_CH4+TIM5_TRGI TIM5_CH1 TIM5_CH4+TIM5_TRGI TIM5_CH2 I2C3_TX \
         TIM5_UP USART2_RX",
        "- - I2C2_RX I2C2_RX - - - I2C2_TX",
    ];
    let dma2 = [
        "ADC1 - - - ADC1 - TIM1_CH1+TIM1_CH2+TIM1_CH3 -",
        "- - - - - - - -",
        "- - SPI1_TX SPI5_RX SPI5_TX - - -",
        "SPI1_RX - SPI1_RX SPI1_TX - SPI1_TX - -",
        "SPI4_RX SPI4_TX USART1_RX SDIO SPI4_RX USART1_RX SDIO USART1_TX",
        "- USART6_RX USART6_RX SPI4_RX SPI4_TX SPI5_TX USART6_TX USART6_TX",
        "TIM1_TRGI TIM1_CH1 TIM1_CH2 TIM1_CH1 TIM1_CH4+TIM1_TRGI+TIM1_COM TIM1_UP TIM1_CH3 -",
        "- - - - - SPI5_RX SPI5_TX -",
    ];
    for (base, table) in [(DMA1, dma1), (DMA2, dma2)] {
        for (y, row) in (0..).zip(table) {
            let cells: Vec<_> = row.split_whitespace().collect();
            assert_eq!(cells.len(), 8);
            for (x, cell) in (0..).zip(cells) {
                let mut b = Bench::new();
                b.at(E);
                let mut dma = Dma { b: &mut b, base };
                dma.point(x, TIM3 + CCR1, DESTINATION, 1);
                if cell == "-" {
                    let what = dma.refused(x, channel(y));
                    assert_eq!(what, "a DMA stream on a channel that has no request for it");
                    continue;
                }
                dma.enable(x, channel(y));
                b.at(E + 1);
                for request in cell.split('+') {
                    let ready = format!("{request}_DMA_READY");
                    let net = b.mcu.nets().find(&ready).unwrap();
                    assert_eq!(b.mcu.nets().level(net), Level::High, "{y} {x} {request}");
                }
            }
        }
    }
}

/// A peripheral's request moves an item to memory in direct mode, five cycles
/// at the peripheral port and three at the memory port.
///
/// AN4031 rev 3 tables 4 and 5: tPA, tPAC, two APB cycles of tEDT and tBS, then
/// tMA, tMAC and tSRAM, eight in all.
#[test]
fn a_request_moves_an_item_from_the_peripheral_to_memory() {
    let mut b = Bench::new();
    b.set(TIM3 + CCR1, 0x1234);
    b.at(E).dma1().point(1, TIM3 + CCR1, DESTINATION, 2).enable(1, FROM_TIM3);
    b.at(E + 50);
    assert_eq!(b.dma1().ndt(1), 2, "it waits for a request");
    let c = E + 60;
    let granted = grant_after(&mut b, c);
    b.at(granted + 1);
    assert_eq!(b.dma1().ndt(1), 2);
    b.at(granted + 2);
    assert_eq!(b.dma1().ndt(1), 1);
    b.at(granted + 6);
    assert_eq!(b.get(DESTINATION), 0);
    b.at(granted + 7);
    assert_eq!((b.get(DESTINATION), b.dma1().flags(1)), (0x1234, HTIF));
    b.request(E + 100).at(E + 150);
    let mut dma = b.dma1();
    assert_eq!((dma.flags(1), dma.ndt(1), dma.enabled(1)), (HTIF | TCIF, 0, false));
    assert_eq!(b.get(DESTINATION + 4), 0x1234);
}

/// Request the DMA at `cycle`, and return the cycle at which it grants the
/// request, which is when its acknowledge changes.
fn grant_after(b: &mut Bench, cycle: u64) -> u64 {
    b.request(cycle).at(cycle + 1);
    let net = b.mcu.nets().find("TIM2_UP_DMA_ACK").unwrap();
    let &(time, _) = b.mcu.nets().history(net).iter().next_back().unwrap();
    let granted = b.mcu.chip.clock().edge_at_or_after(time);
    assert!(granted >= cycle, "the DMA grants it at once");
    granted
}

/// Towards a peripheral, a stream in direct mode fetches the first item as it
/// is enabled, and each next one as the last leaves.
///
/// RM0383 rev 4 section 9.3.6: "Once the stream is enabled, the DMA preloads
/// the first data to transfer into an internal FIFO. … It then reloads again
/// the empty internal FIFO with the next data".
#[test]
fn a_stream_to_a_peripheral_preloads_its_next_item() {
    let mut b = Bench::new();
    b.set(SOURCE, 0x11).set(SOURCE + 4, 0x22).set(SOURCE + 8, 0x33);
    b.at(E).dma1().point(1, TIM3 + CCR1, SOURCE, 3).enable(1, TO_TIM3);
    b.at(E + 3).set(SOURCE, 0x99);
    let granted = grant_after(&mut b, E + 20);
    b.at(granted + 1);
    assert_eq!((b.get(TIM3 + CCR1), b.dma1().ndt(1)), (0, 3));
    b.at(granted + 2);
    assert_eq!((b.get(TIM3 + CCR1), b.dma1().ndt(1)), (0x11, 2));
    b.at(granted + 5).set(SOURCE + 4, 0x99);
    b.request(E + 40).at(E + 60);
    assert_eq!(b.get(TIM3 + CCR1), 0x22);
    b.request(E + 80).at(E + 100);
    let mut dma = b.dma1();
    assert_eq!((dma.ndt(1), dma.enabled(1), dma.flags(1)), (0, false, HTIF | TCIF));
    assert_eq!(b.get(TIM3 + CCR1), 0x33);
}

/// An APB at half HCLK's frequency makes the access take two cycles more.
///
/// AN4031 rev 3 table 6: 5 cycles at an AHB/APB ratio of 1, and 7 at 2. The
/// memory port then writes three cycles later.
#[test]
fn an_access_to_an_apb_takes_two_cycles_of_its_clock() {
    let mut b = Bench::new();
    // RCC_CFGR's PPRE1 100: HCLK / 2 (section 6.3.3).
    b.set(RCC + 0x08, 0b100 << 10).set(TIM3 + CCR1, 0x55);
    b.at(E).dma1().point(1, TIM3 + CCR1, DESTINATION, 1).enable(1, FROM_TIM3);
    let granted = grant_after(&mut b, E + 20);
    b.at(granted + 8);
    assert_eq!(b.get(DESTINATION), 0);
    b.at(granted + 9);
    assert_eq!(b.get(DESTINATION), 0x55);
}

/// A request that waits as the stream is enabled sets FEIF, as the first item
/// is not in the FIFO yet, and is served all the same.
///
/// AN4031 rev 3 section 4.3: with the peripheral enabled before the stream, "a
/// 'FEIF' (FIFO Error Interrupt Flag) may be set". RM0383 rev 4 section 9.3.18:
/// "the faulty stream is not automatically disabled", and "the data are not
/// lost". FEIE requests the interrupt, 12 for DMA1's stream 1.
#[test]
fn a_request_before_the_first_item_sets_feif() {
    let mut b = Bench::new();
    b.set(SOURCE, 0x11);
    b.request(E - 20);
    b.at(E).dma1().set(1, reg::FCR, FEIE).point(1, TIM3 + CCR1, SOURCE, 2).enable(1, TO_TIM3);
    b.at(E + 1);
    assert_eq!(b.dma1().flags(1), FEIF);
    assert_eq!(*b.mcu.chip.io.interrupts(E + 1), Lines::line(12));
    b.at(E + 20);
    assert_eq!((b.get(TIM3 + CCR1), b.dma1().ndt(1), b.dma1().enabled(1)), (0x11, 1, true));
}

/// In direct mode without MINC, a request that comes before the last item is in
/// memory sets DMEIF.
///
/// RM0383 rev 4 section 9.3.18: "This flag is set when a DMA request occurs
/// while the previous data have not yet been fully transferred into the
/// memory".
#[test]
fn a_request_before_the_last_item_is_in_memory_sets_dmeif() {
    for (minc, expected) in [(0, DMEIF), (MINC, 0)] {
        let mut b = Bench::new();
        let cr = channel(3) | psize(32) | minc | DMEIE;
        b.at(E).dma1().point(1, TIM3 + CCR1, DESTINATION, 4).enable(1, cr);
        let granted = grant_after(&mut b, E + 20);
        b.request(granted + 4).at(granted + 9);
        assert_eq!(b.dma1().flags(1) & (DMEIF | FEIF), expected, "{minc:#x}");
        let lines = if minc == 0 { Lines::line(12) } else { Lines::NONE };
        assert_eq!(*b.mcu.chip.io.interrupts(granted + 9), lines);
    }
}

/// With PBURST, a request moves as many items as the burst has beats, each in
/// two APB cycles.
///
/// RM0383 rev 4 section 9.3.11: "each DMA request generates 4,8 or 16 beats".
#[test]
fn a_request_moves_a_whole_peripheral_burst() {
    let mut b = Bench::new();
    for (i, value) in (0..4).zip([0x11, 0x22, 0x33, 0x44]) {
        b.set(TIM3 + CCR1 + 4 * i, value);
    }
    let cr = FROM_TIM3 | PINC | pburst(0b01);
    b.at(E).dma1().set(1, reg::FCR, DMDIS | 0b11);
    b.dma1().point(1, TIM3 + CCR1, DESTINATION, 8).enable(1, cr);
    let granted = grant_after(&mut b, E + 20);
    for (cycle, left) in [(1, 8), (2, 7), (3, 7), (4, 6), (6, 5), (8, 4), (40, 4)] {
        b.at(granted + cycle);
        assert_eq!(b.dma1().ndt(1), left, "{cycle}");
    }
    let words: Vec<_> = (0..5).map(|i| b.get(DESTINATION + 4 * i)).collect();
    assert_eq!(words, [0x11, 0x22, 0x33, 0x44, 0]);
}

/// In circular mode the block starts again, with DMA_SxNDTR and the addresses
/// as they were programmed.
///
/// RM0383 rev 4 section 9.3.8: "the number of data items to be transferred is
/// automatically reloaded with the initial value programmed …, and the DMA
/// requests continue to be served".
#[test]
fn circular_mode_starts_the_block_again() {
    let mut b = Bench::new();
    b.at(E).dma1().point(1, TIM3 + CCR1, DESTINATION, 2).enable(1, FROM_TIM3 | CIRC);
    for (i, value) in (0..3).zip([1, 2, 3]) {
        b.set(TIM3 + CCR1, value).request(E + 50 * (i + 1)).at(E + 50 * (i + 1) + 30);
    }
    assert_eq!((b.get(DESTINATION), b.get(DESTINATION + 4)), (3, 2));
    let mut dma = b.dma1();
    assert_eq!((dma.ndt(1), dma.enabled(1), dma.flags(1)), (1, true, HTIF | TCIF));
    let mut b = Bench::new();
    b.set(SOURCE, 1).set(SOURCE + 4, 2);
    b.at(E).dma1().point(1, TIM3 + CCR1, SOURCE, 2).enable(1, TO_TIM3 | CIRC);
    let sent = [1, 2, 3, 4].map(|i| {
        b.request(E + 50 * i).at(E + 50 * i + 30);
        b.get(TIM3 + CCR1)
    });
    assert_eq!(sent, [1, 2, 1, 2]);
}

/// Double-buffer mode swaps DMA_SxM0AR and DMA_SxM1AR after each block, with CT
/// as the one in use, and is circular whatever CIRC says.
///
/// RM0383 rev 4 sections 9.3.9 and 9.5.5, CT, DBM and CIRC.
#[test]
fn double_buffer_mode_swaps_the_memory_addresses() {
    let mut b = Bench::new();
    b.at(E).dma1().set(1, reg::M1AR, DESTINATION + 0x40).point(1, TIM3 + CCR1, DESTINATION, 1);
    b.dma1().enable(1, FROM_TIM3 | DBM);
    assert_eq!(b.dma1().get(1, reg::CR) & (CIRC | CT), CIRC);
    let targets = [1, 2, 3].map(|i| {
        b.set(TIM3 + CCR1, i).request(E + 50 * u64::from(i)).at(E + 50 * u64::from(i) + 30);
        b.dma1().get(1, reg::CR) & CT
    });
    assert_eq!(targets, [CT, 0, CT]);
    assert_eq!((b.get(DESTINATION), b.get(DESTINATION + 0x40)), (3, 2));
}

/// Towards a peripheral, CT changes as the last item of a block is read from
/// memory, before it is sent, and TCIF rises once it is.
///
/// RM0383 rev 4 section 9.3.9 has the pointers swapped "at each end of
/// transaction". These are the flags, DMA_SxNDTR and CT of an STM32F411RET6
/// after each request, in direct mode and with blocks of two items, the flags
/// cleared after each.
#[test]
fn ct_changes_as_the_last_item_is_read_from_memory() {
    let mut b = Bench::new();
    for (address, value) in [(0, 1), (4, 2), (0x40, 3), (0x44, 4)] {
        b.set(SOURCE + address, value);
    }
    b.at(E).dma1().set(1, reg::M1AR, SOURCE + 0x40).point(1, TIM3 + CCR1, SOURCE, 2);
    b.dma1().enable(1, TO_TIM3 | DBM);
    for (i, expected) in (1..).zip([
        (HTIF, 1, CT, 1),
        (TCIF, 2, CT, 2),
        (HTIF, 1, 0, 3),
        (TCIF, 2, 0, 4),
        (HTIF, 1, CT, 1),
    ]) {
        b.request(E + 50 * i).at(E + 50 * i + 30);
        let sent = b.get(TIM3 + CCR1);
        let mut dma = b.dma1();
        let state = (dma.flags(1), dma.ndt(1), dma.get(1, reg::CR) & CT, sent);
        assert_eq!(state, expected, "request {i}");
        b.set(DMA1 + reg::LIFCR, FLAGS << 6);
    }
}

/// In circular mode, a block that is not a multiple of the threshold is not
/// flushed at its end. DMA_SxNDTR starts again, and TCIF rises once the FIFO
/// has filled up with items of the next block and gone to memory.
///
/// RM0383 rev 4 sections 9.3.8 and 9.3.12 do not say. These are the flags,
/// DMA_SxNDTR and FS of an STM32F411RET6 after each request, with blocks of six
/// words and the full FIFO as the threshold.
#[test]
fn a_circular_block_goes_on_in_the_fifo_with_the_next() {
    let mut b = Bench::new();
    b.at(E).dma1().set(1, reg::FCR, DMDIS | 0b11).point(1, TIM3 + CCR1, DESTINATION, 6);
    b.dma1().enable(1, FROM_TIM3 | CIRC);
    let both = HTIF | TCIF;
    for (i, expected) in (1..).zip([
        (0, 5, 1),
        (0, 4, 2),
        (0, 3, 3),
        (HTIF, 2, 4),
        (HTIF, 1, 1),
        (HTIF, 6, 2),
        (HTIF, 5, 3),
        (both, 4, 4),
        (both, 3, 1),
        (both, 2, 2),
        (both, 1, 3),
        (both, 6, 4),
        (both, 5, 1),
    ]) {
        b.set(TIM3 + CCR1, i).request(E + 50 * u64::from(i)).at(E + 50 * u64::from(i) + 40);
        let mut dma = b.dma1();
        let status = (dma.get(1, reg::FCR) & FS) >> FS.trailing_zeros();
        assert_eq!((dma.flags(1), dma.ndt(1), status), expected, "request {i}");
    }
    assert_eq!([0, 20].map(|at| b.get(DESTINATION + at)), [7, 12]);
    // Clearing EN flushes what the FIFO holds.
    b.dma1().set(1, reg::CR, 0);
    b.at(E + 750);
    assert_eq!([0, 4].map(|at| b.get(DESTINATION + at)), [13, 8]);
}

/// CT, written while EN is clear, picks the first of the two addresses.
///
/// RM0383 rev 4 section 9.5.5, CT: "This bit can be written only if EN is '0'
/// to indicate the target memory area of the first transfer."
#[test]
fn ct_picks_the_first_memory_address() {
    let mut b = Bench::new();
    b.set(TIM3 + CCR1, 7);
    b.at(E).dma1().set(1, reg::M1AR, DESTINATION + 0x40).point(1, TIM3 + CCR1, DESTINATION, 1);
    b.dma1().enable(1, FROM_TIM3 | DBM | CT);
    b.request(E + 50).at(E + 80);
    assert_eq!((b.get(DESTINATION), b.get(DESTINATION + 0x40)), (0, 7));
    assert_eq!(b.dma1().get(1, reg::CR) & CT, 0);
}

/// In double-buffer mode the address that is not in use may be written, and a
/// write of the other sets TEIF and disables the stream.
///
/// RM0383 rev 4 section 9.3.9.
#[test]
fn only_the_address_not_in_use_may_be_written_in_double_buffer_mode() {
    for (target, register) in [(0, reg::M0AR), (0, reg::M1AR), (CT, reg::M0AR), (CT, reg::M1AR)] {
        let mut b = Bench::new();
        b.at(E).dma1().set(1, reg::M1AR, DESTINATION).point(1, TIM3 + CCR1, DESTINATION, 1);
        b.dma1().enable(1, FROM_TIM3 | DBM | target);
        b.at(E + 10).dma1().set(1, register, DESTINATION + 0x80);
        let in_use = (register == reg::M1AR) == (target == CT);
        let mut dma = b.dma1();
        let expected = if in_use { (TEIF, false) } else { (0, true) };
        assert_eq!((dma.flags(1), dma.enabled(1)), expected, "{target:#x} {register:#x}");
        let written = dma.get(1, register) == DESTINATION + 0x80;
        assert_eq!(written, !in_use, "{target:#x} {register:#x}");
    }
}

/// While EN is set, only the interrupt enables and EN may be written.
///
/// RM0383 rev 4 section 9.5.5: the other fields of DMA_SxCR are "protected and
/// can be written only if EN is '0'". So are DMDIS and FTH in DMA_SxFCR
/// (section 9.5.10), DMA_SxNDTR (section 9.5.6), DMA_SxPAR and the memory
/// addresses (sections 9.5.7 to 9.5.9).
#[test]
fn a_stream_is_write_protected_while_enabled() {
    let mut b = Bench::new();
    b.at(E).dma1().set(1, reg::M1AR, SOURCE).point(1, TIM3 + CCR1, DESTINATION, 5);
    b.dma1().enable(1, FROM_TIM3);
    let mut dma = b.dma1();
    dma.set(1, reg::CR, channel(5) | PL | CIRC | EN | TCIE | HTIE | TEIE | DMEIE);
    assert_eq!(dma.get(1, reg::CR), FROM_TIM3 | EN | TCIE | HTIE | TEIE | DMEIE);
    dma.set(1, reg::FCR, FEIE | DMDIS | 0b11);
    assert_eq!(dma.get(1, reg::FCR), FEIE | 0x21);
    dma.set(1, reg::NDTR, 9).set(1, reg::PAR, 4).set(1, reg::M0AR, 4).set(1, reg::M1AR, 4);
    let registers = [reg::NDTR, reg::PAR, reg::M0AR, reg::M1AR].map(|at| dma.get(1, at));
    assert_eq!(registers, [5, TIM3 + CCR1, DESTINATION, SOURCE]);
}

/// Direct mode forces MSIZE to PSIZE, and the bursts and PINCOS to 0, as the
/// stream is enabled. Memory-to-memory mode forces DMDIS to 1.
///
/// RM0383 rev 4 sections 9.5.5 and 9.5.10.
#[test]
fn enabling_a_stream_forces_what_its_mode_does_not_have() {
    let mut b = Bench::new();
    b.at(E).dma1().point(1, TIM3 + CCR1, DESTINATION, 5);
    let cr = channel(3) | psize(16) | PINC;
    b.dma1().enable(1, cr | msize(32) | mburst(3) | pburst(3) | PINCOS);
    assert_eq!(b.dma1().get(1, reg::CR), cr | msize(16) | EN);
    b.dma2().point(0, SOURCE, DESTINATION, 4).enable(0, WORDS);
    assert_eq!(b.dma2().get(0, reg::FCR) & DMDIS, DMDIS);
}

/// A stream with DMA_SxNDTR at 0 serves nothing, and one that is enabled again
/// starts with the number that was written last.
///
/// RM0383 rev 4 section 9.5.6: "If the value of this register is zero, no
/// transaction can be served even if the stream is enabled", and it is reloaded
/// "when the stream is enabled again by setting EN bit to '1'".
#[test]
fn a_stream_enabled_again_reloads_ndtr() {
    let mut b = Bench::new();
    b.at(E).dma2().point(0, SOURCE, DESTINATION, 0).enable(0, WORDS);
    b.at(E + 50);
    assert_eq!((b.dma2().flags(0), b.dma2().enabled(0)), (0, true));
    b.dma2().set(0, reg::CR, 0).set(0, reg::NDTR, 3);
    b.set(DMA2 + reg::LIFCR, 0x3F).dma2().enable(0, WORDS);
    b.at(E + 100).set(DMA2 + reg::LIFCR, 0x3F);
    assert_eq!(b.dma2().ndt(0), 0);
    b.dma2().enable(0, WORDS);
    assert_eq!(b.dma2().ndt(0), 3);
}

/// Enabling a stream with a flag of its last transfer still set is a finding,
/// and does not start it.
///
/// RM0383 rev 4 section 9.5.5, EN: "Before setting EN bit to '1' to start a new
/// transfer, the event flags corresponding to the stream in DMA_LISR or
/// DMA_HISR register must be cleared." On an STM32F411RET6, EN reads 0 after
/// that, and nothing moves.
#[test]
fn a_stream_with_its_flags_set_does_not_start_which_is_a_finding() {
    let mut b = Bench::new();
    b.mcu.sim.allow(FindingKind::Busy);
    b.at(E).dma2().point(0, SOURCE, DESTINATION, 1).enable(0, WORDS);
    b.at(E + 50);
    assert_eq!(b.findings(), []);
    b.dma2().set(0, reg::NDTR, 1).enable(0, WORDS);
    let mut dma = b.dma2();
    assert_eq!((dma.enabled(0), dma.ndt(0), dma.flags(0)), (false, 1, HTIF | TCIF));
    b.at(E + 100);
    assert_eq!((b.findings(), b.dma2().ndt(0)), (vec![FindingKind::Busy], 1));
    b.set(DMA2 + reg::LIFCR, FLAGS).dma2().enable(0, WORDS);
    b.at(E + 150);
    assert_eq!((b.findings().len(), b.dma2().ndt(0)), (1, 0));
}

/// DMA2 writing to GPIO while another stream serves a peripheral on APB2 is a
/// finding, and either alone is not.
///
/// ES0287 rev 6 section 2.2.11.
#[test]
fn dma2_writing_to_gpio_and_serving_apb2_at_once_is_an_erratum() {
    for (events, expected) in
        [(UG | CC1G, vec![FindingKind::Erratum]), (UG, vec![]), (CC1G, vec![])]
    {
        let mut b = Bench::new();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.set(TIM1 + DIER, UDE | CC1DE);
        let cr = channel(6) | psize(32) | msize(32) | MINC;
        // TIM1_UP writes GPIOA_ODR, and TIM1_CH1 reads TIM1_CCR1.
        b.at(E).dma2().point(5, GPIOA + 0x14, SOURCE, 1).enable(5, cr | TO_PERIPHERAL);
        b.dma2().point(1, TIM1 + CCR1, DESTINATION, 1).enable(1, cr);
        b.set(SOURCE, 0x20).at(E + 20).set(TIM1 + EGR, events);
        b.at(E + 50);
        assert_eq!(b.findings(), expected, "{events:#b}");
    }
}

/// A stream stands still without the DMA's clock, which is a finding, and goes
/// on where it was.
///
/// RM0383 rev 4 section 6.3.9, DMA2EN.
#[test]
fn a_stream_stands_still_without_the_clock() {
    let block: Vec<u8> = (1..=16).collect();
    for stop in E..E + 14 {
        let mut b = Bench::new();
        b.mcu.sim.allow(FindingKind::ClockStopped);
        b.fill(SOURCE, &block).at(E).dma2().set(0, reg::FCR, DMDIS);
        b.dma2().point(0, SOURCE, DESTINATION, 4).enable(0, WORDS);
        b.at(stop).set(RCC + 0x30, GPIOAEN);
        b.at(stop + 1);
        let copied = b.bytes(DESTINATION, 16);
        b.at(stop + 99);
        assert_eq!(b.bytes(DESTINATION, 16), copied, "{stop}");
        // The last of the four words is written at E + 14.
        b.set(RCC + 0x30, AHB1ENR).at(E + 112);
        assert_ne!(b.bytes(DESTINATION, 16), block, "{stop}");
        b.at(E + 114);
        assert_eq!(b.bytes(DESTINATION, 16), block, "{stop}");
        assert_eq!(b.findings(), [FindingKind::ClockStopped], "{stop}");
    }
}

/// What the manual rules out, and what the model does not have, is refused as
/// the stream is enabled.
#[test]
fn a_stream_that_the_manual_rules_out_is_refused() {
    let m2m = MEMORY_TO_MEMORY;
    // DMA_SxCR, DMA_SxFCR and DMA_SxNDTR, and what is refused.
    let cases = [
        // Section 9.5.5.
        (DIR, 0, 1, "the reserved direction (11) in DMA_SxCR"),
        (m2m | PSIZE, 0, 1, "a reserved size (11) in DMA_SxCR"),
        (m2m | MSIZE, 0, 1, "a reserved size (11) in DMA_SxCR"),
        // Section 9.3.16, table 34.
        (m2m | CIRC, 0, 1, "a memory-to-memory transfer in circular or double-buffer mode"),
        (m2m | DBM, 0, 1, "a memory-to-memory transfer in circular or double-buffer mode"),
        // Section 9.3.15: only SDIO supports it.
        (channel(4) | PFCTRL, 0, 1, "a peripheral as the flow controller of a DMA stream"),
        // Section 9.3.10, table 32.
        (
            m2m | msize(16),
            0,
            3,
            "a DMA_SxNDTR that leaves the last item at the memory port incomplete",
        ),
        (
            m2m | msize(32),
            0,
            6,
            "a DMA_SxNDTR that leaves the last item at the memory port incomplete",
        ),
        (
            m2m | psize(16) | msize(32),
            0,
            3,
            "a DMA_SxNDTR that leaves the last item at the memory port incomplete",
        ),
        // Section 9.3.12.
        (
            m2m | psize(32) | msize(32) | pburst(2),
            DMDIS | 0b11,
            8,
            "a DMA burst at the peripheral port larger than the FIFO",
        ),
        (
            m2m | pburst(3),
            DMDIS | 0b10,
            16,
            "a DMA burst of 4 words at the peripheral port with a threshold of 3/4",
        ),
        // Section 9.3.8.
        (
            channel(4) | CIRC | mburst(1),
            DMDIS | 0b11,
            6,
            "a DMA_SxNDTR in circular mode that is not a whole number of bursts",
        ),
        (
            channel(4) | CIRC | pburst(1),
            DMDIS | 0b11,
            6,
            "a DMA_SxNDTR in circular mode that is not a whole number of bursts",
        ),
    ];
    for (cr, fcr, count, expected) in cases {
        let mut b = Bench::new();
        let mut dma = b.dma2();
        // DMA2's stream 2 has USART1_RX on channel 4.
        dma.set(2, reg::FCR, fcr).point(2, SOURCE, DESTINATION, count);
        assert_eq!(dma.refused(2, cr), expected);
    }
    // Section 9.3.6: an address is aligned to its size.
    for (par, m0ar) in [(SOURCE + 2, DESTINATION), (SOURCE, DESTINATION + 2)] {
        let mut b = Bench::new();
        let what = b.dma2().point(0, par, m0ar, 1).refused(0, WORDS);
        assert_eq!(what, "a DMA address that is not aligned to its data size");
    }
    // Section 9.3.6: "Only the DMA2 controller".
    let mut b = Bench::new();
    let what = b.dma1().point(0, SOURCE, DESTINATION, 1).refused(0, WORDS);
    assert_eq!(what, "a memory-to-memory transfer by DMA1");
}

/// Two streams for one request are refused, and so are two requests at once on
/// a stream that ORs them, of which nothing says how they are served.
#[test]
fn a_request_and_a_stream_belong_to_each_other() {
    let mut b = Bench::new();
    b.at(E).dma1().point(1, TIM3 + CCR1, DESTINATION, 1).enable(1, FROM_TIM3);
    let what = b.dma1().point(7, TIM3 + CCR1, DESTINATION, 1).refused(7, FROM_TIM3);
    assert_eq!(what, "a DMA stream enabled for a request that another enabled stream serves");

    let mut b = Bench::new();
    // TIM2's update and channel 3, which share stream 1 on channel 3.
    b.set(TIM2 + DIER, UDE | 1 << 11);
    b.at(E).dma1().point(1, TIM3 + CCR1, DESTINATION, 2).enable(1, FROM_TIM3);
    b.set(TIM2 + EGR, UG | 1 << 3);
    assert_eq!(b.refused_by(E + 20), "two DMA requests at once on one stream");
}

/// A port refuses an address that it has no path to.
///
/// AN4031 rev 3 section 2.2.1: DMA1's peripheral port "can only access the
/// AHB-to-APB1 bridge", DMA2's reaches the AHB and APB2, DMA1's memory port
/// SRAM and flash, and DMA2's the AHB peripherals too.
#[test]
fn a_port_has_no_path_to_some_addresses() {
    let peripheral1 = "a transfer by DMA1's peripheral port off APB1";
    let peripheral2 = "a transfer by DMA2's peripheral port on APB1";
    let memory = "a transfer by a DMA's memory port with a peripheral it does not reach";
    let cases = [
        (DMA1, SOURCE, DESTINATION, peripheral1),
        (DMA1, TIM1 + CCR1, DESTINATION, peripheral1),
        (DMA1, GPIOA, DESTINATION, peripheral1),
        (DMA1, TIM3 + CCR1, GPIOA + 0x14, memory),
        (DMA2, TIM3 + CCR1, DESTINATION, peripheral2),
        (DMA2, SOURCE, TIM1 + CCR1, memory),
    ];
    for (base, par, m0ar, expected) in cases {
        let mut b = Bench::new();
        let cr = if base == DMA1 { FROM_TIM3 } else { WORDS };
        b.at(E);
        Dma { b: &mut b, base }.point(1, par, m0ar, 1).enable(1, cr);
        b.at(E + 1).set(TIM2 + EGR, UG);
        assert_eq!(b.refused_by(E + 30), expected, "{par:#x} {m0ar:#x}");
    }
}

/// A burst that crosses a 1 KB boundary is refused.
///
/// RM0383 rev 4 section 9.3.11: "otherwise an AHB error would be generated,
/// that is not reported by the DMA registers".
#[test]
fn a_burst_over_a_1_kb_boundary_is_refused() {
    for (from, to, burst) in [(0x2000_0BF8, SOURCE, pburst(1)), (SOURCE, 0x2000_0BF8, mburst(1))] {
        let mut b = Bench::new();
        b.at(E).dma2().set(0, reg::FCR, DMDIS | 0b11).point(0, from, to, 4);
        b.dma2().enable(0, WORDS | burst);
        assert_eq!(b.refused_by(E + 50), "a DMA burst that crosses a 1 KB boundary");
    }
}

/// The registers take words only (RM0383 rev 4 section 9.5), and none without
/// the clock.
#[test]
fn the_registers_take_words_with_the_clock_on() {
    let mut b = Bench::new();
    let half = b.mcu.read(DMA1, Size::Half).unwrap_err();
    assert_eq!(what(half), "a byte or halfword access to a DMA register");
    let mut b = Bench::new();
    b.set(RCC + 0x30, 0);
    let stopped = b.mcu.read(DMA1, Size::Word).unwrap_err();
    assert_eq!(what(stopped), "a DMA with its clock disabled in RCC");
}
