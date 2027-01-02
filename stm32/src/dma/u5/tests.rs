//! Tests of the GPDMA and the LPDMA on a whole STM32U545 whose core sleeps,
//! while the test reads and writes registers at chosen cycles, as a debugger
//! would.
//!
//! At the clocks of a reset, HCLK and each PCLK are 4 MHz. TIM2's update event
//! is the request where one is needed, and its TRGO the trigger. TIM3's compare
//! registers are what a channel reads or writes at a peripheral.

use microsim_asm::thumb_asm;
use microsim_core::sim::net::Electrical;
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault, FindingKind, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::comp::tests::output_set_of;
use crate::rcc::u5::tests::pass;
use crate::stm32u545::{Config, Param, Standalone, device};
use crate::stm32u585;

/// RM0456 rev 7 table 6.
const GPDMA1: u32 = 0x4002_0000;
const LPDMA1: u32 = 0x4602_5000;
const TIM2: u32 = 0x4000_0000;
const TIM3: u32 = 0x4000_0400;
const USART3: u32 = 0x4000_4800;
const LPUART1: u32 = 0x4600_2400;
const RCC: u32 = 0x4602_0C00;
/// RCC_AHB1ENR, RCC_AHB3ENR, RCC_APB1ENR1 and RCC_APB3ENR (sections 11.8.30 to
/// 11.8.36), and the reset registers for the same.
const AHB1ENR: u32 = 0x88;
const AHB3ENR: u32 = 0x94;
const APB1ENR1: u32 = 0x9C;
const APB3ENR: u32 = 0xA8;
const ENR_TO_RSTR: u32 = 0x28;

/// TIMx_DIER, TIMx_EGR and TIMx_CCR1 (section 55.5).
const DIER: u32 = 0x0C;
const EGR: u32 = 0x14;
const CCR1: u32 = 0x34;
const UDE: u32 = 1 << 8;
const CC1DE: u32 = 1 << 9;
const UG: u32 = 1 << 0;
const CC1G: u32 = 1 << 1;

/// Where the tests' blocks and linked lists are, in SRAM1 and SRAM4.
const SOURCE: u32 = 0x2000_1000;
const DESTINATION: u32 = 0x2000_1800;
const LIST: u32 = 0x2000_2000;
/// The end of SRAM2, where nothing answers (section 2.3).
const NOWHERE: u32 = 0x2004_0000;

/// The cycle at which most tests enable their channel.
const E: u64 = 1000;

/// Words from memory to memory, in single transfers.
const WORDS: u32 = SINC | DINC | width(4) | dwidth(4);
/// A word from TIM3 at each update of TIM2 and one to it (table 137).
const TIM2_UP: u32 = 60;
/// TIM2's TRGO, rising (table 139).
const TIM2_TRGO: u32 = (42 << 16) | (0b01 << 24);

/// SDW_LOG2 and DDW_LOG2.
const fn width(bytes: u32) -> u32 {
    bytes.trailing_zeros()
}

const fn dwidth(bytes: u32) -> u32 {
    width(bytes) << 16
}

/// SBL_1 and DBL_1.
const fn burst(source: u32, destination: u32) -> u32 {
    (source - 1) << 4 | (destination - 1) << 20
}

/// TRIGM and TCEM.
const fn trigm(mode: u32) -> u32 {
    mode << 14
}

const fn tcem(mode: u32) -> u32 {
    mode << 30
}

/// UT1, UT2, USA and UDA.
const UT1: u32 = 1 << 31;
const UT2: u32 = 1 << 30;
const USA: u32 = 1 << 28;
const UDA: u32 = 1 << 27;
const UT3: u32 = 1 << 26;
const UB2: u32 = 1 << 25;

struct Bench {
    mcu: Standalone,
}

/// RCC_AHB1ENR and RCC_AHB3ENR, sections 11.8.29 and 11.8.32, with the bits of
/// the DMAs, and their channels 0 (table 6).
pub(crate) const GPDMA: (u32, u32, u32) = (RCC + 0x88, 1 << 0, 0x4002_0000);
pub(crate) const LPDMA: (u32, u32, u32) = (RCC + 0x94, 1 << 9, 0x4602_5000);
/// SRAM4, which both reach.
pub(crate) const SRAM4: u32 = 0x2800_0000;
/// CxTR1 for words, at addresses that stay.
pub(crate) const FIXED_WORDS: u32 = 0b10 | 0b10 << 16;

/// Set channel `x` of a DMA up for `bytes`, and enable it.
pub(crate) fn channel(
    mcu: &mut Standalone,
    (enr, bit, base): (u32, u32, u32),
    x: u32,
    [tr1, tr2, br1, sar, dar]: [u32; 5],
) -> Result<(), Fault> {
    let old = mcu.read(enr, Size::Word).unwrap();
    mcu.write(enr, Size::Word, old | bit).unwrap();
    let base = base + x * reg::STRIDE;
    for (offset, value) in
        [(reg::TR1, tr1), (reg::TR2, tr2), (reg::BR1, br1), (reg::SAR, sar), (reg::DAR, dar)]
    {
        mcu.write(base + offset, Size::Word, value).unwrap();
    }
    mcu.write(base + reg::CR, Size::Word, EN)
}

/// A DMA of the bench.
struct Dma<'a> {
    b: &'a mut Bench,
    base: u32,
}

impl Bench {
    /// The chip with its core asleep, the DMAs, TIM2, TIM3, USART3 and LPUART1
    /// clocked, and TIM2 requesting the DMA at its update events.
    fn new() -> Self {
        Self::on(device())
    }

    fn on(device: &'static Description) -> Self {
        let elf = thumb_asm!(
            "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
        );
        let config = Config::new(device).params(Param::Typical).skip_start_up();
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
        pass(&mut mcu, Time::from_us(100));
        let mut b = Bench { mcu };
        b.or(RCC + AHB1ENR, 1 << 0).or(RCC + AHB3ENR, 1 << 9);
        b.or(RCC + APB1ENR1, 0b11 | 1 << 18).or(RCC + APB3ENR, 1 << 6);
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

    fn or(&mut self, addr: u32, bits: u32) -> &mut Self {
        let value = self.get(addr);
        self.set(addr, value | bits)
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

    /// Fill memory from `addr` with words.
    fn words(&mut self, addr: u32, words: &[u32]) -> &mut Self {
        for (i, &word) in (0..).zip(words) {
            self.set(addr + 4 * i, word);
        }
        self
    }

    /// The `count` bytes of memory from `addr`.
    fn bytes(&mut self, addr: u32, count: u32) -> Vec<u8> {
        (0..count).map(|i| self.mcu.read(addr + i, Size::Byte).unwrap() as u8).collect()
    }

    /// An update event of TIM2 at `cycle`, which is a request and a trigger.
    fn update(&mut self, cycle: u64) -> &mut Self {
        self.at(cycle).set(TIM2 + EGR, UG)
    }

    fn gpdma(&mut self) -> Dma<'_> {
        Dma { b: self, base: GPDMA1 }
    }

    fn lpdma(&mut self) -> Dma<'_> {
        Dma { b: self, base: LPDMA1 }
    }

    fn interrupts(&mut self) -> Lines {
        *self.mcu.chip.io.interrupts(self.mcu.cycles())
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

    /// Set channel `x` up to move `bytes` from `sar` to `dar`.
    fn point(&mut self, x: u32, sar: u32, dar: u32, bytes: u32) -> &mut Self {
        self.set(x, reg::SAR, sar).set(x, reg::DAR, dar).set(x, reg::BR1, bytes)
    }

    /// Set CxTR1 and CxTR2.
    fn as_(&mut self, x: u32, tr1: u32, tr2: u32) -> &mut Self {
        self.set(x, reg::TR1, tr1).set(x, reg::TR2, tr2)
    }

    /// Set CxLBAR and CxLLR to load the item at `addr`.
    fn link(&mut self, x: u32, addr: u32, updates: u32) -> &mut Self {
        self.set(x, reg::LBAR, addr & 0xFFFF_0000).set(x, reg::LLR, addr & LA | updates)
    }

    fn enable(&mut self, x: u32) -> &mut Self {
        self.set(x, reg::CR, EN)
    }

    /// What the model refuses in writing `value` to a register of channel `x`.
    fn refused(&mut self, x: u32, register: u32, value: u32) -> String {
        let addr = self.base + register + reg::STRIDE * x;
        what(self.b.mcu.write(addr, Size::Word, value).unwrap_err())
    }

    fn enabled(&mut self, x: u32) -> bool {
        self.get(x, reg::CR) & EN != 0
    }

    /// The flags of channel `x`, without FIFOL and IDLEF.
    fn flags(&mut self, x: u32) -> u32 {
        self.get(x, reg::SR) & FLAGS
    }

    fn clear(&mut self, x: u32) -> &mut Self {
        self.set(x, reg::FCR, FLAGS)
    }
}

// ---- direct programming ----

/// A software request copies the block at once, and the channel is disabled
/// after it.
///
/// RM0456 rev 7 section 17.4.2: "After the enabled channel has completed the
/// block transfer … the channel is disabled". Sections 17.8.12, 17.8.14 and
/// 17.8.15: BNDT counts down to 0, and the addresses go on past the block.
/// Section 17.8.8: IDLEF is "1: channel in idle state".
#[test]
fn a_memory_to_memory_channel_copies_the_block_and_is_disabled() {
    let mut b = Bench::new();
    let block: Vec<u8> = (1..=24).collect();
    b.fill(SOURCE, &block).at(E);
    b.gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 24);
    assert_eq!(b.gpdma().get(0, reg::SR), IDLEF);
    assert_eq!(b.gpdma().enable(0).get(0, reg::SR), 0);
    b.at(E + 100);
    assert_eq!(b.bytes(DESTINATION, 28), [&block[..], &[0; 4]].concat());
    let mut dma = b.gpdma();
    assert_eq!((dma.get(0, reg::BR1), dma.enabled(0)), (0, false));
    assert_eq!(dma.get(0, reg::SR), TCF | HTF | IDLEF);
    assert_eq!((dma.get(0, reg::SAR), dma.get(0, reg::DAR)), (SOURCE + 24, DESTINATION + 24));
}

/// A channel is unprivileged, as PRIVx is clear.
///
/// RM0456 rev 7 table 16, for an "Unprivileged DMA channel" and a privileged
/// source or destination: "the transfer completes but the corresponding writes
/// are ignored, and reads return zeros."
#[test]
fn a_channel_reads_0_from_privileged_memory_and_leaves_it_alone() {
    let block: Vec<u8> = (1..=24).collect();
    let copy = |protected: Option<u32>, expected: &[u8]| {
        let mut b = Bench::new();
        b.or(RCC + AHB1ENR, 1 << 24);
        b.fill(SOURCE, &block).fill(DESTINATION, &[7; 24]);
        if let Some(address) = protected {
            // GTZC1_MPCBB1_PRIVCFGR0 (section 5.8.5).
            b.set(0x4003_2E00, 1 << ((address - 0x2000_0000) / 512));
        }
        b.at(E);
        b.gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 24).enable(0);
        b.at(E + 100);
        assert_eq!(b.gpdma().get(0, reg::SR), TCF | HTF | IDLEF);
        assert_eq!(b.bytes(DESTINATION, 24), expected);
    };
    assert_ne!(SOURCE / 512, DESTINATION / 512);
    copy(None, &block);
    copy(Some(SOURCE), &[0; 24]);
    copy(Some(DESTINATION), &[7; 24]);
}

/// Without SINC or DINC an address stays.
///
/// RM0456 rev 7 section 17.8.10: "0: fixed burst".
#[test]
fn an_address_stays_without_its_increment() {
    let mut b = Bench::new();
    b.fill(SOURCE, &[1, 2, 3, 4, 5, 6, 7, 8]).at(E);
    b.gpdma().as_(0, WORDS & !SINC, SWREQ).point(0, SOURCE, DESTINATION, 8).enable(0);
    b.gpdma().as_(1, WORDS & !DINC, SWREQ).point(1, SOURCE, DESTINATION + 16, 8).enable(1);
    b.at(E + 100);
    assert_eq!(b.bytes(DESTINATION, 8), [1, 2, 3, 4, 1, 2, 3, 4]);
    assert_eq!(b.bytes(DESTINATION + 16, 8), [5, 6, 7, 8, 0, 0, 0, 0]);
}

/// A port takes a cycle of arbitration, one for the address and one for the
/// data.
///
/// AN5593 rev 9 section 2.4 has the arbitration, and the rest is provisional.
/// The read, granted at E, is at E + 2. The write, granted in that cycle, is at
/// E + 4.
#[test]
fn an_access_to_memory_takes_three_cycles() {
    let mut b = Bench::new();
    b.fill(SOURCE, &[1, 2, 3, 4]).at(E);
    b.gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 4).enable(0);
    b.at(E + 1).fill(SOURCE, &[9]);
    assert_eq!(b.gpdma().get(0, reg::BR1), 4);
    b.at(E + 2).fill(SOURCE, &[7]);
    assert_eq!(b.gpdma().get(0, reg::BR1), 0);
    b.at(E + 3);
    assert_eq!((b.bytes(DESTINATION, 1), b.gpdma().flags(0)), (vec![0], 0));
    b.at(E + 4);
    assert_eq!((b.bytes(DESTINATION, 1), b.gpdma().flags(0)), (vec![9], TCF | HTF));
}

/// A beat on an APB takes two cycles of PCLK and one to synchronise, so that
/// the word from TIM3, read at E + 2, is written at E + 6 rather than E + 4.
#[test]
fn an_access_to_an_apb_takes_longer() {
    let mut b = Bench::new();
    b.set(TIM3 + CCR1, 0x55).at(E);
    b.gpdma().as_(0, WORDS, SWREQ).point(0, TIM3 + CCR1, DESTINATION, 4).enable(0);
    b.at(E + 5);
    assert_eq!(b.get(DESTINATION), 0);
    b.at(E + 6);
    assert_eq!(b.get(DESTINATION), 0x55);
}

/// A port is busy until its access to an APB is over, and so is the block.
///
/// The reads from TIM3 are at E + 2 and E + 6, as the port is arbitrated in the
/// last cycle of an access, E + 4. A write to TIM3 at E + 4 is over at E + 6.
#[test]
fn a_port_waits_for_an_apb() {
    let mut b = Bench::new();
    b.at(E);
    b.gpdma().as_(0, WORDS & !SINC | DAP, SWREQ).point(0, TIM3 + CCR1, DESTINATION, 8).enable(0);
    for (cycle, left) in [(1, 8), (2, 4), (5, 4), (6, 0)] {
        b.at(E + cycle);
        assert_eq!(b.gpdma().get(0, reg::BR1), left, "E + {cycle}");
    }
    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, TIM3 + CCR1, 4).enable(0);
    b.at(E + 5);
    assert_eq!(b.gpdma().flags(0) & TCF, 0);
    b.at(E + 6);
    assert_eq!(b.gpdma().flags(0) & TCF, TCF);
}

/// The beats of a burst follow each other.
///
/// RM0456 rev 7 section 17.4.10: channels 12 to 15 have a FIFO of 32 bytes, so
/// that a port moves up to four words for one grant, the half of it.
#[test]
fn the_beats_of_a_burst_are_a_cycle_each() {
    let mut b = Bench::new();
    b.fill(SOURCE, &[1; 16]).at(E);
    b.gpdma().as_(12, WORDS | burst(4, 4), SWREQ).point(12, SOURCE, DESTINATION, 16).enable(12);
    for (cycle, left) in [(1, 16), (2, 12), (3, 8), (4, 4), (5, 0)] {
        b.at(E + cycle);
        assert_eq!(b.gpdma().get(12, reg::BR1), left, "E + {cycle}");
    }
    // The last word is in the FIFO in E + 5, and they are written from E + 7.
    for (cycle, words) in [(6, 0), (7, 1), (8, 2), (9, 3), (10, 4)] {
        b.at(E + cycle);
        let written = b.bytes(DESTINATION, 16).iter().map(|&byte| u32::from(byte)).sum::<u32>();
        assert_eq!(written, 4 * words, "E + {cycle}");
    }
}

/// A burst longer than half of the FIFO takes several grants, and any lengths
/// of the two sides go together.
///
/// RM0456 rev 7 table 140 and section 17.4.10. Channels 0 to 11 have 8 bytes.
#[test]
fn bursts_of_any_length_move_the_whole_block() {
    let block: Vec<u8> = (0..=255).collect();
    for x in [0, 12] {
        for (from, to) in [(1, 1), (1, 4), (4, 1), (3, 5), (8, 8), (64, 2), (7, 64)] {
            for (sdw, ddw) in [(1, 1), (1, 4), (4, 1), (2, 4), (4, 4)] {
                let mut b = Bench::new();
                // One byte short of a boundary of 1 Kbyte for the bytes.
                let (sar, dar) = (0x2000_1400 - 4 * sdw, 0x2000_2400 - 4 * ddw);
                b.fill(sar, &block[..240]).at(E);
                let tr1 = SINC | DINC | width(sdw) | dwidth(ddw) | burst(from, to) | 0b10 << 11;
                b.gpdma().as_(x, tr1, SWREQ).point(x, sar, dar, 240).enable(x);
                b.at(E + 2000);
                let of = format!("channel {x}, bursts {from} and {to} of {sdw} and {ddw}");
                assert_eq!(b.bytes(dar, 240), block[..240], "{of}");
                assert_eq!(b.gpdma().flags(x), TCF | HTF, "{of}");
            }
        }
    }
}

/// A burst across a boundary of 1 Kbyte is split there.
///
/// RM0456 rev 7 section 17.4.10. The third word follows a second grant.
#[test]
fn a_burst_stops_at_1_kbyte() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(12, WORDS | burst(4, 4), SWREQ);
    b.gpdma().point(12, 0x2000_13F8, DESTINATION, 16).enable(12);
    for (cycle, left) in [(2, 12), (3, 8), (4, 8), (5, 4), (6, 0)] {
        b.at(E + cycle);
        assert_eq!(b.gpdma().get(12, reg::BR1), left, "E + {cycle}");
    }
}

/// FIFOL counts what is in the FIFO, in beats of the destination.
///
/// RM0456 rev 7 section 17.8.8: "number of available write beats in the FIFO
/// (in units of the programmed destination data width".
#[test]
fn fifol_counts_beats_of_the_destination() {
    let mut b = Bench::new();
    b.fill(SOURCE, &[1; 16]).at(E);
    let tr1 = SINC | DINC | width(4) | dwidth(2) | burst(4, 8) | 0b10 << 11;
    b.gpdma().as_(12, tr1, SWREQ).point(12, SOURCE, DESTINATION, 16).enable(12);
    for (cycle, level) in [(1, 0), (2, 2), (3, 4), (4, 6), (5, 8), (7, 7), (8, 6)] {
        b.at(E + cycle);
        assert_eq!(b.gpdma().get(12, reg::SR) >> 16, level, "E + {cycle}");
    }
}

/// The two ports work at the same time.
///
/// RM0456 rev 7 section 17.8.10, SAP and DAP: with the source on port 0 and the
/// destination on port 1, reads and writes do not wait for each other. AN5593
/// rev 9 section 2.6: "One GPDMA dead clock cycle is inserted between two
/// back-to-back half data transfers", so that four words take five cycles. On
/// one port they take ten.
#[test]
fn the_ports_work_at_the_same_time() {
    let length = |ports: u32| {
        let mut b = Bench::new();
        b.at(E);
        let tr1 = WORDS | burst(4, 4) | ports;
        b.gpdma().as_(12, tr1, SWREQ).point(12, SOURCE, DESTINATION, 400).enable(12);
        (E..).find(|&cycle| !b.at(cycle).gpdma().enabled(12)).unwrap() - E
    };
    let (one, two, other) = (length(0), length(DAP), length(SAP | DAP));
    assert_eq!(one, other);
    assert_eq!(one / 25, 10, "{one}");
    // 25 halves of the FIFO, and the start and the end.
    assert_eq!(two / 25, 5, "{two}");
}

// ---- data handling ----

/// Data are padded, extended, truncated, packed and exchanged as RM0456 rev 7
/// table 141 has it.
///
/// The source stream is B0 to B7, here 0x80 to 0x87, and the results are in the
/// table's order, from the last byte to the first. `00` is 0 and `SS` the sign,
/// 0xFF as each byte is negative.
#[test]
fn data_are_handled_as_table_141_has_it() {
    let bytes = |text: &str| -> Vec<u8> {
        let pairs: Vec<_> = text.chars().filter(|char| *char != ',').collect();
        let mut bytes = Vec::new();
        let mut at = 0;
        while at < pairs.len() {
            let (byte, len) = match pairs[at] {
                'B' => (0x80 + pairs[at + 1].to_digit(10).unwrap() as u8, 2),
                'S' => (0xFF, 1),
                _ => (0, 1),
            };
            bytes.push(byte);
            at += len;
        }
        bytes.reverse();
        bytes
    };
    // SDW, SBX, DDW, PAM, DBX, DHX and the stream.
    let table = [
        (1, 0, 1, 0, 0, 0, "B7,B6,B5,B4,B3,B2,B1,B0"),
        (1, 0, 2, 0, 0, 0, "0B3,0B2,0B1,0B0"),
        (1, 0, 2, 0, 1, 0, "B30,B20,B10,B00"),
        (1, 0, 2, 1, 0, 0, "SB3,SB2,SB1,SB0"),
        (1, 0, 2, 1, 1, 0, "B3S,B2S,B1S,B0S"),
        (1, 0, 2, 2, 0, 0, "B7B6,B5B4,B3B2,B1B0"),
        (1, 0, 2, 3, 1, 0, "B6B7,B4B5,B2B3,B0B1"),
        (1, 0, 4, 0, 0, 0, "000B1,000B0"),
        (1, 0, 4, 0, 1, 0, "00B10,00B00"),
        (1, 0, 4, 0, 0, 1, "0B100,0B000"),
        (1, 0, 4, 0, 1, 1, "B1000,B0000"),
        (1, 0, 4, 1, 0, 0, "SSSB1,SSSB0"),
        (1, 0, 4, 1, 1, 0, "SSB1S,SSB0S"),
        (1, 0, 4, 1, 0, 1, "SB1SS,SB0SS"),
        (1, 0, 4, 1, 1, 1, "B1SSS,B0SSS"),
        (1, 0, 4, 2, 0, 0, "B7B6B5B4,B3B2B1B0"),
        (1, 0, 4, 2, 1, 0, "B6B7B4B5,B2B3B0B1"),
        (1, 0, 4, 2, 0, 1, "B5B4B7B6,B1B0B3B2"),
        (1, 0, 4, 2, 1, 1, "B4B5B6B7,B0B1B2B3"),
        (2, 0, 1, 0, 0, 0, "B6,B4,B2,B0"),
        (2, 0, 1, 1, 0, 0, "B7,B5,B3,B1"),
        (2, 0, 1, 2, 0, 0, "B7,B6,B5,B4,B3,B2,B1,B0"),
        (2, 0, 2, 0, 0, 0, "B7B6,B5B4,B3B2,B1B0"),
        (2, 0, 2, 0, 1, 0, "B6B7,B4B5,B2B3,B0B1"),
        (2, 0, 4, 0, 0, 0, "00B3B2,00B1B0"),
        (2, 0, 4, 0, 1, 0, "00B2B3,00B0B1"),
        (2, 0, 4, 0, 0, 1, "B3B200,B1B000"),
        (2, 0, 4, 0, 1, 1, "B2B300,B0B100"),
        (2, 0, 4, 1, 0, 0, "SSB3B2,SSB1B0"),
        (2, 0, 4, 1, 1, 0, "SSB2B3,SSB0B1"),
        (2, 0, 4, 1, 0, 1, "B3B2SS,B1B0SS"),
        (2, 0, 4, 1, 1, 1, "B2B3SS,B0B1SS"),
        (2, 0, 4, 2, 0, 0, "B7B6B5B4,B3B2B1B0"),
        (2, 0, 4, 2, 1, 1, "B4B5B6B7,B0B1B2B3"),
        (4, 0, 1, 0, 0, 0, "B4,B0"),
        (4, 0, 1, 1, 0, 0, "B7,B3"),
        (4, 0, 1, 2, 0, 0, "B7,B6,B5,B4,B3,B2,B1,B0"),
        (4, 0, 2, 0, 0, 0, "B5B4,B1B0"),
        (4, 0, 2, 0, 1, 0, "B4B5,B0B1"),
        (4, 0, 2, 1, 0, 0, "B7B6,B3B2"),
        (4, 0, 2, 1, 1, 0, "B6B7,B2B3"),
        (4, 0, 2, 2, 0, 0, "B7B6,B5B4,B3B2,B1B0"),
        (4, 0, 2, 2, 1, 0, "B6B7,B4B5,B2B3,B0B1"),
        (4, 1, 1, 2, 0, 0, "B7,B5,B6,B4,B3,B1,B2,B0"),
        (4, 1, 2, 2, 0, 0, "B7B5,B6B4,B3B1,B2B0"),
        (4, 0, 4, 0, 1, 1, "B4B5B6B7,B0B1B2B3"),
        (4, 1, 4, 0, 0, 0, "B7B5B6B4,B3B1B2B0"),
    ];
    for (sdw, sbx, ddw, pam, dbx, dhx, stream) in table {
        let mut b = Bench::new();
        let expected = bytes(stream);
        // The table shows eight bytes of the source, or fewer.
        let length = if pam < 2 && sdw < ddw { 8 * sdw / ddw } else { 8 };
        b.fill(SOURCE, &(0x80..0x88).collect::<Vec<_>>()).at(E);
        let exchange = (sbx * SBX) | (dbx * DBX) | (dhx * DHX);
        let tr1 = SINC | DINC | width(sdw) | dwidth(ddw) | pam << 11 | exchange;
        b.gpdma().as_(0, tr1, SWREQ).point(0, SOURCE, DESTINATION, length).enable(0);
        b.at(E + 200);
        let of = format!("SDW {sdw}, SBX {sbx}, DDW {ddw}, PAM {pam}, DBX {dbx}, DHX {dhx}");
        assert_eq!(b.bytes(DESTINATION, expected.len() as u32), expected, "{of}");
        assert_eq!(b.bytes(DESTINATION + expected.len() as u32, 1), [0], "{of}");
    }
}

// ---- requests ----

/// Each request of the peripheral moves a burst from it.
///
/// RM0456 rev 7 section 17.4.11, with TIM2's update from table 137.
#[test]
fn each_request_moves_a_burst_from_the_peripheral() {
    let mut b = Bench::new();
    b.at(E);
    let tr1 = DINC | width(4) | dwidth(4) | burst(2, 1);
    b.gpdma().as_(3, tr1, TIM2_UP).point(3, TIM3 + CCR1, DESTINATION, 16).enable(3);
    b.at(E + 50);
    assert_eq!(b.gpdma().get(3, reg::BR1), 16, "nothing without a request");
    b.set(TIM3 + CCR1, 5).update(E + 60).at(E + 100);
    assert_eq!((b.get(DESTINATION + 4), b.get(DESTINATION + 8)), (5, 0));
    assert_eq!((b.gpdma().get(3, reg::BR1), b.gpdma().flags(3)), (8, HTF));
    b.set(TIM3 + CCR1, 6).update(E + 110).at(E + 150);
    assert_eq!((b.get(DESTINATION + 8), b.get(DESTINATION + 12)), (6, 6));
    assert!(!b.gpdma().enabled(3));
}

/// Towards a peripheral, each request writes a burst. The first also has the
/// memory read, and the FIFO is then filled ahead.
///
/// RM0456 rev 7 section 17.4.11: "the first memory read of a (possibly
/// 2D/repeated) block (the first ready FIFO-based source burst request), is
/// gated by the occurrence of the corresponding and selected hardware request".
#[test]
fn each_request_writes_a_burst_to_the_peripheral() {
    let mut b = Bench::new();
    b.words(SOURCE, &[5, 6, 7]).at(E);
    let tr1 = SINC | width(4) | dwidth(4);
    b.gpdma().as_(3, tr1, TIM2_UP | DREQ).point(3, SOURCE, TIM3 + CCR1, 12).enable(3);
    b.at(E + 50);
    assert_eq!(b.gpdma().get(3, reg::BR1), 12, "nothing read without a request");
    b.update(E + 60).at(E + 100);
    assert_eq!(b.get(TIM3 + CCR1), 5);
    assert_eq!(b.gpdma().get(3, reg::BR1), 4, "a word is in the FIFO");
    b.update(E + 110).at(E + 150);
    assert_eq!((b.get(TIM3 + CCR1), b.gpdma().flags(3)), (6, HTF));
    b.update(E + 160).at(E + 200);
    assert_eq!((b.get(TIM3 + CCR1), b.gpdma().flags(3)), (7, HTF | TCF));
}

/// A request that comes at once after another waits for four cycles.
///
/// AN5593 rev 9 section 2.6: "at least four AHB clock cycles must occur between
/// two occurrences of a same peripheral request". TIM2 requests again as soon
/// as the first is acknowledged.
#[test]
fn requests_are_four_cycles_apart() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, TIM2_UP).point(0, SOURCE, DESTINATION, 8).enable(0);
    b.update(E + 10);
    // TIM2's request falls a cycle after the acknowledge at the latest.
    let first = (E + 10..).find(|&cycle| b.at(cycle).gpdma().get(0, reg::BR1) == 4).unwrap();
    b.set(TIM2 + EGR, UG);
    let second = (first..).find(|&cycle| b.at(cycle).gpdma().get(0, reg::BR1) == 0).unwrap();
    assert!(second - first >= 4, "{first} {second}");
}

/// The requests are those of RM0456 rev 7 tables 137 and 148.
///
/// This reads the manual's names, such as `tim1_cc1_dma`, off the signals of
/// the model, whose names for the same end in `CH1`, `UP` and `TRGI`. For the
/// DAC's, `dac1_ch1_dma`, that gives `cc1` too.
#[test]
fn the_requests_have_the_numbers_of_the_manual() {
    let gpdma = [
        (0, "adc1 adc4 dac1_cc1 dac1_cc2 tim6_upd tim7_upd spi1_rx spi1_tx spi2_rx spi2_tx"),
        (10, "spi3_rx spi3_tx"),
        (12, "i2c1_rx i2c1_tx i2c1_evc i2c2_rx i2c2_tx i2c2_evc"),
        (18, "i2c3_rx i2c3_tx i2c3_evc i2c4_rx i2c4_tx i2c4_evc"),
        (24, "usart1_rx usart1_tx usart2_rx usart2_tx"),
        (28, "usart3_rx usart3_tx uart4_rx uart4_tx uart5_rx uart5_tx lpuart1_rx lpuart1_tx"),
        (36, "sai1_a sai1_b sai2_a sai2_b"),
        (40, "octospi1_dma octospi2_dma"),
        (42, "tim1_cc1 tim1_cc2 tim1_cc3 tim1_cc4 tim1_upd tim1_trg tim1_com"),
        (49, "tim8_cc1 tim8_cc2 tim8_cc3 tim8_cc4 tim8_upd tim8_trg tim8_com"),
        (56, "tim2_cc1 tim2_cc2 tim2_cc3 tim2_cc4 tim2_upd"),
        (61, "tim3_cc1 tim3_cc2 tim3_cc3 tim3_cc4 tim3_upd tim3_trg"),
        (67, "tim4_cc1 tim4_cc2 tim4_cc3 tim4_cc4 tim4_upd"),
        (72, "tim5_cc1 tim5_cc2 tim5_cc3 tim5_cc4 tim5_upd tim5_trg"),
        (78, "tim15_cc1 tim15_upd tim15_trg tim15_com"),
        (82, "tim16_cc1 tim16_upd tim17_cc1 tim17_upd"),
        (86, "dcmi aes_in aes_out hash_in"),
        (92, "mdf1_flt0 mdf1_flt1 mdf1_flt2 mdf1_flt3 mdf1_flt4 mdf1_flt5"),
        (98, "adf1_flt0"),
        (99, "fmac_read fmac_write cordic_read cordic_write saes_in saes_out"),
        (105, "lptim1_ic1 lptim1_ic2 lptim1_ue lptim2_ic1 lptim2_ic2 lptim2_ue"),
        (111, "lptim3_ic1 lptim3_ic2"),
        (114, "hspi1_dma"),
        (115, "i2c5_rx i2c5_tx i2c5_evc i2c6_rx i2c6_tx i2c6_evc usart6_rx usart6_tx"),
        (123, "adc2"),
    ];
    let lpdma = [
        (0, "lpuart1_rx lpuart1_tx spi3_rx spi3_tx i2c3_rx i2c3_tx i2c3_evc"),
        (7, "adc4 dac1_cc1 dac1_cc2 adf1_flt0"),
        (11, "lptim1_ic1 lptim1_ic2 lptim1_ue lptim3_ic1 lptim3_ic2 lptim3_ue"),
    ];
    for (table, manual) in [(GPDMA_REQUESTS, &gpdma[..]), (LPDMA_REQUESTS, &lpdma)] {
        let numbered = |&(first, names): &(u32, &str)| {
            let names: Vec<_> = names.split(' ').map(str::to_owned).collect();
            (first..).zip(names).collect::<Vec<_>>()
        };
        let named = |&(id, name, request): &(u32, &str, &str)| {
            let request = request.replace("CH", "cc").replace("UP", "upd").replace("TRGI", "trg");
            let is_memory = name.starts_with("OCTOSPI") || name == "HSPI1";
            let request = if is_memory { "dma" } else { &request };
            (id, format!("{name}_{request}").trim_end_matches('_').to_lowercase())
        };
        let manual: Vec<_> = manual.iter().flat_map(numbered).collect();
        assert_eq!(table.iter().map(named).collect::<Vec<_>>(), manual);
    }
}

/// Two channels of one request are refused, as are requests that are reserved
/// or that a peripheral without a model would make.
///
/// RM0456 rev 7 section 17.4.11: "The user must not assign a same input
/// hardware peripheral GPDMA request … to two different channels". Table 137:
/// 38 is reserved.
#[test]
fn a_request_serves_one_channel() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, TIM2_UP).point(0, SOURCE, DESTINATION, 4).enable(0);
    b.gpdma().as_(1, WORDS, TIM2_UP).point(1, SOURCE, DESTINATION, 4);
    assert_eq!(b.gpdma().refused(1, reg::CR, EN), "two DMA channels enabled for one request");
    for request in [38, 127] {
        let mut b = Bench::new();
        b.gpdma().as_(0, WORDS, request).point(0, SOURCE, DESTINATION, 4);
        let what = b.gpdma().refused(0, reg::CR, EN);
        assert_eq!(what, "a DMA request that is reserved or has no model (REQSEL)");
    }
    let mut b = Bench::new();
    b.gpdma().as_(0, WORDS, TIM2_UP | BREQ).point(0, SOURCE, DESTINATION, 4);
    let what = b.gpdma().refused(0, reg::CR, EN);
    assert_eq!(what, "a DMA request by block that is for a burst, or the other way (BREQ)");
}

/// LPUART1 is on both DMAs, but one of them has to serve it (tables 137 and
/// 148).
#[test]
fn a_request_serves_one_dma() {
    let mut b = Bench::new();
    let sram4 = 0x2800_0000;
    b.gpdma().as_(0, WORDS, 34).point(0, SOURCE, DESTINATION, 4).enable(0);
    b.lpdma().as_(0, WORDS, 0).point(0, sram4, sram4, 4);
    assert_eq!(b.lpdma().refused(0, reg::CR, EN), "two DMA channels enabled for one request");
}

/// RM0456 rev 7 sections 18.8.10 and 18.8.11: the LPDMA has no ports to
/// allocate and no DREQ. Embassy sets their bits, which are reserved there, in
/// its linked lists, and its example for the ADF is "tested with a
/// NUCLEO-U575ZI-Q".
#[test]
fn the_lpdma_ignores_the_ports_and_dreq() {
    let mut b = Bench::new();
    b.lpdma().as_(0, WORDS | SAP | DAP, DREQ);
    assert_eq!((b.lpdma().get(0, reg::TR1), b.lpdma().get(0, reg::TR2)), (WORDS, 0));
    let what = b.lpdma().refused(0, reg::TR1, WORDS | 1 << 4);
    assert_eq!(what, "a reserved bit of a DMA channel's register");
}

/// Priority 3 goes before the others.
///
/// RM0456 rev 7 section 17.4.11. The arbiter has tests of its own.
#[test]
fn a_channel_of_high_priority_goes_first() {
    let mut b = Bench::new();
    b.at(E);
    for (x, prio) in [(0, 0), (1, 3)] {
        b.gpdma().as_(x, WORDS, SWREQ).point(x, SOURCE, DESTINATION + 512 * x, 256);
        b.gpdma().set(x, reg::CR, EN | prio << 22);
    }
    let end = (E..).find(|&cycle| !b.at(cycle).gpdma().enabled(1)).unwrap();
    assert!(b.gpdma().get(0, reg::BR1) >= 248, "by {end}");
}

// ---- 2D addressing ----

/// Channels 12 to 15 add an offset to an address after each burst and after
/// each block, and repeat the block BRC times.
///
/// RM0456 rev 7 sections 17.8.13, 17.8.16 and 17.8.17: SAO after each
/// programmed burst, BRSAO after each block, and the signs SDEC and BRSDEC.
#[test]
fn a_repeated_block_takes_its_offsets() {
    let mut b = Bench::new();
    b.fill(SOURCE, &(0..64).collect::<Vec<_>>()).at(E);
    let tr1 = SINC | DINC | burst(2, 1);
    b.gpdma().as_(12, tr1, SWREQ).point(12, SOURCE + 32, DESTINATION, 0);
    // Bursts of 2 bytes, 4 apart. Three blocks of 4 bytes, each 16 below the
    // one before, and 1 free byte after each at the destination.
    b.gpdma().set(12, reg::TR3, 2).set(12, reg::BR2, 1 << 16 | 24);
    b.gpdma().set(12, reg::BR1, 4 | 2 << 16 | BRSDEC).enable(12);
    b.at(E + 200);
    let expected = [32, 33, 36, 37, 0, 16, 17, 20, 21, 0, 0, 1, 4, 5, 0];
    assert_eq!(b.bytes(DESTINATION, 15), expected);
    assert_eq!(b.gpdma().get(12, reg::BR1) & (BNDT | BRC), 0);
    assert!(!b.gpdma().enabled(12));

    // The destination backwards, by DAO and DDEC.
    let mut b = Bench::new();
    b.fill(SOURCE, &[1, 2, 3, 4]).at(E);
    b.gpdma().as_(13, SINC | DINC, SWREQ).point(13, SOURCE, DESTINATION + 3, 4 | DDEC);
    b.gpdma().set(13, reg::TR3, 2 << 16).enable(13);
    b.at(E + 200);
    assert_eq!(b.bytes(DESTINATION, 4), [4, 3, 2, 1]);
}

/// Only channels 12 to 15 have CxTR3, CxBR2 and BRC (table 145). Embassy writes
/// 0 where the others would have CxTR3.
#[test]
fn channels_0_to_11_have_no_2d_addressing() {
    let mut b = Bench::new();
    assert!(b.mcu.read(GPDMA1 + reg::TR3 + 11 * reg::STRIDE, Size::Word).is_err());
    assert!(b.mcu.read(GPDMA1 + reg::BR2 + 11 * reg::STRIDE, Size::Word).is_err());
    let tr3 = GPDMA1 + reg::TR3 + 11 * reg::STRIDE;
    b.mcu.write(tr3, Size::Word, 0).unwrap();
    assert!(b.mcu.write(tr3, Size::Word, 1).is_err());
    assert!(b.mcu.write(GPDMA1 + reg::BR2 + 11 * reg::STRIDE, Size::Word, 0).is_err());
    let what = b.gpdma().refused(11, reg::BR1, 1 << 16);
    assert_eq!(what, "a reserved bit of a DMA channel's register");
}

// ---- linked lists ----

/// After its data, a channel loads the registers that CxLLR names, in the order
/// of the data structure, and goes on with those until CxLLR is 0.
///
/// RM0456 rev 7 section 17.4.5 and figure 56.
#[test]
fn a_linked_list_moves_its_items_one_after_another() {
    let mut b = Bench::new();
    b.fill(SOURCE, &(1..=32).collect::<Vec<_>>());
    // The second item is whole, and the third only has a new source and link.
    let second =
        [SINC | DINC, SWREQ, 3, SOURCE + 8, DESTINATION + 4, (LIST + 0x20) & LA | USA | ULL];
    b.words(LIST, &second).words(LIST + 0x20, &[SOURCE + 16, 0]).at(E);
    b.gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 4);
    b.gpdma().link(0, LIST, UT1 | UT2 | UB1 | USA | UDA | ULL).enable(0);
    b.at(E + 200);
    // Section 17.8.12: without UB1, BNDT is restored for the third.
    assert_eq!(b.bytes(DESTINATION, 12), [1, 2, 3, 4, 9, 10, 11, 17, 18, 19, 0, 0]);
    let mut dma = b.gpdma();
    assert_eq!((dma.enabled(0), dma.get(0, reg::LLR), dma.get(0, reg::BR1)), (false, 0, 0));
}

/// The registers of 2D addressing are part of an item of channels 12 to 15.
#[test]
fn an_item_holds_the_registers_of_2d_addressing() {
    let mut b = Bench::new();
    b.fill(SOURCE, &(1..=16).collect::<Vec<_>>());
    b.words(LIST, &[2 | 1 << 16, 1, 4, 0]).at(E);
    b.gpdma().as_(12, SINC | DINC, SWREQ).point(12, SOURCE, DESTINATION, 1);
    b.gpdma().link(12, LIST, UB1 | UT3 | UB2 | ULL).enable(12);
    b.at(E + 200);
    // Bytes 0; then 1 and 3, a further 4 on, 9 and 11.
    assert_eq!(b.bytes(DESTINATION, 6), [1, 2, 4, 10, 12, 0]);
}

/// A link transfer reads a word at a time through port LAP, with a cycle of
/// arbitration for each.
///
/// AN5593 rev 9 section 2.5. An item of one word is over at E + 4, and the
/// registers of the next are read at E + 6 and E + 8.
#[test]
fn a_link_read_is_granted_each_time() {
    let mut b = Bench::new();
    b.words(LIST, &[DESTINATION + 64, 0]).at(E);
    b.gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 4);
    b.gpdma().link(0, LIST, UDA | ULL).set(0, reg::CR, EN | LAP);
    b.at(E + 5);
    assert_eq!(b.gpdma().get(0, reg::DAR), DESTINATION + 4);
    b.at(E + 6);
    assert_eq!(b.gpdma().get(0, reg::DAR), DESTINATION + 64);
    assert_ne!(b.gpdma().get(0, reg::LLR), 0);
    b.at(E + 8);
    assert_eq!(b.gpdma().get(0, reg::LLR), 0);
}

/// An item without data only loads the next one.
///
/// RM0456 rev 7 section 17.4.5: the registers may be loaded from the first item
/// in memory, with BNDT = 0 and UB1 set.
#[test]
fn a_channel_may_start_with_a_link() {
    let mut b = Bench::new();
    b.fill(SOURCE, &[1, 2, 3, 4]);
    b.words(LIST, &[WORDS, SWREQ, 4, SOURCE, DESTINATION, 0]).at(E);
    b.gpdma().link(0, LIST, UT1 | UT2 | UB1 | USA | UDA | ULL).enable(0);
    b.at(E + 100);
    assert_eq!(b.bytes(DESTINATION, 4), [1, 2, 3, 4]);
    assert_eq!(b.gpdma().flags(0), TCF | HTF);
}

/// An item that updates nothing, but has a link address, runs again and again.
///
/// RM0456 rev 7 section 17.8.12: "if all UB1, USA, …, ULL = 0 and if LA[15:0] ≠
/// 0, the current LLI is the last one and is continuously executed".
#[test]
fn an_item_without_updates_runs_for_ever() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, TIM2_UP).point(0, SOURCE, DESTINATION, 4);
    b.gpdma().link(0, LIST | 4, 0).enable(0);
    for round in 1..=3 {
        b.update(E + 50 * u64::from(round)).at(E + 50 * u64::from(round) + 40);
        assert_eq!(b.gpdma().get(0, reg::DAR), DESTINATION + 4 * round);
        assert_eq!((b.gpdma().get(0, reg::BR1), b.gpdma().flags(0)), (4, TCF | HTF));
        b.gpdma().clear(0);
    }
    assert!(b.gpdma().enabled(0));
}

/// In link step mode the channel stops after each item, with the next loaded.
///
/// RM0456 rev 7 section 17.4.8 and figure 61.
#[test]
fn link_step_mode_stops_after_each_item() {
    let mut b = Bench::new();
    b.fill(SOURCE, &(1..=8).collect::<Vec<_>>()).words(LIST, &[4, 0]).at(E);
    b.gpdma().as_(0, WORDS, SWREQ | tcem(0b11)).point(0, SOURCE, DESTINATION, 4);
    b.gpdma().link(0, LIST, UB1 | ULL).set(0, reg::CR, EN | LSM);
    b.at(E + 100);
    assert_eq!(b.bytes(DESTINATION, 8), [1, 2, 3, 4, 0, 0, 0, 0]);
    let mut dma = b.gpdma();
    assert_eq!((dma.get(0, reg::CR), dma.flags(0)), (LSM, 0));
    assert_eq!((dma.get(0, reg::BR1), dma.get(0, reg::LLR)), (4, 0));
    dma.set(0, reg::CR, EN | LSM);
    b.at(E + 200);
    assert_eq!(b.bytes(DESTINATION, 8), [1, 2, 3, 4, 5, 6, 7, 8]);
    assert_eq!(b.gpdma().flags(0), TCF | HTF);
}

/// An item must not cross the end of its 64 Kbytes.
///
/// RM0456 rev 7 section 17.4.5: "The complete linked-list data structure must
/// be included in the 64-Kbyte addressable space."
#[test]
fn an_item_across_64_kbytes_is_refused() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 4);
    b.gpdma().link(0, 0x2000_FFFC, UB1 | ULL).enable(0);
    assert_eq!(b.refused_by(E + 100), "a DMA linked-list item across the end of its 64 Kbytes");
}

// ---- events ----

/// TCEM says when the half transfer and the transfer complete event are.
///
/// RM0456 rev 7 section 17.8.11. A list of two items, of three blocks each on
/// channel 12, and of one on channel 0. Each cell has how often TCF and HTF
/// rose.
#[test]
fn tcem_says_what_completes() {
    let expected = [(0, 0, (2, 2)), (0, 1, (2, 2)), (0, 2, (2, 2)), (0, 3, (1, 1))]
        .into_iter()
        .chain([(12, 0, (6, 6)), (12, 1, (2, 2)), (12, 2, (2, 2)), (12, 3, (1, 1))]);
    for (x, mode, counts) in expected {
        let mut b = Bench::new();
        let br1 = if x == 12 { 16 | 2 << 16 } else { 16 };
        b.words(LIST, &[br1, 0]).at(E);
        b.gpdma().as_(x, WORDS, SWREQ | tcem(mode)).point(x, SOURCE, DESTINATION, br1);
        b.gpdma().link(x, LIST, UB1 | ULL).enable(x);
        let mut seen = (0, 0);
        for cycle in E..E + 600 {
            let flags = b.at(cycle).gpdma().flags(x);
            seen.0 += u32::from(flags & TCF != 0);
            seen.1 += u32::from(flags & HTF != 0);
            if flags != 0 {
                b.gpdma().clear(x);
            }
        }
        assert!(!b.gpdma().enabled(x));
        assert_eq!(seen, counts, "channel {x}, TCEM {mode}");
    }
}

/// With TCEM 10 the event comes after the link transfer, and with 01 before.
///
/// RM0456 rev 7 section 17.8.11, TCEM 10: "The complete transfer event is
/// generated at the end of the LLI transfer, including the update of the LLI".
#[test]
fn an_item_is_complete_after_its_link() {
    for (mode, end) in [(0b01, 4), (0b10, 8)] {
        let mut b = Bench::new();
        b.words(LIST, &[4, 0]).at(E);
        b.gpdma().as_(0, WORDS, SWREQ | tcem(mode)).point(0, SOURCE, DESTINATION, 4);
        b.gpdma().link(0, LIST, UB1 | ULL).enable(0);
        b.at(E + end - 1);
        assert_eq!(b.gpdma().flags(0) & TCF, 0, "{mode}");
        b.at(E + end);
        assert_eq!(b.gpdma().flags(0) & TCF, TCF, "{mode}");
    }
}

/// HTF rises once half of the bytes are written, rounded up.
///
/// RM0456 rev 7 section 17.7: "when half of the source block size bytes
/// (rounded-up integer of GPDMA_CxBR1.BNDT[15:0] / 2) is transferred to the
/// destination", and of a repeated block after half of its blocks, "rounded-up
/// integer of (GPDMA_CxBR1.BRC[10:0] + 1) / 2".
#[test]
fn half_a_transfer_is_rounded_up() {
    let mut b = Bench::new();
    b.fill(SOURCE, &[1; 5]).at(E);
    b.gpdma().as_(0, SINC | DINC, TIM2_UP).point(0, SOURCE, DESTINATION, 5).enable(0);
    for moved in 1..=5 {
        b.update(E + 50 * moved).at(E + 50 * moved + 40);
        assert_eq!(b.gpdma().flags(0) & HTF != 0, moved >= 3, "{moved} bytes");
    }
    let mut b = Bench::new();
    b.at(E).gpdma().as_(12, SINC | DINC, TIM2_UP | tcem(0b01));
    b.gpdma().point(12, SOURCE, DESTINATION, 1 | 4 << 16).enable(12);
    for blocks in 1..=5 {
        b.update(E + 50 * blocks).at(E + 50 * blocks + 40);
        assert_eq!(b.gpdma().flags(12) & HTF != 0, blocks >= 3, "{blocks} blocks");
    }
}

/// Each channel has an interrupt, which each enabled flag requests.
///
/// RM0456 rev 7 table 144, table 186 for the numbers, and section 17.8.4 for
/// GPDMA_MISR.
#[test]
fn each_channel_has_an_interrupt() {
    let irqs = (29..=36).chain(80..=87);
    for (x, irq) in (0..16).zip(irqs) {
        let mut b = Bench::new();
        b.at(E).gpdma().as_(x, WORDS, SWREQ).point(x, SOURCE, DESTINATION, 4).enable(x);
        b.at(E + 50);
        assert!(!b.interrupts().contains(irq), "{x}");
        assert_eq!(b.get(GPDMA1 + reg::MISR), 0);
        b.gpdma().set(x, reg::CR, TCIE);
        assert!(b.interrupts().contains(irq), "{x}");
        assert_eq!(b.get(GPDMA1 + reg::MISR), 1 << x);
        b.gpdma().set(x, reg::FCR, TCF);
        assert!(!b.interrupts().contains(irq), "{x}");
        assert_eq!(b.gpdma().flags(x), HTF);
    }
    for (x, irq) in (0..4).zip(114..) {
        let mut b = Bench::new();
        b.at(E).lpdma().as_(x, WORDS, SWREQ).point(x, 0x2800_0000, 0x2800_0100, 4);
        b.lpdma().set(x, reg::CR, EN | TCIE);
        b.at(E + 50);
        assert!(b.interrupts().contains(irq), "{x}");
    }
}

// ---- errors ----

/// A bus error stops the channel and sets DTEF, until a RESET.
///
/// RM0456 rev 7 section 17.4.16: "the user must issue a channel reset … before
/// enabling again the channel".
#[test]
fn a_bus_error_of_the_data_sets_dtef() {
    for (sar, dar) in [(NOWHERE, DESTINATION), (SOURCE, NOWHERE)] {
        let mut b = Bench::new();
        b.at(E).gpdma().as_(0, WORDS, SWREQ).point(0, sar, dar, 16);
        b.gpdma().set(0, reg::CR, EN | DTEIE);
        b.at(E + 50);
        assert_eq!(b.gpdma().get(0, reg::SR) & (FLAGS | IDLEF), DTEF | IDLEF);
        assert!(!b.gpdma().enabled(0) && b.interrupts().contains(29));
        b.gpdma().clear(0).point(0, SOURCE, DESTINATION, 16);
        let what = b.gpdma().refused(0, reg::CR, EN);
        assert_eq!(what, "a DMA channel enabled after a data transfer error without a RESET");
        let mut b = Bench::new();
        b.at(E).gpdma().as_(0, WORDS, SWREQ).point(0, sar, dar, 16).enable(0);
        b.at(E + 50).gpdma().clear(0).set(0, reg::CR, RESET);
        b.gpdma().point(0, SOURCE, DESTINATION, 16).enable(0);
        b.at(E + 200);
        assert_eq!(b.gpdma().get(0, reg::SR), TCF | HTF | IDLEF);
    }
}

/// A RESET forgets the rest of the burst that the bus refused.
///
/// RM0456 rev 7 section 17.8.9, RESET: "FIFO is reset".
#[test]
fn a_reset_empties_the_fifo_after_a_refused_burst() {
    let mut b = Bench::new();
    b.fill(SOURCE, &[7; 16]).at(E);
    b.gpdma().as_(12, WORDS | burst(4, 4), SWREQ).point(12, SOURCE, NOWHERE, 16).enable(12);
    b.at(E + 50);
    assert_eq!(b.gpdma().flags(12), DTEF);
    b.gpdma().clear(12).set(12, reg::CR, RESET);
    assert_eq!(b.gpdma().get(12, reg::SR), IDLEF);
    b.gpdma().point(12, SOURCE, DESTINATION, 16).enable(12);
    b.at(E + 100);
    assert_eq!(b.gpdma().flags(12), TCF | HTF);
    assert_eq!(b.bytes(DESTINATION, 16), [7; 16]);
}

/// A bus error of a link transfer sets ULEF, and the registers have to be
/// written again.
///
/// RM0456 rev 7 section 17.4.16: "the user must explicitly write the
/// linked-list register file".
#[test]
fn a_bus_error_of_a_link_sets_ulef() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 4);
    b.gpdma().link(0, NOWHERE, UB1 | ULL).set(0, reg::CR, EN | ULEIE);
    b.at(E + 50);
    assert_eq!(b.gpdma().flags(0) & (ULEF | DTEF | USEF), ULEF);
    assert!(!b.gpdma().enabled(0) && b.interrupts().contains(29));
    b.gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 4).set(0, reg::LLR, 0);
    b.gpdma().clear(0).enable(0);
    b.at(E + 100);
    assert_eq!(b.gpdma().flags(0), TCF | HTF);

    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 4);
    b.gpdma().link(0, NOWHERE, UB1 | ULL).enable(0);
    b.at(E + 50).gpdma().set(0, reg::LLR, 0);
    let what = b.gpdma().refused(0, reg::CR, EN);
    assert_eq!(
        what,
        "a DMA channel enabled after an abort or a link transfer error without its registers \
         written again"
    );
}

/// Each setting that the manual rules out sets USEF, and the channel is not
/// enabled.
///
/// RM0456 rev 7 section 17.4.16, "User setting error".
#[test]
fn a_wrong_setting_sets_usef() {
    let words = WORDS | 0b10 << 11;
    let halves = SINC | DINC | width(2) | dwidth(4) | 0b10 << 11;
    let cases = [
        ("no data and no next item with some", WORDS, 0, SOURCE, DESTINATION),
        ("a reserved SDW", WORDS | 0b11, 8, SOURCE, DESTINATION),
        ("a reserved DDW", WORDS | 0b11 << 16, 8, SOURCE, DESTINATION),
        ("BNDT and SDW", words, 6, SOURCE, DESTINATION),
        ("SAR and SDW", words, 8, SOURCE + 2, DESTINATION),
        ("DAR and DDW", words, 8, SOURCE, DESTINATION + 2),
        ("BNDT and DDW when packing", halves, 6, SOURCE, DESTINATION),
    ];
    for (of, tr1, bndt, sar, dar) in cases {
        let mut b = Bench::new();
        b.at(E).gpdma().as_(0, tr1, SWREQ).point(0, sar, dar, bndt);
        b.gpdma().set(0, reg::CR, EN | USEIE);
        assert_eq!(b.gpdma().get(0, reg::SR), USEF | IDLEF, "{of}");
        assert!(!b.gpdma().enabled(0), "{of}");
        b.at(E + 1);
        assert!(b.interrupts().contains(29), "{of}");
    }
    for (register, value) in
        [(reg::TR3, 2), (reg::TR3, 2 << 16), (reg::BR2, 2), (reg::BR2, 2 << 16)]
    {
        let mut b = Bench::new();
        b.gpdma().as_(12, WORDS, SWREQ).point(12, SOURCE, DESTINATION, 4);
        b.gpdma().set(12, register, value).enable(12);
        assert_eq!(b.gpdma().flags(12), USEF, "{register:#x} {value:#x}");
    }
}

/// So does an item that a link transfer loads.
#[test]
fn a_wrong_setting_in_an_item_sets_usef() {
    for br1 in [0, 3] {
        let mut b = Bench::new();
        b.words(LIST, &[br1, 0]).at(E);
        b.gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 4);
        b.gpdma().link(0, LIST, UB1 | ULL).enable(0);
        b.at(E + 50);
        assert_eq!((b.gpdma().flags(0), b.gpdma().enabled(0)), (TCF | HTF | USEF, false));
    }
}

// ---- suspension and abort ----

/// SUSP halts the channel once its access is over, and the channel goes on
/// where it was when it is cleared.
///
/// RM0456 rev 7 section 17.4.3 and figure 53.
#[test]
fn a_suspended_channel_goes_on_where_it_was() {
    let mut b = Bench::new();
    let block: Vec<u8> = (0..=199).collect();
    b.fill(SOURCE, &block).at(E);
    b.gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 200).enable(0);
    b.at(E + 60).gpdma().set(0, reg::CR, EN | SUSP | SUSPIE);
    assert_eq!(b.gpdma().flags(0) & SUSPF, 0, "an access is under way");
    b.at(E + 70);
    assert_eq!(b.gpdma().get(0, reg::SR) & (SUSPF | IDLEF), SUSPF | IDLEF);
    assert!(b.gpdma().enabled(0) && b.interrupts().contains(29));
    let left = b.gpdma().get(0, reg::BR1);
    assert!(left > 0);
    b.at(E + 300);
    assert_eq!(b.gpdma().get(0, reg::BR1), left);
    b.gpdma().clear(0).set(0, reg::CR, EN);
    assert_eq!(b.gpdma().get(0, reg::SR) & IDLEF, 0);
    b.at(E + 800);
    assert_eq!(b.bytes(DESTINATION, 200), block);
    assert_eq!(b.gpdma().flags(0), TCF | HTF);
}

/// RESET ends a suspended channel's transfer. BR1 and the addresses then have
/// to be written before the next one.
///
/// RM0456 rev 7 section 17.4.4 and figure 54, and section 17.8.9: RESET clears
/// EN and SUSP.
#[test]
fn a_reset_ends_a_suspended_transfer() {
    let mut b = Bench::new();
    b.fill(SOURCE, &[7; 32]).at(E);
    b.gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 200).enable(0);
    b.at(E + 60).gpdma().set(0, reg::CR, EN | SUSP);
    b.at(E + 80).gpdma().set(0, reg::CR, EN | SUSP | RESET);
    assert_eq!(b.gpdma().get(0, reg::CR), 0);
    assert_eq!(b.gpdma().get(0, reg::SR), SUSPF | IDLEF, "and an empty FIFO");
    b.gpdma().clear(0).point(0, SOURCE, DESTINATION + 256, 16).enable(0);
    b.at(E + 200);
    assert_eq!(b.bytes(DESTINATION + 256, 17), [&[7; 16][..], &[0]].concat());
}

/// After an abort, a channel is not enabled with what it had left.
///
/// RM0456 rev 7 section 17.4.4: the user must reconfigure "the
/// hardware-modified configuration registers".
#[test]
fn an_aborted_channel_needs_its_registers_again() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, DESTINATION, 200).enable(0);
    b.at(E + 60).gpdma().set(0, reg::CR, EN | SUSP);
    b.at(E + 80).gpdma().set(0, reg::CR, SUSP | RESET);
    b.gpdma().set(0, reg::BR1, 4).set(0, reg::SAR, SOURCE);
    let what = b.gpdma().refused(0, reg::CR, EN);
    assert!(what.starts_with("a DMA channel enabled after an abort"), "{what}");
    // An item without data has no use for the addresses.
    b.gpdma().clear(0);
    b.words(LIST, &[4, SOURCE, DESTINATION, 0]);
    b.gpdma().set(0, reg::BR1, 0).link(0, LIST, UB1 | USA | UDA | ULL).enable(0);
    b.at(E + 200);
    assert_eq!(b.gpdma().flags(0), TCF | HTF);
}

/// RESET of a channel at work, and SUSP of one that is disabled, are not for
/// the user to write (section 17.8.9).
#[test]
fn a_channel_at_work_is_not_reset() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, TIM2_UP).point(0, SOURCE, DESTINATION, 4).enable(0);
    let what = b.gpdma().refused(0, reg::CR, EN | RESET);
    assert_eq!(what, "RESET of a DMA channel that is neither suspended nor disabled");
    b.gpdma().set(1, reg::CR, SUSP);
    assert_eq!((b.gpdma().get(1, reg::CR), b.gpdma().get(1, reg::SR)), (SUSP, IDLEF));
    let what = b.gpdma().refused(1, reg::CR, SUSP | EN);
    assert_eq!(what, "a DMA channel enabled with SUSP set");
    b.gpdma().set(1, reg::CR, SUSP | RESET);
    assert_eq!(b.gpdma().get(1, reg::CR), 0);
    // As ST's HAL does.
    b.gpdma().set(2, reg::CR, SUSP | RESET);
    assert_eq!(b.gpdma().get(2, reg::CR), 0);
}

// ---- triggers ----

/// A trigger holds up what TRIGM says, until it fires.
///
/// RM0456 rev 7 section 17.8.11, TRIGM. Two items of two blocks of two bursts
/// each. After each hit, the bytes that the channel has written.
#[test]
fn a_trigger_conditions_what_trigm_says() {
    let cases: [(u32, &[u32]); 4] = [
        (0b00, &[0, 8, 16, 24, 32]),
        (0b01, &[0, 16, 32]),
        (0b10, &[16, 32]),
        (0b11, &[0, 4, 8, 12, 16, 20, 24, 28, 32]),
    ];
    for (mode, written) in cases {
        let mut b = Bench::new();
        let br1 = 8 | 1 << 16;
        b.words(LIST, &[br1, 0]).at(E);
        b.gpdma().as_(12, WORDS, SWREQ | TIM2_TRGO | trigm(mode));
        b.gpdma().point(12, SOURCE, DESTINATION, br1).link(12, LIST, UB1 | ULL).enable(12);
        for (hits, &bytes) in (0..).zip(written) {
            b.at(E + 100 * hits + 90);
            let dar = b.gpdma().get(12, reg::DAR);
            assert_eq!(dar - DESTINATION, bytes, "TRIGM {mode}, {hits} hits");
            b.update(E + 100 * hits + 100);
        }
        assert!(!b.gpdma().enabled(12), "TRIGM {mode}");
    }
}

/// A hit lets one link transfer go on, and the next waits for another.
#[test]
fn each_link_takes_a_hit_of_its_own() {
    let mut b = Bench::new();
    b.words(LIST, &[4, (LIST + 8) & LA | UB1 | ULL, 4, 0]).at(E);
    b.gpdma().as_(0, WORDS, SWREQ | TIM2_TRGO | trigm(0b10)).point(0, SOURCE, DESTINATION, 4);
    b.gpdma().link(0, LIST, UB1 | ULL).enable(0);
    for moved in 1..=3 {
        b.at(E + 100 * moved);
        assert_eq!(b.gpdma().get(0, reg::DAR) - DESTINATION, 4 * moved as u32);
        b.update(E + 100 * moved + 10);
    }
}

/// A hit during the transfer that another started waits for the next one. A
/// further hit is lost, and sets TOF.
///
/// RM0456 rev 7 section 17.4.12 and figure 69.
#[test]
fn a_trigger_is_memorised_once() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(12, WORDS, TIM3_CH1 | TIM2_TRGO);
    b.set(TIM3 + DIER, CC1DE);
    b.gpdma().point(12, SOURCE, DESTINATION, 4 | 3 << 16).set(12, reg::CR, EN | TOIE);
    b.update(E + 10).update(E + 20).at(E + 30);
    assert_eq!(b.gpdma().flags(12), 0);
    b.update(E + 40).at(E + 50);
    assert_eq!(b.gpdma().flags(12), TOF);
    assert!(b.interrupts().contains(84));
    // The requests have two blocks moved, and the third waits for a hit.
    for (request, moved) in [(1, 4), (2, 8), (3, 8)] {
        b.at(E + 100 * request).set(TIM3 + EGR, CC1G).at(E + 100 * request + 50);
        assert_eq!(b.gpdma().get(12, reg::DAR) - DESTINATION, moved);
    }
    b.update(E + 400).at(E + 450);
    assert_eq!(b.gpdma().get(12, reg::DAR) - DESTINATION, 12);
}

/// TIM3's first compare event (table 137).
const TIM3_CH1: u32 = 61;

/// The transfer complete event of a channel triggers another.
///
/// RM0456 rev 7 table 139: 22 is gpdma1_ch0_tc, and 38 lpdma1_ch0_tc.
#[test]
fn a_channel_triggers_another_as_it_completes() {
    let mut b = Bench::new();
    let rising = 0b01 << 24;
    b.fill(0x2800_0000, &[1, 2, 3, 4]).at(E);
    b.gpdma().as_(1, WORDS, SWREQ | 38 << 16 | rising).point(1, 0x2800_0100, SOURCE, 4).enable(1);
    b.gpdma().as_(2, WORDS, SWREQ | 23 << 16 | rising).point(2, SOURCE, DESTINATION, 4).enable(2);
    b.at(E + 100);
    assert!(b.gpdma().enabled(1) && b.gpdma().enabled(2));
    b.lpdma().as_(0, WORDS, SWREQ).point(0, 0x2800_0000, 0x2800_0100, 4).enable(0);
    b.at(E + 200);
    assert_eq!(b.bytes(DESTINATION, 4), [1, 2, 3, 4]);
    let changes = b.mcu.nets().history(b.mcu.nets().find("GPDMA1_CH1_TC").unwrap());
    let after = changes.iter().filter(|(time, _)| *time > Time::from_us(200));
    let times: Vec<_> = after.map(|(time, _)| time.as_ps()).collect();
    // Section 17.7: "a high pulse of one clock cycle".
    assert_eq!(times[1] - times[0], Time::from_ns(250).as_ps());
}

/// PB3 as an input that the test drives low, and on EXTI's line 3: RCC_AHB2ENR1
/// (section 11.8.30), GPIOB_MODER and EXTI_EXTICR1 (section 23.6.8).
fn pb3(b: &mut Bench) -> DriverId {
    b.or(RCC + 0x8C, 1 << 1).set(GPIOB, 0xFFFF_FEBF & !(0b11 << 6)).set(EXTI_EXTICR1, 1 << 24);
    let bench = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(bench, b.mcu.rails);
    let net = b.mcu.pad("PB3").unwrap();
    let driver = b.mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    b.mcu.drive(driver, Drive::Low);
    driver
}

const GPIOB: u32 = 0x4202_0400;
const EXTI_EXTICR1: u32 = 0x4602_2060;

/// RM0456 rev 7 tables 139 and 150: exti3 is trigger 3 of both DMAs. Section
/// 23.3.2: the outputs of EXTI's multiplexer trigger other peripherals
/// "whatever the masking in EXTI_IMR and EXTI_EMR registers".
#[test]
fn the_pin_of_an_exti_line_is_a_trigger() {
    for (falling, moved) in [(0b01, [4, 4, 8]), (0b10, [0, 4, 4])] {
        for lpdma in [false, true] {
            let mut b = Bench::new();
            let pin = pb3(&mut b);
            b.at(E);
            let mut dma = if lpdma { b.lpdma() } else { b.gpdma() };
            dma.as_(0, WORDS, SWREQ | 3 << 16 | falling << 24 | trigm(0b11));
            dma.point(0, 0x2800_0000, 0x2800_0100, 12).enable(0);
            for (change, moved) in (0..).zip(moved) {
                let drive = if change % 2 == 0 { Drive::High } else { Drive::Low };
                b.mcu.drive(pin, drive);
                b.at(E + 100 * (change + 1));
                let mut dma = if lpdma { b.lpdma() } else { b.gpdma() };
                assert_eq!(dma.get(0, reg::DAR) - 0x2800_0100, moved, "{falling} {lpdma}");
            }
        }
    }
}

/// While a channel waits for a line's pin, EXTI_EXTICRx keeps that, and another
/// line's may change. A pin in analog mode gives no trigger.
#[test]
fn an_exti_line_keeps_its_pin_while_a_channel_waits_for_it() {
    let mut b = Bench::new();
    let analog = "a trigger on an EXTI line whose pin is in analog mode or not a GPIO";
    b.gpdma().as_(0, WORDS, SWREQ | 3 << 16 | 0b01 << 24).point(0, SOURCE, DESTINATION, 4);
    assert_eq!(b.gpdma().refused(0, reg::CR, EN), analog);

    let mut b = Bench::new();
    let pin = pb3(&mut b);
    b.gpdma().as_(0, WORDS, SWREQ | 3 << 16 | 0b01 << 24).point(0, SOURCE, DESTINATION, 4);
    b.set(EXTI_EXTICR1, 2 << 24).set(EXTI_EXTICR1, 1 << 24);
    b.gpdma().enable(0);
    b.set(EXTI_EXTICR1, 1 << 24 | 1 << 16);
    let kept = "changing EXTI_EXTICRx for a line that triggers a DMA or another peripheral";
    assert_eq!(what(b.mcu.write(EXTI_EXTICR1, Size::Word, 0).unwrap_err()), kept);
    let cycle = b.mcu.cycles();
    b.mcu.drive(pin, Drive::High);
    b.at(cycle + 100).set(EXTI_EXTICR1, 0);
    assert!(!b.gpdma().enabled(0));
}

/// A pin that goes to analog mode while a channel waits for it is refused at
/// its next edge.
#[test]
fn a_trigger_in_analog_mode_is_refused_at_its_edge() {
    let mut b = Bench::new();
    let pin = pb3(&mut b);
    b.gpdma().as_(0, WORDS, SWREQ | 3 << 16 | 0b01 << 24).point(0, SOURCE, DESTINATION, 4);
    b.gpdma().enable(0);
    b.or(GPIOB, 0b11 << 6);
    b.mcu.drive(pin, Drive::High);
    let until = b.mcu.cycles() + 100;
    let analog = "a trigger on an EXTI line whose pin is in analog mode or not a GPIO";
    assert_eq!(b.refused_by(until), analog);
}

/// A trigger's pin that stops being driven while a channel waits is a finding.
#[test]
fn a_trigger_that_starts_to_float_is_a_finding() {
    let mut b = Bench::new();
    let pin = pb3(&mut b);
    b.gpdma().as_(0, WORDS, SWREQ | 3 << 16 | 0b01 << 24).point(0, SOURCE, DESTINATION, 4);
    b.gpdma().enable(0);
    b.mcu.drive(pin, Drive::HighZ);
    let time = b.mcu.time_of_cycle(b.mcu.cycles() + 100);
    let fault = b.mcu.advance_to(time).unwrap_err().to_string();
    assert!(fault.contains("a DMA trigger"), "{fault}");
}

/// Section 58.4.21: a trigger from an output of an LPTIM that is off, which
/// nothing drives, is no finding.
#[test]
fn an_output_that_is_off_is_no_trigger() {
    let mut b = Bench::new();
    b.gpdma().as_(0, WORDS, SWREQ | 15 << 16 | 0b01 << 24).point(0, SOURCE, DESTINATION, 4);
    b.gpdma().enable(0);
    let cycle = b.mcu.cycles();
    assert!(b.at(cycle + 100).gpdma().enabled(0));
}

/// A trigger's pin that floats is a finding.
#[test]
fn a_floating_trigger_is_a_finding() {
    let mut b = Bench::new();
    b.or(RCC + 0x8C, 1 << 1).set(GPIOB, 0xFFFF_FEBF & !(0b11 << 6)).set(EXTI_EXTICR1, 1 << 24);
    b.gpdma().as_(0, WORDS, SWREQ | 3 << 16 | 0b01 << 24).point(0, SOURCE, DESTINATION, 4);
    let fault = b.mcu.write(GPDMA1 + reg::CR, Size::Word, EN).unwrap_err().to_string();
    assert!(fault.contains("a DMA trigger"), "{fault}");
}

/// RM0456 rev 7 tables 139 and 150: COMP1's output is trigger 16 of the GPDMA
/// and 12 of the LPDMA, and COMP2's is 17 and 13.
#[test]
fn a_comparator_triggers_a_channel() {
    for (number, id, is_gpdma) in [(1, 16, true), (1, 12, false), (2, 17, true), (2, 13, false)] {
        let mut b = Bench::on(stm32u585::device());
        let from = b.mcu.cycles();
        let tr2 = SWREQ | id << 16 | 0b01 << 24;
        let mut dma = if is_gpdma { b.gpdma() } else { b.lpdma() };
        let [source, destination] =
            if is_gpdma { [SOURCE, DESTINATION] } else { [0x2800_0000, 0x2800_0100] };
        dma.as_(0, WORDS, tr2).point(0, source, destination, 4).enable(0);
        for (cycle, high, waits) in [(100, false, true), (200, true, false)] {
            b.at(from + cycle);
            output_set_of(&mut b.mcu, number, high);
            b.at(from + cycle + 50);
            let mut dma = if is_gpdma { b.gpdma() } else { b.lpdma() };
            assert_eq!(dma.enabled(0), waits, "{id}");
        }
    }
}

/// A trigger without a model is refused: TAMP's, COMP2's and a reserved one.
#[test]
fn a_trigger_without_a_model_is_refused() {
    for id in [8, 17, 63] {
        let mut b = Bench::new();
        let tr2 = SWREQ | id << 16 | 0b01 << 24;
        b.gpdma().as_(0, WORDS, tr2).point(0, SOURCE, DESTINATION, 4);
        let what = b.gpdma().refused(0, reg::CR, EN);
        assert_eq!(what, "a trigger that is reserved or has no model (TRIGSEL)");
    }
}

// ---- the registers ----

/// The registers of an enabled channel do not take writes.
///
/// RM0456 rev 7 section 17.8.9: PRIO, LAP and LSM, and the other registers, are
/// "write to 0 or 1 … when EN = 0, read-only when EN = 1". EN stays with a 0.
#[test]
fn an_enabled_channel_keeps_its_settings() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, TIM2_UP).point(0, SOURCE, DESTINATION, 4).enable(0);
    b.gpdma().set(0, reg::CR, PRIO | LAP | LSM | TCIE);
    assert_eq!(b.gpdma().get(0, reg::CR), EN | TCIE);
    let settings = [
        (reg::TR1, WORDS),
        (reg::TR2, TIM2_UP),
        (reg::BR1, 4),
        (reg::SAR, SOURCE),
        (reg::DAR, DESTINATION),
        (reg::LLR, 0),
        (reg::LBAR, 0),
    ];
    for (register, value) in settings {
        b.gpdma().set(0, register, 0x0001_0000);
        assert_eq!(b.gpdma().get(0, register), value, "{register:#x}");
    }
}

/// CxLLR's two low bits ignore writes (section 17.8.18).
#[test]
fn a_link_address_is_of_words() {
    let mut b = Bench::new();
    assert_eq!(b.gpdma().set(0, reg::LLR, 0x107).get(0, reg::LLR), 0x104);
}

/// What the model does not know is refused by name.
#[test]
fn what_is_not_modelled_is_refused() {
    const RESERVED: &str = "a reserved bit of a DMA channel's register";
    let mut b = Bench::new();
    for (register, value) in [
        (reg::TR1, 1 << 2),
        (reg::TR2, 1 << 12),
        (reg::LLR, UT3),
        (reg::LBAR, 1),
        (reg::FCR, 1),
        (reg::CR, 1 << 3),
    ] {
        assert_eq!(b.gpdma().refused(0, register, value), RESERVED, "{register:#x}");
    }
    // Sections 18.8.9 and 18.8.10: an LPDMA channel has no bursts, exchanges
    // and packing, and no port for its links.
    for (register, value) in
        [(reg::TR1, SBL_1), (reg::TR1, DBL_1), (reg::TR1, SBX), (reg::TR1, PACK), (reg::CR, LAP)]
    {
        assert_eq!(b.lpdma().refused(0, register, value), RESERVED, "{register:#x} {value:#x}");
    }
    // The STM32U545 has 16 channels in the GPDMA and 4 in the LPDMA.
    for (addr, value) in [(GPDMA1, 1 << 16), (LPDMA1, 1 << 4)] {
        let reserved = what(b.mcu.write(addr + reg::PRIVCFGR, Size::Word, value).unwrap_err());
        assert_eq!(reserved, "a reserved bit of a DMA's SECCFGR, PRIVCFGR or RCFGLOCKR");
    }
    let halfword = what(b.mcu.read(GPDMA1 + reg::SR, Size::Half).unwrap_err());
    assert_eq!(halfword, "a byte or halfword access to a DMA register");
}

/// A DMA needs its clock, and a reset by RCC ends what it does.
#[test]
fn rcc_clocks_and_resets_the_dma() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, TIM2_UP).point(0, SOURCE, DESTINATION, 4).enable(0);
    let rstr = RCC + AHB1ENR - ENR_TO_RSTR;
    b.set(rstr, 1).set(rstr, 0);
    assert_eq!((b.gpdma().get(0, reg::CR), b.gpdma().get(0, reg::TR1)), (0, 0));
    b.update(E + 10).at(E + 50);
    // The request is free again.
    b.gpdma().as_(1, WORDS, TIM2_UP).point(1, SOURCE, DESTINATION, 4).enable(1);
    let enr = b.get(RCC + AHB1ENR);
    let mut b = Bench::new();
    b.set(RCC + AHB1ENR, enr & !1);
    let refused = what(b.mcu.read(GPDMA1 + reg::SR, Size::Word).unwrap_err());
    assert_eq!(refused, "a DMA with its clock disabled in RCC");
}

/// The DMA goes on with its handshakes where they were as RCC resets it: each
/// request after the reset moves a word, and only one.
#[test]
fn a_reset_by_rcc_leaves_the_requests_working() {
    let mut b = Bench::new();
    b.at(E).gpdma().as_(0, WORDS, TIM2_UP).point(0, SOURCE, DESTINATION, 8).enable(0);
    b.update(E + 10).at(E + 50);
    assert_eq!(b.gpdma().get(0, reg::BR1), 4);
    let rstr = RCC + AHB1ENR - ENR_TO_RSTR;
    b.set(rstr, 1).set(rstr, 0);
    b.gpdma().as_(0, WORDS, TIM2_UP).point(0, SOURCE, DESTINATION, 12).enable(0);
    for moved in 0..3 {
        b.at(E + 100 + 50 * moved);
        assert_eq!(b.gpdma().get(0, reg::BR1), 12 - 4 * moved as u32);
        b.update(E + 110 + 50 * moved);
    }
}

/// Stopping the clock of a DMA with an enabled channel is a finding, and that
/// of an idle one is not.
#[test]
fn the_clock_of_a_working_dma_is_not_stopped() {
    let mut b = Bench::new();
    let enr = b.get(RCC + AHB1ENR);
    b.set(RCC + AHB1ENR, enr & !1).set(RCC + AHB1ENR, enr);
    b.at(E).gpdma().as_(0, WORDS, TIM2_UP).point(0, SOURCE, DESTINATION, 8).enable(0);
    let fault = b.mcu.write(RCC + AHB1ENR, Size::Word, enr & !1).unwrap_err();
    let Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. } = fault else {
        panic!("{fault:?}");
    };
    assert_eq!((kind, by), (FindingKind::ClockStopped, "a DMA"));
}

// ---- the LPDMA ----

/// The LPDMA writes an item as soon as it has read it.
///
/// RM0456 rev 7 section 18.4.11: "an AHB read single, immediately followed by
/// an AHB write single". The read is at E + 2, and the next one is granted in
/// the cycle of the write.
#[test]
fn the_lpdma_writes_what_it_read_at_once() {
    let mut b = Bench::new();
    let (from, to) = (0x2800_0000, 0x2800_0100);
    b.fill(from, &[1, 2, 3, 4, 5, 6, 7, 8]).at(E);
    b.lpdma().as_(0, WORDS, SWREQ).point(0, from, to, 8).enable(0);
    b.at(E + 2);
    assert_eq!((b.get(to), b.lpdma().get(0, reg::BR1)), (0, 4));
    b.at(E + 3);
    assert_eq!((b.get(to), b.lpdma().get(0, reg::BR1)), (0x0403_0201, 4));
    assert_eq!(b.lpdma().get(0, reg::SR), HTF);
    b.at(E + 5);
    assert_eq!(b.get(to + 4), 0);
    b.at(E + 6);
    assert_eq!(b.get(to + 4), 0x0807_0605);
    assert_eq!(b.lpdma().get(0, reg::SR), TCF | HTF | IDLEF);
}

/// The LPDMA pads and truncates, but does not pack.
///
/// RM0456 rev 7 table 151 and section 18.8.9, with PAM as one bit.
#[test]
fn the_lpdma_pads_and_truncates() {
    for (sdw, ddw, pam, expected) in [
        (1, 2, 0, &[0x80, 0, 0x81, 0][..]),
        (1, 2, 1, &[0x80, 0xFF, 0x81, 0xFF]),
        (4, 2, 0, &[0x80, 0x81, 0x84, 0x85]),
        (4, 2, 1, &[0x82, 0x83, 0x86, 0x87]),
    ] {
        let mut b = Bench::new();
        let (from, to) = (0x2800_0000, 0x2800_0100);
        b.fill(from, &(0x80..0x88).collect::<Vec<_>>()).at(E);
        let tr1 = SINC | DINC | width(sdw) | dwidth(ddw) | pam << 11;
        b.lpdma().as_(0, tr1, SWREQ).point(0, from, to, 2 * sdw).enable(0);
        b.at(E + 50);
        assert_eq!(b.bytes(to, 4), expected, "{sdw} {ddw} {pam}");
    }
}

/// The LPDMA only reaches SRAM4 and the SmartRun domain.
///
/// RM0456 rev 7 section 2.1.13.
#[test]
fn the_lpdma_does_not_reach_sram1() {
    let mut b = Bench::new();
    b.at(E).lpdma().as_(0, WORDS, SWREQ).point(0, SOURCE, 0x2800_0000, 4).enable(0);
    assert_eq!(
        b.refused_by(E + 50),
        "an access of the LPDMA to other than SRAM4 and the SmartRun domain"
    );
}

/// A trigger may condition each single of the LPDMA to a peripheral too.
///
/// RM0456 rev 7 section 18.8.10, TRIGM 11.
#[test]
fn a_trigger_conditions_each_single_of_the_lpdma() {
    let mut b = Bench::new();
    b.at(E).lpdma().as_(0, WORDS, SWREQ | 30 << 16 | 0b01 << 24 | trigm(0b11));
    b.lpdma().point(0, 0x2800_0000, 0x2800_0100, 12).enable(0);
    for hits in 0..3 {
        b.at(E + 50 * hits + 40);
        assert_eq!(b.lpdma().get(0, reg::BR1), 12 - 4 * hits as u32);
        b.update(E + 50 * hits + 50);
    }
}

// ---- with a U(S)ART ----

/// A linked list moves data from memory to USART3 without the CPU.
///
/// The first item sends a header, and the second, a circular one, the body
/// again and again. The core sleeps throughout, and PC10 has the frames. Table
/// 137: 29 is usart3_tx. DS14216 rev 5 table 28: PC10 is USART3_TX as AF7.
#[test]
fn a_linked_list_feeds_a_usart() {
    const GPIOC: u32 = 0x4202_0800;
    let mut b = Bench::new();
    b.or(RCC + 0x8C, 1 << 2).set(GPIOC + 0x24, 7 << 8);
    let moder = b.get(GPIOC) & !(0b11 << 20);
    b.set(GPIOC, moder | (0b10 << 20));
    b.fill(SOURCE, b"<ab");
    b.words(LIST, &[2, SOURCE + 1, LIST & LA | UB1 | USA | ULL]).at(E);
    // BRR for 40 cycles a bit, DMAT, and TE and UE (section 66.8).
    b.set(USART3 + 0x0C, 40).set(USART3 + 0x08, 1 << 7).set(USART3, 1 << 3 | 1 << 0);
    b.gpdma().as_(5, SINC, 29 | DREQ).point(5, SOURCE, USART3 + 0x28, 1);
    b.gpdma().link(5, LIST, UB1 | USA | ULL).enable(5);
    b.at(E + 8 * 400);
    assert!(b.gpdma().enabled(5));
    let pc10 = b.mcu.pad("PC10").unwrap();
    let low = |cycle: u64| {
        let time = b.mcu.time_of_cycle(cycle);
        let history = b.mcu.nets().history(pc10).iter();
        history.take_while(|(at, _)| *at <= time).last().unwrap().1 == Level::Low
    };
    let mut start = E;
    let mut sent = Vec::new();
    while sent.len() < 6 {
        start = (start..).find(|&cycle| low(cycle)).unwrap();
        let bit = |n: u64| u8::from(!low(start + 40 * (n + 1) + 20)) << n;
        sent.push((0..8).map(bit).sum::<u8>());
        start += 390;
    }
    assert_eq!(sent, b"<ababa");
}

/// The LPDMA serves LPUART1 (table 148), whose TDR it writes with the byte that
/// it read for the same request.
#[test]
fn the_lpdma_feeds_lpuart1() {
    let mut b = Bench::new();
    b.fill(0x2800_0000, b"xyz").at(E);
    b.set(LPUART1 + 0x0C, 256 * 40).set(LPUART1 + 0x08, 1 << 7).set(LPUART1, 1 << 3 | 1 << 0);
    b.lpdma().as_(1, SINC, 1).point(1, 0x2800_0000, LPUART1 + 0x28, 3).enable(1);
    b.at(E + 30);
    assert!(b.lpdma().enabled(1), "the first frame has not begun");
    b.at(E + 1000);
    assert_eq!(b.lpdma().get(1, reg::SR), TCF | HTF | IDLEF);
}

/// A trigger gates each byte that the LPDMA writes to LPUART1, as it reads and
/// writes for one hit (section 18.8.11, TRIGM 11).
#[test]
fn a_trigger_conditions_each_byte_to_a_peripheral() {
    let mut b = Bench::new();
    b.at(E).set(LPUART1 + 0x0C, 256 * 40).set(LPUART1 + 0x08, 1 << 7);
    b.set(LPUART1, 1 << 3 | 1 << 0);
    b.lpdma().as_(1, SINC, 1 | 30 << 16 | 0b01 << 24 | trigm(0b11));
    b.lpdma().point(1, 0x2800_0000, LPUART1 + 0x28, 3).enable(1);
    for hits in 0..3 {
        b.at(E + 1000 * hits + 900);
        assert_eq!(b.lpdma().get(1, reg::BR1), 3 - hits as u32);
        b.update(E + 1000 * hits + 950);
    }
}
