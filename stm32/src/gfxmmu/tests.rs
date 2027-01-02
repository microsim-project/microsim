//! The GFXMMU on a whole STM32U599: RM0456 rev 7 chapter 21.
//!
//! Its virtual buffers are read and written by the core, and its registers and
//! the memory behind it by a debugger.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;

use super::*;
use crate::stm32u545::Config;
use crate::stm32u599;
use crate::trustzone::tests::Bench as Core;

/// RM table 6.
const GFXMMU: u32 = 0x4002_C000;
const DMA2D: u32 = 0x4002_B000;
const GPDMA1: u32 = 0x4002_0000;
const RCC_AHB1ENR: u32 = 0x4602_0C88;
/// RCC_AHB1ENR's bits, section 11.8.29.
const GPDMA1EN: u32 = 1 << 0;
const DMA2DEN: u32 = 1 << 18;
const GFXMMUEN: u32 = 1 << 19;
/// GFXMMU in table 186.
const IRQ: u32 = 134;

/// Where the tests have their physical buffers, which SRAM1 and SRAM3 hold.
const PLACE: u32 = 0x2000_8000;
const OTHER: u32 = 0x200D_0000;
/// Where the code of accesses of a byte or a half-word goes.
const CODE: u32 = 0x2000_4000;

struct Bench(Core);

impl Bench {
    fn of(config: Config) -> Bench {
        let mut b = Bench(Core::of(config));
        let enabled = b.peek(RCC_AHB1ENR);
        b.poke(RCC_AHB1ENR, enabled | GFXMMUEN | DMA2DEN | GPDMA1EN);
        b
    }

    fn new() -> Bench {
        Bench::of(Config::new(stm32u599::device()))
    }

    /// Lines 0 and 1 of the manual's example in section 21.4.2, and the others
    /// disabled: 10 blocks from block 7 on, and 12 from block 6 on. Buffer 0 is
    /// at [`PLACE`], and buffer 1 at [`OTHER`].
    fn example() -> Bench {
        let mut b = Bench::new();
        b.line_set(0, 7, 16, 0x3F_FF90).line_set(1, 6, 17, 0x40);
        b.set(reg::B0CR, PLACE).set(reg::B0CR + 4, OTHER).set(reg::DVR, 0xD3D2_D1D0);
        for n in 0..0x200 {
            b.poke(PLACE + 4 * n, 0x1000_0000 + n).poke(OTHER + 4 * n, 0x2000_0000 + n);
        }
        b
    }

    fn poke(&mut self, addr: u32, value: u32) -> &mut Self {
        self.0.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn peek(&mut self, addr: u32) -> u32 {
        self.0.mcu.read(addr, Size::Word).unwrap()
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.poke(GFXMMU + offset, value)
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.peek(GFXMMU + offset)
    }

    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.0.mcu.write(GFXMMU + offset, Size::Word, value).unwrap_err().to_string()
    }

    fn line_set(&mut self, line: u32, first: u32, last: u32, offset: u32) -> &mut Self {
        let entry = reg::LUT + 8 * line;
        self.set(entry, last << 16 | first << 8 | EN).set(entry + 4, offset)
    }

    /// What the core loads from `offset` in the virtual buffers.
    #[track_caller]
    fn load(&mut self, offset: u32) -> u32 {
        self.0.load(WINDOW + offset)
    }

    #[track_caller]
    fn store(&mut self, offset: u32, value: u32) -> &mut Self {
        self.0.store(WINDOW + offset, value);
        self
    }

    /// Have the core run `instruction`, with the address in r0 and the value in
    /// r1. Returns r2.
    fn narrow(&mut self, instruction: u16, offset: u32, value: u32) -> u32 {
        // B . comes after it.
        self.poke(CODE, 0xE7FE_0000 | u32::from(instruction));
        self.0.run(CODE, WINDOW + offset, value).unwrap();
        self.0.mcu.cpu.r[2]
    }

    fn is_pending(&mut self) -> bool {
        // NVIC_ISPR4.
        self.0.load(0xE000_E200 + 4 * (IRQ / 32)) >> (IRQ % 32) & 1 != 0
    }

    /// Have the DMA2D copy `words` words, each a pixel of ARGB8888: chapter 19.
    /// Returns DMA2D_ISR.
    fn copy(&mut self, from: u32, to: u32, words: u32) -> u32 {
        self.poke(DMA2D + 0x08, 0x3F).poke(DMA2D + 0x0C, from).poke(DMA2D + 0x3C, to);
        self.poke(DMA2D + 0x44, words << 16 | 1).poke(DMA2D, 1);
        let later = self.0.mcu.now() + Time::from_us(200);
        self.0.mcu.advance_to(later).unwrap();
        self.peek(DMA2D + 0x04)
    }
}

/// An address in a line of 256 blocks.
const fn at(line: u32, block: u32) -> u32 {
    line * 256 * BLOCK + block * BLOCK
}

/// Section 21.4.2, "Example of calculation": where the first and the last block
/// of both lines are.
#[test]
fn the_blocks_of_a_line_are_where_the_table_has_them() {
    let mut b = Bench::example();
    for (line, block, place) in [(0, 7, 0), (0, 16, 0x90), (1, 6, 0xA0), (1, 17, 0x150)] {
        for byte in [0, 4, 12] {
            let value = 0x1000_0000 + (place + byte) / 4;
            assert_eq!(b.load(at(line, block) + byte), value, "{line} {block}");
            b.store(at(line, block) + byte, 0xAB00_0000 | place | byte);
            assert_eq!(b.peek(PLACE + place + byte), 0xAB00_0000 | place | byte);
        }
    }
    assert_eq!(b.get(reg::SR), 0);
}

/// Section 21.4.2: of a block that is not valid, "the write operations are
/// ignored, and read operations return the default 32-bit value" of
/// GFXMMU_DVR.
#[test]
fn a_block_outside_the_shape_reads_as_the_default_value() {
    let mut b = Bench::example();
    for (line, block) in [(0, 6), (0, 17), (1, 5), (1, 18), (2, 7), (1023, 255)] {
        assert_eq!(b.load(at(line, block)), 0xD3D2_D1D0, "{line} {block}");
        b.store(at(line, block), 0);
    }
    for n in 0..0x200 {
        assert_eq!(b.peek(PLACE + 4 * n), 0x1000_0000 + n);
    }
}

/// An access of a byte or a half-word is for its lanes, in the shape and
/// outside it.
#[test]
fn an_access_may_be_narrower_than_a_word() {
    const LDRB: u16 = 0x7802;
    const LDRH: u16 = 0x8802;
    const STRB: u16 = 0x7001;
    const STRH: u16 = 0x8001;
    let mut b = Bench::example();
    b.store(at(0, 7), 0x4433_2211);
    for n in 0..4 {
        assert_eq!(b.narrow(LDRB, at(0, 7) + n, 0), 0x11 * (n + 1));
        assert_eq!(b.narrow(LDRB, at(0, 6) + n, 0), 0xD0 + n);
    }
    assert_eq!(b.narrow(LDRH, at(0, 7) + 2, 0), 0x4433);
    assert_eq!(b.narrow(LDRH, at(0, 6) + 2, 0), 0xD3D2);
    b.narrow(STRB, at(0, 7) + 1, 0xEE);
    b.narrow(STRH, at(0, 7) + 2, 0xBEEF);
    assert_eq!(b.peek(PLACE), 0xBEEF_EE11);
}

/// Section 21.4.1: "The LUT is common to all the buffers", which are 4 Mbytes
/// apart (figure 98), each with a place of its own.
#[test]
fn each_buffer_has_its_own_place() {
    let mut b = Bench::example();
    b.set(reg::B0CR + 8, OTHER + 0x100).set(reg::B0CR + 12, PLACE + 0x200);
    for (buffer, value) in [(0, 0x1000_0000), (1, 0x2000_0000), (2, 0x2000_0040), (3, 0x1000_0080)]
    {
        assert_eq!(b.load(buffer * (4 << 20) + at(0, 7)), value);
        assert_eq!(b.load(buffer * (4 << 20) + at(0, 6)), 0xD3D2_D1D0);
    }
}

/// Section 21.6.1: with 192BM a line has 192 blocks. Its 1024 lines end at 3
/// Mbytes, figure 98's 0x2F:FFFF.
#[test]
fn a_line_has_192_blocks_if_asked_for() {
    let mut b = Bench::example();
    b.line_set(1023, 0, 191, 0x160).set(reg::CR, BM192);
    b.poke(PLACE + 0x160 + 191 * BLOCK + 12, 0x77);
    let at = |line: u32, block: u32| line * 192 * BLOCK + block * BLOCK;
    assert_eq!(b.load(at(0, 7)), 0x1000_0000);
    assert_eq!(b.load(at(1, 6)), 0x1000_0000 + 0xA0 / 4);
    assert_eq!(b.load(at(1023, 191) + 12), 0x77);
    let error = b.0.try_load(WINDOW + at(1024, 0)).unwrap_err();
    assert!(error.contains("beyond its 1024 lines of 192 blocks"), "{error}");
}

/// Section 21.4.2: the first word of an entry is "internally buffered", and the
/// write of the second one is the "effective write into the memory together
/// with the internally buffered value".
#[test]
fn an_entry_of_the_table_is_written_with_its_second_word() {
    let mut b = Bench::example();
    let entry = reg::LUT + 8 * 5;
    b.set(entry, 0x00FF_0001);
    assert_eq!(b.get(entry), 0);
    assert_eq!(b.load(at(5, 0)), 0xD3D2_D1D0);
    b.set(entry + 4, 0x200);
    assert_eq!([b.get(entry), b.get(entry + 4)], [0x00FF_0001, 0x200]);
    assert_eq!(b.load(at(5, 0)), 0x1000_0080);
}

/// Sections 21.4.1 and 21.5: a buffer that goes beyond the 8 Mbytes of its base
/// address sets BxOF, which is an interrupt with BxOIE. GFXMMU_FCR clears it.
#[test]
fn an_overflow_sets_the_flag_of_its_buffer() {
    for buffer in 0..4 {
        let mut b = Bench::example();
        b.set(reg::B0CR + 4 * buffer, 0x207F_FFF0).set(reg::CR, 1 << buffer);
        // The line's first block is at 0x207F_FFF0, which has no memory. The
        // address of the next one wraps.
        b.store(buffer * (4 << 20) + at(0, 8), 0x1234_5678);
        assert_eq!(b.peek(0x2000_0000), 0x1234_5678);
        assert_eq!(b.get(reg::SR), 1 << buffer);
        assert!(b.is_pending());
        b.set(reg::CR, 0);
        // NVIC_ICPR4.
        b.0.store(0xE000_E290, 1 << (IRQ % 32));
        assert!(!b.is_pending());
        b.set(reg::FCR, 1 << buffer);
        assert_eq!(b.get(reg::SR), 0);
    }
}

/// Sections 21.5 and 21.6.2: an error on the bus of the GFXMMU sets AMEF.
/// Section 2.1.9: that bus has the memories alone, and no peripheral.
#[test]
fn an_error_in_the_memory_sets_amef() {
    for place in [0x2070_0000, 0x4002_0000, 0x2800_0000] {
        let mut b = Bench::example();
        b.set(reg::B0CR, place).set(reg::CR, AMEIE);
        // TEIF of DMA2D_ISR.
        assert_eq!(b.copy(WINDOW + at(0, 7), OTHER, 1) & 1, 1, "{place:#x}");
        assert_eq!(b.get(reg::SR), AMEF);
        assert!(b.is_pending());
        b.set(reg::FCR, AMEF);
        assert_eq!(b.get(reg::SR), 0);
        // The core gets the error too.
        b.0.try_load(WINDOW + at(0, 7)).unwrap_err();
    }
}

/// Table 183 and section 21.4.3 have the DMA2D among those that use it. Here it
/// draws a line of 12 blocks from one buffer to another.
#[test]
fn the_dma2d_reaches_the_virtual_buffers() {
    let mut b = Bench::example();
    let buffer1 = WINDOW + (4 << 20);
    // TCIF of DMA2D_ISR.
    assert_eq!(b.copy(buffer1 + at(1, 5), WINDOW + at(1, 5), 14 * 4) & 0b11, 0b10);
    for n in 0..12 * 4 {
        assert_eq!(b.peek(PLACE + 0xA0 + 4 * n), 0x2000_0000 + 0xA0 / 4 + n);
    }
    assert_eq!(b.peek(PLACE + 0x9C), 0x1000_0000 + 0x9C / 4);
    assert_eq!(b.peek(PLACE + 0x160), 0x1000_0000 + 0x160 / 4);
}

/// Section 2.1.5: the GPDMA's bus has the SRAMs and the external memories, and
/// not the GFXMMU.
#[test]
fn the_gpdma_does_not_reach_the_virtual_buffers() {
    use crate::dma::u5::{self as dma, reg as dma_reg};

    let mut b = Bench::example();
    b.poke(GPDMA1 + dma_reg::TR1, 2 | 2 << 16).poke(GPDMA1 + dma_reg::TR2, dma::SWREQ);
    b.poke(GPDMA1 + dma_reg::SAR, WINDOW + at(0, 7)).poke(GPDMA1 + dma_reg::DAR, OTHER);
    b.poke(GPDMA1 + dma_reg::BR1, 4).poke(GPDMA1 + dma_reg::CR, dma::EN);
    let later = b.0.mcu.now() + Time::from_us(10);
    b.0.mcu.advance_to(later).unwrap();
    assert_ne!(b.peek(GPDMA1 + dma_reg::SR) & dma::DTEF, 0);
}

// ---- the cache ----

const CACHED: u32 = CE | CL | FC;

/// Section 21.4.3: what the core writes may be in the cache until it is
/// flushed. The DMA2D reads the same memory through a buffer that the cache is
/// not locked to.
#[test]
fn what_was_written_is_flushed_before_others_read_it() {
    for flushes in [true, false] {
        let mut b = Bench::example();
        b.set(reg::B0CR + 4, PLACE).set(reg::CR, CACHED).store(at(0, 7), 0x77);
        if flushes {
            b.set(reg::CCR, FF);
            assert_eq!(b.get(reg::CCR), 0);
        }
        let result = b.0.try_load(WINDOW + (4 << 20) + at(0, 7));
        match result {
            Ok(value) => assert!(flushes && value == 0x77),
            Err(error) => assert!(!flushes && error.contains("without a flush"), "{error}"),
        }
    }
}

/// Section 21.4.3: an invalidation loses "modification done in the cache". With
/// FF and FI, the cache is flushed first.
#[test]
fn an_invalidation_needs_a_flush() {
    let mut b = Bench::example();
    b.set(reg::CR, CACHED).store(at(0, 7), 0x77);
    assert!(b.refused(reg::CCR, FI).contains("without a flush"));
    assert!(b.refused(reg::CR, 0).contains("without a flush"));
    b.set(reg::CCR, FF | FI).set(reg::CR, 0);
    assert_eq!(b.load(at(0, 7)), 0x77);
}

/// What the cache holds is stale once the memory has changed, until an
/// invalidation.
#[test]
fn a_block_that_changed_is_invalidated_before_the_core_reads_it() {
    for invalidates in [true, false] {
        let mut b = Bench::example();
        b.set(reg::B0CR + 4, PLACE).set(reg::CR, CACHED);
        assert_eq!(b.load(at(0, 7)), 0x1000_0000);
        b.store((4 << 20) + at(0, 7), 0x88);
        if invalidates {
            b.set(reg::CCR, FI);
        }
        match b.0.try_load(WINDOW + at(0, 7)) {
            Ok(value) => assert!(invalidates && value == 0x88),
            Err(error) => assert!(!invalidates && error.contains("without an invalidation")),
        }
    }
}

/// Section 21.4.3: "three lines are needed". The fourth block has the first one
/// evicted, and not the second.
#[test]
fn the_cache_has_three_lines() {
    let mut b = Bench::example();
    b.set(reg::B0CR + 4, PLACE).set(reg::CR, CACHED);
    for block in 7..11 {
        b.store(at(0, block), block);
    }
    assert_eq!(b.load((4 << 20) + at(0, 7)), 7);
    assert!(b.0.try_load(WINDOW + (4 << 20) + at(0, 8)).is_err());
}

/// Section 21.4.3: without FC, "line eviction is done ... Each time a miss
/// occurs", and for an access of another master to the buffer.
#[test]
fn a_miss_evicts_the_lines_unless_caching_is_forced() {
    let mut b = Bench::example();
    b.set(reg::B0CR + 4, PLACE).set(reg::CR, CE | CL);
    b.store(at(0, 7), 7).store(at(0, 8), 8);
    assert_eq!(b.load((4 << 20) + at(0, 7)), 7);
    assert_eq!(b.copy(WINDOW + at(0, 8), OTHER, 4) & 0b11, 0b10);
    assert_eq!(b.peek(OTHER), 8);
}

// ---- the registers ----

/// Section 21.6: the registers, whose FC needs CL (section 21.4.3). The address
/// cache is for the STM32U5Fx and STM32U5Gx (table 183).
#[test]
fn the_registers_hold_what_is_written() {
    let mut b = Bench::new();
    for (offset, value) in [
        (reg::CR, INTERRUPTS | BM192 | CL | CLB | FC | PD | OC | OB),
        (reg::DVR, 0x1234_5678),
        (reg::B0CR, 0xFFFF_FFF0),
        (reg::B0CR + 12, 0x0080_0010),
    ] {
        b.set(offset, value);
        assert_eq!(b.get(offset), value, "{offset:#x}");
    }
    b.set(reg::CR, FC | PD);
    assert_eq!(b.get(reg::CR), PD);
    for (offset, value) in [
        (reg::CR, 1 << 5),
        (reg::CR, 1 << 20),
        (reg::CR, 1 << 21),
        (reg::FCR, 1 << 5),
        (reg::CCR, 1 << 2),
        (reg::B0CR, 8),
        (reg::LUT, 1 << 1),
        (reg::LUT + 4, 1 << 22),
    ] {
        assert!(b.refused(offset, value).contains("reserved bit"), "{offset:#x}");
    }
    assert!(b.0.mcu.read(GFXMMU, Size::Byte).is_err());
    assert!(b.0.mcu.read(GFXMMU + 0x14, Size::Word).is_err());
}

/// The offset of a line whose first blocks are not in the memory may be
/// negative. The manual has bits 31:22 of GFXMMU_LUTxH as reserved, and ST's
/// HAL, 1.6.2, writes it with its sign: `GFXMMU_LutLineTypeDef` has it from
/// -4080 on. The model goes by the HAL, and reads the bits as 0, which no
/// document settles.
// TODO: read GFXMMU_LUTxH back on hardware.
#[test]
fn a_negative_offset_may_have_its_sign() {
    let mut b = Bench::new();
    let high = reg::LUT + 4;
    b.set(high, -4080_i32 as u32);
    assert_eq!(b.get(high), 0x3F_F010);
    for value in [-4096, -8] {
        assert!(b.refused(high, value as u32).contains("reserved bit"), "{value}");
    }
}

/// Section 11.8.29: the GFXMMU has no clock without GFXMMUEN.
#[test]
fn the_gfxmmu_needs_its_clock() {
    let mut b = Bench::new();
    b.poke(RCC_AHB1ENR, 0xD020_0100);
    for address in [GFXMMU, WINDOW] {
        let error = b.0.try_load(address).unwrap_err();
        assert!(error.contains("clock disabled"), "{error}");
    }
}

/// Sections 5.6.4 and 3.5.4, and figure 5: the virtual buffers are at a secure
/// alias too. GFXMMUSEC secures them, and GFXMMU_REGSEC the registers. What the
/// GFXMMU reads is then Secure, as SRAM1 is after a reset, and privileged with
/// GFXMMUPRIV, which SRAM1 needs too.
#[test]
fn the_virtual_buffers_are_secured_on_their_own() {
    const SECCFGR3: u32 = 0x4003_2418;
    const PRIVCFGR3: u32 = 0x4003_2428;
    let secure = 0x1000_0000;
    for bits in [0, 1 << 24, 1 << 25] {
        let mut b = Bench::of(Config::new(stm32u599::device()).option("TZEN", 1));
        b.0.gtzc_enable();
        b.line_set(0, 0, 255, 0).set(reg::B0CR, PLACE).poke(PLACE, 0x55).set(reg::DVR, 0x66);
        b.poke(SECCFGR3, bits).poke(PRIVCFGR3, 1 << 24);
        let is_secure = bits == 1 << 24;
        let at_alias = b.0.load(WINDOW + secure);
        assert_eq!(at_alias, if is_secure { 0x55 } else { 0 }, "{bits:#x}");
        b.0.non_secure(0x2000_0000, 0x4FFF_FFFF);
        // Line 1 has no memory, and so gives GFXMMU_DVR.
        assert_eq!(b.load(at(1, 0)), if is_secure { 0 } else { 0x66 }, "{bits:#x}");
        let is_open = bits != 1 << 25;
        assert_eq!(b.0.load(GFXMMU + reg::DVR), if is_open { 0x66 } else { 0 }, "{bits:#x}");
    }
}
