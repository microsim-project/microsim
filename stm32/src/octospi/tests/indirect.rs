//! Tests of indirect mode.

use super::*;
use crate::dma::u5 as dma;
use crate::dma::u5::reg as dma_reg;

/// The read of the JEDEC ID, 9Fh: W25Q16JV datasheet revision H, page 47.
#[test]
fn a_read_fills_the_fifo_and_is_busy_until_that_is_empty() {
    let mut b = bench();
    b.mode(INDIRECT_READ).format(ccr(1, 0, 1), 0).set(reg::DLR, 2);
    assert_eq!(b.get(reg::SR), 0);
    b.set(reg::IR, 0x9F);
    assert_eq!(b.get(reg::SR), BUSY);
    b.until(TCF);
    // Section 28.4.18: "BUSY is reset once the OCTOSPI has completed the
    // requested command sequence and the FIFO is empty."
    assert_eq!(b.get(reg::SR), 3 << 8 | BUSY | TCF | FTF);
    // Section 28.7.10: "a byte read removes 1 byte from the FIFO, a halfword
    // read 2 bytes".
    assert_eq!(b.mcu.read(OCTOSPI1 + reg::DR, Size::Half).unwrap(), 0x40EF);
    assert_eq!(b.get(reg::SR), 1 << 8 | BUSY | TCF | FTF);
    assert_eq!(b.mcu.read(OCTOSPI1 + reg::DR, Size::Byte).unwrap(), 0x15);
    assert_eq!(b.get(reg::SR), TCF);
    b.set(reg::FCR, TCF);
    assert_eq!(b.get(reg::SR), 0);
    b.clean();
}

/// Firmware erases a sector, programs it, and reads it back on one line, two
/// and four.
///
/// W25Q16JV datasheet revision H, pages 20 and 21: Fast Read Quad I/O takes M7
/// to M0, here the alternate byte, and has four dummy cycles after them.
#[test]
fn the_memory_is_erased_programmed_and_read_back() {
    let mut b = bench();
    b.instruct(0x06).format(ccr(1, 1, 0), 0).set(reg::IR, 0x20).set(reg::AR, 0x1000).complete();
    b.pass(Time::from_ms(400));
    let data: Vec<u8> = (0..40).map(|byte| byte * 5 + 1).collect();
    b.instruct(0x06).format(ccr(1, 1, 1), 0).set(reg::DLR, 39).set(reg::IR, 0x02);
    b.set(reg::AR, 0x1010).data_send(&data[..32]).pass(Time::from_us(60)).data_send(&data[32..]);
    b.complete().pass(Time::from_ms(3));
    for (instruction, format, dummy) in [
        (0x03, ccr(1, 1, 1), 0),
        (0x0B, ccr(1, 1, 1), 8),
        (0x3B, ccr(1, 1, 2), 8),
        (0x6B, ccr(1, 1, 3), 8),
        (0xEB, ccr(1, 3, 3) | 3 << 16, 4),
    ] {
        b.mode(INDIRECT_READ).format(format, dummy).set(reg::ABR, 0xFF);
        b.set(reg::DLR, 39).set(reg::IR, instruction).set(reg::AR, 0x1010);
        assert_eq!(b.data_take(40), data, "{instruction:#x}");
        b.complete();
    }
    b.clean();
}

/// A command starts with the write of the last register that it needs.
///
/// RM0456 rev 7 section 28.4.9.
#[test]
fn the_last_register_that_a_command_needs_starts_it() {
    let steps = [reg::ABR, reg::IR, reg::AR, reg::DR];
    for (mode, format, last) in [
        (INDIRECT_WRITE, ccr(1, 0, 0), reg::IR),
        (INDIRECT_READ, ccr(1, 0, 1), reg::IR),
        (INDIRECT_WRITE, ccr(1, 1, 0), reg::AR),
        (INDIRECT_READ, ccr(1, 1, 1), reg::AR),
        (INDIRECT_WRITE, ccr(1, 0, 1), reg::DR),
        (INDIRECT_WRITE, ccr(1, 1, 1), reg::DR),
        (POLLING, ccr(1, 0, 1), reg::IR),
        (POLLING, ccr(1, 1, 1), reg::AR),
    ] {
        let mut b = bench();
        b.or(GPIOA, 0b11 << 4).set(reg::PIR, 0xFFFF).mode(mode).format(format, 0);
        for step in steps {
            assert_eq!(b.get(reg::SR) & BUSY, 0, "{mode} {format:#x} before {step:#x}");
            b.set(step, 0x9F);
            if step == last {
                assert_eq!(b.get(reg::SR) & BUSY, BUSY, "{mode} {format:#x} {step:#x}");
                break;
            }
        }
    }
    // With EN clear nothing does.
    let mut b = bench();
    b.set(reg::CR, 0).format(ccr(1, 0, 0), 0).set(reg::IR, 0x06).pass(Time::from_us(50));
    assert_eq!((b.get(reg::SR), b.commands(Time::ZERO)), (0, 0));
}

/// RM0456 rev 7 section 28.4.9: "The OCTOSPI_AR register must be updated even
/// if the start address is the same as the start address of the previous
/// indirect access."
#[test]
fn a_write_needs_the_address_register_written_again() {
    let mut b = bench();
    b.format(ccr(1, 1, 1), 0).set(reg::DLR, 0).set(reg::IR, 0x02).set(reg::AR, 0);
    b.data_send(&[0]).complete();
    let fault = b.mcu.write(OCTOSPI1 + reg::DR, Size::Byte, 0).unwrap_err();
    assert_eq!(what(fault), "an OCTOSPI's or HSPI's write without a write of AR before it");
}

/// An address beyond the memory, or data that go beyond it, set TEF, and the
/// memory sees nothing.
///
/// RM0456 rev 7 section 28.4.17: "in indirect mode, if the address plus the
/// data length exceed the device size: TEF is set as soon as the access is
/// triggered".
#[test]
fn an_access_beyond_the_memory_is_a_transfer_error() {
    let end = SIZE as u32;
    for (address, length, is_error) in [
        (end, 1, true),
        (end - 1, 1, false),
        (end - 1, 2, true),
        (end - 4, 4, false),
        (0, end, false),
        (1, end, true),
    ] {
        for mode in [INDIRECT_READ, POLLING] {
            // A status has four bytes at most, and only its address counts.
            let is_error = if mode == POLLING { address == end } else { is_error };
            let mut b = bench();
            b.mode(mode).format(ccr(1, 1, 1), 0).set(reg::DLR, length - 1).set(reg::PIR, 0xFFFF);
            b.set(reg::IR, 0x03).set(reg::AR, address);
            let expected = if is_error { TEF } else { BUSY };
            assert_eq!(b.get(reg::SR), expected, "{mode} {address:#x} {length}");
            b.pass(Time::from_us(10));
            assert_eq!(b.commands(Time::ZERO), usize::from(!is_error));
        }
    }
    // Without data only the address counts, and in a write as OCTOSPI_DR is
    // written.
    let mut b = bench();
    b.format(ccr(1, 1, 0), 0).set(reg::DLR, 99).set(reg::IR, 0x20).set(reg::AR, end - 1);
    assert_eq!(b.get(reg::SR) & (TEF | BUSY), BUSY);
    b.complete().format(ccr(1, 1, 1), 0).set(reg::AR, end - 1).data_send(&[1]);
    assert_eq!(b.get(reg::SR) & (TEF | BUSY | 0x3F00), TEF);
    b.set(reg::FCR, TEF);
    assert_eq!(b.get(reg::SR) & TEF, 0);
}

/// With all ones in OCTOSPI_DLR a read goes on to the end of the memory.
///
/// RM0456 rev 7 section 28.7.8.
#[test]
fn an_undefined_length_ends_with_the_memory() {
    let mut b = bench();
    let from = SIZE as u32 - 20;
    b.mode(INDIRECT_READ).format(ccr(1, 1, 1), 0).set(reg::DLR, u32::MAX);
    b.set(reg::IR, 0x03).set(reg::AR, from).until(TCF);
    assert_eq!(b.get(reg::SR), 20 << 8 | FTF | BUSY | TCF);
    assert_eq!(b.get(reg::DR), word(from));
}

/// With a DEVSIZE of 31 too, it goes on from the end at address 0.
///
/// RM0456 rev 7 section 28.4.9: "the transfers continue indefinitely, stopping
/// only after an abort request or after the OCTOSPI is disabled".
#[test]
fn an_undefined_length_has_no_end_in_the_largest_memory() {
    let mut b = bench();
    b.set(reg::DCR1, DEVSIZE).mode(INDIRECT_READ).format(ccr(1, 1, 1) | 3 << 12, 0);
    b.set(reg::DLR, u32::MAX).set(reg::DCR3, 3 << 16);
    b.or(GPIOA, 0b11 << 4);
    let io1 = b.io[1];
    let driver = b.mcu.sim.build(b.bench).driver_add(io1, INTERNAL);
    b.mcu.sim.drive(driver, Drive::High);
    let from = b.now();
    b.set(reg::IR, 0x03).set(reg::AR, 0xFFFF_FFF8);
    b.pass(Time::from_us(200));
    // Split at the end of the memory, it has the address of the second command
    // to show.
    let second = b.sampled(from)[104 + 8..104 + 40].iter().map(|io| io[0]).collect::<Vec<_>>();
    assert_eq!(bits(second), 0);
    assert_eq!(b.get(reg::SR) & (TCF | BUSY), BUSY);
}

/// The FIFO sets FTF when it has more bytes than FTHRES, or in a write more
/// room than that.
///
/// RM0456 rev 7 section 28.7.1: with 00001, "FTF is set if there are two or
/// more free bytes available to be written to in the FIFO in indirect-write
/// mode, or if there are two or more valid bytes can be read from the FIFO in
/// indirect-read mode".
#[test]
fn ftf_follows_the_threshold() {
    for threshold in [0, 1, 15, 31] {
        let mut b = bench();
        b.set(reg::CR, EN | INDIRECT_READ << 28 | threshold << 8).format(ccr(1, 1, 1), 0);
        b.set(reg::DLR, 99).set(reg::IR, 0x03).set(reg::AR, 0).until(FTF);
        assert_eq!(b.get(reg::SR) >> 8, threshold + 1);
        b.data_take(1);
        assert_eq!(b.get(reg::SR) & FTF, 0);
        // A command that holds the FIFO until all 32 bytes are there.
        let mut b = bench();
        b.set(reg::CR, EN | threshold << 8).format(ccr(1, 0, 1), 0).set(reg::DLR, 99);
        assert_eq!(b.get(reg::SR), FTF);
        for level in 1..=32 {
            b.data_send(&[0]);
            let expected = if 32 - level > threshold { FTF } else { 0 };
            assert_eq!(b.get(reg::SR), level << 8 | BUSY | expected, "{threshold} {level}");
        }
    }
}

/// A read stops CLK low, with NCS low, while the FIFO is full, and goes on once
/// that has room.
///
/// RM0456 rev 7 section 28.4.20: "the operation stalls and CLK stays low until
/// the software services the FIFO".
#[test]
fn a_full_fifo_stalls_a_read() {
    for ckmode in [0, CKMODE] {
        let mut b = bench();
        b.set(reg::DCR1, SIZED | ckmode).mode(INDIRECT_READ).format(ccr(1, 1, 1), 0);
        b.set(reg::DLR, 39).set(reg::IR, 0x03).set(reg::AR, 0x2468).pass(Time::from_us(400));
        assert_eq!(b.get(reg::SR), 32 << 8 | FTF | BUSY);
        let level = |b: &Bench, net| b.mcu.nets().level(net);
        assert_eq!([level(&b, b.ncs), level(&b, b.clk)], [Level::Low; 2]);
        let expected = &image()[0x2468..0x2468 + 40];
        assert_eq!(b.data_take(40), expected);
        b.complete().clean();
    }
}

/// So does a write while it is empty. What is written beyond the length is
/// dropped as the command ends.
///
/// RM0456 rev 7 section 28.4.9: "the extra bytes are flushed from the FIFO at
/// the end of the write operation (when TCF is set)".
#[test]
fn an_empty_fifo_stalls_a_write_and_extra_bytes_are_flushed() {
    let mut b = bench();
    b.instruct(0x06).format(ccr(1, 1, 1), 0).set(reg::DLR, 2).set(reg::IR, 0x02);
    b.set(reg::AR, 0x100).data_send(&[0]).pass(Time::from_us(100));
    assert_eq!(b.get(reg::SR), FTF | BUSY);
    assert_eq!(b.mcu.nets().level(b.ncs), Level::Low);
    b.set(reg::DR, 0).until(TCF);
    assert_eq!(b.get(reg::SR), TCF | FTF);
    let memory = b.flash.memory(&mut b.mcu.sim);
    assert_eq!(memory[0xFF..0x104], [image()[0xFF], 0, 0, 0, image()[0x103]]);
}

/// A read of OCTOSPI_DR waits for data on the bus, and a write for room in the
/// FIFO.
///
/// RM0456 rev 7 section 28.7.10: "the read operation is stalled until enough
/// data is present or until the transfer is complete, whichever happens first",
/// and "a write operation is stalled until the FIFO has enough space".
#[test]
fn the_data_register_stalls_the_bus() {
    let mut b = bench();
    b.mode(INDIRECT_READ).format(ccr(1, 1, 1), 0).set(reg::DLR, 5);
    b.set(reg::IR, 0x03).set(reg::AR, 0x300);
    let data = (OCTOSPI1 + reg::DR).wrapping_sub(WINDOW);
    // The second word has two bytes.
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    assert_eq!(b.reads_at(data, 2), [word(0x300), word(0x304) & 0xFFFF]);

    // The DMA writes as fast as it can.
    let bytes = 48;
    let mut b = bench();
    b.instruct(0x06).format(ccr(1, 1, 1), 0).set(reg::DLR, bytes - 1).set(reg::IR, 0x02);
    b.set(reg::AR, 0x0000);
    let tr1 = dma::SINC | 2 | 2 << 16;
    // SWREQ.
    b.channel(tr1, 1 << 9, 0x0800_0000, OCTOSPI1 + reg::DR, bytes);
    b.until(TCF);
    let memory = b.flash.memory(&mut b.mcu.sim);
    let source: Vec<u8> = (0..bytes).map(|i| b.byte(0x0800_0000 + i)).collect();
    let expected: Vec<_> = source.iter().zip(image()).map(|(new, old)| new & old).collect();
    assert_eq!(memory[..bytes as usize], expected);
}

/// The DMA moves the data with the request of FTF.
///
/// RM0456 rev 7 section 28.7.1: "DMA transfers are initiated when FTF is set."
/// Table 137: 40 is octospi1_dma.
#[test]
fn the_gpdma_moves_the_data() {
    let mut b = bench();
    b.set(reg::CR, EN | INDIRECT_READ << 28 | DMAEN | 3 << 8).format(ccr(1, 1, 1), 0);
    b.set(reg::DLR, 63).set(reg::IR, 0x03).set(reg::AR, 0x4000);
    let words = 2 | 2 << 16;
    b.channel(dma::DINC | words, 40, OCTOSPI1 + reg::DR, 0x2000_2000, 64);
    b.until(TCF).pass(Time::from_us(20));
    for offset in (0..64).step_by(4) {
        assert_eq!(b.peek(0x2000_2000 + offset), word(0x4000 + offset));
    }
    assert_eq!(b.get(reg::SR), TCF);

    // Back into an erased sector, which the image has none of, so bits are only
    // cleared.
    b.set(reg::CR, EN).set(reg::FCR, TCF).instruct(0x06);
    b.set(reg::CR, EN | DMAEN | 3 << 8).format(ccr(1, 1, 1), 0).set(reg::DLR, 63);
    b.set(reg::IR, 0x02).set(reg::AR, 0x5000);
    b.channel(dma::SINC | words, 40 | dma::DREQ, 0x2000_2000, OCTOSPI1 + reg::DR, 64);
    b.until(TCF);
    let memory = b.flash.memory(&mut b.mcu.sim);
    for offset in 0..64 {
        let [new, old] = [0x4000, 0x5000].map(|base| image()[base + offset]);
        assert_eq!(memory[0x5000 + offset], new & old);
    }
    b.clean();
}

/// Without DMAEN there is no request.
#[test]
fn the_dma_needs_dmaen() {
    let mut b = bench();
    b.mode(INDIRECT_READ).format(ccr(1, 1, 1), 0);
    b.set(reg::DLR, 3).set(reg::IR, 0x03).set(reg::AR, 0x4000);
    b.channel(2 | 2 << 16, 40, OCTOSPI1 + reg::DR, 0x2000_2000, 4);
    b.until(TCF).pass(Time::from_us(20));
    assert_eq!(b.get(reg::SR) >> 8, 4);
}

/// An abort ends a command at the end of a cycle of CLK, flushes the FIFO and
/// sets TCF, and clearing EN does that without TCF.
///
/// RM0456 rev 7 section 28.4.18: "Once the abort is completed, BUSY and ABORT
/// are automatically reset, and the FIFO is flushed." Section 28.7.6: TCF is
/// set "in any mode when the transfer has been aborted".
#[test]
fn an_abort_or_a_disable_ends_a_command() {
    for (stop, flags) in [(EN | ABORT, TCF), (0, 0), (ABORT, 0)] {
        for ckmode in [0, CKMODE] {
            // While it runs, stalls, and has ended but for the FIFO.
            for (length, time) in [(100, 60), (100, 400), (4, 60)] {
                let mut b = bench();
                b.set(reg::DCR1, SIZED | ckmode).mode(INDIRECT_READ).format(ccr(1, 1, 1), 0);
                b.set(reg::DLR, length - 1).set(reg::IR, 0x03).set(reg::AR, 0);
                b.pass(Time::from_us(time)).set(reg::FCR, TCF);
                assert_ne!(b.get(reg::SR) >> 8, 0);
                b.set(reg::CR, INDIRECT_READ << 28 | stop).pass(Time::from_us(2));
                assert_eq!(b.get(reg::CR), INDIRECT_READ << 28 | stop & EN);
                assert_eq!(b.get(reg::SR), flags, "{stop} {length} {time}");
                let levels = [b.ncs, b.clk].map(|net| b.mcu.nets().level(net));
                let clk = if ckmode == 0 { Level::Low } else { Level::High };
                assert_eq!(levels, [Level::High, clk]);
                b.clean();
            }
        }
    }
    // Figure 162: in clock mode 3, "CLK rises one half of a CLK cycle later"
    // than NCS, if it is low.
    let mut b = bench();
    b.set(reg::DCR1, SIZED | CKMODE).set(reg::DCR2, 7).mode(INDIRECT_READ);
    b.format(ccr(1, 1, 1), 0).set(reg::DLR, 99).set(reg::IR, 0x03).set(reg::AR, 0);
    b.pass(Time::from_ms(1));
    let from = b.now();
    b.set(reg::CR, EN | INDIRECT_READ << 28 | ABORT).pass(Time::from_us(10));
    assert_eq!(b.mcu.nets().level_at(b.ncs, from), Level::High);
    assert_eq!(b.edges(b.clk, from), [(4, Level::High)]);
    // One of nothing does nothing.
    let mut b = bench();
    b.set(reg::CR, EN | ABORT).pass(Time::from_us(5));
    assert_eq!(b.get(reg::SR), FTF);
}

/// While BUSY is set, a write of a register has no effect, but for the bits of
/// OCTOSPI_CR that no note protects.
///
/// RM0456 rev 7 section 28.4.15: "any register write operation when BUSY = 1
/// has no effect and is not signaled with an error response".
#[test]
fn busy_protects_the_registers() {
    let mut b = bench();
    b.mode(INDIRECT_READ).format(ccr(1, 1, 1), 0).set(reg::DLR, 3).set(reg::IR, 0x03);
    b.set(reg::AR, 0x40);
    let before = STORED.map(|(offset, _)| b.get(offset));
    for (offset, bits) in STORED {
        b.set(offset, bits);
    }
    assert_eq!(STORED.map(|(offset, _)| b.get(offset)), before);
    let free = MSEL | FTHRES | TEIE | TCIE | FTIE | SMIE | TOIE | DMAEN | EN;
    b.set(reg::CR, free | PMM | APMS | DMM | TCEN);
    assert_eq!(b.get(reg::CR), free | INDIRECT_READ << 28);
    b.set(reg::CR, EN);
    assert_eq!(b.data_take(4), word(0x40).to_le_bytes());
    // It still is while the FIFO has data, and no longer after that.
    b.until(TCF).set(reg::DLR, 7);
    assert_eq!(b.get(reg::DLR), 7);
}

/// NCS rises at each boundary of 2^CSBOUND bytes, and another command goes on.
///
/// RM0456 rev 7 section 28.4.7: with 4, "The NCS is then released each time the
/// LSB address is equal to 0xF, and each time a new transaction is issued to
/// address the next data."
#[test]
fn an_ncs_boundary_splits_a_read() {
    let mut b = bench();
    b.set(reg::DCR3, 4 << 16).mode(INDIRECT_READ).format(ccr(1, 1, 1), 0).set(reg::DLR, 30);
    let from = b.now();
    b.set(reg::IR, 0x03).set(reg::AR, 0x10C);
    assert_eq!(b.data_take(31), image()[0x10C..0x12B]);
    b.complete();
    // 10C to 10F, 110 to 11F and 120 to 12A.
    assert_eq!(b.commands(from), 3);
    b.clean();
    // One that ends at a boundary has no further command.
    let from = b.now();
    b.set(reg::DLR, 3).set(reg::IR, 0x03).set(reg::AR, 0x10C);
    assert_eq!(b.data_take(4), word(0x10C).to_le_bytes());
    b.complete().pass(Time::from_us(50));
    assert_eq!(b.commands(from), 1);
}

/// ES0587 rev 6 section 2.3.2: in clock mode 3, "the last byte sent by the
/// memory before an automatic split gets dropped".
#[test]
fn a_read_that_is_split_in_clock_mode_3_is_an_erratum() {
    let mut b = bench();
    b.set(reg::DCR1, SIZED | CKMODE).set(reg::DCR3, 4 << 16);
    b.mode(INDIRECT_READ).format(ccr(1, 1, 1), 0).set(reg::DLR, 30);
    b.set(reg::IR, 0x03).set(reg::AR, 0x10C);
    let (kind, by) = finding(b.stops(Time::from_us(100)));
    assert_eq!(kind, FindingKind::Erratum);
    assert!(by.contains("2.3.2"), "{by}");
}

/// OCTOSPI_DR has nothing beyond the data of a command, or in a mode that does
/// not go that way.
#[test]
fn an_access_of_the_data_register_that_makes_no_sense_is_a_fault() {
    let mut b = bench();
    let read = |b: &mut Bench| b.mcu.read(OCTOSPI1 + reg::DR, Size::Word).unwrap_err();
    assert_eq!(what(read(&mut b)), "a read of an OCTOSPI's or HSPI's DR in indirect-write mode");
    assert!(b.refused(reg::DR, 0).contains("without data"));
    b.set(reg::CR, 0);
    assert!(b.refused(reg::DR, 0).contains("EN is clear"));
    b.set(reg::CR, EN).mode(INDIRECT_READ);
    assert_eq!(finding(read(&mut b)).0, FindingKind::UndefinedRegister);
    assert!(b.refused(reg::DR, 0).contains("mode that reads"));
}

impl Bench {
    /// Have the core read the word at `offset` from the memory's window `count`
    /// times.
    fn reads_at(&mut self, offset: u32, count: usize) -> Vec<u32> {
        self.reads(Size::Word, &vec![offset; count])
    }

    fn byte(&mut self, addr: u32) -> u8 {
        self.mcu.read(addr, Size::Byte).unwrap() as u8
    }

    /// Enable channel 0 of GPDMA1.
    fn channel(&mut self, tr1: u32, tr2: u32, from: u32, to: u32, bytes: u32) {
        // RCC_AHB1ENR (section 11.8.30) and table 6.
        self.or(0x4602_0C88, 1);
        let base = 0x4002_0000;
        self.poke(base + dma_reg::FCR, 0x7F00).poke(base + dma_reg::TR1, tr1);
        self.poke(base + dma_reg::TR2, tr2).poke(base + dma_reg::SAR, from);
        self.poke(base + dma_reg::DAR, to).poke(base + dma_reg::BR1, bytes);
        self.poke(base + dma_reg::CR, dma::EN);
    }
}
