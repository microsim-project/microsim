//! Tests of what OCTOSPI2 has of its own: its DMA request, its interrupt, its
//! delay block and OTFDEC2.

use super::*;
use crate::dlyb::{DEN, LNGF, SEN};
use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, channel};
use crate::dma::u5::{DINC, DREQ, SINC};
use crate::octospi::tests::line_measure;
use crate::octospi::{DMAEN, FRCK, TCIE};
use crate::rcc::u5::pll_tests::to_160_mhz;

const SRAM: u32 = 0x2000_2000;
/// RM0456 rev 7 table 186.
const IRQS: [u32; 2] = [76, 120];
/// The delay blocks of both, and OTFDEC2: table 6.
const DLYBOS: [u32; 2] = [0x420C_F000, 0x420C_F400];
const OTFDEC2: u32 = 0x420C_5400;
const OTFDEC2EN: u32 = 1 << 24;
const OTFDEC2_IRQ: u32 = 109;

impl Bench {
    fn interrupts<const N: usize>(&mut self, irqs: [u32; N]) -> [bool; N] {
        self.pass(Time::from_us(1));
        let pending = self.mcu.chip.io.interrupts(self.mcu.cycles());
        irqs.map(|irq| pending.contains(irq))
    }
}

/// RM0456 rev 7 table 137: 40 is octospi1_dma and 41 octospi2_dma.
#[test]
fn octospi2_has_a_dma_request_of_its_own() {
    for (index, request) in [(0, 40), (1, 41)] {
        let mut b = bench();
        b.enable();
        b.set(index, spi::CR, EN | INDIRECT_READ | DMAEN | 3 << 8).set(
            index,
            spi::CCR,
            ccr(1, 1, 1),
        );
        b.set(index, spi::DLR, 63).set(index, spi::IR, DATA_READ).set(index, spi::AR, 0x4000);
        let data = BASES[index] + spi::DR;
        let settings = [FIXED_WORDS | DINC, request, 64, data, SRAM];
        channel(&mut b.mcu, GPDMA, 0, settings).unwrap();
        b.until(index, TCF).pass(Time::from_us(20));
        for offset in (0..64).step_by(4) {
            assert_eq!(b.peek(SRAM + offset), word_of(index, 0x4000 + offset));
        }
        // The other way, into the FIFO.
        b.set(index, spi::CR, EN).set(index, spi::FCR, TCF);
        b.set(index, spi::CCR, 1).set(index, spi::IR, 0x06).until(index, TCF);
        b.set(index, spi::FCR, TCF).set(index, spi::CR, EN | DMAEN | 3 << 8);
        b.set(index, spi::CCR, ccr(1, 1, 1)).set(index, spi::DLR, 63);
        b.set(index, spi::IR, 0x02).set(index, spi::AR, 0x5000);
        let settings = [FIXED_WORDS | SINC, request | DREQ, 64, SRAM, data];
        channel(&mut b.mcu, GPDMA, 0, settings).unwrap();
        b.until(index, TCF);
        b.clean();
    }
}

/// RM0456 rev 7 table 186.
#[test]
fn octospi2_has_an_interrupt_of_its_own() {
    for index in 0..2 {
        let mut b = bench();
        b.enable().read_start(index, 0, 4);
        b.take(index, 4);
        b.until(index, TCF);
        assert_eq!(b.interrupts(IRQS), [false; 2]);
        let cr = b.get(index, spi::CR);
        b.set(index, spi::CR, cr | TCIE);
        assert_eq!(b.interrupts(IRQS), [index == 0, index == 1]);
    }
}

/// DLYBOS2 measures the clock of OCTOSPI2, and DLYBOS1 that of OCTOSPI1.
#[test]
fn octospi2_has_a_delay_block_of_its_own() {
    for index in 0..2 {
        let mut b = bench();
        b.mcu = to_160_mhz(b.mcu);
        // CLK at 40 MHz.
        b.set(index, spi::DCR1, SIZED).set(index, spi::DCR2, 3).set(index, spi::CR, EN);
        b.set(index, spi::DCR1, SIZED | FRCK);
        assert_eq!(line_measure(&mut b.mcu, DLYBOS[index]).1, 10);
        let other = DLYBOS[1 - index];
        b.poke(other, SEN | DEN).poke(other + 4, 1 << 8 | 12).pass(Time::from_us(1));
        assert_eq!(b.peek(other + 4) & LNGF, 0);
    }
}

/// The keystream of the words from 0x7001_0020 on in region 2, made as that of
/// OTFDEC1's tests is, with `17001002` as the last word: the counter has the
/// address in it (RM0456 rev 7 section 52.3.4).
const STREAM: [u32; 4] = [0x4CEB_E282, 0x3FFF_067C, 0x8565_2B25, 0xB997_94C2];

/// OTFDEC2 decrypts what the core reads through OCTOSPI2, and has an interrupt
/// of its own.
#[test]
fn otfdec2_is_in_front_of_octospi2() {
    use crate::otfdec::{KEIF, STANDARD, reg};
    const START: u32 = 0x1_0000;
    let region = OTFDEC2 + 0x20 + 0x30;
    let mut b = bench();
    b.enable().or(AHB2ENR1, OTFDEC2EN).poke(region, STANDARD);
    let keys = [0x2345_6789, 0xABCD_EF01, 0x1357_9BDF, 0x0246_8ACE];
    for (number, key) in (0..).zip(keys) {
        b.poke(region + reg::KEYR0 + 4 * number, key);
    }
    b.poke(region + reg::NONCER0, 0x1122_3344).poke(region + reg::NONCER1, 0x5566_7788);
    b.poke(region + reg::STARTADDR, WINDOWS[1] + START);
    b.poke(region + reg::ENDADDR, WINDOWS[1] + START + 0xFFF);
    b.poke(region, STANDARD | 0xBEEF << 16).poke(region, STANDARD | 0xBEEF << 16 | 1);
    b.map();
    let offsets = [0x20, 0x24, 0x28, 0x2C].map(|offset| START + offset);
    let expected: Vec<_> = offsets.iter().zip(STREAM).map(|(&at, s)| word_of(1, at) ^ s).collect();
    assert_eq!(b.loads(&offsets.map(|at| WINDOWS[1] + at)), expected);
    let plain = offsets.map(|at| word_of(0, at));
    assert_eq!(b.loads(&offsets.map(|at| WINDOWS[0] + at)), plain);

    // A key that is not whole: KEIF, and its interrupt.
    b.poke(OTFDEC2 + reg::IER, KEIF).poke(region + reg::KEYR3, 0);
    assert_eq!(b.loads(&[WINDOWS[1] + START]), [0]);
    assert_eq!(b.interrupts([108, OTFDEC2_IRQ]), [false, true]);
}
