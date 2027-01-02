//! OCTOSPI1 with an APS6408L-3OBM, an octal PSRAM at double transfer rate.
//!
//! Sections, tables and figures are those of AP Memory's APS6408L-3OBMx
//! datasheet, revision 4.0. The PSRAM takes its instruction with the rising
//! edge alone, so it is at single transfer rate, and its latency counts from
//! the third clock, which is the address's second, so there is a dummy cycle
//! less.

use microsim_parts::memory::aps6408l::{self, Psram, Timing};

use super::*;
use crate::rcc::u5::kernels::tests::select;
use crate::rcc::u5::pll::{FROM_MSIS, QEN};
use crate::rcc::u5::pll_tests::to_160_mhz;
use crate::rcc::u5::{PLL2ON, reg as rcc};

const RCC: u32 = 0x4602_0C00;
const OCTOSPISEL: u32 = 0b11 << 20;

/// OCTOSPI_DCR1's MTYP for AP Memory: "Standard mode" (RM0456 rev 7 section
/// 28.7.2).
const STANDARD: u32 = 0b010 << 24;

/// An instruction and an address of four bytes, with and without data.
const COMMAND: u32 = 4 | 4 << 8 | ADDTR | 0b11 << 12;
const DATA: u32 = COMMAND | 4 << 24 | DDTR | DQSE;

/// OCTOSPI_TCR for a command, whose outputs change a quarter of a cycle after
/// an edge of CLK, so that they are steady before the next: tSP is 1.1 ns.
const fn tcr(dummies: u32) -> u32 {
    dummies | DHQC
}

/// The dummy cycles for the latency codes of 5 after a reset.
const DUMMIES: u32 = 4;

const READ_LINEAR: u32 = 0x20;
const WRITE_LINEAR: u32 = 0xA0;

struct Board {
    b: Bench,
    psram: Psram,
}

/// The chip with SYSCLK at 160 MHz.
pub fn fast() -> Standalone {
    to_160_mhz(chip(READER))
}

/// Have OCTOSPI1 run at 100 MHz, from PLL2's output Q.
pub fn kernel_set(b: &mut Bench) {
    b.poke(RCC + rcc::PLL2CFGR, FROM_MSIS | QEN);
    b.poke(RCC + rcc::PLL2DIVR, 1 << 24 | 1 << 16 | 1 << 9 | 49);
    b.or(RCC + rcc::CR, PLL2ON).pass(Time::from_us(100));
    select(&mut b.mcu, (0x90, OCTOSPI1EN), rcc::CCIPR2, OCTOSPISEL, 0b11);
}

/// The board with CLK at 50 MHz, after the PSRAM's Global Reset.
///
/// The data may come 0.6 ns after the strobe (table 29), and OCTOSPI1 needs
/// them at 0.25 ns (DS14216 rev 5 table 130), so the delay block has DQS a unit
/// later.
fn psram(timing: Timing) -> Board {
    let mut b = bare(fast());
    let high = ["PC1", "PC2", "PC3", "PC0"].map(|pin| b.mcu.pad(pin).unwrap());
    let pins = aps6408l::Pins {
        ce: b.ncs,
        clk: b.clk,
        adq: [b.io, high].concat().try_into().unwrap(),
        dqs: b.mcu.pad("PA1").unwrap(),
        reset: b.mcu.sim.net_add("RST"),
    };
    let rails = b.mcu.rails;
    let u3 = b.mcu.sim.component_add("U3", Some("APS6408L-3OBM"));
    b.mcu.sim.rails_set(u3, rails);
    let psram = aps6408l::add(&mut b.mcu.sim.build(u3), pins, timing);
    b.upper_connect();
    kernel_set(&mut b);
    // 8 Mbytes, NCS high for 18 ns, which is tCPH of table 28, and tRC from
    // command to command.
    b.set(reg::DCR1, 22 << 16 | STANDARD | 2 << 8).set(reg::DCR2, 1);
    b.set(reg::DCR3, 10 << 16).set(reg::CR, EN);
    // Global Reset with four clocks, after tPU: section 7.2.
    b.pass(Time::from_us(150));
    b.mode(INDIRECT_WRITE).format(4 | 4 << 8 | 0b10 << 12, 0).set(reg::IR, 0xFF);
    b.set(reg::AR, 0).complete().pass(Time::from_us(2));
    b.delay_set(1);
    Board { b, psram }
}

impl Board {
    fn command(&mut self, mode: u32, instruction: u32, dummies: u32, address: u32, count: usize) {
        let b = self.b.mode(mode).set(reg::DLR, count as u32 - 1).format(DATA, tcr(dummies));
        b.set(reg::IR, instruction).set(reg::AR, address);
    }

    fn write(&mut self, address: u32, bytes: &[u8]) {
        self.command(INDIRECT_WRITE, WRITE_LINEAR, DUMMIES, address, bytes.len());
        for &byte in bytes {
            self.b.until(FTF).data_send(&[byte]);
        }
        self.b.complete();
    }

    fn read(&mut self, instruction: u32, address: u32, count: usize) -> Vec<u8> {
        self.command(INDIRECT_READ, instruction, DUMMIES, address, count);
        let bytes = self.b.data_take(count);
        self.b.complete();
        bytes
    }

    fn held(&mut self, address: usize, count: usize) -> Vec<Option<u8>> {
        self.psram.memory(&mut self.b.mcu.sim, address, count)
    }
}

/// Tables 3 to 14: MR0 has the latency, MR1 the vendor, MR2 the die and the
/// density, and MR3 what the PSRAM can do. Register writes have a latency of 1,
/// without a dummy cycle.
#[test]
fn the_registers_of_a_psram_are_read_and_written() {
    let mut p = psram(aps6408l::STANDARD);
    assert_eq!(p.read(0x40, 0, 2), [0b01001, 0b01101]);
    assert_eq!(p.read(0x40, 2, 2), [0b1001_0011, 0b1110_0000]);
    p.command(INDIRECT_WRITE, 0xC0, 0, 8, 2);
    p.b.data_send(&[0x03, 0x03]).complete();
    assert_eq!(p.read(0x40, 8, 1), [0x03]);
    p.b.clean();
}

/// A read begins with DQS, however long the refresh puts it off: section 8.5.
/// The PSRAM puts off each read of this test by another number of clocks.
#[test]
fn a_psram_holds_what_is_written_in_indirect_mode() {
    let mut p = psram(aps6408l::STANDARD);
    for n in 0..12 {
        let address = 0x12_3450 + 16 * n;
        let bytes: Vec<u8> = (0..16).map(|at| (address + 7 * at) as u8).collect();
        p.write(address, &bytes);
        assert_eq!(
            p.held(address as usize, 16),
            bytes.iter().copied().map(Some).collect::<Vec<_>>()
        );
        assert_eq!(p.read(READ_LINEAR, address, 16), bytes);
    }
    p.b.clean();
}

/// The core reads the PSRAM in its window. OCTOSPI_LPTR ends each command
/// before tCEM, 8 µs, is over.
#[test]
fn the_core_reads_a_psram_in_its_window() {
    let mut p = psram(aps6408l::STANDARD);
    let bytes: Vec<u8> = (0..128).map(|n: u8| n.wrapping_mul(5)).collect();
    for (chunk, address) in bytes.chunks(16).zip((0x40_0000..).step_by(16)) {
        p.write(address, chunk);
    }
    p.b.format(DATA, tcr(DUMMIES)).set(reg::IR, READ_LINEAR);
    p.b.set(reg::WCCR, DATA).set(reg::WTCR, DUMMIES).set(reg::WIR, WRITE_LINEAR);
    p.b.set(reg::LPTR, 100).set(reg::CR, EN | TCEN | MEMORY_MAPPED << 28);
    let word = |at: usize| u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
    let addresses = [0x40_0000, 0x40_0004, 0x40_0020, 0x40_0008];
    let expected = [word(0), word(4), word(32), word(8)];
    assert_eq!(p.b.reads(Size::Word, &addresses), expected);
    p.b.mcu.write(WINDOW + 0x40_0011, Size::Byte, 0xEE).unwrap();
    p.b.pass(Time::from_us(20));
    let held = [bytes[16], 0xEE, bytes[18], bytes[19]].map(Some);
    assert_eq!(p.held(0x40_0010, 4), held);
    p.b.clean();
}

/// Table 29: tDQSQ is 0.6 ns at most. DS14216 rev 5 table 130: the data have to
/// be there 0.25 ns after the strobe, without the delay block.
#[test]
fn a_psram_with_the_longest_skew_needs_the_delay_block() {
    let mut p = psram(aps6408l::STANDARD);
    let bytes = [0xFF, 0x00, 0xFF, 0x00];
    p.write(0, &bytes);
    assert_eq!(p.read(READ_LINEAR, 0, 4), bytes);
    let dcr1 = p.b.get(reg::DCR1);
    // The block off, at phase 0, or bypassed (section 28.7.2 DLYBYP).
    for (cr, cfgr, dcr1) in [(0, 1, dcr1), (DEN, 0, dcr1), (DEN, 1, dcr1 | DLYBYP)] {
        let mut p = psram(aps6408l::STANDARD);
        p.write(0, &bytes);
        let unit = p.b.peek(DLYBOS1 + 4) & UNIT;
        p.b.poke(DLYBOS1, SEN).poke(DLYBOS1 + 4, unit | cfgr).poke(DLYBOS1, cr);
        p.b.set(reg::DCR1, dcr1);
        p.command(INDIRECT_READ, READ_LINEAR, DUMMIES, 0, 4);
        let (kind, by) = finding(p.b.stops(Time::from_us(2)));
        assert_eq!(kind, FindingKind::SetupTime);
        assert_eq!(by, "the setup time of an OCTOSPI's or HSPI's data after DQS");
    }
}
