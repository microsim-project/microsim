//! HSPI1 of an STM32U599 with an APS512XXN-OBR, a PSRAM on 16 lines, with CLK
//! at 160 MHz.
//!
//! Sections, tables and figures without another document are those of AP
//! Memory's APS512XXN-OBRx datasheet, revision 1.3.

use microsim_parts::memory::aps512xxn::{self, Psram};

use super::super::hspi::WINDOW as HSPI_WINDOW;
use super::hspi::{AP_MEMORY, Board, HSPI1, bare_board};
use super::mapped_writes::{ACCESSES, COUNT, LIST};
use super::*;
use crate::rcc::u5::pll_tests::to_160_mhz;
use crate::stm32u599;

const REGISTER_READ: u32 = 0x40;
const REGISTER_WRITE: u32 = 0xC0;

/// MR8\[6\] and MR8\[3\]: 16 lines, and linear reads that go on in the next row
/// (tables 19 and 21).
const X16: u8 = 1 << 6;
const RBX: u8 = 1 << 3;
/// MR8 after a reset: table 20.
const MR8: u8 = 0b101;

/// The board once the PSRAM has had its Global Reset, and has the latency of 6
/// that 160 MHz ask for (tables 5 and 17). The dummy cycles are one less, as it
/// counts from the address's last clock.
///
/// NCS is high for 31 ns between commands: tCPH is 24 ns (table 29).
fn psram(mr8: u8) -> (Board, Psram) {
    let mut b = bare_board(to_160_mhz(built(Config::new(stm32u599::device()), ACCESSES)));
    let [ce, clk, dqs0, dqs1, adq @ ..] = b.nets;
    let pins = aps512xxn::Pins { ce, clk, adq, dqs: [dqs0, dqs1] };
    let rails = b.mcu.rails;
    let u3 = b.mcu.sim.component_add("U3", Some("APS512XXN-OBR-BG"));
    b.mcu.sim.rails_set(u3, rails);
    let psram = aps512xxn::add(&mut b.mcu.sim.build(u3), pins, aps512xxn::STANDARD);
    b.set(reg::DCR1, 25 << 16 | AP_MEMORY | 4 << 8).set(reg::DCR2, 1).set(reg::CR, EN);
    // Four clocks of Global Reset, after tPU: section 6.1.
    b.pass(Time::from_us(150)).mode(INDIRECT_WRITE);
    b.set(reg::CCR, 4 | 4 << 8 | 0b10 << 12).set(reg::TCR, 0).set(reg::IR, 0xFF);
    b.set(reg::AR, 0).complete().pass(Time::from_us(2));
    for (register, value) in [(0, 0b011 << 2), (4, 0b110 << 5), (8, mr8)] {
        register_write(&mut b, register, value);
    }
    b.data = if mr8 & X16 == 0 { 4 } else { 5 };
    b.set(reg::DCR2, 0);
    (b, psram)
}

/// Write a mode register, on eight lines: figure 10.
fn register_write(b: &mut Board, register: u32, value: u8) {
    b.data = 4;
    let ccr = b.ccr() & !DQSE;
    b.mode(INDIRECT_WRITE).set(reg::DLR, 1).set(reg::CCR, ccr).set(reg::TCR, 0);
    b.set(reg::IR, REGISTER_WRITE).set(reg::AR, register);
    for _ in 0..2 {
        b.mcu.write(HSPI_DR, Size::Byte, value.into()).unwrap();
    }
    b.complete();
}

const HSPI_DR: u32 = HSPI1 + reg::DR;

fn known(bytes: &[u8]) -> Vec<Option<u8>> {
    bytes.iter().copied().map(Some).collect()
}

/// Sixteen bytes that differ by `seed`.
fn pattern(seed: u32) -> Vec<u8> {
    (0..16).map(|n| (seed ^ seed >> 8).wrapping_add(37 * n) as u8).collect()
}

/// Table 3: the registers are on the lower eight lines, in X16 mode too.
#[test]
fn the_registers_of_the_psram_are_on_eight_lines() {
    let (mut b, _) = psram(X16 | MR8);
    b.data = 4;
    for (register, values) in [(0, [0x0C, 0x8D]), (2, [0xDE, 0xA0]), (8, [X16 | MR8, 0x0C])] {
        let ccr = b.ccr();
        b.mode(INDIRECT_READ).set(reg::DLR, 1).set(reg::CCR, ccr).set(reg::TCR, 5);
        b.set(reg::IR, REGISTER_READ).set(reg::AR, register);
        assert_eq!(b.take(2), values, "MR{register}");
        b.complete();
    }
    b.clean();
}

/// On eight lines and on 16, the byte at an address of the HSPI is the one at
/// this place in the PSRAM: RM0456 rev 7 section 30.7.2 (MTYP) leaves out bit
/// 10, as section 7.4 does.
#[test]
fn a_psram_holds_what_is_written_in_indirect_mode() {
    for mr8 in [MR8, X16 | MR8] {
        let (mut b, psram) = psram(mr8);
        for address in [0, 0x7F0, 0x800, 0x12_3450, 0x1FF_FC00, 0x3FF_FFF0] {
            let (bytes, ccr) = (pattern(address), b.ccr());
            b.write_as(ccr, address, &bytes);
            let held = psram.memory(&mut b.mcu.sim, address as usize, 16);
            assert_eq!(held, known(&bytes), "{address:#x}");
            assert_eq!(b.read(address, 16), bytes, "{address:#x}");
        }
        // DQS0 and DQS1 mask the bytes around a write.
        let ccr = b.ccr();
        b.write_as(ccr, 0x7F5, &[1, 2, 3]);
        let mut expected = pattern(0x7F0);
        expected[5..8].copy_from_slice(&[1, 2, 3]);
        assert_eq!(psram.memory(&mut b.mcu.sim, 0x7F0, 16), known(&expected));
        b.clean();
    }
}

/// A row has 2048 bytes in both modes, at whose end a write wraps (section
/// 7.2). DCR3's CSBOUND of 11 has the HSPI begin a command there, and a read
/// needs that or MR8\[3\] (table 21).
#[test]
fn a_command_over_a_row_needs_csbound_or_rbx() {
    const CSBOUND: u32 = 11 << 16;
    let (mut b, psram) = psram(X16 | RBX | MR8);
    let bytes = pattern(0x1234);
    let ccr = b.ccr();
    b.write_as(ccr, 0xFF8, &bytes);
    assert_eq!(psram.memory(&mut b.mcu.sim, 0x800, 8), known(&bytes[8..]));
    assert_eq!(psram.memory(&mut b.mcu.sim, 0x1000, 8), [None; 8]);

    b.set(reg::DCR3, CSBOUND).write_as(ccr, 0xFF8, &bytes);
    assert_eq!(psram.memory(&mut b.mcu.sim, 0xFF8, 16), known(&bytes));
    for dcr3 in [CSBOUND, 0] {
        assert_eq!(b.set(reg::DCR3, dcr3).read(0xFF8, 16), bytes, "{dcr3:#x}");
    }
    b.clean();
    // Without either, the read wraps too.
    register_write(&mut b, 8, X16 | MR8);
    b.data = 5;
    assert_eq!(b.read(0xFF8, 16)[8..], bytes[8..]);
    b.write_as(ccr, 0x800, &pattern(0x77));
    assert_eq!(b.read(0xFF8, 16)[8..], pattern(0x77)[..8]);
}

/// The core stores and loads in the window. HSPI_LPTR ends each command before
/// tCEM, 4 µs, is over.
#[test]
fn the_core_uses_the_psram_in_the_window() {
    let (mut b, psram) = psram(X16 | RBX | MR8);
    b.set(reg::DCR3, 11 << 16).set(reg::LPTR, 64).map();
    b.set(reg::CR, EN | TCEN | MEMORY_MAPPED << 28);
    for (n, value) in [0x4433_2211, 0x8877_6655, 0xCCBB_AA99].into_iter().enumerate() {
        b.core_has(2, 0x20_07F8 + 4 * n as u32, value);
    }
    b.core_has(0, 0x20_07FD, 0xEE);
    b.core_has(1, 0x20_0802, 0x1234);
    assert_eq!(b.core_has(3, 0x20_07FC, 0), 0x8877_EE55);
    assert_eq!(b.core_has(3, 0x20_0800, 0), 0x1234_AA99);
    let held = [0x11, 0x22, 0x33, 0x44, 0x55, 0xEE, 0x77, 0x88, 0x99, 0xAA, 0x34, 0x12];
    assert_eq!(psram.memory(&mut b.mcu.sim, 0x20_07F8, 12), known(&held));
    b.clean();
}

/// What the prefetch reads beyond what was written matters once the core asks
/// for it: no section says what the PSRAM has there.
#[test]
fn memory_that_was_not_written_is_a_finding_once_it_is_read() {
    let (mut b, _) = psram(X16 | RBX | MR8);
    b.map().set(reg::LPTR, 64).set(reg::CR, EN | TCEN | MEMORY_MAPPED << 28);
    b.core_has(2, 0x100, 0x4433_2211);
    b.core_has(1, 0x104, 0x6655);
    assert_eq!(b.core_has(3, 0x100, 0), 0x4433_2211);
    b.clean();
    b.poke(LIST, 3).poke(LIST + 4, HSPI_WINDOW + 0x104);
    let fault = b.mcu.write(COUNT, Size::Word, 1).and_then(|()| {
        let until = b.mcu.sim.now() + Time::from_us(5);
        b.mcu.advance_to(until).map(|_| ())
    });
    let (kind, by) = finding(fault.unwrap_err());
    assert_eq!((kind, &by[..]), (FindingKind::UnknownInput, "an OCTOSPI or HSPI"));
}
