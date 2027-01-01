//! Tests of the PY32F032's USART1 against the PY32F032 Reference Manual
//! (Chinese) V0.3 ("RM"), on a whole PY32F032. What it shares with the
//! PY32F030's is tested there, and LIN mode with the PY32F040's.

use super::f040::{Usart, Wired, levels, route, wired_on};
use super::*;
use crate::py32f032;

/// On the pads of PY32F032 Datasheet V0.11 table 3-3, with the interrupt of RM
/// section 12.1.3 and the requests of section 10.1.3.
const USART1: Usart = Usart {
    name: "USART1",
    base: 0x4001_3800,
    enable: (0x4002_1040, 14),
    irq: 27,
    pads: [9, 10],
    af: 1,
    requests: [7, 8],
};

/// The bench with the USART set up at cycle 100, at 16 cycles a bit.
fn wired(cr1: u32, cr2: u32, cr3: u32) -> Wired {
    enabled(wired_on(py32f032::device(), &USART1), cr1, cr2, cr3)
}

fn enabled(mut w: Wired, cr1: u32, cr2: u32, cr3: u32) -> Wired {
    w.bench.at(100).set(reg::BRR, 16).set(reg::CR2, cr2).set(reg::CR3, cr3);
    w.bench.set(reg::CR1, UE | cr1);
    w
}

/// The levels of a frame with the data bits `bits`, the first one lowest.
fn bits(bits: u16, count: u16) -> Vec<bool> {
    let data = (0..count).map(|index| bits >> index & 1 != 0);
    [false].into_iter().chain(data).chain([true]).collect()
}

/// The text of the fault that stops the chip by cycle `cycle`.
fn stopped_by(w: &mut Wired, cycle: u64) -> String {
    let time = w.bench.mcu.time_of_cycle(cycle);
    w.bench.mcu.advance_to(time).unwrap_err().to_string()
}

/// RM section 27.4.
#[test]
fn the_registers_have_their_reset_values() {
    let mut w = wired_on(py32f032::device(), &USART1);
    for register in F032_REGISTERS {
        assert_eq!(Some(w.bench.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// RM sections 27.3.3 and 27.3.4, and the interrupt of section 12.1.3.
#[test]
fn it_sends_and_receives_and_interrupts() {
    let mut w = wired(TE | RE | RXNEIE, 0, 0);
    w.bench.at(300).set(reg::DR, 0x55);
    w.send(300, levels(0xA6));
    w.bench.at(300 + 9 * BIT);
    assert!(!w.bench.requests(w.irq));
    w.bench.at(300 + 10 * BIT + 4);
    assert!(w.bench.requests(w.irq));
    assert_eq!(w.bench.read(reg::DR), 0xA6);
    assert_eq!(w.changes(w.tx, 300), frame(300, 0x55, 8));
}

/// RM section 27.3.11, with the requests of section 10.1.3.
#[test]
fn the_dma_reads_and_writes_dr() {
    const DIR: u32 = 1 << 5;
    let mut w = wired_on(py32f032::device(), &USART1);
    w.bench.or(0x4002_1038, 1).or(0x4002_1040, 1); // DMA, and SYSCFG
    let [rx, tx] = USART1.requests;
    for (address, value) in [
        (0x4001_0008, 0x3F << 16 | rx | tx << 8), // SYSCFG_CFGR3: channels 1 and 2
        (0x2000_0100, 0x55),
        (0x4002_000C, 1), // DMA channel 1: one byte from USART_DR
        (0x4002_0010, USART1.base + reg::DR),
        (0x4002_0014, 0x2000_0104),
        (0x4002_0008, 1),
        (0x4002_0020, 1), // channel 2: one byte to it
        (0x4002_0024, USART1.base + reg::DR),
        (0x4002_0028, 0x2000_0100),
        (0x4002_001C, DIR),
        (0x4002_001C, DIR | 1),
    ] {
        w.bench.mcu.write(address, Size::Word, value).unwrap();
    }
    let mut w = enabled(w, TE | RE, 0, DMAR | DMAT);
    w.send(300, levels(0xA6));
    w.bench.at(500);
    assert_eq!(w.bench.mcu.read(0x2000_0104, Size::Byte), Ok(0xA6));
    let sent = w.changes(w.tx, 101);
    assert_eq!(sent, frame(sent[0].0, 0x55, 8));
}

/// RM section 27.4.4, MSBFIRST: "the MSB (bit 7 or 8) comes first, after the
/// start bit".
#[test]
fn msbfirst_turns_the_data_bits_round() {
    for (m, count, data, line) in [(0, 8, 0x2C, 0b0011_0100), (M, 9, 0x12C, 0b0_0110_1001)] {
        let mut w = wired(TE | RE | MSBFIRST | m, 0, 0);
        w.bench.at(300).set(reg::DR, data);
        w.send(300, bits(line, count));
        w.bench.at(300 + 12 * BIT);
        assert_eq!(w.changes(w.tx, 300), frame(300, line, count.into()));
        assert_eq!(w.bench.read(reg::DR), data);
    }
}

/// RM section 27.4.4, DATAINV: "1 = L, 0 = H", and "the parity bit is inverted
/// by this definition too".
#[test]
fn datainv_inverts_the_data_and_the_parity_bit() {
    let mut w = wired(TE | RE | DATAINV, 0, 0);
    w.bench.at(300).set(reg::DR, 0x35);
    w.send(300, levels(!0x35));
    w.bench.at(300 + 12 * BIT);
    assert_eq!(w.changes(w.tx, 300), frame(300, !0x35 & 0xFF, 8));
    assert_eq!(w.bench.read(reg::DR), 0x35);
    // 35h has four ones, so that its odd parity bit is 1, and 0 on the line.
    let line = 0b0_1100_1010;
    let mut w = wired(TE | RE | DATAINV | M | PCE | PS, 0, 0);
    w.bench.at(300).set(reg::DR, 0x35);
    w.send(300, bits(line, 9));
    w.bench.at(300 + 12 * BIT);
    assert_eq!(w.changes(w.tx, 300), frame(300, line, 9));
    assert_eq!(w.bench.read(reg::SR) & (RXNE | PE), RXNE);
    assert_eq!(w.bench.read(reg::DR), 0x135);
}

/// RM section 27.4.4, SWAP: "exchanges the functions of the TX and RX pins".
#[test]
fn swap_exchanges_the_pins() {
    let swapped = Usart { pads: [10, 9], ..USART1 };
    let mut w = enabled(wired_on(py32f032::device(), &swapped), TE | RE | SWAP, 0, 0);
    for start in [300, 600] {
        w.bench.at(start).set(reg::DR, 0x55);
        w.send(start, levels(0xA6));
        w.bench.at(start + 12 * BIT);
        assert_eq!(w.changes(w.tx, start), frame(start, 0x55, 8));
        assert_eq!(w.bench.read(reg::DR), 0xA6);
    }
    // Without it, TX is the pad that the sender drives.
    let mut w = wired(TE | RE | SWAP, 0, 0);
    w.bench.at(500).set(reg::CR1, 0).set(reg::CR1, UE | TE | RE);
    w.bench.at(800).set(reg::DR, 0x55);
    w.send(800, levels(0xA6));
    w.bench.at(1000);
    assert_eq!(w.changes(w.tx, 800), frame(800, 0x55, 8));
    assert_eq!(w.bench.read(reg::DR), 0xA6);
}

/// The same, with HDSEL: RX has the one wire.
#[test]
fn with_swap_the_single_wire_is_rx() {
    let swapped = Usart { pads: [10, 9], ..USART1 };
    let mut w = wired_on(py32f032::device(), &swapped);
    let mcu = &mut w.bench.mcu;
    let outside = mcu.sim.component_add("pull-up", None);
    mcu.sim.rails_set(outside, mcu.rails);
    let pull = mcu.nets_mut().driver_add(w.tx, outside, Electrical::PLACEHOLDER);
    mcu.drive(pull, Drive::PullUp);
    let mut w = enabled(w, TE | RE | SWAP, 0, HDSEL);
    w.bench.at(300).set(reg::DR, 0x55);
    w.bench.at(300 + 12 * BIT);
    assert_eq!(w.changes(w.tx, 300), frame(300, 0x55, 8));
    assert_eq!(w.bench.read(reg::DR), 0x55, "it hears itself");
}

/// RM section 27.4.4: these bits "can only be written when the USART is
/// disabled".
#[test]
fn the_format_changes_only_while_the_usart_is_off() {
    for bit in [M, WAKE, PCE, PS, MSBFIRST, SWAP, DATAINV] {
        let mut w = wired(0, 0, 0);
        assert!(w.bench.refused(reg::CR1, UE | bit).contains("while UE is set"), "{bit:#x}");
        w.bench.set(reg::CR1, 0).set(reg::CR1, bit);
        assert_eq!(w.bench.read(reg::CR1), bit);
    }
}

/// RM section 27.4.1, RTOF: it is set once nothing has come for the time in
/// USART_RTOR and two samples after a character, and section 27.4.6, RTOIE: it
/// requests the interrupt.
#[test]
fn rtof_tells_that_the_line_stayed_idle() {
    let mut w = wired(RE, RTOEN, RTOIE);
    w.bench.set(reg::RTOR, 5);
    w.bench.at(290);
    assert_eq!(w.bench.read(reg::SR) & RTOF, 0, "no character yet");
    w.send(300, levels(0xA6));
    let due = 300 + 15 * BIT + 2;
    w.bench.at(due - 1);
    assert_eq!(w.bench.read(reg::SR) & RTOF, 0);
    w.bench.at(due + 2);
    assert_eq!(w.bench.read(reg::SR) & RTOF, RTOF);
    assert!(w.bench.requests(w.irq));
    w.bench.set(reg::SR, !RTOF & 0x7F_FFFF & !ABRRQ);
    w.bench.at(due + 1000);
    assert_eq!(w.bench.read(reg::SR) & RTOF, 0, "once for each character");
    assert!(!w.bench.requests(w.irq));
}

/// The same section: "if the time in RTOR separates two characters, RTOF is not
/// set".
#[test]
fn a_character_in_time_keeps_rtof_clear() {
    let mut w = wired(RE, RTOEN, 0);
    w.bench.set(reg::RTOR, 5);
    w.send(300, levels(0xA6));
    w.send(300 + 15 * BIT, levels(0x11));
    w.bench.at(300 + 29 * BIT);
    assert_eq!(w.bench.read(reg::SR) & RTOF, 0);
    w.bench.at(300 + 31 * BIT);
    assert_eq!(w.bench.read(reg::SR) & RTOF, RTOF);
}

/// The same section: "the counter runs even with RE at 0, but RTOF is only set
/// with RE at 1. If the time is over as RE is set, RTOF is set." Without RTOEN
/// nothing sets it (section 27.4.5).
#[test]
fn the_receiver_timeout_runs_without_re() {
    let mut w = wired(RE, RTOEN, 0);
    w.bench.set(reg::RTOR, 5);
    w.send(300, levels(0xA6));
    w.bench.at(300 + 11 * BIT).set(reg::CR1, UE);
    w.bench.at(1000);
    assert_eq!(w.bench.read(reg::SR) & RTOF, 0);
    w.bench.set(reg::CR1, UE | RE).at(1003);
    assert_eq!(w.bench.read(reg::SR) & RTOF, RTOF);

    let mut w = wired(RE, 0, 0);
    w.send(300, levels(0xA6));
    w.bench.at(1000);
    assert_eq!(w.bench.read(reg::SR) & RTOF, 0);
}

/// RM section 27.4.1: TXBUSY tells that "the shift register is sending data",
/// and RXBUSY that data comes in with RE set.
#[test]
fn the_busy_flags_tell_of_a_frame_under_way() {
    let mut w = wired(TE | RE, 0, 0);
    w.bench.at(110);
    assert_eq!(w.bench.read(reg::SR) & (TXBUSY | RXBUSY), 0, "an idle frame");
    w.bench.at(300).set(reg::DR, 0x55).at(300 + 5 * BIT);
    assert_eq!(w.bench.read(reg::SR) & (TXBUSY | RXBUSY), TXBUSY);
    w.bench.at(300 + 10 * BIT + 1);
    assert_eq!(w.bench.read(reg::SR) & (TXBUSY | RXBUSY), 0);
    w.send(600, levels(0xA6));
    w.bench.at(600 + 5 * BIT);
    assert_eq!(w.bench.read(reg::SR) & (TXBUSY | RXBUSY), RXBUSY);
    w.bench.at(600 + 10 * BIT);
    assert_eq!(w.bench.read(reg::SR) & (TXBUSY | RXBUSY), 0);
}

/// The same section: nothing is in the shift register while CTS holds the data
/// back (section 27.3.12.2).
#[test]
fn txbusy_is_clear_while_cts_holds_the_data_back() {
    let mut w = wired_on(py32f032::device(), &USART1);
    route(&mut w.bench, 11, 1); // PA11: USART1_CTS
    let cts = w.bench.mcu.pad("PA11").unwrap();
    let outside = w.bench.mcu.sim.component_add("other side", None);
    w.bench.mcu.sim.rails_set(outside, w.bench.mcu.rails);
    let driver = w.bench.mcu.nets_mut().driver_add(cts, outside, Electrical::PLACEHOLDER);
    w.bench.mcu.drive(driver, Drive::Low);
    let mut w = enabled(w, TE, 0, CTSE);
    w.bench.at(300).set(reg::DR, 0x55).set(reg::DR, 0x55);
    w.bench.at(310).mcu.drive(driver, Drive::High);
    w.bench.at(300 + 9 * BIT);
    assert_eq!(w.bench.read(reg::SR) & TXBUSY, TXBUSY);
    w.bench.at(300 + 12 * BIT);
    assert_eq!(w.bench.read(reg::SR) & (TXBUSY | TXE), 0);
    w.bench.mcu.drive(driver, Drive::Low);
    w.bench.at(300 + 13 * BIT);
    assert_eq!(w.bench.read(reg::SR) & (TXBUSY | TXE), TXBUSY | TXE);
}

/// RM figure 27-20: FE requests the interrupt with EIE alone.
#[test]
fn an_error_requests_the_interrupt_with_eie() {
    for (cr3, requested) in [(0, false), (EIE, true)] {
        let mut w = wired(RE, 0, cr3);
        w.send(300, vec![false; 10].into_iter().chain([true]));
        w.bench.at(300 + 12 * BIT);
        assert_eq!(w.bench.read(reg::SR) & FE, FE);
        assert_eq!(w.bench.requests(w.irq), requested);
    }
}

/// RM section 27.3.7: ABRMOD 2 takes the character 7Fh, and 3 takes 55h, whose
/// bits set USART_BRR. ABRF is set with RXNE.
#[test]
fn a_long_character_sets_the_baud_rate() {
    for (abrmod, data) in [(ABRMOD_LONG, 0x7F), (ABRMOD_LONG | ABRMOD, 0x55)] {
        let mut w = wired(0, 0, 0);
        w.bench.set(reg::CR1, 0).set(reg::BRR, 0x1000).set(reg::CR3, ABREN | abrmod);
        w.bench.set(reg::CR1, UE | RE);
        w.send(300, levels(data));
        w.bench.at(300 + 11 * BIT);
        assert_eq!(w.bench.read(reg::SR) & (RXNE | ABRF | ABRE | ERRORS), RXNE | ABRF);
        assert_eq!(w.bench.read(reg::BRR), 16);
        assert_eq!(w.bench.read(reg::DR), u32::from(data));
    }
}

/// The same section: a character of another form is an error, on which ABRE is
/// set (section 27.4.1).
#[test]
fn another_character_is_an_error_of_the_long_modes() {
    for (abrmod, others) in
        [(ABRMOD_LONG, [0x55, 0x1F, 0xFF, 0x00]), (ABRMOD_LONG | ABRMOD, [0x7F, 0x54, 0xD5, 0x15])]
    {
        for data in others {
            let mut w = wired(0, 0, 0);
            w.bench.set(reg::CR1, 0).set(reg::CR3, ABREN | abrmod).set(reg::CR1, UE | RE);
            w.send(300, levels(data));
            // 00h is a start bit of nine bits, after which a data bit may last
            // as long.
            w.bench.at(300 + 100 * BIT);
            // What is left of the character may overrun.
            let sr = w.bench.read(reg::SR) & (RXNE | ABRF | ABRE | ERRORS & !ORE);
            assert_eq!(sr, RXNE | ABRF | ABRE | FE, "{abrmod:#x} {data:#x}");
        }
    }
}

/// No document says how far off an edge may be.
#[test]
fn an_edge_out_of_step_is_a_fault_in_the_long_modes() {
    let mut w = wired(0, 0, 0);
    w.bench.set(reg::CR1, 0).set(reg::CR3, ABREN | ABRMOD_LONG).set(reg::CR1, UE | RE);
    // A start bit of 18 cycles in a character of 16 cycles a bit.
    let [rise, fall] = [318, 428].map(|cycle| w.bench.mcu.time_of_cycle(cycle));
    w.send(300, [false]);
    w.bench.mcu.driver_schedule(w.sender, Drive::High, rise);
    w.bench.mcu.driver_schedule(w.sender, Drive::Low, fall);
    let text = stopped_by(&mut w, 600);
    assert!(text.contains("out of step"), "{text}");
    // 3Fh is a 7Fh whose start bit is an eighth too long.
    let mut w = wired(0, 0, 0);
    w.bench.set(reg::CR1, 0).set(reg::CR3, ABREN | ABRMOD_LONG).set(reg::CR1, UE | RE);
    w.send(300, levels(0x3F));
    assert!(stopped_by(&mut w, 600).contains("out of step"));
}

/// RM section 27.3.13: SBK sends a break of 13 bits, and LBD tells of one of
/// 10. Section 27.3.13.2 has it with the pins swapped as without.
#[test]
fn lin_mode_sends_and_detects_a_break() {
    for (swap, pads) in [(0, [9, 10]), (SWAP, [10, 9])] {
        let usart = Usart { pads, ..USART1 };
        let mut w = enabled(wired_on(py32f032::device(), &usart), TE | RE | swap, LINEN, 0);
        w.bench.at(300).set(reg::CR1, UE | TE | RE | swap | SBK);
        w.send(300, vec![false; 10].into_iter().chain([true]));
        w.bench.at(300 + 15 * BIT);
        assert_eq!(w.changes(w.tx, 300), [(300, Level::Low), (300 + 13 * BIT, Level::High)]);
        assert_eq!(w.bench.read(reg::SR) & LBD, LBD);
    }
}

/// A half-word write puts its data in both halves (RM section 11.3.4), of which
/// the reserved bits do not change.
#[test]
fn a_half_word_reaches_the_upper_half_too() {
    let mut w = wired(0, 0, 0);
    w.bench.set(reg::CR1, 0);
    let base = USART1.base;
    w.bench.mcu.write(base + reg::CR1, Size::Half, RE | SBK >> 1).unwrap();
    assert_eq!(w.bench.read(reg::CR1), RE | SWAP);
    w.bench.mcu.write(base + reg::RTOR, Size::Half, 0x1234).unwrap();
    assert_eq!(w.bench.read(reg::RTOR), 0x34_1234);
}

/// RM sections 27.4.4 to 27.4.7, and what the manual does not say.
#[test]
fn what_is_reserved_or_undecided_is_refused() {
    for (offset, value, what) in [
        (reg::CR1, 1 << 14, "reserved"),
        (reg::CR1, 1 << 16, "reserved"),
        (reg::CR1, 1 << 28, "reserved"),
        (reg::CR2, 1 << 12, "reserved"),
        (reg::CR2, 1 << 15, "reserved"),
        (reg::CR3, IREN, "reserved"),
        (reg::CR3, SCEN, "reserved"),
        (reg::CR3, 1 << 15, "reserved"),
        (reg::RTOR, 1 << 24, "reserved"),
        (reg::GTPR, 1, "0x18"),
        (reg::CR1, UE | MSBFIRST | PCE, "MSBFIRST with PCE"),
    ] {
        let mut w = wired(0, 0, 0);
        w.bench.set(reg::CR1, 0);
        let text = w.bench.refused(offset, value);
        assert!(text.contains(what), "{offset:#x} {value:#x}: {text}");
    }
    for (cr1, cr2) in [(0, CLKEN), (RWU | WAKE, 0)] {
        let mut w = wired(cr1, cr2, 0);
        assert!(w.bench.refused(reg::CR2, cr2 | RTOEN).contains("RTOEN"));
    }
}
